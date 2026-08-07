/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * MAC Emulator — channel impairment model
 *
 * Jakes fader, EESM L2S, Richards BLER, link budget.
 * YAML parsing is in macemu_channel_yaml.c.
 */

#include "macemu_channel.h"
#include "LAYER2/NR_MAC_COMMON/nr_ul_codebook.h"
#include "common/utils/LOG/log.h"
#include "common/utils/assertions.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include <complex.h>
#include <stdatomic.h>
#include <time.h>

/* ---- macemu_channel_block_error sub-block profiling (file-local) ---- */
static uint64_t prof_jakes_sum_ns = 0, prof_jakes_max_ns = 0;
static uint64_t prof_scp_sum_ns   = 0, prof_scp_max_ns   = 0;
static uint64_t prof_eesm_sum_ns  = 0, prof_eesm_max_ns  = 0;
static uint64_t prof_calls = 0;

void macemu_channel_get_block_error_prof(uint64_t *jakes_sum_ns, uint64_t *jakes_max_ns,
                                          uint64_t *scp_sum_ns,   uint64_t *scp_max_ns,
                                          uint64_t *eesm_sum_ns,  uint64_t *eesm_max_ns,
                                          uint64_t *calls)
{
  *jakes_sum_ns = prof_jakes_sum_ns;  *jakes_max_ns = prof_jakes_max_ns;
  *scp_sum_ns   = prof_scp_sum_ns;    *scp_max_ns   = prof_scp_max_ns;
  *eesm_sum_ns  = prof_eesm_sum_ns;   *eesm_max_ns  = prof_eesm_max_ns;
  *calls        = prof_calls;
  prof_jakes_sum_ns = prof_jakes_max_ns = 0;
  prof_scp_sum_ns   = prof_scp_max_ns   = 0;
  prof_eesm_sum_ns  = prof_eesm_max_ns  = 0;
  prof_calls = 0;
}

/* Physical constants */
#define TEMPERATURE_K   290.0
#define K_BOLTZMANN     1.38064852e-23

/* Per-PRB channel estimation noise σ (dB).
/* SRS estimation noise: empirical calibration from nr_srssim.
 *
 * In the c16_t domain, noise per component (re/im) follows:
 *   σ = SRS_NOISE_A / √(SNR_linear)
 * where SNR is the per-RE SRS SNR at the gNB receiver.
 *
 * Calibrated with: AMP=512, K_TC=2, N_RB=104 (m_SRS for 106 RB carrier), μ=1 (30kHz), N_symb_SRS=1, N_ap=1.
 * The constant encapsulates: LS estimation, FIR interpolation filter (comb→all SC),
 * OFDM processing gains, and fixed-point scaling in OAI's SRS processing chain.
 *
 * Measured: σ = 207.3/√SNR, RMSE=0.36, no implementation floor. */
#define SRS_NOISE_A         207.3
#define SRS_NOISE_AMP       512     /* UE TX amplitude (hardcoded in OAI L1) */
#define SRS_NOISE_K_TC      2       /* comb size */
#define SRS_NOISE_N_RB      104     /* SRS bandwidth in RBs (m_SRS for 106 RB carrier) */
#define SRS_NOISE_SCS_HZ    30000.0 /* subcarrier spacing */
#define SRS_NOISE_N_SYMB    1       /* number of SRS OFDM symbols */
#define SRS_NOISE_N_AP      1       /* number of antenna ports */

/* Default UE TX power (dBm) for SRS when power control is disabled.
 * This should match the effective power that AMP=512 produces in rfsim. */
#define SRS_UE_TX_POWER_NO_PC_DBM  23.0

/* 3GPP TS 36.101 Annex B.2 — LTE tap profiles (fixed delays in ns) */
static const macemu_tap_profile_t builtin_tap_profiles[] = {
  { "EPA", 7,
    {0, 30, 70, 90, 110, 190, 410},
    {0.0, -1.0, -2.0, -3.0, -8.0, -17.2, -20.8} },
  { "EVA", 9,
    {0, 30, 150, 310, 370, 710, 1090, 1730, 2510},
    {0.0, -1.5, -1.4, -3.6, -0.6, -9.1, -7.0, -12.0, -16.9} },
  { "ETU", 9,
    {0, 50, 120, 200, 230, 500, 1600, 2300, 5000},
    {-1.0, -1.0, -1.0, 0.0, 0.0, 0.0, -3.0, -5.0, -7.0} },
  /* 3GPP TS 38.104 conformance TDL profiles (Tables G.2.1.1-2/3/4).
   * Delays are absolute (ns) at the conformance delay spread baked into the name
   * (TDLA30 = DS 30 ns, TDLB100 = DS 100 ns, TDLC300 = DS 300 ns). */
  { "TDLA30", 12,
    {0, 10, 15, 20, 25, 50, 65, 75, 105, 135, 150, 290},
    {-15.5, 0.0, -5.1, -5.1, -9.6, -8.2, -13.1, -11.5, -11.0, -16.2, -16.6, -26.2} },
  { "TDLB100", 12,
    {0, 10, 20, 30, 35, 45, 55, 120, 170, 245, 330, 480},
    {0.0, -2.2, -0.6, -0.6, -0.3, -1.2, -5.9, -2.2, -0.8, -6.3, -7.5, -7.1} },
  { "TDLC300", 12,
    {0, 65, 70, 190, 195, 200, 240, 325, 520, 1045, 1510, 2595},
    {-6.9, 0.0, -7.7, -2.5, -2.4, -9.9, -8.0, -6.6, -7.1, -13.0, -14.2, -16.0} },
  /* Two equal-amplitude taps at 0 and 100 ns.
   * |H(f)|² = 4·cos²(π·f·100e-9) → deep nulls every 10 MHz (27.8 PRBs at 30 kHz SCS).
   * ~4 nulls across 106 PRBs — ideal for testing frequency-selective scheduling. */
  { "TWO-TAP-100", 2,
    {0, 100},
    {0.0, 0.0} },
  /* Single tap, zero delay -> frequency-flat |H|² (no selectivity).
   * Combined with non-zero doppler this still exercises the Jakes fader's
   * time evolution path (the single tap's complex amplitude evolves), but
   * every subcarrier sees identical magnitude at any instant.  Useful for
   * characterizing cell capacity without per-PRB BLER variability. */
  { "FLAT", 1,
    {0},
    {0.0} },
};
#define NUM_BUILTIN_TAP_PROFILES (sizeof(builtin_tap_profiles) / sizeof(builtin_tap_profiles[0]))

/* Global module state */
macemu_channel_state_t macemu_chan = {
  .gnb = { .tx_power_dbm = 24.0, .antenna_gain_dbi = 8.0, .noise_figure_db = 5.0 },
  .ue_noise_figure_db = 9.0,
  .scs_hz = MACEMU_DEFAULT_SCS_HZ,
  .n_rb_dl = MACEMU_DEFAULT_N_RB,
  .bler_params_dir = "openair2/MAC_EMULATOR/bler_curves/dl",
  .bler_params_dir_ul = "openair2/MAC_EMULATOR/bler_curves/ul",
};

/* Most recent real UL operating point per UE. This is deliberately emulator
 * state: the macemu_oracle scheduler policy reads it as perfect knowledge. */
typedef struct {
  bool valid;
  double tx_power_dbm;
  uint16_t start_prb;
  uint16_t num_prbs;
  uint8_t n_layers;
  uint8_t tpmi;
} macemu_ul_operating_point_t;
static macemu_ul_operating_point_t macemu_last_ul_grant[MACEMU_MAX_UES];

/* ---- Tap profile lookup ---- */

const macemu_tap_profile_t *macemu_find_tap_profile(const char *name)
{
  for (size_t i = 0; i < NUM_BUILTIN_TAP_PROFILES; i++)
    if (strcasecmp(builtin_tap_profiles[i].name, name) == 0)
      return &builtin_tap_profiles[i];
  return NULL;
}

/* ---- Jakes fader (uses shared jakes_fader.h) ---- */

static void macemu_fader_init(macemu_jakes_fader_t *f, const macemu_tap_profile_t *tp,
                              double f_d, uint32_t seed)
{
  memset(f, 0, sizeof(*f));

  for (int l = 0; l < tp->n_taps; l++)
    f->delays_ns[l] = tp->delays_ns[l];

  /* Compute normalized linear powers from dB tap profile */
  double powers_lin[JAKES_MAX_TAPS], total = 0;
  for (int l = 0; l < tp->n_taps; l++) {
    powers_lin[l] = pow(10.0, tp->powers_dB[l] / 10.0);
    total += powers_lin[l];
  }
  for (int l = 0; l < tp->n_taps; l++)
    powers_lin[l] /= total;

  bool is_twotap = (strncasecmp(tp->name, "TWO-TAP", 7) == 0);
  jakes_fader_init(&f->jakes, tp->n_taps, powers_lin, is_twotap, f_d, seed);

  /* Precompute time-invariant per-(subcarrier, tap) phase factors.
   * Same formula as the original inner loop in jakes_compute_sc_power;
   * the CIR varies per call (time-dependent) but the phase factors are
   * fixed once delays + SCS are set. Result is bit-exact identical to
   * the on-the-fly computation. ~180 KB per UE at 106 PRBs / 9 taps. */
  const double delta_f = macemu_chan.scs_hz;
  const int n_sc_total = macemu_chan.n_rb_dl * 12;
  const int k_center = macemu_chan.n_rb_dl * 6;
  f->phase_table = malloc((size_t)n_sc_total * tp->n_taps * sizeof(double complex));
  AssertFatal(f->phase_table, "[MACEMU CHAN] phase_table malloc failed (n_sc=%d, n_taps=%d)\n",
              n_sc_total, tp->n_taps);
  for (int k_abs = 0; k_abs < n_sc_total; k_abs++) {
    int k = k_abs - k_center;
    for (int l = 0; l < tp->n_taps; l++) {
      double phase = -2.0 * M_PI * k * (f->delays_ns[l] * 1e-9) * delta_f;
      f->phase_table[(size_t)k_abs * tp->n_taps + l] = cexp(I * phase);
    }
  }
  f->phase_table_n_sc = n_sc_total;
  f->phase_table_n_taps = tp->n_taps;

  f->initialized = true;
}

/* Per-PRG channel estimate for SRS reporting.
 *
 * Two modes controlled by macemu_chan.srs_single_sample:
 *
 * false (default): Geometric mean of |H|² over all comb positions in the PRG.
 *   More principled — captures the true average channel quality including deep
 *   fades. Geometric mean in dB = arithmetic mean of per-SC SNR in dB.
 *
 * true (rfsim-matching): Single H(f) sample at the first subcarrier of each PRG.
 *   Matches rfsim L1's fill_srs_channel_matrix() which picks one interpolated
 *   sample per PRG for the FAPI IQ report. Less accurate but reproduces rfsim's
 *   scheduler behavior exactly.
 */

static double jakes_compute_srs_prg(const macemu_jakes_fader_t *f,
                                    const double complex *cir,
                                    uint16_t srs_start_rb,
                                    uint16_t num_prgs, uint16_t prg_size,
                                    int K_TC,
                                    c16_t *channel_matrix)
{
  /* Two-pass: compute all h_mag/phase first, then normalize to prevent
   * int16_t overflow.  With multipath, |H| at constructive peaks can
   * exceed 1.0 (up to sqrt(n_taps) for equal-power taps), so the naive
   * h_mag * 32767 overflows and corrupts the SRS energy ordering. */
  double h_mags[num_prgs];
  double phases[num_prgs];
  double max_h_mag = 0;

  /* Hot path on slot thread (64 UEs × periodic SRS ≈ 4 kHz SRS rate).
   * Use the precomputed phase_table (set up by macemu_fader_init) so the
   * inner loop is plain complex MACs, no cexp(). phase_table is indexed
   * by k_abs ∈ [0, n_rb_dl * 12) — i.e., the absolute subcarrier
   * index in [0, n_sc_total), not the DC-centered k used in the freq-
   * domain formula. The center offset is already baked into the table.
   * Identical numerics to the on-the-fly cexp computation. */
  const int n_taps = f->jakes.n_taps;
  const double complex *pt = f->phase_table;

  if (macemu_chan.srs_single_sample) {
    /* rfsim-matching mode: evaluate H(f) at the first subcarrier of each PRG.
     * Matches fill_srs_channel_matrix() in phy_procedures_nr_gNB.c which steps
     * through subcarrier_abs += prg_size * 12 per PRG. */
    for (int pI = 0; pI < num_prgs; pI++) {
      int abs_rb = srs_start_rb + pI * prg_size;
      int k_abs = abs_rb * 12;
      const double complex *pt_row = pt + (size_t)k_abs * n_taps;
      double complex H = 0;
      for (int l = 0; l < n_taps; l++)
        H += cir[l] * pt_row[l];
      h_mags[pI] = cabs(H);
      phases[pI] = carg(H);
      if (h_mags[pI] > max_h_mag)
        max_h_mag = h_mags[pI];
    }
  } else {
    /* Default: geometric mean of |H|² over all comb positions in the PRG. */
    const int sc_per_prb = 12 / K_TC;

    for (int pI = 0; pI < num_prgs; pI++) {
      double sum_ln_h2 = 0;
      double sum_phase = 0;
      int n_sc = 0;

      for (int rb = 0; rb < prg_size; rb++) {
        int abs_rb = srs_start_rb + pI * prg_size + rb;
        for (int c = 0; c < sc_per_prb; c++) {
          int k_abs = abs_rb * 12 + K_TC * c + K_TC / 2;
          const double complex *pt_row = pt + (size_t)k_abs * n_taps;
          double complex H = 0;
          for (int l = 0; l < n_taps; l++)
            H += cir[l] * pt_row[l];
          double h2 = creal(H) * creal(H) + cimag(H) * cimag(H);
          sum_ln_h2 += h2 > 1e-30 ? log(h2) : log(1e-30);
          sum_phase += carg(H);
          n_sc++;
        }
      }

      double h2_geo = exp(sum_ln_h2 / n_sc);
      h_mags[pI] = sqrt(h2_geo);
      phases[pI] = sum_phase / n_sc;
      if (h_mags[pI] > max_h_mag)
        max_h_mag = h_mags[pI];
    }
  }

  /* Scale so that max |channel_matrix| = 32767 (no overflow) */
  double scale = max_h_mag > 1e-10 ? 32767.0 / max_h_mag : 32767.0;
  for (int pI = 0; pI < num_prgs; pI++) {
    channel_matrix[pI].r = (int16_t)(h_mags[pI] * cos(phases[pI]) * scale);
    channel_matrix[pI].i = (int16_t)(h_mags[pI] * sin(phases[pI]) * scale);
  }

  return max_h_mag;
}

/* Per-subcarrier |H|² for all 12 subcarriers in each PRB.
 * Output array must hold num_prbs * 12 elements.
 * This is what physically determines BLER — coded bits span all subcarriers.
 *
 * H(k,t) = sum_l cir[l](t) * exp(-j·2π·k·τ[l]·Δf)
 *
 * The exp(...) factor is time-invariant once delays + SCS are fixed at
 * fader init, so it lives in f->phase_table (see macemu_fader_init).
 * Inner loop becomes plain complex MACs — no cexp(). Bit-exact same H. */
static void jakes_compute_sc_power(const macemu_jakes_fader_t *f,
                                   const double complex *cir,
                                   uint16_t start_prb, uint16_t num_prbs,
                                   double *h_sq_out)
{
  const int n_taps = f->jakes.n_taps;
  const double complex *pt = f->phase_table;

  for (int p = 0; p < num_prbs; p++) {
    for (int sc = 0; sc < 12; sc++) {
      int k_abs = (start_prb + p) * 12 + sc;
      const double complex *pt_row = pt + (size_t)k_abs * n_taps;
      double complex H = 0;
      for (int l = 0; l < n_taps; l++)
        H += cir[l] * pt_row[l];
      h_sq_out[p * 12 + sc] = creal(H) * creal(H) + cimag(H) * cimag(H);
    }
  }
}

/* ---- Richards BLER ---- */

/* Load per-PRB Richards params from rb{N}/table{T}_params.csv.
 * Falls back to single-file table{T}_params.csv (legacy: one curve for all PRBs). */
static int load_richards_params(const char *dir, int dir_idx, int table_idx)
{
  if (dir_idx < 0 || dir_idx >= MACEMU_N_DIR
      || table_idx < 0 || table_idx >= MACEMU_MAX_MCS_TABLES)
    return -1;

  const char *dir_label = (dir_idx == MACEMU_DIR_DL) ? "DL" : "UL";

  int total = 0;
  int prb_min = MACEMU_MAX_PRB + 1, prb_max = 0;

  /* Try per-PRB directories: rb1/, rb2/, ..., rb106/ */
  for (int nprb = 1; nprb <= MACEMU_MAX_PRB; nprb++) {
    char path[512];
    snprintf(path, sizeof(path), "%s/rb%d/table%d_params.csv", dir, nprb, table_idx);

    FILE *f = fopen(path, "r");
    if (!f) continue;

    char line[256];
    if (!fgets(line, sizeof(line), f)) { fclose(f); continue; } /* skip header */

    int count = 0;
    while (fgets(line, sizeof(line), f)) {
      int mcs; double a, b, c, rmse;
      if (sscanf(line, "%d;%lf;%lf;%lf;%lf", &mcs, &a, &b, &c, &rmse) == 5
          && mcs >= 0 && mcs < MACEMU_MAX_MCS) {
        macemu_chan.bler_params[dir_idx][table_idx][nprb][mcs] =
            (macemu_richards_params_t){a, b, c, true};
        count++;
      }
    }
    fclose(f);
    if (count > 0) {
      total += count;
      if (nprb < prb_min) prb_min = nprb;
      if (nprb > prb_max) prb_max = nprb;
    }
  }

  if (total > 0) {
    macemu_chan.bler_params_loaded[dir_idx][table_idx] = true;
    macemu_chan.bler_prb_min[dir_idx][table_idx] = prb_min;
    macemu_chan.bler_prb_max[dir_idx][table_idx] = prb_max;
    LOG_I(MAC, "[MACEMU CHAN] Loaded %s per-PRB Richards params: %d entries, "
          "nPRB %d..%d, table %d from '%s'\n",
          dir_label, total, prb_min, prb_max, table_idx, dir);
    return total;
  }

  /* Fallback: single table{T}_params.csv → apply to all PRB counts */
  char path[512];
  snprintf(path, sizeof(path), "%s/table%d_params.csv", dir, table_idx);
  FILE *f = fopen(path, "r");
  if (!f) {
    LOG_W(MAC, "[MACEMU CHAN] Cannot open %s BLER params '%s'\n", dir_label, path);
    return -1;
  }

  char line[256];
  if (!fgets(line, sizeof(line), f)) { fclose(f); return -1; }

  int count = 0;
  while (fgets(line, sizeof(line), f)) {
    int mcs; double a, b, c, rmse;
    if (sscanf(line, "%d;%lf;%lf;%lf;%lf", &mcs, &a, &b, &c, &rmse) == 5
        && mcs >= 0 && mcs < MACEMU_MAX_MCS) {
      /* Same params for all PRB counts */
      for (int nprb = 1; nprb <= MACEMU_MAX_PRB; nprb++)
        macemu_chan.bler_params[dir_idx][table_idx][nprb][mcs] =
            (macemu_richards_params_t){a, b, c, true};
      count++;
    }
  }
  fclose(f);
  macemu_chan.bler_params_loaded[dir_idx][table_idx] = (count > 0);
  macemu_chan.bler_prb_min[dir_idx][table_idx] = 1;
  macemu_chan.bler_prb_max[dir_idx][table_idx] = MACEMU_MAX_PRB;
  LOG_I(MAC, "[MACEMU CHAN] Loaded %s Richards params (single file, all PRBs) "
        "for %d MCS from '%s'\n", dir_label, count, path);
  return count;
}

static double richards_bler(double snr_db, const macemu_richards_params_t *p)
{
  double x = p->a * (snr_db - p->b);
  x = fmin(fmax(x, -50.0), 50.0);
  return pow(1.0 + exp(x), -p->c);
}

/* ---- Link budget ---- */

static double thermal_noise_per_sc_dbm(void)
{
  return 10.0 * log10(K_BOLTZMANN * TEMPERATURE_K * macemu_chan.scs_hz) + 30.0;
}

static double current_pathloss_delta_db(void)
{
  if (macemu_chan.pathloss_swing_db == 0.0 || macemu_chan.pathloss_period_s <= 0.0)
    return 0.0;
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  const double now_s = ts.tv_sec + ts.tv_nsec * 1e-9;
  return macemu_chan.pathloss_swing_db * sin(2.0 * M_PI * now_s / macemu_chan.pathloss_period_s);
}

static double compute_dl_snr_avg_linear(const macemu_ue_channel_t *ue)
{
  int n_sc = macemu_chan.n_rb_dl * 12;
  double snr_db = macemu_chan.gnb.tx_power_dbm - 10.0 * log10((double)n_sc)
                + macemu_chan.gnb.antenna_gain_dbi
                + ue->antenna_gain_dbi
                - (ue->pathloss_db + current_pathloss_delta_db())
                - thermal_noise_per_sc_dbm()
                - macemu_chan.ue_noise_figure_db;
  return pow(10.0, snr_db / 10.0);
}

static double compute_ul_snr_avg_linear(const macemu_ue_channel_t *ue,
                                        double tx_power_dbm, int num_prbs)
{
  int n_sc = num_prbs * 12;
  if (n_sc <= 0) n_sc = 12;
  double snr_db = tx_power_dbm - 10.0 * log10((double)n_sc)
                + ue->antenna_gain_dbi
                + macemu_chan.gnb.antenna_gain_dbi
                - (ue->pathloss_db + current_pathloss_delta_db())
                - thermal_noise_per_sc_dbm()
                - macemu_chan.gnb.noise_figure_db;
  return pow(10.0, snr_db / 10.0);
}

/* EESM β values per MCS for NR MCS Table 1 (TS 38.214 Table 5.1.3.1-1).
 * Source: Lagen et al. 2020, "New Radio Physical Layer Abstraction for
 * System-Level Simulations of 5G Networks", arXiv:2001.10309, Table II.
 * Calibrated against NR-compliant LLS over TDL-A + TDL-D, delay spreads
 * 30-316 ns, 30/60 kHz SCS.  β is in linear SNR units. */
static const double eesm_beta_table1[MACEMU_MAX_MCS] = {
  /* QPSK   MCS  0- 9 */ 1.60, 1.61, 1.63, 1.65, 1.67, 1.70, 1.73, 1.76, 1.79, 1.82,
  /* 16QAM  MCS 10-16 */ 3.97, 4.27, 4.71, 5.16, 5.66, 6.16, 6.50,
  /* 64QAM  MCS 17-28 */ 9.95, 10.97, 12.92, 14.96, 17.06, 19.33, 21.85,
                         24.51, 27.14, 29.94, 32.05, 34.28
};

/* EESM: map frequency-selective per-subcarrier SNRs to effective flat-channel SNR.
 *
 *   SNR_eff = -β · ln( (1/N) · Σ exp(-SNR_k / β) )
 *
 * where SNR_k = snr_avg · |H_k|² (linear) and β is MCS-dependent.
 *
 * Numerical stability via log-sum-exp: exp(-SNR_k/β) underflows when SNR_k/β
 * is large; shifting by max(-SNR_k/β) keeps all exponentials in [exp(-Δ), 1].
 */
static double compute_snr_eff_db(const double *h_sq, int n_sc,
                                 double snr_avg_linear, int mcs)
{
  /* Linear-mean mode: SNR_eff = snr_avg * mean(|H_k|²).
   * Bypasses EESM β — useful when Lagen TDL-fitted β values give
   * pessimistic BLER on rich-multipath channels like EPA. */
  if (macemu_chan.use_linear_mean_snr) {
    double mean_h2 = 0;
    for (int k = 0; k < n_sc; k++) mean_h2 += h_sq[k];
    mean_h2 /= n_sc;
    double snr_eff_linear = snr_avg_linear * mean_h2;
    return (snr_eff_linear > 0) ? 10.0 * log10(snr_eff_linear) : -50.0;
  }

  double beta = eesm_beta_table1[mcs];

  /* x_k = -SNR_k / β  (all non-positive, more negative for high SNR_k) */
  double x_max = -INFINITY;
  for (int k = 0; k < n_sc; k++) {
    double x_k = -(snr_avg_linear * h_sq[k]) / beta;
    if (x_k > x_max) x_max = x_k;
  }

  double sum_shifted = 0;
  for (int k = 0; k < n_sc; k++) {
    double x_k = -(snr_avg_linear * h_sq[k]) / beta;
    sum_shifted += exp(x_k - x_max);
  }

  /* ln(mean(exp(x_k))) = x_max + ln(sum_shifted / N) */
  double log_mean = x_max + log(sum_shifted / n_sc);
  double snr_eff_linear = -beta * log_mean;
  if (snr_eff_linear <= 0)
    return -50.0;
  return 10.0 * log10(snr_eff_linear);
}

/* Intermittent-mobility time warp: channel time advances only while the UE
 * is moving (schedule generated in macemu_channel_init).  Identity for
 * non-intermittent UEs.  Applied ONCE at each outermost public per-UE
 * channel entry point (block_error, generate_srs, CSI/CQI, CFR, per-RB
 * PUSCH SINR report) so all consumers see one consistent trajectory.
 * NOTE: a function that delegates to another warping entry point must NOT
 * warp again. */
static double macemu_warp_time(uint8_t ue_id, double t)
{
  if (ue_id >= MACEMU_MAX_UES)
    return t;
  const macemu_ue_channel_t *uc = &macemu_chan.ue_channels[ue_id];
  const int n = uc->n_warp_ep;
  if (n == 0)
    return t;
  int lo = 0, hi = n - 1;
  while (lo < hi) {
    const int mid = (lo + hi + 1) >> 1;
    if (uc->warp_t[mid] <= t)
      lo = mid;
    else
      hi = mid - 1;
  }
  return uc->warp_tau[lo]
         + (t - uc->warp_t[lo]) * (uc->warp_moving[lo] ? 1.0 : uc->warp_pause_rate);
}

/* ---- Public API ---- */

int macemu_channel_init(const char *yaml_path)
{
  memset(macemu_chan.ue_channels, 0, sizeof(macemu_chan.ue_channels));
  memset(macemu_chan.ue_faders, 0, sizeof(macemu_chan.ue_faders));
  memset(macemu_last_ul_grant, 0, sizeof(macemu_last_ul_grant));
  macemu_chan.num_pl_models = 0;
  macemu_chan.num_fading_profiles = 0;
  /* Default reciprocity_alpha = 1.0 (perfect calibration). YAML may override. */
  macemu_chan.reciprocity_alpha = 1.0;
  macemu_chan.initialized = true;

  if (!yaml_path || yaml_path[0] == '\0') {
    LOG_I(MAC, "[MACEMU CHAN] No channel config — perfect channel for all UEs\n");
    return 0;
  }

  if (macemu_channel_parse_yaml(yaml_path) < 0) {
    LOG_E(MAC, "[MACEMU CHAN] YAML parse failed — falling back to perfect channel\n");
    return -1;
  }

  /* Seed per-UE PRNG for thread-safe BLER coin flip */
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    uint32_t s = 0xDEADBEEF ^ ((uint32_t)i * 0x1337 + 1);
    macemu_chan.ue_channels[i].prng_state = s ? s : 1;
  }

  /* Initialize Jakes faders */
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    const macemu_fading_profile_t *fp = macemu_chan.ue_channels[i].fading;
    if (!fp || !fp->tap_profile) continue;

    double f_d = fp->doppler_hz >= 0 ? fp->doppler_hz : 5.0;
    /* Use YAML-configured channel_seed if set (for rfsim parity); otherwise
     * fall back to a per-UE default seed. */
    uint32_t seed = (fp->channel_seed != 0) ? fp->channel_seed
                                            : 0x12345678 + (uint32_t)i;
    macemu_fader_init(&macemu_chan.ue_faders[i], fp->tap_profile, f_d, seed);
    LOG_D(MAC, "[MACEMU CHAN] UE %d: %s fader %s, f_d=%.1f Hz\n",
          i, macemu_chan.ue_faders[i].jakes.deterministic ? "deterministic" : "Jakes",
          fp->tap_profile->name, f_d);
  }

  /* Intermittent-mobility schedules: per-UE move/pause epoch tables driving
   * the time warp (channel time advances only while moving).  Pause ~
   * truncated Pareto(beta, min, max) [Rhee et al. ToN'11; Song et al.
   * NatPhys'10 beta=0.8]; move ~ Exp(move_mean_s) clamped [5, 600] s.
   * Deterministic per UE: both gNB and UE processes derive identical
   * schedules from the shared yaml. */
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    macemu_ue_channel_t *uc = &macemu_chan.ue_channels[i];
    const macemu_fading_profile_t *fp = uc->fading;
    uc->n_warp_ep = 0;
    if (!fp || !fp->intermittent)
      continue;
    const double beta = fp->pause_beta > 0 ? fp->pause_beta : 0.8;
    const double pmin = fp->pause_min_s > 0 ? fp->pause_min_s : 30.0;
    const double pmax = fp->pause_max_s > pmin ? fp->pause_max_s : 300.0;
    const double mmean = fp->move_mean_s > 0 ? fp->move_mean_s : 60.0;
    /* Pauses are frozen (rate 0) unless pause_doppler_hz>0, in which case the
     * channel keeps evolving during pauses at pause_doppler_hz, realized as a
     * slowed warp rate relative to the moving (doppler_hz) trajectory. */
    const double pause_rate = (fp->pause_doppler_hz > 0.0 && fp->doppler_hz > 0.0)
                                  ? fp->pause_doppler_hz / fp->doppler_hz
                                  : 0.0;
    uc->warp_pause_rate = pause_rate;
    uint32_t rng = 0xA5C3D700u ^ (2654435761u * (uint32_t)(i + 1));
    double t = 0.0, tau = 0.0;
    int moving = 0; /* attach while paused */
    while (uc->n_warp_ep < MACEMU_MAX_WARP_EP && t < 2000.0) {
      const int e = uc->n_warp_ep++;
      uc->warp_t[e] = t;
      uc->warp_tau[e] = tau;
      uc->warp_moving[e] = (uint8_t)moving;
      rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
      const double u = ((rng & 0xFFFFFF) + 1) / 16777218.0;
      double dur;
      if (moving) {
        dur = -mmean * log(u);
        if (dur < 5.0) dur = 5.0;
        if (dur > 600.0) dur = 600.0;
        tau += dur;
      } else {
        const double a = pow(pmin / pmax, beta);
        dur = pmin * pow(1.0 - u * (1.0 - a), -1.0 / beta);
        tau += pause_rate * dur; /* 0 when frozen */
      }
      t += dur;
      moving = !moving;
    }
    LOG_W(MAC, "[WARP] ue=%d epochs=%d first: %s %.0f-%.0fs, %s %.0f-%.0fs, %s %.0f-...\n",
          i, uc->n_warp_ep,
          uc->warp_moving[0] ? "MOVE" : "pause", uc->warp_t[0], uc->n_warp_ep > 1 ? uc->warp_t[1] : 2000.0,
          uc->n_warp_ep > 1 && uc->warp_moving[1] ? "MOVE" : "pause", uc->n_warp_ep > 1 ? uc->warp_t[1] : 0.0,
          uc->n_warp_ep > 2 ? uc->warp_t[2] : 2000.0,
          uc->n_warp_ep > 2 && uc->warp_moving[2] ? "MOVE" : "pause", uc->n_warp_ep > 2 ? uc->warp_t[2] : 0.0);
  }

  /* Load Richards BLER params — separate DL and UL directories. */
  const char *env_dir_dl = getenv("MACEMU_BLER_PARAMS_DIR");
  if (env_dir_dl && env_dir_dl[0])
    strncpy(macemu_chan.bler_params_dir, env_dir_dl,
            sizeof(macemu_chan.bler_params_dir) - 1);
  const char *env_dir_ul = getenv("MACEMU_BLER_PARAMS_DIR_UL");
  if (env_dir_ul && env_dir_ul[0])
    strncpy(macemu_chan.bler_params_dir_ul, env_dir_ul,
            sizeof(macemu_chan.bler_params_dir_ul) - 1);
  for (int t = 0; t < MACEMU_MAX_MCS_TABLES; t++) {
    load_richards_params(macemu_chan.bler_params_dir,    MACEMU_DIR_DL, t);
    load_richards_params(macemu_chan.bler_params_dir_ul, MACEMU_DIR_UL, t);
  }

  /* SRS noise: env var override (e.g., MACEMU_SRS_NOISE=1) */
  const char *env_srs = getenv("MACEMU_SRS_NOISE");
  if (env_srs && (env_srs[0] == '1' || strcasecmp(env_srs, "true") == 0))
    macemu_chan.srs_noise_enabled = true;
  if (macemu_chan.srs_noise_enabled)
    LOG_I(MAC, "[MACEMU CHAN] SRS estimation noise ENABLED (a=%.1f, no power control)\n", SRS_NOISE_A);

  /* Log link budget summary */
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[i];
    if (!ue->has_channel) continue;
    double dl = 10.0 * log10(compute_dl_snr_avg_linear(ue));
    double ul = 10.0 * log10(compute_ul_snr_avg_linear(ue, 23.0, macemu_chan.n_rb_dl));
    LOG_D(MAC, "[MACEMU CHAN] UE %d: PL=%.1f dB → DL SNR=%.1f dB, UL SNR=%.1f dB (P_CMAX, %d RBs)\n",
          i, ue->pathloss_db, dl, ul, macemu_chan.n_rb_dl);
  }

  return 0;
}

double macemu_channel_get_pathloss(uint8_t ue_id)
{
  if (!macemu_chan.initialized || ue_id >= MACEMU_MAX_UES)
    return 0.0;
  const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
  return ue->has_channel ? ue->pathloss_db + current_pathloss_delta_db() : 0.0;
}

double macemu_channel_get_dl_snr_db(uint8_t ue_id)
{
  if (!macemu_chan.initialized || ue_id >= MACEMU_MAX_UES)
    return 100.0; /* no channel model: perfect link */
  const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
  if (!ue->has_channel)
    return 100.0;
  return 10.0 * log10(compute_dl_snr_avg_linear(ue));
}

double macemu_channel_get_ul_snr_db(uint8_t ue_id, double tx_power_dbm, int num_prbs)
{
  if (!macemu_chan.initialized || ue_id >= MACEMU_MAX_UES)
    return 40.0; /* no channel model → perfect */
  const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
  if (!ue->has_channel)
    return 40.0;
  double snr_linear = compute_ul_snr_avg_linear(ue, tx_power_dbm, num_prbs);
  return 10.0 * log10(snr_linear);
}

/* ---- RF chain reciprocity mismatch ---- */

/* Deterministic xorshift32 — same as cdl_channel.c so phase realizations
 * are reproducible. Local copy keeps macemu_channel.c independent of
 * cdl_channel.c's internal helpers. */
static inline uint32_t rf_xorshift32(uint32_t *s)
{
  uint32_t x = *s ? *s : 0xABCDEF01u;
  x ^= x << 13; x ^= x >> 17; x ^= x << 5;
  *s = x;
  return x;
}

static inline double rf_uniform_minus_plus(uint32_t *s, double width)
{
  /* Uniform on [-width, width). */
  const double u = (double)rf_xorshift32(s) / 4294967296.0;
  return (u * 2.0 - 1.0) * width;
}

void macemu_channel_init_rf_mismatch(int n_gnb_rx, int n_ue_rx)
{
  if (n_gnb_rx < 1 || n_ue_rx < 1) return;
  if (n_gnb_rx > MACEMU_MAX_GNB_ANTENNAS) n_gnb_rx = MACEMU_MAX_GNB_ANTENNAS;
  if (n_ue_rx  > MACEMU_MAX_UE_ANTENNAS)  n_ue_rx  = MACEMU_MAX_UE_ANTENNAS;

  const double alpha = macemu_chan.reciprocity_alpha;
  const double phi_max = (1.0 - alpha) * M_PI;

  /* Fast path: perfect reciprocity → all phases zero, D_rx = I. */
  if (phi_max <= 0.0) {
    for (int g = 0; g < MACEMU_MAX_GNB_ANTENNAS; g++)
      macemu_chan.gnb_rx_rf_phase[g] = 1.0 + 0.0 * I;
    for (int i = 0; i < MACEMU_MAX_UES; i++)
      for (int u = 0; u < MACEMU_MAX_UE_ANTENNAS; u++)
        macemu_chan.ue_channels[i].ue_rx_rf_phase[u] = 1.0 + 0.0 * I;
    LOG_I(MAC, "[MACEMU CHAN] RF mismatch tables: perfect reciprocity (alpha=1.0)\n");
    return;
  }

  uint32_t rng = 0xAFB1CE11u;
  /* gNB RX phases — global, shared across all UEs. */
  for (int g = 0; g < MACEMU_MAX_GNB_ANTENNAS; g++) {
    if (g < n_gnb_rx) {
      const double phi = rf_uniform_minus_plus(&rng, phi_max);
      macemu_chan.gnb_rx_rf_phase[g] = cos(phi) + I * sin(phi);
    } else {
      macemu_chan.gnb_rx_rf_phase[g] = 1.0 + 0.0 * I;
    }
  }
  /* Per-UE RX phases. */
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    for (int u = 0; u < MACEMU_MAX_UE_ANTENNAS; u++) {
      if (u < n_ue_rx) {
        const double psi = rf_uniform_minus_plus(&rng, phi_max);
        macemu_chan.ue_channels[i].ue_rx_rf_phase[u] = cos(psi) + I * sin(psi);
      } else {
        macemu_chan.ue_channels[i].ue_rx_rf_phase[u] = 1.0 + 0.0 * I;
      }
    }
  }
  LOG_I(MAC, "[MACEMU CHAN] RF mismatch tables initialized: alpha=%.3f, "
             "phi_max=±%.1f deg, %d gNB-RX + %d UE-RX phases per UE\n",
        alpha, phi_max * 180.0 / M_PI, n_gnb_rx, n_ue_rx);
}

/* ---- CDL per-UE state init / free ---- */

void macemu_channel_init_cdl_states(int n_tx, int n_rx)
{
  if (n_tx < 1 || n_rx < 1) return;

  int n_cdl_ues = 0;
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    macemu_ue_channel_t *uc = &macemu_chan.ue_channels[i];
    if (!uc->has_channel || !uc->fading || !uc->fading->is_cdl) continue;

    const cdl_table_t *table = macemu_cdl_table(uc->fading->cdl_profile);
    if (!table) {
      LOG_E(MAC, "[MACEMU CHAN] UE %d: CDL-%c table not implemented yet, skipping\n",
            i, uc->fading->cdl_profile);
      continue;
    }

    /* The MIMO BLER path (mimo_bler_snr_eff_db in this file) samples H
     * once per PRB at the PRB-center SC, relying on intra-PRB channel
     * coherence. That assumption holds when the coherence BW is wider
     * than ~half a PRB.
     *
     *   coherence_BW ≈ 1 / (2π · DS)
     *
     * At DS = 300 ns: coherence_BW ≈ 530 kHz ≈ 1.5 PRBs at 30 kHz SCS
     * — within a PRB, |H(f)| can rotate by ~36°, still small enough
     * that the center-SC sample is representative. Above 300 ns this
     * breaks down: intra-PRB phase rotation > 60° and the per-PRB
     * SINR diverges from the true per-PRB-averaged value, biasing
     * BLER → OLLA → MCS selection.
     *
     * Rather than silently degrading, fail loudly. To raise the cap,
     * extend mimo_bler_snr_eff_db to per-SC accumulation (12× the
     * BLER worker cost). For now, our validated channel set
     * (CDL-A/B/C/D at typical UMa/UMi DS ≤ 300 ns) stays within
     * spec. */
    AssertFatal(uc->fading->delay_spread_ns <= 300.0,
                "[MACEMU CHAN] UE %d delay_spread_ns=%.1f > 300 ns. The MIMO BLER "
                "per-PRB-center-SC approximation only holds while coherence_BW > ~0.5 "
                "PRB (DS ≤ 300 ns at 30 kHz SCS). Reduce delay_spread_ns or extend "
                "mimo_bler_snr_eff_db in macemu_channel.c to per-SC accumulation.\n",
                i, uc->fading->delay_spread_ns);

    uc->cdl_state = malloc(sizeof(macemu_cdl_state_t));
    AssertFatal(uc->cdl_state != NULL, "[MACEMU CHAN] malloc cdl_state failed\n");

    /* Per-UE seed: profile's channel_seed (if set) + UE id, else default. */
    uint32_t seed = uc->fading->channel_seed
                      ? uc->fading->channel_seed + (uint32_t)i
                      : 0xCD100001u + (uint32_t)i;

    int rc = macemu_cdl_state_init(uc->cdl_state, table,
                                    uc->fading->delay_spread_ns,
                                    uc->fading->doppler_hz,
                                    n_tx, n_rx, seed);
    AssertFatal(rc == 0, "[MACEMU CHAN] macemu_cdl_state_init failed for UE %d\n", i);

    /* Build per-SC phase + outer-product tables so per-SC channel queries
     * for CSI, SRS, and BLER hit cached values instead of recomputing
     * cos/sin per cluster per SC.
     * Same caching pattern the legacy scalar Jakes path already uses. */
    const int n_sc = macemu_chan.n_rb_dl * 12;
    const int f_dc_sc = n_sc / 2; /* centered BWP: middle SC = DC */
    rc = macemu_cdl_state_build_sc_tables(uc->cdl_state, n_sc,
                                          macemu_chan.scs_hz, f_dc_sc);
    AssertFatal(rc == 0, "[MACEMU CHAN] cdl sc tables build failed for UE %d\n", i);

    /* One-shot sanity log for the first CDL UE: snapshot H[n_rx x n_tx] at
     * t=0, PRB=center, then 2x2 Hermitian eigendecomp of H*H^H. Eigenvalues
     * are the squared singular values; condition (dB) flags rank-deficient
     * channels (high cond ⇒ effectively rank-1 even though H has 2 rows). */
    if (n_cdl_ues == 0 && n_rx == 2) {
      double _Complex H[8]; /* up to 2x4 */
      macemu_cdl_compute_h_prb(uc->cdl_state, 0.0, 0.0, H);
      double _Complex M[4];
      for (int r = 0; r < 2; r++)
        for (int c = 0; c < 2; c++) {
          double _Complex acc = 0;
          for (int t = 0; t < n_tx; t++)
            acc += H[r * n_tx + t] * conj(H[c * n_tx + t]);
          M[r * 2 + c] = acc;
        }
      const double tr  = creal(M[0]) + creal(M[3]);
      const double det = creal(M[0]) * creal(M[3])
                       - creal(M[1]) * creal(M[1])
                       - cimag(M[1]) * cimag(M[1]);
      double disc = tr * tr - 4.0 * det;
      if (disc < 0.0) disc = 0.0;
      disc = sqrt(disc);
      const double l1 = 0.5 * (tr + disc);
      const double l2 = 0.5 * (tr - disc);
      LOG_D(MAC, "[MACEMU CHAN] UE %d CDL-%c sanity (H[2x%d] at t=0, PRB=ctr): "
                 "eig=[%.3f, %.3f], cond=%.1f dB\n",
            i, uc->fading->cdl_profile, n_tx, l1, l2,
            10.0 * log10(l1 / fmax(l2, 1e-12)));
    }
    n_cdl_ues++;
  }
  if (n_cdl_ues > 0)
    LOG_I(MAC, "[MACEMU CHAN] CDL states initialized for %d UEs (n_tx=%d n_rx=%d)\n",
          n_cdl_ues, n_tx, n_rx);
}

void macemu_channel_free_cdl_states(void)
{
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    macemu_cdl_state_t *s = macemu_chan.ue_channels[i].cdl_state;
    if (!s) continue;
    macemu_cdl_state_free(s);
    free(s);
    macemu_chan.ue_channels[i].cdl_state = NULL;
  }
}

/* CQI index → equivalent MCS (Table 1).
 *
 * Derived once from OAI's get_mcs_from_cqi(mcs_table=0, cqi_table=0, cqi_idx):
 * find the lowest MCS index in TS 38.214 Table 5.1.3.1-1 whose (Qm, code-rate)
 * matches the CQI's spectral-efficiency target.  Hardcoded here so that
 * macemu_channel.c doesn't pull in NR_MAC_gNB headers (this file is also
 * compiled into the UE softmodem). */
static const uint8_t cqi_to_mcs_table1[16] = {
  /* CQI  0: out of range (treated as "BLER never ≤ 10%") */ 0,
  /* CQI  1: QPSK   78/1024 */ 0,
  /* CQI  2: QPSK  120/1024 */ 0,
  /* CQI  3: QPSK  193/1024 */ 2,
  /* CQI  4: QPSK  308/1024 */ 4,
  /* CQI  5: QPSK  449/1024 */ 6,
  /* CQI  6: QPSK  602/1024 */ 8,
  /* CQI  7: 16QAM 378/1024 */ 11,
  /* CQI  8: 16QAM 490/1024 */ 13,
  /* CQI  9: 16QAM 616/1024 */ 15,
  /* CQI 10: 64QAM 466/1024 */ 18,
  /* CQI 11: 64QAM 567/1024 */ 20,
  /* CQI 12: 64QAM 666/1024 */ 22,
  /* CQI 13: 64QAM 772/1024 */ 24,
  /* CQI 14: 64QAM 873/1024 */ 26,
  /* CQI 15: 64QAM 948/1024 */ 28,
};

/* Coarse link-budget SNR → CQI (table 1). Used when there is no per-SC
 * fading channel to run EESM over — i.e. a flat unit-gain channel
 * (nofading / no fading profile). Mirrors the inline ladders used by the
 * no-BLER-curves and SISO-CDL paths. */
static inline uint8_t snr_db_to_cqi_table1(double snr_db)
{
  int s = (int)floor(snr_db);
  if      (s <=  0) return 0;
  else if (s <=  2) return 4;
  else if (s <=  5) return 6;
  else if (s <=  9) return 8;
  else if (s <= 12) return 10;
  else if (s <= 15) return 11;
  else if (s <= 18) return 13;
  else              return 15;
}

/* Profile counters for macemu_channel_compute_dl_cqi_table1 latency.
 * Histogram bins map call duration to <1, <5, <10, <50, <100, <500, <1000, ≥1000 µs. */
static struct {
  uint64_t calls;
  uint64_t sum_ns;
  uint64_t max_ns;
  uint64_t hist_us[8];
} cqi_prof = {0};

static inline uint64_t cqi_now_ns(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void cqi_prof_record(uint64_t dt_ns)
{
  cqi_prof.calls++;
  cqi_prof.sum_ns += dt_ns;
  if (dt_ns > cqi_prof.max_ns) cqi_prof.max_ns = dt_ns;
  uint64_t us = dt_ns / 1000ULL;
  int bin;
  if      (us <    1) bin = 0;
  else if (us <    5) bin = 1;
  else if (us <   10) bin = 2;
  else if (us <   50) bin = 3;
  else if (us <  100) bin = 4;
  else if (us <  500) bin = 5;
  else if (us < 1000) bin = 6;
  else                bin = 7;
  cqi_prof.hist_us[bin]++;
}

void macemu_channel_get_cqi_compute_prof(uint64_t *calls,
                                         uint64_t *sum_ns,
                                         uint64_t *max_ns,
                                         uint64_t hist_us[8])
{
  if (calls)  *calls  = cqi_prof.calls;
  if (sum_ns) *sum_ns = cqi_prof.sum_ns;
  if (max_ns) *max_ns = cqi_prof.max_ns;
  if (hist_us) memcpy(hist_us, cqi_prof.hist_us, sizeof(cqi_prof.hist_us));
  /* Reset on read */
  cqi_prof.calls = 0;
  cqi_prof.sum_ns = 0;
  cqi_prof.max_ns = 0;
  memset(cqi_prof.hist_us, 0, sizeof(cqi_prof.hist_us));
}

uint8_t macemu_channel_compute_dl_cqi_table1(uint8_t ue_id, double time_s)
{
  time_s = macemu_warp_time(ue_id, time_s);
  if (!macemu_chan.initialized || ue_id >= MACEMU_MAX_UES)
    return 15;
  const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
  if (!ue->has_channel)
    return 15;

  uint64_t t0 = cqi_now_ns();

  /* Snapshot the Jakes channel at time_s and compute |H_k|² over the full BWP.
   * This is the same machinery macemu_channel_block_error uses, so the BLER
   * we look up below is coherent with the BLER the scheduler will actually
   * experience for the equivalent MCS. */
  macemu_jakes_fader_t *f = &macemu_chan.ue_faders[ue_id];
  double complex cir[MACEMU_MAX_TAPS];
  jakes_fader_evaluate(&f->jakes, time_s, cir);

  const int n_sc = macemu_chan.n_rb_dl * 12;
  static double h_sq[MACEMU_MAX_PRB * 12];  /* not thread-safe — single slot thread */
  jakes_compute_sc_power(f, cir, 0, macemu_chan.n_rb_dl, h_sq);

  const double snr_avg_linear = compute_dl_snr_avg_linear(ue);
  if (snr_avg_linear <= 0) {
    cqi_prof_record(cqi_now_ns() - t0);
    return 0;
  }

  /* Flat channel (nofading / no fading profile): the Jakes fader is never
   * initialized (n_taps==0), so jakes_compute_sc_power leaves h_sq all-zero.
   * The EESM loop below would then see snr_eff_linear==0 for every candidate,
   * fall through, and return 0 — which the gNB maps to the MCS-9 "invalid
   * CQI" fallback, pinning DL throughput regardless of the real SNR. Treat it
   * as a unit-gain flat channel and map the link-budget SNR straight to CQI,
   * the same way UL link adaptation already uses the measured SNR. */
  if (f->jakes.n_taps == 0) {
    cqi_prof_record(cqi_now_ns() - t0);
    return snr_db_to_cqi_table1(10.0 * log10(snr_avg_linear));
  }

  /* Clamp PRB count to the loaded Richards-curve range, like block_error does. */
  int nprb_idx = macemu_chan.n_rb_dl;
  const int prb_min = macemu_chan.bler_prb_min[MACEMU_DIR_DL][0];
  const int prb_max = macemu_chan.bler_prb_max[MACEMU_DIR_DL][0];
  if (prb_max > 0) {
    if (nprb_idx < prb_min) nprb_idx = prb_min;
    if (nprb_idx > prb_max) nprb_idx = prb_max;
  } else {
    /* No BLER curves loaded — fall back to the link-budget-only path so we
     * still report a sensible CQI rather than 0 across the board. */
    double snr_db = 10.0 * log10(snr_avg_linear);
    int snr_db_int = (int)floor(snr_db);
    uint8_t cqi;
    if      (snr_db_int <=  0) cqi = 0;
    else if (snr_db_int <=  2) cqi = 4;
    else if (snr_db_int <=  5) cqi = 6;
    else if (snr_db_int <=  9) cqi = 8;
    else if (snr_db_int <= 12) cqi = 10;
    else if (snr_db_int <= 15) cqi = 11;
    else if (snr_db_int <= 18) cqi = 13;
    else                       cqi = 15;
    cqi_prof_record(cqi_now_ns() - t0);
    return cqi;
  }

  /* Iterate candidates 15→1: for each, compute EESM with that MCS's β,
   * look up Richards BLER, accept the highest CQI whose BLER ≤ 0.1. */
  for (int cqi = 15; cqi >= 1; cqi--) {
    const int mcs = cqi_to_mcs_table1[cqi];
    if (mcs >= MACEMU_MAX_MCS) continue;
    const double beta = eesm_beta_table1[mcs];
    if (beta <= 0) continue;

    const macemu_richards_params_t *p =
        &macemu_chan.bler_params[MACEMU_DIR_DL][0][nprb_idx][mcs];
    if (!p->valid) continue;

    /* EESM with log-sum-exp shift (same numerics as compute_snr_eff_db) */
    double x_max = -INFINITY;
    for (int k = 0; k < n_sc; k++) {
      double x_k = -(snr_avg_linear * h_sq[k]) / beta;
      if (x_k > x_max) x_max = x_k;
    }
    double sum_shifted = 0;
    for (int k = 0; k < n_sc; k++) {
      double x_k = -(snr_avg_linear * h_sq[k]) / beta;
      sum_shifted += exp(x_k - x_max);
    }
    const double log_mean = x_max + log(sum_shifted / n_sc);
    const double snr_eff_linear = -beta * log_mean;
    if (snr_eff_linear <= 0) continue;
    const double snr_eff_db = 10.0 * log10(snr_eff_linear);

    const double bler = richards_bler(snr_eff_db, p);
    if (bler <= 0.1) {
      cqi_prof_record(cqi_now_ns() - t0);
      return (uint8_t)cqi;
    }
  }

  cqi_prof_record(cqi_now_ns() - t0);
  return 0;
}

int16_t macemu_channel_compute_dl_rsrp_dbm(uint8_t ue_id)
{
  if (!macemu_chan.initialized || ue_id >= MACEMU_MAX_UES)
    return 0;
  const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
  if (!ue->has_channel)
    return 0;
  int n_sc = macemu_chan.n_rb_dl * 12;
  /* RSRP is the linear-average power of a single resource element carrying
   * the reference signal — i.e. per-SC TX power minus path loss, plus
   * antenna gains. CSI-RS power offset vs. PDSCH is left at 0 here. */
  double rsrp_db = macemu_chan.gnb.tx_power_dbm - 10.0 * log10((double)n_sc)
                 + macemu_chan.gnb.antenna_gain_dbi
                 + ue->antenna_gain_dbi
                 - ue->pathloss_db;
  if (rsrp_db >  32767.0) rsrp_db =  32767.0;
  if (rsrp_db < -32768.0) rsrp_db = -32768.0;
  return (int16_t)lround(rsrp_db);
}

/* Capacity-based rank rule hysteresis. Pick rank-2 only if its capacity
 * exceeds rank-1 by this margin (bits/s/Hz). Avoids flapping when the
 * two ranks are within a hair of each other. */
#define MACEMU_CSI_RANK_HYSTERESIS 0.2

/* PMI codebook reference — populated once at gNB init via
 * macemu_channel_set_pmi_codebook(). Reused directly from OAI's
 * init_DL_MIMO_codebook output so we don't reimplement the spec
 * equations. We only need a few metadata values to decode the chosen
 * pm_idx back to (i11, i12, i13, i2) for UCI packing. */
static struct {
  const nfapi_nr_pm_pdu_t *pmi_pdu;     /* base of the per-rank concatenated list */
  int rank_offset[4];                   /* pm_idx where rank L starts (L=1..4) */
  int rank_size[4];                     /* codeword count per rank (L=1..4) */
  int max_layers;
  int N1;
  int N2;
  int O1;
  int O2;
  bool initialized;
} g_pmi_book;

void macemu_channel_set_pmi_codebook(const nfapi_nr_pm_list_t *list,
                                      const int *precoding_matrix_size,
                                      int max_layers,
                                      int N1, int N2)
{
  if (!list || list->num_pm_idx == 0 || max_layers <= 0) {
    g_pmi_book.initialized = false;
    return;
  }
  g_pmi_book.pmi_pdu = list->pmi_pdu;
  g_pmi_book.max_layers = max_layers > 4 ? 4 : max_layers;
  g_pmi_book.N1 = N1;
  g_pmi_book.N2 = N2;
  /* Match OAI's init_DL_MIMO_codebook conventions: O1 = 4 if total ports
   * > 2 (always true for our 4-port scope), O2 = 4 if N2 > 1. */
  const int n_ant = N1 * N2 * 2;
  g_pmi_book.O1 = n_ant > 2 ? 4 : 1;
  g_pmi_book.O2 = N2 > 1 ? 4 : 1;

  /* The pmi list is laid out: [pm_idx=0: identity reserved][rank-1 block][rank-2 block]... */
  int offset = 1;
  for (int L = 0; L < g_pmi_book.max_layers; L++) {
    g_pmi_book.rank_offset[L] = offset;
    g_pmi_book.rank_size[L]   = precoding_matrix_size[L];
    offset += precoding_matrix_size[L];
  }
  g_pmi_book.initialized = true;
  LOG_I(MAC, "[MACEMU CHAN] PMI codebook hooked: rank1=%d rank2=%d N1=%d N2=%d O1=%d O2=%d\n",
        g_pmi_book.rank_size[0],
        g_pmi_book.max_layers >= 2 ? g_pmi_book.rank_size[1] : 0,
        N1, N2, g_pmi_book.O1, g_pmi_book.O2);
}

/* Decode lay_index → (i11, i12, i13, i2) for the chosen rank.
 * Inverse of the formula in gNB_scheduler_primitives.c:214.
 * Returns the (i11, i12, i13, i2) tuple as bit-packed pmi_x1/pmi_x2
 * following the bit layout OAI's get_pm_index expects:
 *   pmi_x1 = (i11 << (i12_bits + i13_bits)) | (i12 << i13_bits) | i13
 *   pmi_x2 = i2
 *
 * For our 4-port (N1=2, N2=1) case the bit widths come from
 * set_bitlen_size_singlepanel (nr_mac_common.c:4447–4521):
 *   rank-1: i11=3 bits, i12=0, i13=0, i2=2 bits
 *   rank-2: i11=3 bits, i12=0, i13=1 bit, i2=1 bit
 */
static void pm_idx_to_xfields(int pm_idx, int layers,
                               uint8_t *pmi_x1_out, uint8_t *pmi_x2_out)
{
  *pmi_x1_out = 0;
  *pmi_x2_out = 0;
  if (!g_pmi_book.initialized || layers < 1 || layers > g_pmi_book.max_layers)
    return;

  const int N1 = g_pmi_book.N1;
  const int N2 = g_pmi_book.N2;
  const int O1 = g_pmi_book.O1;
  const int O2 = g_pmi_book.O2;
  int K1, K2;
  /* Match get_K1_K2 in config.c:79 for our scope (N1=2, N2=1). */
  if (layers == 1) {
    K1 = 1; K2 = 1;
  } else {
    K2 = (N2 == 1) ? 1 : 2;
    if (N2 == N1 || N1 == 2) K1 = 2;
    else if (N2 == 1)         K1 = 4;
    else                       K1 = 3;
  }
  const int max_i2 = (layers == 1) ? 4 : 2;

  int lay = pm_idx - g_pmi_book.rank_offset[layers - 1];
  if (lay < 0 || lay >= g_pmi_book.rank_size[layers - 1])
    return;

  /* Reverse the nested-loop ordering from precoding_weigths_generation
   * (config.c:133–186): outer loops k2, k1, mm (i12), ll (i11), nn (i2).
   * Inverse: peel off i2 (innermost), then i11, then i12, then k1, k2. */
  const int i2 = lay % max_i2;        lay /= max_i2;
  const int i11 = lay % (N1 * O1);    lay /= (N1 * O1);
  const int i12 = lay % (N2 * O2);    lay /= (N2 * O2);
  const int k1  = lay % K1;           lay /= K1;
  const int k2  = lay;                /* k2 ∈ [0, K2); guaranteed by sizing */
  (void)k2;

  /* For layers==2, N1=2, N2=1: k1 maps directly to i13 (see
   * get_k1_k2_indices in gNB_scheduler_primitives.c:115-150 case 2). */
  int i13 = 0;
  if (layers >= 2 && N2 == 1)
    i13 = k1;

  /* Bit widths matching set_bitlen_size_singlepanel for our (N1=2, N2=1,
   * codebook_mode=1) shape. */
  int i11_bits = 3; /* ceil(log2(N1*O1)) = ceil(log2(8)) */
  int i12_bits = 0; /* N2==1 ⇒ log2(1) = 0 */
  int i13_bits = (layers >= 2 && N2 == 1) ? 1 : 0;

  /* OAI decodes x1 in order i13 (LSB), i12, i11 (MSB). Pack the same way. */
  uint32_t x1 = i13;
  x1 |= ((uint32_t)i12) << i13_bits;
  x1 |= ((uint32_t)i11) << (i13_bits + i12_bits);
  *pmi_x1_out = (uint8_t)x1;
  *pmi_x2_out = (uint8_t)i2;
  (void)i11_bits;
}

/* Convert a c16_t precoding weight (scaled by SHRT_MAX in
 * convert_precoder_weight) back to a unit-norm double complex value. */
static inline double _Complex c16_to_cdouble(c16_t w)
{
  return ((double)w.r + I * (double)w.i) / 32767.0;
}

void macemu_channel_compute_wb_csi(uint8_t ue_id, double time_s,
                                    macemu_csi_t *csi_out)
{
  time_s = macemu_warp_time(ue_id, time_s);
  csi_out->ri = 1;
  csi_out->eig_wb[0] = 0.0;
  csi_out->eig_wb[1] = 0.0;
  csi_out->snr_avg_db = -INFINITY;
  csi_out->cqi = 0;  /* 0 = "not computed" sentinel; caller falls back to legacy path */
  csi_out->pmi_x1 = 0;
  csi_out->pmi_x2 = 0;
  csi_out->subband_count = 0;
  csi_out->subband_rank2_count = 0;
  csi_out->subband_max_contig_r2 = 0;

  if (!macemu_chan.initialized || ue_id >= MACEMU_MAX_UES)
    return;
  const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
  if (!ue->has_channel) {
    /* Ideal radio (no channel model): there is no H matrix to derive CSI
     * from, so report the ideal cell's CSI directly — CQI 15 and full rank
     * within the configured gNB/UE layer caps (an identity channel has
     * perfectly orthogonal layers). PMI stays 0: decode is perfect by
     * construction, so the precoder choice is immaterial. */
    int ideal_rank = macemu_chan.nb_antennas_tx;
    if (ideal_rank > MACEMU_UE_ANTENNA_PORTS)
      ideal_rank = MACEMU_UE_ANTENNA_PORTS;
    if (ideal_rank > macemu_chan.max_dl_mimo_layers)
      ideal_rank = macemu_chan.max_dl_mimo_layers;
    if (ideal_rank < 1)
      ideal_rank = 1;
    csi_out->cqi = 15;
    csi_out->ri = (uint8_t)ideal_rank;
    return;
  }

  const double snr_lin = compute_dl_snr_avg_linear(ue);
  if (snr_lin <= 0)
    return;
  csi_out->snr_avg_db = 10.0 * log10(snr_lin);

  /* Non-CDL UEs (legacy Jakes/TDL with scalar |H|²): treat as rank-1.
   * The trace of the (1×1) "channel" is just E[|H|²], and we don't have
   * the per-port complex matrix needed for rank-2. */
  if (ue->cdl_state == NULL) {
    return;
  }
  const macemu_cdl_state_t *cdl = ue->cdl_state;
  const int n_tx = cdl->n_tx;
  const int n_rx = cdl->n_rx;
  if (n_rx == 1) {
    /* SISO (1-RX UE on CDL channel): no per-layer SINR — just emit a
     * scalar SNR-based CQI so the gNB scheduler doesn't fall back to
     * MCS 9. The legacy compute_dl_cqi_table1 path reads from
     * ue_faders[] which isn't initialized for CDL UEs, so without
     * this branch SISO CDL UEs produce CQI=0 → "invalid cqi_idx 0,
     * default to MCS 9" → DL stuck at ~14 Mbps/UE. RI stays 1, PMI 0. */
    const double snr_db = csi_out->snr_avg_db;
    int snr_int = (int)floor(snr_db);
    uint8_t cqi;
    if      (snr_int <=  0) cqi = 0;
    else if (snr_int <=  2) cqi = 4;
    else if (snr_int <=  5) cqi = 6;
    else if (snr_int <=  9) cqi = 8;
    else if (snr_int <= 12) cqi = 10;
    else if (snr_int <= 15) cqi = 11;
    else if (snr_int <= 18) cqi = 13;
    else                    cqi = 15;
    csi_out->cqi = cqi;
    csi_out->ri = 1;
    return;
  }
  if (n_rx != 2) {
    /* Phase-1 scope: 2-RX UEs only beyond SISO. 4-RX would need a
     * 4×4 eigendecomp and is out of scope here. */
    return;
  }
  const int max_layers = macemu_chan.max_dl_mimo_layers;
  const int rank_cap = (max_layers < n_rx) ? max_layers : n_rx;

  /* Hoist Jakes envelope evaluation once per call (frequency-flat), then
   * fold the per-cluster Doppler bias into alpha_eff[] (also time-only).
   * After this, the per-SC inner loop in compute_h_sc is pure table
   * lookups + complex muladd — no cos/sin. */
  double _Complex alpha[JAKES_MAX_TAPS];
  jakes_fader_evaluate(&cdl->fader, time_s, alpha);
  double _Complex alpha_eff[JAKES_MAX_TAPS];
  for (int c = 0; c < cdl->n_clusters; c++) {
    const double dop = 2.0 * M_PI * cdl->doppler_bias_hz[c] * time_s;
    alpha_eff[c] = alpha[c] * (cos(dop) + I * sin(dop));
  }

  /* Full-BWP PRB walk:
   *   - accumulate M_wb = Σ_k H_k H_k^H (for wideband RI selection)
   *   - store per-sample (m00, m11, m01) for the CQI EESM step
   *   - store the full per-sample H matrix for the PMI codebook search
   * 2x2 Hermitian per sample: m00, m11 real ≥ 0, m01 complex (m10 = conj).
   * Per-sample H is n_rx × n_tx complex, row-major. */
  const int n_rb = macemu_chan.n_rb_dl;
  AssertFatal(n_rb > 0 && n_rb <= MACEMU_MAX_PRB,
              "wb_csi supports 1..%d PRBs, configured N_RB_DL=%d\n",
              MACEMU_MAX_PRB, n_rb);
  double per_sample_m00[MACEMU_MAX_PRB], per_sample_m11[MACEMU_MAX_PRB];
  double _Complex per_sample_m01[MACEMU_MAX_PRB];
  /* Per-sample H matrices: [sample][r * n_tx + t]. Sized for max 2x4. */
  double _Complex per_sample_H[MACEMU_MAX_PRB][8];
  double m00_wb = 0.0, m11_wb = 0.0;
  double _Complex m01_wb = 0.0;
  int n_samples = 0;
  for (int rb = 0; rb < n_rb; rb++) {
    /* Per-PRB HH^H averaged over all 12 SCs in the PRB. This is
     * "subband-of-1-PRB" granularity — the finest scheduling unit
     * available to a PRB-allocating scheduler. The CQI worker absorbs
     * the 12-SC-per-PRB cost; the slot thread is unaffected. */
    double acc00 = 0.0, acc11 = 0.0;
    double _Complex acc01 = 0.0;
    double _Complex H_sc[8];

    for (int sc_off = 0; sc_off < 12; sc_off++) {
      const int sc = rb * 12 + sc_off;
      macemu_cdl_compute_h_sc(cdl, alpha_eff, time_s, sc, H_sc);
      for (int t = 0; t < n_tx; t++) {
        const double _Complex h0 = H_sc[0 * n_tx + t];
        const double _Complex h1 = H_sc[1 * n_tx + t];
        acc00 += creal(h0) * creal(h0) + cimag(h0) * cimag(h0);
        acc11 += creal(h1) * creal(h1) + cimag(h1) * cimag(h1);
        acc01 += h0 * conj(h1);
      }
      /* Save the PRB-center SC's H matrix for the PMI search. */
      if (sc_off == 6)
        memcpy(per_sample_H[n_samples], H_sc, sizeof(H_sc));
    }
    /* PRB-average over 12 SCs. */
    acc00 /= 12.0;
    acc11 /= 12.0;
    acc01 /= 12.0;

    per_sample_m00[n_samples] = acc00;
    per_sample_m11[n_samples] = acc11;
    per_sample_m01[n_samples] = acc01;
    m00_wb += acc00;
    m11_wb += acc11;
    m01_wb += acc01;
    n_samples++;
  }
  if (n_samples == 0)
    return;
  const double m00_avg = m00_wb / n_samples;
  const double m11_avg = m11_wb / n_samples;
  const double _Complex m01_avg = m01_wb / n_samples;

  /* Wideband 2×2 Hermitian eigenvalues of the *averaged* per-PRB Gram —
   * kept only for the eig_wb diagnostic field. NOT used for the wideband
   * RI decision (see below for why). */
  const double tr_wb  = m00_avg + m11_avg;
  const double det_wb = m00_avg * m11_avg
                        - (creal(m01_avg) * creal(m01_avg) + cimag(m01_avg) * cimag(m01_avg));
  double disc_wb = tr_wb * tr_wb - 4.0 * det_wb;
  if (disc_wb < 0.0) disc_wb = 0.0;
  disc_wb = sqrt(disc_wb);
  double l1 = 0.5 * (tr_wb + disc_wb);
  double l2 = 0.5 * (tr_wb - disc_wb);
  if (l2 < 0.0) l2 = 0.0;
  csi_out->eig_wb[0] = l1;
  csi_out->eig_wb[1] = l2;

  /* Wideband RI: per-PRB capacity vote across PRBs (matches OAI L1's
   * nr_csi_rs_ri_estimation in csi_rx.c which votes per-subcarrier on
   * Gram conditional-number).  The previous formula
   *      ri = (log2(1+λ_avg·γ/2)·2 > log2(1+λ_avg·γ)) ? 2 : 1
   * applied a single-channel capacity formula to the AVERAGED Gram
   * eigenvalues. A wideband transmission's capacity is
   *      C_L = Σ_k Σ_{l=1..L} log2(1 + σ_l²(k)·γ/L)
   * (sum of per-PRB log-capacities), NOT
   *      log2(1 + λ(avg-Gram)·γ/L).
   * The averaged-Gram form over-states the small eigenvalue (Jensen on
   * concave log) and biases rank-2 selection — visible as macemu picking
   * RI=2 even on channels where NO per-PRB Gram supports rank-2.
   *
   * Loop body below was already computing the per-PRB rank-2 vote
   * (sample_r2) for the subband_rank2_count diagnostic; we now reuse
   * those votes to drive the wideband RI by majority. */
  double sample_l1[MACEMU_MAX_PRB], sample_l2[MACEMU_MAX_PRB];
  int n_samples_rank2_capable = 0;
  /* Track longest contiguous run of rank-2-favorable PRBs. PDSCH
   * allocations are contiguous, so only this run is schedulable as a
   * single rank-2 TB. cur_run resets on any rank-1 PRB. */
  int cur_run = 0, max_run = 0;
  for (int i = 0; i < n_samples; i++) {
    const double tr_i  = per_sample_m00[i] + per_sample_m11[i];
    const double det_i = per_sample_m00[i] * per_sample_m11[i]
                         - (creal(per_sample_m01[i]) * creal(per_sample_m01[i])
                            + cimag(per_sample_m01[i]) * cimag(per_sample_m01[i]));
    double disc_i = tr_i * tr_i - 4.0 * det_i;
    if (disc_i < 0.0) disc_i = 0.0;
    disc_i = sqrt(disc_i);
    sample_l1[i] = 0.5 * (tr_i + disc_i);
    sample_l2[i] = 0.5 * (tr_i - disc_i);
    if (sample_l2[i] < 0.0) sample_l2[i] = 0.0;
    /* Per-PRB capacity comparison + hysteresis. */
    bool sample_r2 = false;
    if (rank_cap >= 2 && sample_l2[i] > 0.0) {
      const double c1_i = log2(1.0 + sample_l1[i] * snr_lin);
      const double c2_i = log2(1.0 + sample_l1[i] * snr_lin * 0.5)
                        + log2(1.0 + sample_l2[i] * snr_lin * 0.5);
      if (c2_i > c1_i + MACEMU_CSI_RANK_HYSTERESIS) {
        n_samples_rank2_capable++;
        sample_r2 = true;
      }
    }
    if (sample_r2) {
      cur_run++;
      if (cur_run > max_run) max_run = cur_run;
    } else {
      cur_run = 0;
    }
  }
  csi_out->subband_rank2_count = (n_samples_rank2_capable > 255) ? 255 : (uint8_t)n_samples_rank2_capable;
  csi_out->subband_count = (n_samples > 255) ? 255 : (uint8_t)n_samples;
  csi_out->subband_max_contig_r2 = (max_run > 255) ? 255 : (uint8_t)max_run;

  /* Wideband RI = strict majority of per-PRB rank-2 votes (>= 50%+1).
   * Ties go to rank-1 (conservative). Matches OAI L1 csi_rx.c majority
   * vote pattern across subcarriers. */
  int ri = (rank_cap >= 2 && 2 * n_samples_rank2_capable > n_samples) ? 2 : 1;
  csi_out->ri = ri;

  /* ---- Per-rank CQI via EESM over per-sample per-layer SNRs ----
   *
   * For the chosen RI, per-sample λ_r(k) is the eigenvalue of H_k H_k^H
   * for layer r ∈ [0, RI). Per-layer per-sample SNR with equal power
   * split:
   *   SNR_{r,k} = λ_r(k) · snr_avg / RI
   * EESM pools these as if they were N_samples × RI independent
   * resource samples:
   *   SNR_eff(β) = -β · log((1/(N·RI)) · Σ_k Σ_r exp(-SNR_{r,k} / β))
   * Same shape the legacy compute_dl_cqi_table1 uses, generalized to
   * multi-layer with the per-rank power split. We then run the same
   * 15→1 CQI search: highest CQI whose equivalent-MCS Richards BLER
   * is ≤ 10%.
   *
   * No BLER curves loaded → fall back to flat link-budget CQI ladder,
   * matching compute_dl_cqi_table1's behaviour. */
  int nprb_idx = n_rb;
  const int prb_min = macemu_chan.bler_prb_min[MACEMU_DIR_DL][0];
  const int prb_max = macemu_chan.bler_prb_max[MACEMU_DIR_DL][0];
  if (prb_max > 0) {
    if (nprb_idx < prb_min) nprb_idx = prb_min;
    if (nprb_idx > prb_max) nprb_idx = prb_max;
  } else {
    /* No BLER curves loaded: flat-SNR CQI ladder. */
    const double snr_db = csi_out->snr_avg_db;
    int snr_int = (int)floor(snr_db);
    uint8_t cqi;
    if      (snr_int <=  0) cqi = 0;
    else if (snr_int <=  2) cqi = 4;
    else if (snr_int <=  5) cqi = 6;
    else if (snr_int <=  9) cqi = 8;
    else if (snr_int <= 12) cqi = 10;
    else if (snr_int <= 15) cqi = 11;
    else if (snr_int <= 18) cqi = 13;
    else                    cqi = 15;
    csi_out->cqi = cqi;
    return;
  }

  /* Sweep CQI candidates 15→1, pick the highest whose equivalent MCS
   * gives Richards BLER ≤ 10%.  Per-sample eigenvalues (sample_l1,
   * sample_l2) were computed above as part of the wideband RI vote. */
  const int n_eesm_samples = n_samples * ri;
  const double snr_per_layer = snr_lin / (double)ri;
  uint8_t chosen_cqi = 0;
  for (int cqi = 15; cqi >= 1; cqi--) {
    const int mcs = cqi_to_mcs_table1[cqi];
    if (mcs >= MACEMU_MAX_MCS) continue;
    const double beta = eesm_beta_table1[mcs];
    if (beta <= 0) continue;
    const macemu_richards_params_t *p =
        &macemu_chan.bler_params[MACEMU_DIR_DL][0][nprb_idx][mcs];
    if (!p->valid) continue;

    /* EESM with log-sum-exp shift. */
    double x_max = -INFINITY;
    for (int i = 0; i < n_samples; i++) {
      const double x1 = -(sample_l1[i] * snr_per_layer) / beta;
      if (x1 > x_max) x_max = x1;
      if (ri == 2) {
        const double x2 = -(sample_l2[i] * snr_per_layer) / beta;
        if (x2 > x_max) x_max = x2;
      }
    }
    double sum_shifted = 0.0;
    for (int i = 0; i < n_samples; i++) {
      sum_shifted += exp(-(sample_l1[i] * snr_per_layer) / beta - x_max);
      if (ri == 2)
        sum_shifted += exp(-(sample_l2[i] * snr_per_layer) / beta - x_max);
    }
    const double log_mean = x_max + log(sum_shifted / n_eesm_samples);
    const double snr_eff_linear = -beta * log_mean;
    if (snr_eff_linear <= 0) continue;
    const double snr_eff_db = 10.0 * log10(snr_eff_linear);
    const double bler = richards_bler(snr_eff_db, p);
    if (bler <= 0.1) {
      chosen_cqi = (uint8_t)cqi;
      break;
    }
  }
  csi_out->cqi = chosen_cqi;

  /* ---- PMI codebook search (4-port Type-I single-panel) ----
   *
   * Reuses OAI's pre-built pmi_list from init_DL_MIMO_codebook (handed
   * in via macemu_channel_set_pmi_codebook). For each codeword in the
   * chosen rank's pm_idx range, capacity metric:
   *
   *   rank-1: Σ_k log(1 + snr · |H_k · w|²)
   *   rank-2: Σ_k log-det(I₂ + (snr/2) · (H_k W)ᴴ (H_k W))
   *
   * det of 2×2 Hermitian M = (HW)ᴴ HW:
   *   det(I + α·M) = 1 + α·tr(M) + α²·det(M)
   *
   * Pick the pm_idx maximizing the sum across samples, then decode
   * back to (i11, i12, i13, i2) packed into pmi_x1/pmi_x2 the way
   * the gNB scheduler expects (gNB_scheduler_primitives.c:196-216). */
  if (!g_pmi_book.initialized || ri < 1 || ri > g_pmi_book.max_layers) {
    csi_out->pmi_x1 = 0;
    csi_out->pmi_x2 = 0;
    return;
  }
  const int rank_idx = ri - 1;
  const int pmi_start = g_pmi_book.rank_offset[rank_idx];
  const int pmi_count = g_pmi_book.rank_size[rank_idx];
  const double snr_per_layer_pmi = snr_lin / (double)ri;

  double best_metric = -INFINITY;
  int    best_pm_idx = pmi_start;
  for (int idx = 0; idx < pmi_count; idx++) {
    const int pm_idx = pmi_start + idx;
    const nfapi_nr_pm_pdu_t *pm = &g_pmi_book.pmi_pdu[pm_idx];
    if (pm->num_ant_ports != n_tx || pm->numLayers != ri)
      continue; /* sanity: skip malformed entries */

    /* Convert this codeword's weights from c16_t to double complex.
     * Layout in OAI: weights[layer][port] = W[port,layer] of the
     * spec's L×P precoding matrix. We store W as [port][layer] for
     * the matmul below. */
    double _Complex W[8][2]; /* up to n_tx=8, n_layers=2 */
    for (int L = 0; L < ri; L++)
      for (int P = 0; P < n_tx; P++)
        W[P][L] = c16_to_cdouble(pm->weights[L][P]);

    /* Accumulate capacity over per-sample H matrices. */
    double cap = 0.0;
    for (int s = 0; s < n_samples; s++) {
      const double _Complex *Hs = per_sample_H[s];

      /* HW = H × W, shape n_rx × ri. For 2×4 H and ri ≤ 2: 4 entries. */
      double _Complex HW[2][2] = {{0}};
      for (int r = 0; r < n_rx; r++) {
        for (int L = 0; L < ri; L++) {
          double _Complex acc = 0;
          for (int t = 0; t < n_tx; t++)
            acc += Hs[r * n_tx + t] * W[t][L];
          HW[r][L] = acc;
        }
      }

      if (ri == 1) {
        const double hw_sq = creal(HW[0][0]) * creal(HW[0][0])
                           + cimag(HW[0][0]) * cimag(HW[0][0])
                           + creal(HW[1][0]) * creal(HW[1][0])
                           + cimag(HW[1][0]) * cimag(HW[1][0]);
        cap += log(1.0 + snr_per_layer_pmi * hw_sq);
      } else {
        /* M = (HW)ᴴ × HW, 2×2 Hermitian. */
        const double m00 = creal(HW[0][0]) * creal(HW[0][0]) + cimag(HW[0][0]) * cimag(HW[0][0])
                         + creal(HW[1][0]) * creal(HW[1][0]) + cimag(HW[1][0]) * cimag(HW[1][0]);
        const double m11 = creal(HW[0][1]) * creal(HW[0][1]) + cimag(HW[0][1]) * cimag(HW[0][1])
                         + creal(HW[1][1]) * creal(HW[1][1]) + cimag(HW[1][1]) * cimag(HW[1][1]);
        const double _Complex m01 = conj(HW[0][0]) * HW[0][1]
                                  + conj(HW[1][0]) * HW[1][1];
        const double tr = m00 + m11;
        const double dt = m00 * m11
                          - (creal(m01) * creal(m01) + cimag(m01) * cimag(m01));
        /* det(I + α·M) = 1 + α·tr + α²·det */
        const double det_eye_plus_alphaM = 1.0
            + snr_per_layer_pmi * tr
            + snr_per_layer_pmi * snr_per_layer_pmi * dt;
        if (det_eye_plus_alphaM > 0.0)
          cap += log(det_eye_plus_alphaM);
      }
    }
    if (cap > best_metric) {
      best_metric = cap;
      best_pm_idx = pm_idx;
    }
  }
  pm_idx_to_xfields(best_pm_idx, ri, &csi_out->pmi_x1, &csi_out->pmi_x2);
}

/* RI distribution counters — accumulated by the CQI worker via
 * macemu_channel_csi_dist_accumulate(), read + reset by the slot thread's
 * macemu_channel_log_csi_distribution(). Atomic so the worker and slot
 * thread don't need a mutex.
 *
 * Eigenvalue sums use uint64_t fixed-point (linear value × 1e6) because
 * atomic_double isn't portable; the resolution is plenty for diagnostic
 * means and saturates well above any realistic eigenvalue. */
static _Atomic uint64_t csi_dist_calls = 0;
static _Atomic uint64_t csi_dist_rank2 = 0;
static _Atomic uint64_t csi_dist_sum_l1_u = 0; /* λ_1 × 1e6, summed */
static _Atomic uint64_t csi_dist_sum_l2_u = 0;
/* PMI distribution: pmi_x1 is 3-4 bits, so 16-entry histogram bins it
 * directly. pmi_x2 fits in 2 bits so 4-entry bins. Worker increments
 * with relaxed atomics; slot thread reads + resets via exchange. */
static _Atomic uint64_t csi_dist_pmi_x1_hist[16];
static _Atomic uint64_t csi_dist_pmi_x2_hist[4];
/* Subband-vs-wideband rank gap diagnostic for SRS-driven subband
 * scheduling research:
 *  - subband_total: sum of n_samples across all calls
 *  - subband_r2:    sum of subband_rank2_count across all calls
 *  - calls_wb1:     calls where wideband ri==1 (the operating regime
 *                   where subband-aware scheduling can pay off)
 *  - subband_r2_when_wb1: subband_rank2_count summed ONLY across calls
 *                        with wideband ri==1 — the unconstrained gap
 *  - max_contig_*_when_wb1: histogram of the longest contiguous
 *    rank-2-favorable PRB run for wb=1 calls. Schedulers allocate
 *    contiguous PRBs, so this is the *schedulable* gap. Bins:
 *    0 (no run), 1-3, 4-7, 8-15, 16-31, 32+ PRBs. */
static _Atomic uint64_t csi_dist_subband_total = 0;
static _Atomic uint64_t csi_dist_subband_r2 = 0;
static _Atomic uint64_t csi_dist_calls_wb1 = 0;
static _Atomic uint64_t csi_dist_subband_total_wb1 = 0;
static _Atomic uint64_t csi_dist_subband_r2_when_wb1 = 0;
static _Atomic uint64_t csi_dist_max_contig_when_wb1_sum = 0;
static _Atomic uint64_t csi_dist_max_contig_when_wb1_max = 0;
static _Atomic uint64_t csi_dist_max_contig_hist[6]; /* 0, 1-3, 4-7, 8-15, 16-31, 32+ */
/* snr_avg_db sampled across calls. Fixed-point ×100 so atomics work. */
static _Atomic int64_t csi_dist_snr_sum_x100 = 0;
static _Atomic uint64_t csi_dist_snr_count = 0;

void macemu_channel_csi_dist_accumulate(const macemu_csi_t *csi)
{
  if (csi == NULL || csi->eig_wb[0] <= 0.0)
    return; /* non-CDL UE / no channel — skip */
  atomic_fetch_add(&csi_dist_calls, 1);
  if (csi->ri == 2)
    atomic_fetch_add(&csi_dist_rank2, 1);
  atomic_fetch_add(&csi_dist_sum_l1_u, (uint64_t)(csi->eig_wb[0] * 1e6));
  atomic_fetch_add(&csi_dist_sum_l2_u, (uint64_t)(csi->eig_wb[1] * 1e6));
  if (csi->pmi_x1 < 16)
    atomic_fetch_add(&csi_dist_pmi_x1_hist[csi->pmi_x1], 1);
  if (csi->pmi_x2 < 4)
    atomic_fetch_add(&csi_dist_pmi_x2_hist[csi->pmi_x2], 1);
  if (isfinite(csi->snr_avg_db)) {
    atomic_fetch_add(&csi_dist_snr_sum_x100, (int64_t)(csi->snr_avg_db * 100.0));
    atomic_fetch_add(&csi_dist_snr_count, 1);
  }
  atomic_fetch_add(&csi_dist_subband_total, csi->subband_count);
  atomic_fetch_add(&csi_dist_subband_r2,    csi->subband_rank2_count);
  if (csi->ri == 1) {
    atomic_fetch_add(&csi_dist_calls_wb1, 1);
    atomic_fetch_add(&csi_dist_subband_total_wb1, csi->subband_count);
    atomic_fetch_add(&csi_dist_subband_r2_when_wb1, csi->subband_rank2_count);
    const uint8_t mc = csi->subband_max_contig_r2;
    atomic_fetch_add(&csi_dist_max_contig_when_wb1_sum, mc);
    /* Track running max with CAS (no atomic_max in stdatomic). */
    uint64_t prev = atomic_load(&csi_dist_max_contig_when_wb1_max);
    while (mc > prev
           && !atomic_compare_exchange_weak(&csi_dist_max_contig_when_wb1_max, &prev, mc)) {}
    int bin = 0;
    if      (mc == 0)   bin = 0;
    else if (mc <= 3)   bin = 1;
    else if (mc <= 7)   bin = 2;
    else if (mc <= 15)  bin = 3;
    else if (mc <= 31)  bin = 4;
    else                bin = 5;
    atomic_fetch_add(&csi_dist_max_contig_hist[bin], 1);
  }
}

void macemu_channel_log_csi_distribution(void)
{
  if (!macemu_chan.initialized)
    return;

  /* Read + reset atomics — slot thread side stays cheap (just 4 atomic
   * exchanges, no per-UE compute). */
  const uint64_t calls   = atomic_exchange(&csi_dist_calls,   0);
  const uint64_t rank2   = atomic_exchange(&csi_dist_rank2,   0);
  const uint64_t sum_l1u = atomic_exchange(&csi_dist_sum_l1_u, 0);
  const uint64_t sum_l2u = atomic_exchange(&csi_dist_sum_l2_u, 0);

  if (calls == 0)
    return;

  const double sum_l1 = (double)sum_l1u / 1e6;
  const double sum_l2 = (double)sum_l2u / 1e6;
  const double mean_l1 = sum_l1 / calls;
  const double mean_l2 = sum_l2 / calls;
  const double pct_r2  = 100.0 * rank2 / calls;
  const double cond_db = 10.0 * log10(mean_l1 / fmax(mean_l2, 1e-12));
  const int64_t snr_sum   = atomic_exchange(&csi_dist_snr_sum_x100, 0);
  const uint64_t snr_count = atomic_exchange(&csi_dist_snr_count, 0);
  const double mean_snr_db = snr_count > 0 ? (double)snr_sum / 100.0 / (double)snr_count : 0.0;
  LOG_D(MAC, "[MACEMU] CSI RI dist over %lu samples: rank2=%lu (%.1f%%) "
             "mean_eig=[%.2f, %.2f] cond=%.1fdB mean_snr=%.1fdB\n",
        (unsigned long)calls, (unsigned long)rank2, pct_r2,
        mean_l1, mean_l2, cond_db, mean_snr_db);

  /* PMI distribution: read + reset bins, log the histograms. Useful for
   * verifying the codebook search actually picks a variety of beams
   * (not stuck at pmi=0). */
  uint64_t x1_bins[16], x2_bins[4];
  int distinct_x1 = 0;
  for (int i = 0; i < 16; i++) {
    x1_bins[i] = atomic_exchange(&csi_dist_pmi_x1_hist[i], 0);
    if (x1_bins[i] > 0) distinct_x1++;
  }
  for (int i = 0; i < 4; i++)
    x2_bins[i] = atomic_exchange(&csi_dist_pmi_x2_hist[i], 0);

  LOG_D(MAC, "[MACEMU] CSI PMI dist: x1[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu] "
             "(%d distinct) x2[%lu,%lu,%lu,%lu]\n",
        (unsigned long)x1_bins[0], (unsigned long)x1_bins[1],
        (unsigned long)x1_bins[2], (unsigned long)x1_bins[3],
        (unsigned long)x1_bins[4], (unsigned long)x1_bins[5],
        (unsigned long)x1_bins[6], (unsigned long)x1_bins[7],
        (unsigned long)x1_bins[8], (unsigned long)x1_bins[9],
        (unsigned long)x1_bins[10], (unsigned long)x1_bins[11],
        (unsigned long)x1_bins[12], (unsigned long)x1_bins[13],
        (unsigned long)x1_bins[14], (unsigned long)x1_bins[15],
        distinct_x1,
        (unsigned long)x2_bins[0], (unsigned long)x2_bins[1],
        (unsigned long)x2_bins[2], (unsigned long)x2_bins[3]);

  /* Subband-vs-wideband rank gap: the optimization opportunity an
   * SRS-aware scheduler could exploit. The contiguous-run stats are
   * the practically schedulable subset — only those map to a single
   * contiguous PDSCH allocation. */
  const uint64_t sb_total  = atomic_exchange(&csi_dist_subband_total, 0);
  const uint64_t sb_r2     = atomic_exchange(&csi_dist_subband_r2, 0);
  const uint64_t calls_wb1 = atomic_exchange(&csi_dist_calls_wb1, 0);
  const uint64_t sb_total_wb1 = atomic_exchange(&csi_dist_subband_total_wb1, 0);
  const uint64_t sb_r2_wb1 = atomic_exchange(&csi_dist_subband_r2_when_wb1, 0);
  const uint64_t mc_sum    = atomic_exchange(&csi_dist_max_contig_when_wb1_sum, 0);
  const uint64_t mc_max    = atomic_exchange(&csi_dist_max_contig_when_wb1_max, 0);
  uint64_t mc_hist[6];
  for (int i = 0; i < 6; i++)
    mc_hist[i] = atomic_exchange(&csi_dist_max_contig_hist[i], 0);
  if (sb_total > 0) {
    const double pct_sb_r2 = 100.0 * sb_r2 / sb_total;
    const double pct_sb_r2_wb1 = sb_total_wb1 > 0
        ? 100.0 * sb_r2_wb1 / sb_total_wb1 : 0.0;
    LOG_D(MAC, "[MACEMU] CSI subband-rank gap: %lu/%lu PRBs rank2-capable (%.1f%%); "
               "of %lu wb=1 reports, %lu/%lu PRBs favor r2 (%.1f%%) — "
               "unconstrained gap\n",
          (unsigned long)sb_r2, (unsigned long)sb_total, pct_sb_r2,
          (unsigned long)calls_wb1,
          (unsigned long)sb_r2_wb1, (unsigned long)sb_total_wb1, pct_sb_r2_wb1);
    if (calls_wb1 > 0) {
      const double mc_mean = (double)mc_sum / (double)calls_wb1;
      LOG_D(MAC, "[MACEMU] CSI contig-r2 gap when wb=1: mean=%.1f max=%lu PRBs; "
                 "hist[0,1-3,4-7,8-15,16-31,32+]=[%lu,%lu,%lu,%lu,%lu,%lu] — "
                 "schedulable rank-2 windows\n",
            mc_mean, (unsigned long)mc_max,
            (unsigned long)mc_hist[0], (unsigned long)mc_hist[1],
            (unsigned long)mc_hist[2], (unsigned long)mc_hist[3],
            (unsigned long)mc_hist[4], (unsigned long)mc_hist[5]);
    }
  }
}

void macemu_channel_generate_srs(c16_t *channel_matrix,
                                 uint16_t num_gnb_antennas,
                                 uint16_t num_ue_ports,
                                 uint16_t num_prgs,
                                 uint16_t prg_size,
                                 uint8_t ue_id,
                                 double time_s,
                                 uint16_t srs_start_rb,
                                 uint8_t comb_size)
{
  time_s = macemu_warp_time(ue_id, time_s);
  if (ue_id < MACEMU_MAX_UES && macemu_chan.ue_faders[ue_id].initialized) {
    AssertFatal(num_gnb_antennas == 1 && num_ue_ports == 1,
                "Jakes fading only supports SISO (Ng=%d, Nu=%d)\n",
                num_gnb_antennas, num_ue_ports);

    const macemu_jakes_fader_t *f = &macemu_chan.ue_faders[ue_id];
    const int K_TC = 2 << comb_size;

    double complex cir[MACEMU_MAX_TAPS];
    jakes_fader_evaluate(&f->jakes, time_s, cir);

    double max_h_mag = jakes_compute_srs_prg(f, cir, srs_start_rb, num_prgs, prg_size,
                                             K_TC, channel_matrix);

    /* --- SRS estimation noise injection --- */
    if (macemu_chan.srs_noise_enabled) {
      /* Guard: noise constant only valid for this specific configuration.
       * When parameters change, re-run nr_srssim calibration and update SRS_NOISE_A. */
      AssertFatal(!macemu_chan.srs_power_control,
                  "[MACEMU SRS] SRS power control mode not yet supported — "
                  "noise model is calibrated for hardcoded AMP=%d only\n", SRS_NOISE_AMP);
      AssertFatal(K_TC == SRS_NOISE_K_TC,
                  "[MACEMU SRS] K_TC=%d but noise calibrated for K_TC=%d\n",
                  K_TC, SRS_NOISE_K_TC);
      AssertFatal(num_prgs * prg_size == SRS_NOISE_N_RB,
                  "[MACEMU SRS] SRS BW=%d RBs but noise calibrated for %d RBs\n",
                  num_prgs * prg_size, SRS_NOISE_N_RB);
      AssertFatal(fabs(macemu_chan.scs_hz - SRS_NOISE_SCS_HZ) < 1.0,
                  "[MACEMU SRS] SCS=%.0f Hz but noise calibrated for %.0f Hz\n",
                  macemu_chan.scs_hz, SRS_NOISE_SCS_HZ);
      AssertFatal(num_ue_ports == SRS_NOISE_N_AP,
                  "[MACEMU SRS] N_ap=%d but noise calibrated for N_ap=%d\n",
                  num_ue_ports, SRS_NOISE_N_AP);

      /* Compute SRS SNR from link budget.
       * No power control: UE transmits at fixed power (matching AMP=512 in rfsim). */
      const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
      int srs_n_rb = num_prgs * prg_size;
      double snr_srs_linear = compute_ul_snr_avg_linear(ue, SRS_UE_TX_POWER_NO_PC_DBM, srs_n_rb);

      /* Noise σ per component in the c16_t domain (amplitude AMP=512):
       *   σ_real = SRS_NOISE_A / √SNR
       * Scale to macemu domain (amplitude 32767/max_h_mag):
       *   σ_macemu = σ_real × (32767 / max_h_mag) / AMP  */
      double sigma_real = SRS_NOISE_A / sqrt(snr_srs_linear);
      double sigma_macemu = sigma_real * 32767.0 / ((double)SRS_NOISE_AMP * max_h_mag);

      uint32_t *prng = &macemu_chan.ue_channels[ue_id].prng_state;
      for (int pI = 0; pI < num_prgs; pI++) {
        double nr = sigma_macemu * macemu_xorshift_randn(prng);
        double ni = sigma_macemu * macemu_xorshift_randn(prng);
        int32_t new_r = channel_matrix[pI].r + (int32_t)round(nr);
        int32_t new_i = channel_matrix[pI].i + (int32_t)round(ni);
        /* Clamp to int16 range */
        channel_matrix[pI].r = (int16_t)(new_r > 32767 ? 32767 : (new_r < -32768 ? -32768 : new_r));
        channel_matrix[pI].i = (int16_t)(new_i > 32767 ? 32767 : (new_i < -32768 ? -32768 : new_i));
      }

      LOG_D(MAC, "[MACEMU CHAN] UE %d SRS noise: SNR_srs=%.1f dB σ_macemu=%.1f max_h=%.4f\n",
            ue_id, 10.0 * log10(snr_srs_linear), sigma_macemu, max_h_mag);
    }

    LOG_D(MAC, "[MACEMU CHAN] UE %d SRS: t=%.4f start_rb=%d K_TC=%d, H[0]=(%d,%d) H[mid]=(%d,%d)\n",
          ue_id, time_s, srs_start_rb, K_TC, channel_matrix[0].r, channel_matrix[0].i,
          channel_matrix[num_prgs / 2].r, channel_matrix[num_prgs / 2].i);
    return;
  }

  /* CDL UE branch: real per-PRG channel from the CDL model, with the
   * per-gNB-RX phase mismatch applied (matches what a 5G NR gNB would
   * observe via SRS under the configured RF calibration quality —
   * reciprocity_alpha controls the magnitude of D_g_rx). For UL, the
   * channel coefficient from UE antenna u to gNB antenna g is, by
   * reciprocity, the same as H_dl[u, g] (because the air-interface
   * channel A is TDD-reciprocal at the antenna-pair level). We add
   * D_g_rx[g] to model the gNB-side TX/RX RF chain mismatch — see
   * macemu_channel.h's reciprocity_alpha comment. */
  if (ue_id < MACEMU_MAX_UES
      && macemu_chan.ue_channels[ue_id].cdl_state != NULL) {
    const macemu_ue_channel_t *uc = &macemu_chan.ue_channels[ue_id];
    const macemu_cdl_state_t *cdl = uc->cdl_state;
    const int n_tx_dl = cdl->n_tx;
    /* Defensive: macemu_gnb sets num_gnb_antennas = pusch_AntennaPorts
     * which we cap at the DL TX count when building the channel here. */
    const int n_gnb_use = (num_gnb_antennas < (uint16_t)n_tx_dl)
                          ? num_gnb_antennas : (uint16_t)n_tx_dl;
    const int n_ue_use  = (num_ue_ports < (uint16_t)cdl->n_rx)
                          ? num_ue_ports  : (uint16_t)cdl->n_rx;

    /* Hoist Jakes envelope + Doppler bias once (same pattern as
     * compute_wb_csi / mimo_bler_snr_eff_db). */
    double _Complex alpha[JAKES_MAX_TAPS];
    jakes_fader_evaluate(&cdl->fader, time_s, alpha);
    double _Complex alpha_eff[JAKES_MAX_TAPS];
    for (int c = 0; c < cdl->n_clusters; c++) {
      const double dop = 2.0 * M_PI * cdl->doppler_bias_hz[c] * time_s;
      alpha_eff[c] = alpha[c] * (cos(dop) + I * sin(dop));
    }

    /* Two-pass: 1) compute all per-(prg, u, g) complex H values, track
     * the max magnitude for c16_t scaling. 2) scale + round. Stack-
     * resident buffer; sized for the supported bounds (≤ 106 PRGs × 4 UE
     * ant × 8 gNB ant ≈ 27 KB worst case). */
    const uint32_t total = (uint32_t)num_prgs * num_ue_ports * num_gnb_antennas;
    static __thread double _Complex h_buf[MACEMU_MAX_PRB * 4 * 8];
    AssertFatal(total <= sizeof(h_buf) / sizeof(h_buf[0]),
                "[MACEMU CHAN] SRS h_buf too small: total=%u\n", total);

    double max_h_mag = 0.0;
    for (uint16_t pI = 0; pI < num_prgs; pI++) {
      /* PRG center SC — pick the middle of the PRG's PRB range. */
      const int prg_center_prb = srs_start_rb + pI * prg_size + prg_size / 2;
      const int sc_center = prg_center_prb * 12 + 6;
      double _Complex H[8 * 4]; /* up to n_rx_ue × n_tx_gnb = 2×4 */
      macemu_cdl_compute_h_sc(cdl, alpha_eff, time_s, sc_center, H);

      for (uint16_t uI = 0; uI < num_ue_ports; uI++) {
        for (uint16_t gI = 0; gI < num_gnb_antennas; gI++) {
          double _Complex h = 0;
          if (uI < (uint16_t)n_ue_use && gI < (uint16_t)n_gnb_use) {
            /* H_dl layout: H[r * n_tx + t] = H_dl[r=uI, t=gI]. By
             * reciprocity this is A[uI, gI] which is also the UL
             * coefficient from UE ant uI to gNB ant gI (pre-mismatch). */
            const double _Complex h_air = H[uI * n_tx_dl + gI];
            /* Apply per-gNB-antenna RX phase mismatch. With alpha=1
             * gnb_rx_rf_phase[g] == 1 so this is a no-op. */
            h = macemu_chan.gnb_rx_rf_phase[gI] * h_air;
          }
          const uint32_t idx = (uint32_t)uI * num_gnb_antennas * num_prgs
                              + (uint32_t)gI * num_prgs + pI;
          h_buf[idx] = h;
          const double mag = cabs(h);
          if (mag > max_h_mag) max_h_mag = mag;
        }
      }
    }

    /* Scale to c16_t: max |H| → 32767. Matches the rfsim convention so
     * gNB FAPI processing sees the same normalization as for Jakes UEs. */
    const double scale = max_h_mag > 0.0 ? 32767.0 / max_h_mag : 1.0;
    for (uint32_t i = 0; i < total; i++) {
      const double r = creal(h_buf[i]) * scale;
      const double m = cimag(h_buf[i]) * scale;
      const int32_t ri = (int32_t)round(r);
      const int32_t mi = (int32_t)round(m);
      channel_matrix[i].r = (int16_t)(ri >  32767 ? 32767 : (ri < -32768 ? -32768 : ri));
      channel_matrix[i].i = (int16_t)(mi >  32767 ? 32767 : (mi < -32768 ? -32768 : mi));
    }

    /* SRS estimation noise — same model as the Jakes branch
     * (σ_real = SRS_NOISE_A / √SNR_per_port, c16_t units), extended to the
     * multi-port matrix. The original SRS_NOISE_A was calibrated with
     * N_AP=1 from nr_srssim; for N_AP>1 we scale per-port SNR by 1/N_AP
     * since UE TX power is split across antenna ports. Noise is injected
     * independently per (uI, gI, pI) — each entry comes from an LS
     * estimate on its own CDM-separated SRS sequence. */
    if (macemu_chan.srs_noise_enabled && max_h_mag > 0.0) {
      AssertFatal(!macemu_chan.srs_power_control,
                  "[MACEMU SRS] SRS power control + CDL not supported "
                  "(noise model calibrated for hardcoded AMP=%d only)\n",
                  SRS_NOISE_AMP);
      const int srs_n_rb = num_prgs * prg_size;
      const double snr_total = compute_ul_snr_avg_linear(uc, SRS_UE_TX_POWER_NO_PC_DBM, srs_n_rb);
      const double snr_per_port = snr_total / (double)num_ue_ports;
      const double sigma_real = SRS_NOISE_A / sqrt(snr_per_port);
      const double sigma_macemu = sigma_real * 32767.0
                                  / ((double)SRS_NOISE_AMP * max_h_mag);
      uint32_t *prng = &macemu_chan.ue_channels[ue_id].prng_state;
      for (uint32_t i = 0; i < total; i++) {
        const double nr = sigma_macemu * macemu_xorshift_randn(prng);
        const double ni = sigma_macemu * macemu_xorshift_randn(prng);
        int32_t new_r = channel_matrix[i].r + (int32_t)round(nr);
        int32_t new_i = channel_matrix[i].i + (int32_t)round(ni);
        channel_matrix[i].r = (int16_t)(new_r > 32767 ? 32767 : (new_r < -32768 ? -32768 : new_r));
        channel_matrix[i].i = (int16_t)(new_i > 32767 ? 32767 : (new_i < -32768 ? -32768 : new_i));
      }
      LOG_D(MAC, "[MACEMU CHAN] UE %d CDL SRS noise: SNR_port=%.1f dB σ_macemu=%.1f "
                 "max_h=%.4f (N_ap=%d)\n",
            ue_id, 10.0 * log10(snr_per_port), sigma_macemu, max_h_mag, num_ue_ports);
    }

    LOG_D(MAC, "[MACEMU CHAN] UE %d CDL SRS: t=%.4f start_rb=%d ng=%d nu=%d "
               "max|H|=%.4f H[0]=(%d,%d)\n",
          ue_id, time_s, srs_start_rb, num_gnb_antennas, num_ue_ports,
          max_h_mag, channel_matrix[0].r, channel_matrix[0].i);
    return;
  }

  /* Perfect channel fallback: identity-like, max amplitude. Used when
   * no fading model is configured for this UE (neither TDL Jakes nor
   * CDL). */
  uint32_t total = (uint32_t)num_prgs * num_ue_ports * num_gnb_antennas;
  memset(channel_matrix, 0, total * sizeof(c16_t));
  for (uint16_t uI = 0; uI < num_ue_ports; uI++)
    for (uint16_t gI = 0; gI < num_gnb_antennas; gI++)
      if (uI == gI || num_gnb_antennas == 1)
        for (uint16_t pI = 0; pI < num_prgs; pI++) {
          uint32_t idx = uI * num_gnb_antennas * num_prgs + gI * num_prgs + pI;
          channel_matrix[idx].r = 32767;
        }
}

bool macemu_channel_compute_cfr(uint8_t ue_id, double time_s,
                                uint16_t n_subcarriers, c16_t *cfr_out)
{
  time_s = macemu_warp_time(ue_id, time_s);
  if (ue_id >= MACEMU_MAX_UES || !macemu_chan.ue_faders[ue_id].initialized)
    return false;

  const macemu_jakes_fader_t *f = &macemu_chan.ue_faders[ue_id];
  double complex cir[MACEMU_MAX_TAPS];
  jakes_fader_evaluate(&f->jakes, time_s, cir);

  for (int k = 0; k < n_subcarriers; k++) {
    double complex H = 0;
    for (int l = 0; l < f->jakes.n_taps; l++)
      H += cir[l] * cexp(I * (-2.0 * M_PI * k * (f->delays_ns[l] * 1e-9) * macemu_chan.scs_hz));
    cfr_out[k].r = (int16_t)(creal(H) * 32767.0);
    cfr_out[k].i = (int16_t)(cimag(H) * 32767.0);
  }
  return true;
}

/* Spec-faithful MIMO BLER for CDL UEs (rank ≥ 1, non-identity PMI).
 *
 * Implements the 3GPP system-simulator MIMO link-to-system mapping
 * for the PDSCH BLER decision:
 *
 *   - Channel model: 3GPP TR 38.901 v17.0.0 §7.7.1 CDL — already
 *     realized by macemu_cdl_compute_h_sc()
 *   - Codebook precoder: 3GPP TS 38.214 v17 §5.2.2.2.1 Type-I
 *     single-panel — gNB-chosen W (RC.nrmac[0]->config[0].pmi_list,
 *     exposed via macemu_channel_set_pmi_codebook). c16_t weights
 *     undone by c16_to_cdouble (un-scaling by SHRT_MAX from
 *     gnb_config.c:convert_precoder_weight).
 *   - Equal-power-per-layer allocation: 3GPP TS 38.211 v17 §6.3.1.3
 *     codeword-to-layer mapping + §6.3.1.5 antenna-port mapping
 *     (each of the R layers carries P_total / R).
 *   - Post-MMSE per-layer SINR (text below): standard linear-detector
 *     analysis, e.g. Tse & Viswanath, "Fundamentals of Wireless
 *     Communication" §8.3.3, or 3GPP TR 36.829 v11.1.0 §5.2.1 (LTE
 *     L2S MIMO mapping; the formula is unchanged for NR).
 *   - EESM aggregation: Brueninghaus et al., "Link Performance
 *     Models for System Level Simulations of Broadband Radio Access
 *     Systems," IEEE PIMRC 2005 (β_MCS table per 3GPP TR 38.802
 *     calibrations).
 *
 * Per-layer MMSE post-equalizer SINR derivation:
 *   Receive:   y = H_eff x + n,   H_eff = H · W  (n_rx × R)
 *              E[xxᴴ] = (P_total/R) · I_R,   E[nnᴴ] = N_0 · I_n_rx
 *   MMSE filter:  G = (P_total/R) · H_effᴴ · (H_eff (P_total/R) H_effᴴ
 *                                              + N_0 I_n_rx)⁻¹
 *   Define M̃ = I_R + (SNR_total/R) · H_effᴴ H_eff,  SNR_total = P_total/N_0
 *   Per-layer SINR:   γ_l = (M̃⁻¹)_{l,l}⁻¹ − 1
 *   (Equivalent to Tse-Viswanath Eq. 8.66 after rearrangement.)
 *
 * For the supported 4-TX × 2-RX scope, M̃ is 2×2 Hermitian and we
 * close-form invert it (det / diagonal element). Returns the EESM
 * effective SNR in dB.
 *
 * Per-PRB granularity (one H sample at the PRB-center SC) instead of
 * per-RE: at our DS values (10-300 ns) intra-PRB coherence keeps the
 * SINR essentially constant within a PRB; per-PRB keeps the BLER
 * worker at ~20% of one core under N=64 load. Per-RE would 12× the
 * work without changing the BLER outcome materially. */
static double mimo_bler_snr_eff_db(const macemu_cdl_state_t *cdl,
                                    int n_rx, int n_tx, int n_layers,
                                    const double _Complex W[8][2],
                                    double time_s,
                                    uint16_t start_prb, uint16_t num_prbs,
                                    double snr_total_lin, int mcs)
{
  /* Hoist Jakes envelope + Doppler bias once per call. */
  double _Complex alpha[JAKES_MAX_TAPS];
  jakes_fader_evaluate(&cdl->fader, time_s, alpha);
  double _Complex alpha_eff[JAKES_MAX_TAPS];
  for (int c = 0; c < cdl->n_clusters; c++) {
    const double dop = 2.0 * M_PI * cdl->doppler_bias_hz[c] * time_s;
    alpha_eff[c] = alpha[c] * (cos(dop) + I * sin(dop));
  }

  const double beta = eesm_beta_table1[mcs];
  if (beta <= 0)
    return -INFINITY;

  const double inv_R = 1.0 / (double)n_layers;
  const double alpha_snr = snr_total_lin * inv_R;
  /* Log-sum-exp shift state: track max, accumulate exp(-γ_l - max). */
  double x_max = -INFINITY;
  static __thread double x_buf[MACEMU_MAX_PRB * 2];
  int n_x = 0;

  /* Pass 1: collect per-(PRB, layer) per-MCS exponents x_lk = -γ_lk/β. */
  for (int p = 0; p < num_prbs; p++) {
    const int sc_center = (start_prb + p) * 12 + 6;
    double _Complex H[8]; /* n_rx × n_tx, up to 2×4 */
    macemu_cdl_compute_h_sc(cdl, alpha_eff, time_s, sc_center, H);

    /* M_hh = Hᴴ H (n_tx × n_tx Hermitian). Compute only the n_tx × n_tx
     * entries we need. For n_rx=2 this is cheap. */
    double _Complex M_hh[4][4];
    for (int t1 = 0; t1 < n_tx; t1++) {
      for (int t2 = 0; t2 < n_tx; t2++) {
        double _Complex acc = 0;
        for (int r = 0; r < n_rx; r++)
          acc += conj(H[r * n_tx + t1]) * H[r * n_tx + t2];
        M_hh[t1][t2] = acc;
      }
    }

    /* M_eff = Wᴴ M_hh W (n_layers × n_layers Hermitian).
     * T = M_hh W (n_tx × n_layers). */
    double _Complex T[4][2];
    for (int t = 0; t < n_tx; t++) {
      for (int l = 0; l < n_layers; l++) {
        double _Complex acc = 0;
        for (int k = 0; k < n_tx; k++)
          acc += M_hh[t][k] * W[k][l];
        T[t][l] = acc;
      }
    }
    double _Complex M_eff[2][2] = {{0}};
    for (int l1 = 0; l1 < n_layers; l1++) {
      for (int l2 = 0; l2 < n_layers; l2++) {
        double _Complex acc = 0;
        for (int t = 0; t < n_tx; t++)
          acc += conj(W[t][l1]) * T[t][l2];
        M_eff[l1][l2] = acc;
      }
    }

    /* M̃ = I_R + α · M_eff, with α = SNR_total / R. */
    if (n_layers == 1) {
      const double m_eff_00 = creal(M_eff[0][0]);
      const double gamma = alpha_snr * m_eff_00; /* SISO equivalent */
      const double x = -gamma / beta;
      if (x > x_max) x_max = x;
      x_buf[n_x++] = x;
    } else {
      const double m00 = 1.0 + alpha_snr * creal(M_eff[0][0]);
      const double m11 = 1.0 + alpha_snr * creal(M_eff[1][1]);
      const double _Complex m01 = alpha_snr * M_eff[0][1];
      const double det_M_tilde = m00 * m11
          - (creal(m01) * creal(m01) + cimag(m01) * cimag(m01));
      /* Guard against numerical zero/negative det (shouldn't happen for
       * positive-def matrix, but floor for safety). */
      const double det_safe = det_M_tilde > 1e-12 ? det_M_tilde : 1e-12;
      /* γ_l = det / M̃_{ll} − 1 */
      const double gamma_0 = det_safe / m11 - 1.0;
      const double gamma_1 = det_safe / m00 - 1.0;
      const double x0 = -gamma_0 / beta;
      const double x1 = -gamma_1 / beta;
      if (x0 > x_max) x_max = x0;
      if (x1 > x_max) x_max = x1;
      x_buf[n_x++] = x0;
      x_buf[n_x++] = x1;
    }
  }

  if (n_x == 0)
    return -INFINITY;

  /* EESM aggregation. */
  double sum_shifted = 0.0;
  for (int i = 0; i < n_x; i++)
    sum_shifted += exp(x_buf[i] - x_max);
  const double log_mean = x_max + log(sum_shifted / (double)n_x);
  const double snr_eff_lin = -beta * log_mean;
  if (snr_eff_lin <= 0) return -INFINITY;
  return 10.0 * log10(snr_eff_lin);
}

/* UL precoder lookup: shared TS 38.211 tables (NR_MAC_COMMON/nr_ul_codebook.h). */
static bool ul_codebook_W(int n_tx_ue, int n_layers, int tpmi,
                           double _Complex W[2][2])
{
  return nr_ul_codebook_get_W(n_tx_ue, n_layers, tpmi, W);
}

/* UL SIMO BLER fallback for CDL UEs (1-TX UE × n_rx-gNB).
 *
 * UL channel is the TDD-reciprocal of DL (TS 38.211 §6.4 / §38.213
 * SRS-based reciprocity model). For our 4-TX gNB DL × 2-RX UE,
 * UL uses pusch_AntennaPorts=2 of the gNB's antennas as RX. For a
 * single-antenna UE, reciprocity gives:
 *
 *   H_ul[k]_{g, u} = H_dl[k]_{u, g}     (g = gNB ant, u = UE ant)
 *
 * Restricting to UE TX antenna 0 + first n_rx_ul gNB antennas:
 *
 *   h_ul[k] = [ H_dl[k][0, 0], H_dl[k][0, 1], ... ]ᵀ   (n_rx_ul × 1)
 *
 * Post-MRC effective SINR (Tse & Viswanath §3.3.2):
 *
 *   γ(k) = SNR_total · ‖h_ul[k]‖²
 *
 * Then EESM across PRBs with the MCS's β. Returns SNR_eff in dB.
 *
 * The 2-RX MRC delivers ~3 dB diversity gain over flat link budget
 * AND adds realistic frequency-selective variance — this is what
 * was missing in the flat-SNR UL path. TPC closed-loop (which
 * estimates SNR via compute_ul_snr_avg_linear) stays flat for now,
 * creating a realistic gNB-estimate-vs-actual mismatch that OLLA
 * has to ride out (matches deployed UL behavior). */
static double simo_ul_bler_snr_eff_db(const macemu_cdl_state_t *cdl,
                                       int n_rx_ul,
                                       double time_s,
                                       uint16_t start_prb, uint16_t num_prbs,
                                       double snr_total_lin, int mcs)
{
  /* Hoist Jakes envelope + Doppler bias (same as DL path). */
  double _Complex alpha[JAKES_MAX_TAPS];
  jakes_fader_evaluate(&cdl->fader, time_s, alpha);
  double _Complex alpha_eff[JAKES_MAX_TAPS];
  for (int c = 0; c < cdl->n_clusters; c++) {
    const double dop = 2.0 * M_PI * cdl->doppler_bias_hz[c] * time_s;
    alpha_eff[c] = alpha[c] * (cos(dop) + I * sin(dop));
  }

  const double beta = eesm_beta_table1[mcs];
  if (beta <= 0)
    return -INFINITY;

  const int n_tx_dl = cdl->n_tx; /* gNB TX in DL = potential UL RX pool */
  /* Clamp: UL uses min(n_rx_ul, n_tx_dl) gNB antennas (first n_rx_ul). */
  const int rx_active = (n_rx_ul < n_tx_dl) ? n_rx_ul : n_tx_dl;

  static __thread double x_buf[MACEMU_MAX_PRB];
  double x_max = -INFINITY;
  int n_x = 0;

  for (int p = 0; p < num_prbs; p++) {
    const int sc_center = (start_prb + p) * 12 + 6;
    double _Complex H[8]; /* H_dl: n_rx_ue × n_tx_gnb, up to 2×4 */
    macemu_cdl_compute_h_sc(cdl, alpha_eff, time_s, sc_center, H);

    /* h_ul[g] = H_dl[u=0, g] for g ∈ [0, rx_active).
     * Frobenius squared ‖h_ul[k]‖² = Σ_g |H_dl[0, g]|² . */
    double norm_sq = 0.0;
    for (int g = 0; g < rx_active; g++) {
      const double _Complex h = H[0 * n_tx_dl + g];
      norm_sq += creal(h) * creal(h) + cimag(h) * cimag(h);
    }

    const double gamma_k = snr_total_lin * norm_sq;
    const double x = -gamma_k / beta;
    if (x > x_max) x_max = x;
    if (n_x < (int)(sizeof(x_buf) / sizeof(x_buf[0])))
      x_buf[n_x++] = x;
  }

  if (n_x == 0)
    return -INFINITY;

  double sum_shifted = 0.0;
  for (int i = 0; i < n_x; i++)
    sum_shifted += exp(x_buf[i] - x_max);
  const double log_mean = x_max + log(sum_shifted / (double)n_x);
  const double snr_eff_lin = -beta * log_mean;
  if (snr_eff_lin <= 0) return -INFINITY;
  return 10.0 * log10(snr_eff_lin);
}

/* UL MIMO BLER for 2-TX UE × 2-RX gNB. Same shape as the DL MIMO path
 * (mimo_bler_snr_eff_db) but with the UL codebook (TS 38.211 Tables
 * 6.3.1.5-3 / -4) instead of OAI's DL pmi_list, and rank ≤ 2 fixed by
 * UE TX antenna count.
 *
 * Per PRB k:
 *   H_ul[k]_{g, u}  =  D_g_rx[g] · H_dl[k]^T_{g, u}   (reciprocity + RF
 *                                                      mismatch from
 *                                                      step A)
 *   H_eff_ul[k]      =  H_ul[k] · W_TPMI    (n_rx_gnb × n_layers)
 *   M̃[k]            =  I + (SNR/R) · H_effᴴ H_eff
 *   γ_l(k)           =  (M̃⁻¹)_{ll}⁻¹ − 1   (MMSE per-layer SINR)
 *
 * Then EESM over (PRB × layer) with the MCS's β. Returns SNR_eff dB. */
static double mimo_ul_bler_snr_eff_db(const macemu_cdl_state_t *cdl,
                                       int n_rx_gnb, int n_tx_ue,
                                       int n_layers,
                                       const double _Complex W[2][2],
                                       double time_s,
                                       uint16_t start_prb, uint16_t num_prbs,
                                       double snr_total_lin, int mcs)
{
  double _Complex alpha[JAKES_MAX_TAPS];
  jakes_fader_evaluate(&cdl->fader, time_s, alpha);
  double _Complex alpha_eff[JAKES_MAX_TAPS];
  for (int c = 0; c < cdl->n_clusters; c++) {
    const double dop = 2.0 * M_PI * cdl->doppler_bias_hz[c] * time_s;
    alpha_eff[c] = alpha[c] * (cos(dop) + I * sin(dop));
  }

  const double beta = eesm_beta_table1[mcs];
  if (beta <= 0)
    return -INFINITY;

  const int n_tx_dl = cdl->n_tx; /* gNB-TX-DL = UL-RX antenna pool */
  /* Clamp gNB RX usage to min(n_rx_gnb, n_tx_dl). */
  const int rx_active = (n_rx_gnb < n_tx_dl) ? n_rx_gnb : n_tx_dl;

  const double alpha_snr = snr_total_lin / (double)n_layers;

  static __thread double x_buf[MACEMU_MAX_PRB * 2];
  double x_max = -INFINITY;
  int n_x = 0;

  for (int p = 0; p < num_prbs; p++) {
    const int sc_center = (start_prb + p) * 12 + 6;
    double _Complex H_dl[8]; /* up to n_rx_ue × n_tx_gnb = 2×4 */
    macemu_cdl_compute_h_sc(cdl, alpha_eff, time_s, sc_center, H_dl);

    /* H_ul[g, u] = D_g_rx[g] · H_dl[u, g]. We compute H_eff = H_ul · W
     * directly without materializing H_ul. */
    double _Complex H_eff[2][2] = {{0}};
    for (int g = 0; g < rx_active; g++) {
      const double _Complex d_g = macemu_chan.gnb_rx_rf_phase[g];
      for (int l = 0; l < n_layers; l++) {
        double _Complex acc = 0;
        for (int u = 0; u < n_tx_ue; u++) {
          /* H_ul[g, u] = d_g · H_dl[u, g]   (H_dl row=u, col=g) */
          const double _Complex h_ul_gu = d_g * H_dl[u * n_tx_dl + g];
          acc += h_ul_gu * W[u][l];
        }
        H_eff[g][l] = acc;
      }
    }

    /* M_eff = H_effᴴ H_eff (n_layers × n_layers Hermitian). */
    double _Complex M_eff[2][2] = {{0}};
    for (int l1 = 0; l1 < n_layers; l1++) {
      for (int l2 = 0; l2 < n_layers; l2++) {
        double _Complex acc = 0;
        for (int g = 0; g < rx_active; g++)
          acc += conj(H_eff[g][l1]) * H_eff[g][l2];
        M_eff[l1][l2] = acc;
      }
    }

    if (n_layers == 1) {
      const double m00 = creal(M_eff[0][0]);
      const double gamma = alpha_snr * m00;
      const double x = -gamma / beta;
      if (x > x_max) x_max = x;
      x_buf[n_x++] = x;
    } else {
      /* 2×2 M̃ = I + α·M_eff, closed-form inverse. */
      const double m00 = 1.0 + alpha_snr * creal(M_eff[0][0]);
      const double m11 = 1.0 + alpha_snr * creal(M_eff[1][1]);
      const double _Complex m01 = alpha_snr * M_eff[0][1];
      const double det_M = m00 * m11
          - (creal(m01) * creal(m01) + cimag(m01) * cimag(m01));
      const double det_safe = det_M > 1e-12 ? det_M : 1e-12;
      const double gamma_0 = det_safe / m11 - 1.0;
      const double gamma_1 = det_safe / m00 - 1.0;
      const double x0 = -gamma_0 / beta;
      const double x1 = -gamma_1 / beta;
      if (x0 > x_max) x_max = x0;
      if (x1 > x_max) x_max = x1;
      x_buf[n_x++] = x0;
      x_buf[n_x++] = x1;
    }
  }

  if (n_x == 0)
    return -INFINITY;

  double sum_shifted = 0.0;
  for (int i = 0; i < n_x; i++)
    sum_shifted += exp(x_buf[i] - x_max);
  const double log_mean = x_max + log(sum_shifted / (double)n_x);
  const double snr_eff_lin = -beta * log_mean;
  if (snr_eff_lin <= 0) return -INFINITY;
  return 10.0 * log10(snr_eff_lin);
}

/* Per-RB per-layer MMSE SINRs from the SNR-independent Gram entries
 * A = Re(M00), B = Re(M11), Cx = M01 of H_effᴴH_eff, replicating the
 * rank-1/rank-2 closed forms of mimo_ul_bler_snr_eff_db (incl. the det
 * 1e-12 clamp).  Used by the per-RB PUSCH SINR report below. */
static inline void ul_eval_layer_gammas(double A, double B, double _Complex Cx,
                                        double alpha_snr, int n_layers,
                                        double *g0, double *g1)
{
  if (n_layers == 1) {
    *g0 = alpha_snr * A;
    return;
  }
  const double m00 = 1.0 + alpha_snr * A;
  const double m11 = 1.0 + alpha_snr * B;
  const double _Complex m01 = alpha_snr * Cx;
  double det = m00 * m11 - (creal(m01) * creal(m01) + cimag(m01) * cimag(m01));
  if (det < 1e-12)
    det = 1e-12;
  *g0 = det / m11 - 1.0;
  *g1 = det / m00 - 1.0;
}


/* ---- Control-plane (PUCCH F0) DTX model ----
 *
 * macemu synthesizes DL HARQ feedback gNB-side, so a lost PUCCH is
 * injected as a forced NACK with DTX accounting (see macemu_gnb.c).
 *
 * Mechanism (validated against the LCHEM per-channel DTX counters, 12
 * operating points): F0 cyclic shifts are delays (shift bin = T_sym/12 =
 * 2.78 us at 30 kHz); detectors window the delay domain, and the received
 * delay centroid wanders as taps fade. Excursion beyond the window loses
 * detection confidence. Bounded by the channel's delay extent:
 * structurally ~0 for TDLA30 (290 ns), microseconds for TDLC300 (max tap
 * 2.6 us, beyond the 2.34 us CP). DTX if centroid(t) + N(0,sigma) > W.
 * Two rig-level parameters (W, sigma) -- per-channel rates emerge from
 * the PDP. Fitted on the EM9293/LCHEM rig: W=475 ns, sigma=140 ns ->
 * 0.07/0.28/5.4% vs measured 0.06/0.77/5.5% (TDLA30/TDLB100/TDLC300).
 *
 * Rejected alternatives (kept for the record; all falsified offline
 * before or after implementation): PUCCH energy thresholds and
 * correlation-capture statistics are delay-spread-invariant (narrowband
 * Rayleigh marginals do not depend on the PDP; the two frequency hops
 * decorrelate for every profile); a CORESET-EESM DCI-miss model produces
 * the INVERTED channel ordering (diversity averaging rewards delay
 * spread); and an energy branch with a faithfully emulated closed-loop
 * PUCCH power control contributes exactly zero DTX at 5 Hz Doppler (the
 * loop out-slews the fading), which is why no energy term exists here. */

static double pucch_gauss_spare[MACEMU_MAX_UES];
static int pucch_gauss_have[MACEMU_MAX_UES];

static double pucch_gaussian(uint8_t ue_id)
{
  if (pucch_gauss_have[ue_id]) {
    pucch_gauss_have[ue_id] = 0;
    return pucch_gauss_spare[ue_id];
  }
  uint32_t *st = &macemu_chan.ue_channels[ue_id].prng_state;
  double u1 = macemu_xorshift_uniform(st);
  double u2 = macemu_xorshift_uniform(st);
  if (u1 < 1e-12) u1 = 1e-12;
  double r = sqrt(-2.0 * log(u1));
  pucch_gauss_spare[ue_id] = r * sin(2.0 * M_PI * u2);
  pucch_gauss_have[ue_id] = 1;
  return r * cos(2.0 * M_PI * u2);
}

/* Timing-error process: unit-variance Gauss-Markov (OU) per UE. The
 * receiver's delay estimate is the output of a tracking loop, so its
 * error has memory (tcorr = loop time constant), not an independent
 * redraw per TB. Exact discretization for irregular call spacing:
 *   n_k = rho n_{k-1} + sqrt(1-rho^2) N(0,1),  rho = exp(-dt/tcorr).
 * Stationary marginal is N(0,1) for any tcorr, so the calibrated DTX
 * rates are invariant; tcorr shapes only the burst structure (calibrated
 * against the measured NACK Fano factor on LCHEM). tcorr<=0 -> i.i.d. */
static double pucch_ou_state[MACEMU_MAX_UES];
static double pucch_ou_last_t[MACEMU_MAX_UES];
static int pucch_ou_init[MACEMU_MAX_UES];

/* Separate OU state for the DL tracking-dispersion term (see
 * tracking_sigma_db_per_hz in the profile). Unit variance; correlation
 * time passed per call (= channel coherence time). */
static double track_ou_state[MACEMU_MAX_UES];
static double track_ou_last_t[MACEMU_MAX_UES];
static int track_ou_init[MACEMU_MAX_UES];

static double tracking_ou_noise(uint8_t ue_id, double time_s, double tcorr_ms)
{
  uint32_t *st = &macemu_chan.ue_channels[ue_id].prng_state;
  double u1 = macemu_xorshift_uniform(st);
  double u2 = macemu_xorshift_uniform(st);
  if (u1 < 1e-12) u1 = 1e-12;
  double g = sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
  if (tcorr_ms <= 0.0)
    return g;
  if (!track_ou_init[ue_id]) {
    track_ou_init[ue_id] = 1;
    track_ou_state[ue_id] = g;
    track_ou_last_t[ue_id] = time_s;
    return g;
  }
  double dt_ms = (time_s - track_ou_last_t[ue_id]) * 1e3;
  if (dt_ms < 0.0) dt_ms = 0.0;
  track_ou_last_t[ue_id] = time_s;
  double rho = exp(-dt_ms / tcorr_ms);
  track_ou_state[ue_id] = rho * track_ou_state[ue_id]
                        + sqrt(1.0 - rho * rho) * g;
  return track_ou_state[ue_id];
}

static double pucch_timing_noise(uint8_t ue_id, double time_s, double tcorr_ms)
{
  double g = pucch_gaussian(ue_id);
  if (tcorr_ms <= 0.0)
    return g;
  if (!pucch_ou_init[ue_id]) {
    pucch_ou_init[ue_id] = 1;
    pucch_ou_state[ue_id] = g;
    pucch_ou_last_t[ue_id] = time_s;
    return g;
  }
  double dt_ms = (time_s - pucch_ou_last_t[ue_id]) * 1e3;
  if (dt_ms < 0.0) dt_ms = 0.0;
  pucch_ou_last_t[ue_id] = time_s;
  double rho = exp(-dt_ms / tcorr_ms);
  pucch_ou_state[ue_id] = rho * pucch_ou_state[ue_id]
                        + sqrt(1.0 - rho * rho) * g;
  return pucch_ou_state[ue_id];
}

int macemu_channel_pucch_dtx(uint8_t ue_id, double time_s)
{
  time_s = macemu_warp_time(ue_id, time_s);
  if (!macemu_chan.initialized || ue_id >= MACEMU_MAX_UES)
    return 0;
  const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
  const macemu_radio_profile_t *rp = ue->radio;
  if (!ue->has_channel || rp == NULL || rp->pucch_dtx_window_ns <= 0.0)
    return 0;

  const macemu_jakes_fader_t *f = &macemu_chan.ue_faders[ue_id];
  if (!f->initialized)
    return 0;   /* flat/no-fading channel: the centroid cannot wander */

  double complex cir[MACEMU_MAX_TAPS];
  jakes_fader_evaluate(&f->jakes, time_s, cir);

  /* Power-weighted delay centroid of the instantaneous CIR (ns), plus
   * timing-estimation noise; DTX if beyond the detector window. */
  double psum = 0.0, tsum = 0.0;
  for (int l = 0; l < f->jakes.n_taps; l++) {
    double g = creal(cir[l]) * creal(cir[l]) + cimag(cir[l]) * cimag(cir[l]);
    psum += g;
    tsum += g * f->delays_ns[l];
  }
  if (psum <= 1e-15)
    return 0;
  double perceived = tsum / psum
                   + rp->pucch_dtx_sigma_ns
                     * pucch_timing_noise(ue_id, time_s, rp->pucch_dtx_tcorr_ms);
  return perceived > rp->pucch_dtx_window_ns ? 1 : 0;
}

bool macemu_channel_block_error(uint8_t ue_id, bool is_downlink,
                                uint8_t mcs, uint8_t mcs_table,
                                uint16_t start_prb, uint16_t num_prbs,
                                double time_s, double ul_tx_power_dbm,
                                uint8_t harq_id, uint8_t harq_round,
                                uint8_t n_layers, uint16_t pm_index,
                                uint8_t ul_n_layers, uint8_t ul_tpmi)
{
  time_s = macemu_warp_time(ue_id, time_s);
  if (!macemu_chan.initialized || ue_id >= MACEMU_MAX_UES)
    return false;

  if (!is_downlink) {
    macemu_last_ul_grant[ue_id] = (macemu_ul_operating_point_t){
        .valid = true,
        .tx_power_dbm = ul_tx_power_dbm,
        .start_prb = start_prb,
        .num_prbs = num_prbs,
        .n_layers = ul_n_layers,
        .tpmi = ul_tpmi,
    };
  }

  const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
  if (!ue->has_channel)
    return false;

  if (mcs >= MACEMU_MAX_MCS) mcs = MACEMU_MAX_MCS - 1;
  const int dir = is_downlink ? MACEMU_DIR_DL : MACEMU_DIR_UL;
  const char *dir_label = is_downlink ? "DL" : "UL";
  const char *dir_path = is_downlink ? macemu_chan.bler_params_dir
                                     : macemu_chan.bler_params_dir_ul;
  AssertFatal(mcs_table < MACEMU_MAX_MCS_TABLES
              && macemu_chan.bler_params_loaded[dir][mcs_table],
              "[MACEMU CHAN] No %s BLER params for table %d — "
              "load Richards CSVs into '%s' or remove channel model from config\n",
              dir_label, mcs_table, dir_path);
  /* Clamp PRB count to available range */
  int nprb = num_prbs;
  if (nprb < macemu_chan.bler_prb_min[dir][mcs_table])
    nprb = macemu_chan.bler_prb_min[dir][mcs_table];
  else if (nprb > macemu_chan.bler_prb_max[dir][mcs_table])
    nprb = macemu_chan.bler_prb_max[dir][mcs_table];
  const macemu_richards_params_t *rp = &macemu_chan.bler_params[dir][mcs_table][nprb][mcs];
  if (!rp->valid) return false;

  double snr_avg = is_downlink ? compute_dl_snr_avg_linear(ue)
                               : compute_ul_snr_avg_linear(ue, ul_tx_power_dbm, num_prbs);
  double snr_eff_db;

  /* UL CDL path: dispatches between SIMO and 2×2 MIMO with a TPMI
   * codebook. A valid 2-TX codebook selection uses the MIMO path;
   * otherwise, fall through to the SIMO MRC path. */
  if (!is_downlink && ue->cdl_state != NULL && snr_avg > 0) {
    const int n_rx_ul = macemu_chan.nb_antennas_rx;
    /* The MIMO path requires a 2-TX UE, at least one scheduled layer,
     * and a valid 2-TX codebook precoder. */
    const int n_tx_ue = MACEMU_UE_ANTENNA_PORTS;
    if (n_rx_ul >= 1 && n_tx_ue == 2 && ul_n_layers >= 1) {
      double _Complex W[2][2];
      if (ul_codebook_W(n_tx_ue, ul_n_layers, ul_tpmi, W)) {
        snr_eff_db = mimo_ul_bler_snr_eff_db(ue->cdl_state, n_rx_ul, n_tx_ue,
                                              ul_n_layers, W, time_s,
                                              start_prb, num_prbs, snr_avg, mcs);
        if (!isfinite(snr_eff_db))
          snr_eff_db = -50.0;
        goto chase_and_bler;
      }
      /* Codebook lookup failed (e.g., TPMI out of range) — fall back. */
    }
    /* SIMO fallback for unsupported or invalid codebook parameters. */
    if (n_rx_ul >= 1) {
      snr_eff_db = simo_ul_bler_snr_eff_db(ue->cdl_state, n_rx_ul, time_s,
                                            start_prb, num_prbs, snr_avg, mcs);
      if (!isfinite(snr_eff_db))
        snr_eff_db = -50.0;
      goto chase_and_bler;
    }
  }

  /* Spec-faithful MIMO path: DL CDL UE with rank ≥ 1 and a non-identity
   * PMI that came from the codebook search. Applies W to per-PRB H,
   * computes per-layer post-MMSE SINR, EESMs across (PRB × layer).
   * Falls through to the legacy scalar paths below if any condition
   * doesn't hold. */
  if (is_downlink && ue->cdl_state != NULL && n_layers >= 1
      && pm_index > 0 && g_pmi_book.initialized
      && n_layers <= g_pmi_book.max_layers && snr_avg > 0) {
    const int rank_idx = n_layers - 1;
    const int rank_start = g_pmi_book.rank_offset[rank_idx];
    const int rank_size  = g_pmi_book.rank_size[rank_idx];
    if (pm_index >= rank_start && pm_index < rank_start + rank_size) {
      const nfapi_nr_pm_pdu_t *pm = &g_pmi_book.pmi_pdu[pm_index];
      const int n_tx = ue->cdl_state->n_tx;
      const int n_rx = ue->cdl_state->n_rx;
      if (pm->num_ant_ports == n_tx && pm->numLayers == n_layers) {
        /* Convert codebook W from c16_t to double complex, laid out
         * as W[port][layer]. */
        double _Complex W[8][2] = {{0}};
        for (int L = 0; L < n_layers; L++)
          for (int P = 0; P < n_tx; P++)
            W[P][L] = c16_to_cdouble(pm->weights[L][P]);
        snr_eff_db = mimo_bler_snr_eff_db(ue->cdl_state, n_rx, n_tx,
                                           n_layers, W, time_s,
                                           start_prb, num_prbs,
                                           snr_avg, mcs);
        if (!isfinite(snr_eff_db))
          snr_eff_db = -50.0;
        goto chase_and_bler;
      }
    }
  }

  const macemu_jakes_fader_t *f = &macemu_chan.ue_faders[ue_id];
  if (f->initialized) {
    /* Frequency-selective: Jakes CIR → per-subcarrier |H|² → EESM. */
    double complex cir[MACEMU_MAX_TAPS];
    int n_sc = num_prbs * 12;
    double h_sq_sc[n_sc];

    /* Sub-block profiling: 4 clock_gettimes (~200 ns total) per call. */
    struct timespec ts_blk, ts_now;
    clock_gettime(CLOCK_MONOTONIC, &ts_blk);

    jakes_fader_evaluate(&f->jakes, time_s, cir);
    clock_gettime(CLOCK_MONOTONIC, &ts_now);
    {
      uint64_t dt = (uint64_t)(ts_now.tv_sec - ts_blk.tv_sec) * 1000000000ULL
                  + (uint64_t)(ts_now.tv_nsec - ts_blk.tv_nsec);
      prof_jakes_sum_ns += dt;
      if (dt > prof_jakes_max_ns) prof_jakes_max_ns = dt;
      ts_blk = ts_now;
    }

    jakes_compute_sc_power(f, cir, start_prb, num_prbs, h_sq_sc);
    clock_gettime(CLOCK_MONOTONIC, &ts_now);
    {
      uint64_t dt = (uint64_t)(ts_now.tv_sec - ts_blk.tv_sec) * 1000000000ULL
                  + (uint64_t)(ts_now.tv_nsec - ts_blk.tv_nsec);
      prof_scp_sum_ns += dt;
      if (dt > prof_scp_max_ns) prof_scp_max_ns = dt;
      ts_blk = ts_now;
    }

    snr_eff_db = compute_snr_eff_db(h_sq_sc, n_sc, snr_avg, mcs);
    clock_gettime(CLOCK_MONOTONIC, &ts_now);
    {
      uint64_t dt = (uint64_t)(ts_now.tv_sec - ts_blk.tv_sec) * 1000000000ULL
                  + (uint64_t)(ts_now.tv_nsec - ts_blk.tv_nsec);
      prof_eesm_sum_ns += dt;
      if (dt > prof_eesm_max_ns) prof_eesm_max_ns = dt;
    }

    prof_calls++;
  } else {
    /* Flat channel (PL + shadow only, no fading): SNR_eff = SNR_avg */
    snr_eff_db = (snr_avg > 0) ? 10.0 * log10(snr_avg) : -50.0;
  }

chase_and_bler:
  ;
  /* Radio-profile curve displacement (b_m): applied to each transmission's
   * effective SNR at the ACK/NACK decision only; synthesized measurements
   * do not see it (see macemu_radio_profile_t). */
  if (ue->radio)
    snr_eff_db += ue->radio->mcs_shift_slope_db * (double)mcs;

  /* Receiver tracking dispersion (kappa): per-TB effective-SNR
   * perturbation with sigma = kappa * f_d, correlated over the channel
   * coherence time. Represents the receiver's estimation/tracking error
   * chasing a continuously-evolving channel — zero when static, growing
   * with Doppler. DL only (calibrated on the EM9293 DL path). */
  if (is_downlink && ue->radio && ue->radio->tracking_sigma_db_per_hz > 0.0
      && ue->fading != NULL
      && ue->fading->doppler_hz > 0.0
      && macemu_chan.ue_faders[ue_id].initialized) {
    double fd = ue->fading->doppler_hz;
    double sigma = ue->radio->tracking_sigma_db_per_hz * fd;
    double tcorr_ms = 423.0 / fd;   /* coherence time, ms */
    snr_eff_db += sigma * tracking_ou_noise(ue_id, time_s, tcorr_ms);
  }
  double snr_eff_linear = pow(10.0, snr_eff_db / 10.0);

  /* Chase combining: accumulate effective SNR across HARQ attempts.
   * First TX resets accumulator; retransmissions add to it.
   * SNR_combined = Σ SNR_eff_k (linear sum, per 3GPP system-level methodology).
   * Reuse the same direction index as the bler_params lookup above. */
  double *acc = &macemu_chan.harq_snr_acc[dir][ue_id][harq_id % MACEMU_MAX_HARQ_PROCESSES];
  if (harq_round == 0)
    *acc = snr_eff_linear;
  else
    *acc += snr_eff_linear;

  double snr_combined_db = 10.0 * log10(*acc);
  double bler = richards_bler(snr_combined_db, rp);

  /* Radio-profile error floor (phi): a small fraction of blocks fails at
   * any SNR on real hardware. */
  if (ue->radio && ue->radio->bler_floor > 0.0)
    bler = ue->radio->bler_floor + (1.0 - ue->radio->bler_floor) * bler;

  LOG_D(MAC, "[MACEMU CHAN] UE %d %s MCS %d HARQ %d r%d: "
        "SNR_eff=%.1f dB SNR_cc=%.1f dB BLER=%.4f\n",
        ue_id, is_downlink ? "DL" : "UL", mcs, harq_id, harq_round,
        snr_eff_db, snr_combined_db, bler);

  bool error;
  if (bler <= 0.0) error = false;
  else if (bler >= 1.0) error = true;
  else error = macemu_xorshift_uniform(&macemu_chan.ue_channels[ue_id].prng_state) < bler;

  if (!error)
    *acc = 0.0; /* successful decode — clear accumulator */

  return error;
}

/* Highest MCS whose true-channel first-transmission BLER meets bler_target at
 * the UE's last real UL operating point. Returns -1 before the first PUSCH. */
int macemu_channel_get_ul_oracle_mcs(uint8_t ue_id, double time_s,
                                     uint8_t mcs_table, double bler_target)
{
  time_s = macemu_warp_time(ue_id, time_s);
  if (!macemu_chan.initialized || ue_id >= MACEMU_MAX_UES || !macemu_last_ul_grant[ue_id].valid)
    return -1;
  const macemu_ue_channel_t *ue = &macemu_chan.ue_channels[ue_id];
  if (!ue->has_channel)
    return MACEMU_MAX_MCS - 1;

  const macemu_ul_operating_point_t *operating_point = &macemu_last_ul_grant[ue_id];
  const uint16_t start_prb = operating_point->start_prb;
  const uint16_t num_prbs = operating_point->num_prbs;
  const double ul_tx_power_dbm = operating_point->tx_power_dbm;
  const uint8_t ul_n_layers = operating_point->n_layers;
  const uint8_t ul_tpmi = operating_point->tpmi;

  const int dir = MACEMU_DIR_UL;
  if (mcs_table >= MACEMU_MAX_MCS_TABLES || !macemu_chan.bler_params_loaded[dir][mcs_table])
    return MACEMU_MAX_MCS - 1;

  int nprb = num_prbs;
  if (nprb < macemu_chan.bler_prb_min[dir][mcs_table])
    nprb = macemu_chan.bler_prb_min[dir][mcs_table];
  else if (nprb > macemu_chan.bler_prb_max[dir][mcs_table])
    nprb = macemu_chan.bler_prb_max[dir][mcs_table];

  const double snr_avg = compute_ul_snr_avg_linear(ue, ul_tx_power_dbm, num_prbs);
  if (snr_avg <= 0)
    return 0;

  /* UL codebook precoder (MCS-independent), matching block_error's UL branch. */
  const int n_rx_ul = macemu_chan.nb_antennas_rx;
  const int n_tx_ue = MACEMU_UE_ANTENNA_PORTS;
  bool have_W = false;
  double _Complex W[2][2];
  if (ue->cdl_state != NULL && n_rx_ul >= 1 && ul_n_layers >= 1)
    have_W = ul_codebook_W(n_tx_ue, ul_n_layers, ul_tpmi, W);

  for (int mcs = MACEMU_MAX_MCS - 1; mcs >= 0; mcs--) {
    const macemu_richards_params_t *rp = &macemu_chan.bler_params[dir][mcs_table][nprb][mcs];
    if (!rp->valid)
      continue;

    double snr_eff_db;
    if (ue->cdl_state != NULL) {
      if (have_W)
        snr_eff_db = mimo_ul_bler_snr_eff_db(ue->cdl_state, n_rx_ul, n_tx_ue, ul_n_layers, W,
                                             time_s, start_prb, num_prbs, snr_avg, mcs);
      else
        snr_eff_db = simo_ul_bler_snr_eff_db(ue->cdl_state, n_rx_ul, time_s,
                                             start_prb, num_prbs, snr_avg, mcs);
      if (!isfinite(snr_eff_db))
        snr_eff_db = -50.0;
    } else {
      const macemu_jakes_fader_t *f = &macemu_chan.ue_faders[ue_id];
      if (f->initialized && f->jakes.n_taps > 0) {
        double complex cir[MACEMU_MAX_TAPS];
        const int n_sc = num_prbs * 12;
        double h_sq_sc[n_sc];
        jakes_fader_evaluate(&f->jakes, time_s, cir);
        jakes_compute_sc_power(f, cir, start_prb, num_prbs, h_sq_sc);
        snr_eff_db = compute_snr_eff_db(h_sq_sc, n_sc, snr_avg, mcs);
      } else {
        snr_eff_db = 10.0 * log10(snr_avg);
      }
    }

    if (richards_bler(snr_eff_db, rp) <= bler_target)
      return mcs;
  }
  return 0;
}
