/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * CDL channel generator — implementation. See cdl_channel.h for the model.
 */

#include "cdl_channel.h"
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#define MACEMU_CDL_PI 3.14159265358979323846

/* 38.901 Table 7.5-3 ray-offset coefficients α_m for the 20-sub-ray
 * intra-cluster expansion. 10 pairs symmetric about the cluster
 * centroid. */
#define MACEMU_CDL_N_RAYS 20
static const double RAY_OFFSETS_ALPHA[MACEMU_CDL_N_RAYS] = {
   0.0447, -0.0447,  0.1413, -0.1413,  0.2492, -0.2492,
   0.3715, -0.3715,  0.5129, -0.5129,  0.6797, -0.6797,
   0.8844, -0.8844,  1.1481, -1.1481,  1.5195, -1.5195,
   2.1551, -2.1551,
};

/* Deterministic xorshift32 PRNG for the 20-ray AoA permutation and
 * initial phases — seeded from the per-UE seed so realizations are
 * reproducible across runs. */
static inline uint32_t cdl_xorshift32(uint32_t *s)
{
  uint32_t x = *s ? *s : 0xABCDEF01u;
  x ^= x << 13; x ^= x >> 17; x ^= x << 5;
  *s = x;
  return x;
}

/* Uniform on [-π, π). */
static inline double cdl_uniform_pi(uint32_t *s)
{
  return ((double)cdl_xorshift32(s) / 4294967296.0) * 2.0 * MACEMU_CDL_PI - MACEMU_CDL_PI;
}

/* Fisher-Yates shuffle of [0..n) into out[]. */
static void cdl_perm(uint32_t *s, int *out, int n)
{
  for (int i = 0; i < n; i++) out[i] = i;
  for (int i = n - 1; i > 0; i--) {
    int j = (int)(cdl_xorshift32(s) % (uint32_t)(i + 1));
    int tmp = out[i]; out[i] = out[j]; out[j] = tmp;
  }
}

/* ULA steering vector at lambda/2 spacing along x-axis:
 *   a[k] = exp(j * π * k * sin(zenith_rad) * cos(azimuth_rad)),  k = 0..n-1
 * The half-wavelength assumption makes the spatial response frequency-
 * independent within the band (small wideband error ignored). */
static void cdl_steering_ula(double az_deg, double zen_deg, int n,
                             double _Complex *vec_out)
{
  const double az  = az_deg  * MACEMU_CDL_PI / 180.0;
  const double zen = zen_deg * MACEMU_CDL_PI / 180.0;
  const double u   = sin(zen) * cos(az);
  for (int k = 0; k < n; k++) {
    const double phase = MACEMU_CDL_PI * (double)k * u;
    vec_out[k] = cos(phase) + I * sin(phase);
  }
}

int macemu_cdl_state_init(macemu_cdl_state_t *state,
                          const cdl_table_t *table,
                          double delay_spread_ns,
                          double f_d_max_hz,
                          int n_tx, int n_rx,
                          uint32_t seed)
{
  if (!state || !table || n_tx < 1 || n_rx < 1 || delay_spread_ns <= 0.0)
    return -1;

  const int n_c = table->n_clusters;
  memset(state, 0, sizeof(*state));
  state->n_clusters = n_c;
  state->n_tx       = n_tx;
  state->n_rx       = n_rx;

  state->delay_s         = calloc(n_c, sizeof(double));
  state->doppler_bias_hz = calloc(n_c, sizeof(double));
  state->a_tx            = calloc((size_t)n_c * n_tx, sizeof(double _Complex));
  state->a_rx            = calloc((size_t)n_c * n_rx, sizeof(double _Complex));
  state->outer_prod      = calloc((size_t)n_c * n_rx * n_tx, sizeof(double _Complex));
  if (!state->delay_s || !state->doppler_bias_hz || !state->a_tx
      || !state->a_rx || !state->outer_prod) {
    macemu_cdl_state_free(state);
    return -1;
  }

  /* Cluster powers must be normalized so the Jakes envelope returns
   * sqrt(P_c)-weighted coefficients. Convert dB → linear, normalize. */
  double powers_lin[JAKES_MAX_TAPS] = {0};
  if (n_c > JAKES_MAX_TAPS) return -1;  /* CDL-A/C have 23-24, fits */
  double tot = 0.0;
  for (int c = 0; c < n_c; c++) {
    powers_lin[c] = pow(10.0, table->clusters[c].power_db / 10.0);
    tot += powers_lin[c];
  }
  for (int c = 0; c < n_c; c++) powers_lin[c] /= tot;

  /* Per-cluster geometry + 20-sub-ray spatial expansion (38.901 §7.5
   * step 9 + §7.7.1). For each NLOS cluster:
   *
   *   M_c[r,t] = (1/√M) · Σ_m e^{jφ_m}
   *               · a_rx(AoA_n + c_ASA·α_{π(m)})[r]
   *               · conj(a_tx(AoD_n + c_ASD·α_m)[t])
   *
   * with M=20, α_m from RAY_OFFSETS_ALPHA, π the random AoA permutation,
   * and φ_m ~ U[-π, π). All per-ray random draws are deterministic in
   * the per-UE seed (cdl_xorshift32) so realizations reproduce across
   * runs. M_c collapses 20 rank-1 outer products into a single
   * (typically) higher-rank n_rx×n_tx matrix per cluster — this is
   * what gives CDL its per-band rank variability vs the simplified
   * 1-ray model.
   *
   * Per-cluster power √P_c is NOT baked into M_c — it comes from the
   * Jakes envelope alpha[c] at runtime (jakes_fader_init below uses
   * powers_lin to scale each tap's evaluate() output by √P_c).
   *
   * LOS cluster (CDL-D/E): single deterministic ray, no random
   * expansion, kept as rank-1 outer product. */
  uint32_t rng = seed ? seed : 0xCD12C0AAu;
  const double c_asd = table->c_asd_deg;
  const double c_asa = table->c_asa_deg;
  for (int c = 0; c < n_c; c++) {
    const cdl_cluster_t *cl = &table->clusters[c];
    state->delay_s[c] = cl->delay_norm * delay_spread_ns * 1e-9;
    /* UE motion assumed along +x → Doppler centroid = f_max · cos(AoA). */
    state->doppler_bias_hz[c] = f_d_max_hz *
                                cos(cl->aoa_deg * MACEMU_CDL_PI / 180.0);
    /* Single-ray steering vectors — retained for the legacy
     * compute_h_prb fallback path and for the boot-time sanity log. */
    cdl_steering_ula(cl->aod_deg, cl->zod_deg, n_tx,
                     &state->a_tx[(size_t)c * n_tx]);
    cdl_steering_ula(cl->aoa_deg, cl->zoa_deg, n_rx,
                     &state->a_rx[(size_t)c * n_rx]);

    double _Complex *M = &state->outer_prod[(size_t)c * n_rx * n_tx];

    if (c == table->los_idx || c_asd <= 0.0 || c_asa <= 0.0) {
      /* LOS or no-spread fallback: single deterministic ray. */
      const double _Complex *atx = &state->a_tx[(size_t)c * n_tx];
      const double _Complex *arx = &state->a_rx[(size_t)c * n_rx];
      for (int r = 0; r < n_rx; r++)
        for (int t = 0; t < n_tx; t++)
          M[r * n_tx + t] = arx[r] * conj(atx[t]);
      continue;
    }

    int perm[MACEMU_CDL_N_RAYS];
    cdl_perm(&rng, perm, MACEMU_CDL_N_RAYS);
    const double ray_amp = 1.0 / sqrt((double)MACEMU_CDL_N_RAYS);
    for (int m = 0; m < MACEMU_CDL_N_RAYS; m++) {
      const double aod_m = cl->aod_deg + c_asd * RAY_OFFSETS_ALPHA[m];
      const double aoa_m = cl->aoa_deg + c_asa * RAY_OFFSETS_ALPHA[perm[m]];
      double _Complex a_tx_m[8], a_rx_m[8]; /* n_tx, n_rx ≤ 8 in our scope */
      cdl_steering_ula(aod_m, cl->zod_deg, n_tx, a_tx_m);
      cdl_steering_ula(aoa_m, cl->zoa_deg, n_rx, a_rx_m);
      const double phi = cdl_uniform_pi(&rng);
      const double _Complex amp = ray_amp * (cos(phi) + I * sin(phi));
      for (int r = 0; r < n_rx; r++) {
        const double _Complex arx_amp = amp * a_rx_m[r];
        for (int t = 0; t < n_tx; t++)
          M[r * n_tx + t] += arx_amp * conj(a_tx_m[t]);
      }
    }
  }

  /* Initialize the Rayleigh-envelope Jakes fader. Non-deterministic
   * (random per-sinusoid phases driven by seed). */
  jakes_fader_init(&state->fader, n_c, powers_lin,
                   /*deterministic=*/false, f_d_max_hz, seed);
  return 0;
}

void macemu_cdl_state_free(macemu_cdl_state_t *state)
{
  if (!state) return;
  free(state->delay_s);
  free(state->doppler_bias_hz);
  free(state->a_tx);
  free(state->a_rx);
  free(state->sc_phase_table);
  free(state->outer_prod);
  state->delay_s = NULL;
  state->doppler_bias_hz = NULL;
  state->a_tx = NULL;
  state->a_rx = NULL;
  state->sc_phase_table = NULL;
  state->outer_prod = NULL;
  state->n_sc = 0;
}

int macemu_cdl_state_build_sc_tables(macemu_cdl_state_t *state,
                                      int n_sc,
                                      double scs_hz,
                                      int f_dc_sc)
{
  if (!state || n_sc <= 0 || scs_hz <= 0.0) return -1;
  const int n_c  = state->n_clusters;
  const int n_tx = state->n_tx;
  const int n_rx = state->n_rx;

  /* sc_phase_table[c][sc] = e^{-j 2π (sc - f_dc_sc) · scs_hz · τ_c}.
   * Layout: row-major [cluster][sc]. */
  state->sc_phase_table = malloc((size_t)n_c * n_sc * sizeof(double _Complex));
  if (!state->sc_phase_table) return -1;
  for (int c = 0; c < n_c; c++) {
    const double tau = state->delay_s[c];
    double _Complex *row = &state->sc_phase_table[(size_t)c * n_sc];
    for (int sc = 0; sc < n_sc; sc++) {
      const double f_off = ((double)(sc - f_dc_sc)) * scs_hz;
      const double phase = -2.0 * MACEMU_CDL_PI * f_off * tau;
      row[sc] = cos(phase) + I * sin(phase);
    }
  }

  /* outer_prod (per-cluster n_rx × n_tx matrix from 20-sub-ray
   * expansion) is now built in macemu_cdl_state_init — no work here. */
  (void)n_rx;
  (void)n_tx;

  state->n_sc = n_sc;
  return 0;
}

void macemu_cdl_compute_h_sc(const macemu_cdl_state_t *state,
                              const double _Complex *alpha_eff,
                              double time_s,
                              int sc,
                              double _Complex *H_out)
{
  (void)time_s; /* Doppler is already folded into alpha_eff; kept in the
                 * signature for forward-compat with non-cached callers. */
  const int n_c  = state->n_clusters;
  const int n_tx = state->n_tx;
  const int n_rx = state->n_rx;

  /* Zero output. */
  memset(H_out, 0, (size_t)n_rx * n_tx * sizeof(double _Complex));

  /* No table? Fall back to the cos/sin path so callers that didn't build
   * tables still work (e.g. ad-hoc frequency queries outside the BWP).
   * Note: this fallback path expects raw alpha (no Doppler folded in),
   * so it's not quite equivalent — caller is expected to use the
   * tables-built path when n_sc is set. */
  if (state->sc_phase_table == NULL || sc < 0 || sc >= state->n_sc) {
    macemu_cdl_compute_h_prb_alpha(state, alpha_eff, time_s, 0.0, H_out);
    return;
  }

  /* Pure tabulated path. Per cluster: 1 cmul (alpha_eff × phase) + n_rx·n_tx
   * cmulads against precomputed outer product. No cos/sin in the loop. */
  for (int c = 0; c < n_c; c++) {
    const double _Complex beta = alpha_eff[c]
        * state->sc_phase_table[(size_t)c * state->n_sc + sc];
    const double _Complex *op = &state->outer_prod[(size_t)c * n_rx * n_tx];
    for (int r = 0; r < n_rx; r++) {
      for (int t = 0; t < n_tx; t++) {
        H_out[r * n_tx + t] += beta * op[r * n_tx + t];
      }
    }
  }
}

void macemu_cdl_compute_h_prb_alpha(const macemu_cdl_state_t *state,
                                     const double _Complex *alpha,
                                     double time_s,
                                     double f_prb_offset_hz,
                                     double _Complex *H_out)
{
  const int n_c  = state->n_clusters;
  const int n_tx = state->n_tx;
  const int n_rx = state->n_rx;

  /* Zero output. */
  memset(H_out, 0, (size_t)n_rx * n_tx * sizeof(double _Complex));

  for (int c = 0; c < n_c; c++) {
    /* Apply cluster-specific Doppler bias + cluster delay phase per PRB.
     * Combined phase: 2π · (f_d,c · t  −  f_k · τ_c). */
    const double phase = 2.0 * MACEMU_CDL_PI *
                         (state->doppler_bias_hz[c] * time_s
                          - f_prb_offset_hz * state->delay_s[c]);
    const double _Complex shift = cos(phase) + I * sin(phase);
    const double _Complex beta  = alpha[c] * shift;

    /* Accumulate β · M_c into H, where M_c is the per-cluster 20-ray
     * outer product (38.901 §7.5 step 9, §7.7.1). M_c is precomputed
     * at init and is typically rank-2 per cluster — this is what
     * gives CDL its per-band rank variability vs the simplified
     * 1-ray model. */
    const double _Complex *op = &state->outer_prod[(size_t)c * n_rx * n_tx];
    for (int r = 0; r < n_rx; r++) {
      for (int t = 0; t < n_tx; t++) {
        H_out[r * n_tx + t] += beta * op[r * n_tx + t];
      }
    }
  }
}

void macemu_cdl_compute_h_prb(const macemu_cdl_state_t *state,
                              double time_s,
                              double f_prb_offset_hz,
                              double _Complex *H_out)
{
  /* Rayleigh envelope α_c(t) for all clusters — single-PRB convenience
   * wrapper. Callers walking many PRBs at the same time_s should use
   * macemu_cdl_compute_h_prb_alpha with a hoisted alpha[] instead. */
  double _Complex alpha[JAKES_MAX_TAPS];
  jakes_fader_evaluate(&state->fader, time_s, alpha);
  macemu_cdl_compute_h_prb_alpha(state, alpha, time_s, f_prb_offset_hz, H_out);
}
