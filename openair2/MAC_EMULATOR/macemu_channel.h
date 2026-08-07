/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * MAC Emulator — channel impairment model
 *
 * Per-UE channel = pathloss model + shadow fading + small-scale fading (Jakes).
 * Same channel for DL and UL (reciprocal).
 * BLER pipeline:
 *   link-budget SNR_avg → per-SC SNR_k = SNR_avg · |H_k|²
 *     → EESM(β[mcs])
 *     → Chase combining → Richards(MCS, nPRB) → ACK/NACK
 *
 * β values from Lagen et al. 2020, "NR PHY Abstraction for SLS",
 * arXiv:2001.10309, Table II (MCS Table 1).
 */

#ifndef MACEMU_CHANNEL_H
#define MACEMU_CHANNEL_H

#include <complex.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "macemu_common.h"
#include "common/platform_types.h"
#include "jakes_fader.h"
#include "cdl_channel.h"
#include "nfapi/open-nFAPI/nfapi/public_inc/nfapi_nr_interface_scf.h"

/* ---- Constants ---- */

#define MACEMU_MAX_TAPS JAKES_MAX_TAPS
/* RF chain phase mismatch tables: max physical antenna counts per side.
 * Phase-1 scope is 4-TX gNB × 2-RX UE, but we size for headroom. */
#define MACEMU_MAX_GNB_ANTENNAS 8
#define MACEMU_MAX_UE_ANTENNAS  4
#define MACEMU_JAKES_N_SINUSOIDS JAKES_N_SINUSOIDS
#define MACEMU_MAX_MCS 29           /* MCS 0..28 */
#define MACEMU_MAX_MCS_TABLES 3
#define MACEMU_MAX_NAME 64
#define MACEMU_MAX_PL_MODELS 16
#define MACEMU_MAX_FADING_PROFILES 16
#define MACEMU_MAX_RADIO_PROFILES 8
#define MACEMU_MAX_PRB 106          /* max supported carrier/allocation size; BLER curves stop here */
#define MACEMU_UE_ANTENNA_PORTS 2   /* current homogeneous UE geometry: 2RX/2TX, rank 1 or 2 */
#define MACEMU_DEFAULT_N_RB 106     /* default system BW in RBs */
#define MACEMU_DEFAULT_SCS_HZ 30000.0 /* default subcarrier spacing */
#define MACEMU_MAX_HARQ_PROCESSES 16

/* Direction axis into bler_params[].  Match is_downlink → MACEMU_DIR_DL. */
#define MACEMU_DIR_DL 0
#define MACEMU_DIR_UL 1
#define MACEMU_N_DIR  2

/* ---- Thread-safe PRNG ---- */
/* Core xorshift32 lives in jakes_fader.h (shared with rfsim) */

#define macemu_xorshift32       jakes_xorshift32
#define macemu_xorshift_uniform jakes_xorshift_uniform

/* Box-Muller: two uniforms → one standard normal (macemu-only) */
static inline double macemu_xorshift_randn(uint32_t *state)
{
  double u1 = jakes_xorshift_uniform(state);
  double u2 = jakes_xorshift_uniform(state);
  return sqrt(-2.0 * log(u1)) * cos(2.0 * 3.14159265358979323846 * u2);
}

/* ---- Path loss models ---- */

typedef enum {
  MACEMU_PL_NONE = 0,
  MACEMU_PL_FREE_SPACE, /* FSPL = 32.4 + 20*log10(d_m) + 20*log10(f_GHz) */
  MACEMU_PL_FIXED,      /* constant PL in dB */
  MACEMU_PL_UMI_LOS,    /* 3GPP TR 38.901 Table 7.4.1-1 UMi-Street Canyon LOS */
  MACEMU_PL_UMI_NLOS,   /* 3GPP TR 38.901 Table 7.4.1-1 UMi-Street Canyon NLOS */
  MACEMU_PL_UMA_LOS,    /* 3GPP TR 38.901 Table 7.4.1-1 UMa LOS */
  MACEMU_PL_UMA_NLOS    /* 3GPP TR 38.901 Table 7.4.1-1 UMa NLOS */
} macemu_pathloss_type_t;

typedef struct {
  char name[MACEMU_MAX_NAME];
  macemu_pathloss_type_t type;
  double frequency_ghz;  /* carrier frequency in GHz */
  double fixed_db;       /* for PL_FIXED */
  double h_bs;           /* base station height in m (default 10 for UMi, 25 for UMa) */
  double h_ut;           /* UE height in m (default 1.5) */
} macemu_pathloss_model_t;

/* 3GPP TR 38.901 O2I penetration loss type */
typedef enum {
  MACEMU_O2I_NONE = 0,
  MACEMU_O2I_LOW_LOSS,  /* glass/IRR glass: PL_tw=5dB, σ=4.4dB */
  MACEMU_O2I_HIGH_LOSS  /* concrete/brick:  PL_tw=23dB, σ=6.5dB */
} macemu_o2i_type_t;

/* ---- Radio profiles (hardware mismatch) ---- */

/* Measured deviation of a real radio link from the reference BLER curves:
 *   P(NACK) = phi + (1 - phi) * BLER_{m,w}(snr_eff + b_m)
 * where phi is a residual error floor and b_m displaces the curve of MCS m.
 * Values are fitted from hardware campaigns (see fit_mismatch_model.py).
 * Applied at the ACK/NACK decision ONLY: synthesized measurements (CQI,
 * SRS, per-RB SINR) deliberately do not see the mismatch, mirroring real
 * hardware whose channel-quality reports do not know the receiver's curve
 * displacement. All-zero profile == reference behavior. */
typedef struct {
  char name[MACEMU_MAX_NAME];
  double bler_floor;                    /* phi in [0,1); 0 = no floor */
  /* Linear displacement law measured on hardware: each MCS step costs
   * |slope| dB more input SNR than the reference curves predict.
   * shift(m) = mcs_shift_slope_db * m, added to the effective SNR before
   * the curve lookup (negative slope = high MCS harder; any constant
   * offset is equivalent to path loss and therefore omitted). */
  double mcs_shift_slope_db;            /* beta in dB per MCS step; 0 = none */
  /* Control-plane (PUCCH F0) DTX model: the gNB fails to detect the HARQ
   * feedback the UE sent, counts DTX and treats it as NACK. Mechanism:
   * the received delay profile's power-weighted centroid wanders as taps
   * fade; a real detector windows the delay domain, so excursions beyond
   * the window lose detection confidence. Structurally zero for
   * short-delay-spread channels (TDLA30's 290 ns extent cannot excurse),
   * grows with delay spread — per-channel DTX rates emerge from the PDP;
   * the two parameters are rig-level detector properties. See the model
   * note (incl. rejected alternatives) in macemu_channel.c.
   * Off by default (window 0 = reference behavior). */
  double pucch_dtx_window_ns;           /* detector delay window; 0 = off */
  double pucch_dtx_sigma_ns;            /* timing-estimation noise (ns) */
  double pucch_dtx_tcorr_ms;            /* correlation time of the timing-error
                                         * process (tracking-loop memory);
                                         * 0 = i.i.d. per occasion. Same
                                         * Gaussian marginal either way, so
                                         * DTX *rates* are unaffected — only
                                         * their burst structure. */
  /* Receiver tracking dispersion under time-varying channels: a per-TB
   * Gaussian perturbation of the effective SNR at the ACK/NACK decision,
   * with sigma = kappa * doppler_hz (a fixed-bandwidth receiver chasing a
   * faster channel mistracks proportionally more, in the loop-faster-
   * than-channel regime) and correlation time = the channel coherence
   * time 0.423/doppler (derived, not fitted). Structural properties:
   * exactly zero on static channels (matches the static campaign's
   * sigma~0), invisible to block-fading link simulations (matches the
   * dlsim ground truth), channel-uniform at fixed Doppler. Single
   * rig-level parameter kappa; 0 = off. DL only (calibration basis). */
  double tracking_sigma_db_per_hz;      /* kappa; sigma_dB = kappa * f_d */
} macemu_radio_profile_t;

/* ---- Fading profiles ---- */

/* Built-in 3GPP tap profile (delays in ns, powers in dB) */
typedef struct {
  const char *name;
  int n_taps;
  double delays_ns[MACEMU_MAX_TAPS];
  double powers_dB[MACEMU_MAX_TAPS];
} macemu_tap_profile_t;

typedef struct {
  char name[MACEMU_MAX_NAME];
  const macemu_tap_profile_t *tap_profile;
  double doppler_hz;
  uint32_t channel_seed;  /* Jakes seed for reproducible realizations (0 = use macemu default) */

  /* CDL (38.901 §7.7.1). When is_cdl=1, the channel uses a clustered model
   * with angular geometry (CDL-A..E), consumed by the CDL generator.
   * tap_profile is ignored in CDL mode; delays come from the CDL table scaled
   * by delay_spread_ns. */
  int is_cdl;             /* 0 = jakes (legacy), 1 = CDL */
  char cdl_profile;       /* 'A'..'E' when is_cdl=1 */
  double delay_spread_ns; /* CDL delay-spread scaling (ns) when is_cdl=1 */

  /* Intermittent (move/pause) mobility: doppler_hz applies while MOVING and
   * the channel is FROZEN while paused.  Pause durations ~ truncated
   * Pareto(pause_beta) on [pause_min_s, pause_max_s] (Rhee et al. ToN 2011
   * pedestrian traces; Song et al. Nat. Phys. 2010: beta = 0.8±0.1); move
   * episodes ~ Exp(move_mean_s) at walking pace (SLAW).  Implemented as a
   * per-UE TIME WARP: channel time advances only while moving — phase-
   * continuous at transitions, stateless, and consistent across every
   * consumer (BLER, SRS, CSI, per-RB PUSCH SINR report). */
  int intermittent;       /* yaml: intermittent: true */
  double pause_beta;      /* yaml: pause_beta   (default 0.8) */
  double pause_min_s;     /* yaml: pause_min_s  (default 30) */
  double pause_max_s;     /* yaml: pause_max_s  (default 300) */
  double move_mean_s;     /* yaml: move_mean_s  (default 60) */
  double pause_doppler_hz; /* yaml: pause_doppler_hz (default 0 = frozen).
                            * >0 keeps the channel evolving during pauses at
                            * this Doppler (e.g. 0.5 Hz environmental scatter
                            * on a stationary device) instead of freezing;
                            * realized as a slowed time-warp rate
                            * pause_doppler_hz/doppler_hz. */
} macemu_fading_profile_t;

/* Per-UE Jakes fader state.
 * Wraps the shared jakes_fader_t (from jakes_fader.h) and adds
 * physical delays for macemu's frequency-domain H(f) computation. */
typedef struct {
  jakes_fader_t jakes;                   /* shared Jakes fader state */
  bool initialized;
  double delays_ns[MACEMU_MAX_TAPS];     /* physical tap delays in ns */
  /* Precomputed per-(subcarrier, tap) phase factors:
   *   phase_table[k_abs * n_taps + l] = cexp(-j·2π·(k_abs - n_rb_dl·6)·delays_ns[l]·1e-9·scs_hz)
   * Time-invariant (delays + scs are fixed at fader init), so we hoist
   * cexp() out of the hot path. Saves ~12 k cexp/call in
   * jakes_compute_sc_power — the dominant cost in
   * macemu_channel_block_error. Memory: ~180 KB per UE at 106 PRBs / 9 taps. */
  double complex *phase_table;
  int phase_table_n_sc;                  /* n_rb_dl * 12 at init time */
  int phase_table_n_taps;                /* n_taps at init time */
} macemu_jakes_fader_t;

/* ---- Richards BLER curve ---- */

typedef struct {
  double a, b, c;
  bool valid;
} macemu_richards_params_t;

/* ---- Global configuration ---- */

typedef struct {
  double tx_power_dbm;
  double antenna_gain_dbi;
  double noise_figure_db;
} macemu_gnb_config_t;

/* ---- Per-UE channel ---- */

typedef struct {
  bool has_channel;

  /* Large-scale */
  const macemu_pathloss_model_t *pl_model;
  double distance_m;
  double shadow_std_db;
  double shadow_db;      /* drawn N(0, σ²) at init */
  macemu_o2i_type_t o2i; /* O2I penetration type */
  double o2i_db;         /* drawn at init: PL_tw + 0.5*d_indoor + N(0,σ²) */
  double pathloss_db;    /* PL(d) + shadow + O2I */

  /* Small-scale fading */
  const macemu_fading_profile_t *fading;

  /* Intermittent-mobility time warp (n_warp_ep == 0 → always moving at the
   * profile doppler, i.e. legacy behavior).  Epoch i spans
   * [warp_t[i], warp_t[i+1]); warp_tau[i] = accumulated channel time at its
   * start (moving epochs add their full duration, pauses add
   * warp_pause_rate*duration); channel time = warp_tau[i] +
   * (t - warp_t[i]) * (moving ? 1 : warp_pause_rate). */
#define MACEMU_MAX_WARP_EP 64
  int n_warp_ep;
  double warp_t[MACEMU_MAX_WARP_EP];
  double warp_tau[MACEMU_MAX_WARP_EP];
  uint8_t warp_moving[MACEMU_MAX_WARP_EP];
  double warp_pause_rate; /* channel-time advance rate during pauses
                           * (pause_doppler_hz/doppler_hz; 0 = frozen) */

  /* Per-UE antenna gain (symmetric TX/RX) */
  double antenna_gain_dbi;

  /* Hardware mismatch profile (NULL = ideal reference behavior) */
  const macemu_radio_profile_t *radio;

  /* Per-UE PRNG for thread-safe BLER coin flip */
  uint32_t prng_state;

  /* CDL spatial channel state (set when fading->is_cdl=1, else NULL).
   * Allocated by macemu_channel_init_cdl_states after gNB MIMO config is read. */
  macemu_cdl_state_t *cdl_state;

  /* Per-UE RX RF chain phase mismatch (TX is the reference = 1). Drawn
   * at init from uniform((1-α)·[-π, π]). See macemu_channel_state_t's
   * reciprocity_alpha comment. */
  double _Complex ue_rx_rf_phase[MACEMU_MAX_UE_ANTENNAS];
} macemu_ue_channel_t;

/* ---- Module state (extern for parser) ---- */

typedef struct {
  macemu_gnb_config_t gnb;
  double ue_noise_figure_db;
  double ue_antenna_gain_dbi;

  macemu_pathloss_model_t pl_models[MACEMU_MAX_PL_MODELS];
  int num_pl_models;

  macemu_fading_profile_t fading_profiles[MACEMU_MAX_FADING_PROFILES];
  int num_fading_profiles;

  macemu_radio_profile_t radio_profiles[MACEMU_MAX_RADIO_PROFILES];
  int num_radio_profiles;

  macemu_ue_channel_t ue_channels[MACEMU_MAX_UES];
  macemu_jakes_fader_t ue_faders[MACEMU_MAX_UES];

  /* Per-PRB Richards BLER params: [direction][mcs_table][nprb][mcs].
   * direction: MACEMU_DIR_DL or MACEMU_DIR_UL.  Loaded from
   * bler_params_dir{_ul}/rb{N}/table{T}_params.csv. */
  macemu_richards_params_t bler_params[MACEMU_N_DIR][MACEMU_MAX_MCS_TABLES]
                                      [MACEMU_MAX_PRB + 1][MACEMU_MAX_MCS];
  bool bler_params_loaded[MACEMU_N_DIR][MACEMU_MAX_MCS_TABLES];
  int bler_prb_min[MACEMU_N_DIR][MACEMU_MAX_MCS_TABLES];
  int bler_prb_max[MACEMU_N_DIR][MACEMU_MAX_MCS_TABLES];
  char bler_params_dir[256];      /* DL — backwards-compat name */
  char bler_params_dir_ul[256];   /* UL */

  /* System parameters (set from YAML or gNB config) */
  double scs_hz;    /* subcarrier spacing in Hz */
  int n_rb_dl;      /* shared DL/UL carrier bandwidth in RBs (symmetric carrier required) */
  /* Optional sinusoidal large-scale path-loss variation used to exercise
   * mobility across the UE power-cap boundary. Zero swing disables it. */
  double pathloss_swing_db;
  double pathloss_period_s;

  /* MIMO config from gNB radio_config (authoritative).
   * Per-UE maxMIMO overrides read from UE->sc_info at attach, not cached. */
  int nb_antennas_tx;     /* gNB DL ports (pdsch N1*N2*XP) */
  int nb_antennas_rx;     /* gNB UL ports (pusch_AntennaPorts) */
  int max_dl_mimo_layers; /* radio_config.maxMIMO_layers — gNB-wide cap */

  /* Chase combining: accumulated effective SNR per HARQ process.
   * [0]=UL, [1]=DL. Summed in linear domain across retransmissions. */
  double harq_snr_acc[2][MACEMU_MAX_UES][MACEMU_MAX_HARQ_PROCESSES];

  /* SRS estimation noise injection.
   * When enabled, adds circular Gaussian noise to channel estimates
   * matching OAI L1's LS estimation + interpolation noise profile.
   * Calibrated from nr_srssim measurements. */
  bool srs_noise_enabled;
  bool srs_power_control;  /* false = hardcoded AMP (current OAI UE L1 behavior) */
  bool srs_single_sample;  /* match rfsim L1 FAPI: one H(f) sample per PRG at its
                            * first subcarrier, instead of geometric mean over all
                            * comb positions. Default false (geometric mean). */

  /* Bypass EESM β: use SNR_eff = snr_avg * mean(|H_k|²). Useful when Lagen
   * TDL-fitted β values give pessimistic BLER on rich-multipath channels. */
  bool use_linear_mean_snr;

  /* RF chain reciprocity knob ∈ [0, 1] — models calibration quality.
   *   1.0  : perfect calibration. D_g_rx = D_g_tx = I, D_u_rx = D_u_tx = I.
   *          SRS-observed UL channel equals H_dl^T exactly.
   *   <1.0 : per-antenna phase mismatch drawn at init from
   *          uniform((1-alpha)·[-π, π]). D_rx ≠ D_tx, so SRS sees a
   *          phase-rotated channel that does NOT match H_dl^T.
   *
   * Important: this is a diagonal unitary on the receive side. All
   * capacity-based metrics that operate via Hᴴ·H or H·Hᴴ are invariant
   * under it (Dᴴ·D = I), so DL RI/PMI/CQI selection is unaffected by
   * α. The flag's behavioral effect only appears in code paths that
   * use SRS to infer DL channel (not present in current build —
   * future-proof infrastructure for SRS-based DL precoding studies).
   *
   * Tables populated at init from a deterministic seed so realizations
   * reproduce. gnb_rx_rf_phase[g] covers the gNB UL-RX antennas;
   * per-UE rx phases live in ue_channels[].ue_rx_rf_phase[u]. */
  double reciprocity_alpha;
  double _Complex gnb_rx_rf_phase[MACEMU_MAX_GNB_ANTENNAS];

  bool initialized;
} macemu_channel_state_t;

extern macemu_channel_state_t macemu_chan;

/* ---- Public API ---- */

int macemu_channel_init(const char *yaml_path);

/* After macemu_channel_init has parsed the YAML and the gNB radio_config
 * MIMO ports have been read, instantiate per-UE CDL state for any UE whose
 * fading profile has is_cdl=1. Logs eigenvalue sanity for the first CDL UE. */
void macemu_channel_init_cdl_states(int n_tx, int n_rx);

/* Populate RF chain mismatch phase tables based on the reciprocity_alpha
 * knob. Called from macemu_gnb_init after antenna counts are known but
 * before CDL channel evaluations start. Deterministic from a fixed seed
 * (0xAFB1CE11) so runs reproduce. With alpha=1, all phases are set to 0
 * (no mismatch) — current code paths are byte-identical to before. */
void macemu_channel_init_rf_mismatch(int n_gnb_rx, int n_ue_rx);

/* Release per-UE CDL state. Called from macemu_gnb_stop. */
void macemu_channel_free_cdl_states(void);

/* DL TB success/failure decision. For CDL UEs with n_layers ≥ 1 and a
 * non-zero pm_index, runs the 3GPP-style L2S MIMO BLER mapping:
 *
 *   - Per-PRB H[k] from the CDL channel (TR 38.901 §7.7.1)
 *   - Apply gNB-chosen codebook precoder W (TS 38.214 §5.2.2.2.1
 *     Type-I single-panel) with equal-power per-layer allocation
 *     (TS 38.211 §6.3.1.5): H_eff[k] = H[k] · W
 *   - Per-layer post-MMSE SINR via closed-form 2×2 inverse of
 *     M̃ = I_R + (SNR/R) · H_effᴴ H_eff  (Tse & Viswanath §8.3.3;
 *     equivalent to LTE-era 3GPP TR 36.829 §5.2.1, unchanged for NR)
 *   - EESM aggregation over (PRB × layer) per-sample SINRs with the
 *     MCS's β (Brueninghaus PIMRC'05; β_MCS calibrated against
 *     TR 38.802 link-level curves)
 *   - Richards BLER curve lookup at the resulting SNR_eff
 *
 * For non-CDL UEs (TDL Jakes, AWGN) or n_layers == 0, falls back to
 * the legacy scalar |H_k|² + EESM path. UL ignores n_layers/pm_index. */
bool macemu_channel_block_error(uint8_t ue_id, bool is_downlink,
                                uint8_t mcs, uint8_t mcs_table,
                                uint16_t start_prb, uint16_t num_prbs,
                                double time_s, double ul_tx_power_dbm,
                                uint8_t harq_id, uint8_t harq_round,
                                uint8_t n_layers, uint16_t pm_index,
                                uint8_t ul_n_layers, uint8_t ul_tpmi);

/* Average DL SNR (dB) for this UE at the current instant, including any
 * time-varying pathloss component.  Backs the UE-side radio-link-monitoring
 * injection (macemu_ue.c): out-of-sync below the Qout threshold so the stock
 * N310/T310 RLF machinery works in emulation.  Returns +100 dB (perfect)
 * when no channel model is configured. */
double macemu_channel_get_dl_snr_db(uint8_t ue_id);

/* Genie UL MCS oracle: highest MCS whose true-channel first-TX BLER <=
 * bler_target for this grant, using the same SNR_eff/Richards model as
 * macemu_channel_block_error at the UE's real PC-loop tx power.  Backs the
 * "macemu_genie" ul_mcs_select policy (macemu_sched_policies.c). */
uint8_t macemu_channel_ul_genie_mcs(uint8_t ue_id, double time_s,
                                    uint16_t start_prb, uint16_t num_prbs,
                                    double ul_tx_power_dbm, uint8_t mcs_table,
                                    uint8_t ul_n_layers, uint8_t ul_tpmi,
                                    double bler_target);

/* Control-plane error: PUCCH F0 DTX at the gNB detector for one HARQ
 * feedback occasion (1 = feedback lost, 0 = detected). The caller injects
 * a forced NACK on 1 (macemu synthesizes DL HARQ gNB-side, so a lost
 * PUCCH is exactly a NACK with DTX accounting). No-op unless the UE's
 * radio profile sets pucch_dtx_window_ns > 0. */
int macemu_channel_pucch_dtx(uint8_t ue_id, double time_s);

void macemu_channel_generate_srs(c16_t *channel_matrix,
                                 uint16_t num_gnb_antennas,
                                 uint16_t num_ue_ports,
                                 uint16_t num_prgs,
                                 uint16_t prg_size,
                                 uint8_t ue_id,
                                 double time_s,
                                 uint16_t srs_start_rb,
                                 uint8_t comb_size);

double macemu_channel_get_pathloss(uint8_t ue_id);

/* UL SNR in dB for a given UE, TX power, and allocation size.
 * Returns large positive value (perfect channel) if UE has no channel model. */
double macemu_channel_get_ul_snr_db(uint8_t ue_id, double tx_power_dbm, int num_prbs);

/* Synthesize a wideband DL CQI for the given UE at simulation time time_s.
 *
 * Computes per-RE |H_k|² from the Jakes channel realization at time_s,
 * combines with the link-budget average SNR, and iterates candidate CQIs
 * 15→1 looking for the highest one whose equivalent-MCS Richards BLER on
 * the EESM effective SNR is ≤ 10% (3GPP TS 38.214 §5.2.2.1, Table 1).
 *
 * This is the most-spec-faithful CQI procedure: each candidate CQI maps
 * to an equivalent MCS, EESM uses that MCS's β, and BLER comes from the
 * same Richards curves that macemu_channel_block_error uses for actual TB
 * decisions. So the CQI reported and the BLER experienced are coherent.
 *
 * Returns CQI in [0, 15]. UEs without a channel model report max (15). */
uint8_t macemu_channel_compute_dl_cqi_table1(uint8_t ue_id, double time_s);

/* Read + reset the CQI-compute profile counters (latency stats over many
 * macemu_channel_compute_dl_cqi_table1 calls).  All times in ns.
 * hist_us bins are <1, <5, <10, <50, <100, <500, <1000, ≥1000 µs. */
void macemu_channel_get_cqi_compute_prof(uint64_t *calls,
                                         uint64_t *sum_ns,
                                         uint64_t *max_ns,
                                         uint64_t hist_us[8]);

/* CSI-RS RSRP per RE, in dBm (clamped to int16_t range).
 * UEs without a channel model report 0 dBm. */
int16_t macemu_channel_compute_dl_rsrp_dbm(uint8_t ue_id);

/* Wideband CSI snapshot — eigenvalues of (1/N)·Σ_k H_k H_k^H over the
 * BWP plus rank decision, per-rank CQI, and 4-port type-1 single-panel
 * PMI. Phase-1 scope: n_rx == 2 only (2-RX UEs). For n_rx == 1 or
 * non-CDL UEs we return ri=1, eig=[trace, 0], cqi=0, pmi_x1=pmi_x2=0
 * (caller must fall back to compute_dl_cqi_table1). */
typedef struct {
  int ri;             /* 1 or 2; max rank caps at min(n_tx, n_rx, max_dl_mimo_layers) */
  double eig_wb[2];   /* eigenvalues sorted descending; second is 0 if rank-1 channel */
  double snr_avg_db;  /* link-budget average DL SNR (pre-channel) used in rank rule */
  uint8_t cqi;        /* per-rank CQI from EESM over per-sample per-layer SNRs;
                       * 0 = "not computed" (non-CDL or no BLER curves) */
  uint8_t pmi_x1;     /* packed i13 | i12 | i11 per gNB scheduler bit layout
                       * (gNB_scheduler_primitives.c:196-202). 0 if not computed. */
  uint8_t pmi_x2;     /* i2 component of PMI; 0 if not computed. */
  /* Subband-rank diagnostic for SRS-reciprocity-based subband
   * scheduling: how many per-PRB samples favor rank-2 (using the same
   * capacity rule + hysteresis as the wideband selector), and the
   * longest CONTIGUOUS run of rank-2-favorable PRBs (since PDSCH
   * allocations must be contiguous, only a contiguous run is
   * schedulable as a single rank-2 TB). When ri==1 but
   * subband_max_contig_r2 ≥ some min-TB-size threshold, that's the
   * real exploitable gap. */
  uint8_t subband_count;
  uint8_t subband_rank2_count;
  uint8_t subband_max_contig_r2;
} macemu_csi_t;

/* Hand the gNB-side 4-port codebook (OAI's init_DL_MIMO_codebook output)
 * to the channel layer so compute_wb_csi can search it. Called once
 * from macemu_gnb_init after RC.nrmac[0]->config[0].pmi_list is built.
 *
 *  - list:                  the full per-rank concatenated PMI list
 *  - precoding_matrix_size: per-rank codeword counts (size = max_layers)
 *  - max_layers, N1, N2:    spec parameters needed to decode pm_idx
 *                           back to (i11, i12, i13, i2) bit fields. */
void macemu_channel_set_pmi_codebook(const nfapi_nr_pm_list_t *list,
                                      const int *precoding_matrix_size,
                                      int max_layers,
                                      int N1, int N2);

/* Wideband CSI for ue_id at time_s.
 *
 * Walks every PRB across the BWP, averages H_k H_k^H over its 12
 * subcarriers, and applies a per-PRB capacity vote for wideband rank.
 * Carrier bandwidths above MACEMU_MAX_PRB are rejected at gNB init because
 * the fitted BLER waterfall set and the channel-model buffers stop at 106.
 *
 * Fidelity note: this is MORE capable than the OAI UE L1 today, which
 * rejects 4-port RI/PMI computation for 2-RX UEs (csi_rx.c:433 / :659).
 * macemu deliberately bypasses that L1 gap to enable rank-2 scheduler
 * studies in 4-TX×2-RX. See doc/MAC/macemu.md "CSI fidelity" section.
 *
 * Cost: O(n_rb × 12 × n_clusters × n_tx × n_rx) complex muls. */
void macemu_channel_compute_wb_csi(uint8_t ue_id, double time_s,
                                    macemu_csi_t *csi_out);

/* Accumulate one wb_csi result into the shared RI distribution counters.
 * Called from the CQI worker after each compute_wb_csi. Thread-safe via
 * atomics — the slot thread reads + resets the counters in the periodic
 * log driver. */
void macemu_channel_csi_dist_accumulate(const macemu_csi_t *csi);

/* Periodic RI-distribution log: reads + resets the shared accumulators,
 * emits one aggregate line. Cheap (no per-UE compute) — runs on the slot
 * thread but only touches a handful of atomics. The actual CSI work is
 * done by the CQI worker via csi_dist_accumulate(). */
void macemu_channel_log_csi_distribution(void);

/* Convert SNR (dB) to FAPI ul_cqi: ul_cqi = (SNR_dB * 10 + 640) / 5, clamped to [0, 255] */
static inline uint8_t macemu_snr_to_ul_cqi(double snr_db)
{
  int v = (int)((snr_db * 10.0 + 640.0) / 5.0);
  if (v < 0) return 0;
  if (v > 254) return 254; /* 0xFF = DTX/invalid */
  return (uint8_t)v;
}

bool macemu_channel_compute_cfr(uint8_t ue_id, double time_s,
                                uint16_t n_subcarriers, c16_t *cfr_out);

/* Read + reset sub-block profile counters for macemu_channel_block_error
 * (Jakes-fader path). All times in ns; *_max is per-call peak, *_sum is
 * cumulative since last call.  See macemu_gnb.c slot-thread stat dump. */
void macemu_channel_get_block_error_prof(uint64_t *jakes_sum_ns, uint64_t *jakes_max_ns,
                                          uint64_t *scp_sum_ns,   uint64_t *scp_max_ns,
                                          uint64_t *eesm_sum_ns,  uint64_t *eesm_max_ns,
                                          uint64_t *calls);

/* ---- Internal (used by parser) ---- */

const macemu_tap_profile_t *macemu_find_tap_profile(const char *name);
int macemu_channel_parse_yaml(const char *yaml_path);

#endif /* MACEMU_CHANNEL_H */
