/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * CDL channel generator — assembles H[n_rx, n_tx] per PRB from a CDL cluster
 * table (38.901 §7.7.1) + UE/gNB array geometry + time-evolving envelope.
 *
 * Temporal model (NOT strictly 38.901):
 *  38.901 specifies per-ray Dopplers (each of 20 sub-rays has its own
 *  Doppler from its AoA).  We instead use one Rayleigh envelope per
 *  cluster via jakes_fader_t (Clarke's omnidirectional spectrum) plus a
 *  deterministic directional Doppler bias e^{j 2π f_max·cos(AoA_n) t}
 *  per cluster.  Captures the cluster-specific Doppler centroid + the
 *  statistical Rayleigh envelope (CLT over 20 rays) but the per-cluster
 *  Doppler BANDWIDTH is wider than spec.
 *
 * Spatial model (strict 38.901):
 *  Full 20-sub-ray intra-cluster expansion (Tables 7.5-3, 7.7.1).
 *  For each NLOS cluster, 20 sub-rays at AoD/AoA = cluster_center ±
 *  c_ASD/c_ASA · α_m offsets, with random AoA-AoD pairing per cluster
 *  (§7.5 step 9) and uniform [-π,π) initial phases.  Sub-rays are
 *  summed coherently at init into a per-cluster outer-product matrix
 *  M_c (n_rx × n_tx complex).  M_c is typically rank-2 per cluster —
 *  this is what gives CDL its per-band rank variability that the
 *  earlier 1-ray simplification missed.  LOS clusters (CDL-D/E) keep
 *  the single-ray rank-1 outer product.
 *
 * Phase-1 array simplifications:
 *  - ULA at both ends, lambda/2 spacing along x-axis (no UPA, no polarization)
 *  - UE motion assumed along +x (direction_of_motion = 0 radians)
 *
 * H per (PRB, time):
 *   H[rx,tx](k, t) = Σ_c α_c(t) · e^{j 2π f_d,c t} · e^{-j 2π f_k τ_c}
 *                       · a_rx(AoA_c, ZoA_c)[rx] · conj(a_tx(AoD_c, ZoD_c)[tx])
 *
 * Spec ref: 38.901 v17.0.0 §7.7.1, Tables 7.7.1-1..5.
 */

#ifndef MACEMU_CDL_CHANNEL_H
#define MACEMU_CDL_CHANNEL_H

#include <complex.h>
#include <stdint.h>
#include "cdl_tables.h"
#include "jakes_fader.h"

typedef struct {
  int n_clusters;
  int n_tx;
  int n_rx;

  /* Per-cluster precomputed values. Sizes: n_clusters / n_clusters · n_tx /
   * n_clusters · n_rx. Allocated by macemu_cdl_state_init. */
  double *delay_s;            /* physical cluster delay in seconds */
  double *doppler_bias_hz;    /* f_d_max * cos(AoA_rad) per cluster */
  double _Complex *a_tx;      /* steering vectors, layout [cluster][tx] */
  double _Complex *a_rx;      /* steering vectors, layout [cluster][rx] */

  /* Rayleigh envelope via Clarke's model. n_taps = n_clusters; per-tap
   * power equals the cluster's normalized linear power so jakes_fader
   * evaluate() returns sqrt(P_c)-weighted complex coefficients. */
  jakes_fader_t fader;

  /* Precomputed per-cluster per-SC delay phase e^{-j 2π f_sc τ_c}.
   * Static in (f_sc, τ_c) so we precompute once at init and reuse for
   * every channel query. Same caching pattern as the Jakes per-SC
   * phase_table in macemu_channel.c. Layout: [cluster][sc], sized
   * n_clusters × n_sc. NULL if state was initialized without a
   * frequency grid (legacy compute_h_prb path still works via cos/sin). */
  double _Complex *sc_phase_table;
  int n_sc;                   /* number of SCs the table covers, 0 if absent */

  /* Precomputed per-cluster spatial outer product op[c][r][t] =
   * a_rx[c,r] · conj(a_tx[c,t]). Static in array geometry. Lets the
   * per-SC accumulation be a single complex muladd per (cluster, r, t).
   * Layout: [cluster][r][t], sized n_clusters × n_rx × n_tx. */
  double _Complex *outer_prod;
} macemu_cdl_state_t;

/* Build per-UE CDL state from a cluster table.  Returns 0 on success.
 * delay_spread_ns: physical delay spread for delay_norm scaling.
 * f_d_max_hz:     maximum Doppler (Hz) — feeds Clarke spectrum AND
 *                 per-cluster directional bias.
 * seed:           PRNG seed for the underlying jakes_fader. */
int  macemu_cdl_state_init(macemu_cdl_state_t *state,
                           const cdl_table_t *table,
                           double delay_spread_ns,
                           double f_d_max_hz,
                           int n_tx, int n_rx,
                           uint32_t seed);

/* Release dynamic buffers in state. State struct itself is caller-owned. */
void macemu_cdl_state_free(macemu_cdl_state_t *state);

/* Compute H[n_rx · n_tx] (row-major: rx*n_tx + tx) at time t (seconds)
 * for one PRB at frequency offset f_prb_offset_hz (relative to whatever
 * reference is consistent across calls — only differences matter).
 * H_out must have at least n_rx * n_tx complex entries. */
void macemu_cdl_compute_h_prb(const macemu_cdl_state_t *state,
                              double time_s,
                              double f_prb_offset_hz,
                              double _Complex *H_out);

/* Allocate + fill the per-SC delay phase table and per-cluster outer
 * product. Call after macemu_cdl_state_init once the BWP frequency grid
 * is known. f_dc_sc is the SC index that maps to f_offset_hz = 0 — for
 * a centered BWP that's n_sc/2. Subsequent compute_h_sc() calls will
 * use the precomputed tables; compute_h_prb / compute_h_prb_alpha
 * remain available for ad-hoc frequency queries. */
int  macemu_cdl_state_build_sc_tables(macemu_cdl_state_t *state,
                                       int n_sc,
                                       double scs_hz,
                                       int f_dc_sc);

/* Compute H[n_rx · n_tx] at SC index sc (0..n_sc-1) using the
 * precomputed phase table + outer product. alpha_eff[] is the Jakes
 * envelope WITH the per-cluster Doppler bias already folded in:
 *   alpha_eff[c] = alpha[c] · e^{j 2π f_d,c · t}
 * The caller must hoist this outside the per-SC loop (same time_s for
 * all SCs ⇒ same Doppler shift). Inner loop is a single complex
 * muladd per (cluster, r, t) — no cos/sin. */
void macemu_cdl_compute_h_sc(const macemu_cdl_state_t *state,
                              const double _Complex *alpha_eff,
                              double time_s,
                              int sc,
                              double _Complex *H_out);

/* Same as macemu_cdl_compute_h_prb but takes a pre-evaluated Jakes
 * envelope alpha[n_clusters] (from jakes_fader_evaluate). Use this when
 * computing H across many PRBs at the same time_s — the envelope is
 * frequency-flat so re-evaluating it per PRB is wasted work. alpha must
 * have at least n_clusters complex entries. */
void macemu_cdl_compute_h_prb_alpha(const macemu_cdl_state_t *state,
                                     const double _Complex *alpha,
                                     double time_s,
                                     double f_prb_offset_hz,
                                     double _Complex *H_out);

#endif /* MACEMU_CDL_CHANNEL_H */
