/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief Frequency-selective UL PUSCH allocation policy (rate-weighted DP).
 *
 * nr_ul_freqsel_dp — per new-data UE, build ONE candidate interval: the
 * contiguous window (fair-share width) that maximizes an expected-rate proxy
 * computed from the RAW per-RB SRS channel estimates with the grant's actual
 * rank/TPMI:
 *
 *     R(s) = sum_{k in [s, s+w)} sum_l log2(1 + gamma_l(k))
 *
 * gamma_l(k) is the per-layer post-MMSE SINR, so rank-2 conditioning is
 * visible (a strong but ill-conditioned RB is bad for 2 layers — invisible
 * to Frobenius energy).  Then pick a maximum-utility subset of
 * non-overlapping intervals (weighted interval scheduling DP, utility =
 * PF weight x R) under the per-slot UE cap, and fall back to PF
 * largest-free-block for UEs without a usable interval.
 *
 * Estimation discipline:
 *  - SRS H is per-report max-scaled -> RELATIVE shape only.  The absolute
 *    anchor is the PUSCH-measured SINR, used solely to set the MMSE
 *    operating point (band-mean per-layer gamma := anchor).
 *  - The proxy is capacity-form, NOT an EESM with link-level betas: window
 *    RANKING only needs a monotone-in-SINR rate surrogate, and this keeps
 *    the scheduler independent of any BLER-model calibration.
 *
 * Enable via MACRLC config:
 *    ul_rb_alloc_policy: "freqsel_dp"
 */

#include <math.h>
#include <complex.h>
#include <float.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

#include "common/utils/nr/nr_common.h"
#include "LAYER2/NR_MAC_gNB/mac_proto.h"
#include "LAYER2/nr_rlc/nr_rlc_oai_api.h"
#include "NR_MAC_COMMON/nr_mac.h"
#include "NR_MAC_COMMON/nr_ul_codebook.h"
#include "NR_MAC_gNB/nr_mac_gNB.h"
#include "common/utils/LOG/log.h"
#include "nr_sched_registries.h"
#include "utils.h"
#include <openair2/UTIL/OPT/opt.h>

static float freqsel_ph_rb_factor(int mu, int rb)
{
  return roundf(10 * log10f(rb << mu));
}

static float freqsel_width_snr_uplift_db(int ph, int mu, int w_from, int w_to)
{
  const float a = fmaxf(freqsel_ph_rb_factor(mu, w_from), (float)ph);
  const float b = fmaxf(freqsel_ph_rb_factor(mu, w_to), (float)ph);
  return a - b;
}

/* Translate an SNR-derived MCS from its reference width to the allocator's
 * final grant width while preserving the selector's outer-loop bias. */
static uint8_t freqsel_width_adjusted_mcs(const nr_ul_sched_params_t *params,
                                          const nr_ul_candidate_t *cand,
                                          uint16_t rb_size,
                                          uint8_t mcs)
{
  if (cand->snr_ref_rb_size == 0 || rb_size == 0 || cand->snr_ref_rb_size == rb_size)
    return mcs;
  const int layers = cand->sched_pusch.nrOfLayers > 0 ? cand->sched_pusch.nrOfLayers : 1;
  const int width_delta_x10 =
      (int)lroundf(10.0f * freqsel_width_snr_uplift_db(cand->ph,
                                                       cand->UE->current_UL_BWP.scs,
                                                       cand->snr_ref_rb_size,
                                                       rb_size));
  const int mcs_at_ref = get_mcs_from_SINRx10(cand->mcs_table, cand->snrx10, layers);
  const int mcs_at_width = get_mcs_from_SINRx10(cand->mcs_table, cand->snrx10 + width_delta_x10, layers);
  const int max_mcs_table = (cand->mcs_table == 0 || cand->mcs_table == 2) ? 28 : 27;
  const int adjusted = (int)mcs + mcs_at_width - mcs_at_ref;
  return max(params->bler_opts->min_mcs, min(min(cand->max_mcs, max_mcs_table), adjusted));
}

static int compare_ul_pf_rb_ptrs(const void *a, const void *b)
{
  const nr_ul_candidate_t *ca = *(const nr_ul_candidate_t *const *)a;
  const nr_ul_candidate_t *cb = *(const nr_ul_candidate_t *const *)b;
  float wa =
      ca->is_retx ? INFINITY : ul_pf_weight(ca->sched_pusch.mcs, ca->mcs_table, ca->sched_pusch.nrOfLayers, ca->avg_throughput);
  float wb =
      cb->is_retx ? INFINITY : ul_pf_weight(cb->sched_pusch.mcs, cb->mcs_table, cb->sched_pusch.nrOfLayers, cb->avg_throughput);
  return (wa < wb) - (wa > wb);
}

/* Per-RB Gram entries of H_eff = H*W over the UE's SRS band, from the raw
 * (relative-scale) SRS estimates.  A = ||col0||^2, B = ||col1||^2,
 * C = <col0, col1>.  Returns the number of RBs filled (0 on missing input)
 * and the Frobenius sum for anchor calibration. */
static int freqsel_gram_from_srs(const int16_t (*h_re)[2][2],
                                 const int16_t (*h_im)[2][2],
                                 int n, int ng, int nu, int L,
                                 const double complex Wd[2][2],
                                 float *GA, float *GB, float complex *GC,
                                 double *frob_sum)
{
  const float complex W[2][2] = {
      {(float complex)Wd[0][0], (float complex)Wd[0][1]},
      {(float complex)Wd[1][0], (float complex)Wd[1][1]},
  };
  double frob = 0.0;
  for (int k = 0; k < n; k++) {
    float complex He[2][2] = {{0}};
    for (int g = 0; g < ng; g++) {
      for (int l = 0; l < L; l++) {
        float complex acc = 0;
        for (int u = 0; u < nu; u++) {
          const float complex h = (float)h_re[k][g][u] + I * (float)h_im[k][g][u];
          acc += h * W[u][l];
        }
        He[g][l] = acc;
      }
    }
    float a = 0, b = 0;
    float complex c01 = 0;
    for (int g = 0; g < ng; g++) {
      a += crealf(He[g][0]) * crealf(He[g][0]) + cimagf(He[g][0]) * cimagf(He[g][0]);
      if (L == 2) {
        b += crealf(He[g][1]) * crealf(He[g][1]) + cimagf(He[g][1]) * cimagf(He[g][1]);
        c01 += conjf(He[g][0]) * He[g][1];
      }
    }
    GA[k] = a;
    GB[k] = b;
    GC[k] = c01;
    frob += a + b;
  }
  *frob_sum = frob;
  return n;
}

/* Per-layer MMSE SINRs from the Gram entries (closed form for <= 2 layers:
 * M~ = I + alpha*Gram; gamma_l = det/M~_ll' - 1).  Deliberately duplicated
 * against the channel emulator's equivalent: this is the gNB's ESTIMATE
 * from SRS feedback, the emulator's is the world model — keeping them
 * textually independent guarantees the scheduler can't silently couple to
 * simulator internals. */
static inline void freqsel_layer_gammas(float A, float B, float complex Cx,
                                        float alpha, int L, float *g0, float *g1)
{
  if (L == 1) {
    *g0 = alpha * A;
    *g1 = 0.0f;
    return;
  }
  const float m00 = 1.0f + alpha * A;
  const float m11 = 1.0f + alpha * B;
  const float complex m01 = alpha * Cx;
  float det = m00 * m11 - (crealf(m01) * crealf(m01) + cimagf(m01) * cimagf(m01));
  if (det < 1e-12f)
    det = 1e-12f;
  *g0 = det / m11 - 1.0f;
  *g1 = det / m00 - 1.0f;
}

/* Build the UE's candidate interval: the max expected-rate window of width
 * min(w_target, free run) over the free PRBs inside SRS coverage.  Returns
 * false when raw SRS H is unavailable or no run >= min_rb exists (caller
 * falls back to PF behaviour). */
static bool freqsel_build_rate_interval(const nr_ul_candidate_t *cand,
                                        const uint16_t *vrb_map,
                                        int w_target, int min_rb,
                                        int *out_start, int *out_len,
                                        float *out_rate)
{
  if (!cand->srs_rb_h_re || !cand->srs_rb_h_im || cand->srs_num_rbs == 0)
    return false;
  const int n = cand->srs_num_rbs;
  if (n > MAX_BWP_SIZE)
    return false;

  int L = cand->sched_pusch.nrOfLayers;
  if (L < 1) L = 1;
  if (L > 2) L = 2;
  const int tpmi = cand->sched_pusch.tpmi > 0 ? cand->sched_pusch.tpmi : 0;
  double complex W[2][2];
  if (!nr_ul_codebook_get_W(2, L, tpmi, W))
    return false;
  const int ng = cand->srs_h_ng < 2 ? cand->srs_h_ng : 2;
  const int nu = cand->srs_h_nu < 2 ? cand->srs_h_nu : 2;
  if (ng < 1 || nu < 1)
    return false;

  static __thread float GA[MAX_BWP_SIZE], GB[MAX_BWP_SIZE];
  static __thread float complex GC[MAX_BWP_SIZE];
  double frob_sum = 0.0;
  freqsel_gram_from_srs(cand->srs_rb_h_re, cand->srs_rb_h_im, n, ng, nu, L, W,
                        GA, GB, GC, &frob_sum);
  if (frob_sum <= 0.0)
    return false;

  /* Anchor calibration: alpha such that the band-mean per-layer gamma
   * equals the PUSCH-measured SINR (the relative SRS shape gets its
   * absolute level from the only absolutely-calibrated measurement). */
  const float anchor_lin = powf(10.0f, (float)cand->snrx10 / 100.0f);
  const float alpha = anchor_lin * (float)L * (float)n / (float)frob_sum;

  /* Per-RB capacity proxy, prefix-summed for O(1) window sums. */
  static __thread float Pfx[MAX_BWP_SIZE + 1];
  Pfx[0] = 0.0f;
  for (int k = 0; k < n; k++) {
    float g0, g1;
    freqsel_layer_gammas(GA[k], GB[k], GC[k], alpha, L, &g0, &g1);
    const float r = log2f(1.0f + (g0 > 0 ? g0 : 0)) + log2f(1.0f + (g1 > 0 ? g1 : 0));
    Pfx[k + 1] = Pfx[k] + r;
  }

  /* Scan maximal free runs; slide min(w_target, run)-wide windows; keep the
   * global max-R window. */
  float best_r = -1.0f;
  int best_s = -1, best_w = 0;
  int run_s = -1;
  for (int s = 0; s <= cand->bwp_size; s++) {
    bool ok = false;
    if (s < cand->bwp_size) {
      const int abs_rb = cand->bwp_start + s;
      const int e_idx = abs_rb - cand->srs_start_rb;
      ok = !(vrb_map[abs_rb] & cand->alloc_slbitmap) && e_idx >= 0 && e_idx < n;
    }
    if (ok && run_s < 0)
      run_s = s;
    if (!ok && run_s >= 0) {
      const int run_len = s - run_s;
      if (run_len >= min_rb) {
        const int w = run_len < w_target ? run_len : w_target;
        for (int ws = run_s; ws + w <= s; ws++) {
          const int e0 = cand->bwp_start + ws - cand->srs_start_rb;
          const float r = Pfx[e0 + w] - Pfx[e0];
          if (r > best_r) {
            best_r = r;
            best_s = ws;
            best_w = w;
          }
        }
      }
      run_s = -1;
    }
  }
  if (best_s < 0)
    return false;

  *out_start = best_s;
  *out_len = best_w;
  *out_rate = best_r;
  return true;
}

static uint16_t compute_rb_size_for_data(const nr_ul_sched_params_t *params,
                                         const nr_ul_candidate_t *cand,
                                         int mcs,
                                         int max_rbSize)
{
  NR_UE_UL_BWP_t *current_BWP = &cand->UE->current_UL_BWP;
  NR_pusch_dmrs_t dmrs_info =
      get_ul_dmrs_params(params->scc, current_BWP, &cand->sched_pusch.tda_info, cand->sched_pusch.nrOfLayers);
  uint16_t Rt;
  uint8_t Qt;
  update_ul_ue_R_Qm(mcs, current_BWP->mcs_table, current_BWP->pusch_Config, &Rt, &Qt);
  uint32_t tb_size;
  uint16_t final_rbSize;
  nr_find_nb_rb(Qt,
                Rt,
                current_BWP->transform_precoding,
                cand->sched_pusch.nrOfLayers,
                cand->sched_pusch.tda_info.nrOfSymbols,
                dmrs_info.N_PRB_DMRS * dmrs_info.num_dmrs_symb,
                cand->pending_bytes,
                params->min_rb,
                max_rbSize,
                &tb_size,
                &final_rbSize);
  return final_rbSize;
}

/* Weighted interval scheduling over the per-UE candidate intervals. */
typedef struct {
  nr_ul_candidate_t *cand;
  int start;            /* BWP-relative first PRB */
  int length;
  float weight;         /* PF weight x expected-rate proxy */
} fs_interval_t;

static int cmp_interval_by_end(const void *a, const void *b)
{
  const fs_interval_t *ia = a, *ib = b;
  int ea = ia->start + ia->length, eb = ib->start + ib->length;
  return (ea > eb) - (ea < eb);
}

int nr_ul_freqsel_dp(const nr_ul_sched_params_t *params, nr_ul_candidate_t *candidates, int n_candidates)
{
  int n_scheduled = 0;
  const int min_rb = params->min_rb;

  nr_ul_candidate_t *order[MAX_MOBILES_PER_GNB];
  int n_active = 0;
  FOR_EACH_CANDIDATE(cand, candidates, n_candidates)
  if (!cand->skipped)
    order[n_active++] = cand;
  qsort(order, n_active, sizeof(*order), compare_ul_pf_rb_ptrs);

  /* Phase 1: HARQ retransmissions — same as default PF. */
  for (int j = 0; j < n_active; j++) {
    nr_ul_candidate_t *cand = order[j];
    if (!cand->is_retx)
      continue;
    int rbStart;
    uint16_t *vrb_map = params->vrb_map_UL[cand->alloc_beam_idx];
    int block_len = find_largest_free_block(vrb_map, cand->alloc_slbitmap, cand->bwp_start, cand->bwp_size, &rbStart);
    if (block_len < cand->retx_rbSize)
      continue;
    COMMIT_UL_ALLOC(params, cand, rbStart, cand->retx_rbSize, cand->sched_pusch.mcs, n_scheduled);
  }

  /* Phase 2: inactive UEs — minimal keepalive grant. */
  for (int j = 0; j < n_active; j++) {
    nr_ul_candidate_t *cand = order[j];
    if (cand->is_retx || !cand->sched_inactive)
      continue;
    uint16_t *vrb_map = params->vrb_map_UL[cand->alloc_beam_idx];
    int rbStart;
    int block_len = find_largest_free_block(vrb_map, cand->alloc_slbitmap, cand->bwp_start, cand->bwp_size, &rbStart);
    if (block_len < min_rb)
      continue;
    uint8_t mcs_inactive = freqsel_width_adjusted_mcs(params, cand, min_rb, cand->sched_pusch.mcs);
    COMMIT_UL_ALLOC(params, cand, rbStart, min_rb, mcs_inactive, n_scheduled);
  }

  /* Phase 3: per new-data UE, the max expected-rate window at fair-share
   * width.  Fair share = BWP / (number of new-data UEs this slot, capped by
   * max_num_ue): under saturation every backlogged UE gets an equal-width
   * window placed at ITS best band — the position, not the width, is the
   * frequency-selective lever. */
  fs_interval_t intervals[MAX_MOBILES_PER_GNB];
  int n_intervals = 0;

  int n_nd = 0;
  for (int j = 0; j < n_active; j++)
    if (!order[j]->is_retx && !order[j]->sched_inactive)
      n_nd++;
  const int K_share = params->max_num_ue > 0 && params->max_num_ue < n_nd
                          ? params->max_num_ue : (n_nd > 0 ? n_nd : 1);

  for (int j = 0; j < n_active; j++) {
    nr_ul_candidate_t *cand = order[j];
    if (cand->is_retx || cand->sched_inactive)
      continue;
    uint16_t *vrb_map = params->vrb_map_UL[cand->alloc_beam_idx];
    int w_target = cand->bwp_size / K_share;
    if (w_target < min_rb)
      w_target = min_rb;
    int run_start = -1, run_length = 0;
    float rate_proxy = 0.0f;
    if (freqsel_build_rate_interval(cand, vrb_map, w_target, min_rb,
                                    &run_start, &run_length, &rate_proxy)
        && run_length >= min_rb) {
      float pf_w = ul_pf_weight(cand->sched_pusch.mcs, cand->mcs_table,
                                cand->sched_pusch.nrOfLayers, cand->avg_throughput);
      intervals[n_intervals++] = (fs_interval_t){
          .cand = cand,
          .start = run_start,
          .length = run_length,
          .weight = pf_w * rate_proxy,
      };
    }
    /* UEs without an interval are handled by the PF fallback below. */
  }

  /* Maximum-total-weight subset of non-overlapping intervals, at most
   * max_num_ue picks.  Sort by end; p[i] = rightmost non-conflicting
   * predecessor; M[i][k] = best weight using first i intervals, k picks. */
  const int K = params->max_num_ue > 0 ? params->max_num_ue : MAX_MOBILES_PER_GNB;
  qsort(intervals, n_intervals, sizeof(*intervals), cmp_interval_by_end);

  int p[MAX_MOBILES_PER_GNB];
  for (int i = 0; i < n_intervals; i++) {
    p[i] = -1;
    int s_i = intervals[i].start;
    for (int j = i - 1; j >= 0; j--) {
      if (intervals[j].start + intervals[j].length <= s_i) {
        p[i] = j;
        break;
      }
    }
  }

  float M[MAX_MOBILES_PER_GNB + 1][MAX_MOBILES_PER_GNB + 1];
  uint8_t pick[MAX_MOBILES_PER_GNB + 1][MAX_MOBILES_PER_GNB + 1];
  memset(M, 0, sizeof(M));
  memset(pick, 0, sizeof(pick));
  for (int i = 1; i <= n_intervals; i++) {
    for (int k = 0; k <= K; k++) {
      float skip_v = M[i - 1][k];
      float incl_v = -1.0f;
      if (k >= 1) {
        int prev = p[i - 1];
        float prev_v = (prev >= 0) ? M[prev + 1][k - 1] : 0.0f;
        incl_v = prev_v + intervals[i - 1].weight;
      }
      if (incl_v > skip_v) {
        M[i][k] = incl_v;
        pick[i][k] = 1;
      } else {
        M[i][k] = skip_v;
        pick[i][k] = 0;
      }
    }
  }

  bool chosen[MAX_MOBILES_PER_GNB];
  memset(chosen, 0, sizeof(chosen));
  {
    int i = n_intervals, k = K;
    while (i > 0 && k > 0) {
      if (pick[i][k]) {
        chosen[i - 1] = true;
        int prev = p[i - 1];
        i = (prev >= 0) ? prev + 1 : 0;
        k--;
      } else {
        i--;
      }
    }
  }

  /* Commit chosen intervals. */
  for (int i = 0; i < n_intervals; i++) {
    if (!chosen[i])
      continue;
    nr_ul_candidate_t *cand = intervals[i].cand;
    uint8_t use_mcs = cand->sched_pusch.mcs;

    uint16_t rbSize = (uint16_t)intervals[i].length;
    if (cand->pcmax != 0 || cand->ph != 0) {
      nr_ul_phr_advice_t advice;
      if (!nr_ul_check_phr(params, cand, rbSize, use_mcs, &advice)) {
        rbSize = advice.max_mcs_min_rb.rbSize;
        if (advice.max_mcs_min_rb.valid)
          use_mcs = advice.max_mcs_min_rb.mcs;
      }
    }
    uint16_t final_rbSize = compute_rb_size_for_data(params, cand, use_mcs, rbSize);
    use_mcs = freqsel_width_adjusted_mcs(params, cand, final_rbSize, use_mcs);
    COMMIT_UL_ALLOC(params, cand, intervals[i].start, final_rbSize, use_mcs, n_scheduled);
  }

  /* UEs whose intervals weren't picked, or with no usable interval: PF
   * largest-free-block on the leftovers, in PF order. */
  for (int j = 0; j < n_active; j++) {
    nr_ul_candidate_t *cand = order[j];
    if (cand->is_retx || cand->sched_inactive || cand->scheduled)
      continue;
    uint16_t *vrb_map = params->vrb_map_UL[cand->alloc_beam_idx];
    int rbStart;
    int block_len = find_largest_free_block(vrb_map, cand->alloc_slbitmap, cand->bwp_start, cand->bwp_size, &rbStart);
    if (block_len < min_rb)
      continue;
    uint16_t rbSize = (uint16_t)block_len;
    uint8_t use_mcs = cand->sched_pusch.mcs;
    if (cand->pcmax != 0 || cand->ph != 0) {
      nr_ul_phr_advice_t advice;
      if (!nr_ul_check_phr(params, cand, rbSize, use_mcs, &advice)) {
        rbSize = advice.max_mcs_min_rb.rbSize;
        if (advice.max_mcs_min_rb.valid)
          use_mcs = advice.max_mcs_min_rb.mcs;
      }
    }
    uint16_t final_rbSize = compute_rb_size_for_data(params, cand, use_mcs, rbSize);
    use_mcs = freqsel_width_adjusted_mcs(params, cand, final_rbSize, use_mcs);
    COMMIT_UL_ALLOC(params, cand, rbStart, final_rbSize, use_mcs, n_scheduled);
  }

  return n_scheduled;
}

/* Candidate widths used by the ordered refinement.  The dense small-width
 * region matters for power-limited UEs; larger widths are progressively
 * coarsened to bound the per-slot work.  min_rb, the equal-share width, and
 * the full BWP width are inserted below even when absent from this grid. */
#define FREQSEL_REFINE_MAX_WIDTHS 33
static const int freqsel_refine_width_grid[] = {
    5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 20, 22, 24, 26, 28, 30, 33, 36, 40, 44, 48, 53, 60, 70, 80, 106,
};

typedef struct {
  int n;
  int layers;
  float alpha_ref;
  float ga[MAX_BWP_SIZE];
  float gb[MAX_BWP_SIZE];
  float complex gc[MAX_BWP_SIZE];
} fs_rate_profile_t;

typedef struct {
  nr_ul_candidate_t *cand;
  int abs_start;
  int length;
  bool valid;
} fs_refined_alloc_t;

static bool freqsel_build_rate_profile(const nr_ul_candidate_t *cand, fs_rate_profile_t *profile)
{
  if (!cand->srs_rb_h_re || !cand->srs_rb_h_im || cand->srs_num_rbs == 0 || cand->srs_num_rbs > MAX_BWP_SIZE)
    return false;

  int layers = cand->sched_pusch.nrOfLayers;
  layers = max(1, min(2, layers));
  const int tpmi = cand->sched_pusch.tpmi > 0 ? cand->sched_pusch.tpmi : 0;
  double complex W[2][2];
  if (!nr_ul_codebook_get_W(2, layers, tpmi, W))
    return false;
  const int ng = min(2, cand->srs_h_ng);
  const int nu = min(2, cand->srs_h_nu);
  if (ng < 1 || nu < 1)
    return false;

  double frob_sum = 0.0;
  profile->n = cand->srs_num_rbs;
  profile->layers = layers;
  freqsel_gram_from_srs(cand->srs_rb_h_re,
                        cand->srs_rb_h_im,
                        profile->n,
                        ng,
                        nu,
                        layers,
                        W,
                        profile->ga,
                        profile->gb,
                        profile->gc,
                        &frob_sum);
  if (frob_sum <= 0.0)
    return false;

  const float anchor_lin = powf(10.0f, (float)cand->snrx10 / 100.0f);
  profile->alpha_ref = anchor_lin * (float)layers * (float)profile->n / (float)frob_sum;
  return true;
}

/* Translate the anchor operating point to width w: a Pcmax-capped UE's
 * per-RB SNR rises as the grant narrows (~10log10 of the width ratio,
 * clipped by power headroom).  The anchor is approximate — it only sets
 * the MMSE operating point for monotone window ranking. */
static float freqsel_width_alpha(const nr_ul_candidate_t *cand, const fs_rate_profile_t *profile, int w)
{
  const int mu = cand->UE->current_UL_BWP.scs;
  const float ref_factor = roundf(10.0f * log10f((float)(cand->bwp_size << mu)));
  const float width_factor = roundf(10.0f * log10f((float)(w << mu)));
  const float uplift_db = fmaxf(ref_factor, (float)cand->ph) - fmaxf(width_factor, (float)cand->ph);
  return profile->alpha_ref * powf(10.0f, uplift_db / 10.0f);
}

static void freqsel_rate_prefix(const nr_ul_candidate_t *cand,
                                const fs_rate_profile_t *profile,
                                int width,
                                float prefix[MAX_BWP_SIZE + 1])
{
  const float alpha = freqsel_width_alpha(cand, profile, width);
  prefix[0] = 0.0f;
  for (int k = 0; k < profile->n; k++) {
    float g0, g1;
    freqsel_layer_gammas(profile->ga[k], profile->gb[k], profile->gc[k], alpha, profile->layers, &g0, &g1);
    const float utility = log2f(1.0f + fmaxf(g0, 0.0f)) + log2f(1.0f + fmaxf(g1, 0.0f));
    prefix[k + 1] = prefix[k] + utility;
  }
}

static float freqsel_profile_interval_rate(const nr_ul_candidate_t *cand,
                                           const fs_rate_profile_t *profile,
                                           int bwp_rel_start,
                                           int width)
{
  const int e0 = cand->bwp_start + bwp_rel_start - cand->srs_start_rb;
  if (width <= 0 || e0 < 0 || e0 + width > profile->n)
    return -INFINITY;

  const float alpha = freqsel_width_alpha(cand, profile, width);
  float rate = 0.0f;
  for (int k = e0; k < e0 + width; k++) {
    float g0, g1;
    freqsel_layer_gammas(profile->ga[k], profile->gb[k], profile->gc[k], alpha, profile->layers, &g0, &g1);
    rate += log2f(1.0f + fmaxf(g0, 0.0f)) + log2f(1.0f + fmaxf(g1, 0.0f));
  }
  return rate;
}

static int compare_ints(const void *a, const void *b)
{
  const int ia = *(const int *)a;
  const int ib = *(const int *)b;
  return (ia > ib) - (ia < ib);
}

static int freqsel_refine_widths(int min_rb, int target, int bwp_size, int out[FREQSEL_REFINE_MAX_WIDTHS])
{
  int n = 0;
  const int mandatory[] = {min_rb, target, bwp_size};
  for (unsigned int i = 0; i < sizeof(freqsel_refine_width_grid) / sizeof(freqsel_refine_width_grid[0]); i++) {
    const int w = freqsel_refine_width_grid[i];
    if (w >= min_rb && w <= bwp_size)
      out[n++] = w;
  }
  for (unsigned int i = 0; i < sizeof(mandatory) / sizeof(mandatory[0]); i++) {
    const int w = mandatory[i];
    if (w < min_rb || w > bwp_size)
      continue;
    bool present = false;
    for (int j = 0; j < n; j++)
      present |= out[j] == w;
    if (!present && n < FREQSEL_REFINE_MAX_WIDTHS)
      out[n++] = w;
  }
  qsort(out, n, sizeof(*out), compare_ints);
  return n;
}

/* Maximum-weight rectangular assignment of K ordered anchor slices to K
 * distinct UEs chosen from n_data candidates.  This is the O(K^2 U)
 * Hungarian algorithm; selected[a] is the UE assigned to anchor a. */
static void freqsel_anchor_assignment(nr_ul_candidate_t **data, int n_data, int K, nr_ul_candidate_t **selected)
{
  static __thread double score[MAX_BWP_SIZE][MAX_MOBILES_PER_GNB];
  for (int u = 0; u < n_data; u++) {
    fs_rate_profile_t profile;
    const bool profile_ok = freqsel_build_rate_profile(data[u], &profile);
    for (int a = 0; a < K; a++) {
      const int start = a * data[u]->bwp_size / K;
      const int end = (a + 1) * data[u]->bwp_size / K;
      const float rate = profile_ok ? freqsel_profile_interval_rate(data[u], &profile, start, end - start) : -INFINITY;
      score[a][u] = isfinite(rate) ? (double)rate / fmaxf(data[u]->avg_throughput, 1.0f) : -1e30;
    }
  }

  double row_potential[MAX_BWP_SIZE + 1] = {0};
  double col_potential[MAX_MOBILES_PER_GNB + 1] = {0};
  int col_match[MAX_MOBILES_PER_GNB + 1] = {0};
  int way[MAX_MOBILES_PER_GNB + 1] = {0};

  for (int row = 1; row <= K; row++) {
    col_match[0] = row;
    int col0 = 0;
    double min_value[MAX_MOBILES_PER_GNB + 1];
    bool used[MAX_MOBILES_PER_GNB + 1] = {0};
    for (int col = 1; col <= n_data; col++)
      min_value[col] = DBL_MAX;
    do {
      used[col0] = true;
      const int row0 = col_match[col0];
      double delta = DBL_MAX;
      int col1 = 0;
      for (int col = 1; col <= n_data; col++) {
        if (used[col])
          continue;
        const double cost = -score[row0 - 1][col - 1];
        const double cur = cost - row_potential[row0] - col_potential[col];
        if (cur < min_value[col]) {
          min_value[col] = cur;
          way[col] = col0;
        }
        if (min_value[col] < delta) {
          delta = min_value[col];
          col1 = col;
        }
      }
      for (int col = 0; col <= n_data; col++) {
        if (used[col]) {
          row_potential[col_match[col]] += delta;
          col_potential[col] -= delta;
        } else if (col > 0) {
          min_value[col] -= delta;
        }
      }
      col0 = col1;
    } while (col_match[col0] != 0);

    do {
      const int col1 = way[col0];
      col_match[col0] = col_match[col1];
      col0 = col1;
    } while (col0 != 0);
  }

  for (int a = 0; a < K; a++)
    selected[a] = NULL;
  for (int col = 1; col <= n_data; col++)
    if (col_match[col] > 0)
      selected[col_match[col] - 1] = data[col - 1];
}

/* Optimize interval positions and widths exactly for the anchor-derived UE
 * order.  The DP may omit a UE when no feasible interval remains; the common
 * PF fallback subsequently handles it. */
static void freqsel_refine_ordered(const nr_ul_sched_params_t *params,
                                   nr_ul_candidate_t **selected,
                                   int K,
                                   int min_rb,
                                   fs_refined_alloc_t *allocs)
{
  static __thread float choice_prefix[FREQSEL_REFINE_MAX_WIDTHS][MAX_BWP_SIZE + 1];
  static __thread int16_t choice[MAX_BWP_SIZE + 1][MAX_BWP_SIZE + 1];
  float prev[MAX_BWP_SIZE + 1] = {0};
  float cur[MAX_BWP_SIZE + 1];

  int band_end = 0;
  for (int j = 0; j < K; j++) {
    allocs[j] = (fs_refined_alloc_t){.cand = selected[j]};
    if (selected[j])
      band_end = max(band_end, selected[j]->bwp_start + selected[j]->bwp_size);
  }
  band_end = min(band_end, MAX_BWP_SIZE);

  for (int j = 1; j <= K; j++) {
    nr_ul_candidate_t *cand = selected[j - 1];
    fs_rate_profile_t profile;
    const bool profile_ok = cand && freqsel_build_rate_profile(cand, &profile);
    int widths[FREQSEL_REFINE_MAX_WIDTHS];
    int n_widths = 0;
    if (profile_ok) {
      const int target = max(min_rb, cand->bwp_size / max(K, 1));
      n_widths = freqsel_refine_widths(min_rb, target, cand->bwp_size, widths);
      for (int wi = 0; wi < n_widths; wi++)
        freqsel_rate_prefix(cand, &profile, widths[wi], choice_prefix[wi]);
    }

    int blocked[MAX_BWP_SIZE + 1];
    blocked[0] = 0;
    for (int abs_rb = 0; abs_rb < band_end; abs_rb++) {
      bool unavailable = true;
      if (cand) {
        const int e_idx = abs_rb - cand->srs_start_rb;
        unavailable = abs_rb < cand->bwp_start || abs_rb >= cand->bwp_start + cand->bwp_size || e_idx < 0
                      || e_idx >= cand->srs_num_rbs || (params->vrb_map_UL[cand->alloc_beam_idx][abs_rb] & cand->alloc_slbitmap);
      }
      blocked[abs_rb + 1] = blocked[abs_rb] + unavailable;
    }

    for (int b = 0; b <= band_end; b++) {
      float best = prev[b];
      int16_t action = -1; /* omit this UE */
      if (b > 0 && cur[b - 1] > best) {
        best = cur[b - 1];
        action = 0; /* leave PRB b-1 unused */
      }
      if (profile_ok) {
        for (int wi = 0; wi < n_widths; wi++) {
          const int w = widths[wi];
          const int abs_start = b - w;
          if (abs_start < 0 || blocked[b] != blocked[abs_start])
            continue;
          const int e0 = abs_start - cand->srs_start_rb;
          if (e0 < 0 || e0 + w > profile.n)
            continue;
          const float rate = choice_prefix[wi][e0 + w] - choice_prefix[wi][e0];
          const float value = prev[abs_start] + rate / fmaxf(cand->avg_throughput, 1.0f);
          if (value > best) {
            best = value;
            action = (int16_t)w;
          }
        }
      }
      cur[b] = best;
      choice[j][b] = action;
    }
    memcpy(prev, cur, (band_end + 1) * sizeof(*prev));
  }

  int j = K;
  int b = band_end;
  while (j > 0) {
    const int action = choice[j][b];
    if (action == 0) {
      b--;
    } else if (action < 0) {
      j--;
    } else {
      allocs[j - 1].abs_start = b - action;
      allocs[j - 1].length = action;
      allocs[j - 1].valid = true;
      b -= action;
      j--;
    }
  }
}

/* Two-stage real-time policy: an equal-slice assignment determines a selected
 * UE set and frequency order, then an ordered DP jointly refines each grant's
 * position and width.  HARQ, inactive grants, PHR handling, final buffer
 * sizing, CCE validation, and the PF fallback match nr_ul_freqsel_dp. */
int nr_ul_freqsel_refined(const nr_ul_sched_params_t *params, nr_ul_candidate_t *candidates, int n_candidates)
{
  int n_scheduled = 0;
  const int min_rb = params->min_rb;

  nr_ul_candidate_t *order[MAX_MOBILES_PER_GNB];
  int n_active = 0;
  FOR_EACH_CANDIDATE(cand, candidates, n_candidates)
  if (!cand->skipped)
    order[n_active++] = cand;
  qsort(order, n_active, sizeof(*order), compare_ul_pf_rb_ptrs);

  for (int j = 0; j < n_active; j++) {
    nr_ul_candidate_t *cand = order[j];
    if (!cand->is_retx)
      continue;
    int rb_start;
    uint16_t *vrb_map = params->vrb_map_UL[cand->alloc_beam_idx];
    const int block_len = find_largest_free_block(vrb_map, cand->alloc_slbitmap, cand->bwp_start, cand->bwp_size, &rb_start);
    if (block_len < cand->retx_rbSize)
      continue;
    COMMIT_UL_ALLOC(params, cand, rb_start, cand->retx_rbSize, cand->sched_pusch.mcs, n_scheduled);
  }

  for (int j = 0; j < n_active; j++) {
    nr_ul_candidate_t *cand = order[j];
    if (cand->is_retx || !cand->sched_inactive)
      continue;
    uint16_t *vrb_map = params->vrb_map_UL[cand->alloc_beam_idx];
    int rb_start;
    const int block_len = find_largest_free_block(vrb_map, cand->alloc_slbitmap, cand->bwp_start, cand->bwp_size, &rb_start);
    if (block_len < min_rb)
      continue;
    const uint8_t mcs = freqsel_width_adjusted_mcs(params, cand, min_rb, cand->sched_pusch.mcs);
    COMMIT_UL_ALLOC(params, cand, rb_start, min_rb, mcs, n_scheduled);
  }

  nr_ul_candidate_t *data[MAX_MOBILES_PER_GNB];
  int n_data = 0;
  for (int j = 0; j < n_active; j++)
    if (!order[j]->is_retx && !order[j]->sched_inactive && !order[j]->scheduled)
      data[n_data++] = order[j];

  int K = min(n_data, params->max_num_ue - n_scheduled);
  K = min(K, MAX_BWP_SIZE / max(min_rb, 1));
  if (K > 0) {
    nr_ul_candidate_t *selected[MAX_BWP_SIZE];
    fs_refined_alloc_t allocs[MAX_BWP_SIZE];
    freqsel_anchor_assignment(data, n_data, K, selected);
    freqsel_refine_ordered(params, selected, K, min_rb, allocs);

    for (int j = 0; j < K; j++) {
      if (!allocs[j].valid)
        continue;
      nr_ul_candidate_t *cand = allocs[j].cand;
      uint16_t rb_size = allocs[j].length;
      uint8_t use_mcs = cand->sched_pusch.mcs;
      if (cand->pcmax != 0 || cand->ph != 0) {
        nr_ul_phr_advice_t advice;
        if (!nr_ul_check_phr(params, cand, rb_size, use_mcs, &advice)) {
          rb_size = advice.max_mcs_min_rb.rbSize;
          if (advice.max_mcs_min_rb.valid)
            use_mcs = advice.max_mcs_min_rb.mcs;
        }
      }
      const uint16_t final_rb_size = compute_rb_size_for_data(params, cand, use_mcs, rb_size);
      use_mcs = freqsel_width_adjusted_mcs(params, cand, final_rb_size, use_mcs);
      const int bwp_rel_start = allocs[j].abs_start - cand->bwp_start;
      COMMIT_UL_ALLOC(params, cand, bwp_rel_start, final_rb_size, use_mcs, n_scheduled);
    }
  }

  for (int j = 0; j < n_active; j++) {
    nr_ul_candidate_t *cand = order[j];
    if (cand->is_retx || cand->sched_inactive || cand->scheduled)
      continue;
    uint16_t *vrb_map = params->vrb_map_UL[cand->alloc_beam_idx];
    int rb_start;
    const int block_len = find_largest_free_block(vrb_map, cand->alloc_slbitmap, cand->bwp_start, cand->bwp_size, &rb_start);
    if (block_len < min_rb)
      continue;
    uint16_t rb_size = block_len;
    uint8_t use_mcs = cand->sched_pusch.mcs;
    if (cand->pcmax != 0 || cand->ph != 0) {
      nr_ul_phr_advice_t advice;
      if (!nr_ul_check_phr(params, cand, rb_size, use_mcs, &advice)) {
        rb_size = advice.max_mcs_min_rb.rbSize;
        if (advice.max_mcs_min_rb.valid)
          use_mcs = advice.max_mcs_min_rb.mcs;
      }
    }
    const uint16_t final_rb_size = compute_rb_size_for_data(params, cand, use_mcs, rb_size);
    use_mcs = freqsel_width_adjusted_mcs(params, cand, final_rb_size, use_mcs);
    COMMIT_UL_ALLOC(params, cand, rb_start, final_rb_size, use_mcs, n_scheduled);
  }

  return n_scheduled;
}

SCHED_REGISTRY_ADD(ul_rb_alloc, freqsel_dp, nr_ul_freqsel_dp);
SCHED_REGISTRY_ADD(ul_rb_alloc, freqsel_refined, nr_ul_freqsel_refined);
