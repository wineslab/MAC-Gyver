/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief  ul_mcs_select policy "snr_seeded" and its optional OLLA observer.
 *
 * Pure SNR-domain link adaptation. Attach "snr_seeded_olla" as an
 * ul_grant_result_observer to maintain a full-BWP-referenced PUSCH SNR and
 * adapt an outer-loop offset from initial-transmission ACK/NACK results.
 * Without the observer, the selector falls back to the raw PUSCH SNR.
 * Compared to the default BLER-window policy (nr_adapt_mcs_from_bler):
 *  - no sample starvation at scale (at N=60 UEs on 2 UL slots per TDD
 *    period, each UE gets <= 3 PUSCHes per BLER window, which the default
 *    policy reads as "low activity" and answers by pinning min_mcs).
 */

#include "common/utils/nr/nr_common.h"
#include "nr_sched_registries.h"
/*MAC*/
#include "NR_MAC_COMMON/nr_mac.h"
#include "NR_MAC_gNB/nr_mac_gNB.h"
#include "LAYER2/NR_MAC_gNB/mac_proto.h"
#include <math.h>

#define UL_SNR_OLLA_TARGET 0.10f
#define UL_SNR_OLLA_STEP_DB 0.30f
#define UL_SNR_OLLA_MIN_DB (-20.0f)
#define UL_SNR_OLLA_MAX_DB 10.0f

typedef struct {
  rnti_t rnti;
  float snr_ref_avg;
  float olla_db;
  bool snr_valid;
} snr_seeded_ue_state_t;

/* Policy-owned state. The RNTI tag prevents a recycled UE uid from inheriting
 * the previous UE's measurements. Scheduler callbacks run under the MAC
 * scheduler lock, so no additional synchronization is required. */
static snr_seeded_ue_state_t ue_state[MAX_MOBILES_PER_GNB];

static snr_seeded_ue_state_t *state_for(const NR_UE_info_t *UE)
{
  if (UE->uid >= MAX_MOBILES_PER_GNB)
    return NULL;
  snr_seeded_ue_state_t *state = &ue_state[UE->uid];
  if (state->rnti != UE->rnti)
    *state = (snr_seeded_ue_state_t){.rnti = UE->rnti};
  return state;
}

static float ph_rb_factor(int mu, int rb)
{
  return roundf(10 * log10f(rb << mu));
}

static float width_snr_uplift_db(int ph, int mu, int w_from, int w_to)
{
  const float a = fmaxf(ph_rb_factor(mu, w_from), (float)ph);
  const float b = fmaxf(ph_rb_factor(mu, w_to), (float)ph);
  return a - b;
}

static void snr_seeded_olla_on_ul_grant_result(gNB_MAC_INST *mac, const nr_ul_grant_result_t *result)
{
  NR_UE_info_t *UE = find_nr_UE(&mac->UE_info, result->rnti);
  if (!UE)
    return;
  snr_seeded_ue_state_t *state = state_for(UE);
  if (!state)
    return;

  if (result->snr_valid && result->rb_size > 0) {
    const float snr_ref = 0.1f * result->snrx10
                          + width_snr_uplift_db(UE->UE_sched_ctrl.ph,
                                                UE->current_UL_BWP.scs,
                                                result->rb_size,
                                                UE->current_UL_BWP.BWPSize);
    if (state->snr_valid)
      state->snr_ref_avg = 0.975f * state->snr_ref_avg + 0.025f * snr_ref;
    else
      state->snr_ref_avg = snr_ref;
    state->snr_valid = true;
  }

  if (result->round != 0)
    return;
  if (result->crc_ok)
    state->olla_db += UL_SNR_OLLA_STEP_DB * UL_SNR_OLLA_TARGET / (1.0f - UL_SNR_OLLA_TARGET);
  else
    state->olla_db -= UL_SNR_OLLA_STEP_DB;
  if (state->olla_db < UL_SNR_OLLA_MIN_DB)
    state->olla_db = UL_SNR_OLLA_MIN_DB;
  if (state->olla_db > UL_SNR_OLLA_MAX_DB)
    state->olla_db = UL_SNR_OLLA_MAX_DB;
}
SCHED_REGISTRY_ADD(ul_grant_result_observer, snr_seeded_olla, snr_seeded_olla_on_ul_grant_result);

void nr_ul_mcs_select_snr_seeded(const gNB_MAC_INST *mac, nr_ul_candidate_t *candidates, int n_candidates)
{
  const NR_bler_options_t *bo = &mac->ul_bler;
  FOR_EACH_CANDIDATE(cand, candidates, n_candidates)
  {
    int mcs;
    NR_UE_sched_ctrl_t *sched_ctrl = &cand->UE->UE_sched_ctrl;

    if (cand->is_retx) {
      mcs = cand->current_mcs;
    } else {
      snr_seeded_ue_state_t *state = state_for(cand->UE);
      const int olla_x10 = state ? (int)(state->olla_db * 10.0f) : 0;
      if (state && state->snr_valid) {
        cand->snrx10 = (int)(state->snr_ref_avg * 10.0f);
        cand->snr_ref_rb_size = cand->bwp_size;
      }
      mcs = get_mcs_from_SINRx10(cand->mcs_table, cand->snrx10 + olla_x10, cand->sched_pusch.nrOfLayers);
      mcs = max(bo->min_mcs, min(bo->max_mcs, min(cand->max_mcs, mcs)));
    }
    cand->sched_pusch.mcs = mcs;
    if (!cand->is_retx)
      sched_ctrl->ul_bler_stats.mcs = mcs;
  }
}
SCHED_REGISTRY_ADD(ul_mcs_select, snr_seeded, nr_ul_mcs_select_snr_seeded);
