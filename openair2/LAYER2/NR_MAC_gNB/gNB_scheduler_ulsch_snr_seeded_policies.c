/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief  ul_mcs_select policy "snr_seeded" + its outer loop.
 *
 * Pure SNR-domain link adaptation: MCS is looked up from the per-UE
 * measured PUSCH SNR estimate (pusch_pc.avg_snr, fed on every PUSCH
 * reception) plus a per-UE outer-loop SNR offset (ul_snr_olla_db).
 *
 * The outer loop is implemented as the ul_grant_result observer
 * "snr_seeded_olla": on every initial-transmission grant result it steps
 * the offset from the CRC outcome (classic asymmetric stepping toward a
 * fixed initial-BLER target).  Select the policy AND attach its observer:
 *
 *   ul_mcs_select_policy:      "snr_seeded"
 *   ul_grant_result_observers: ["snr_seeded_olla"]
 *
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

/* Asymmetric stepping: converges to P(initial-tx NACK) = TARGET.
 * Down-step on NACK, up-step of down * target/(1-target) on ACK. */
#define UL_SNR_OLLA_TARGET 0.10f
#define UL_SNR_OLLA_STEP_DB 0.10f
#define UL_SNR_OLLA_MIN_DB (-20.0f)
#define UL_SNR_OLLA_MAX_DB 20.0f

/* Per-UE outer-loop state, owned by this policy.  Indexed by UE->uid
 * (bounded by MAX_MOBILES_PER_GNB) and tagged with the RNTI so a recycled
 * uid from a departed UE resets instead of inheriting a stale offset.
 * Both accessors run under the scheduler lock. */
static struct {
  rnti_t rnti;
  float db;
} ul_snr_olla[MAX_MOBILES_PER_GNB];

static float *olla_for(const NR_UE_info_t *UE)
{
  if (UE->uid >= MAX_MOBILES_PER_GNB)
    return NULL;
  if (ul_snr_olla[UE->uid].rnti != UE->rnti) {
    ul_snr_olla[UE->uid].rnti = UE->rnti;
    ul_snr_olla[UE->uid].db = 0.0f;
  }
  return &ul_snr_olla[UE->uid].db;
}

/* Outer loop, driven by initial-transmission results only (retransmission
 * outcomes reflect HARQ combining, not the MCS choice). */
static void snr_seeded_olla_on_ul_grant_result(gNB_MAC_INST *mac, const nr_ul_grant_result_t *result)
{
  if (result->round != 0)
    return;
  NR_UE_info_t *UE = find_nr_UE(&mac->UE_info, result->rnti);
  if (!UE)
    return;
  float *op = olla_for(UE);
  if (!op)
    return;
  float o = *op;
  if (result->crc_ok)
    o += UL_SNR_OLLA_STEP_DB * UL_SNR_OLLA_TARGET / (1.0f - UL_SNR_OLLA_TARGET);
  else
    o -= UL_SNR_OLLA_STEP_DB;
  if (o < UL_SNR_OLLA_MIN_DB) o = UL_SNR_OLLA_MIN_DB;
  if (o > UL_SNR_OLLA_MAX_DB) o = UL_SNR_OLLA_MAX_DB;
  *op = o;
}
SCHED_REGISTRY_ADD(ul_grant_result_observer, snr_seeded_olla, snr_seeded_olla_on_ul_grant_result);

void nr_ul_mcs_select_snr_seeded(const gNB_MAC_INST *mac, nr_ul_candidate_t *candidates, int n_candidates)
{
  /* One-time pairing check: without the snr_seeded_olla observer the
   * offset never adapts and link adaptation silently runs open-loop. */
  static bool pairing_checked = false;
  if (!pairing_checked) {
    pairing_checked = true;
    const nr_ul_grant_result_observer_fn olla = ul_grant_result_observer_lookup("snr_seeded_olla");
    bool attached = false;
    for (int i = 0; i < mac->n_ul_grant_result_observers; i++)
      attached |= mac->ul_grant_result_observers[i] == olla;
    if (!attached)
      LOG_W(NR_MAC,
            "ul_mcs_select \"snr_seeded\" without \"snr_seeded_olla\" in "
            "ul_grant_result_observers: outer loop disabled, MCS follows raw SNR only\n");
  }

  const NR_bler_options_t *bo = &mac->ul_bler;
  FOR_EACH_CANDIDATE(cand, candidates, n_candidates)
  {
    int mcs;
    NR_UE_sched_ctrl_t *sched_ctrl = &cand->UE->UE_sched_ctrl;

    if (cand->is_retx) {
      mcs = cand->current_mcs;
    } else {
      const float *op = olla_for(cand->UE);
      const int olla_x10 = op ? (int)(*op * 10.0f) : 0;
      mcs = get_mcs_from_SINRx10(cand->mcs_table, cand->snrx10 + olla_x10, cand->sched_pusch.nrOfLayers);
      mcs = max(bo->min_mcs, min(bo->max_mcs, min(cand->max_mcs, mcs)));
    }
    cand->sched_pusch.mcs = mcs;
    if (!cand->is_retx)
      sched_ctrl->ul_bler_stats.mcs = mcs;
  }
}
SCHED_REGISTRY_ADD(ul_mcs_select, snr_seeded, nr_ul_mcs_select_snr_seeded);
