/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief  dl_mcs_select policy "cqi_seeded".
 *
 * Identical to the default OLLA policy *except* that the very first MCS
 * decision for a UE — before any BLER feedback exists — is seeded from
 * that UE's CQI-derived ceiling (cand->max_mcs) instead of OLLA's
 * dl_min_mcs.  After the first scheduled occasion, OLLA takes over
 * normally and adjusts up/down based on observed BLER.
 *
 * Rationale: with dl_min_mcs = 0 the default policy slow-ramps from MCS 0
 * even when the UE has already reported a CQI corresponding to a much
 * higher MCS.  At N=60 attach this is visible as several seconds of
 * underutilised throughput per UE while OLLA finds its operating point.
 * Seeding from CQI starts the UE at the right place; OLLA then handles
 * channel changes.
 *
 * Enable via MACRLC config: dl_mcs_select_policy: "cqi_seeded".
 */

#include "common/utils/nr/nr_common.h"
#include "nr_sched_registries.h"
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>
/*MAC*/
#include "NR_MAC_COMMON/nr_mac.h"
#include "NR_MAC_gNB/nr_mac_gNB.h"
#include "LAYER2/NR_MAC_gNB/mac_proto.h"

void nr_dl_mcs_select_cqi_seeded(const gNB_MAC_INST *mac, nr_dl_candidate_t *candidates, int n_candidates)
{
  const NR_bler_options_t *bo = &mac->dl_bler;
  FOR_EACH_CANDIDATE(cand, candidates, n_candidates)
  {
    int mcs;
    NR_UE_sched_ctrl_t *sched_ctrl = &cand->UE->UE_sched_ctrl;

    if (cand->is_retx) {
      mcs = cand->current_mcs; /* retx MCS is fixed by the HARQ round */
    } else if (bo->harq_round_max == 1) {
      mcs = max(bo->min_mcs, min(bo->max_mcs, cand->max_mcs));
    } else if (cand->cqi > 0
               && cand->max_mcs > cand->current_mcs
               && sched_ctrl->dl_bler_stats.last_num_sched <= 3) {
      /* Seed MCS from CQI when OLLA cannot get a reliable BLER estimate.
       *
       * The threshold mirrors nr_adapt_mcs_from_bler's `num_sched > 3` gate:
       * with ≤3 schedules in the last BLER window, OLLA actually *decrements*
       * MCS (treating it as "no activity").  At scale (e.g. 60 UEs sharing
       * 14 DL slots / 10 ms TDD pattern, ≈ 1-2 schedules per UE per BLER
       * window) every UE hits this threshold and OLLA holds them all at
       * min_mcs forever — even with BLER ≈ 0 on perfect channel.
       *
       * When this branch fires, we use the UE's most recent CQI report
       * (which IS reliable because it's based on channel measurement, not
       * sample-starved BLER) to set MCS directly to the CQI-derived ceiling.
       * As soon as the UE accumulates ≥ 4 schedules in a window, OLLA's
       * normal path takes over. */
      mcs = max(bo->min_mcs, min(bo->max_mcs, cand->max_mcs));
      /* Rate-limit by RNTI low byte: first ~3 seeds per slot logged at INFO,
       * rest at DEBUG so we keep visibility into bootstrap without spamming. */
      static int seed_log_n[256] = {0};
      uint16_t key = cand->rnti & 0xFF;
      if (seed_log_n[key] < 3) {
        seed_log_n[key]++;
        LOG_I(NR_MAC,
              "[CQI_SEED] rnti=0x%04x: seed MCS %d → %d (CQI=%u, max=%d, last_n=%d, bler=%.4f)\n",
              cand->rnti, cand->current_mcs, mcs, cand->cqi, cand->max_mcs,
              sched_ctrl->dl_bler_stats.last_num_sched, cand->bler);
      } else {
        LOG_D(NR_MAC,
              "[CQI_SEED] rnti=0x%04x: seed MCS %d → %d (CQI=%u, max=%d, last_n=%d, bler=%.4f)\n",
              cand->rnti, cand->current_mcs, mcs, cand->cqi, cand->max_mcs,
              sched_ctrl->dl_bler_stats.last_num_sched, cand->bler);
      }
    } else if (!cand->bler_updated) {
      mcs = cand->current_mcs;
    } else {
      mcs = nr_adapt_mcs_from_bler(cand->current_mcs,
                                   bo->min_mcs,
                                   cand->max_mcs,
                                   cand->bler,
                                   bo->lower,
                                   bo->upper,
                                   cand->last_num_sched);
    }
    cand->sched_pdsch.mcs = mcs;
    if (!cand->is_retx)
      sched_ctrl->dl_bler_stats.mcs = mcs;
  }
}
SCHED_REGISTRY_ADD(dl_mcs_select, cqi_seeded, nr_dl_mcs_select_cqi_seeded);
