/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * True-channel UL MCS policy for the MAC emulator.
 */

#include "macemu_channel.h"
#include "macemu_gnb.h"

#include "openair2/LAYER2/NR_MAC_gNB/gNB_scheduler_ulsch_default_policies.h"
#include "openair2/LAYER2/NR_MAC_gNB/nr_sched_registries.h"

static void nr_ul_mcs_select_macemu_oracle(const gNB_MAC_INST *mac,
                                            nr_ul_candidate_t *candidates,
                                            int n_candidates)
{
  nr_ul_mcs_select_default(mac, candidates, n_candidates);

  FOR_EACH_CANDIDATE(candidate, candidates, n_candidates)
  {
    if (candidate->is_retx)
      continue;

    const int ue_id = macemu_gnb_get_ue_id(candidate->rnti);
    if (ue_id < 0)
      continue;

    const int oracle_mcs = macemu_channel_get_ul_oracle_mcs((uint8_t)ue_id,
                                                            macemu_gnb_get_time_s(),
                                                            candidate->mcs_table,
                                                            mac->ul_bler.upper);
    if (oracle_mcs < 0)
      continue;

    const int mcs = max(mac->ul_bler.min_mcs, min(candidate->max_mcs, oracle_mcs));
    candidate->sched_pusch.mcs = mcs;
    candidate->UE->UE_sched_ctrl.ul_bler_stats.mcs = mcs;
  }
}
SCHED_REGISTRY_ADD(ul_mcs_select, macemu_oracle, nr_ul_mcs_select_macemu_oracle);
