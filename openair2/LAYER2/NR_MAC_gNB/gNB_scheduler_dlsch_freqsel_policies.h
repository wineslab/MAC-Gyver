/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef GNB_SCHEDULER_DLSCH_FREQSEL_POLICIES_H
#define GNB_SCHEDULER_DLSCH_FREQSEL_POLICIES_H

#include "LAYER2/NR_MAC_gNB/nr_mac_gNB.h"

int nr_dl_worst_prbs(const nr_dl_sched_params_t *params,
                     nr_dl_candidate_t *candidates,
                     int n_candidates);

int nr_dl_best_prbs(const nr_dl_sched_params_t *params,
                    nr_dl_candidate_t *candidates,
                    int n_candidates);

int nr_dl_fixed_prbs(const nr_dl_sched_params_t *params,
                     nr_dl_candidate_t *candidates,
                     int n_candidates);

int nr_dl_random_prbs(const nr_dl_sched_params_t *params,
                      nr_dl_candidate_t *candidates,
                      int n_candidates);

int nr_dl_slide_prbs(const nr_dl_sched_params_t *params,
                     nr_dl_candidate_t *candidates,
                     int n_candidates);

int nr_dl_burst_prbs(const nr_dl_sched_params_t *params,
                     nr_dl_candidate_t *candidates,
                     int n_candidates);

#endif /* GNB_SCHEDULER_DLSCH_FREQSEL_POLICIES_H */
