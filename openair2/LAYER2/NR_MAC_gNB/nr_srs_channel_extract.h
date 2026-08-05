/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef NR_SRS_CHANNEL_EXTRACT_H
#define NR_SRS_CHANNEL_EXTRACT_H

#include "LAYER2/NR_MAC_COMMON/nr_mac.h"
#include "nfapi_nr_interface_scf.h"

/* Extract per-RB |H|² from the FAPI normalized-IQ channel matrix and store it
 * in srs_feedback (rb_channel_energy + the raw ≤2×2 complex entries).
 * Aggregates over antenna ports/elements (sum |H|² across port pairs), then
 * expands PRGs to per-RB granularity by replication.
 *
 * Matrix layout: entry (uI, gI, pI) at index uI*Ng*num_prgs + gI*num_prgs + pI
 * — the same convention nr_srs_ri_computation reads (UE-port-major). */
void nr_srs_extract_rb_channel_energy(nr_srs_feedback_t *fb,
                                      const nfapi_nr_srs_normalized_channel_iq_matrix_t *iq,
                                      uint16_t srs_start_rb);

#endif /* NR_SRS_CHANNEL_EXTRACT_H */
