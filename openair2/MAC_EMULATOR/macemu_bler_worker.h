/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * BLER worker — moves macemu_channel_block_error off the slot thread.
 *
 * Bursty HARQ ACK arrivals at high N (64+ UEs with multi-tap channels like
 * TDL-C 24-tap) blow the 500 µs slot-thread budget: every block_error call
 * is ~13 µs and 15-20 calls can land in the same slot at HARQ feedback
 * time. This module gives macemu_gnb_ack_dl_harq a non-blocking interface:
 *  - First time we want a result for (ue, harq_id): enqueue → PENDING.
 *  - Subsequent slots: poll → PENDING / ACK / NACK.
 * Slot thread keeps PENDING pids in the OAI feedback list and re-checks
 * next slot; the worker runs on a dedicated CPU (pin via MACEMU_BLER_CPU).
 *
 * Phase-1 scope: DL only. UL stays synchronous in handle_pusch (slot
 * thread) because its CRC indication needs to be delivered to OAI in the
 * same call. The DL HARQ ACK timeline (typically N+4 slots, ~2 ms) is
 * the slack we exploit.
 */

#ifndef MACEMU_BLER_WORKER_H
#define MACEMU_BLER_WORKER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  MACEMU_BLER_NOT_QUEUED = 0,
  MACEMU_BLER_PENDING    = 1,
  MACEMU_BLER_ACK        = 2,
  MACEMU_BLER_NACK       = 3,
} macemu_bler_state_t;

typedef struct {
  uint8_t  ue_id;
  bool     is_downlink;     /* true=DL; UL not yet routed through worker */
  uint8_t  mcs;
  uint8_t  mcs_table;
  uint16_t start_prb;
  uint16_t num_prbs;
  double   time_s;
  double   ul_tx_power_dbm; /* unused for DL */
  uint8_t  harq_id;
  uint8_t  harq_round;
  uint8_t  n_layers;        /* DL: rank actually scheduled (1 or 2). 0 ⇒ SISO/legacy. */
  uint16_t pm_index;        /* DL: precoding matrix index the scheduler chose
                             * (entry in RC.nrmac[0]->config[0].pmi_list). 0 = identity. */
  uint8_t  ul_n_layers;     /* UL: nrOfLayers from sched_pusch (1 or 2). 0 ⇒ SIMO legacy. */
  uint8_t  ul_tpmi;         /* UL: TPMI index from sched_pusch.
                             * 1-TX UE: ignored (no precoding choice).
                             * 2-TX UE rank-1: TS 38.211 Table 6.3.1.5-3 (6 codewords).
                             * 2-TX UE rank-2: TS 38.211 Table 6.3.1.5-4 (3 codewords). */
} macemu_bler_work_t;

void macemu_bler_worker_init(void);
void macemu_bler_worker_stop(void);

/* Lazy enqueue + poll. Lookup by (ue_id, dir, harq_id):
 *  - NOT_QUEUED: enqueue w, return PENDING
 *  - PENDING:    return PENDING (no re-enqueue)
 *  - ACK/NACK:   return result and reset slot to NOT_QUEUED (single-consume)
 * Returns NACK on out-of-range inputs (fail-safe). */
macemu_bler_state_t macemu_bler_evaluate(const macemu_bler_work_t *w);

/* Reset slot for (ue_id, dir, harq_id) — use when HARQ is aborted. */
void macemu_bler_cancel(uint8_t ue_id, bool is_downlink, uint8_t harq_id);

/* Read-and-reset telemetry. Same pattern as macemu_channel_get_cqi_compute_prof. */
void macemu_bler_worker_get_prof(uint64_t *enqueued, uint64_t *processed,
                                  uint64_t *queue_max_depth, uint64_t *worker_busy_ns);

#endif /* MACEMU_BLER_WORKER_H */
