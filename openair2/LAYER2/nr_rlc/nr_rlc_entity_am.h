/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef _NR_RLC_ENTITY_AM_H_
#define _NR_RLC_ENTITY_AM_H_

#include "nr_rlc_entity.h"
#include "nr_rlc_sdu.h"
#include "nr_rlc_pdu.h"
#include "nr_rlc_rx_manager.h"

/* One missing byte-range within a single SN. The full NACK set for the
 * window is a sorted doubly-linked list of these — maintained incrementally
 * by recv_pdu and check_t_reassembly so generate_status can render in
 * O(list size) instead of walking the whole RX manager. Per-SN granularity
 * (sn_start == sn_end always) keeps the maintenance local: a recv_pdu at
 * SN k only touches records with sn == k. Multi-SN NACK_range merging is
 * done at emit time in a single forward pass over the list. */
typedef struct nr_rlc_am_nack_range_s {
  int sn;                 /* the SN this gap belongs to */
  int so_start;           /* first missing byte offset, or 0 for fully-empty SN */
  int so_end;             /* last missing byte offset, or 0xffff for fully-empty SN */
  int cached_bytes;       /* non-merged encoded NACK record cost — see am_nack_compute_bytes */
  struct nr_rlc_am_nack_range_s *prev;
  struct nr_rlc_am_nack_range_s *next;
} nr_rlc_am_nack_range_t;

typedef struct {
  nr_rlc_entity_t common;

  /* configuration */
  int t_poll_retransmit;
  int t_reassembly;
  int t_status_prohibit;
  int poll_pdu;              /* -1 means infinity */
  int poll_byte;             /* -1 means infinity */
  int max_retx_threshold;
  int sn_field_length;

  int sn_modulus;
  int window_size;

  /* runtime rx */
  int rx_next;
  int rx_next_status_trigger;
  int rx_highest_status;
  int rx_next_highest;

  int status_triggered;
  /* Number of SNs in [rx_next, rx_highest_status) whose SDU is not yet
   * delivered (data not NULL on the first segment, or no segment at all).
   * Maintained incrementally by recv_pdu (delta on SN status transitions)
   * and recomputed only at t_reassembly expiry (the rare path where
   * rx_highest_status can leap across non-delivered SNs). Used as a
   * walk-free upper bound on the encoded status PDU size for the MAC
   * push mirror — exact byte count would need per-SN range tracking. */
  int n_missing_sns;
  /* Sorted doubly-linked list of all missing byte-ranges in
   * [rx_next, rx_highest_status). One entry per gap within a single SN.
   * Used by generate_status to render the NACK section in O(list) instead
   * of walking the RX manager in O(PDUs in window). Maintained at the
   * same hook sites as n_missing_sns. */
  nr_rlc_am_nack_range_t *nack_head;
  nr_rlc_am_nack_range_t *nack_tail;
  /* Sum of cached_bytes across the list. This is the encoded NACK section
   * cost WITHOUT cross-SN merging — an upper bound on the bytes
   * generate_status will actually emit (merging only reduces). */
  int nack_bytes_total;

  /* runtime tx */
  int tx_next;
  int tx_next_ack;
  int poll_sn;
  int pdu_without_poll;
  int byte_without_poll;
  int force_poll;

  /* set to the latest know time by the user of the module. Unit: ms */
  uint64_t t_current;

  /* deal with logging of buffer full */
  uint64_t t_log_buffer_full;
  int      sdu_rejected;

  /* timers (stores the TTI of activation, 0 means not active) */
  uint64_t t_poll_retransmit_start;
  uint64_t t_reassembly_start;
  uint64_t t_status_prohibit_start;

  /* rx management */
  nr_rlc_rx_manager_t *rx;
  int                 rx_size;
  int                 rx_maxsize;

  /* tx management */
  nr_rlc_sdu_segment_t *tx_list;
  nr_rlc_sdu_segment_t *tx_end;
  int                  tx_size;
  int                  tx_maxsize;

  nr_rlc_sdu_segment_t *wait_list;
  nr_rlc_sdu_segment_t *wait_end;

  nr_rlc_sdu_segment_t *retransmit_list;
} nr_rlc_entity_am_t;

void nr_rlc_entity_am_recv_sdu(nr_rlc_entity_t *entity,
                               char *buffer, int size,
                               int sdu_id);
void nr_rlc_entity_am_recv_pdu(nr_rlc_entity_t *entity,
                               char *buffer, int size);
nr_rlc_entity_buffer_status_t nr_rlc_entity_am_buffer_status(
    nr_rlc_entity_t *entity, int maxsize);
int nr_rlc_entity_am_generate_pdu(nr_rlc_entity_t *entity,
                                  char *buffer, int size);
void nr_rlc_entity_am_set_time(nr_rlc_entity_t *entity, uint64_t now);
void nr_rlc_entity_am_discard_sdu(nr_rlc_entity_t *_entity, int sdu_id);
void nr_rlc_entity_am_reestablishment(nr_rlc_entity_t *_entity);
void nr_rlc_entity_am_delete(nr_rlc_entity_t *entity);
int nr_rlc_entity_am_available_tx_space(nr_rlc_entity_t *entity);
int nr_rlc_entity_am_tx_list_occupancy(nr_rlc_entity_t *_entity);

#endif /* _NR_RLC_ENTITY_AM_H_ */
