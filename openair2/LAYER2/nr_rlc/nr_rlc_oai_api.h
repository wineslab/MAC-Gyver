/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief       Header file for nr_rlc_oai_api
 */

#include <stdbool.h>

#include "NR_RLC-BearerConfig.h"
#include "NR_RLC-Config.h"
#include "NR_LogicalChannelIdentity.h"
#include "NR_RadioBearerConfig.h"
#include "NR_CellGroupConfig.h"
#include "nr_rlc_ue_manager.h"


struct NR_RLC_Config;
struct NR_LogicalChannelConfig;

int nr_rlc_module_init(nr_rlc_op_mode_t mode);
typedef struct nr_rlc_data_ind {
  logical_chan_id_t ch;
  uint8_t *buf;
  tb_size_t len;
} nr_rlc_data_ind_t;
void nr_mac_rlc_data_ind(const module_id_t  module_idP,
                         const uint16_t ue_id,
                         const bool gnb_flagP,
                         const nr_rlc_data_ind_t *data,
                         int num_data);
/* \brief Fill up to pdu_siz_len RLC PDUs into buffer pointed to by buffer_pP,
 * or until tb_sizeP is reached.  Each PDU is preceded by 3 bytes (nothing is
 * written) that have to be filled by the consumer (with a MAC sub-PDU
 * subheader).  This function fills up to an entire TB in a single call, unlike
 * nr_mac_rlc_data_req() that fills only one RLC PDU in one step.  */
int nr_mac_rlc_multi_data_req(const module_id_t module_idP,
                              const uint16_t ue_id,
                              const bool gnb_flagP,
                              const logical_chan_id_t channel_idP,
                              const tb_size_t tb_sizeP,
                              char *buffer_pP,
                              tb_size_t *pdu_siz,
                              int pdu_siz_len);
/* \brief Fill one RLC PDU into buffer pointed to by buffer_pP, or until
 * tb_sizeP is reached. Note that NO header is prepended (for a MAC sub-PDU
 * subheader), and the user of the API has to fill the necessary data. */
tbs_size_t nr_mac_rlc_data_req(const module_id_t  module_idP,
                               const uint16_t ue_id,
                               const bool gnb_flagP,
                               const logical_chan_id_t channel_idP,
                               const tb_size_t tb_sizeP,
                               char *buffer_pP);
rlc_op_status_t nr_rlc_data_req(const protocol_ctxt_t *const ctxt_pP,
                                const srb_flag_t srb_flagP,
                                const rb_id_t rb_idP,
                                const mui_t muiP,
                                sdu_size_t sdu_sizeP,
                                uint8_t *sdu_pP);
void nr_mac_rlc_status_ind(uint16_t ue_id, frame_t frame, int n_ch, const logical_chan_id_t *ch, mac_rlc_status_resp_t *ret);

/* Register a MAC-owned mirror for the (ue_id, lcid) RLC entity. After this
 * call returns, RLC atomically writes (status_size + retx_size + tx_size)
 * into the first int32_t of *mirror (assumed to be
 * mac_rlc_status_resp_t.bytes_in_buffer) at each RLC API entry-point exit.
 * MAC can then read its own copy with no RLC call. Pass mirror=NULL to
 * unregister.
 *
 * If entity_out is non-NULL, *entity_out is populated with the opaque RLC
 * entity pointer on success. The caller can pass this back to
 * nr_mac_rlc_data_req_direct() to skip the O(N) UE-manager scan + entity
 * lookup on every data fetch. The pointer is valid until the UE is removed
 * (see nr_mac_release_ue — MAC must drop the cached pointer before RLC
 * frees the entity, which the canonical release path already does because
 * mac_remove_nr_ue runs after nr_rlc_remove_ue under the same sched_lock).
 *
 * Returns true if the (ue, lcid) had a live RLC entity at the time of the
 * call; false if no entity existed (caller should retry on a later slot
 * once bearer setup has propagated). */
bool nr_mac_rlc_register_mirror(uint16_t ue_id, logical_chan_id_t lcid,
                                 mac_rlc_status_resp_t *mirror,
                                 void **entity_out);

/* Fast variant of nr_mac_rlc_data_req for callers that hold a cached entity
 * pointer obtained from nr_mac_rlc_register_mirror. Skips the manager scan +
 * lookup. Still acquires the manager lock internally to serialize against
 * other RLC API entry points (recv_pdu, recv_sdu) that may run on other
 * threads.
 *
 * UB if `entity` is NULL or stale (entity freed via nr_rlc_remove_ue). The
 * caller is responsible for invalidating its cached pointer before the
 * canonical UE-release path frees the entity. */
tbs_size_t nr_mac_rlc_data_req_direct(void *entity,
                                       module_id_t module_idP,
                                       uint16_t ue_id,
                                       bool gnb_flagP,
                                       logical_chan_id_t channel_idP,
                                       tb_size_t tb_sizeP,
                                       char *buffer_pP);

/* Batched variant of nr_mac_rlc_multi_data_req that takes a cached entity
 * pointer. Generates up to pdu_siz_len RLC PDUs into buffer_pP under one
 * manager-lock acquire, leaving sizeof(NR_MAC_SUBHEADER_LONG)=3 bytes of
 * reserved header space before each PDU. Per-PDU sizes are written to
 * pdu_siz[]. Stops when:
 *   - the budget tb_sizeP is exhausted (less than 4 bytes left), OR
 *   - pdu_siz_len PDUs have been emitted, OR
 *   - rb->generate_pdu returns 0 (nothing more to send).
 *
 * Total bytes written (headers + PDU data) ≤ tb_sizeP. Caller is responsible
 * for filling in each NR_MAC_SUBHEADER_LONG using pdu_siz[j] afterward.
 *
 * Same lifetime constraint as nr_mac_rlc_data_req_direct: UB if `entity` is
 * NULL or stale.
 *
 * Returns the number of PDUs generated. */
int nr_mac_rlc_multi_data_req_direct(void *entity,
                                      module_id_t module_idP,
                                      uint16_t ue_id,
                                      bool gnb_flagP,
                                      logical_chan_id_t channel_idP,
                                      tb_size_t tb_sizeP,
                                      char *buffer_pP,
                                      tb_size_t *pdu_siz,
                                      int pdu_siz_len);

/* Drive the (ue, lcid) entity's set_time so its timers
 * (t_poll_retransmit, t_reassembly, t_status_prohibit) can fire and pushes
 * any resulting state change into the mirror. MAC must call this
 * periodically (e.g., once per slot per active LC) since with the push
 * model the per-slot nr_mac_rlc_status_ind() call is gone. */
void nr_mac_rlc_advance_time(uint16_t ue_id, logical_chan_id_t lcid);

void nr_rlc_add_srb(int ue_id, int srb_id, const NR_RLC_BearerConfig_t *rlc_BearerConfig);
void nr_rlc_add_drb(int ue_id, int drb_id, const NR_RLC_BearerConfig_t *rlc_BearerConfig);

void nr_rlc_set_rlf_handler(int ue_id, rlf_handler_t rlf_h);

logical_chan_id_t nr_rlc_get_lcid_from_rb(int ue_id, bool is_srb, int rb_id);
void nr_rlc_reestablish_entity(int ue_id, int lc_id);
void nr_rlc_remove_ue(int ue_id);
bool nr_rlc_update_id(int from_id, int to_id);

/* test function for CI to trigger reestablishments */
void nr_rlc_test_trigger_reestablishment(int ue_id);

void nr_rlc_release_entity(int ue_id, logical_chan_id_t channel_id);

void nr_rlc_reconfigure_entity(int ue_id, int lc_id, NR_RLC_Config_t *rlc_Config);

int nr_rlc_get_available_tx_space(const int ue_id, const logical_chan_id_t channel_idP);

int nr_rlc_tx_list_occupancy(int ue_id, logical_chan_id_t lcid);

void nr_rlc_activate_avg_time_to_tx(const int ue_id, const logical_chan_id_t channel_id, const bool is_on);

void nr_rlc_srb_recv_sdu(const int ue_id, const logical_chan_id_t channel_id, unsigned char *buf, int size);

bool nr_rlc_activate_srb0(int ue_id,
                          void *data,
                          void (*send_initial_ul_rrc_message)(int rnti, const uint8_t *sdu, sdu_size_t sdu_len, void *data));

bool nr_rlc_get_statistics(int ue_id, int srb_flag, int rb_id, nr_rlc_statistics_t *out);
