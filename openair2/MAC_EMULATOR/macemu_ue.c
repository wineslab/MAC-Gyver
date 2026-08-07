/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * MAC Emulator — UE side
 *
 * Replaces L1/RU with a software slot clock. Receives DL PDUs from
 * gNB macemu via UDP and delivers them to UE MAC. Captures UL PDUs
 * from UE MAC's scheduled_response and sends them to gNB via UDP.
 */

#define _GNU_SOURCE

#include "macemu_common.h"
#include "macemu_transport.h"
#include "macemu_channel.h"

#include <pthread.h>
#include <poll.h>
#include <sched.h>
#include <stdlib.h>
#include <time.h>
#include <string.h>

#include "common/utils/LOG/log.h"
#include "common/utils/ds/seq_arr.h"
#include "executables/softmodem-common.h"
#include "openair2/NR_UE_PHY_INTERFACE/NR_IF_Module.h"
#include "openair2/LAYER2/NR_MAC_UE/mac_defs.h"
#include "openair2/LAYER2/NR_MAC_UE/mac_proto.h"
#include "openair2/RRC/NR_UE/L2_interface_ue.h"
#include "fapi_nr_ue_interface.h"
#include "fapi_nr_ue_constants.h"
#include "common/utils/nr/nr_common.h"
#include "openair2/LAYER2/NR_MAC_COMMON/nr_mac_common.h"
/* NAS UE_id is NOT overridden here — it must stay 0 for correct ITTI
 * routing and NAS module indexing. TUN interface naming for multi-UE
 * is handled in create_ue_ip_if (nr_sdap.c) using node_number. */

extern int oai_exit;

static pthread_t macemu_ue_thread;
static int ue_rx_sock = -1;
static int ue_tx_sock = -1;
static int ue_mcast_sock = -1; /* multicast RX for broadcast messages (SSB, SIB, RA-RNTI) */
static struct sockaddr_in gnb_addr;
static uint8_t my_ue_id = 0;

/* UL HARQ retransmission buffer: caches initial PUSCH data per harq_id.
 * The UE MAC sets fapiTxPdu=NULL for retransmissions (new_data_indicator=0),
 * expecting the PHY to have the buffered TB. Since macemu has no PHY,
 * we cache the data here and resend it for retransmissions. */
#define MAX_UL_HARQ_PROCESSES 16
static struct {
  uint8_t data[MACEMU_MAX_MSG_SIZE]; /* full macemu_ul_data_t message */
  size_t  msg_len;                   /* total message length */
  bool    valid;
} ul_harq_buf[MAX_UL_HARQ_PROCESSES];

/* UE's current frame/slot — updated by slot thread from gNB slot ticks.
 * Used by DCI/PDSCH delivery so that dl_indication frame/slot matches
 * what ue_dci_configuration() just configured. */
static volatile frame_t ue_current_frame;
static volatile slot_t ue_current_slot;

static bool initial_synced = false; /* true after first slot tick received */

/* Diagnostic counters for periodic report */
static int ue_dci_dl_rx = 0;
static int ue_dci_ul_rx = 0;
static int ue_pusch_tx = 0;
static int ue_uci_tx = 0;
static int ue_pusch_retx = 0;
static int ue_srs_tx = 0;

/* Pending SRS config from gNB (valid for current slot only) */
static macemu_dl_srs_config_t pending_srs_config;
static bool have_pending_srs_config = false;

/* ---- Custom scheduled_response: intercepts UL PDUs ---- */

static int8_t macemu_ue_scheduled_response(nr_scheduled_response_t *rsp)
{
  if (!rsp)
    return -1;

  NR_UE_MAC_INST_t *mac = rsp->mac;

  /* DL config: MAC tells PHY what to receive — in macemu, nothing to do.
   * We deliver DL data directly from UDP, not from PHY. */
  if (rsp->dl_config) {
    /* Just clear it so MAC doesn't think it's pending */
    rsp->dl_config->number_pdus = 0;
  }

  /* UL config: MAC tells PHY what to transmit — we capture and send via UDP */
  if (rsp->ul_config) {
    fapi_nr_ul_config_request_t *ul_config = rsp->ul_config;

    for (int i = 0; i < ul_config->number_pdus; i++) {
      fapi_nr_ul_config_request_pdu_t *pdu = &ul_config->ul_config_list[i];

      switch (pdu->pdu_type) {
        case FAPI_NR_UL_CONFIG_TYPE_PRACH: {
          macemu_ul_prach_t msg = {0};
          msg.hdr.msg_type = MACEMU_MSG_UL_PRACH;
          msg.hdr.ue_id = my_ue_id;
          msg.hdr.frame = ul_config->frame;
          msg.hdr.slot = ul_config->slot;
          msg.hdr.payload_len = sizeof(msg) - sizeof(msg.hdr);
          msg.preamble_index = pdu->prach_config_pdu.ra_PreambleIndex;
          msg.start_symbol = pdu->prach_config_pdu.prach_start_symbol;
          msg.freq_index = pdu->prach_config_pdu.num_ra;
          msg.timing_advance = 0;
          msg.preamble_power = 0;

          macemu_udp_send(ue_tx_sock, &gnb_addr, &msg, sizeof(msg));
          LOG_D(MAC, "[MACEMU UE] Sent PRACH preamble %d in %d.%d\n",
                msg.preamble_index, ul_config->frame, ul_config->slot);
          break;
        }

        case FAPI_NR_UL_CONFIG_TYPE_PUSCH: {
          nfapi_nr_ue_pusch_pdu_t *pusch = &pdu->pusch_config_pdu;
          uint32_t pdu_len = pusch->tx_request_body.pdu_length;
          uint8_t *pdu_data = pusch->tx_request_body.fapiTxPdu;
          int harq_id = pusch->pusch_data.harq_process_id;
          bool is_retx = !pusch->pusch_data.new_data_indicator;

          if (pdu_data && pdu_len > 0) {
            /* New transmission: build message, cache it, and send */
            uint8_t buf[MACEMU_MAX_MSG_SIZE];
            macemu_ul_data_t *msg = (macemu_ul_data_t *)buf;
            memset(msg, 0, sizeof(*msg));
            msg->hdr.msg_type = MACEMU_MSG_UL_DATA;
            msg->hdr.ue_id = my_ue_id;
            msg->hdr.frame = ul_config->frame;
            msg->hdr.slot = ul_config->slot;
            /* Take the RNTI from the PUSCH PDU itself (set by the MAC scheduler
             * at the time the PUSCH was scheduled), not from mac->{crnti,ra.t_crnti}
             * read at TX time. The latter races with the RA state machine: under
             * 16-UE load, the RA can briefly clear t_crnti between scheduling
             * Msg3 and actually transmitting it, leaving us sending PUSCH with
             * rnti=0 → gNB can't find the RA UE → "UL SDU discarded" → no Msg4
             * → UE thinks RA failed → retries (but the gNB-side UE context
             * stays half-set-up, eventually leading to RRCReject via the
             * timeout/cleanup path). */
            msg->rnti = pusch->rnti;
            if (msg->rnti == 0)
              msg->rnti = mac->crnti ? mac->crnti : mac->ra.t_crnti;
            msg->harq_id = harq_id;
            msg->mcs = pusch->mcs_index;
            msg->rb_start = pusch->rb_start;
            msg->rb_size = pusch->rb_size;
            msg->tx_power = pusch->tx_power; /* from UE power control */
            msg->pdu_length = pdu_len;

            size_t total = sizeof(*msg) + pdu_len;
            if (total > MACEMU_MAX_MSG_SIZE) {
              LOG_E(MAC, "[MACEMU UE] PUSCH PDU %u B + hdr exceeds "
                         "MACEMU_MAX_MSG_SIZE=%d — dropped (rnti=0x%04x harq %d). "
                         "Bump MACEMU_MAX_MSG_SIZE.\n",
                    pdu_len, MACEMU_MAX_MSG_SIZE, msg->rnti, msg->harq_id);
            } else {
              memcpy(msg->data, pdu_data, pdu_len);
              msg->hdr.payload_len = total - sizeof(msg->hdr);

              /* Cache for retransmissions */
              if (harq_id >= 0 && harq_id < MAX_UL_HARQ_PROCESSES) {
                memcpy(ul_harq_buf[harq_id].data, buf, total);
                ul_harq_buf[harq_id].msg_len = total;
                ul_harq_buf[harq_id].valid = true;
              }

              macemu_udp_send(ue_tx_sock, &gnb_addr, buf, total);
              ue_pusch_tx++;
              LOG_D(MAC, "[MACEMU UE] Sent PUSCH %u bytes RNTI 0x%04x harq %d in %d.%d\n",
                    pdu_len, msg->rnti, msg->harq_id, ul_config->frame, ul_config->slot);
            }
          } else if (is_retx && harq_id >= 0 && harq_id < MAX_UL_HARQ_PROCESSES
                     && ul_harq_buf[harq_id].valid) {
            /* Retransmission: UE MAC sets fapiTxPdu=NULL, expecting PHY to
             * have the buffered TB. Resend cached message with updated timing. */
            macemu_ul_data_t *msg = (macemu_ul_data_t *)ul_harq_buf[harq_id].data;
            msg->hdr.frame = ul_config->frame;
            msg->hdr.slot = ul_config->slot;
            macemu_udp_send(ue_tx_sock, &gnb_addr, ul_harq_buf[harq_id].data,
                            ul_harq_buf[harq_id].msg_len);
            ue_pusch_retx++;
            LOG_D(MAC, "[MACEMU UE] Sent PUSCH retx %zu bytes harq %d in %d.%d\n",
                  ul_harq_buf[harq_id].msg_len, harq_id, ul_config->frame, ul_config->slot);
          } else if (is_retx) {
            LOG_W(MAC, "[MACEMU UE] PUSCH retx harq %d but no cached data!\n", harq_id);
          }

          /* UCI multiplexed on PUSCH: extract HARQ ACK/NACK and send as UCI.
           * When schedule_uci_on_pusch() decides to piggyback HARQ on PUSCH,
           * the PUCCH is not created — we must extract the HARQ from PUSCH. */
          if (pusch->pusch_uci.harq_ack_bit_length > 0) {
            macemu_ul_uci_t uci_msg = {0};
            uci_msg.hdr.msg_type = MACEMU_MSG_UL_UCI;
            uci_msg.hdr.ue_id = my_ue_id;
            uci_msg.hdr.frame = ul_config->frame;
            uci_msg.hdr.slot = ul_config->slot;
            uci_msg.hdr.payload_len = sizeof(uci_msg) - sizeof(uci_msg.hdr);
            uci_msg.rnti = mac->crnti ? mac->crnti : mac->ra.t_crnti;
            uci_msg.pucch_format = MACEMU_UCI_ON_PUSCH;

            macemu_udp_send(ue_tx_sock, &gnb_addr, &uci_msg, sizeof(uci_msg));
            ue_uci_tx++;
            LOG_D(MAC, "[MACEMU UE] Sent UCI-on-PUSCH marker RNTI 0x%04x in %d.%d\n",
                  uci_msg.rnti, ul_config->frame, ul_config->slot);
          }
          break;
        }

        case FAPI_NR_UL_CONFIG_TYPE_PUCCH: {
          fapi_nr_ul_config_pucch_pdu *pucch = &pdu->pucch_config_pdu;

          macemu_ul_uci_t msg = {0};
          msg.hdr.msg_type = MACEMU_MSG_UL_UCI;
          msg.hdr.ue_id = my_ue_id;
          msg.hdr.frame = ul_config->frame;
          msg.hdr.slot = ul_config->slot;
          msg.hdr.payload_len = sizeof(msg) - sizeof(msg.hdr);
          msg.rnti = pucch->rnti;
          msg.pucch_format = pucch->format_type;

          /* Ship the PUCCH content exactly as a real UE transmits it: the
           * format-0 cyclic-shift index and, for formats >= 2, the packed
           * UCI payload.  No UCI semantics here — the gNB decodes them
           * against the expected content it scheduled, like a real PHY. */
          msg.fmt0_mcs = (uint8_t)pucch->mcs;
          msg.n_bit = (uint16_t)pucch->n_bit;
          msg.payload = pucch->payload;

          macemu_udp_send(ue_tx_sock, &gnb_addr, &msg, sizeof(msg));
          ue_uci_tx++;
          LOG_D(MAC, "[MACEMU UE] Sent UCI RNTI 0x%04x fmt=%d n_bit=%d in %d.%d\n",
                msg.rnti, msg.pucch_format, msg.n_bit,
                ul_config->frame, ul_config->slot);
          break;
        }

        case FAPI_NR_UL_CONFIG_TYPE_SRS: {
          /* Send lightweight SRS ack to gNB.  The gNB already pre-computed
           * the channel matrix when it scheduled SRS — this ack just tells
           * it to deliver the cached result to the MAC layer. */
          fapi_nr_ul_config_srs_pdu *srs = &pdu->srs_config_pdu;

          macemu_ul_srs_t msg = {0};
          msg.hdr.msg_type = MACEMU_MSG_UL_SRS;
          msg.hdr.ue_id = my_ue_id;
          msg.hdr.frame = ul_config->frame;
          msg.hdr.slot = ul_config->slot;
          msg.hdr.payload_len = sizeof(msg) - sizeof(msg.hdr);
          msg.rnti = srs->rnti;
          msg.timing_advance = 0;

          macemu_udp_send(ue_tx_sock, &gnb_addr, &msg, sizeof(msg));
          ue_srs_tx++;
          have_pending_srs_config = false;
          LOG_D(MAC, "[MACEMU UE] Sent SRS ack RNTI 0x%04x in %d.%d\n",
                srs->rnti, ul_config->frame, ul_config->slot);
          break;
        }

        default:
          break;
      }

      pdu->pdu_type = FAPI_NR_UL_CONFIG_TYPE_DONE;
    }
    ul_config->number_pdus = 0;
    if (ul_config->slot >= 0) {
      pthread_mutex_unlock(&ul_config->mutex_ul_config);
    }
  }

  return 0;
}

/* Stubs for PHY functions not needed in macemu */
static void macemu_ue_phy_config_request(nr_phy_config_t *config)
{
  LOG_D(MAC, "[MACEMU UE] phy_config_request (no-op)\n");
}

static void macemu_ue_synch_request(nr_synch_request_t *synch_req)
{
  LOG_D(MAC, "[MACEMU UE] synch_request (no-op)\n");
}

/* ---- DL path: receive from gNB and deliver to UE MAC ---- */

/* Radio-link monitoring from the channel model.  Real RLM compares the
 * hypothetical PDCCH BLER against Qout/Qin (38.133 §8.1) — roughly
 * out-of-sync below -8 dB SINR, in-sync above -6 dB, hold in between.
 * Injecting this per-SSB lets the stock N310/T310/N311 machinery declare
 * and recover radio-link failure exactly as over the air.  (Previously
 * macemu pinned in_sync, so a UE in deep outage never declared RLF, never
 * left UE_CONNECTED, and never re-attached once its gNB context was
 * released — a permanent zombie after a coverage gap.) */
#define MACEMU_RLM_QOUT_SNR_DB (-8.0)
#define MACEMU_RLM_QIN_SNR_DB (-6.0)
static uint8_t macemu_ue_rlm_state(void)
{
  static uint8_t rlm = RLM_in_sync;
  static bool logged_first = false;
  const double snr_db = macemu_channel_get_dl_snr_db(my_ue_id);
  if (!logged_first) {
    LOG_I(MAC, "[MACEMU UE] RLM active: DL SNR %.1f dB (Qout %.0f / Qin %.0f)\n",
          snr_db, MACEMU_RLM_QOUT_SNR_DB, MACEMU_RLM_QIN_SNR_DB);
    logged_first = true;
  }
  const uint8_t prev = rlm;
  if (snr_db < MACEMU_RLM_QOUT_SNR_DB)
    rlm = RLM_out_of_sync;
  else if (snr_db > MACEMU_RLM_QIN_SNR_DB)
    rlm = RLM_in_sync;
  if (rlm != prev)
    LOG_I(MAC, "[MACEMU UE] RLM %s (DL SNR %.1f dB)\n",
          rlm == RLM_out_of_sync ? "OUT-OF-SYNC" : "IN-SYNC", snr_db);
  return rlm;
}

static void macemu_ue_handle_ssb(NR_UE_MAC_INST_t *mac, const macemu_dl_ssb_t *msg)
{
  fapi_nr_rx_indication_t rx_ind = {0};
  rx_ind.sfn = msg->hdr.frame;
  rx_ind.slot = msg->hdr.slot;
  rx_ind.number_pdus = 1;

  fapi_nr_rx_indication_body_t *body = &rx_ind.rx_indication_body[0];
  body->pdu_type = FAPI_NR_RX_PDU_TYPE_SSB;
  body->ssb_pdu.decoded_pdu = true;
  /* MIB is 3 bytes (24 bits), packed in bch_payload as little-endian:
   * bch_payload = MIB[0] | (MIB[1]<<8) | (MIB[2]<<16) */
  body->ssb_pdu.pdu[0] = msg->bch_payload & 0xFF;
  body->ssb_pdu.pdu[1] = (msg->bch_payload >> 8) & 0xFF;
  body->ssb_pdu.pdu[2] = (msg->bch_payload >> 16) & 0xFF;
  body->ssb_pdu.additional_bits = 0;
  body->ssb_pdu.ssb_index = msg->ssb_index;
  body->ssb_pdu.ssb_length = 8; /* Lmax for FR1 band n78 30kHz SCS */
  body->ssb_pdu.cell_id = msg->cell_id;

  /* Compute ssb_start_subcarrier from offsetToPointA and kSSB.
   * For FR1: both are in 15kHz units, divide by 2^scs to get SCS units.
   * ssb_start_subcarrier = 12 * (offsetPointA >> scs) + (kSSB >> scs) */
  int scs = mac->numerology;
  int kSSB = msg->ssb_start_subcarrier; /* SsbSubcarrierOffset = kSSB in 15kHz */
  int prb_offset = msg->ssb_offset_pointA >> scs;
  int sc_offset = kSSB >> scs;
  body->ssb_pdu.ssb_start_subcarrier = 12 * prb_offset + sc_offset;

  /* Must be the true absoluteFrequencySSB: the UE RRC stores it as
   * arfcn_ssb and feeds it into KgNB derivations — a mismatch with the
   * gNB's value makes every RRCReestablishment fail integrity. */
  body->ssb_pdu.arfcn = msg->arfcn_ssb;
  body->ssb_pdu.radiolink_monitoring = macemu_ue_rlm_state();

  LOG_D(MAC, "[MACEMU UE] SSB: cell_id=%d ssb_start_sc=%d (offsetPointA=%d kSSB=%d scs=%d)\n",
        msg->cell_id, body->ssb_pdu.ssb_start_subcarrier,
        msg->ssb_offset_pointA, kSSB, scs);

  /* Frame timing comes from slot ticks, not SSB. SSB is only for MIB decode. */

  /* Inject synthetic RSRP measurement alongside SSB.
   * RSRP = ss_pbch_power - pathloss_db, so that compute_nr_SSB_PL() returns
   * the correct path loss from the channel profile → standard UE power control works.
   * Only inject once ss_pbch_power is configured (after RRC config). */
  double pl = macemu_channel_get_pathloss(my_ue_id);
  int ss_pbch_power = mac->phy_config.config_req.ssb_config.ss_pbch_power;
  if (pl > 0 && ss_pbch_power != 0) {
    int rsrp_dbm = ss_pbch_power - (int)pl;
    rx_ind.number_pdus = 2;
    fapi_nr_rx_indication_body_t *meas = &rx_ind.rx_indication_body[1];
    meas->pdu_type = FAPI_NR_MEAS_IND;
    meas->l1_measurements.gNB_index = 0;
    meas->l1_measurements.Nid_cell = msg->cell_id;
    meas->l1_measurements.meas_type = NFAPI_NR_SS_MEAS;
    meas->l1_measurements.is_neighboring_cell = false;
    meas->l1_measurements.ssb_index = msg->ssb_index;
    meas->l1_measurements.rsrp_dBm = rsrp_dbm;
    meas->l1_measurements.sinr_dB = 0; /* not used for power control */
    meas->l1_measurements.radiolink_monitoring = macemu_ue_rlm_state();
    LOG_D(MAC, "[MACEMU UE] SSB RSRP injection: ss_pbch_power=%d PL=%.0f → RSRP=%d dBm\n",
          ss_pbch_power, pl, rsrp_dbm);
  }

  nr_downlink_indication_t dl_info = {0};
  dl_info.module_id = 0;
  dl_info.gNB_index = 0;
  dl_info.cc_id = 0;
  dl_info.frame = msg->hdr.frame;
  dl_info.slot = msg->hdr.slot;
  dl_info.rx_ind = &rx_ind;

  mac->if_module->dl_indication(&dl_info);
}

/* Inject a synthesized CSI-RS measurement into the existing FAPI MEAS_IND
 * path on the UE side. The gNB-side macemu stub computes CQI/RSRP from the
 * channel model (see macemu_gnb_send_csi_rs in macemu_gnb.c) and ships them
 * here in response to gNB MAC scheduling a CSI-RS via FAPI. From this call
 * onward the UE follows the unmodified OAI codepath:
 *   nr_ue_dl_indication
 *     → nr_ue_dl_processing
 *       → handle_l1_measurements (NR_IF_Module.c case FAPI_NR_MEAS_IND)
 *         → nr_ue_process_l1_measurements
 *           → mac->csirs_measurements.cqi = msg->cqi
 * which is then packed into UCI at the periodic CSI-report instance by
 * nr_ue_procedures.c. Table 1 only. */
static void macemu_ue_handle_meas_ind(NR_UE_MAC_INST_t *mac, const macemu_dl_meas_ind_t *msg)
{
  AssertFatal(msg->cqi_table == (uint8_t)NR_CSI_ReportConfig__cqi_Table_table1,
              "[MACEMU UE] DL_MEAS_IND cqi_table=%u; macemu only supports Table 1\n",
              msg->cqi_table);

  fapi_nr_rx_indication_t rx_ind = {0};
  rx_ind.sfn = msg->hdr.frame;
  rx_ind.slot = msg->hdr.slot;
  rx_ind.number_pdus = 1;

  fapi_nr_rx_indication_body_t *body = &rx_ind.rx_indication_body[0];
  body->pdu_type = FAPI_NR_MEAS_IND;
  body->l1_measurements.gNB_index = 0;
  body->l1_measurements.meas_type = NFAPI_NR_CSI_MEAS;
  body->l1_measurements.is_neighboring_cell = false;
  body->l1_measurements.rsrp_dBm = msg->rsrp_dBm;
  body->l1_measurements.rank_indicator = msg->ri;
  body->l1_measurements.i1 = msg->pmi_x1;
  body->l1_measurements.i2 = msg->pmi_x2;
  body->l1_measurements.cqi = msg->cqi;
  body->l1_measurements.radiolink_monitoring = RLM_no_monitoring;

  nr_downlink_indication_t dl_info = {0};
  dl_info.module_id = 0;
  dl_info.gNB_index = 0;
  dl_info.cc_id = 0;
  dl_info.frame = msg->hdr.frame;
  dl_info.slot = msg->hdr.slot;
  dl_info.rx_ind = &rx_ind;

  mac->if_module->dl_indication(&dl_info);
  LOG_D(NR_MAC, "[MACEMU UE] CSI MEAS_IND cqi=%u rsrp=%d dBm ri=%u pmi_x1=%u pmi_x2=%u @ %d.%d\n",
        msg->cqi, msg->rsrp_dBm, msg->ri, msg->pmi_x1, msg->pmi_x2,
        msg->hdr.frame, msg->hdr.slot);
}

static void macemu_ue_deliver_dci(NR_UE_MAC_INST_t *mac, const macemu_dl_dci_t *msg)
{
  /* Don't deliver DCIs until CORESET0 is configured (needs MIB + update_pdcch_config) */
  if (mac->type0_PDCCH_CSS_config.num_rbs == 0) {
    LOG_D(MAC, "[MACEMU UE] Dropping DCI: CORESET0 not configured yet (num_rbs=0)\n");
    return;
  }

  /* Filter out DCIs for RNTIs that don't belong to this UE.
   * In real PHY, the UE only decodes DCIs for its configured RNTIs.
   * Mirror get_rnti_type()'s state-gating: t_crnti only matches during
   * RA windows (WAIT_RAR, WAIT_CONTENTION_RESOLUTION); after RA succeeds,
   * the gNB-allocated TC-RNTI must equal the UE's c_rnti — accepting a
   * stale or foreign t_crnti at SUCCEEDED state corrupts c_rnti via Msg4
   * misrouting in multi-UE attach. */
  uint16_t rnti = msg->rnti;
  const bool ra_window = (mac->ra.ra_state == nrRA_WAIT_RAR
                          || mac->ra.ra_state == nrRA_WAIT_CONTENTION_RESOLUTION);
  if (rnti != 0xFFFF /* SI-RNTI */
      && rnti != 0xFFFE /* P-RNTI */
      && rnti != mac->crnti
      && !(ra_window && rnti == mac->ra.t_crnti)
      && !(ra_window && rnti == mac->ra.ra_rnti)) {
    return;
  }

  /* Use gNB's frame AND slot from the message header.
   * This ensures K1/K2 offsets compute correct future PUCCH/PUSCH slots.
   * If we used ue_current_frame, the UE might be several slots behind the
   * gNB, causing the computed PUCCH slot to be in the PAST — it would never
   * be sent. The gNB's HARQ ACK delivery drains by timing, so using the
   * gNB's frame for DL HARQ feedback works correctly. */
  frame_t dci_frame = msg->hdr.frame;
  slot_t dci_slot = msg->hdr.slot;

  /* Ensure DCI field sizes (nbits) are configured for this slot.
   * ue_dci_configuration() only calls nr_dci_size() for PDCCH monitoring occasion
   * slots. In macemu, gNB sends DCIs in every DL slot, but UE's current slot may
   * not be a monitoring occasion. Copy DCI templates from a slot that has the
   * relevant format configured.
   *
   * Two formats need their own source check: a slot configured for UE-specific SS
   * has DCI 1_1 nbits set but NOT DCI 1_0, and vice versa. Picking a slot that
   * only has 1_1 set and copying it to dci_slot leaves dci_slot's DCI 1_0 template
   * at zeros — extract_10_c_rnti() then reads harq_pid as 0 bits, every subsequent
   * field shifts, and the UE reads K1=0 from garbage → DCI 1_0 K1 AssertFatal at
   * nr_ue_procedures.c:1042. */
  dci_pdu_rel15_t *tpl_10 = &mac->def_dci_pdu_rel15[dci_slot][NR_DL_DCI_FORMAT_1_0];
  dci_pdu_rel15_t *tpl_11 = &mac->def_dci_pdu_rel15[dci_slot][NR_DL_DCI_FORMAT_1_1];
  if (tpl_10->harq_pid.nbits == 0) {
    for (int s = 0; s < NR_MAX_SLOTS_PER_FRAME; s++) {
      if (mac->def_dci_pdu_rel15[s][NR_DL_DCI_FORMAT_1_0].harq_pid.nbits != 0) {
        memcpy(tpl_10, &mac->def_dci_pdu_rel15[s][NR_DL_DCI_FORMAT_1_0], sizeof(*tpl_10));
        break;
      }
    }
  }
  if (tpl_11->srs_request.nbits == 0) {
    for (int s = 0; s < NR_MAX_SLOTS_PER_FRAME; s++) {
      if (mac->def_dci_pdu_rel15[s][NR_DL_DCI_FORMAT_1_1].srs_request.nbits != 0) {
        memcpy(tpl_11, &mac->def_dci_pdu_rel15[s][NR_DL_DCI_FORMAT_1_1], sizeof(*tpl_11));
        break;
      }
    }
  }
  /* Also copy UL DCI templates the same way (0_0 and 0_1 share with 1_0 / 1_1 wrt
   * which monitoring occasion configured them). */
  dci_pdu_rel15_t *tpl_00 = &mac->def_dci_pdu_rel15[dci_slot][NR_UL_DCI_FORMAT_0_0];
  dci_pdu_rel15_t *tpl_01 = &mac->def_dci_pdu_rel15[dci_slot][NR_UL_DCI_FORMAT_0_1];
  if (tpl_00->harq_pid.nbits == 0) {
    for (int s = 0; s < NR_MAX_SLOTS_PER_FRAME; s++) {
      if (mac->def_dci_pdu_rel15[s][NR_UL_DCI_FORMAT_0_0].harq_pid.nbits != 0) {
        memcpy(tpl_00, &mac->def_dci_pdu_rel15[s][NR_UL_DCI_FORMAT_0_0], sizeof(*tpl_00));
        break;
      }
    }
  }
  if (tpl_01->harq_pid.nbits == 0) {
    for (int s = 0; s < NR_MAX_SLOTS_PER_FRAME; s++) {
      if (mac->def_dci_pdu_rel15[s][NR_UL_DCI_FORMAT_0_1].harq_pid.nbits != 0) {
        memcpy(tpl_01, &mac->def_dci_pdu_rel15[s][NR_UL_DCI_FORMAT_0_1], sizeof(*tpl_01));
        break;
      }
    }
  }

  fapi_nr_dci_indication_t dci_ind = {0};
  dci_ind.SFN = dci_frame;
  dci_ind.slot = dci_slot;
  dci_ind.number_of_dcis = 1;

  fapi_nr_dci_indication_pdu_t *dci = &dci_ind.dci_list[0];
  dci->rnti = msg->rnti;
  dci->dci_format = msg->dci_format;
  dci->payloadSize = msg->payload_size_bits;
  memcpy(dci->payloadBits, msg->payload, sizeof(msg->payload));
  dci->n_CCE = msg->n_CCE;
  dci->N_CCE = msg->N_CCE;
  dci->coreset_type = msg->coreset_type;
  dci->ss_type = msg->ss_type;
  dci->cset_start = msg->cset_start;

  if (msg->is_ul)
    ue_dci_ul_rx++;
  else
    ue_dci_dl_rx++;

  LOG_D(MAC, "[MACEMU UE] DCI: rnti=0x%04x payload_bits=%d n_CCE=%d N_CCE=%d coreset=%d ss=%d cset_start=%d is_ul=%d fmt=%d\n",
        msg->rnti, msg->payload_size_bits, msg->n_CCE, msg->N_CCE,
        msg->coreset_type, msg->ss_type, msg->cset_start, msg->is_ul, msg->dci_format);

  /* All DCIs (DL and UL) are delivered via dl_indication.
   * UL DCIs create UL config entries in handle_dci() → nr_ue_process_dci_ul_00().
   * The UL scheduler picks them up later in nr_ue_ul_scheduler(). */
  nr_downlink_indication_t dl_info = {0};
  dl_info.module_id = 0;
  dl_info.gNB_index = 0;
  dl_info.cc_id = 0;
  dl_info.frame = dci_frame;
  dl_info.slot = dci_slot;
  dl_info.dci_ind = &dci_ind;
  mac->if_module->dl_indication(&dl_info);
}

static void macemu_ue_deliver_pdsch(NR_UE_MAC_INST_t *mac, const uint8_t *buf, int len, int harq_pid)
{
  /* Don't deliver PDSCH data until CORESET0 is configured */
  if (mac->type0_PDCCH_CSS_config.num_rbs == 0) {
    const macemu_dl_data_t *m = (const macemu_dl_data_t *)buf;
    LOG_W(MAC, "[MACEMU UE] Dropping PDSCH: CORESET0 not configured (rnti=0x%04x tb=%u)\n",
          m->rnti, m->tb_size);
    return;
  }

  const macemu_dl_data_t *msg = (const macemu_dl_data_t *)buf;

  /* RNTI filter — mirror the DCI filter at macemu_ue_deliver_dci(). In real
   * PHY the UE only *decodes* PDSCH whose DCI matched one of its configured
   * RNTIs. macemu broadcasts RAR (RA-RNTI) and SIB (SI-RNTI), so all UEs
   * receive them; without this filter, a UE whose RA-RNTI doesn't match
   * the broadcast hands the foreign PDU to nr_ue_process_mac_pdu, which
   * AssertFatals on the bogus MAC subheader length. (Crash seen at
   * nr_ue_procedures.c:4002 during multi-UE simultaneous attach.) */
  const uint16_t rnti = msg->rnti;
  const bool ra_window = (mac->ra.ra_state == nrRA_WAIT_RAR
                          || mac->ra.ra_state == nrRA_WAIT_CONTENTION_RESOLUTION);
  if (rnti != 0xFFFF              /* SI-RNTI */
      && rnti != 0xFFFE           /* P-RNTI */
      && rnti != mac->crnti
      && !(ra_window && rnti == mac->ra.t_crnti)
      && !(ra_window && rnti == mac->ra.ra_rnti)) {
    LOG_D(MAC, "[MACEMU UE] Dropping PDSCH for rnti=0x%04x (not ours)\n", rnti);
    return;
  }

  /* Determine RX PDU type from RNTI */
  uint8_t pdu_type;
  if (msg->rnti == 0xFFFF) {
    pdu_type = FAPI_NR_RX_PDU_TYPE_SIB;
  } else if (mac->ra.ra_state >= nrRA_WAIT_RAR && msg->rnti == mac->ra.ra_rnti) {
    pdu_type = FAPI_NR_RX_PDU_TYPE_RAR;
  } else {
    pdu_type = FAPI_NR_RX_PDU_TYPE_DLSCH;
  }

  /* SI acquisition gate.  A real UE decodes SI only while acquiring it: once
   * RRC is configured from SIB1, the MAC stops scheduling SI reception and
   * the periodic broadcasts go undecoded.  macemu has no PHY to provide that
   * gate — the gNB multicasts SIB every period so late attachers can join —
   * so replicate it here: while CONNECTED, forward a SIB TB up the stack only
   * when its payload differs from the last one processed (an SI update still
   * propagates); the ~50/s identical repeats would each re-run ASN.1 decode +
   * RRC reconfig + MAC TDD re-derivation otherwise.  Whenever the UE is NOT
   * in UE_CONNECTED — initial acquisition, or re-acquisition after a radio
   * link failure / RRC re-establishment (e.g. the UE walked out of coverage
   * and came back) — every copy flows, exactly like a UE scheduling SI
   * reception. */
  if (pdu_type == FAPI_NR_RX_PDU_TYPE_SIB) {
    static uint8_t last_sib[1024];
    static uint32_t last_sib_len; /* 0 = nothing cached yet */
    if (mac->state == UE_CONNECTED
        && msg->tb_size == last_sib_len
        && memcmp(last_sib, msg->data, msg->tb_size) == 0)
      return; /* connected + identical re-broadcast: already acquired */
    if (msg->tb_size <= sizeof(last_sib)) {
      memcpy(last_sib, msg->data, msg->tb_size);
      last_sib_len = msg->tb_size;
    } else {
      last_sib_len = 0; /* oversized: cannot cache, keep forwarding */
    }
  }

  /* Use gNB's frame + slot, consistent with DCI delivery */
  frame_t pdsch_frame = msg->hdr.frame;
  slot_t pdsch_slot = msg->hdr.slot;

  /* DL channel model is applied on the gNB side only (in macemu_gnb_ack_dl_harq).
   * The gNB decides ACK/NACK and controls HARQ retransmission. The UE must
   * always deliver received data — if it independently dropped TBs that the
   * gNB ACKed, those would be permanently lost (no retransmission), causing
   * RLC SN gaps and RLF. */

  fapi_nr_rx_indication_t rx_ind = {0};
  rx_ind.sfn = pdsch_frame;
  rx_ind.slot = pdsch_slot;
  rx_ind.number_pdus = 1;

  fapi_nr_rx_indication_body_t *body = &rx_ind.rx_indication_body[0];
  body->pdu_type = pdu_type;

  /* All PDU types (SIB, RAR, DLSCH) use pdsch_pdu fields in the FAPI struct */
  body->pdsch_pdu.pdu_length = msg->tb_size;
  body->pdsch_pdu.pdu = (uint8_t *)msg->data;
  body->pdsch_pdu.ack_nack = 1; /* always deliver — gNB controls HARQ */
  body->pdsch_pdu.harq_pid = harq_pid;

  LOG_D(MAC, "[MACEMU UE] PDSCH: rnti=0x%04x type=%d tb_size=%u harq_pid=%d frame=%d.%d\n",
        msg->rnti, pdu_type, msg->tb_size, harq_pid, pdsch_frame, pdsch_slot);

  nr_downlink_indication_t dl_info = {0};
  dl_info.module_id = 0;
  dl_info.gNB_index = 0;
  dl_info.cc_id = 0;
  dl_info.frame = pdsch_frame;
  dl_info.slot = pdsch_slot;
  dl_info.rx_ind = &rx_ind;

  mac->if_module->dl_indication(&dl_info);
}

/* Find harq_pid of the HARQ process most recently activated by handle_dci.
 * After DCI processing, the just-activated process has active=true and
 * ack_received=false. Previous processes should have ack_received=true
 * (PDSCH already delivered) or active=false (feedback sent). */
static int macemu_ue_find_harq_pid(NR_UE_MAC_INST_t *mac)
{
  for (int h = 0; h < NR_MAX_HARQ_PROCESSES; h++) {
    if (mac->dl_harq_info[h][0].active && !mac->dl_harq_info[h][0].ack_received)
      return h;
  }
  return 0; /* fallback */
}

#define MAX_BUFFERED_DL 8

/* Slot ordering across the 10-bit frame wrap (1024 frames * up-to-20 slots).
 * Returns the signed distance a - b, taking the short way around the cycle.
 * Used to detect "is the message I just received older or newer than what
 * I've already seen, accounting for occasional rare wraparound at frame
 * boundaries". */
static int slot_distance(frame_t a_frame, slot_t a_slot,
                          frame_t b_frame, slot_t b_slot)
{
  /* 32 slots/frame is the upper bound we ever expect; using a fixed scale
   * here avoids needing slots_per_frame plumbed in. Wrap modulus is
   * 1024 * 32 = 32768. */
  int a = a_frame * 32 + a_slot;
  int b = b_frame * 32 + b_slot;
  int diff = a - b;
  if (diff >  32768 / 2) diff -= 32768;
  else if (diff < -32768 / 2) diff += 32768;
  return diff;
}

/* Drain one socket into DCI/PDSCH buffers, processing SSBs immediately.
 * Every received message advances the slot reference (the gNB tick was
 * removed — UEs derive slot timing from whatever DL message arrives).
 * The slot reference is updated to the MAX (in modular order) of any
 * frame/slot tag seen; out-of-order messages don't pull it backwards. */
static void drain_dl_socket(int sockfd, NR_UE_MAC_INST_t *mac,
                            uint8_t dci_bufs[][MACEMU_MAX_MSG_SIZE], int *n_dci,
                            uint8_t pdsch_bufs[][MACEMU_MAX_MSG_SIZE],
                            int pdsch_lens[], int *n_pdsch,
                            int *n_msgs, frame_t *latest_frame, slot_t *latest_slot)
{
  uint8_t buf[MACEMU_MAX_MSG_SIZE];
  int n;

  while ((n = macemu_udp_recv(sockfd, buf, sizeof(buf), NULL)) > 0) {
    if ((size_t)n < sizeof(macemu_msg_hdr_t))
      continue;

    const macemu_msg_hdr_t *hdr = (const macemu_msg_hdr_t *)buf;
    LOG_D(MAC, "[MACEMU UE] recv msg_type=%d len=%d from_frame=%d.%d\n",
          hdr->msg_type, n, hdr->frame, hdr->slot);

    /* Slot timing: every message header carries frame/slot. Advance our
     * reference if this message is newer than what we've tracked so far. */
    if (slot_distance(hdr->frame, hdr->slot, *latest_frame, *latest_slot) > 0) {
      *latest_frame = hdr->frame;
      *latest_slot  = hdr->slot;
    }
    (*n_msgs)++;

    switch (hdr->msg_type) {
      case MACEMU_MSG_SLOT_TICK:
        /* Legacy: ignored. Slot reference was already updated above.
         * Kept in the protocol enum for forward/backward compat. */
        break;
      case MACEMU_MSG_DL_SSB:
        if ((size_t)n >= sizeof(macemu_dl_ssb_t))
          macemu_ue_handle_ssb(mac, (const macemu_dl_ssb_t *)buf);
        break;
      case MACEMU_MSG_DL_DCI:
        if ((size_t)n >= sizeof(macemu_dl_dci_t) && *n_dci < MAX_BUFFERED_DL) {
          memcpy(dci_bufs[*n_dci], buf, n);
          (*n_dci)++;
        }
        break;
      case MACEMU_MSG_DL_DATA:
        if ((size_t)n >= sizeof(macemu_dl_data_t) && *n_pdsch < MAX_BUFFERED_DL) {
          const macemu_dl_data_t *dmsg = (const macemu_dl_data_t *)buf;
          /* Filter PDSCH by RNTI — only accept PDSCHs addressed to this UE.
           * In real PHY, the UE only decodes PDSCHs for its configured RNTIs.
           * Without this, broadcast PDSCHs (e.g. Msg4 for another UE) crash
           * because the HARQ PID is inactive and PDU content doesn't match. */
          uint16_t rnti = dmsg->rnti;
          const bool ra_window = (mac->ra.ra_state == nrRA_WAIT_RAR
                                  || mac->ra.ra_state == nrRA_WAIT_CONTENTION_RESOLUTION);
          if (rnti != 0xFFFF /* SI-RNTI */
              && rnti != 0xFFFE /* P-RNTI */
              && rnti != mac->crnti
              && !(ra_window && rnti == mac->ra.t_crnti)
              && !(ra_window && rnti == mac->ra.ra_rnti)) {
            LOG_D(MAC, "[MACEMU UE] Dropping PDSCH: rnti=0x%04x not for us\n", rnti);
            break;
          }
          memcpy(pdsch_bufs[*n_pdsch], buf, n);
          pdsch_lens[*n_pdsch] = n;
          (*n_pdsch)++;
        }
        break;
      case MACEMU_MSG_DL_SRS_CONFIG:
        if ((size_t)n >= sizeof(macemu_dl_srs_config_t)) {
          memcpy(&pending_srs_config, buf, sizeof(macemu_dl_srs_config_t));
          have_pending_srs_config = true;
          LOG_D(MAC, "[MACEMU UE] Received SRS config: Ng=%d Nu=%d prgs=%d usage=%d\n",
                pending_srs_config.num_gnb_antenna_elements,
                pending_srs_config.num_ue_srs_ports,
                pending_srs_config.srs_bandwidth_size,
                pending_srs_config.srs_usage);
        }
        break;
      case MACEMU_MSG_DL_MEAS_IND:
        if ((size_t)n >= sizeof(macemu_dl_meas_ind_t))
          macemu_ue_handle_meas_ind(mac, (const macemu_dl_meas_ind_t *)buf);
        break;
      default:
        LOG_W(MAC, "[MACEMU UE] Unknown DL msg type %d\n", hdr->msg_type);
        break;
    }
  }
}

/* ---- Event-driven slot thread ---- */

static void *macemu_ue_slot_thread(void *arg)
{
  (void)arg;

  NR_UE_MAC_INST_t *mac = get_mac_inst(0);
  AssertFatal(mac != NULL, "[MACEMU UE] MAC instance is NULL\n");

  LOG_I(MAC, "[MACEMU UE] Slot thread started (event-driven, no busy-wait)\n");

  struct pollfd fds[2];
  fds[0].fd = ue_mcast_sock;
  fds[0].events = POLLIN;
  fds[1].fd = ue_rx_sock;
  fds[1].events = POLLIN;

  frame_t frame = 0;
  slot_t slot = 0;
  uint64_t slot_count = 0;
  int max_slot_delta_per_wake = 0;

  static uint8_t dci_bufs[MAX_BUFFERED_DL][MACEMU_MAX_MSG_SIZE];
  static uint8_t pdsch_bufs[MAX_BUFFERED_DL][MACEMU_MAX_MSG_SIZE];
  int pdsch_lens[MAX_BUFFERED_DL];
  int n_dci = 0, n_pdsch = 0; /* persistent across poll() wakeups */

  while (!oai_exit) {
    /* Wait for any incoming message (gNB tick, SSB, DCI, PDSCH, ...).
     * Tried removing the tick + UE self-tick path earlier — fails because
     * MAC's internal slot counter and gNB's must stay in lockstep for
     * PRACH timing, and self-tick from a separate timer source desyncs. */
    int poll_ret = poll(fds, 2, 100); /* 100ms shutdown-responsiveness floor */

    /* Drain both sockets. latest_frame/latest_slot tracks the newest
     * frame/slot tag observed across all received messages this wake.
     * DCI/PDSCH buffers ACCUMULATE across wakes if we wake before the
     * full set of per-slot messages has arrived (rare since gNB sends
     * them back-to-back; receive coalesces them in the socket). */
    int n_msgs = 0;
    frame_t latest_frame = frame;
    slot_t latest_slot = slot;

    drain_dl_socket(ue_mcast_sock, mac, dci_bufs, &n_dci, pdsch_bufs, pdsch_lens, &n_pdsch,
                    &n_msgs, &latest_frame, &latest_slot);
    drain_dl_socket(ue_rx_sock, mac, dci_bufs, &n_dci, pdsch_bufs, pdsch_lens, &n_pdsch,
                    &n_msgs, &latest_frame, &latest_slot);

    if (n_msgs == 0)
      continue; /* spurious wake / nothing to do */

    /* Detect large frame jump (RLF/reconnect) — flush stale messages */
    if (initial_synced) {
      int frame_diff = ((int)latest_frame - (int)frame + 1024) % 1024;
      if (frame_diff > 10) {
        LOG_W(MAC, "[MACEMU UE] Large frame jump: %d.%d -> %d.%d (diff=%d), flushing\n",
              frame, slot, latest_frame, latest_slot, frame_diff);
        uint8_t flush_buf[MACEMU_MAX_MSG_SIZE];
        while (macemu_udp_recv(ue_rx_sock, flush_buf, sizeof(flush_buf), NULL) > 0);
        while (macemu_udp_recv(ue_mcast_sock, flush_buf, sizeof(flush_buf), NULL) > 0);
        n_dci = 0;
        n_pdsch = 0;
      }
    }

    /* Compute how many slots have elapsed since our last advance. Could be
     * 0 (this wake was for messages tagged with our current slot — just
     * deliver them) or >0 (we were asleep through some idle slots, catch
     * MAC timers up). Never negative — out-of-order older messages don't
     * pull us backwards. */
    int slot_delta = 0;
    if (initial_synced)
      slot_delta = slot_distance(latest_frame, latest_slot, frame, slot);
    if (slot_delta < 0)
      slot_delta = 0;
    initial_synced = true;

    frame = latest_frame;
    slot = latest_slot;
    slot_count += slot_delta;
    if (slot_delta > max_slot_delta_per_wake)
      max_slot_delta_per_wake = slot_delta;

    /* Process RRC -> MAC messages (MIB config, SIB config, CellGroup, etc.) */
    do {
      notifiedFIFO_elt_t *elt = pollNotifiedFIFO(&mac->input_nf);
      if (!elt)
        break;
      nr_mac_rrc_message_t *rrc_msg = NotifiedFifoData(elt);
      LOG_D(MAC, "[MACEMU UE] Processing RRC->MAC msg type %d in %d.%d\n",
            rrc_msg->payload_type, frame, slot);
      process_msg_rcc_to_mac(rrc_msg, 0);
      delNotifiedFIFO_elt(elt);
    } while (true);

    /* Advance MAC timers by the number of slots that actually elapsed.
     * If slot_delta == 0 (multiple wakes for the same slot, e.g., DCI then
     * PDSCH), we skip this — slot_indication for the current slot was
     * already run in a prior iteration. */
    for (int t = 0; t < slot_delta; t++) {
      mac->if_module->slot_indication(0, false);
      mac->if_module->slot_indication(0, true);
    }

    /* Tick the RRC timers once per frame.  With a real PHY this call lives
     * in the nr-ue.c processing loop, which macemu skips — without it every
     * UE RRC timer (T300/T301/T310/T311...) is frozen, so radio-link
     * failure and RA supervision can never fire in emulation. */
    {
      static frame_t rrc_tick_last_frame = -1;
      static int rrc_tick_hfn = 0;
      if (frame != rrc_tick_last_frame) {
        if (rrc_tick_last_frame >= 0 && frame < rrc_tick_last_frame)
          rrc_tick_hfn++; /* SFN wrap */
        rrc_tick_last_frame = frame;
        nr_ue_rrc_timer_trigger(0, rrc_tick_hfn, frame, 0);
      }
    }

    /* Run DL scheduler (configures DCI sizes via ue_dci_configuration).
     * Must run BEFORE DCI delivery so def_dci_pdu_rel15[slot] is populated. */
    {
      nr_downlink_indication_t dl_info = {0};
      dl_info.module_id = 0;
      dl_info.gNB_index = 0;
      dl_info.cc_id = 0;
      dl_info.frame = frame;
      dl_info.slot = slot;
      dl_info.dci_ind = NULL;
      dl_info.rx_ind = NULL;
      mac->if_module->dl_indication(&dl_info);
    }

    /* Publish current frame/slot for DCI/PDSCH delivery functions */
    ue_current_frame = frame;
    ue_current_slot = slot;

    /* Deliver DCIs first (activates HARQ processes) */
    for (int i = 0; i < n_dci; i++)
      macemu_ue_deliver_dci(mac, (const macemu_dl_dci_t *)dci_bufs[i]);

    /* Deliver PDSCHs with correct harq_pid from DCI processing */
    for (int i = 0; i < n_pdsch; i++) {
      const macemu_dl_data_t *msg = (const macemu_dl_data_t *)pdsch_bufs[i];
      int harq_pid = 0;
      if (msg->rnti != 0xFFFF && !(mac->ra.ra_state >= nrRA_WAIT_RAR && msg->rnti == mac->ra.ra_rnti))
        harq_pid = macemu_ue_find_harq_pid(mac);
      macemu_ue_deliver_pdsch(mac, pdsch_bufs[i], pdsch_lens[i], harq_pid);
    }

    /* Run UL scheduler */
    {
      nr_uplink_indication_t ul_info = {0};
      ul_info.module_id = 0;
      ul_info.gNB_index = 0;
      ul_info.cc_id = 0;
      ul_info.frame = frame;
      ul_info.slot = slot;
      mac->if_module->ul_indication(&ul_info);
    }

    /* Reset DL buffers for next slot */
    n_dci = 0;
    n_pdsch = 0;

    if (slot_count % 2000 == 0) {
      LOG_D(MAC, "[MACEMU UE] slot_count=%lu frame=%d.%d dci_dl=%d dci_ul=%d pusch_tx=%d pusch_retx=%d uci_tx=%d max_slot_delta/wake=%d udp_drops=%d\n",
            (unsigned long)slot_count, frame, slot,
            ue_dci_dl_rx, ue_dci_ul_rx, ue_pusch_tx, ue_pusch_retx, ue_uci_tx,
            max_slot_delta_per_wake, macemu_udp_send_drops);
    }
  }

  LOG_I(MAC, "[MACEMU UE] Slot thread exiting\n");
  return NULL;
}

/* ---- Init / Stop ---- */

void macemu_ue_init(uint8_t ue_id, int nb_antennas_rx, int nb_antennas_tx)
{
  AssertFatal(nb_antennas_rx == MACEMU_UE_ANTENNA_PORTS
                  && nb_antennas_tx == MACEMU_UE_ANTENNA_PORTS,
              "[MACEMU UE] only %dRX/%dTX UEs are currently supported; configured RX=%d TX=%d. "
              "Use --ue-nb-ant-rx %d --ue-nb-ant-tx %d.\n",
              MACEMU_UE_ANTENNA_PORTS,
              MACEMU_UE_ANTENNA_PORTS,
              nb_antennas_rx,
              nb_antennas_tx,
              MACEMU_UE_ANTENNA_PORTS,
              MACEMU_UE_ANTENNA_PORTS);

  my_ue_id = ue_id;

  LOG_I(MAC, "[MACEMU UE] Initializing UE MAC emulator (ue_id=%d)\n", ue_id);

  /* Set up UDP sockets */
  uint16_t rx_port = macemu_ue_rx_port(ue_id);
  ue_rx_sock = macemu_udp_socket(rx_port);
  AssertFatal(ue_rx_sock >= 0, "[MACEMU UE] Failed to create RX socket on port %d\n", rx_port);

  /* TX socket: bind to UE TX port, send to gNB RX port */
  uint16_t tx_port = macemu_ue_tx_port(ue_id);
  ue_tx_sock = macemu_udp_socket(tx_port);
  AssertFatal(ue_tx_sock >= 0, "[MACEMU UE] Failed to create TX socket on port %d\n", tx_port);

  macemu_addr(&gnb_addr, MACEMU_GNB_RX_PORT);

  /* Multicast RX socket for broadcast messages (SSB, SIB, RA-RNTI).
   * All UE processes join the same multicast group — one gNB sendto
   * reaches everyone. SO_REUSEADDR/SO_REUSEPORT allow multiple UEs
   * to bind the same port in a shared network namespace. */
  ue_mcast_sock = macemu_mcast_rx_socket(MACEMU_MCAST_PORT, MACEMU_MCAST_ADDR);
  AssertFatal(ue_mcast_sock >= 0, "[MACEMU UE] Failed to create multicast socket on %s:%d\n",
              MACEMU_MCAST_ADDR, MACEMU_MCAST_PORT);

  LOG_I(MAC, "[MACEMU UE] RX port %d, TX port %d, mcast %s:%d, gNB RX port %d\n",
        rx_port, tx_port, MACEMU_MCAST_ADDR, MACEMU_MCAST_PORT, MACEMU_GNB_RX_PORT);

  /* Override FAPI callbacks on the MAC instance */
  NR_UE_MAC_INST_t *mac = get_mac_inst(0);
  AssertFatal(mac != NULL, "[MACEMU UE] MAC instance is NULL\n");
  AssertFatal(mac->if_module != NULL, "[MACEMU UE] IF module is NULL\n");

  /* Set band from CLI — needed for CORESET0 config before SIB1 is decoded */
  mac->nr_band = get_softmodem_params()->band;

  /* Initialize channel impairment model (optional config file) */
  macemu_channel_init(getenv("MACEMU_CHANNEL_CONFIG"));

  mac->if_module->scheduled_response = macemu_ue_scheduled_response;
  mac->if_module->phy_config_request = macemu_ue_phy_config_request;
  mac->if_module->synch_request = macemu_ue_synch_request;
  /* Keep dl_indication, ul_indication, slot_indication as-is — they call MAC */

  LOG_I(MAC, "[MACEMU UE] FAPI callbacks overridden\n");

  /* Start event-driven slot thread.
   * No busy-wait, no dedicated core, no SCHED_FIFO needed.
   * The thread blocks on poll() and wakes when gNB sends slot ticks. */
  int ret = pthread_create(&macemu_ue_thread, NULL, macemu_ue_slot_thread, NULL);
  AssertFatal(ret == 0, "[MACEMU UE] Failed to create slot thread: %d\n", ret);
  pthread_setname_np(macemu_ue_thread, "macemu_ue");

  LOG_I(MAC, "[MACEMU UE] UE MAC emulator initialized (event-driven)\n");
}

void macemu_ue_stop(void)
{
  LOG_I(MAC, "[MACEMU UE] Stopping\n");
  pthread_join(macemu_ue_thread, NULL);
  if (ue_rx_sock >= 0)
    close(ue_rx_sock);
  if (ue_tx_sock >= 0)
    close(ue_tx_sock);
  if (ue_mcast_sock >= 0)
    close(ue_mcast_sock);
  LOG_I(MAC, "[MACEMU UE] Stopped\n");
}
