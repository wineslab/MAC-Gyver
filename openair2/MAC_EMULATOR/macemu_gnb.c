/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * MAC Emulator — gNB side
 *
 * Replaces L1/RU with a software slot clock that ticks at real-time
 * slot rate and drives the MAC scheduler directly via NR_slot_indication.
 * Sends DL PDUs to UEs and receives UL PDUs via UDP.
 */

#define _GNU_SOURCE

#include "macemu_common.h"
#include "macemu_transport.h"
#include "macemu_channel.h"
#include "macemu_bler_worker.h"

#include <pthread.h>
#include <sched.h>
#include <time.h>
#include <string.h>
#include <strings.h>
#include <stdio.h>
#include <stdlib.h>

#include "common/utils/LOG/log.h"
#include "common/ran_context.h"
#include "common/utils/nr/nr_common.h"
#include "common/utils/threadPool/notified_fifo.h"
#include "executables/softmodem-common.h"
#include "openair2/NR_PHY_INTERFACE/NR_IF_Module.h"
#include "openair2/LAYER2/NR_MAC_gNB/nr_mac_gNB.h"
#include "openair2/LAYER2/NR_MAC_gNB/mac_proto.h"
#include "openair2/LAYER2/NR_MAC_COMMON/nr_mac_common.h"
#include "nfapi/open-nFAPI/nfapi/public_inc/nfapi_nr_interface.h"
#include "fapi_nr_ue_interface.h"

#include <stdatomic.h>
#include <sys/resource.h>

extern RAN_CONTEXT_t RC;
extern int oai_exit;

static pthread_t macemu_gnb_thread;
static int gnb_rx_sock = -1;
static int gnb_tx_sock = -1; /* separate TX socket to avoid ICMP errors on RX path */

/* Current gNB timing (updated by slot thread, read by HARQ delivery) */
static frame_t gnb_current_frame = 0;
static slot_t gnb_current_slot = 0;

/* Monotonic slot counter — never wraps (used for Jakes time computation) */
static uint64_t gnb_monotonic_slots = 0;
static double gnb_slot_duration_s = 0.0005; /* default 30kHz SCS, updated at thread start */

/* Last real PUSCH TX power per UE (from the UE power-control loop), captured at
 * decode; the genie UL MCS oracle reuses it as this UE's operating power. */
static int16_t macemu_last_ul_txpower_dbm[MACEMU_MAX_UES];
static bool macemu_ul_txpower_seen[MACEMU_MAX_UES];

/* Control-plane (PUCCH F0) DTX model. macemu synthesizes DL ACK/NACK
 * gNB-side (no PHY / real PUCCH), so a feedback occasion the gNB detector
 * would have missed is injected as a forced NACK in the DL HARQ feedback
 * synthesis (timing-window excursion under delay spread; see the model
 * note in macemu_channel.c). */
static uint64_t total_pucch_dtx = 0;

/* RNTI -> UE ID mapping (populated during RA) */
static struct {
  uint16_t rnti;
  uint8_t  ue_id;
  bool     active;
} rnti_map[MACEMU_MAX_UES];

/* Pre-computed UE destination addresses (unicast) */
static struct sockaddr_in ue_addrs[MACEMU_MAX_UES];
static int num_ues_configured = 0; /* auto-incremented as UEs register via PRACH */

/* Multicast destination for broadcast messages */
static struct sockaddr_in mcast_dest;

/* ---- PRACH preamble origin tracking for per-UE RAR unicast ----
 *
 * Each PRACH preamble we receive on UDP carries the source ue_id in its header.
 * We remember (preamble, RO, ue_id) so that when the gNB MAC generates a Msg2
 * RAR PDSCH for that preamble, we can parse the RAPID out of the MAC PDU and
 * unicast the PDSCH to that ue_id only — instead of broadcasting to all UEs.
 *
 * Without this, every UE in the cell receives every UE's RAR PDSCH (via multicast)
 * and processes RAPID mismatches as contention-resolution failures.  See
 * gNB_scheduler_RA.c — develop's refactor generates one Msg2 per UE entry in
 * access_ue_list, so multiple Msg2s with different RAPIDs land at the same RO.
 * We keep DCI broadcast (small, all UEs need to decode for the RA-RNTI scramble)
 * and unicast the heavy PDSCH. */

typedef struct {
  uint8_t  preamble_index;
  uint16_t frame;
  uint8_t  slot;
  uint8_t  ue_id;
  bool     active;
  uint64_t seq;     /* insertion order so we can prefer most recent on collision */
} macemu_prach_origin_t;

/* Sized generously: each UE may have several retries in flight under heavy contention. */
#define MACEMU_PRACH_ORIGIN_CAP (MACEMU_MAX_UES * 4)
static macemu_prach_origin_t prach_origin[MACEMU_PRACH_ORIGIN_CAP];
static uint64_t prach_origin_seq = 0;

static void prach_origin_add(uint8_t preamble, uint16_t frame, uint8_t slot, uint8_t ue_id)
{
  prach_origin_seq++;
  /* Prefer overwriting any stale entry for the same (preamble, RO). */
  for (int i = 0; i < MACEMU_PRACH_ORIGIN_CAP; i++) {
    if (prach_origin[i].active
        && prach_origin[i].preamble_index == preamble
        && prach_origin[i].frame == frame
        && prach_origin[i].slot == slot) {
      prach_origin[i].ue_id = ue_id;
      prach_origin[i].seq = prach_origin_seq;
      return;
    }
  }
  /* Otherwise take an inactive slot. */
  for (int i = 0; i < MACEMU_PRACH_ORIGIN_CAP; i++) {
    if (!prach_origin[i].active) {
      prach_origin[i] = (macemu_prach_origin_t){
        .preamble_index = preamble, .frame = frame, .slot = slot,
        .ue_id = ue_id, .active = true, .seq = prach_origin_seq};
      return;
    }
  }
  /* Full: evict oldest (lowest seq). */
  int oldest = 0;
  for (int i = 1; i < MACEMU_PRACH_ORIGIN_CAP; i++)
    if (prach_origin[i].seq < prach_origin[oldest].seq) oldest = i;
  prach_origin[oldest] = (macemu_prach_origin_t){
    .preamble_index = preamble, .frame = frame, .slot = slot,
    .ue_id = ue_id, .active = true, .seq = prach_origin_seq};
}

/* Look up which ue_id sent a preamble — most recent (highest seq) wins on ties. */
static int prach_origin_lookup_ue(uint8_t preamble)
{
  int best_i = -1;
  uint64_t best_seq = 0;
  for (int i = 0; i < MACEMU_PRACH_ORIGIN_CAP; i++) {
    if (prach_origin[i].active
        && prach_origin[i].preamble_index == preamble
        && prach_origin[i].seq >= best_seq) {
      best_i = i;
      best_seq = prach_origin[i].seq;
    }
  }
  return best_i >= 0 ? (int)prach_origin[best_i].ue_id : -1;
}

/* Parse RAR MAC PDU per TS 38.321 §6.2.3 — find the first RAPID subPDU.
 *   Header bit layout: [E(1) | T(1) | R(2) | BI(4)]  when T = 0
 *                      [E(1) | T(1) | RAPID(6)]      when T = 1
 *   Returns RAPID in [0, 63] or -1 if not found / malformed. */
static int parse_rar_rapid(const uint8_t *pdu, uint32_t len)
{
  uint32_t off = 0;
  /* Walk through subPDU headers — BI subPDUs are 1 byte, RAPID subPDU stops walk. */
  while (off < len) {
    uint8_t h = pdu[off];
    bool t = (h >> 6) & 1;
    if (t)
      return (int)(h & 0x3F);
    bool e = (h >> 7) & 1;
    off += 1; /* BI subPDU has no payload */
    if (!e) break; /* E=0 means no more subPDUs */
  }
  return -1;
}

/* ---- RNTI <-> UE ID routing ---- */

static int rnti_to_ue_id(uint16_t rnti)
{
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    if (rnti_map[i].active && rnti_map[i].rnti == rnti)
      return rnti_map[i].ue_id;
  }
  return -1;
}

static void rnti_map_add(uint16_t rnti, uint8_t ue_id)
{
  /* Update an existing RNTI first. */
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    if (rnti_map[i].active && rnti_map[i].rnti == rnti) {
      rnti_map[i].ue_id = ue_id;
      return;
    }
  }

  /* A restarted emulator process represents the same physical UE but obtains
   * a new RNTI.  Retire its old route instead of consuming another table
   * entry on every fresh attachment. */
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    if (rnti_map[i].active && rnti_map[i].ue_id == ue_id) {
      LOG_D(MAC, "[MACEMU] UE %d RNTI remapped 0x%04x -> 0x%04x\n",
            ue_id, rnti_map[i].rnti, rnti);
      rnti_map[i].rnti = rnti;
      return;
    }
  }

  /* First attachment for this emulated UE: allocate a route. */
  for (int i = 0; i < MACEMU_MAX_UES; i++) {
    if (!rnti_map[i].active) {
      rnti_map[i].rnti = rnti;
      rnti_map[i].ue_id = ue_id;
      rnti_map[i].active = true;
      if (ue_id + 1 > num_ues_configured)
        num_ues_configured = ue_id + 1;
      LOG_I(MAC, "[MACEMU] RNTI 0x%04x mapped to UE %d (num_ues=%d)\n", rnti, ue_id, num_ues_configured);
      return;
    }
  }
  LOG_E(MAC, "[MACEMU] RNTI map full, cannot add 0x%04x\n", rnti);
}

/* Genie UL MCS bridge for the "macemu_genie" ul_mcs_select policy.  Maps
 * rnti->ue_id and the slot clock onto the true-channel oracle, using the UE's
 * last real PC-loop TX power as its operating power, and returns the highest
 * MCS whose predicted BLER <= bler_target (config: genie_bler_target).
 * Returns -1 when the UE is unmapped, so the caller keeps its
 * pipeline-selected MCS. */
int macemu_gnb_genie_ul_mcs(uint16_t rnti, uint16_t rb_start, uint16_t rb_size,
                            uint8_t mcs_table, uint8_t n_layers, uint8_t tpmi,
                            double bler_target)
{
  const int ue_id = rnti_to_ue_id(rnti);
  if (ue_id < 0 || ue_id >= MACEMU_MAX_UES)
    return -1;
  /* Use the UE's most recent real PUSCH power; before the first UL TB, fall back
   * to the no-PC reference so the very first grants are not left un-adapted. */
  const double tx_power_dbm = macemu_ul_txpower_seen[ue_id]
                                  ? (double)macemu_last_ul_txpower_dbm[ue_id]
                                  : 23.0;
  const double time_s = gnb_monotonic_slots * gnb_slot_duration_s;
  return (int)macemu_channel_ul_genie_mcs((uint8_t)ue_id, time_s, rb_start, rb_size,
                                          tx_power_dbm, mcs_table, n_layers, tpmi,
                                          bler_target);
}

/* ---- DL path: extract from sched_rsp and send to UEs ---- */

static void send_to_ue(uint8_t ue_id, const void *buf, size_t len)
{
  if (ue_id == MACEMU_UE_ID_BROADCAST) {
    /* Single multicast send reaches all UEs — scales to any number of UEs
     * with constant O(1) syscall cost per broadcast. */
    macemu_udp_send(gnb_tx_sock, &mcast_dest, buf, len);
  } else if (ue_id < MACEMU_MAX_UES) {
    macemu_udp_send(gnb_tx_sock, &ue_addrs[ue_id], buf, len);
  }
}

static uint32_t gnb_ssb_arfcn; /* absoluteFrequencySSB, cached at init */

static void macemu_gnb_send_ssb(frame_t frame, slot_t slot,
                                const nfapi_nr_dl_tti_ssb_pdu_rel15_t *ssb)
{
  macemu_dl_ssb_t msg = {0};
  msg.hdr.msg_type = MACEMU_MSG_DL_SSB;
  msg.hdr.ue_id = MACEMU_UE_ID_BROADCAST;
  msg.hdr.frame = frame;
  msg.hdr.slot = slot;
  msg.hdr.payload_len = sizeof(msg) - sizeof(msg.hdr);
  msg.cell_id = ssb->PhysCellId;
  msg.ssb_index = ssb->SsbBlockIndex;
  msg.ssb_start_subcarrier = ssb->SsbSubcarrierOffset;
  msg.ssb_offset_pointA = ssb->ssbOffsetPointA;
  msg.bch_payload = ssb->bchPayload;
  msg.arfcn_ssb = gnb_ssb_arfcn;

  send_to_ue(MACEMU_UE_ID_BROADCAST, &msg, sizeof(msg));
}

static void macemu_gnb_send_dci(frame_t frame, slot_t slot,
                                const nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch,
                                uint8_t is_ul)
{
  for (int i = 0; i < pdcch->numDlDci; i++) {
    const nfapi_nr_dl_dci_pdu_t *dci = &pdcch->dci_pdu[i];

    macemu_dl_dci_t msg = {0};
    msg.hdr.msg_type = MACEMU_MSG_DL_DCI;
    msg.hdr.frame = frame;
    msg.hdr.slot = slot;
    msg.hdr.payload_len = sizeof(msg) - sizeof(msg.hdr);

    msg.rnti = dci->RNTI;
    msg.payload_size_bits = dci->PayloadSizeBits;
    memcpy(msg.payload, dci->Payload, sizeof(msg.payload));
    msg.n_CCE = dci->CceIndex;
    msg.N_CCE = dci->AggregationLevel;
    msg.coreset_type = pdcch->CoreSetType;
    /* CORESET0 (CoreSetType==0, configured by PBCH/SIB1) is always common;
     * CORESET configured via RRC (CoreSetType==1) is ue-specific */
    msg.ss_type = (pdcch->CoreSetType == NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG)
                      ? NR_SearchSpace__searchSpaceType_PR_ue_Specific
                      : NR_SearchSpace__searchSpaceType_PR_common;
    /* cset_start: BWPStart + offset from FreqDomainResource bitmap */
    int n_rb_coreset, cset_start_offset;
    get_coreset_rballoc(pdcch->FreqDomainResource, &n_rb_coreset, &cset_start_offset);
    msg.cset_start = pdcch->BWPStart + cset_start_offset;
    msg.is_ul = is_ul;
    /* DCI format: CORESET from RRC (CoreSetType=1) uses format 0_1/1_1,
     * CORESET0 from MIB (CoreSetType=0) uses format 0_0/1_0 */
    msg.dci_format = (pdcch->CoreSetType == NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG)
                         ? NFAPI_NR_FORMAT_0_1_AND_1_1
                         : NFAPI_NR_FORMAT_0_0_AND_1_0;

    /* Route by RNTI:
     * - SI-RNTI (0xFFFF), P-RNTI (0xFFFE): always broadcast
     * - Known RNTI (in rnti_map): send to mapped UE
     * - Unknown RNTI in CORESET0 (common SS): broadcast (could be RA-RNTI)
     * - Unknown RNTI in UE-specific CORESET: drop (stale UE context) */
    int ue_id = rnti_to_ue_id(dci->RNTI);
    if (dci->RNTI == 0xFFFF || dci->RNTI == 0xFFFE) {
      msg.hdr.ue_id = MACEMU_UE_ID_BROADCAST;
      send_to_ue(MACEMU_UE_ID_BROADCAST, &msg, sizeof(msg));
    } else if (ue_id >= 0) {
      msg.hdr.ue_id = ue_id;
      send_to_ue(ue_id, &msg, sizeof(msg));
    } else if (pdcch->CoreSetType != NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG) {
      /* CORESET0 (common): could be RA-RNTI or TC-RNTI → broadcast */
      msg.hdr.ue_id = MACEMU_UE_ID_BROADCAST;
      send_to_ue(MACEMU_UE_ID_BROADCAST, &msg, sizeof(msg));
    } else {
    }
  }
}

static void macemu_gnb_send_pdsch(frame_t frame, slot_t slot,
                                  const nfapi_nr_dl_tti_pdsch_pdu_rel15_t *pdsch,
                                  const nfapi_nr_tx_data_request_t *tx_req)
{
  /* Find matching TX_req PDU by pduIndex */
  const nfapi_nr_pdu_t *tx_pdu = NULL;
  for (int j = 0; j < tx_req->Number_of_PDUs; j++) {
    if (tx_req->pdu_list[j].PDU_index == pdsch->pduIndex) {
      tx_pdu = &tx_req->pdu_list[j];
      break;
    }
  }
  if (!tx_pdu || tx_pdu->num_TLV == 0) {
    LOG_D(MAC, "[MACEMU] No TX data for PDSCH pduIndex %d\n", pdsch->pduIndex);
    return;
  }

  uint32_t tb_size = tx_pdu->TLVs[0].length;
  const uint8_t *tb_data = (const uint8_t *)tx_pdu->TLVs[0].value.direct;

  /* Build message with inline data */
  uint8_t buf[MACEMU_MAX_MSG_SIZE];
  macemu_dl_data_t *msg = (macemu_dl_data_t *)buf;
  memset(msg, 0, sizeof(*msg));
  msg->hdr.msg_type = MACEMU_MSG_DL_DATA;
  msg->hdr.frame = frame;
  msg->hdr.slot = slot;
  msg->rnti = pdsch->rnti;
  msg->pdu_index = pdsch->pduIndex;
  msg->tb_size = tb_size;
  msg->mcs = pdsch->mcsIndex[0];
  msg->mcs_table = pdsch->mcsTable[0];
  msg->rb_start = pdsch->rbStart;
  msg->rb_size = pdsch->rbSize;

  size_t total = sizeof(*msg) + tb_size;
  if (total > MACEMU_MAX_MSG_SIZE) {
    LOG_E(MAC, "[MACEMU] PDSCH PDU too large: %zu > %d\n", total, MACEMU_MAX_MSG_SIZE);
    return;
  }
  memcpy(msg->data, tb_data, tb_size);
  msg->hdr.payload_len = total - sizeof(msg->hdr);

  /* Route by RNTI: known UEs go direct, SI-RNTI broadcasts.
   * Unknown RNTI is almost always an RA-RNTI carrying a Msg2 RAR — try to
   * parse the RAPID out of the MAC PDU and unicast to the originating UE.
   * This prevents other UEs at the same RO from decoding someone else's
   * RAR and failing contention resolution on the mismatch. */
  int ue_id = rnti_to_ue_id(pdsch->rnti);
  if (pdsch->rnti == 0xFFFF /* SI-RNTI */) {
    msg->hdr.ue_id = MACEMU_UE_ID_BROADCAST;
    send_to_ue(MACEMU_UE_ID_BROADCAST, buf, total);
  } else if (ue_id >= 0) {
    msg->hdr.ue_id = ue_id;
    send_to_ue(ue_id, buf, total);
  } else {
    int rapid = parse_rar_rapid(tb_data, tb_size);
    int rar_ue = rapid >= 0 ? prach_origin_lookup_ue((uint8_t)rapid) : -1;
    if (rar_ue >= 0 && rar_ue < MACEMU_MAX_UES) {
      msg->hdr.ue_id = (uint8_t)rar_ue;
      send_to_ue((uint8_t)rar_ue, buf, total);
      LOG_D(MAC, "[MACEMU] RAR PDSCH rnti=0x%04x RAPID=%d → unicast ue=%d\n",
            pdsch->rnti, rapid, rar_ue);
    } else {
      /* No matching PRACH origin (or no RAPID parsed) — fall back to broadcast
       * so we don't black-hole legitimate traffic during edge cases. */
      msg->hdr.ue_id = MACEMU_UE_ID_BROADCAST;
      send_to_ue(MACEMU_UE_ID_BROADCAST, buf, total);
      LOG_D(MAC, "[MACEMU] RAR PDSCH rnti=0x%04x RAPID=%d no origin match → broadcast\n",
            pdsch->rnti, rapid);
    }
  }
}

/* ---- SRS support ---- */

/* Per-UE SRS state: config + pre-computed channel matrix.
 * When gNB schedules SRS, it immediately generates the channel matrix
 * and caches it here.  The UE only sends a lightweight ack; on receipt
 * the gNB delivers the cached matrix to handle_nr_srs_measurements(). */
static struct {
  bool valid;
  uint16_t rnti;
  uint16_t num_gnb_antenna_elements;
  uint16_t srs_bandwidth_size;
  uint16_t prg_size;
  uint8_t  iq_representation;
  uint8_t  srs_usage;
  uint8_t  report_type;
  uint8_t  num_ue_srs_ports;
  /* Pre-computed NFAPI report TLV (packed by pack_nr_srs_normalized_channel_iq_matrix) */
  nfapi_srs_report_tlv_t cached_report_tlv;
} gnb_srs_config[MACEMU_MAX_UES];

static void macemu_gnb_send_srs_config(frame_t frame, slot_t slot,
                                       const nfapi_nr_srs_pdu_t *srs)
{
  int ue_id = rnti_to_ue_id(srs->rnti);
  if (ue_id < 0) {
    LOG_D(MAC, "[MACEMU] SRS config: no UE for RNTI 0x%04x, skipping\n", srs->rnti);
    return;
  }

  /* gNB UL antenna count = pusch_AntennaPorts. OAI's SRS scheduler sets
   * srs_parameters_v4.num_ul_spatial_streams_ports = radio_config.pusch_AntennaPorts
   * (see gNB_scheduler_srs.c:467), which is the same value PHY's
   * fill_srs_channel_matrix() uses (phy_procedures_nr_gNB.c:562). Use that
   * directly so the matrix we hand to nr_srs_ri_computation has the same
   * layout PHY would produce. Phase-1 cap: ng ≤ 2 — TPMI codebooks and BLER
   * curves are calibrated for 1- or 2-port UL only. */
  uint16_t ng = srs->srs_parameters_v4.num_ul_spatial_streams_ports;
  if (ng == 0) ng = (uint16_t)macemu_chan.nb_antennas_rx; /* defensive */
  AssertFatal(ng >= 1 && ng <= 2,
              "[MACEMU] gNB UL antenna count ng=%u out of supported range [1,2]; "
              "set pusch_AntennaPorts to 1 or 2 in gNB config\n", ng);

  macemu_dl_srs_config_t msg = {0};
  msg.hdr.msg_type = MACEMU_MSG_DL_SRS_CONFIG;
  msg.hdr.ue_id = ue_id;
  msg.hdr.frame = frame;
  msg.hdr.slot = slot;
  msg.hdr.payload_len = sizeof(msg) - sizeof(msg.hdr);
  msg.rnti = srs->rnti;
  msg.num_gnb_antenna_elements = ng;
  msg.srs_bandwidth_size = srs->srs_parameters_v4.srs_bandwidth_size;
  msg.prg_size = srs->srs_parameters_v4.prg_size;
  msg.iq_representation = srs->srs_parameters_v4.iq_representation;
  /* usage is a bitmask: bit 0=beamMgmt, bit 1=codebook, etc.
   * Convert to single usage index for the wire format. */
  uint32_t usage_bm = srs->srs_parameters_v4.usage;
  if (usage_bm & (1 << NR_SRS_ResourceSet__usage_codebook))
    msg.srs_usage = NR_SRS_ResourceSet__usage_codebook;
  else if (usage_bm & (1 << NR_SRS_ResourceSet__usage_beamManagement))
    msg.srs_usage = NR_SRS_ResourceSet__usage_beamManagement;
  else
    msg.srs_usage = NR_SRS_ResourceSet__usage_codebook; /* default */
  msg.report_type = srs->srs_parameters_v4.report_type[0];
  msg.num_ue_srs_ports = srs->srs_parameters_v4.num_total_ue_antennas;
  msg.comb_size = srs->comb_size;

  /* Compute absolute starting RB of SRS bandwidth.
   * Must match OAI PHY's actual mapping (generate_srs_nr / fill_srs_channel_matrix)
   * so that macemu's PRG indexing aligns with the MAC/scheduler interpretation.
   *
   * OAI PHY (fill_srs_parameters in phy_procedures_nr_gNB.c) maps:
   *   n_shift := frequency_position  (0..67)   → k_0_bar = n_shift * 12
   *   n_RRC   := frequency_shift     (0..268)  → n_b = (4*n_RRC/m_b) % N_b
   *
   * NB: this is SWAPPED vs 3GPP TS 38.211 Sec 6.4.1.4.3 which defines
   *   n_shift = freqDomainShift (0..268) and n_RRC = freqDomainPosition (0..67).
   * We follow OAI's convention to stay consistent with the running stack. */
  {
    uint8_t C_SRS = srs->config_index;
    uint8_t B_SRS = srs->bandwidth_index;
    uint16_t m_SRS_b = get_m_srs(C_SRS, B_SRS);
    uint16_t sum_n_b = 0;
    for (int b = 0; b <= B_SRS; b++) {
      uint16_t m_b = get_m_srs(C_SRS, b);
      uint16_t N_b = get_N_b_srs(C_SRS, b);
      if (N_b > 1)
        sum_n_b += (4 * srs->frequency_shift / m_b) % N_b;
    }
    msg.srs_start_rb = srs->bwp_start + srs->frequency_position + m_SRS_b * sum_n_b;
  }

  /* Store config and pre-compute channel matrix.
   * The matrix is generated now (before UE even receives the config)
   * and cached until the UE's SRS ack arrives. */
  if (ue_id < MACEMU_MAX_UES) {
    gnb_srs_config[ue_id].valid = true;
    gnb_srs_config[ue_id].rnti = srs->rnti;
    gnb_srs_config[ue_id].num_gnb_antenna_elements = ng;
    gnb_srs_config[ue_id].srs_bandwidth_size = msg.srs_bandwidth_size;
    gnb_srs_config[ue_id].prg_size = msg.prg_size;
    gnb_srs_config[ue_id].iq_representation = msg.iq_representation;
    gnb_srs_config[ue_id].srs_usage = msg.srs_usage;
    gnb_srs_config[ue_id].report_type = msg.report_type;
    gnb_srs_config[ue_id].num_ue_srs_ports = msg.num_ue_srs_ports;

    /* Pre-compute: generate channel in c16_t, pack into NFAPI report TLV.
     * srs_bandwidth_size is the total number of RBs (not PRGs).
     * PHY divides by prg_size to get the actual number of PRGs
     * (see phy_procedures_nr_gNB.c:568). */
    uint16_t nu = msg.num_ue_srs_ports;
    uint16_t np_cfg = msg.srs_bandwidth_size / msg.prg_size;
    uint32_t matrix_entries = (uint32_t)np_cfg * nu * ng;

    c16_t tmp_matrix[matrix_entries];
    double time_s = gnb_monotonic_slots * gnb_slot_duration_s;
    macemu_channel_generate_srs(tmp_matrix, ng, nu, np_cfg, msg.prg_size,
                                ue_id, time_s, msg.srs_start_rb, msg.comb_size);

    nfapi_nr_srs_normalized_channel_iq_matrix_t iq_matrix;
    memset(&iq_matrix, 0, sizeof(iq_matrix));
    iq_matrix.normalized_iq_representation = msg.iq_representation;
    iq_matrix.num_gnb_antenna_elements = ng;
    iq_matrix.num_ue_srs_ports = nu;
    iq_matrix.prg_size = msg.prg_size;
    iq_matrix.num_prgs = np_cfg;

    /* Convert c16_t to wire format (c8_t or c16_t) */
    if (msg.iq_representation == 0) {
      struct { int8_t r; int8_t i; } __attribute__((packed)) *out =
          (void *)iq_matrix.channel_matrix;
      for (uint32_t k = 0; k < matrix_entries; k++) {
        out[k].r = (int8_t)(tmp_matrix[k].r >> 8);
        out[k].i = (int8_t)(tmp_matrix[k].i >> 8);
      }
    } else {
      memcpy(iq_matrix.channel_matrix, tmp_matrix, matrix_entries * sizeof(c16_t));
    }

    nfapi_srs_report_tlv_t *cached = &gnb_srs_config[ue_id].cached_report_tlv;
    cached->tag = 0;
    cached->length = pack_nr_srs_normalized_channel_iq_matrix(
        &iq_matrix, cached->value, sizeof(cached->value));
  }

  send_to_ue(ue_id, &msg, sizeof(msg));
  LOG_D(MAC, "[MACEMU] Sent SRS config to UE %d RNTI 0x%04x: Ng=%d Nu=%d prgs=%d usage=%d in %d.%d\n",
        ue_id, srs->rnti, ng, msg.num_ue_srs_ports, msg.srs_bandwidth_size,
        msg.srs_usage, frame, slot);
}

static void macemu_gnb_handle_srs(NR_IF_Module_t *if_inst,
                                  const uint8_t *buf, int len)
{
  const macemu_ul_srs_t *msg = (const macemu_ul_srs_t *)buf;
  uint8_t ue_id = msg->hdr.ue_id;

  /* Look up pre-computed SRS data for this UE */
  if (ue_id >= MACEMU_MAX_UES || !gnb_srs_config[ue_id].valid) {
    LOG_W(MAC, "[MACEMU] SRS ack from UE %d but no config stored, skipping\n", ue_id);
    return;
  }

  frame_t srs_frame = gnb_current_frame;
  slot_t srs_slot = msg->hdr.slot;

  NR_UL_IND_t ul_ind = {0};
  ul_ind.module_id = 0;
  ul_ind.CC_id = 0;
  ul_ind.frame = srs_frame;
  ul_ind.slot = srs_slot;

  ul_ind.srs_ind.sfn = srs_frame;
  ul_ind.srs_ind.slot = srs_slot;
  ul_ind.srs_ind.number_of_pdus = 1;
  ul_ind.srs_ind.pdu_list = ul_ind.srs_pdu_list;

  nfapi_nr_srs_indication_pdu_t *srs_pdu = &ul_ind.srs_pdu_list[0];
  memset(srs_pdu, 0, sizeof(*srs_pdu));
  srs_pdu->handle = 0;
  srs_pdu->rnti = msg->rnti;
  srs_pdu->timing_advance_offset = msg->timing_advance;
  srs_pdu->timing_advance_offset_nsec = 0;
  srs_pdu->srs_usage = gnb_srs_config[ue_id].srs_usage;
  srs_pdu->report_type = gnb_srs_config[ue_id].report_type;

  /* Use the pre-computed report TLV (generated when SRS was scheduled) */
  memcpy(&srs_pdu->report_tlv, &gnb_srs_config[ue_id].cached_report_tlv,
         sizeof(nfapi_srs_report_tlv_t));

  if_inst->NR_UL_indication(&ul_ind);

  LOG_D(MAC, "[MACEMU] SRS indication: rnti=0x%04x in %d.%d (pre-computed)\n",
        msg->rnti, srs_frame, srs_slot);
}

/* ---- CQI worker thread ----
 *
 * CSI-RS for all UEs fires on the same slot (per-BWP shared offset), which would
 * spike the slot thread by ~N × 25 µs at every CSI-RS event if computed inline.
 * Offload to a dedicated worker pinned to a different CPU at SCHED_OTHER so the
 * SCHED_FIFO 99 slot thread is never preempted.  Slot thread just enqueues
 * (ue_id, time_s, deadline_slot); worker dequeues in FIFO order (we push UEs
 * pre-sorted by deadline ascending), computes CQI/RSRP via macemu_channel, and
 * unicasts MEAS_IND via its own TX socket.
 *
 * Missed deadlines (worker can't ship MEAS_IND before the UE's CSI report
 * instance fires) are counted but not fatal — the UE just reports the previous
 * period's CQI on that instance, identical to the real-PHY Z' behavior.  We
 * AssertFatal only on systemic failure (>50% miss rate or queue overflow). */

typedef struct {
  uint8_t  ue_id;
  uint16_t rnti;
  double   time_s;            /* Jakes time snapshot at CSI-RS slot */
  uint16_t frame;
  uint8_t  slot;
  uint8_t  cqi_table;
  int      deadline_abs_slot; /* absolute slot when this UE's CSI report fires */
} cqi_work_t;

#define CQI_DEADLINE_GUARD_SLOTS 2  /* compute + UDP + UE-side inject ≈ 0.3 slot, round up */

static notifiedFIFO_t cqi_work_fifo;
static pthread_t      cqi_worker_thread;
static int            worker_tx_sock = -1;
static bool           cqi_worker_running = false;
static int            cqi_slots_per_frame = 20; /* default μ=1; refreshed at init */

static _Atomic int      cqi_work_queue_depth = 0;
static _Atomic uint64_t cqi_work_done = 0;
static _Atomic uint64_t cqi_work_late = 0;
static _Atomic uint64_t cqi_work_lateness_sum_slots = 0;
static _Atomic int      cqi_work_max_lateness_slots = 0;

static void *macemu_cqi_worker_fn(void *arg)
{
  (void)arg;
  pthread_setname_np(pthread_self(), "macemu_cqi");

  /* Pin to a CPU different from the slot thread's. Defaults to first CPU
   * in our process-wide allowed set (slot thread excludes itself from this set
   * during its own pinning, so we'll naturally land on a non-slot CPU). */
  const char *env_cpu = getenv("MACEMU_CQI_WORKER_CPU");
  cpu_set_t cs;
  CPU_ZERO(&cs);
  if (env_cpu) {
    CPU_SET(atoi(env_cpu), &cs);
  } else {
    cpu_set_t allowed;
    CPU_ZERO(&allowed);
    sched_getaffinity(0, sizeof(allowed), &allowed);
    int pin = -1;
    for (int c = 0; c < CPU_SETSIZE; c++) {
      if (CPU_ISSET(c, &allowed)) { pin = c; break; }
    }
    if (pin >= 0) CPU_SET(pin, &cs);
  }
  if (CPU_COUNT(&cs) > 0) {
    if (pthread_setaffinity_np(pthread_self(), sizeof(cs), &cs) == 0) {
      int pin = -1;
      for (int c = 0; c < CPU_SETSIZE; c++) if (CPU_ISSET(c, &cs)) { pin = c; break; }
      LOG_I(MAC, "[MACEMU] CQI worker pinned to CPU %d\n", pin);
    }
  }
  /* SCHED_OTHER + nice 5: cannot preempt the SCHED_FIFO 99 slot thread. */
  if (setpriority(PRIO_PROCESS, 0, 5) != 0)
    LOG_W(MAC, "[MACEMU] CQI worker: setpriority(nice 5) failed (errno %d)\n", errno);

  while (true) {
    notifiedFIFO_elt_t *elt = pullNotifiedFIFO(&cqi_work_fifo);
    if (!elt) break; /* abortNotifiedFIFO returns NULL — clean exit */
    cqi_work_t *w = (cqi_work_t *)NotifiedFifoData(elt);
    atomic_fetch_sub(&cqi_work_queue_depth, 1);

    /* Cross-thread read of gnb_current_{frame,slot}. Staleness bounded to one
     * slot (~500 µs), acceptable for a deadline-miss heuristic. */
    int now_abs = (int)gnb_current_frame * cqi_slots_per_frame + (int)gnb_current_slot;
    int lateness = now_abs - (w->deadline_abs_slot - CQI_DEADLINE_GUARD_SLOTS);
    if (lateness > 0) {
      atomic_fetch_add(&cqi_work_late, 1);
      atomic_fetch_add(&cqi_work_lateness_sum_slots, (uint64_t)lateness);
      int prev_max = atomic_load(&cqi_work_max_lateness_slots);
      while (lateness > prev_max
             && !atomic_compare_exchange_weak(&cqi_work_max_lateness_slots,
                                              &prev_max, lateness)) {}
    }

    int16_t rsrp = macemu_channel_compute_dl_rsrp_dbm(w->ue_id);

    /* Wideband CSI (HH^H eigenvalues + capacity-based RI + per-rank CQI).
     * Computed here on the worker so the slot thread sees no CSI cost.
     * For CDL UEs csi.cqi is the right thing to send; for non-CDL UEs it
     * returns 0 and we fall back to the legacy scalar-Jakes CQI path. */
    macemu_csi_t csi;
    macemu_channel_compute_wb_csi(w->ue_id, w->time_s, &csi);
    macemu_channel_csi_dist_accumulate(&csi);

    /* CDL UE: use the per-rank CQI from wb_csi. Otherwise fall back to
     * the legacy scalar-Jakes per-SC EESM path (which is correct for
     * TDL UEs whose ue_faders are properly initialized). */
    uint8_t cqi = csi.cqi;
    if (cqi == 0)
      cqi = macemu_channel_compute_dl_cqi_table1(w->ue_id, w->time_s);

    macemu_dl_meas_ind_t msg = {0};
    msg.hdr.msg_type = MACEMU_MSG_DL_MEAS_IND;
    msg.hdr.ue_id = w->ue_id;
    msg.hdr.frame = w->frame;
    msg.hdr.slot = w->slot;
    msg.hdr.payload_len = sizeof(msg) - sizeof(msg.hdr);
    msg.cqi = cqi;
    /* NFAPI RI: 0-based (0 = rank-1, 1 = rank-2). csi.ri is 1-based from
     * macemu_channel_compute_wb_csi; if csi.cqi==0 (non-CDL / no wb_csi)
     * we fall back to rank-1 + identity PMI to match legacy behavior. */
    msg.ri      = (csi.cqi > 0 && csi.ri >= 1) ? (uint8_t)(csi.ri - 1) : 0;
    msg.pmi_x1  = (csi.cqi > 0) ? csi.pmi_x1 : 0;
    msg.pmi_x2  = (csi.cqi > 0) ? csi.pmi_x2 : 0;
    msg.rsrp_dBm = rsrp;
    msg.cqi_table = w->cqi_table;
    macemu_udp_send(worker_tx_sock, &ue_addrs[w->ue_id], &msg, sizeof(msg));

    atomic_fetch_add(&cqi_work_done, 1);
    LOG_D(MAC, "[MACEMU] CQI worker: ue=%u rnti=0x%04x cqi=%u rsrp=%d dBm late=%d slots @ %d.%d\n",
          w->ue_id, w->rnti, cqi, rsrp, lateness > 0 ? lateness : 0, w->frame, w->slot);
    delNotifiedFIFO_elt(elt);
  }
  LOG_I(MAC, "[MACEMU] CQI worker thread exiting\n");
  return NULL;
}

static void macemu_cqi_worker_init(void)
{
  initNotifiedFIFO(&cqi_work_fifo);
  worker_tx_sock = macemu_udp_socket(0); /* ephemeral, sendto-only */
  AssertFatal(worker_tx_sock >= 0, "[MACEMU] CQI worker: failed to create TX socket\n");
  cqi_slots_per_frame = RC.nrmac[0]->frame_structure.numb_slots_frame;
  int ret = pthread_create(&cqi_worker_thread, NULL, macemu_cqi_worker_fn, NULL);
  AssertFatal(ret == 0, "[MACEMU] CQI worker: pthread_create failed (%d)\n", ret);
  cqi_worker_running = true;
  LOG_I(MAC, "[MACEMU] CQI worker started (SCHED_OTHER nice 5, slots_per_frame=%d)\n",
        cqi_slots_per_frame);
}

static void macemu_cqi_worker_stop(void)
{
  if (!cqi_worker_running) return;
  abortNotifiedFIFO(&cqi_work_fifo);
  pthread_join(cqi_worker_thread, NULL);
  if (worker_tx_sock >= 0) {
    close(worker_tx_sock);
    worker_tx_sock = -1;
  }
  cqi_worker_running = false;
}

/* ---- CSI-RS interception → synthesized DL MEAS_IND ----
 *
 * The gNB MAC schedules CSI-RS via FAPI like normal (DL_TTI PDU type 2,
 * gated by do_CSIRS: 1).  Since macemu has no PHY, we'd otherwise drop the
 * PDU on the floor.  Instead we intercept it here: when the slot's DL_req
 * carries at least one CSI-RS PDU, every connected UE in that BWP gets a
 * synthesized FAPI MEAS_IND with CQI + RSRP computed from the per-UE
 * channel model.  The UE-side macemu stub injects this via dl_indication,
 * which feeds the existing OAI nr_ue_process_l1_measurements path —
 * populating mac->csirs_measurements.cqi just like a real PHY would.
 *
 * The gNB MAC's nr_csirs_scheduling() sets a per-BWP bitmap so only one
 * CSI-RS PDU is emitted per slot per BWP regardless of UE count; that
 * matches our broadcast-to-all-UEs-in-BWP behavior here.  macemu uses a
 * single BWP, so "all UEs in BWP" = all connected UEs.
 *
 * Table 1 only — AssertFatal if any UE's CSI report config asks for
 * table2/3/4.  No PMI/RI computed (single-port BWP → ri = 0). */
static void macemu_gnb_send_csi_rs(frame_t frame, slot_t slot,
                                   const nfapi_nr_dl_tti_csi_rs_pdu_rel15_t *csi)
{
  (void)csi; /* PDU itself carries no UE/RNTI; we fan out to all connected UEs */

  gNB_MAC_INST *mac_inst = RC.nrmac[0];
  if (!mac_inst)
    return;

  /* Build per-UE work items pre-sorted by deadline (earliest report first).
   * Slot thread does only the cheap setup; worker does the actual EESM. */
  cqi_work_t items[MACEMU_MAX_UES];
  int n_items = 0;

  const int csirs_abs_slot = (int)frame * cqi_slots_per_frame + (int)slot;
  const double time_s = gnb_monotonic_slots * gnb_slot_duration_s;

  UE_iterator(mac_inst->UE_info.connected_ue_list, UE) {
    if (!UE->sc_info.csi_MeasConfig
        || !UE->sc_info.csi_MeasConfig->csi_ReportConfigToAddModList)
      continue;

    int ue_id = rnti_to_ue_id(UE->rnti);
    if (ue_id < 0)
      continue; /* RNTI not yet mapped — UE still in RA */
    if (n_items >= MACEMU_MAX_UES)
      break;

    /* Find earliest CQI-bearing periodic report config (skip RSRP-only).
     * The earliest deadline among this UE's report configs determines when
     * we need the CQI available in mac->csirs_measurements.cqi. */
    int earliest_deadline = INT32_MAX;
    bool has_cqi_report = false;
    NR_CSI_MeasConfig_t *cmc = UE->sc_info.csi_MeasConfig;
    for (int r = 0; r < cmc->csi_ReportConfigToAddModList->list.count; r++) {
      NR_CSI_ReportConfig_t *crep = cmc->csi_ReportConfigToAddModList->list.array[r];
      /* Enforce Table 1 — assert covers both null (default = table1) and explicit. */
      long table = crep->cqi_Table ? *crep->cqi_Table
                                   : NR_CSI_ReportConfig__cqi_Table_table1;
      AssertFatal(table == NR_CSI_ReportConfig__cqi_Table_table1,
                  "[MACEMU] UE rnti=0x%04x CSI-ReportConfig %d requests cqi_Table=%ld; "
                  "macemu synthesizes Table 1 only\n",
                  UE->rnti, r, table);

      /* Only CQI-bearing report types matter for our fresh-CQI roundtrip. */
      const int rq = crep->reportQuantity.present;
      if (rq != NR_CSI_ReportConfig__reportQuantity_PR_cri_RI_PMI_CQI
          && rq != NR_CSI_ReportConfig__reportQuantity_PR_cri_RI_LI_PMI_CQI
          && rq != NR_CSI_ReportConfig__reportQuantity_PR_cri_RI_CQI
          && rq != NR_CSI_ReportConfig__reportQuantity_PR_cri_RI_i1_CQI)
        continue;

      if (crep->reportConfigType.present != NR_CSI_ReportConfig__reportConfigType_PR_periodic)
        continue;

      int period, offset;
      csi_period_offset(crep, NULL, &period, &offset);
      if (period <= 0) continue;
      /* Next absolute slot at which UE-r's report fires. */
      int phase = ((offset - (csirs_abs_slot % period)) % period + period) % period;
      int deadline = csirs_abs_slot + (phase == 0 ? period : phase);
      if (deadline < earliest_deadline) earliest_deadline = deadline;
      has_cqi_report = true;
    }
    if (!has_cqi_report) continue; /* RSRP-only UE — nothing to compute */

    items[n_items++] = (cqi_work_t){
      .ue_id = (uint8_t)ue_id,
      .rnti = UE->rnti,
      .time_s = time_s,
      .frame = frame,
      .slot = slot,
      .cqi_table = (uint8_t)NR_CSI_ReportConfig__cqi_Table_table1,
      .deadline_abs_slot = earliest_deadline,
    };
  }

  /* Insertion-sort by deadline ascending — N is small (≤ MACEMU_MAX_UES), and
   * notifiedFIFO is FIFO, so pre-sorting at enqueue gives deadline-ordered pops. */
  for (int i = 1; i < n_items; i++) {
    cqi_work_t v = items[i];
    int j = i - 1;
    while (j >= 0 && items[j].deadline_abs_slot > v.deadline_abs_slot) {
      items[j+1] = items[j];
      j--;
    }
    items[j+1] = v;
  }

  /* Enqueue. Slot thread leaves with O(N) cheap work; worker does the heavy lifting. */
  for (int i = 0; i < n_items; i++) {
    notifiedFIFO_elt_t *elt =
        newNotifiedFIFO_elt(sizeof(cqi_work_t), items[i].ue_id, NULL, NULL);
    memcpy(NotifiedFifoData(elt), &items[i], sizeof(cqi_work_t));
    pushNotifiedFIFO(&cqi_work_fifo, elt);
    int depth = atomic_fetch_add(&cqi_work_queue_depth, 1) + 1;
    AssertFatal(depth < 4 * MACEMU_MAX_UES,
                "[MACEMU] CQI worker wedged: queue depth %d exceeds %d\n",
                depth, 4 * MACEMU_MAX_UES);
  }
}

/* ---- DL/UL message sending ---- */

static int total_pdsch_sent = 0;
static int total_ul_dci_sent = 0;

static void macemu_gnb_note_pucch(uint16_t sfn, uint16_t sl, const nfapi_nr_pucch_pdu_t *p);

static void macemu_gnb_send_dl(frame_t frame, slot_t slot, NR_Sched_Rsp_t *rsp)
{
  const nfapi_nr_dl_tti_request_body_t *dl = &rsp->DL_req.dl_tti_request_body;

  for (int i = 0; i < dl->nPDUs; i++) {
    if (dl->dl_tti_pdu_list[i].PDUType == NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE)
      total_pdsch_sent++;
  }
  for (int i = 0; i < dl->nPDUs; i++) {
    const nfapi_nr_dl_tti_request_pdu_t *pdu = &dl->dl_tti_pdu_list[i];
    switch (pdu->PDUType) {
      case NFAPI_NR_DL_TTI_SSB_PDU_TYPE:
        macemu_gnb_send_ssb(frame, slot, &pdu->ssb_pdu.ssb_pdu_rel15);
        break;
      case NFAPI_NR_DL_TTI_PDCCH_PDU_TYPE:
        macemu_gnb_send_dci(frame, slot, &pdu->pdcch_pdu.pdcch_pdu_rel15, 0);
        break;
      case NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE:
        macemu_gnb_send_pdsch(frame, slot, &pdu->pdsch_pdu.pdsch_pdu_rel15, &rsp->TX_req);
        break;
      case NFAPI_NR_DL_TTI_CSI_RS_PDU_TYPE:
        macemu_gnb_send_csi_rs(frame, slot, &pdu->csi_rs_pdu.csi_rs_pdu_rel15);
        break;
      default:
        break;
    }
  }

  /* UL DCI (PDCCH carrying UL grants) */
  for (int i = 0; i < rsp->UL_dci_req.numPdus; i++) {
    macemu_gnb_send_dci(frame, slot,
                        &rsp->UL_dci_req.ul_dci_pdu_list[i].pdcch_pdu.pdcch_pdu_rel15, 1);
    total_ul_dci_sent++;
  }

  /* Forward SRS scheduling info to UEs (from UL_tti_req); note expected
   * PUCCH content so the UCI receiver can decode raw UCI like a real PHY. */
  for (int i = 0; i < rsp->UL_tti_req.n_pdus; i++) {
    if (rsp->UL_tti_req.pdus_list[i].pdu_type == NFAPI_NR_UL_CONFIG_SRS_PDU_TYPE) {
      macemu_gnb_send_srs_config(frame, slot, &rsp->UL_tti_req.pdus_list[i].srs_pdu);
    } else if (rsp->UL_tti_req.pdus_list[i].pdu_type == NFAPI_NR_UL_CONFIG_PUCCH_PDU_TYPE) {
      macemu_gnb_note_pucch(rsp->UL_tti_req.SFN, rsp->UL_tti_req.Slot,
                            &rsp->UL_tti_req.pdus_list[i].pucch_pdu);
    }
  }
}

/* ---- UL path: receive from UEs and deliver to MAC ---- */

static void macemu_gnb_handle_prach(NR_IF_Module_t *if_inst,
                                    const macemu_ul_prach_t *msg)
{
  /* Remember which UE sent which preamble so we can route the upcoming
   * RAR PDSCH back to that UE only (parse_rar_rapid lookup in send_pdsch). */
  prach_origin_add(msg->preamble_index, msg->hdr.frame, msg->hdr.slot, msg->hdr.ue_id);

  NR_UL_IND_t ul_ind = {0};
  ul_ind.module_id = 0;
  ul_ind.CC_id = 0;
  ul_ind.frame = msg->hdr.frame;
  ul_ind.slot = msg->hdr.slot;

  nfapi_nr_prach_indication_pdu_t prach_pdu = {0};
  prach_pdu.symbol_index = msg->start_symbol;
  prach_pdu.freq_index = msg->freq_index;
  prach_pdu.num_preamble = 1;
  prach_pdu.preamble_list[0].preamble_index = msg->preamble_index;
  prach_pdu.preamble_list[0].timing_advance = msg->timing_advance;
  prach_pdu.preamble_list[0].preamble_pwr = msg->preamble_power;

  ul_ind.rach_ind.number_of_pdus = 1;
  ul_ind.rach_ind.sfn = msg->hdr.frame;
  ul_ind.rach_ind.slot = msg->hdr.slot;
  ul_ind.prach_pdu_indication_list[0] = prach_pdu;
  ul_ind.rach_ind.pdu_list = ul_ind.prach_pdu_indication_list;

  /* Map this UE ID to whatever RNTI gets assigned during RA */
  if_inst->NR_UL_indication(&ul_ind);
}

/* ---- Ordered UL feedback delivery -----------------------------------------
 *
 * The MAC's handle_nr_ul_harq() expects the real-PHY contract: exactly one
 * CRC indication per scheduled PUSCH, delivered in scheduling order (head of
 * feedback_ul_harq first).  macemu's UL arrives as UDP datagrams that can be
 * late or lost, so arrivals are STASHED per (UE, HARQ pid) and a per-slot
 * pump delivers them strictly head-of-queue:
 *   - head's PUSCH arrived   -> deliver it through the normal path;
 *   - head overdue (wall-clock deadline) -> deliver a synthetic CRC failure,
 *     so the stock HARQ machinery retransmits (the UE still holds the TB —
 *     unlike dropping the PID, the data is recovered on the next round);
 *   - head still within deadline -> wait; later pids stay buffered.
 * This keeps the MAC completely unmodified. */
typedef struct {
  uint8_t *buf; /* malloc'd copy of the datagram; NULL = empty slot */
  int len;
  uint16_t rnti;
} macemu_ul_pending_t;
static macemu_ul_pending_t macemu_ul_pending[MACEMU_MAX_UES][NR_MAX_HARQ_PROCESSES];

static void macemu_gnb_deliver_pusch(NR_IF_Module_t *if_inst,
                                     const uint8_t *buf, int len);

static void macemu_gnb_handle_pusch(NR_IF_Module_t *if_inst,
                                    const uint8_t *buf, int len)
{
  const macemu_ul_data_t *msg = (const macemu_ul_data_t *)buf;

  if (msg->hdr.ue_id >= MACEMU_MAX_UES || msg->harq_id >= NR_MAX_HARQ_PROCESSES) {
    LOG_W(MAC, "[MACEMU] UL data with bad ue_id %d / harq_id %d, dropping\n",
          msg->hdr.ue_id, msg->harq_id);
    return;
  }

  /* Msg3 is the authoritative point at which a fresh random-access attempt
   * claims this emulator UE ID.  Connected PUSCH and SRS from an old context
   * must not restore a route retired by a later attachment. */
  if (msg->rnti != 0 && find_ra_UE(&RC.nrmac[0]->UE_info, msg->rnti))
    rnti_map_add(msg->rnti, msg->hdr.ue_id);

  /* RA traffic (Msg3 on a TC-RNTI not yet in the connected list) does not go
   * through feedback_ul_harq ordering — deliver it straight away. */
  bool connected = false;
  UE_iterator(RC.nrmac[0]->UE_info.connected_ue_list, ue_conn) {
    if (ue_conn->rnti == msg->rnti) { connected = true; break; }
  }
  if (!connected) {
    macemu_gnb_deliver_pusch(if_inst, buf, len);
    return;
  }

  macemu_ul_pending_t *slot = &macemu_ul_pending[msg->hdr.ue_id][msg->harq_id];
  if (slot->buf) {
    /* Should not happen (one PUSCH in flight per pid); keep the newest. */
    LOG_W(MAC, "[MACEMU] UL pending overwrite ue=%d pid=%d\n", msg->hdr.ue_id, msg->harq_id);
    free(slot->buf);
  }
  slot->buf = malloc(len);
  AssertFatal(slot->buf != NULL, "[MACEMU] UL pending malloc(%d) failed\n", len);
  memcpy(slot->buf, buf, len);
  slot->len = len;
  slot->rnti = msg->rnti;
}

static void macemu_gnb_deliver_pusch(NR_IF_Module_t *if_inst,
                                     const uint8_t *buf, int len)
{
  const macemu_ul_data_t *msg = (const macemu_ul_data_t *)buf;

  frame_t pusch_frame = gnb_current_frame;
  slot_t pusch_slot = msg->hdr.slot;

  NR_UL_IND_t ul_ind = {0};
  ul_ind.module_id = 0;
  ul_ind.CC_id = 0;
  ul_ind.frame = pusch_frame;
  ul_ind.slot = pusch_slot;

  /* Channel model: decide if this UL TB has a CRC error.
   * MCS table: look up from UE's UL BWP config if available, else default 0. */
  uint8_t ul_mcs_table = 0;
  gNB_MAC_INST *mac_inst = RC.nrmac[0];
  NR_UE_info_t *ul_ue = NULL;
  UE_iterator(mac_inst->UE_info.connected_ue_list, ue_tmp) {
    if (ue_tmp->rnti == msg->rnti) { ul_ue = ue_tmp; break; }
  }
  if (ul_ue)
    ul_mcs_table = ul_ue->current_UL_BWP.mcs_table;
  /* macemu's UL BLER curves are generated by nr_ulsim with CP-OFDM
   * (transform_precoding disabled — see
   * openair2/MAC_EMULATOR/bler_curves/scripts/generate_bler_curves_ul.py).
   * Refuse to silently apply CP-OFDM curves to a DFT-s-OFDM PUSCH — generate
   * DFT-s-OFDM curves and a per-waveform lookup before re-enabling. */
  AssertFatal(!ul_ue ||
                  ul_ue->current_UL_BWP.transform_precoding != NR_PUSCH_Config__transformPrecoder_enabled,
              "[MACEMU CHAN] DFT-s-OFDM PUSCH not supported (rnti=%04x); "
              "UL BLER curves are CP-OFDM only\n",
              msg->rnti);
  double ul_time_s = gnb_monotonic_slots * gnb_slot_duration_s;
  uint8_t ul_harq_round = 0;
  uint8_t ul_n_layers = 1;
  uint8_t ul_tpmi = 0;
  if (ul_ue) {
    const NR_UE_ul_harq_t *uharq = &ul_ue->UE_sched_ctrl.ul_harq_processes[msg->harq_id];
    ul_harq_round = uharq->round;
    ul_n_layers = uharq->sched_pusch.nrOfLayers > 0 ? uharq->sched_pusch.nrOfLayers : 1;
    /* TPMI is int (can be -1 = "not set"); clamp to non-negative. */
    ul_tpmi = uharq->sched_pusch.tpmi > 0 ? (uint8_t)uharq->sched_pusch.tpmi : 0;
  }
  if (msg->hdr.ue_id < MACEMU_MAX_UES) {
    macemu_last_ul_txpower_dbm[msg->hdr.ue_id] = msg->tx_power;
    macemu_ul_txpower_seen[msg->hdr.ue_id] = true;
  }
  bool ul_error = macemu_channel_block_error(msg->hdr.ue_id, false,
                                             msg->mcs, ul_mcs_table,
                                             msg->rb_start, msg->rb_size,
                                             ul_time_s, (double)msg->tx_power,
                                             msg->harq_id, ul_harq_round,
                                             0, 0, /* DL fields */
                                             ul_n_layers, ul_tpmi);
  /* UL ACK/NACK tally (synchronous path, not via BLER worker) */
  static _Atomic uint64_t ul_ack_count = 0;
  static _Atomic uint64_t ul_nack_count = 0;
  if (ul_error) atomic_fetch_add(&ul_nack_count, 1);
  else          atomic_fetch_add(&ul_ack_count, 1);
  uint64_t total = atomic_load(&ul_ack_count) + atomic_load(&ul_nack_count);
  if ((total & 0x3FF) == 0) {
    LOG_D(MAC, "[MACEMU UL] sync block_error tally: ACK=%lu NACK=%lu (last: ue=%d mcs=%d nprb=%d nlayers=%d tpmi=%d err=%d)\n",
          (unsigned long)atomic_load(&ul_ack_count),
          (unsigned long)atomic_load(&ul_nack_count),
          msg->hdr.ue_id, msg->mcs, msg->rb_size, ul_n_layers, ul_tpmi, ul_error);
  }

  /* CRC indication — always delivered (drives HARQ state machine) */
  ul_ind.crc_ind.sfn = pusch_frame;
  ul_ind.crc_ind.slot = pusch_slot;
  ul_ind.crc_ind.number_crcs = 1;
  ul_ind.crc_ind.crc_list = ul_ind.crc_pdu_list;
  /* Compute ul_cqi from channel model UL SNR */
  double ul_snr_db = macemu_channel_get_ul_snr_db(msg->hdr.ue_id,
                                                   (double)msg->tx_power, msg->rb_size);
  uint8_t ul_cqi = macemu_snr_to_ul_cqi(ul_snr_db);

  ul_ind.crc_pdu_list[0].rnti = msg->rnti;
  ul_ind.crc_pdu_list[0].harq_id = msg->harq_id;
  ul_ind.crc_pdu_list[0].tb_crc_status = ul_error ? 1 : 0;
  ul_ind.crc_pdu_list[0].num_cb = 0;
  ul_ind.crc_pdu_list[0].ul_cqi = ul_cqi;
  ul_ind.crc_pdu_list[0].timing_advance = 31;
  ul_ind.crc_pdu_list[0].rssi = 800;
  /* RX data indication: ALWAYS deliver one paired rx_pdu alongside the
   * CRC indication — OAI's handle_nr_ulsch (NR_IF_Module.c:145) gates on
   * (rx_ind.number_of_pdus > 0 && crc_ind.number_crcs > 0). Without the
   * paired rx_pdu, NACK indications are silently dropped: HARQ never sees
   * the failure, BLER stats never update, OLLA ramps MCS past the per-
   * layer-SINR cliff for rank-2 → real NACK rate spikes → UE-side RLC
   * max-retx → RLF → segfault. OAI's CRC loop then passes pdu=NULL to
   * nr_rx_sdu when tb_crc_status != 0 (line 175), so the MAC PDU bytes
   * aren't consumed on NACK — they're just used to satisfy the gating
   * pair-check. */
  ul_ind.rx_ind.sfn = pusch_frame;
  ul_ind.rx_ind.slot = pusch_slot;
  ul_ind.rx_ind.number_of_pdus = 1;
  ul_ind.rx_ind.pdu_list = ul_ind.rx_pdu_list;
  ul_ind.rx_pdu_list[0].rnti = msg->rnti;
  ul_ind.rx_pdu_list[0].harq_id = msg->harq_id;
  ul_ind.rx_pdu_list[0].pdu_length = msg->pdu_length;
  ul_ind.rx_pdu_list[0].pdu = (uint8_t *)msg->data;
  ul_ind.rx_pdu_list[0].ul_cqi = ul_cqi;
  ul_ind.rx_pdu_list[0].timing_advance = 31;
  ul_ind.rx_pdu_list[0].rssi = 800;

  if_inst->NR_UL_indication(&ul_ind);
}

/* Handle UCI from UE: deliver SR only.
 *
 * DL HARQ ACK/NACK is handled exclusively by macemu_gnb_ack_dl_harq()
 * (the proactive scanner), which applies the channel model to decide
 * ACK vs NACK. If we also ACKed here (from UCI), we'd race with the
 * proactive scanner and bypass the channel model — always ACKing before
 * the scanner gets a chance to NACK. */
/* ---- Expected-UCI bookkeeping ---------------------------------------------
 * The UL_TTI.req PUCCH PDU carries what the gNB MAC expects on each PUCCH
 * occasion (sr_flag, bit_len_harq, bit_len_csi_part1) — the same information
 * a real PHY uses to detect/decode UCI.  Noted at dispatch, consumed when the
 * UE's raw UCI arrives. */
typedef struct {
  bool     valid;
  uint16_t rnti;
  uint16_t frame;
  uint16_t slot;
  uint8_t  sr_flag;
  uint16_t bit_len_harq;
  uint16_t bit_len_csi_part1;
} macemu_expected_uci_t;
#define MACEMU_EXPECTED_UCI_RING 2048
static macemu_expected_uci_t expected_uci[MACEMU_EXPECTED_UCI_RING];
static unsigned expected_uci_wr;

static void macemu_gnb_note_pucch(uint16_t sfn, uint16_t sl, const nfapi_nr_pucch_pdu_t *p)
{
  macemu_expected_uci_t *e = &expected_uci[expected_uci_wr++ % MACEMU_EXPECTED_UCI_RING];
  e->valid = true;
  e->rnti = p->rnti;
  e->frame = sfn;
  e->slot = sl;
  e->sr_flag = p->sr_flag;
  e->bit_len_harq = p->bit_len_harq;
  e->bit_len_csi_part1 = p->bit_len_csi_part1;
}

static const macemu_expected_uci_t *macemu_gnb_find_expected_uci(uint16_t rnti, uint16_t frame, uint16_t slot)
{
  for (int i = 0; i < MACEMU_EXPECTED_UCI_RING; i++) {
    macemu_expected_uci_t *e = &expected_uci[i];
    if (e->valid && e->rnti == rnti && e->frame == frame && e->slot == slot) {
      /* Consume on match: one PUCCH occasion = one UCI, and a stale entry
       * must never decode a later occasion after the 1024-frame wrap. */
      e->valid = false;
      return e;
    }
  }
  return NULL;
}

/* PUCCH format 0 carries UCI purely in the cyclic-shift choice.  Decode SR by
 * inverting the TS 38.213 §9.2.3/§9.2.5 shift tables against the expected
 * content — exactly how a real gNB detects format 0 (mirrors the encoding
 * tables in nr_ue_procedures.c:get_pucch0_mcs). */
static bool macemu_pucch0_decode_sr(int o_ack, int sr_flag, uint8_t mcs)
{
  static const int cs_1bit[2] = {0, 6};
  static const int cs_1bit_sr[2] = {3, 9};
  static const int cs_2bit[4] = {0, 3, 9, 6};
  static const int cs_2bit_sr[4] = {1, 4, 10, 7};

  if (!sr_flag)
    return false;
  if (o_ack == 0)
    return true; /* SR-only occasion: a transmission IS the positive SR */
  const int n = 1 << (o_ack > 2 ? 2 : o_ack);
  const int *plain = (o_ack == 1) ? cs_1bit : cs_2bit;
  const int *withsr = (o_ack == 1) ? cs_1bit_sr : cs_2bit_sr;
  for (int a = 0; a < n; a++) {
    if (withsr[a] == mcs)
      return true;
    if (plain[a] == mcs)
      return false;
  }
  return false; /* unknown shift — treat as no SR */
}

static void macemu_gnb_handle_uci(NR_IF_Module_t *if_inst,
                                  const macemu_ul_uci_t *msg)
{
  gNB_MAC_INST *mac = RC.nrmac[0];

  NR_UE_info_t *UE = find_nr_UE(&mac->UE_info, msg->rnti);
  if (!UE)
    UE = find_ra_UE(&mac->UE_info, msg->rnti);
  if (!UE)
    return;

  NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;

  /* Feed PUCCH ul_cqi into pucch_pc for power control.
   * PUCCH uses ~1 PRB; assume P_CMAX = 23 dBm as UE TX power. */
  double pucch_snr_db = macemu_channel_get_ul_snr_db(msg->hdr.ue_id, 23.0, 1);
  int pucch_snrx10 = (int)(pucch_snr_db * 10.0);
  nr_mac_pc_snr(&sched_ctrl->pucch_pc, pucch_snrx10, 800);

  /* UCI multiplexed on PUSCH: no PUCCH content to decode (DL HARQ is
   * emulator-internal); the power-control feed above is all there is. */
  if (msg->pucch_format == MACEMU_UCI_ON_PUSCH)
    return;

  /* Decode the raw UCI against the content the MAC scheduled on this
   * occasion (UL_TTI.req PUCCH PDU) — the same procedure a real PHY runs. */
  const macemu_expected_uci_t *exp = macemu_gnb_find_expected_uci(msg->rnti, msg->hdr.frame, msg->hdr.slot);
  if (!exp) {
    static unsigned drops = 0;
    if ((drops++ & 0xFF) == 0)
      LOG_W(MAC, "[MACEMU] UCI without a noted PUCCH occasion (count=%u, last: RNTI %04x at %d.%d) — dropping UCI content\n",
            drops, msg->rnti, msg->hdr.frame, msg->hdr.slot);
    return;
  }
  const int o_ack = exp->bit_len_harq;
  const int o_sr = exp->sr_flag ? 1 : 0;

  /* SR detection per format */
  if (o_sr) {
    bool sr = false;
    switch (msg->pucch_format) {
      case 0:
        sr = macemu_pucch0_decode_sr(o_ack, o_sr, msg->fmt0_mcs);
        break;
      case 1:
        /* Format 1 SR rides on resource selection (TS 38.213 §9.2.5); with
         * our configs SR occasions use format 0.  Approximate: SR-only
         * transmission = positive SR. */
        sr = (o_ack == 0);
        break;
      default:
        /* Formats 2-4: SR is the bit right after the HARQ bits. */
        sr = (msg->payload >> o_ack) & 1;
        break;
    }
    if (sr)
      sched_ctrl->SR = true;
  }

  /* For PUCCH format >= 2, the tail past HARQ+SR is CSI Part 1 — pack the
   * CSI bits into a byte array (LSB-first, matching pickandreverse_bits
   * semantics) and inject as a FAPI UCI indication.
   * pduBitmap = 0x04 → CSI Part 1 only; we intentionally skip the HARQ bit
   * because macemu has its own DL-HARQ ACK path (macemu_gnb_ack_dl_harq) that
   * would conflict with OAI's HARQ decoder running on injected bits. */
  if (msg->pucch_format >= 2 && msg->pucch_format <= 4 && msg->n_bit > 0 && UE->sc_info.csi_MeasConfig) {
    /* CSI Part 1 is the tail of the transmitted UCI. Derive its start from
     * the actual UE bit count: a negative SR can be omitted by the UE even
     * when the scheduled PUCCH occasion advertises sr_flag, so using
     * expected HARQ+SR lengths here shifts the CSI stream by one bit. */
    int csi_bits = exp->bit_len_csi_part1;
    int csi_offset = (int)msg->n_bit - csi_bits;
    if (csi_offset < 0)
      csi_bits = 0;
    if (csi_bits > 0 && csi_bits <= 32) {
      uint64_t csi_raw = (msg->payload >> csi_offset) & ((1ULL << csi_bits) - 1);

      /* Pack into a byte array LSB-first. OAI's pickandreverse_bits reads
       * bits as (payload[N/8] >> (N%8)) & 1, so byte[0] bit 0 = CSI bit 0. */
      uint8_t *csi_pay = calloc(1, 8);
      AssertFatal(csi_pay, "[MACEMU] OOM for csi_part1_payload\n");
      for (int b = 0; b < csi_bits; b++)
        csi_pay[b / 8] |= ((uint8_t)((csi_raw >> b) & 1)) << (b % 8);

      NR_UL_IND_t ul_ind = {0};
      ul_ind.module_id = 0;
      ul_ind.CC_id = 0;
      ul_ind.frame = msg->hdr.frame;
      ul_ind.slot = msg->hdr.slot;

      nfapi_nr_uci_t uci_pdu = {0};
      uci_pdu.pdu_type = NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE;
      uci_pdu.pdu_size = sizeof(nfapi_nr_uci_pucch_pdu_format_2_3_4_t);

      nfapi_nr_uci_pucch_pdu_format_2_3_4_t *p = &uci_pdu.pucch_pdu_format_2_3_4;
      p->pduBitmap   = 0x04; /* CSI Part 1 only (bit 2) — skip HARQ to avoid
                                conflict with macemu's separate HARQ path */
      p->rnti        = msg->rnti;
      p->pucch_format = (uint8_t)(msg->pucch_format - 2); /* 2-4 → 0-2 per FAPI */
      p->ul_cqi      = 0xff;  /* not reporting SNR — already fed pucch_pc above */
      p->csi_part1.csi_part1_payload  = csi_pay;        /* OAI handler frees */
      p->csi_part1.csi_part1_bit_len  = (uint16_t)csi_bits;
      p->csi_part1.csi_part1_crc      = 0;              /* success */

      ul_ind.uci_ind.num_ucis = 1;
      ul_ind.uci_ind.uci_list = &uci_pdu;
      ul_ind.uci_ind.sfn  = msg->hdr.frame;
      ul_ind.uci_ind.slot = msg->hdr.slot;

      LOG_D(NR_MAC, "[MACEMU] inject UCI CSI: rnti=0x%04x bits=%d payload=0x%lx @ %d.%d\n",
            msg->rnti, csi_bits, (unsigned long)csi_raw, msg->hdr.frame, msg->hdr.slot);

      if_inst->NR_UL_indication(&ul_ind);
      /* csi_part1_payload is freed by handle_nr_uci_pucch_2_3_4 */
    }
  }
}

/* Ordered UL feedback pump — see the stash/deliver comment above.
 * Runs every slot: per UE, resolve the head of feedback_ul_harq either with
 * its stashed PUSCH arrival or, past the wall-clock deadline, with a
 * synthetic CRC failure (stock HARQ then retransmits).  Later pids wait for
 * the head, so the MAC always sees in-order, one-per-PUSCH indications. */
#define MAX_UL_HARQ_PIDS 16
#define UL_DRAIN_TIMEOUT_US 10000 /* 10ms wall-clock = 20 slots of real-time */

static struct {
  uint64_t first_seen_us[MAX_UL_HARQ_PIDS]; /* wall-clock us when PID first seen waiting */
  bool     tracked[MAX_UL_HARQ_PIDS];
} ul_drain_track[MACEMU_MAX_UES];

static int gnb_total_ul_synth_dtx = 0;

/* Deliver a DTX indication for a scheduled PUSCH that never arrived (UDP loss
 * or a vanished UE process).  Unknown CQI, zero RSSI, and invalid timing
 * advance distinguish absence from a received-but-corrupt TB.  The stock MAC
 * then NACKs the HARQ process and, after consecutive DTX, releases the stale
 * UE context through its normal UL-failure path. */
static void macemu_gnb_synth_dtx(NR_IF_Module_t *if_inst, NR_UE_info_t *UE, int pid)
{
  NR_UL_IND_t ul_ind = {0};
  ul_ind.module_id = 0;
  ul_ind.CC_id = 0;
  ul_ind.frame = gnb_current_frame;
  ul_ind.slot = gnb_current_slot;

  ul_ind.crc_ind.sfn = gnb_current_frame;
  ul_ind.crc_ind.slot = gnb_current_slot;
  ul_ind.crc_ind.number_crcs = 1;
  ul_ind.crc_ind.crc_list = ul_ind.crc_pdu_list;
  ul_ind.crc_pdu_list[0].rnti = UE->rnti;
  ul_ind.crc_pdu_list[0].harq_id = pid;
  ul_ind.crc_pdu_list[0].tb_crc_status = 1; /* CRC failure */
  ul_ind.crc_pdu_list[0].num_cb = 0;
  ul_ind.crc_pdu_list[0].ul_cqi = 0xff;
  ul_ind.crc_pdu_list[0].timing_advance = 0xffff;
  ul_ind.crc_pdu_list[0].rssi = 0;

  /* Paired rx_pdu to satisfy handle_nr_ulsch gating; pdu bytes unused on
   * CRC failure (nr_rx_sdu is called with pdu=NULL for failed TBs). */
  ul_ind.rx_ind.sfn = gnb_current_frame;
  ul_ind.rx_ind.slot = gnb_current_slot;
  ul_ind.rx_ind.number_of_pdus = 1;
  ul_ind.rx_ind.pdu_list = ul_ind.rx_pdu_list;
  ul_ind.rx_pdu_list[0].rnti = UE->rnti;
  ul_ind.rx_pdu_list[0].harq_id = pid;
  ul_ind.rx_pdu_list[0].pdu_length = 0;
  ul_ind.rx_pdu_list[0].pdu = NULL;
  ul_ind.rx_pdu_list[0].ul_cqi = 0xff;
  ul_ind.rx_pdu_list[0].timing_advance = 0xffff;
  ul_ind.rx_pdu_list[0].rssi = 0;

  if_inst->NR_UL_indication(&ul_ind);
  gnb_total_ul_synth_dtx++;
}

static void macemu_gnb_pump_ul_feedback(NR_IF_Module_t *if_inst)
{
  gNB_MAC_INST *mac = RC.nrmac[0];

  struct timespec t_now;
  clock_gettime(CLOCK_MONOTONIC, &t_now);
  uint64_t now_us = (uint64_t)t_now.tv_sec * 1000000ULL + (uint64_t)t_now.tv_nsec / 1000;

  UE_iterator(mac->UE_info.connected_ue_list, UE) {
    NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
    const int ue_id = rnti_to_ue_id(UE->rnti);
    if (ue_id < 0 || ue_id >= MACEMU_MAX_UES)
      continue;

    /* Resolve heads until one is neither arrived nor overdue. */
    for (;;) {
      int pid = sched_ctrl->feedback_ul_harq.head;
      if (pid < 0 || pid >= MAX_UL_HARQ_PIDS)
        break;
      if (!sched_ctrl->ul_harq_processes[pid].is_waiting)
        break;

      macemu_ul_pending_t *slot = &macemu_ul_pending[ue_id][pid];
      if (slot->buf && slot->rnti != UE->rnti) {
        LOG_W(MAC, "[MACEMU] dropping stale UL arrival ue=%d pid=%d RNTI %04x (current %04x)\n",
              ue_id, pid, slot->rnti, UE->rnti);
        free(slot->buf);
        slot->buf = NULL;
        slot->len = 0;
        slot->rnti = 0;
      }
      if (slot->buf) {
        uint8_t *buf = slot->buf;
        const int len = slot->len;
        slot->buf = NULL;
        slot->len = 0;
        slot->rnti = 0;
        ul_drain_track[ue_id].tracked[pid] = false;
        macemu_gnb_deliver_pusch(if_inst, buf, len); /* pops the head via stock path */
        free(buf);
        continue;
      }

      if (!ul_drain_track[ue_id].tracked[pid]) {
        ul_drain_track[ue_id].tracked[pid] = true;
        ul_drain_track[ue_id].first_seen_us[pid] = now_us;
        break;
      }
      if (now_us - ul_drain_track[ue_id].first_seen_us[pid] < UL_DRAIN_TIMEOUT_US)
        break;

      LOG_W(MAC, "[MACEMU] UL PUSCH pid=%d RNTI %04x overdue (%lums): synthetic DTX\n",
            pid, UE->rnti,
            (unsigned long)((now_us - ul_drain_track[ue_id].first_seen_us[pid]) / 1000));
      ul_drain_track[ue_id].tracked[pid] = false;
      macemu_gnb_synth_dtx(if_inst, UE, pid); /* pops the head via stock path */
    }

    /* Drop stale stashed arrivals whose pid is no longer awaited (e.g. the
     * head was already resolved by a synthetic failure and retransmitted). */
    for (int p = 0; p < NR_MAX_HARQ_PROCESSES; p++) {
      macemu_ul_pending_t *slot = &macemu_ul_pending[ue_id][p];
      if (!slot->buf)
        continue;
      bool awaited = false;
      for (int q = sched_ctrl->feedback_ul_harq.head; q >= 0;
           q = sched_ctrl->feedback_ul_harq.next[q])
        if (q == p) { awaited = true; break; }
      if (!awaited) {
        LOG_W(MAC, "[MACEMU] dropping stale UL arrival ue=%d pid=%d\n", ue_id, p);
        free(slot->buf);
        slot->buf = NULL;
        slot->len = 0;
        slot->rnti = 0;
      }
    }
  }
}

/* Primary DL HARQ ACK delivery — runs every slot.
 *
 * In macemu the channel is perfect: every PDSCH is received correctly.
 * Instead of waiting for UCI from the UE (which may not arrive due to
 * PUCCH timing/format issues), we proactively ACK all DL HARQ processes
 * whose feedback time has arrived.
 *
 * Full-scan approach: scans the ENTIRE feedback_dl_harq list per UE,
 * collecting all overdue PIDs, then removes and ACKs them. This avoids
 * the head-only iteration problem where entries with later insertion but
 * earlier feedback time (due to variable K1) get stuck behind entries
 * that aren't overdue yet. */
static void macemu_gnb_ack_dl_harq(void)
{
  gNB_MAC_INST *mac = RC.nrmac[0];
  frame_t cur_frame = gnb_current_frame;
  slot_t cur_slot = gnb_current_slot;

  UE_iterator(mac->UE_info.connected_ue_list, UE) {
    NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;

    /* Pass 1: scan entire feedback_dl_harq, collect overdue PIDs.
     * Cannot remove while iterating (remove_nr_list changes next[]). */
    int8_t to_ack[NR_MAX_HARQ_PROCESSES];
    int n_ack = 0;

    for (int pid = sched_ctrl->feedback_dl_harq.head; pid >= 0;
         pid = sched_ctrl->feedback_dl_harq.next[pid]) {
      NR_UE_harq_t *harq = &sched_ctrl->harq_processes[pid];
      if (!harq->is_waiting)
        continue;

      frame_t fb_frame = harq->feedback_frame;
      slot_t fb_slot = harq->feedback_slot;

      int frame_diff = ((int)cur_frame - (int)fb_frame + 1024) % 1024;
      if (frame_diff > 512)
        continue; /* fb_frame is in the future (wrapped) */
      if (frame_diff == 0 && fb_slot > cur_slot)
        continue; /* same frame, future slot */

      to_ack[n_ack++] = pid;
      if (n_ack >= NR_MAX_HARQ_PROCESSES)
        break;
    }

    /* Pass 2: ACK or NACK collected PIDs based on channel model.
     * Channel model decides per-TB whether the UE received the PDSCH.
     * NACKs trigger retransmission and drive BLER-based MCS adaptation. */
    int ue_id = rnti_to_ue_id(UE->rnti);
    int n_nack = 0;

    for (int i = 0; i < n_ack; i++) {
      int pid = to_ack[i];
      NR_UE_harq_t *harq = &sched_ctrl->harq_processes[pid];

      /* Channel model: ask the BLER worker for ACK/NACK. PENDING means the
       * worker hasn't computed it yet — leave the pid in feedback_dl_harq
       * so the next slot tick re-checks. Smooths out bursty per-slot cost. */
      bool dl_error = false;
      if (ue_id >= 0) {
        macemu_bler_work_t w = {
          .ue_id          = (uint8_t)ue_id,
          .is_downlink    = true,
          .mcs            = harq->sched_pdsch.mcs,
          .mcs_table      = (uint8_t)UE->current_DL_BWP.mcsTableIdx,
          .start_prb      = harq->sched_pdsch.rbStart,
          .num_prbs       = harq->sched_pdsch.rbSize,
          .time_s         = gnb_monotonic_slots * gnb_slot_duration_s,
          .ul_tx_power_dbm = 0.0,
          .harq_id        = (uint8_t)pid,
          .harq_round     = (uint8_t)harq->round,
          .n_layers       = harq->sched_pdsch.nrOfLayers,
          .pm_index       = harq->sched_pdsch.pm_index,
          .ul_n_layers    = 0, /* DL — UL fields unused */
          .ul_tpmi        = 0,
        };
        macemu_bler_state_t st = macemu_bler_evaluate(&w);
        if (st == MACEMU_BLER_PENDING)
          continue; /* worker not done — re-check next slot */
        dl_error = (st == MACEMU_BLER_NACK);

        /* Control-plane error: on real hardware, the gNB's PUCCH F0
         * detector occasionally fails to detect the feedback the UE sent
         * (timing-window excursion under delay spread, or an energy fade
         * the PC loop could not track). The MAC counts DTX and treats it
         * as NACK, driving a spurious retransmission. macemu has no
         * PHY/PUCCH, so we inject exactly that here: a DTX forces NACK
         * regardless of the PDSCH decode outcome. No-op unless the UE's
         * radio profile enables a DTX branch. */
        if (!dl_error && macemu_channel_pucch_dtx((uint8_t)ue_id, w.time_s)) {
          dl_error = true;
          total_pucch_dtx++;
        }
      }

      remove_nr_list(&sched_ctrl->feedback_dl_harq, pid);
      harq->is_waiting = false;
      harq->feedback_slot = -1;

      if (dl_error) {
        /* NACK: retransmit or abort after max rounds */
        if (harq->round >= mac->dl_bler.harq_round_max - 1) {
          abort_nr_dl_harq(UE, pid);
        } else {
          harq->round++;
          add_tail_nr_list(&sched_ctrl->retrans_dl_harq, pid);
        }
        n_nack++;
      } else {
        /* ACK: complete HARQ process */
        if (harq->sched_pdsch.action)
          harq->sched_pdsch.action(mac, UE);
        finish_nr_dl_harq(sched_ctrl, pid);
      }
    }

    if (n_ack > 0)
      LOG_D(MAC, "[MACEMU] DL HARQ RNTI 0x%04x: %d ACK, %d NACK at %d.%d\n",
            UE->rnti, n_ack - n_nack, n_nack, cur_frame, cur_slot);
  }

  /* Also handle RA UEs (Msg4 ACK). During RA, the UE's RNTI is in
   * access_ue_list, not connected_ue_list. Scan RA UEs too. */
  UE_iterator(mac->UE_info.access_ue_list, UE) {
    NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;

    int8_t to_ack[NR_MAX_HARQ_PROCESSES];
    int n_ack = 0;

    for (int pid = sched_ctrl->feedback_dl_harq.head; pid >= 0;
         pid = sched_ctrl->feedback_dl_harq.next[pid]) {
      NR_UE_harq_t *harq = &sched_ctrl->harq_processes[pid];
      if (!harq->is_waiting)
        continue;

      frame_t fb_frame = harq->feedback_frame;
      slot_t fb_slot = harq->feedback_slot;

      int frame_diff = ((int)cur_frame - (int)fb_frame + 1024) % 1024;
      if (frame_diff > 512)
        continue;
      if (frame_diff == 0 && fb_slot > cur_slot)
        continue;

      to_ack[n_ack++] = pid;
      if (n_ack >= NR_MAX_HARQ_PROCESSES)
        break;
    }

    for (int i = 0; i < n_ack; i++) {
      int pid = to_ack[i];
      NR_UE_harq_t *harq = &sched_ctrl->harq_processes[pid];

      remove_nr_list(&sched_ctrl->feedback_dl_harq, pid);
      harq->is_waiting = false;
      harq->feedback_slot = -1;

      if (harq->sched_pdsch.action)
        harq->sched_pdsch.action(mac, UE);

      finish_nr_dl_harq(sched_ctrl, pid);

      /* Complete RA procedure (Msg4/MsgB ACK).
       * Must hold sched_lock: transition_ra_connected_nr_ue asserts it. */
      NR_SCHED_LOCK(&mac->sched_lock);
      bool ue_rejected = nr_check_Msg4_MsgB_Ack(0, cur_frame, cur_slot, UE, true);
      NR_SCHED_UNLOCK(&mac->sched_lock);
      if (ue_rejected)
        break; /* UE was released */
    }
  }
}

/* Global counters for periodic diagnostics (visible to slot thread) */
static int gnb_total_uci = 0, gnb_total_pusch = 0, gnb_total_srs = 0;

static int gnb_total_prach_collisions = 0;

/* PRACH RO-level holdback. Real PHY makes one detection decision per RACH
 * occasion, atomically over the full set of UEs that picked each preamble.
 * Resolving on a per-drain basis only catches PRACHs that happened to land
 * in the same recv() — UDP arrival jitter splits a true 16-way collision
 * into separate 2-UE events. To match physical semantics, hold all PRACHs
 * by their (frame, slot, start_symbol, freq_index) RO key until the RO is
 * MACEMU_PRACH_HOLDBACK_SLOTS in the past, then resolve over the full set.
 *
 * Cost: adds up to MACEMU_PRACH_HOLDBACK_SLOTS × slot duration (≈ 1 ms at
 * μ=1) of RAR latency. Real-PHY RAR window is several ms after the RO, so
 * the latency is invisible to the UE state machine. */
#define MACEMU_PRACH_HOLDBACK_SLOTS 2
static macemu_ul_prach_t prach_pending[MACEMU_MAX_UES];
static int prach_pending_n = 0;

/* Wrap-aware "is RO at least `slots_old` slots behind cur?". Frames wrap at
 * 1024 in NR. The expected delta is small (single-digit slots), so any
 * very-large negative delta is treated as a wrap. */
static bool prach_ro_is_old(uint16_t ro_frame, uint16_t ro_slot,
                             frame_t cur_frame, slot_t cur_slot,
                             int slots_per_frame, int slots_old)
{
  int delta = ((int)cur_frame - (int)ro_frame) * slots_per_frame
            + ((int)cur_slot  - (int)ro_slot);
  if (delta < -slots_per_frame * 100)
    delta += 1024 * slots_per_frame;
  return delta >= slots_old;
}

static void macemu_gnb_recv_ul(NR_IF_Module_t *if_inst)
{
  uint8_t buf[MACEMU_MAX_MSG_SIZE];
  struct sockaddr_in from;
  int n;
  int cnt_prach = 0, cnt_pusch = 0, cnt_uci = 0, cnt_srs = 0, cnt_other = 0;

  /* Drain all pending UL messages */
  while ((n = macemu_udp_recv(gnb_rx_sock, buf, sizeof(buf), &from)) > 0) {
    if ((size_t)n < sizeof(macemu_msg_hdr_t))
      continue;

    const macemu_msg_hdr_t *hdr = (const macemu_msg_hdr_t *)buf;
    LOG_D(MAC, "[MACEMU] recv msg type=%d len=%d from ue=%d f.s=%d.%d\n",
          hdr->msg_type, n, hdr->ue_id, hdr->frame, hdr->slot);

    switch (hdr->msg_type) {
      case MACEMU_MSG_UL_PRACH:
        cnt_prach++;
        if ((size_t)n >= sizeof(macemu_ul_prach_t)
            && prach_pending_n < (int)(sizeof(prach_pending) / sizeof(prach_pending[0])))
          prach_pending[prach_pending_n++] = *(const macemu_ul_prach_t *)buf;
        break;
      case MACEMU_MSG_UL_DATA:
        cnt_pusch++;
        if ((size_t)n >= sizeof(macemu_ul_data_t))
          macemu_gnb_handle_pusch(if_inst, buf, n);
        break;
      case MACEMU_MSG_UL_UCI:
        cnt_uci++;
        if ((size_t)n >= sizeof(macemu_ul_uci_t))
          macemu_gnb_handle_uci(if_inst, (const macemu_ul_uci_t *)buf);
        break;
      case MACEMU_MSG_UL_SRS:
        cnt_srs++;
        if ((size_t)n >= sizeof(macemu_ul_srs_t))
          macemu_gnb_handle_srs(if_inst, buf, n);
        break;
      default:
        cnt_other++;
        LOG_W(MAC, "[MACEMU] Unknown UL msg type %d len %d\n", hdr->msg_type, n);
        break;
    }
  }

  /* Resolve + dispatch PRACHs whose RO is at least MACEMU_PRACH_HOLDBACK_SLOTS
   * in the past. Newer arrivals stay in the buffer for the next drain so any
   * straggling PRACHs from the same RO can still join their collision group. */
  if (prach_pending_n > 0) {
    int slots_per_frame = RC.nrmac[0]->frame_structure.numb_slots_frame;
    bool dropped[MACEMU_MAX_UES] = {0};
    bool dispatched[MACEMU_MAX_UES] = {0};
    static unsigned prach_rng_state = 0;
    if (prach_rng_state == 0) {
      struct timespec ts;
      clock_gettime(CLOCK_MONOTONIC, &ts);
      prach_rng_state = (unsigned)(ts.tv_nsec ^ 0xC0FFEEu);
    }

    for (int i = 0; i < prach_pending_n; i++) {
      if (dropped[i] || dispatched[i]) continue;
      if (!prach_ro_is_old(prach_pending[i].hdr.frame, prach_pending[i].hdr.slot,
                            gnb_current_frame, gnb_current_slot, slots_per_frame,
                            MACEMU_PRACH_HOLDBACK_SLOTS))
        continue; /* hold for at least HOLDBACK slots before resolving */

      /* Find every other still-pending PRACH that picked the same preamble
       * in the same RO (frame, slot, start_symbol, freq_index). */
      int group[MACEMU_MAX_UES];
      int g = 0;
      group[g++] = i;
      for (int j = i + 1; j < prach_pending_n; j++) {
        if (dropped[j] || dispatched[j]) continue;
        if (prach_pending[j].preamble_index == prach_pending[i].preamble_index
            && prach_pending[j].freq_index   == prach_pending[i].freq_index
            && prach_pending[j].start_symbol == prach_pending[i].start_symbol
            && prach_pending[j].hdr.frame    == prach_pending[i].hdr.frame
            && prach_pending[j].hdr.slot     == prach_pending[i].hdr.slot)
          group[g++] = j;
      }

      if (g > 1) {
        int winner = group[rand_r(&prach_rng_state) % g];
        gnb_total_prach_collisions++;
        char losers[128];
        int off = 0;
        for (int k = 0; k < g; k++) {
          if (group[k] != winner) {
            off += snprintf(losers + off, sizeof(losers) - off, "%s%d",
                            off == 0 ? "" : ",", prach_pending[group[k]].hdr.ue_id);
            dropped[group[k]] = true;
            if (off >= (int)sizeof(losers) - 8) break;
          }
        }
        LOG_W(MAC, "[MACEMU] PRACH collision at %u.%u preamble=%d: %d UEs, winner ue=%d, dropped=[%s]\n",
              prach_pending[i].hdr.frame, prach_pending[i].hdr.slot,
              prach_pending[i].preamble_index, g,
              prach_pending[winner].hdr.ue_id, losers);
        dispatched[winner] = true;
        macemu_gnb_handle_prach(if_inst, &prach_pending[winner]);
      } else {
        dispatched[i] = true;
        macemu_gnb_handle_prach(if_inst, &prach_pending[i]);
      }
    }

    /* Compact the buffer: keep only entries still in their hold window. */
    int new_n = 0;
    for (int i = 0; i < prach_pending_n; i++) {
      if (!dropped[i] && !dispatched[i])
        prach_pending[new_n++] = prach_pending[i];
    }
    prach_pending_n = new_n;
  }

  gnb_total_uci += cnt_uci;
  gnb_total_pusch += cnt_pusch;
  gnb_total_srs += cnt_srs;
  if (cnt_uci > 0 || cnt_pusch > 0 || cnt_prach > 0 || cnt_srs > 0)
    LOG_D(MAC, "[MACEMU] recv_ul: prach=%d pusch=%d uci=%d srs=%d other=%d (total uci=%d pusch=%d srs=%d)\n",
          cnt_prach, cnt_pusch, cnt_uci, cnt_srs, cnt_other, gnb_total_uci, gnb_total_pusch, gnb_total_srs);
}

/* ---- Slot clock thread ---- */

static void *macemu_gnb_slot_thread(void *arg)
{
  (void)arg;

  gNB_MAC_INST *gNB = RC.nrmac[0];
  const int slots_per_frame = gNB->frame_structure.numb_slots_frame;
  const long slot_duration_ns = (10L * 1000 * 1000) / slots_per_frame;

  gnb_slot_duration_s = 0.01 / slots_per_frame; /* 10ms frame / slots */
  LOG_I(MAC, "[MACEMU] gNB slot thread started: %d slots/frame, slot duration %ld ns\n",
        slots_per_frame, slot_duration_ns);

  NR_IF_Module_t *if_inst = gNB->if_inst;
  AssertFatal(if_inst != NULL, "[MACEMU] gNB if_inst is NULL\n");
  AssertFatal(if_inst->NR_slot_indication != NULL, "[MACEMU] NR_slot_indication is NULL\n");
  AssertFatal(if_inst->NR_UL_indication != NULL, "[MACEMU] NR_UL_indication is NULL\n");

  frame_t frame = 0;
  slot_t slot = 0;

  struct timespec t0;
  clock_gettime(CLOCK_MONOTONIC, &t0);
  uint64_t slot_count = 0;
  uint64_t t0_ns = (uint64_t)t0.tv_sec * 1000000000ULL + t0.tv_nsec;

  /* Hybrid slot pacing: sleep until (target - margin), spin the last
   * stretch. Mandatory on nodes with RT throttling disabled
   * (sched_rt_runtime_us=-1, e.g. OpenShift performance-tuned workers):
   * there a pure FIFO-99 spin starves the kernel's per-CPU threads and
   * can hang the host. Unset/0 = legacy pure spin (.63 behavior). */
  long slot_sleep_margin_ns = 0;
  {
    const char *m = getenv("MACEMU_SLOT_SLEEP_MARGIN_US");
    if (m && *m)
      slot_sleep_margin_ns = atol(m) * 1000L;
    if (slot_sleep_margin_ns > 0)
      LOG_I(MAC, "[MACEMU] hybrid slot pacing: clock_nanosleep until target-%ldus, then spin\n",
            slot_sleep_margin_ns / 1000);
  }

  /* Slot timing diagnostics */
  long jitter_max_ns = 0;
  long jitter_sum_ns = 0;
  long freeze_count = 0;
  long late_count = 0; /* slots where we woke up > 50us late */

  /* Per-stage slot-thread accounting. Sum + max are accumulated across
   * the window between two periodic MACEMU log lines (currently every
   * 2000 slots). Bisects where slot budget is spent across L2/L3
   * components — the primary diagnostic for freezes. */
  uint64_t stage_recv_ul_ns = 0, stage_recv_ul_max_ns = 0;
  uint64_t stage_drain_ns   = 0, stage_drain_max_ns   = 0;
  uint64_t stage_ack_ns     = 0, stage_ack_max_ns     = 0;
  uint64_t stage_sched_ns   = 0, stage_sched_max_ns   = 0;
  uint64_t stage_send_dl_ns = 0, stage_send_dl_max_ns = 0;
  uint64_t stage_tick_ns    = 0, stage_tick_max_ns    = 0;

  NR_Sched_Rsp_t sched_rsp;
  memset(&sched_rsp, 0, sizeof(sched_rsp));

  while (!oai_exit) {
    slot_count++;
    gnb_monotonic_slots = slot_count;
    uint64_t target_ns = t0_ns + slot_count * slot_duration_ns;

    /* Busy-wait until slot boundary for microsecond precision.
     * Requires a dedicated isolated CPU core (isolcpus + taskset).
     * On Docker Desktop (shared vCPUs), use clock_nanosleep instead.
     * With MACEMU_SLOT_SLEEP_MARGIN_US set, sleep most of the slot and
     * spin only the final margin (see init above). */
    uint64_t now_ns;
    if (slot_sleep_margin_ns > 0 && target_ns > (uint64_t)slot_sleep_margin_ns) {
      uint64_t wake_ns = target_ns - slot_sleep_margin_ns;
      struct timespec t_wake = { .tv_sec = wake_ns / 1000000000ULL,
                                 .tv_nsec = wake_ns % 1000000000ULL };
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t_wake, NULL);
    }
    do {
      struct timespec t_now;
      clock_gettime(CLOCK_MONOTONIC, &t_now);
      now_ns = (uint64_t)t_now.tv_sec * 1000000000ULL + t_now.tv_nsec;
    } while (now_ns < target_ns);

    /* Measure wakeup jitter */
    long jitter_ns = (long)(now_ns - target_ns);
    if (jitter_ns < 0) jitter_ns = -jitter_ns;
    if (jitter_ns > jitter_max_ns) jitter_max_ns = jitter_ns;
    jitter_sum_ns += jitter_ns;
    if (jitter_ns > 50000) late_count++; /* > 50us late */
    /* "Freeze" = slot tick that landed >= 1 full slot late.
     * One log line per occurrence so we can build a duration histogram from logs. */
    if ((uint64_t)jitter_ns >= slot_duration_ns) {
      freeze_count++;
      LOG_E(MAC, "[MACEMU] freeze: slot %u.%u late by %ld us (>= 1 slot)\n",
            frame, slot, jitter_ns / 1000);
    }

    /* Publish timing for HARQ delivery before processing UL */
    gnb_current_frame = frame;
    gnb_current_slot = slot;

#define STAGE_BEGIN()  do { \
      struct timespec _ts0; clock_gettime(CLOCK_MONOTONIC, &_ts0); \
      _stage_t0_ns = (uint64_t)_ts0.tv_sec * 1000000000ULL + _ts0.tv_nsec; \
    } while (0)
#define STAGE_END(sum, max)  do { \
      struct timespec _ts1; clock_gettime(CLOCK_MONOTONIC, &_ts1); \
      uint64_t _dt = ((uint64_t)_ts1.tv_sec * 1000000000ULL + _ts1.tv_nsec) - _stage_t0_ns; \
      (sum) += _dt; \
      if (_dt > (max)) (max) = _dt; \
    } while (0)
    uint64_t _stage_t0_ns;

    /* Receive UL messages from UEs (non-blocking) */
    STAGE_BEGIN();
    macemu_gnb_recv_ul(if_inst);
    STAGE_END(stage_recv_ul_ns, stage_recv_ul_max_ns);

    /* Ordered UL feedback pump — every slot: it is the sole delivery path
     * for received PUSCHs (stashed by the ingest loop above), so running it
     * less often would add artificial UL latency.  The common case is one
     * head check + one delivery per active UE. */
    {
      STAGE_BEGIN();
      macemu_gnb_pump_ul_feedback(if_inst);
      STAGE_END(stage_drain_ns, stage_drain_max_ns);
    }

    /* ACK/NACK DL HARQ processes whose feedback time has arrived.
     * Channel model decides per-TB whether to ACK or NACK. */
    STAGE_BEGIN();
    macemu_gnb_ack_dl_harq();
    STAGE_END(stage_ack_ns, stage_ack_max_ns);

    /* Run the MAC scheduler for this slot */
    nfapi_nr_slot_indication_scf_t ind = {.sfn = frame, .slot = slot};
    STAGE_BEGIN();
    if_inst->NR_slot_indication(&ind, &sched_rsp);
    STAGE_END(stage_sched_ns, stage_sched_max_ns);

    /* Send DL output to UEs */
    STAGE_BEGIN();
    macemu_gnb_send_dl(frame, slot, &sched_rsp);
    STAGE_END(stage_send_dl_ns, stage_send_dl_max_ns);

    /* Slot tick: sent AFTER DL data so when UEs wake up from poll(),
     * all DL messages for this slot are already in their buffer. The
     * tick keeps gNB and UE MAC slot counters in lockstep — without it,
     * UE-side self-ticking desyncs from gNB's MAC state and PRACH timing
     * breaks. Cost is ~100us/slot of multicast fan-out at N=64. */
    {
      macemu_msg_hdr_t tick = {0};
      tick.msg_type = MACEMU_MSG_SLOT_TICK;
      tick.ue_id = MACEMU_UE_ID_BROADCAST;
      tick.frame = frame;
      tick.slot = slot;
      STAGE_BEGIN();
      send_to_ue(MACEMU_UE_ID_BROADCAST, &tick, sizeof(tick));
      STAGE_END(stage_tick_ns, stage_tick_max_ns);
    }
#undef STAGE_BEGIN
#undef STAGE_END

    if (slot_count % 2000 == 0) {
      /* Timing report: expected elapsed vs actual */
      uint64_t expected_us = (slot_count * slot_duration_ns) / 1000;
      uint64_t actual_us = (now_ns - t0_ns) / 1000;
      long drift_us = (long)(actual_us - expected_us);
      long avg_jitter_us = (long)(jitter_sum_ns / slot_count) / 1000;
      LOG_D(MAC, "[MACEMU] gNB slot_count=%lu drift=%+ldus avg_jitter=%ldus max_jitter=%ldus late(>50us)=%ld freezes=%ld pdsch=%d ul_dci=%d uci_rx=%d pusch_rx=%d ul_synth_dtx=%d udp_drops=%d prach_coll=%d pucch_dtx=%lu\n",
            (unsigned long)slot_count, drift_us, avg_jitter_us,
            jitter_max_ns / 1000, late_count, freeze_count,
            total_pdsch_sent, total_ul_dci_sent,
            gnb_total_uci, gnb_total_pusch, gnb_total_ul_synth_dtx, macemu_udp_send_drops,
            gnb_total_prach_collisions, (unsigned long)total_pucch_dtx);
      /* Per-stage breakdown over the last 2000-slot window. avg=total/2000,
       * giving fraction of slot budget eaten per stage. max is the worst
       * single-slot value seen (catches tail spikes). */
      LOG_D(MAC, "[MACEMU] stage avg/max us: recv_ul=%lu/%lu drain=%lu/%lu ack=%lu/%lu"
                 " sched=%lu/%lu send_dl=%lu/%lu tick=%lu/%lu\n",
            (unsigned long)(stage_recv_ul_ns / 2000 / 1000),
            (unsigned long)(stage_recv_ul_max_ns / 1000),
            (unsigned long)(stage_drain_ns / 2000 / 1000),
            (unsigned long)(stage_drain_max_ns / 1000),
            (unsigned long)(stage_ack_ns / 2000 / 1000),
            (unsigned long)(stage_ack_max_ns / 1000),
            (unsigned long)(stage_sched_ns / 2000 / 1000),
            (unsigned long)(stage_sched_max_ns / 1000),
            (unsigned long)(stage_send_dl_ns / 2000 / 1000),
            (unsigned long)(stage_send_dl_max_ns / 1000),
            (unsigned long)(stage_tick_ns / 2000 / 1000),
            (unsigned long)(stage_tick_max_ns / 1000));
      stage_recv_ul_ns = 0; stage_recv_ul_max_ns = 0;
      stage_drain_ns   = 0; stage_drain_max_ns   = 0;
      stage_ack_ns     = 0; stage_ack_max_ns     = 0;
      stage_sched_ns   = 0; stage_sched_max_ns   = 0;
      stage_send_dl_ns = 0; stage_send_dl_max_ns = 0;
      stage_tick_ns    = 0; stage_tick_max_ns    = 0;
      /* CQI worker telemetry: compute latency (from channel.c) + queue/deadline stats.
       * Read-and-reset every report window so numbers reflect the recent interval. */
      {
        uint64_t cqi_calls, cqi_sum_ns, cqi_max_ns, cqi_hist[8];
        macemu_channel_get_cqi_compute_prof(&cqi_calls, &cqi_sum_ns, &cqi_max_ns, cqi_hist);
        uint64_t done = atomic_exchange(&cqi_work_done, 0);
        uint64_t late = atomic_exchange(&cqi_work_late, 0);
        uint64_t lateness_sum = atomic_exchange(&cqi_work_lateness_sum_slots, 0);
        int max_lateness = atomic_exchange(&cqi_work_max_lateness_slots, 0);
        int depth_now = atomic_load(&cqi_work_queue_depth);

        if (cqi_calls > 0 || done > 0) {
          uint64_t mean_ns = cqi_calls ? cqi_sum_ns / cqi_calls : 0;
          double pct_late = done ? 100.0 * late / done : 0.0;
          double avg_lateness = late ? (double)lateness_sum / late : 0.0;
          LOG_D(MAC, "[MACEMU] CQI worker: %lu done, %lu late (%.1f%%) avg=%.1f max=%d slots depth=%d | "
                "compute mean=%luus max=%luus hist=%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu\n",
                (unsigned long)done, (unsigned long)late, pct_late, avg_lateness, max_lateness, depth_now,
                (unsigned long)(mean_ns / 1000), (unsigned long)(cqi_max_ns / 1000),
                (unsigned long)cqi_hist[0], (unsigned long)cqi_hist[1],
                (unsigned long)cqi_hist[2], (unsigned long)cqi_hist[3],
                (unsigned long)cqi_hist[4], (unsigned long)cqi_hist[5],
                (unsigned long)cqi_hist[6], (unsigned long)cqi_hist[7]);

          /* Crash on systemic failure: >50% of items missing deadline means
           * the worker isn't keeping up with the channel-coherence-time budget,
           * which would silently corrupt CSI feedback at scale. */
          AssertFatal(done < 100 || pct_late < 50.0,
                      "[MACEMU] CQI worker systematically late: %.1f%% of %lu items "
                      "missed their CSI report deadline. Check CPU pinning / load.\n",
                      pct_late, (unsigned long)done);
        }
      }
      /* block_error sub-stage timing — find out which path dominates the
       * slot-thread budget when freezes appear. Counters are read-and-reset. */
      {
        uint64_t be_calls, jakes_sum, jakes_max, scp_sum, scp_max, eesm_sum, eesm_max;
        macemu_channel_get_block_error_prof(&jakes_sum, &jakes_max,
                                             &scp_sum, &scp_max,
                                             &eesm_sum, &eesm_max, &be_calls);
        if (be_calls > 0) {
          LOG_W(MAC, "[MACEMU] block_error: %lu calls | jakes_eval avg=%luns max=%luns | "
                "sc_power avg=%luns max=%luns | eesm avg=%luns max=%luns\n",
                (unsigned long)be_calls,
                (unsigned long)(jakes_sum / be_calls), (unsigned long)jakes_max,
                (unsigned long)(scp_sum / be_calls), (unsigned long)scp_max,
                (unsigned long)(eesm_sum / be_calls), (unsigned long)eesm_max);
        }
      }
      /* BLER worker telemetry */
      {
        uint64_t enq, proc, qmax, busy_ns;
        macemu_bler_worker_get_prof(&enq, &proc, &qmax, &busy_ns);
        if (enq > 0 || proc > 0) {
          uint64_t avg_compute = proc > 0 ? busy_ns / proc : 0;
          LOG_W(MAC, "[MACEMU] BLER worker: enq=%lu proc=%lu queue_max=%lu "
                "avg_compute=%luns total_busy=%lums\n",
                (unsigned long)enq, (unsigned long)proc, (unsigned long)qmax,
                (unsigned long)avg_compute, (unsigned long)(busy_ns / 1000000));
        }
      }
      /* Periodic HARQ state dump for each active UE */
      gNB_MAC_INST *mac = RC.nrmac[0];

      /* CSI RI distribution — read + reset atomics maintained by the CQI
       * worker (which calls compute_wb_csi after every CQI compute).
       * Slot-thread side is just a handful of atomic exchanges. */
      macemu_channel_log_csi_distribution();
      UE_iterator(mac->UE_info.connected_ue_list, UE) {
        NR_UE_sched_ctrl_t *sc = &UE->UE_sched_ctrl;
        /* DL HARQ dump */
        int n_dl_waiting = 0;
        for (int p = 0; p < 16; p++)
          if (sc->harq_processes[p].is_waiting)
            n_dl_waiting++;
        LOG_D(MAC, "[MACEMU] DL HARQ rnti=0x%04x: %d/16 waiting, fb_head=%d\n",
              UE->rnti, n_dl_waiting, sc->feedback_dl_harq.head);
        if (n_dl_waiting > 0) {
          for (int p = 0; p < 16; p++) {
            NR_UE_harq_t *h = &sc->harq_processes[p];
            if (h->is_waiting)
              LOG_D(MAC, "[MACEMU]   DL pid=%d round=%d fb=%d.%d\n",
                    p, h->round, h->feedback_frame, h->feedback_slot);
          }
        }
        /* UL HARQ dump */
        int n_ul_waiting = 0, n_ul_avail = 0;
        for (int p = 0; p < 16; p++)
          if (sc->ul_harq_processes[p].is_waiting)
            n_ul_waiting++;
        for (int p = sc->available_ul_harq.head; p >= 0; p = sc->available_ul_harq.next[p])
          n_ul_avail++;
        LOG_D(MAC, "[MACEMU] UL HARQ rnti=0x%04x: %d/16 waiting, %d avail, fb_head=%d\n",
              UE->rnti, n_ul_waiting, n_ul_avail, sc->feedback_ul_harq.head);
      }
    }

    /* Advance frame/slot */
    slot++;
    if (slot >= slots_per_frame) {
      slot = 0;
      frame = (frame + 1) % 1024;
    }
  }

  LOG_I(MAC, "[MACEMU] gNB slot thread exiting\n");
  return NULL;
}

/* ---- Init / Stop ---- */

void macemu_gnb_init(void)
{
  LOG_I(MAC, "[MACEMU] Initializing gNB MAC emulator\n");

  /* Set up UDP socket for receiving UL from UEs */
  gnb_rx_sock = macemu_udp_socket(MACEMU_GNB_RX_PORT);
  AssertFatal(gnb_rx_sock >= 0, "[MACEMU] Failed to create gNB RX socket on port %d\n",
              MACEMU_GNB_RX_PORT);
  LOG_I(MAC, "[MACEMU] gNB listening on UDP port %d\n", MACEMU_GNB_RX_PORT);

  /* Separate TX socket for sending DL to UEs.
   * Using a different socket prevents ICMP Port Unreachable errors
   * (from broadcasting SSBs to inactive UE ports) from being queued
   * on the RX socket and disrupting recvfrom(). */
  gnb_tx_sock = macemu_udp_socket(0); /* ephemeral port — we only sendto() on this */
  AssertFatal(gnb_tx_sock >= 0, "[MACEMU] Failed to create gNB TX socket\n");

  /* Enable multicast on TX socket for O(1) broadcast to all UEs */
  macemu_mcast_tx_setup(gnb_tx_sock);
  macemu_mcast_addr(&mcast_dest, MACEMU_MCAST_PORT, MACEMU_MCAST_ADDR);
  LOG_I(MAC, "[MACEMU] Broadcast via multicast %s:%d\n", MACEMU_MCAST_ADDR, MACEMU_MCAST_PORT);

  /* Pre-compute UE unicast destination addresses */
  for (int i = 0; i < MACEMU_MAX_UES; i++)
    macemu_addr(&ue_addrs[i], macemu_ue_rx_port(i));

  /* Clear RNTI map */
  memset(rnti_map, 0, sizeof(rnti_map));

  /* Log MCS range — BLER adaptation starts at min_mcs and ramps up.
   * Defaults: min_mcs=0, max_mcs=28, harq_round_max=4. */
  gNB_MAC_INST *mac = RC.nrmac[0];
  LOG_I(MAC, "[MACEMU] MCS range: DL [%d..%d], UL [%d..%d] (BLER adaptation active)\n",
        mac->dl_bler.min_mcs, mac->dl_bler.max_mcs,
        mac->ul_bler.min_mcs, mac->ul_bler.max_mcs);

  /* Set the carrier bandwidth before channel initialization: the legacy
   * frequency-selective model builds per-subcarrier phase tables there. */
  const NR_ServingCellConfigCommon_t *scc = mac->common_channels[0].ServingCellConfigCommon;
  const int n_rb_dl = scc->downlinkConfigCommon->frequencyInfoDL
                          ->scs_SpecificCarrierList.list.array[0]->carrierBandwidth;
  const int n_rb_ul = scc->uplinkConfigCommon->frequencyInfoUL
                          ->scs_SpecificCarrierList.list.array[0]->carrierBandwidth;
  AssertFatal(n_rb_dl > 0 && n_rb_dl <= MACEMU_MAX_PRB
                  && n_rb_ul > 0 && n_rb_ul <= MACEMU_MAX_PRB,
              "[MACEMU] carrier bandwidth is unsupported (DL=%d PRBs, UL=%d PRBs); "
              "macemu currently supports 1..%d PRBs because its fitted BLER "
              "waterfall curves stop there.\n",
              n_rb_dl, n_rb_ul, MACEMU_MAX_PRB);
  AssertFatal(n_rb_dl == n_rb_ul,
              "[MACEMU] asymmetric carrier bandwidth is unsupported (DL=%d PRBs, UL=%d PRBs); "
              "the channel frequency grid is currently shared between DL and UL.\n",
              n_rb_dl, n_rb_ul);
  macemu_chan.n_rb_dl = n_rb_dl;
  LOG_I(MAC, "[MACEMU] carrier bandwidth: DL=%d PRBs, UL=%d PRBs (from ServingCellConfigCommon)\n",
        n_rb_dl, n_rb_ul);

  /* Initialize channel impairment model (optional config file). */
  macemu_channel_init(getenv("MACEMU_CHANNEL_CONFIG"));

  if (scc->downlinkConfigCommon->frequencyInfoDL->absoluteFrequencySSB)
    gnb_ssb_arfcn = (uint32_t)*scc->downlinkConfigCommon->frequencyInfoDL->absoluteFrequencySSB;
  LOG_I(MAC, "[MACEMU] SSB ARFCN=%u (broadcast to UEs; used in key derivation)\n", gnb_ssb_arfcn);

  /* MIMO config from gNB radio_config (authoritative). Per-UE overrides
   * come from UE->sc_info at attach. */
  const nr_pdsch_AntennaPorts_t *pp = &mac->radio_config.pdsch_AntennaPorts;
  macemu_chan.nb_antennas_tx = pp->N1 * pp->N2 * pp->XP;
  macemu_chan.nb_antennas_rx = mac->radio_config.pusch_AntennaPorts;
  macemu_chan.max_dl_mimo_layers = mac->radio_config.maxMIMO_layers;
  LOG_I(MAC, "[MACEMU] MIMO: DL ports=%d, UL ports=%d, maxDLlayers=%d\n",
        macemu_chan.nb_antennas_tx, macemu_chan.nb_antennas_rx,
        macemu_chan.max_dl_mimo_layers);

  /* Supported MIMO scope: rank-2 cap and Type-I codebooks with 1, 2, or 4 ports. */
  AssertFatal(macemu_chan.max_dl_mimo_layers <= 2,
              "[MACEMU] DL maxMIMO_layers=%d exceeds the supported cap of 2. "
              "Set maxMIMO_layers <= 2 in gNB config (rank-4 is a future workstream).\n",
              macemu_chan.max_dl_mimo_layers);
  AssertFatal(macemu_chan.nb_antennas_tx == 1 || macemu_chan.nb_antennas_tx == 2
              || macemu_chan.nb_antennas_tx == 4,
              "[MACEMU] nb_antennas_tx=%d is unsupported (must be 1, 2, or 4). "
              "Check pdsch_AntennaPorts.{N1,N2,XP} in gNB config.\n",
              macemu_chan.nb_antennas_tx);

  /* RF chain reciprocity mismatch tables — populated before CDL state
   * init since per-UE entries live in macemu_chan.ue_channels[].
   * With reciprocity_alpha=1.0 (default), this is a no-op (D_rx = I). */
  macemu_channel_init_rf_mismatch(macemu_chan.nb_antennas_rx,
                                   MACEMU_UE_ANTENNA_PORTS);

  /* Per-UE CDL state: needs MIMO config from above (and YAML already parsed
   * by macemu_channel_init earlier). No-op for UEs whose fading_profile is TDL. */
  macemu_channel_init_cdl_states(macemu_chan.nb_antennas_tx,
                                  MACEMU_UE_ANTENNA_PORTS);

  /* Hand the already-built 4-port codebook over to macemu_channel so
   * compute_wb_csi can run the PMI search. We reuse OAI's init_DL_MIMO_codebook
   * output directly — no re-derivation of the Type-I spec equations. */
  if (mac->config[0].pmi_list.num_pm_idx > 0 && pp->N1 * pp->N2 * pp->XP > 1) {
    macemu_channel_set_pmi_codebook(&mac->config[0].pmi_list,
                                     mac->precoding_matrix_size,
                                     macemu_chan.max_dl_mimo_layers,
                                     pp->N1, pp->N2);
  }

  /* Assert numerology matches channel model assumptions.
   * numb_slots_frame: 10=μ0(15kHz), 20=μ1(30kHz), 40=μ2(60kHz), 80=μ3(120kHz) */
  int slots_per_frame = mac->frame_structure.numb_slots_frame;
  double scs_from_frame = 15000.0 * (slots_per_frame / 10);
  AssertFatal(scs_from_frame == macemu_chan.scs_hz,
              "[MACEMU] Numerology mismatch: gNB has %d slots/frame (SCS=%.0f Hz) "
              "but channel model configured for SCS=%.0f Hz\n",
              slots_per_frame, scs_from_frame, macemu_chan.scs_hz);

  /* Start the slot clock thread with RT priority + CPU affinity.
   * The slot thread must wake every 500us — RT scheduling prevents
   * preemption by normal processes, and CPU pinning avoids migration. */
  pthread_attr_t attr;
  pthread_attr_init(&attr);
  struct sched_param sp = {.sched_priority = 99};
  pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
  pthread_attr_setschedparam(&attr, &sp);
  pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);

  int ret = pthread_create(&macemu_gnb_thread, &attr, macemu_gnb_slot_thread, NULL);
  if (ret != 0) {
    LOG_W(MAC, "[MACEMU] SCHED_FIFO failed (%d), falling back to default scheduler\n", ret);
    ret = pthread_create(&macemu_gnb_thread, NULL, macemu_gnb_slot_thread, NULL);
  }
  AssertFatal(ret == 0, "[MACEMU] Failed to create gNB slot thread: %d\n", ret);
  pthread_attr_destroy(&attr);
  pthread_setname_np(macemu_gnb_thread, "macemu_gnb");

  /* Pin macemu thread EXCLUSIVELY to a CPU, then remove that CPU from the
   * process-wide affinity so all other threads (Tpool, RLC, PDCP, RRC, ...)
   * can never land on it.
   *
   * CPU selection: MACEMU_SLOT_CPU env var picks an explicit core (must be in
   * the container's cpuset). On heterogeneous CPUs (e.g. ARM big.LITTLE) this
   * lets the operator point macemu at a prime core while the rest of the
   * stack uses the lower cores. Falls back to the highest-numbered CPU in the
   * container cpuset, keeping CPU 0 available for OS and core-network workers
   * that commonly pin themselves there. */
  cpu_set_t allowed;
  CPU_ZERO(&allowed);
  sched_getaffinity(0, sizeof(allowed), &allowed);
  int pin_cpu = -1;
  const char *slot_cpu_env = getenv("MACEMU_SLOT_CPU");
  if (slot_cpu_env && *slot_cpu_env) {
    int requested = atoi(slot_cpu_env);
    if (requested >= 0 && requested < CPU_SETSIZE && CPU_ISSET(requested, &allowed)) {
      pin_cpu = requested;
      LOG_I(MAC, "[MACEMU] MACEMU_SLOT_CPU=%d honored\n", requested);
    } else {
      LOG_W(MAC, "[MACEMU] MACEMU_SLOT_CPU=%s not in container cpuset, "
                 "falling back to highest available\n", slot_cpu_env);
    }
  }
  if (pin_cpu < 0) {
    for (int c = CPU_SETSIZE - 1; c >= 0; c--) {
      if (CPU_ISSET(c, &allowed)) { pin_cpu = c; break; }
    }
  }
  if (pin_cpu >= 0) {
    /* Pin macemu thread to its dedicated core */
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(pin_cpu, &cpuset);
    ret = pthread_setaffinity_np(macemu_gnb_thread, sizeof(cpuset), &cpuset);
    if (ret != 0) {
      LOG_W(MAC, "[MACEMU] CPU affinity to core %d failed (%d), thread will float\n", pin_cpu, ret);
    } else {
      LOG_I(MAC, "[MACEMU] gNB slot thread: SCHED_FIFO prio 99, EXCLUSIVELY pinned to CPU %d\n", pin_cpu);
      /* Remove macemu's core from process-wide affinity so no other
       * thread (Tpool prio 97-98, RRC, NGAP, GTP, etc.) can use it */
      CPU_CLR(pin_cpu, &allowed);
      if (CPU_COUNT(&allowed) > 0) {
        sched_setaffinity(0, sizeof(allowed), &allowed);
        LOG_I(MAC, "[MACEMU] Other threads restricted to CPUs excluding %d\n", pin_cpu);
      }
    }
  } else {
    LOG_W(MAC, "[MACEMU] No CPUs in allowed set, thread will float\n");
  }

  /* Start the CQI worker (offloads per-UE EESM CQI computation from the slot
   * thread so the all-UEs-at-once CSI-RS event doesn't spike slot lateness). */
  macemu_cqi_worker_init();

  /* Start the BLER worker — same pattern as CQI worker, for HARQ ACK
   * block_error decisions. Pin via MACEMU_BLER_CPU env var. */
  macemu_bler_worker_init();

  LOG_I(MAC, "[MACEMU] gNB MAC emulator initialized\n");
}

void macemu_gnb_stop(void)
{
  LOG_I(MAC, "[MACEMU] Stopping gNB MAC emulator\n");
  macemu_cqi_worker_stop();
  macemu_bler_worker_stop();
  pthread_join(macemu_gnb_thread, NULL);
  macemu_channel_free_cdl_states();
  if (gnb_rx_sock >= 0)
    close(gnb_rx_sock);
  LOG_I(MAC, "[MACEMU] gNB MAC emulator stopped\n");
}
