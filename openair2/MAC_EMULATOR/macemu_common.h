/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * MAC Emulator (macemu) — shared definitions
 *
 * Bypasses PHY/L1 entirely, connecting gNB MAC and UE MAC
 * directly via UDP with a lightweight wire protocol.
 */

#ifndef MACEMU_COMMON_H
#define MACEMU_COMMON_H

#include <stdint.h>

/* Wire protocol message types */
enum macemu_msg_type {
  MACEMU_MSG_DL_SSB   = 0, /* gNB->UE: SSB (MIB payload) */
  MACEMU_MSG_DL_DCI   = 1, /* gNB->UE: DCI from PDCCH */
  MACEMU_MSG_DL_DATA  = 2, /* gNB->UE: PDSCH MAC PDU */
  MACEMU_MSG_UL_PRACH = 3, /* UE->gNB: RACH preamble */
  MACEMU_MSG_UL_DATA  = 4, /* UE->gNB: PUSCH MAC PDU */
  MACEMU_MSG_UL_UCI   = 5, /* UE->gNB: HARQ ACK/NACK, SR */
  MACEMU_MSG_SLOT_TICK = 6, /* gNB->UE: slot timing (event-driven UEs) */
  MACEMU_MSG_DL_SRS_CONFIG = 7, /* gNB->UE: SRS scheduling params from UL_tti_req */
  MACEMU_MSG_UL_SRS   = 8, /* UE->gNB: SRS channel report */
  MACEMU_MSG_DL_MEAS_IND = 9, /* gNB->UE: synthesized L1 CSI measurement (CQI/RI/RSRP) */
};

/* Common message header — all messages start with this */
typedef struct {
  uint8_t  msg_type;     /* macemu_msg_type */
  uint8_t  ue_id;        /* UE index (for multi-UE), 0xFF = broadcast */
  uint16_t frame;
  uint8_t  slot;
  uint8_t  reserved;
  uint16_t payload_len;  /* bytes following this header */
} __attribute__((packed)) macemu_msg_hdr_t;

/* --- DL messages (gNB -> UE) --- */

/* SSB: carries MIB for cell acquisition */
typedef struct {
  macemu_msg_hdr_t hdr;
  uint16_t cell_id;
  uint8_t  ssb_index;
  uint16_t ssb_start_subcarrier;
  int16_t  ssb_offset_pointA;
  uint32_t bch_payload;
  uint32_t arfcn_ssb; /* absoluteFrequencySSB — the UE RRC stores it and uses
                       * it in security key derivations (KgNB horizontal /
                       * vertical), so it must match the gNB's value */
} __attribute__((packed)) macemu_dl_ssb_t;

/* DCI: carries one DCI from PDCCH (DL or UL grant) */
typedef struct {
  macemu_msg_hdr_t hdr;
  uint16_t rnti;
  uint8_t  payload_size_bits;
  uint8_t  payload[8]; /* DCI_PAYLOAD_BYTE_LEN */
  uint16_t n_CCE;      /* CCE index */
  uint16_t N_CCE;      /* total CCEs in coreset */
  uint8_t  coreset_type;
  int32_t  ss_type;    /* search space type */
  uint16_t cset_start;
  uint8_t  is_ul;      /* 1 = UL DCI (from UL_dci_req), 0 = DL DCI */
  uint8_t  dci_format; /* NFAPI_NR_FORMAT_0_0_AND_1_0 or NFAPI_NR_FORMAT_0_1_AND_1_1 */
} __attribute__((packed)) macemu_dl_dci_t;

/* PDSCH data: carries one transport block */
typedef struct {
  macemu_msg_hdr_t hdr;
  uint16_t rnti;
  uint16_t pdu_index; /* matches DL_req PDSCH pduIndex, for cross-ref */
  uint32_t tb_size;
  uint8_t  mcs;       /* MCS index (0..28) — for channel model */
  uint8_t  mcs_table; /* MCS table (0=table1, 1=qam256, 2=qam64LowSE) */
  uint16_t rb_start;  /* first PRB of the allocation */
  uint16_t rb_size;   /* number of PRBs */
  /* followed by tb_size bytes of MAC PDU (flexible array) */
  uint8_t  data[];
} __attribute__((packed)) macemu_dl_data_t;

/* Synthesized L1 measurement, sent in response to gNB MAC scheduling a CSI-RS
 * via FAPI. macemu does no PHY, so the channel model computes CQI/RSRP at the
 * gNB stub and ships them to the UE stub; the UE then injects this into the
 * normal FAPI MEAS_IND path so the existing OAI CSI report packer picks it up
 * at the configured periodic instance. Table 1 only — receiver AssertFatals
 * if cqi_table != 0. */
typedef struct {
  macemu_msg_hdr_t hdr;
  uint8_t  cqi;        /* [0,15] for Table 1 */
  uint8_t  ri;         /* rank indicator (0-based; 1-port BWP → 0, rank-2 → 1) */
  int16_t  rsrp_dBm;
  uint8_t  cqi_table;  /* 0 = NR_CSI_ReportConfig__cqi_Table_table1; others AssertFatal */
  uint8_t  pmi_x1;     /* PMI wideband i1 component, packed per OAI's
                        * gNB_scheduler_primitives.c:196-202 bit layout
                        * (i13 LSB, then i12, then i11 MSB). 0 = identity. */
  uint8_t  pmi_x2;     /* PMI wideband i2 component. */
  uint8_t  reserved1;
} __attribute__((packed)) macemu_dl_meas_ind_t;

/* --- UL messages (UE -> gNB) --- */

/* PRACH: carries preamble info for RA */
typedef struct {
  macemu_msg_hdr_t hdr;
  uint8_t  preamble_index;
  uint8_t  start_symbol;   /* PRACH occasion start symbol (s_id for RA-RNTI) */
  uint8_t  freq_index;     /* FDM index (f_id for RA-RNTI) */
  uint16_t timing_advance;
  uint32_t preamble_power;
} __attribute__((packed)) macemu_ul_prach_t;

/* PUSCH data: carries one UL transport block */
typedef struct {
  macemu_msg_hdr_t hdr;
  uint16_t rnti;
  uint8_t  harq_id;
  uint8_t  mcs;        /* MCS index (0..28) — for channel model */
  uint16_t rb_start;   /* first PRB of the allocation */
  uint16_t rb_size;    /* number of PRBs */
  int16_t  tx_power;   /* UE PUSCH TX power in dBm (from power control) */
  uint16_t reserved2;
  uint32_t pdu_length;
  /* followed by pdu_length bytes of MAC PDU */
  uint8_t  data[];
} __attribute__((packed)) macemu_ul_data_t;

/* UCI: the raw PUCCH content as transmitted — exactly what a real PHY
 * receives over the air.  The UE does not label the UCI; the gNB side
 * decodes its meaning the way a real PUCCH receiver does, keyed on the
 * expected-content fields of the UL_TTI.req PUCCH PDU it scheduled
 * (sr_flag / bit_len_harq / bit_len_csi_part1):
 *   - format 0:    the UCI rides on the cyclic-shift choice (fmt0_mcs);
 *   - format 2-4:  payload carries the packed HARQ | SR | CSI Part 1 bits.
 * pucch_format 0xFF marks UCI multiplexed on PUSCH (no PUCCH transmitted);
 * the gNB only applies the PUCCH power-control feed for those. */
#define MACEMU_UCI_ON_PUSCH 0xFF
typedef struct {
  macemu_msg_hdr_t hdr;
  uint16_t rnti;
  uint8_t  pucch_format;   /* 0-4, or MACEMU_UCI_ON_PUSCH */
  uint8_t  fmt0_mcs;       /* format 0: transmitted cyclic-shift index */
  uint16_t n_bit;          /* total UCI bits in payload (format >= 2) */
  uint64_t payload;        /* raw UCI bits: HARQ (LSBs) | SR | CSI Part 1 */
} __attribute__((packed)) macemu_ul_uci_t;

/* SRS config: gNB-side parameters the UE needs to construct the channel matrix.
 * Sent by the gNB every time SRS is scheduled (no caching — each SRS instance
 * is a self-contained config→response pair). */
typedef struct {
  macemu_msg_hdr_t hdr;
  uint16_t rnti;
  uint16_t num_gnb_antenna_elements; /* Ng: gNB RX antennas */
  uint16_t srs_bandwidth_size;       /* num PRGs (= m_SRS[c_SRS]) */
  uint16_t prg_size;                 /* PRG size in RBs */
  uint8_t  iq_representation;        /* 0=c8_t(2B), 1=c16_t(4B) */
  uint8_t  srs_usage;               /* 0=beamMgmt, 1=codebook, 2=nonCodebook, 3=antSwitch */
  uint8_t  report_type;             /* 1 for codebook/beamMgmt */
  uint8_t  num_ue_srs_ports;        /* Nu: total UE SRS antenna ports */
  uint8_t  comb_size;               /* 0=K_TC=2 (6 sc/PRB), 1=K_TC=4 (3 sc/PRB) */
  uint16_t srs_start_rb;            /* absolute starting RB of SRS bandwidth */
} __attribute__((packed)) macemu_dl_srs_config_t;

/* SRS channel report: UE→gNB response carrying the channel IQ matrix.
 * Matrix dimensions come from the SRS config message for this instance
 * (both sides know them — gNB from its UL_tti_req, UE from the config msg).
 * Layout: H[uI*Ng*Np + gI*Np + pI], element size from iq_representation. */
typedef struct {
  macemu_msg_hdr_t hdr;
  uint16_t rnti;
  uint16_t timing_advance;           /* 0 = perfect timing */
  uint8_t  channel_matrix[];         /* Nu * Ng * Np entries */
} __attribute__((packed)) macemu_ul_srs_t;

/* UDP port assignment */
#define MACEMU_UE_PORT_BASE 3611
#define MACEMU_GNB_RX_PORT  3610

/* Maximum UDP message size (header + payload).
 * SISO MCS28 NPRB=106: ~12 KB. Rank-2 doubles TBS: ~24 KB. Rank-4 (future):
 * ~48 KB. 256QAM (mcs_table=2) extends by 33%. 65 KB sized to fit all of:
 * rank-4 × 256QAM × NPRB=106 PUSCH PDUs and stay under the IPv4 UDP cap.
 *
 * History: 16 KB silently dropped rank-2 wideband PUSCH at the UE side
 * (line "if (total <= MACEMU_MAX_MSG_SIZE)" with no else), which caused
 * RLC max-retx → UE segfault during RLF handling. */
#define MACEMU_MAX_MSG_SIZE 65000

/* Maximum UEs supported. Matched to OAI's MAX_MOBILES_PER_GNB so the macemu
 * rnti_map and per-UE arrays don't fill before OAI's allocator caps out. */
#define MACEMU_MAX_UES 128

/* Broadcast UE ID (SSB, SIB go to all UEs) */
#define MACEMU_UE_ID_BROADCAST 0xFF

/* UDP multicast for broadcast messages (SSB, SIB, RA-RNTI).
 * One sendto reaches all UEs — scales to any number of UEs
 * without per-UE syscall overhead. */
#define MACEMU_MCAST_ADDR "239.0.77.1"
#define MACEMU_MCAST_PORT 3609

#endif /* MACEMU_COMMON_H */
