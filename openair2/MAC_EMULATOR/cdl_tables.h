/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * 3GPP TR 38.901 CDL cluster tables (CDL-A..E).
 *
 * Pure data + lookup. No channel math here — see cdl_channel.c
 * for the generator that turns these tables into H[n_rx, n_tx] per slot.
 *
 * Spec ref: 38.901 v17.0.0 §7.7.1, Tables 7.7.1-1..5.
 */

#ifndef MACEMU_CDL_TABLES_H
#define MACEMU_CDL_TABLES_H

/* One cluster row from a CDL table. Angles in degrees, delay normalized
 * (multiply by delay_spread_ns to get physical delay), power in dB. */
typedef struct {
  double delay_norm; /* normalized delay tau_n / DS */
  double power_db;   /* cluster power in dB (relative to total = 0 dB) */
  double aod_deg;    /* azimuth of departure (gNB side) */
  double aoa_deg;    /* azimuth of arrival (UE side) */
  double zod_deg;    /* zenith of departure (gNB side) */
  double zoa_deg;    /* zenith of arrival (UE side) */
} cdl_cluster_t;

/* CDL profile metadata + cluster array. */
typedef struct {
  const char *name;             /* "CDL-A".."CDL-E" */
  int n_clusters;
  const cdl_cluster_t *clusters;
  int los_idx;                  /* index of LOS cluster (D/E); -1 for NLOS profiles A/B/C */
  double k_factor_db;           /* LOS K-factor (D/E only; 0 for NLOS) */
  /* Per-cluster angle spreads, used by the 20-sub-ray expansion in
   * macemu_cdl_state_init: each cluster is split into 20 rays at
   * AoD/AoA ± c_asd_deg / c_asa_deg · α_m (38.901 Table 7.5-3 offsets).
   * Values from Table 7.7.1 columns C_ASD / C_ASA per profile. */
  double c_asd_deg;
  double c_asa_deg;
} cdl_table_t;

/* Lookup table for a CDL profile letter (case-insensitive).
 * Returns NULL if the profile is not implemented. */
const cdl_table_t *macemu_cdl_table(char profile);

#endif /* MACEMU_CDL_TABLES_H */
