/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * MAC Emulator — channel YAML configuration parser
 *
 * Parses macemu-channel.yaml into macemu_chan state.
 * Separated from macemu_channel.c to keep channel logic clean.
 */

#include "macemu_channel.h"
#include "common/utils/LOG/log.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include <yaml.h>

/* ---- YAML helpers ---- */

static bool next_event(yaml_parser_t *parser, yaml_event_t *event)
{
  if (!yaml_parser_parse(parser, event))
    return false;
  return event->type != YAML_STREAM_END_EVENT;
}

static void skip_value(yaml_parser_t *parser)
{
  yaml_event_t ev;
  int depth = 0;
  while (next_event(parser, &ev)) {
    yaml_event_type_t t = ev.type;
    yaml_event_delete(&ev);
    if (t == YAML_MAPPING_START_EVENT || t == YAML_SEQUENCE_START_EVENT)
      depth++;
    else if (t == YAML_MAPPING_END_EVENT || t == YAML_SEQUENCE_END_EVENT) {
      if (--depth == 0) return;
    } else if (depth == 0)
      return;
  }
}

static bool read_scalar(yaml_parser_t *parser, char *buf, int bufsize)
{
  yaml_event_t ev;
  if (!next_event(parser, &ev)) return false;
  if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); return false; }
  strncpy(buf, (const char *)ev.data.scalar.value, bufsize - 1);
  buf[bufsize - 1] = '\0';
  yaml_event_delete(&ev);
  return true;
}

/* Box-Muller: N(0,1) from two U(0,1), thread-safe via explicit state */
static double randn(uint32_t *rng)
{
  double u1 = macemu_xorshift_uniform(rng);
  double u2 = macemu_xorshift_uniform(rng);
  if (u1 < 1e-15) u1 = 1e-15;
  return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* ---- Section parsers ---- */

static int parse_gnb(yaml_parser_t *parser)
{
  yaml_event_t ev;
  if (!next_event(parser, &ev)) return -1;
  if (ev.type != YAML_MAPPING_START_EVENT) { yaml_event_delete(&ev); return -1; }
  yaml_event_delete(&ev);

  char v[64];
  while (next_event(parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    const char *key = (const char *)ev.data.scalar.value;

    if (strcmp(key, "tx_power_dbm") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) macemu_chan.gnb.tx_power_dbm = strtod(v, NULL);
    } else if (strcmp(key, "antenna_gain_dbi") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) macemu_chan.gnb.antenna_gain_dbi = strtod(v, NULL);
    } else if (strcmp(key, "noise_figure_db") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) macemu_chan.gnb.noise_figure_db = strtod(v, NULL);
    } else {
      yaml_event_delete(&ev); skip_value(parser);
    }
  }
  LOG_I(MAC, "[MACEMU CHAN] gNB: P_tx=%.0f dBm, G=%.0f dBi, NF=%.0f dB\n",
        macemu_chan.gnb.tx_power_dbm, macemu_chan.gnb.antenna_gain_dbi,
        macemu_chan.gnb.noise_figure_db);
  return 0;
}

static int parse_ue_defaults(yaml_parser_t *parser)
{
  yaml_event_t ev;
  if (!next_event(parser, &ev)) return -1;
  if (ev.type != YAML_MAPPING_START_EVENT) { yaml_event_delete(&ev); return -1; }
  yaml_event_delete(&ev);

  char v[64];
  while (next_event(parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    const char *key = (const char *)ev.data.scalar.value;

    if (strcmp(key, "noise_figure_db") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) macemu_chan.ue_noise_figure_db = strtod(v, NULL);
    } else if (strcmp(key, "antenna_gain_dbi") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) macemu_chan.ue_antenna_gain_dbi = strtod(v, NULL);
    } else {
      yaml_event_delete(&ev); skip_value(parser);
    }
  }
  LOG_I(MAC, "[MACEMU CHAN] UE defaults: NF=%.0f dB, G=%.0f dBi\n",
        macemu_chan.ue_noise_figure_db, macemu_chan.ue_antenna_gain_dbi);
  return 0;
}

static int parse_one_pl_model(yaml_parser_t *parser, const char *name)
{
  if (macemu_chan.num_pl_models >= MACEMU_MAX_PL_MODELS) {
    LOG_E(MAC, "[MACEMU CHAN] Too many pathloss models\n"); return -1;
  }
  macemu_pathloss_model_t *m = &macemu_chan.pl_models[macemu_chan.num_pl_models];
  memset(m, 0, sizeof(*m));
  snprintf(m->name, MACEMU_MAX_NAME, "%s", name);
  m->h_bs = 10.0; /* default: 10m for UMi, overridable */
  m->h_ut = 1.5;  /* default: 1.5m */

  yaml_event_t ev;
  char v[64];
  while (next_event(parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    const char *key = (const char *)ev.data.scalar.value;

    if (strcmp(key, "type") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) {
        if (strcmp(v, "free_space") == 0) m->type = MACEMU_PL_FREE_SPACE;
        else if (strcmp(v, "fixed") == 0) m->type = MACEMU_PL_FIXED;
        else if (strcmp(v, "umi_los") == 0) m->type = MACEMU_PL_UMI_LOS;
        else if (strcmp(v, "umi_nlos") == 0) m->type = MACEMU_PL_UMI_NLOS;
        else if (strcmp(v, "uma_los") == 0) { m->type = MACEMU_PL_UMA_LOS; m->h_bs = 25.0; }
        else if (strcmp(v, "uma_nlos") == 0) { m->type = MACEMU_PL_UMA_NLOS; m->h_bs = 25.0; }
        else LOG_W(MAC, "[MACEMU CHAN] Unknown PL type '%s'\n", v);
      }
    } else if (strcmp(key, "frequency_ghz") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) m->frequency_ghz = strtod(v, NULL);
    } else if (strcmp(key, "fixed_db") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) m->fixed_db = strtod(v, NULL);
    } else if (strcmp(key, "h_bs") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) m->h_bs = strtod(v, NULL);
    } else if (strcmp(key, "h_ut") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) m->h_ut = strtod(v, NULL);
    } else {
      yaml_event_delete(&ev); skip_value(parser);
    }
  }
  macemu_chan.num_pl_models++;
  LOG_I(MAC, "[MACEMU CHAN] PL model '%s': type=%d freq=%.1f GHz h_bs=%.1f h_ut=%.1f\n",
        m->name, m->type, m->frequency_ghz, m->h_bs, m->h_ut);
  return 0;
}

static int parse_pathloss_models(yaml_parser_t *parser)
{
  yaml_event_t ev;
  if (!next_event(parser, &ev)) return -1;
  if (ev.type != YAML_MAPPING_START_EVENT) { yaml_event_delete(&ev); return -1; }
  yaml_event_delete(&ev);

  while (next_event(parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    char name[MACEMU_MAX_NAME];
    strncpy(name, (const char *)ev.data.scalar.value, MACEMU_MAX_NAME - 1);
    name[MACEMU_MAX_NAME - 1] = '\0';
    yaml_event_delete(&ev);

    if (!next_event(parser, &ev)) return -1;
    if (ev.type != YAML_MAPPING_START_EVENT) { yaml_event_delete(&ev); continue; }
    yaml_event_delete(&ev);
    if (parse_one_pl_model(parser, name) < 0) return -1;
  }
  return 0;
}

static int parse_one_fading_profile(yaml_parser_t *parser, const char *name)
{
  if (macemu_chan.num_fading_profiles >= MACEMU_MAX_FADING_PROFILES) {
    LOG_E(MAC, "[MACEMU CHAN] Too many fading profiles\n"); return -1;
  }
  macemu_fading_profile_t *fp = &macemu_chan.fading_profiles[macemu_chan.num_fading_profiles];
  memset(fp, 0, sizeof(*fp));
  snprintf(fp->name, MACEMU_MAX_NAME, "%s", name);

  yaml_event_t ev;
  char v[64];
  while (next_event(parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    const char *key = (const char *)ev.data.scalar.value;

    if (strcmp(key, "type") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) {
        if (strcmp(v, "tdl") == 0) fp->is_cdl = 0;
        else if (strcmp(v, "cdl") == 0) fp->is_cdl = 1;
        else LOG_W(MAC, "[MACEMU CHAN] Unknown fading type '%s' (supported: tdl, cdl)\n", v);
      }
    } else if (strcmp(key, "tap_profile") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) {
        fp->tap_profile = macemu_find_tap_profile(v);
        if (!fp->tap_profile)
          LOG_E(MAC, "[MACEMU CHAN] Unknown tap_profile '%s'\n", v);
      }
    } else if (strcmp(key, "doppler_hz") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) fp->doppler_hz = strtod(v, NULL);
    } else if (strcmp(key, "channel_seed") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) fp->channel_seed = (uint32_t)strtoul(v, NULL, 0);
    } else if (strcmp(key, "cdl_profile") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) {
        char c = v[0];
        if (c >= 'a' && c <= 'e') c -= 32;
        if (c >= 'A' && c <= 'E') fp->cdl_profile = c;
        else LOG_E(MAC, "[MACEMU CHAN] Invalid cdl_profile '%s' (must be A..E)\n", v);
      }
    } else if (strcmp(key, "delay_spread_ns") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) fp->delay_spread_ns = strtod(v, NULL);
    } else if (strcmp(key, "intermittent") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v)))
        fp->intermittent = (strcmp(v, "true") == 0 || strcmp(v, "1") == 0);
    } else if (strcmp(key, "pause_beta") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) fp->pause_beta = strtod(v, NULL);
    } else if (strcmp(key, "pause_min_s") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) fp->pause_min_s = strtod(v, NULL);
    } else if (strcmp(key, "pause_max_s") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) fp->pause_max_s = strtod(v, NULL);
    } else if (strcmp(key, "move_mean_s") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) fp->move_mean_s = strtod(v, NULL);
    } else if (strcmp(key, "pause_doppler_hz") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) fp->pause_doppler_hz = strtod(v, NULL);
    } else {
      yaml_event_delete(&ev); skip_value(parser);
    }
  }
  if (fp->is_cdl) {
    if (!fp->cdl_profile) {
      LOG_E(MAC, "[MACEMU CHAN] Fading profile '%s': type=cdl requires cdl_profile (A..E)\n", fp->name);
      return -1;
    }
    if (fp->delay_spread_ns <= 0) {
      LOG_E(MAC, "[MACEMU CHAN] Fading profile '%s': type=cdl requires delay_spread_ns > 0\n", fp->name);
      return -1;
    }
  }
  macemu_chan.num_fading_profiles++;
  if (fp->is_cdl)
    LOG_I(MAC, "[MACEMU CHAN] Fading profile '%s': CDL-%c delay_spread=%.0f ns doppler=%.1f Hz\n",
          fp->name, fp->cdl_profile, fp->delay_spread_ns, fp->doppler_hz);
  else
    LOG_I(MAC, "[MACEMU CHAN] Fading profile '%s': tap=%s doppler=%.1f Hz\n",
          fp->name, fp->tap_profile ? fp->tap_profile->name : "none", fp->doppler_hz);
  return 0;
}

static int parse_fading_profiles(yaml_parser_t *parser)
{
  yaml_event_t ev;
  if (!next_event(parser, &ev)) return -1;
  if (ev.type != YAML_MAPPING_START_EVENT) { yaml_event_delete(&ev); return -1; }
  yaml_event_delete(&ev);

  while (next_event(parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    char name[MACEMU_MAX_NAME];
    strncpy(name, (const char *)ev.data.scalar.value, MACEMU_MAX_NAME - 1);
    name[MACEMU_MAX_NAME - 1] = '\0';
    yaml_event_delete(&ev);

    if (!next_event(parser, &ev)) return -1;
    if (ev.type != YAML_MAPPING_START_EVENT) { yaml_event_delete(&ev); continue; }
    yaml_event_delete(&ev);
    if (parse_one_fading_profile(parser, name) < 0) return -1;
  }
  return 0;
}

/* ---- Radio profiles (hardware mismatch) ---- */

static int parse_one_radio_profile(yaml_parser_t *parser, const char *name)
{
  if (macemu_chan.num_radio_profiles >= MACEMU_MAX_RADIO_PROFILES) {
    LOG_W(MAC, "[MACEMU CHAN] Too many radio profiles, ignoring '%s'\n", name);
    skip_value(parser);
    return 0;
  }
  macemu_radio_profile_t *rp = &macemu_chan.radio_profiles[macemu_chan.num_radio_profiles];
  memset(rp, 0, sizeof(*rp));
  snprintf(rp->name, sizeof(rp->name), "%s", name);

  yaml_event_t ev;
  char v[64];
  while (next_event(parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    const char *key = (const char *)ev.data.scalar.value;

    if (strcmp(key, "bler_floor") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) rp->bler_floor = strtod(v, NULL);
    } else if (strcmp(key, "mcs_shift_slope_db") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) rp->mcs_shift_slope_db = strtod(v, NULL);
    } else if (strcmp(key, "pucch_dtx_window_ns") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) rp->pucch_dtx_window_ns = strtod(v, NULL);
    } else if (strcmp(key, "pucch_dtx_sigma_ns") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) rp->pucch_dtx_sigma_ns = strtod(v, NULL);
    } else if (strcmp(key, "pucch_dtx_tcorr_ms") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) rp->pucch_dtx_tcorr_ms = strtod(v, NULL);
    } else if (strcmp(key, "tracking_sigma_db_per_hz") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) rp->tracking_sigma_db_per_hz = strtod(v, NULL);
    } else {
      yaml_event_delete(&ev); skip_value(parser);
    }
  }

  if (rp->bler_floor < 0.0 || rp->bler_floor >= 1.0) {
    LOG_W(MAC, "[MACEMU CHAN] radio profile '%s': bler_floor %.3g out of [0,1), clamping\n",
          rp->name, rp->bler_floor);
    rp->bler_floor = rp->bler_floor < 0.0 ? 0.0 : 0.999;
  }
  macemu_chan.num_radio_profiles++;
  LOG_I(MAC, "[MACEMU CHAN] Radio profile '%s': bler_floor=%.2e, slope=%.3f dB/MCS, "
        "pucch_dtx[W=%.0fns sigma=%.0fns]\n",
        rp->name, rp->bler_floor, rp->mcs_shift_slope_db,
        rp->pucch_dtx_window_ns, rp->pucch_dtx_sigma_ns);
  return 0;
}

static int parse_radio_profiles(yaml_parser_t *parser)
{
  yaml_event_t ev;
  if (!next_event(parser, &ev)) return -1;
  if (ev.type != YAML_MAPPING_START_EVENT) { yaml_event_delete(&ev); return -1; }
  yaml_event_delete(&ev);

  while (next_event(parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    char name[MACEMU_MAX_NAME];
    strncpy(name, (const char *)ev.data.scalar.value, MACEMU_MAX_NAME - 1);
    name[MACEMU_MAX_NAME - 1] = '\0';
    yaml_event_delete(&ev);

    if (!next_event(parser, &ev)) return -1;
    if (ev.type != YAML_MAPPING_START_EVENT) { yaml_event_delete(&ev); continue; }
    yaml_event_delete(&ev);
    if (parse_one_radio_profile(parser, name) < 0) return -1;
  }
  return 0;
}

static const macemu_radio_profile_t *find_radio_profile(const char *name)
{
  if (!name || !name[0]) return NULL;
  for (int i = 0; i < macemu_chan.num_radio_profiles; i++)
    if (strcmp(macemu_chan.radio_profiles[i].name, name) == 0)
      return &macemu_chan.radio_profiles[i];
  return NULL;
}

/* Look up by name */
static const macemu_pathloss_model_t *find_pl_model(const char *name)
{
  if (!name || !name[0]) return NULL;
  for (int i = 0; i < macemu_chan.num_pl_models; i++)
    if (strcmp(macemu_chan.pl_models[i].name, name) == 0) return &macemu_chan.pl_models[i];
  return NULL;
}

static const macemu_fading_profile_t *find_fading_profile(const char *name)
{
  if (!name || !name[0]) return NULL;
  for (int i = 0; i < macemu_chan.num_fading_profiles; i++)
    if (strcmp(macemu_chan.fading_profiles[i].name, name) == 0) return &macemu_chan.fading_profiles[i];
  return NULL;
}

/* Compute path loss from model and distance.
 * 3GPP TR 38.901 Table 7.4.1-1 (simplified, valid ranges noted). */
static double compute_pathloss(const macemu_pathloss_model_t *m, double distance_m)
{
  /* FIXED PL doesn't depend on distance — handle it before the d<=0 short-circuit
   * so configs without an explicit distance_m field still get the right PL. */
  if (m->type == MACEMU_PL_FIXED)
    return m->fixed_db;
  if (distance_m <= 0) return 0;
  double d = distance_m;
  double fc = m->frequency_ghz;
  double h_bs = m->h_bs;
  double h_ut = m->h_ut;

  switch (m->type) {
    case MACEMU_PL_FREE_SPACE:
      return 32.4 + 20.0 * log10(d) + 20.0 * log10(fc);

    case MACEMU_PL_FIXED:
      return m->fixed_db; /* unreachable — handled above */

    case MACEMU_PL_UMI_LOS: {
      /* 3GPP TR 38.901 Table 7.4.1-1, UMi-Street Canyon LOS
       * PL = 32.4 + 21*log10(d_3D) + 20*log10(fc)
       * Valid: 10m <= d_2D <= 5000m, 1.5m <= h_UT <= 22.5m, h_BS=10m */
      double d_3d = sqrt(d * d + (h_bs - h_ut) * (h_bs - h_ut));
      return 32.4 + 21.0 * log10(d_3d) + 20.0 * log10(fc);
    }

    case MACEMU_PL_UMI_NLOS: {
      /* 3GPP TR 38.901 Table 7.4.1-1, UMi-Street Canyon NLOS
       * PL = 35.3*log10(d_3D) + 22.4 + 21.3*log10(fc) - 0.3*(h_UT - 1.5)
       * Valid: 10m <= d_2D <= 5000m */
      double d_3d = sqrt(d * d + (h_bs - h_ut) * (h_bs - h_ut));
      double pl_nlos = 35.3 * log10(d_3d) + 22.4 + 21.3 * log10(fc) - 0.3 * (h_ut - 1.5);
      /* Per spec, PL_NLOS = max(PL_LOS, PL_NLOS) */
      double pl_los = 32.4 + 21.0 * log10(d_3d) + 20.0 * log10(fc);
      return (pl_nlos > pl_los) ? pl_nlos : pl_los;
    }

    case MACEMU_PL_UMA_LOS: {
      /* 3GPP TR 38.901 Table 7.4.1-1, UMa LOS
       * PL1 = 28.0 + 22*log10(d_3D) + 20*log10(fc)  for d_2D <= d_BP
       * PL2 = 28.0 + 40*log10(d_3D) + 20*log10(fc) - 9*log10((d_BP)^2+(h_BS-h_UT)^2)
       * d_BP = 4 * h'_BS * h'_UT * fc * 1e9 / c   (breakpoint distance)
       * h'_BS = h_BS - 1, h'_UT = h_UT - 1
       * Valid: 10m <= d_2D <= 5000m, h_BS=25m, 1.5m <= h_UT <= 22.5m */
      double h_e_bs = h_bs - 1.0;
      double h_e_ut = h_ut - 1.0;
      double d_3d = sqrt(d * d + (h_bs - h_ut) * (h_bs - h_ut));
      double d_bp = 4.0 * h_e_bs * h_e_ut * fc * 1e9 / 3e8;
      if (d <= d_bp)
        return 28.0 + 22.0 * log10(d_3d) + 20.0 * log10(fc);
      else
        return 28.0 + 40.0 * log10(d_3d) + 20.0 * log10(fc)
               - 9.0 * log10(d_bp * d_bp + (h_bs - h_ut) * (h_bs - h_ut));
    }

    case MACEMU_PL_UMA_NLOS: {
      /* 3GPP TR 38.901 Table 7.4.1-1, UMa NLOS
       * PL = 13.54 + 39.08*log10(d_3D) + 20*log10(fc) - 0.6*(h_UT-1.5)
       * PL_NLOS = max(PL_LOS, PL_NLOS) */
      double h_e_bs = h_bs - 1.0;
      double h_e_ut = h_ut - 1.0;
      double d_3d = sqrt(d * d + (h_bs - h_ut) * (h_bs - h_ut));
      double pl_nlos = 13.54 + 39.08 * log10(d_3d) + 20.0 * log10(fc) - 0.6 * (h_ut - 1.5);
      /* LOS for max() comparison */
      double d_bp = 4.0 * h_e_bs * h_e_ut * fc * 1e9 / 3e8;
      double pl_los = (d <= d_bp)
          ? 28.0 + 22.0 * log10(d_3d) + 20.0 * log10(fc)
          : 28.0 + 40.0 * log10(d_3d) + 20.0 * log10(fc)
            - 9.0 * log10(d_bp * d_bp + (h_bs - h_ut) * (h_bs - h_ut));
      return (pl_nlos > pl_los) ? pl_nlos : pl_los;
    }

    default:
      return 0;
  }
}

/* Compute O2I penetration loss per 3GPP TR 38.901 Sec 7.4.3.
 * PL_O2I = PL_tw + 0.5 * d_indoor + N(0, σ²)
 * d_indoor ~ Uniform(0, 25m), drawn per UE at init. */
static double compute_o2i(macemu_o2i_type_t type, uint32_t *rng)
{
  double pl_tw, sigma;
  switch (type) {
    case MACEMU_O2I_LOW_LOSS:  pl_tw = 5.0;  sigma = 4.4; break;
    case MACEMU_O2I_HIGH_LOSS: pl_tw = 23.0; sigma = 6.5; break;
    default: return 0;
  }
  double d_indoor = macemu_xorshift_uniform(rng) * 25.0; /* U(0, 25) */
  double noise = sigma * randn(rng);
  return pl_tw + 0.5 * d_indoor + noise;
}

static int parse_one_ue_entry(yaml_parser_t *parser)
{
  int ue_ids[MACEMU_MAX_UES], n_ues = 0;
  double distance_m = 0, shadow_std_db = 0, antenna_gain_dbi = macemu_chan.ue_antenna_gain_dbi;
  macemu_o2i_type_t o2i = MACEMU_O2I_NONE;
  char pl_name[MACEMU_MAX_NAME] = {0};
  char fading_name[MACEMU_MAX_NAME] = {0};
  char radio_name[MACEMU_MAX_NAME] = {0};

  yaml_event_t ev;
  char v[64];
  while (next_event(parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    const char *key = (const char *)ev.data.scalar.value;

    if (strcmp(key, "ue_ids") == 0) {
      yaml_event_delete(&ev);
      if (!next_event(parser, &ev)) return -1;
      if (ev.type != YAML_SEQUENCE_START_EVENT) { yaml_event_delete(&ev); skip_value(parser); continue; }
      yaml_event_delete(&ev);
      while (next_event(parser, &ev)) {
        if (ev.type == YAML_SEQUENCE_END_EVENT) { yaml_event_delete(&ev); break; }
        if (ev.type == YAML_SCALAR_EVENT && n_ues < MACEMU_MAX_UES)
          ue_ids[n_ues++] = atoi((const char *)ev.data.scalar.value);
        yaml_event_delete(&ev);
      }
    } else if (strcmp(key, "distance_m") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) distance_m = strtod(v, NULL);
    } else if (strcmp(key, "pathloss_model") == 0) {
      yaml_event_delete(&ev);
      read_scalar(parser, pl_name, sizeof(pl_name));
    } else if (strcmp(key, "fading_profile") == 0) {
      yaml_event_delete(&ev);
      read_scalar(parser, fading_name, sizeof(fading_name));
    } else if (strcmp(key, "radio_profile") == 0) {
      yaml_event_delete(&ev);
      read_scalar(parser, radio_name, sizeof(radio_name));
    } else if (strcmp(key, "shadow_std_db") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) shadow_std_db = strtod(v, NULL);
    } else if (strcmp(key, "antenna_gain_dbi") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) antenna_gain_dbi = strtod(v, NULL);
    } else if (strcmp(key, "o2i") == 0) {
      yaml_event_delete(&ev);
      if (read_scalar(parser, v, sizeof(v))) {
        if (strcmp(v, "low_loss") == 0) o2i = MACEMU_O2I_LOW_LOSS;
        else if (strcmp(v, "high_loss") == 0) o2i = MACEMU_O2I_HIGH_LOSS;
        else if (strcmp(v, "none") == 0) o2i = MACEMU_O2I_NONE;
        else LOG_W(MAC, "[MACEMU CHAN] Unknown o2i type '%s'\n", v);
      }
    } else {
      yaml_event_delete(&ev); skip_value(parser);
    }
  }

  const macemu_pathloss_model_t *plm = find_pl_model(pl_name);
  if (pl_name[0] && !plm)
    LOG_W(MAC, "[MACEMU CHAN] Unknown pathloss_model '%s'\n", pl_name);
  const macemu_fading_profile_t *fp = find_fading_profile(fading_name);
  if (fading_name[0] && !fp)
    LOG_W(MAC, "[MACEMU CHAN] Unknown fading_profile '%s'\n", fading_name);
  const macemu_radio_profile_t *radio = find_radio_profile(radio_name);
  if (radio_name[0] && !radio)
    LOG_W(MAC, "[MACEMU CHAN] Unknown radio_profile '%s'\n", radio_name);

  for (int i = 0; i < n_ues; i++) {
    int id = ue_ids[i];
    if (id < 0 || id >= MACEMU_MAX_UES) {
      LOG_W(MAC, "[MACEMU CHAN] ue_id %d out of range\n", id); continue;
    }

    macemu_ue_channel_t *ue = &macemu_chan.ue_channels[id];
    ue->has_channel = (plm != NULL || fp != NULL || o2i != MACEMU_O2I_NONE);
    ue->pl_model = plm;
    ue->distance_m = distance_m;
    ue->shadow_std_db = shadow_std_db;
    ue->o2i = o2i;
    ue->fading = fp;
    ue->radio = radio;
    ue->antenna_gain_dbi = antenna_gain_dbi;

    double pl = plm ? compute_pathloss(plm, distance_m) : 0;
    uint32_t shadow_rng = 0xABCD0000 + (uint32_t)id;
    if (shadow_rng == 0) shadow_rng = 1;
    ue->shadow_db = (shadow_std_db > 0) ? shadow_std_db * randn(&shadow_rng) : 0;
    ue->o2i_db = compute_o2i(o2i, &shadow_rng);
    ue->pathloss_db = pl + ue->shadow_db + ue->o2i_db;

    LOG_D(MAC, "[MACEMU CHAN] UE %d: d=%.0fm PL=%.1f dB (model=%.1f + shadow=%.1f + o2i=%.1f), "
          "fading=%s, radio=%s, G_ue=%.0f dBi\n",
          id, distance_m, ue->pathloss_db, pl, ue->shadow_db, ue->o2i_db,
          fp ? fp->name : "none", radio ? radio->name : "none", antenna_gain_dbi);
  }
  return 0;
}

static int parse_ues(yaml_parser_t *parser)
{
  yaml_event_t ev;
  if (!next_event(parser, &ev)) return -1;
  if (ev.type != YAML_SEQUENCE_START_EVENT) { yaml_event_delete(&ev); return -1; }
  yaml_event_delete(&ev);

  while (next_event(parser, &ev)) {
    if (ev.type == YAML_SEQUENCE_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type == YAML_MAPPING_START_EVENT) {
      yaml_event_delete(&ev);
      if (parse_one_ue_entry(parser) < 0) return -1;
    } else {
      yaml_event_delete(&ev);
    }
  }
  return 0;
}

/* ---- Public ---- */

int macemu_channel_parse_yaml(const char *yaml_path)
{
  FILE *f = fopen(yaml_path, "r");
  if (!f) {
    LOG_W(MAC, "[MACEMU CHAN] Cannot open '%s' — perfect channel for all UEs\n", yaml_path);
    return 0;
  }

  yaml_parser_t parser;
  if (!yaml_parser_initialize(&parser)) {
    LOG_E(MAC, "[MACEMU CHAN] yaml_parser_initialize failed\n");
    fclose(f);
    return -1;
  }
  yaml_parser_set_input_file(&parser, f);

  yaml_event_t ev;
  while (next_event(&parser, &ev)) {
    yaml_event_type_t t = ev.type;
    yaml_event_delete(&ev);
    if (t == YAML_MAPPING_START_EVENT) break;
  }

  while (next_event(&parser, &ev)) {
    if (ev.type == YAML_MAPPING_END_EVENT) { yaml_event_delete(&ev); break; }
    if (ev.type != YAML_SCALAR_EVENT) { yaml_event_delete(&ev); continue; }
    const char *key = (const char *)ev.data.scalar.value;

    if (strcmp(key, "gnb") == 0) {
      yaml_event_delete(&ev);
      if (parse_gnb(&parser) < 0) goto err;
    } else if (strcmp(key, "ue_defaults") == 0) {
      yaml_event_delete(&ev);
      if (parse_ue_defaults(&parser) < 0) goto err;
    } else if (strcmp(key, "pathloss_models") == 0) {
      yaml_event_delete(&ev);
      if (parse_pathloss_models(&parser) < 0) goto err;
    } else if (strcmp(key, "fading_profiles") == 0) {
      yaml_event_delete(&ev);
      if (parse_fading_profiles(&parser) < 0) goto err;
    } else if (strcmp(key, "radio_profiles") == 0) {
      yaml_event_delete(&ev);
      if (parse_radio_profiles(&parser) < 0) goto err;
    } else if (strcmp(key, "ues") == 0) {
      yaml_event_delete(&ev);
      if (parse_ues(&parser) < 0) goto err;
    } else if (strcmp(key, "bler_params_dir") == 0) {
      yaml_event_delete(&ev);
      char vbuf[256];
      if (read_scalar(&parser, vbuf, sizeof(vbuf)))
        snprintf(macemu_chan.bler_params_dir, sizeof(macemu_chan.bler_params_dir), "%s", vbuf);
    } else if (strcmp(key, "bler_params_dir_ul") == 0) {
      yaml_event_delete(&ev);
      char vbuf[256];
      if (read_scalar(&parser, vbuf, sizeof(vbuf)))
        snprintf(macemu_chan.bler_params_dir_ul, sizeof(macemu_chan.bler_params_dir_ul), "%s", vbuf);
    } else if (strcmp(key, "scs_khz") == 0) {
      yaml_event_delete(&ev);
      char vbuf[64];
      if (read_scalar(&parser, vbuf, sizeof(vbuf)))
        macemu_chan.scs_hz = strtod(vbuf, NULL) * 1000.0;
    } else if (strcmp(key, "pathloss_swing_db") == 0) {
      yaml_event_delete(&ev);
      char vbuf[64];
      if (read_scalar(&parser, vbuf, sizeof(vbuf)))
        macemu_chan.pathloss_swing_db = strtod(vbuf, NULL);
    } else if (strcmp(key, "pathloss_period_s") == 0) {
      yaml_event_delete(&ev);
      char vbuf[64];
      if (read_scalar(&parser, vbuf, sizeof(vbuf)))
        macemu_chan.pathloss_period_s = strtod(vbuf, NULL);
    } else if (strcmp(key, "srs_noise") == 0) {
      yaml_event_delete(&ev);
      char vbuf[64];
      if (read_scalar(&parser, vbuf, sizeof(vbuf))) {
        macemu_chan.srs_noise_enabled = (strcmp(vbuf, "true") == 0 || strcmp(vbuf, "1") == 0);
        LOG_I(MAC, "[MACEMU CHAN] SRS estimation noise: %s\n",
              macemu_chan.srs_noise_enabled ? "enabled" : "disabled");
      }
    } else if (strcmp(key, "srs_single_sample") == 0) {
      yaml_event_delete(&ev);
      char vbuf[64];
      if (read_scalar(&parser, vbuf, sizeof(vbuf))) {
        macemu_chan.srs_single_sample = (strcmp(vbuf, "true") == 0 || strcmp(vbuf, "1") == 0);
        LOG_I(MAC, "[MACEMU CHAN] SRS PRG method: %s\n",
              macemu_chan.srs_single_sample ? "single sample (rfsim-style)" : "geometric mean");
      }
    } else if (strcmp(key, "use_linear_mean_snr") == 0) {
      yaml_event_delete(&ev);
      char vbuf[64];
      if (read_scalar(&parser, vbuf, sizeof(vbuf))) {
        macemu_chan.use_linear_mean_snr = (strcmp(vbuf, "true") == 0 || atoi(vbuf) != 0);
        LOG_I(MAC, "[MACEMU CHAN] SNR_eff mode: %s\n",
              macemu_chan.use_linear_mean_snr ? "linear-mean (no EESM β)" : "EESM with Lagen β");
      }
    } else if (strcmp(key, "reciprocity_alpha") == 0) {
      /* Continuous knob ∈ [0, 1] controlling per-antenna RF chain
       * calibration quality. See macemu_channel.h. Default 1.0 (perfect). */
      yaml_event_delete(&ev);
      char vbuf[64];
      if (read_scalar(&parser, vbuf, sizeof(vbuf))) {
        double a = strtod(vbuf, NULL);
        if (a < 0.0) a = 0.0;
        if (a > 1.0) a = 1.0;
        macemu_chan.reciprocity_alpha = a;
        LOG_I(MAC, "[MACEMU CHAN] reciprocity_alpha=%.3f (1=perfect calibration, "
                   "0=fully uncalibrated; affects SRS observed channel only — DL "
                   "RI/PMI/CQI invariant under per-antenna diagonal unitary)\n", a);
      }
    } else {
      yaml_event_delete(&ev);
      skip_value(&parser);
    }
  }

  yaml_parser_delete(&parser);
  fclose(f);

  LOG_I(MAC, "[MACEMU CHAN] Loaded config: %d PL models, %d fading profiles\n",
        macemu_chan.num_pl_models, macemu_chan.num_fading_profiles);
  return 0;

err:
  yaml_parser_delete(&parser);
  fclose(f);
  LOG_E(MAC, "[MACEMU CHAN] Error parsing '%s'\n", yaml_path);
  return -1;
}
