/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * Frequency-selective DL scheduling test policies.
 *
 * nr_dl_worst_prbs  — allocate the 10 contiguous PRBs with LOWEST  |H|²
 * nr_dl_best_prbs   — allocate the 10 contiguous PRBs with HIGHEST |H|²
 *
 * Both fall back to first-fit when no SRS data is available.
 * Designed for single-UE testing of frequency-selective scheduling with macemu.
 *
 * CSV logging: writes /oai-ran/docker-mac/freqsel_sched.csv with per-slot
 * scheduler decisions (rb allocation, SRS energy, etc.) for offline analysis.
 */

#include "common/utils/nr/nr_common.h"
#include "NR_MAC_COMMON/nr_mac.h"
#include "NR_MAC_gNB/nr_mac_gNB.h"
#include "LAYER2/NR_MAC_gNB/mac_proto.h"
#include "common/utils/LOG/log.h"
#include "nr_sched_registries.h"
#include <stdio.h>
#include <stdlib.h>

/* Hardwired defaults — previously runtime-configurable via FREQSEL_* env vars. */
#define TARGET_RBS 5
#define TARGET_MCS (-1)   /* no post-DRB MCS lock */
#define PREDRB_MCS 9      /* conservative MCS for pre-DRB DL traffic */

#define FREQSEL_CSV_PATH "/oai-ran/docker-mac/freqsel_sched.csv"

/* ---- CSV logging ---- */

static FILE *csv_fp = NULL;

static void csv_ensure_open(void)
{
  if (csv_fp)
    return;
  csv_fp = fopen(FREQSEL_CSV_PATH, "w");
  if (!csv_fp) {
    LOG_W(NR_MAC, "[FREQSEL] Cannot open %s for writing\n", FREQSEL_CSV_PATH);
    return;
  }
  fprintf(csv_fp,
          "frame,slot,rnti,policy,srs_valid,srs_start_rb,srs_num_rbs,"
          "rb_start,rb_size,mcs,avg_energy_chosen,avg_energy_wideband,"
          "energy_rb0,energy_rb1,energy_rb2,energy_rb3,energy_rb4,"
          "energy_rb5,energy_rb6,energy_rb7,energy_rb8,energy_rb9\n");
  fflush(csv_fp);
}

static void srs_dump_row(const nr_dl_sched_params_t *params,
                        const nr_dl_candidate_t *cand)
{
  (void)params; (void)cand;   /* SRS dump removed with FREQSEL_SRS_DUMP cleanup */
}

static void csv_log_alloc(const nr_dl_sched_params_t *params,
                          const nr_dl_candidate_t *cand,
                          bool pick_worst,
                          int rb_start, int rb_size, int mcs,
                          float avg_chosen, float avg_wideband)
{
  srs_dump_row(params, cand);  /* full SRS dump (optional) */
  csv_ensure_open();
  if (!csv_fp)
    return;

  fprintf(csv_fp, "%d,%d,0x%04x,%s,%d,%d,%d,%d,%d,%d,%.6f,%.6f",
          params->frame, params->slot, cand->UE->rnti,
          pick_worst ? "worst" : "best",
          cand->srs_rb_energy != NULL,
          cand->srs_start_rb, cand->srs_num_rbs,
          rb_start, rb_size, mcs,
          avg_chosen, avg_wideband);

  /* Per-RB energy for the chosen block */
  for (int k = 0; k < TARGET_RBS; k++) {
    float e = 0;
    if (cand->srs_rb_energy && k < rb_size) {
      int abs_rb = cand->bwp_start + rb_start + k;
      int srs_idx = abs_rb - cand->srs_start_rb;
      if (srs_idx >= 0 && srs_idx < cand->srs_num_rbs)
        e = cand->srs_rb_energy[srs_idx];
    }
    fprintf(csv_fp, ",%.6f", e);
  }
  fprintf(csv_fp, "\n");
  fflush(csv_fp);
}

/* ---- Core allocation ---- */

static int freqsel_alloc(const nr_dl_sched_params_t *params,
                         nr_dl_candidate_t *candidates,
                         int n_candidates,
                         bool pick_worst)
{
  int n_scheduled = 0;

  FOR_EACH_CANDIDATE(cand, candidates, n_candidates) {
    if (cand->skipped)
      continue;

    /* Retransmissions: honour original allocation */
    if (cand->is_retx) {
      int needed_rbs = cand->retx_rbSize;
      uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
      int rbStart, rbSize;
      if (!get_rb_alloc(needed_rbs, cand->bwp_size, cand->bwp_start, cand->bwp_size,
                        vrb_map, cand->alloc_slbitmap, &rbStart, &rbSize))
        continue;
      COMMIT_ALLOC(params, cand, rbStart, needed_rbs, cand->sched_pdsch.mcs, n_scheduled);
      continue;
    }

    if (cand->pending_bytes == 0)
      continue;

    /* Compute wideband average energy (for CSV) */
    float avg_wideband = 0;
    if (cand->srs_rb_energy && cand->srs_num_rbs > 0) {
      float sum_wb = 0;
      for (int r = 0; r < cand->srs_num_rbs; r++)
        sum_wb += cand->srs_rb_energy[r];
      avg_wideband = sum_wb / cand->srs_num_rbs;
    }

    /* No SRS data — fall back to first-fit */
    if (!cand->srs_rb_energy || cand->srs_num_rbs == 0) {
      uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
      int rbStart;
      int max_rbSize = find_largest_free_block(vrb_map, cand->alloc_slbitmap,
                                               cand->bwp_start, cand->bwp_size, &rbStart);
      int rbSize = max_rbSize < TARGET_RBS ? max_rbSize : TARGET_RBS;
      if (rbSize < 5)
        continue;
      csv_log_alloc(params, cand, pick_worst, rbStart, rbSize, cand->sched_pdsch.mcs, 0, 0);
      COMMIT_ALLOC(params, cand, rbStart, rbSize, cand->sched_pdsch.mcs, n_scheduled);
      continue;
    }

    /* Slide a window of TARGET_RBS across the BWP, pick best or worst avg |H|² */
    uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
    int best_start = -1;
    float best_energy = pick_worst ? INFINITY : -1.0f;

    for (int rb = 0; rb <= cand->bwp_size - TARGET_RBS; rb++) {
      /* Check all PRBs in the window are free */
      bool free = true;
      for (int k = 0; k < TARGET_RBS && free; k++)
        if (vrb_map[rb + cand->bwp_start + k] & cand->alloc_slbitmap)
          free = false;
      if (!free)
        continue;

      /* Average SRS energy over this block */
      float sum = 0;
      int count = 0;
      for (int k = 0; k < TARGET_RBS; k++) {
        int abs_rb = cand->bwp_start + rb + k;
        int srs_idx = abs_rb - cand->srs_start_rb;
        if (srs_idx >= 0 && srs_idx < cand->srs_num_rbs) {
          sum += cand->srs_rb_energy[srs_idx];
          count++;
        }
      }
      if (count == 0)
        continue;

      float avg = sum / count;
      if (pick_worst ? (avg < best_energy) : (avg > best_energy)) {
        best_energy = avg;
        best_start = rb;
      }
    }

    if (best_start < 0)
      continue;

    csv_log_alloc(params, cand, pick_worst, best_start, TARGET_RBS,
                  cand->sched_pdsch.mcs, best_energy, avg_wideband);
    COMMIT_ALLOC(params, cand, best_start, TARGET_RBS, cand->sched_pdsch.mcs, n_scheduled);
  }

  return n_scheduled;
}

int nr_dl_worst_prbs(const nr_dl_sched_params_t *params,
                     nr_dl_candidate_t *candidates,
                     int n_candidates)
{
  return freqsel_alloc(params, candidates, n_candidates, true);
}
SCHED_REGISTRY_ADD(dl_rb_alloc, worst, nr_dl_worst_prbs);

int nr_dl_best_prbs(const nr_dl_sched_params_t *params,
                    nr_dl_candidate_t *candidates,
                    int n_candidates)
{
  return freqsel_alloc(params, candidates, n_candidates, false);
}
SCHED_REGISTRY_ADD(dl_rb_alloc, best, nr_dl_best_prbs);

/* True iff the UE has at least one DRB (LCID >= 4) configured — i.e. RRC
 * setup AND PDU session establishment have completed.  Before that, the
 * fixed-PRB policy must NOT lock allocations to a single block, otherwise
 * Msg4 / NAS / SecurityModeCommand / RRCReconfiguration get starved and
 * the UE drops the connection. */
static bool cand_has_drb(const nr_dl_candidate_t *cand)
{
  if (!cand->UE) return false;
  const NR_UE_sched_ctrl_t *sc = &cand->UE->UE_sched_ctrl;
  for (size_t j = 0; j < seq_arr_size(&sc->lc_config); j++) {
    const nr_lc_config_t *c = seq_arr_at(&sc->lc_config, j);
    if (c->lcid >= 4) return true;
  }
  return false;
}

/* Compute the rbSize a proportional-fair-style allocator would use for this
 * candidate given the largest free block available.  Mirrors phase 3 of
 * nr_dl_proportional_fair. */
static uint16_t pf_compute_rb_size(const nr_dl_sched_params_t *params,
                                   const nr_dl_candidate_t *cand,
                                   int max_rbSize)
{
  int mcs = cand->sched_pdsch.mcs;
  uint8_t Qm = nr_get_Qm_dl(mcs, cand->mcs_table);
  uint16_t R  = nr_get_code_rate_dl(mcs, cand->mcs_table);
  NR_pdsch_dmrs_t dmrs = get_dl_dmrs_params(
      params->mac->common_channels->ServingCellConfigCommon,
      &cand->UE->current_DL_BWP,
      &cand->sched_pdsch.tda_info,
      cand->sched_pdsch.nrOfLayers);
  const int oh = 3 * 4 + (cand->UE->UE_sched_ctrl.ta_apply ? 2 : 0);
  uint32_t tbs;
  uint16_t rbSize;
  nr_find_nb_rb(Qm, R, 1, cand->sched_pdsch.nrOfLayers,
                cand->sched_pdsch.tda_info.nrOfSymbols,
                dmrs.N_PRB_DMRS * dmrs.N_DMRS_SLOT,
                cand->pending_bytes + oh,
                5, max_rbSize, &tbs, &rbSize);
  return rbSize;
}

/* ---- Fixed [0, TARGET_RBS) allocation — for BLER-curve campaigns ----
 *
 * For DRB-carrying user-data candidates: always allocate exactly the
 * TARGET_RBS PRBs at [0, TARGET_RBS).  If those PRBs are reserved by SRS,
 * PRACH, PUCCH or anything else for this slot, the candidate is *skipped*
 * (no DL allocation this slot) rather than placed elsewhere — keeps the
 * dataset's per-slot allocation either at [0,N) or absent.
 *
 * For pre-DRB candidates (RA, RRC Setup, NAS, PDU session establishment):
 * fall back to proportional-fair-style allocation (largest free block,
 * sized for pending_bytes) so the UE can actually finish attach.
 *
 * Combine with dl_min_mcs == dl_max_mcs in the gNB config to lock the MCS. */
int nr_dl_fixed_prbs(const nr_dl_sched_params_t *params,
                     nr_dl_candidate_t *candidates,
                     int n_candidates)
{
  int n_scheduled = 0;

  FOR_EACH_CANDIDATE(cand, candidates, n_candidates) {
    if (cand->skipped)
      continue;

    bool has_drb = cand_has_drb(cand);
    const char *branch = "?";

    /* Retransmissions: honour original RB count, find any free block */
    if (cand->is_retx) {
      int needed_rbs = cand->retx_rbSize;
      uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
      int rbStart, rbSize;
      if (!get_rb_alloc(needed_rbs, cand->bwp_size, cand->bwp_start, cand->bwp_size,
                        vrb_map, cand->alloc_slbitmap, &rbStart, &rbSize)) {
        branch = "retx-noroom";
        goto trace;
      }
      COMMIT_ALLOC(params, cand, rbStart, needed_rbs, cand->sched_pdsch.mcs, n_scheduled);
      branch = "retx";
      goto trace;
    }

    /* Pre-DRB (attach phase): fall back to PF-style allocation, BUT force a
     * conservative MCS — OLLA without retx (dl_harq_round_max=1) pegs at
     * dl_max_mcs which is way too aggressive for SRB/NAS traffic.  Force the
     * PREDRB_MCS for all pre-DRB candidates so attach works at any SNR. */
    if (!has_drb) {
      int predrb_mcs = PREDRB_MCS;
      cand->sched_pdsch.mcs = predrb_mcs;   /* used by pf_compute_rb_size below */
      if (cand->pending_bytes == 0) {
        uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
        int rbStart, rbSize;
        const int min_rbSize = 5;
        if (!get_rb_alloc(min_rbSize, cand->bwp_size, cand->bwp_start, cand->bwp_size,
                          vrb_map, cand->alloc_slbitmap, &rbStart, &rbSize)) {
          branch = "predrb-noctrl-noroom";
          goto trace;
        }
        COMMIT_ALLOC(params, cand, rbStart, min_rbSize, predrb_mcs, n_scheduled);
        branch = "predrb-noctrl";
        goto trace;
      }
      uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
      int rbStart;
      int max_rbSize = find_largest_free_block(vrb_map, cand->alloc_slbitmap,
                                               cand->bwp_start, cand->bwp_size, &rbStart);
      if (max_rbSize < 5) {
        branch = "predrb-newdata-noroom";
        goto trace;
      }
      uint16_t rbSize = pf_compute_rb_size(params, cand, max_rbSize);
      COMMIT_ALLOC(params, cand, rbStart, rbSize, predrb_mcs, n_scheduled);
      branch = "predrb-newdata";
      goto trace;
    }

    /* Post-DRB (steady state): the BLER-campaign path.
     * Use min(TARGET_RBS, bwp_size) so a UE that's been moved to a smaller
     * dedicated BWP after PDU-session setup still gets DL traffic — just
     * with a smaller fixed-N than requested.
     *
     * MCS lock applied HERE (not via gNB config) so attach-phase SRB
     * traffic still uses OLLA-picked MCS and decodes reliably at low SNR.
     * TARGET_MCS=-1 (the current hardwired value) means keep OLLA's pick. */
    if (cand->pending_bytes == 0) {
      branch = "drb-idle";
      goto trace;
    }
    int alloc_n = (cand->bwp_size < TARGET_RBS) ? cand->bwp_size : TARGET_RBS;
    uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
    bool prb_free = true;
    for (int k = 0; k < alloc_n && prb_free; k++)
      if (vrb_map[cand->bwp_start + k] & cand->alloc_slbitmap)
        prb_free = false;
    if (!prb_free) {
      branch = "drb-prb0-busy";
      goto trace;
    }
    int forced_mcs = TARGET_MCS;
    int use_mcs = (forced_mcs >= 0) ? forced_mcs : cand->sched_pdsch.mcs;
    csv_log_alloc(params, cand, false, 0, alloc_n, use_mcs, 0, 0);
    COMMIT_ALLOC(params, cand, 0, alloc_n, use_mcs, n_scheduled);
    branch = (alloc_n == TARGET_RBS) ? "drb-fixed" : "drb-fixed-capped";

  trace:
    (void)branch;
  }

  return n_scheduled;
}
SCHED_REGISTRY_ADD(dl_rb_alloc, fixed, nr_dl_fixed_prbs);

/* ---- Random PRB allocation ---- */

static uint32_t random_prb_rng_state = 0;

int nr_dl_random_prbs(const nr_dl_sched_params_t *params,
                      nr_dl_candidate_t *candidates,
                      int n_candidates)
{
  if (!random_prb_rng_state)
    random_prb_rng_state = 0xDEADBEEF ^ (uint32_t)(params->frame * 20 + params->slot);

  int n_scheduled = 0;

  FOR_EACH_CANDIDATE(cand, candidates, n_candidates) {
    if (cand->skipped)
      continue;

    /* Retransmissions: honour original allocation */
    if (cand->is_retx) {
      int needed_rbs = cand->retx_rbSize;
      uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
      int rbStart, rbSize;
      if (!get_rb_alloc(needed_rbs, cand->bwp_size, cand->bwp_start, cand->bwp_size,
                        vrb_map, cand->alloc_slbitmap, &rbStart, &rbSize))
        continue;
      COMMIT_ALLOC(params, cand, rbStart, needed_rbs, cand->sched_pdsch.mcs, n_scheduled);
      continue;
    }

    if (cand->pending_bytes == 0)
      continue;

    /* Collect all valid starting positions for a TARGET_RBS-wide block */
    uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
    int valid_starts[275]; /* max BWP size */
    int n_valid = 0;

    for (int rb = 0; rb <= cand->bwp_size - TARGET_RBS; rb++) {
      bool free = true;
      for (int k = 0; k < TARGET_RBS && free; k++)
        if (vrb_map[rb + cand->bwp_start + k] & cand->alloc_slbitmap)
          free = false;
      if (free)
        valid_starts[n_valid++] = rb;
    }

    if (n_valid == 0)
      continue;

    /* Pick one at random */
    random_prb_rng_state ^= random_prb_rng_state << 13;
    random_prb_rng_state ^= random_prb_rng_state >> 17;
    random_prb_rng_state ^= random_prb_rng_state << 5;
    int chosen = valid_starts[random_prb_rng_state % n_valid];

    csv_log_alloc(params, cand, false, chosen, TARGET_RBS,
                  cand->sched_pdsch.mcs, 0, 0);
    COMMIT_ALLOC(params, cand, chosen, TARGET_RBS, cand->sched_pdsch.mcs, n_scheduled);
  }

  return n_scheduled;
}
SCHED_REGISTRY_ADD(dl_rb_alloc, random, nr_dl_random_prbs);

/* ---- Sliding-window PRB allocation ----
 *
 * Allocate TARGET_RBS contiguous PRBs starting at slide_offset, hold for X
 * scheduling cycles, then advance slide_offset by 1, wrapping around the
 * available bwp positions.  X = 50 slots (hardwired).
 *
 * Probes the timescale of allocation persistence:
 *   X=1   : every slot a different start position (continuous sweep)
 *   X=10  : ~10 slots per position
 *   X=100 : ~100 slots per position (close to BEST/WORST lock-in)
 */

int nr_dl_slide_prbs(const nr_dl_sched_params_t *params,
                     nr_dl_candidate_t *candidates,
                     int n_candidates)
{
  static uint32_t slide_call_counter = 0;
  static int slide_rb_offset = 0;
  const int slide_x = 50;  /* slots per offset shift */

  int n_scheduled = 0;
  int last_max_starts = 0;

  FOR_EACH_CANDIDATE(cand, candidates, n_candidates) {
    if (cand->skipped)
      continue;

    if (cand->is_retx) {
      int needed_rbs = cand->retx_rbSize;
      uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
      int rbStart, rbSize;
      if (!get_rb_alloc(needed_rbs, cand->bwp_size, cand->bwp_start, cand->bwp_size,
                        vrb_map, cand->alloc_slbitmap, &rbStart, &rbSize))
        continue;
      COMMIT_ALLOC(params, cand, rbStart, needed_rbs, cand->sched_pdsch.mcs, n_scheduled);
      continue;
    }

    if (cand->pending_bytes == 0)
      continue;

    int max_starts = cand->bwp_size - TARGET_RBS + 1;
    if (max_starts <= 0)
      continue;
    last_max_starts = max_starts;

    int chosen = slide_rb_offset % max_starts;

    /* If the planned position is busy, scan forward for the next free one. */
    uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
    bool placed = false;
    for (int attempt = 0; attempt < max_starts && !placed; attempt++) {
      int candidate_start = (chosen + attempt) % max_starts;
      bool free = true;
      for (int k = 0; k < TARGET_RBS && free; k++)
        if (vrb_map[candidate_start + cand->bwp_start + k] & cand->alloc_slbitmap)
          free = false;
      if (free) {
        csv_log_alloc(params, cand, false, candidate_start, TARGET_RBS,
                      cand->sched_pdsch.mcs, 0, 0);
        COMMIT_ALLOC(params, cand, candidate_start, TARGET_RBS,
                     cand->sched_pdsch.mcs, n_scheduled);
        placed = true;
      }
    }
  }

  /* Advance offset after X scheduling cycles */
  slide_call_counter++;
  if (slide_call_counter >= (uint32_t)slide_x) {
    slide_call_counter = 0;
    if (last_max_starts > 0)
      slide_rb_offset = (slide_rb_offset + 1) % last_max_starts;
  }

  return n_scheduled;
}
SCHED_REGISTRY_ADD(dl_rb_alloc, slide, nr_dl_slide_prbs);

/* ---- Burst PRB allocation ----
 *
 * Hold the same RANDOM allocation for K scheduling cycles, then pick a new
 * random allocation, hold for K cycles, repeat. K = 2 (hardwired).
 *
 * Probes how OLLA reacts to NACK clustering at fixed within-burst SNR_eff:
 *   K=1  : same as RANDOM (one slot per allocation)
 *   K=2  : pairs of slots at same SNR_eff
 *   K=10 : 10-slot stretches of constant SNR_eff between random jumps
 */

int nr_dl_burst_prbs(const nr_dl_sched_params_t *params,
                     nr_dl_candidate_t *candidates,
                     int n_candidates)
{
  static uint32_t burst_call_counter = 0;
  static int burst_rb_offset = -1;
  static uint32_t burst_rng_state = 0;
  const int burst_k = 2;  /* slots per random allocation */

  if (burst_rng_state == 0)
    burst_rng_state = 0xC001D00D ^ (uint32_t)(params->frame * 20 + params->slot);

  int n_scheduled = 0;
  bool need_new_pick = (burst_rb_offset < 0) ||
                       (burst_call_counter % (uint32_t)burst_k == 0);

  FOR_EACH_CANDIDATE(cand, candidates, n_candidates) {
    if (cand->skipped)
      continue;

    if (cand->is_retx) {
      int needed_rbs = cand->retx_rbSize;
      uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
      int rbStart, rbSize;
      if (!get_rb_alloc(needed_rbs, cand->bwp_size, cand->bwp_start, cand->bwp_size,
                        vrb_map, cand->alloc_slbitmap, &rbStart, &rbSize))
        continue;
      COMMIT_ALLOC(params, cand, rbStart, needed_rbs, cand->sched_pdsch.mcs, n_scheduled);
      continue;
    }

    if (cand->pending_bytes == 0)
      continue;

    int max_starts = cand->bwp_size - TARGET_RBS + 1;
    if (max_starts <= 0)
      continue;

    if (need_new_pick) {
      burst_rng_state ^= burst_rng_state << 13;
      burst_rng_state ^= burst_rng_state >> 17;
      burst_rng_state ^= burst_rng_state << 5;
      burst_rb_offset = burst_rng_state % max_starts;
      need_new_pick = false; /* only re-pick once per scheduling cycle */
    }

    int chosen = burst_rb_offset;
    uint16_t *vrb_map = params->vrb_map[cand->alloc_beam_idx];
    bool placed = false;
    for (int attempt = 0; attempt < max_starts && !placed; attempt++) {
      int candidate_start = (chosen + attempt) % max_starts;
      bool free = true;
      for (int k = 0; k < TARGET_RBS && free; k++)
        if (vrb_map[candidate_start + cand->bwp_start + k] & cand->alloc_slbitmap)
          free = false;
      if (free) {
        csv_log_alloc(params, cand, false, candidate_start, TARGET_RBS,
                      cand->sched_pdsch.mcs, 0, 0);
        COMMIT_ALLOC(params, cand, candidate_start, TARGET_RBS,
                     cand->sched_pdsch.mcs, n_scheduled);
        placed = true;
      }
    }
  }

  burst_call_counter++;
  return n_scheduled;
}
SCHED_REGISTRY_ADD(dl_rb_alloc, burst, nr_dl_burst_prbs);
