/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * AUGUSTE: online arrival prediction for proactive UL candidate admission.
 *
 * The policy only controls whether a UE is requested as an additional UL
 * candidate.  Resource allocation, MCS selection, HARQ, and grant validation
 * remain in the independently selected MAC-Gyver pipeline stages.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "common/utils/LOG/log.h"
#include "LAYER2/NR_MAC_gNB/mac_proto.h"
#include "nr_sched_registries.h"

/* AUGUSTE configuration.  Keep these local to the policy: selecting AUGUSTE
 * must not add application-specific knobs to OAI's generic MAC config. */
#define AUGUSTE_PREDICTOR_RTT_EWMA          0
#define AUGUSTE_PREDICTOR_INTERARRIVAL_EWMA 1
#define AUGUSTE_PREDICTOR_RTT_SIZE_LINEAR   2

#define AUGUSTE_PREDICTOR AUGUSTE_PREDICTOR_RTT_EWMA
#define AUGUSTE_EWMA_ALPHA 0.7
#define AUGUSTE_LEARNING_SAMPLES 20
#define AUGUSTE_REGRESSION_SAMPLES 60
#define AUGUSTE_REGRESSION_SKIP 10
#define AUGUSTE_REGRESSION_MAX_RTT_SLOTS 450
#define AUGUSTE_MIN_PACKET_BYTES 200
#define AUGUSTE_TOLERANCE_PERIODS 1
#define AUGUSTE_LAST_N_SLOTS 2
#define AUGUSTE_MISS_THRESHOLD 5
#define AUGUSTE_UNUSED_GRANT_LIMIT 15
#define AUGUSTE_IDLE_TIMEOUT_SLOTS 10000
#define AUGUSTE_ENABLE_FALLBACK 1
#define AUGUSTE_DL_HISTORY 10

typedef enum {
  AUGUSTE_LEARNING = 0,
  AUGUSTE_CONFIDENT,
  AUGUSTE_IDLE,
} auguste_phase_t;

typedef struct {
  uint32_t abs_slot;
  uint32_t bytes;
} auguste_dl_sample_t;

typedef struct {
  bool valid;
  NR_UE_info_t *UE;
  rnti_t rnti;
  auguste_phase_t phase;

  uint32_t success_count;
  uint32_t consecutive_misses;
  uint32_t unused_grants;
  uint32_t last_touch_abs;

  bool last_reception_valid;
  uint32_t last_reception_abs;
  bool last_ul_arrival_valid;
  uint32_t last_ul_arrival_abs;

  auguste_dl_sample_t dl_history[AUGUSTE_DL_HISTORY];
  uint8_t dl_count;
  uint8_t dl_next;

  bool ewma_valid;
  double ewma;
  uint32_t ewma_samples;

  uint32_t regression_seen;
  uint32_t regression_count;
  bool regression_last_size_valid;
  uint32_t regression_last_size;
  double sum_x;
  double sum_y;
  double sum_xy;
  double sum_x2;
  bool regression_trained;
  double regression_a;
  double regression_b;
} auguste_ue_state_t;

struct auguste_state_s {
  auguste_ue_state_t ues[MAX_MOBILES_PER_GNB];
};

static uint32_t auguste_cycle_slots(const gNB_MAC_INST *mac)
{
  return MAX_FRAME_NUMBER * mac->frame_structure.numb_slots_frame;
}

static uint32_t auguste_abs_slot(const gNB_MAC_INST *mac, frame_t frame, slot_t slot)
{
  return ((uint32_t)frame * mac->frame_structure.numb_slots_frame + slot) % auguste_cycle_slots(mac);
}

static uint32_t auguste_slot_distance(uint32_t newer, uint32_t older, uint32_t cycle)
{
  return (newer + cycle - older) % cycle;
}

static void auguste_reset_learner(auguste_ue_state_t *ue)
{
  ue->ewma_valid = false;
  ue->ewma = 0.0;
  ue->ewma_samples = 0;

  ue->regression_seen = 0;
  ue->regression_count = 0;
  ue->regression_last_size_valid = false;
  ue->regression_last_size = 0;
  ue->sum_x = 0.0;
  ue->sum_y = 0.0;
  ue->sum_xy = 0.0;
  ue->sum_x2 = 0.0;
  ue->regression_trained = false;
  ue->regression_a = 0.0;
  ue->regression_b = 0.0;
}

static void auguste_transition(auguste_ue_state_t *ue, auguste_phase_t phase, const char *reason)
{
  if (ue->phase == phase)
    return;

  const auguste_phase_t old = ue->phase;
  ue->phase = phase;
  if (phase == AUGUSTE_LEARNING) {
    ue->success_count = 0;
    ue->consecutive_misses = 0;
    ue->unused_grants = 0;
    auguste_reset_learner(ue);
  } else if (phase == AUGUSTE_CONFIDENT) {
    ue->consecutive_misses = 0;
    ue->unused_grants = 0;
  }

  LOG_I(NR_MAC,
        "AUGUSTE UE %04x state %d -> %d (%s)\n",
        ue->rnti,
        old,
        phase,
        reason);
}

/* AUGUSTE state hangs off the MAC instance's generic policy-state pointer
 * (sched_stateful_data), lazy-init'd on first access.  AUGUSTE is currently
 * the only stateful plugin and owns the pointer outright; a second stateful
 * plugin would introduce a shared container here. */
static struct auguste_state_s *auguste_get_state(gNB_MAC_INST *mac)
{
  if (!mac->sched_stateful_data)
    mac->sched_stateful_data = calloc(1, sizeof(struct auguste_state_s));
  return (struct auguste_state_s *)mac->sched_stateful_data;
}

static auguste_ue_state_t *auguste_get_ue(gNB_MAC_INST *mac, NR_UE_info_t *UE, uint32_t now)
{
  struct auguste_state_s *state = auguste_get_state(mac);
  auguste_ue_state_t *free_entry = NULL;
  auguste_ue_state_t *oldest = &state->ues[0];
  const uint32_t cycle = auguste_cycle_slots(mac);
  uint32_t oldest_age = 0;

  for (int i = 0; i < MAX_MOBILES_PER_GNB; ++i) {
    auguste_ue_state_t *entry = &state->ues[i];
    if (entry->valid && entry->UE == UE && entry->rnti == UE->rnti) {
      entry->last_touch_abs = now;
      return entry;
    }
    if (!entry->valid && !free_entry)
      free_entry = entry;
    if (entry->valid) {
      const uint32_t age = auguste_slot_distance(now, entry->last_touch_abs, cycle);
      if (age >= oldest_age) {
        oldest = entry;
        oldest_age = age;
      }
    }
  }

  auguste_ue_state_t *entry = free_entry ? free_entry : oldest;
  memset(entry, 0, sizeof(*entry));
  entry->valid = true;
  entry->UE = UE;
  entry->rnti = UE->rnti;
  entry->phase = AUGUSTE_LEARNING;
  entry->last_touch_abs = now;
  LOG_D(NR_MAC, "AUGUSTE UE %04x initialized in learning state\n", entry->rnti);
  return entry;
}

static bool auguste_latest_dl(const gNB_MAC_INST *mac,
                              const auguste_ue_state_t *ue,
                              uint32_t now,
                              auguste_dl_sample_t *sample)
{
  const uint32_t cycle = auguste_cycle_slots(mac);
  uint32_t best_distance = cycle;
  bool found = false;

  for (int i = 0; i < ue->dl_count; ++i) {
    const uint32_t distance = auguste_slot_distance(now, ue->dl_history[i].abs_slot, cycle);
    if (distance > 0 && distance <= cycle / 2 && distance < best_distance) {
      best_distance = distance;
      *sample = ue->dl_history[i];
      found = true;
    }
  }
  return found;
}

static void auguste_update_ewma(auguste_ue_state_t *ue, double value)
{
  if (!ue->ewma_valid) {
    ue->ewma = value;
    ue->ewma_valid = true;
  } else {
    ue->ewma = AUGUSTE_EWMA_ALPHA * value + (1.0 - AUGUSTE_EWMA_ALPHA) * ue->ewma;
  }
  ue->ewma_samples++;
}

static void auguste_update_regression(auguste_ue_state_t *ue, double rtt, uint32_t dl_size)
{
  if (ue->regression_trained)
    return;

  ue->regression_seen++;
  if (ue->regression_seen <= AUGUSTE_REGRESSION_SKIP || rtt > AUGUSTE_REGRESSION_MAX_RTT_SLOTS)
    return;
  if (ue->regression_last_size_valid && ue->regression_last_size == dl_size)
    return;

  ue->regression_last_size_valid = true;
  ue->regression_last_size = dl_size;
  ue->regression_count++;
  ue->sum_x += dl_size;
  ue->sum_y += rtt;
  ue->sum_xy += dl_size * rtt;
  ue->sum_x2 += (double)dl_size * dl_size;

  if (ue->regression_count < AUGUSTE_REGRESSION_SAMPLES)
    return;

  const double n = ue->regression_count;
  const double denominator = n * ue->sum_x2 - ue->sum_x * ue->sum_x;
  if (fabs(denominator) > 0.001) {
    ue->regression_a = (n * ue->sum_xy - ue->sum_x * ue->sum_y) / denominator;
    ue->regression_b = (ue->sum_y - ue->regression_a * ue->sum_x) / n;
  } else {
    ue->regression_a = 0.0;
    ue->regression_b = ue->sum_y / n;
  }
  ue->regression_trained = true;
  LOG_I(NR_MAC,
        "AUGUSTE UE %04x trained size model: RTT = %.3f * bytes + %.1f slots\n",
        ue->rnti,
        ue->regression_a,
        ue->regression_b);
}

static bool auguste_learner_ready(const auguste_ue_state_t *ue)
{
  if (AUGUSTE_PREDICTOR == AUGUSTE_PREDICTOR_RTT_SIZE_LINEAR)
    return ue->regression_trained;
  return ue->ewma_valid && ue->ewma_samples >= AUGUSTE_LEARNING_SAMPLES;
}

static void auguste_on_dl_tx(gNB_MAC_INST *mac, const nr_dl_tx_event_t *event)
{
  if (event->is_retx || event->sdu_bytes <= AUGUSTE_MIN_PACKET_BYTES)
    return;

  NR_UE_info_t *UE = find_nr_UE(&mac->UE_info, event->rnti);
  if (!UE)
    return;

  const uint32_t now = auguste_abs_slot(mac, event->frame, event->slot);
  auguste_ue_state_t *ue = auguste_get_ue(mac, UE, now);
  ue->dl_history[ue->dl_next] = (auguste_dl_sample_t){.abs_slot = now, .bytes = event->sdu_bytes};
  ue->dl_next = (ue->dl_next + 1) % AUGUSTE_DL_HISTORY;
  if (ue->dl_count < AUGUSTE_DL_HISTORY)
    ue->dl_count++;
}

static void auguste_update_from_arrival(gNB_MAC_INST *mac,
                                        auguste_ue_state_t *ue,
                                        const nr_ul_grant_result_t *result,
                                        uint32_t now)
{
  bool metric_valid = false;
  double metric = 0.0;
  uint32_t dl_size = 0;

  if (AUGUSTE_PREDICTOR == AUGUSTE_PREDICTOR_INTERARRIVAL_EWMA && ue->last_ul_arrival_valid) {
    metric = auguste_slot_distance(now, ue->last_ul_arrival_abs, auguste_cycle_slots(mac));
    metric_valid = metric <= auguste_cycle_slots(mac) / 2;
  } else if (AUGUSTE_PREDICTOR != AUGUSTE_PREDICTOR_INTERARRIVAL_EWMA) {
    auguste_dl_sample_t dl;
    if (auguste_latest_dl(mac, ue, now, &dl)) {
      metric = auguste_slot_distance(now, dl.abs_slot, auguste_cycle_slots(mac));
      dl_size = dl.bytes;
      metric_valid = true;
    }
  }

  ue->last_ul_arrival_abs = now;
  ue->last_ul_arrival_valid = true;

  if (ue->phase == AUGUSTE_CONFIDENT) {
    if (result->requested_by_dapp) {
      ue->consecutive_misses = 0;
      ue->unused_grants = 0;
    } else {
      ue->consecutive_misses++;
      if (AUGUSTE_ENABLE_FALLBACK && ue->consecutive_misses >= AUGUSTE_MISS_THRESHOLD)
        auguste_transition(ue, AUGUSTE_LEARNING, "consecutive reactive arrivals");
    }
  }

  if (!metric_valid)
    return;

  if (AUGUSTE_PREDICTOR == AUGUSTE_PREDICTOR_RTT_SIZE_LINEAR)
    auguste_update_regression(ue, metric, dl_size);
  else
    auguste_update_ewma(ue, metric);

  if (ue->phase == AUGUSTE_LEARNING) {
    ue->success_count++;
    if (auguste_learner_ready(ue))
      auguste_transition(ue, AUGUSTE_CONFIDENT, "learner ready");
  }
}

static void auguste_on_ul_grant_result(gNB_MAC_INST *mac, const nr_ul_grant_result_t *result)
{
  NR_UE_info_t *UE = find_nr_UE(&mac->UE_info, result->rnti);
  if (!UE)
    return;

  const uint32_t now = auguste_abs_slot(mac, result->frame, result->slot);
  auguste_ue_state_t *ue = auguste_get_ue(mac, UE, now);

  if (!result->crc_ok)
    return;

  if (result->round == 0 && result->user_bytes > AUGUSTE_MIN_PACKET_BYTES) {
    ue->last_reception_abs = now;
    ue->last_reception_valid = true;
    if (ue->phase == AUGUSTE_IDLE)
      auguste_transition(ue, AUGUSTE_LEARNING, "traffic resumed");
    auguste_update_from_arrival(mac, ue, result, now);
    return;
  }

  if (result->round == 0 && result->user_bytes == 0 && result->requested_by_dapp
      && ue->phase == AUGUSTE_CONFIDENT)
    ue->unused_grants++;
}

static bool auguste_prediction(gNB_MAC_INST *mac,
                               const auguste_ue_state_t *ue,
                               uint32_t now,
                               double *predicted_abs)
{
  const uint32_t cycle = auguste_cycle_slots(mac);

  if (AUGUSTE_PREDICTOR == AUGUSTE_PREDICTOR_INTERARRIVAL_EWMA) {
    if (!ue->last_ul_arrival_valid || !ue->ewma_valid)
      return false;
    *predicted_abs = fmod(ue->last_ul_arrival_abs + ue->ewma, cycle);
    return true;
  }

  auguste_dl_sample_t dl;
  if (!auguste_latest_dl(mac, ue, now, &dl))
    return false;
  double prediction;
  if (AUGUSTE_PREDICTOR == AUGUSTE_PREDICTOR_RTT_SIZE_LINEAR) {
    if (!ue->regression_trained)
      return false;
    prediction = ue->regression_a * dl.bytes + ue->regression_b;
  } else {
    if (!ue->ewma_valid)
      return false;
    prediction = ue->ewma;
  }
  *predicted_abs = fmod(dl.abs_slot + prediction + cycle, cycle);
  return true;
}

static bool auguste_should_add_ul_candidate(gNB_MAC_INST *mac, const nr_ul_candidate_context_t *context)
{
  const uint32_t now = auguste_abs_slot(mac, context->frame, context->slot);
  auguste_ue_state_t *ue = auguste_get_ue(mac, context->UE, now);
  const uint32_t cycle = auguste_cycle_slots(mac);

  if (ue->phase == AUGUSTE_LEARNING && ue->last_reception_valid
      && auguste_slot_distance(now, ue->last_reception_abs, cycle) > AUGUSTE_IDLE_TIMEOUT_SLOTS)
    auguste_transition(ue, AUGUSTE_IDLE, "UL inactivity");

  if (ue->phase == AUGUSTE_IDLE)
    return false;
  if (ue->phase == AUGUSTE_LEARNING)
    return true;

  if (AUGUSTE_ENABLE_FALLBACK && ue->unused_grants > AUGUSTE_UNUSED_GRANT_LIMIT) {
    auguste_transition(ue, AUGUSTE_LEARNING, "too many unused proactive grants");
    return true;
  }

  double predicted_abs;
  if (!auguste_prediction(mac, ue, now, &predicted_abs)) {
    auguste_transition(ue, AUGUSTE_LEARNING, "prediction unavailable");
    return true;
  }

  const uint32_t period = mac->frame_structure.numb_slots_period;
  if (period == 0)
    return false;
  const uint32_t periods_per_cycle = cycle / period;
  const uint32_t current_period = now / period;
  const uint32_t predicted_period = (uint32_t)predicted_abs / period;
  uint32_t period_distance = current_period > predicted_period ? current_period - predicted_period
                                                                : predicted_period - current_period;
  if (period_distance > periods_per_cycle / 2)
    period_distance = periods_per_cycle - period_distance;
  if (period_distance > AUGUSTE_TOLERANCE_PERIODS)
    return false;

  const uint32_t last_n = AUGUSTE_LAST_N_SLOTS < period ? AUGUSTE_LAST_N_SLOTS : period;
  return now % period >= period - last_n;
}

SCHED_REGISTRY_ADD(dl_tx_observer, auguste, auguste_on_dl_tx);
SCHED_REGISTRY_ADD(ul_grant_result_observer, auguste, auguste_on_ul_grant_result);
SCHED_REGISTRY_ADD(ul_candidate_request, auguste, auguste_should_add_ul_candidate);
