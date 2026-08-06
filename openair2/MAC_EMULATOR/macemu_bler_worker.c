/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * BLER worker — implementation. See macemu_bler_worker.h.
 */

#define _GNU_SOURCE
#include "macemu_bler_worker.h"
#include "macemu_channel.h"
#include "common/utils/LOG/log.h"
#include "common/utils/assertions.h"

#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define MACEMU_BLER_QUEUE_SIZE 1024
#define MACEMU_BLER_MAX_HARQ   16
#define MACEMU_BLER_NDIR       2

static inline int dir_idx(bool is_downlink) { return is_downlink ? 0 : 1; }

typedef struct {
  /* state[dir][ue][harq] = macemu_bler_state_t value */
  _Atomic uint8_t state[MACEMU_BLER_NDIR][MACEMU_MAX_UES][MACEMU_BLER_MAX_HARQ];

  /* Queue: slot thread is the producer, worker is the consumer. */
  pthread_mutex_t qlock;
  pthread_cond_t  qcond;
  macemu_bler_work_t queue[MACEMU_BLER_QUEUE_SIZE];
  int q_head, q_tail, q_count;

  pthread_t worker_thread;
  _Atomic bool running;

  /* Telemetry — read-and-reset by macemu_bler_worker_get_prof. */
  _Atomic uint64_t enqueued;
  _Atomic uint64_t processed;
  _Atomic uint64_t queue_max_depth;
  _Atomic uint64_t worker_busy_ns;
  _Atomic uint64_t enqueue_sync_fallback; /* count of queue-full -> sync fallback */
  /* per-direction ACK/NACK breakdown (cumulative — printed via LOG every 1k) */
  _Atomic uint64_t ul_ack;
  _Atomic uint64_t ul_nack;
  _Atomic uint64_t dl_ack;
  _Atomic uint64_t dl_nack;
} bler_worker_state_t;

static bler_worker_state_t G;

static void *worker_thread_fn(void *arg)
{
  (void)arg;
  while (atomic_load(&G.running)) {
    pthread_mutex_lock(&G.qlock);
    while (G.q_count == 0 && atomic_load(&G.running))
      pthread_cond_wait(&G.qcond, &G.qlock);
    if (!atomic_load(&G.running)) {
      pthread_mutex_unlock(&G.qlock);
      break;
    }
    macemu_bler_work_t w = G.queue[G.q_head];
    G.q_head = (G.q_head + 1) % MACEMU_BLER_QUEUE_SIZE;
    G.q_count--;
    pthread_mutex_unlock(&G.qlock);

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    bool err = macemu_channel_block_error(w.ue_id, w.is_downlink,
                                          w.mcs, w.mcs_table,
                                          w.start_prb, w.num_prbs,
                                          w.time_s, w.ul_tx_power_dbm,
                                          w.harq_id, w.harq_round,
                                          w.n_layers, w.pm_index,
                                          w.ul_n_layers, w.ul_tpmi);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    uint64_t dt = (uint64_t)(t1.tv_sec - t0.tv_sec) * 1000000000ULL
                + (uint64_t)(t1.tv_nsec - t0.tv_nsec);
    atomic_fetch_add(&G.worker_busy_ns, dt);
    atomic_fetch_add(&G.processed, 1);

    uint8_t result = err ? MACEMU_BLER_NACK : MACEMU_BLER_ACK;
    atomic_store(&G.state[dir_idx(w.is_downlink)][w.ue_id][w.harq_id], result);
    if (w.is_downlink) {
      if (err) atomic_fetch_add(&G.dl_nack, 1);
      else     atomic_fetch_add(&G.dl_ack, 1);
    } else {
      if (err) atomic_fetch_add(&G.ul_nack, 1);
      else     atomic_fetch_add(&G.ul_ack, 1);
    }
    /* Log per-direction tally every 1k events so we can see ACK/NACK split. */
    uint64_t total = atomic_load(&G.ul_ack) + atomic_load(&G.ul_nack)
                   + atomic_load(&G.dl_ack) + atomic_load(&G.dl_nack);
    if ((total & 0x3FF) == 0) {
      LOG_D(MAC, "[MACEMU BLER] cumul UL ACK/NACK=%lu/%lu  DL ACK/NACK=%lu/%lu\n",
            (unsigned long)atomic_load(&G.ul_ack),
            (unsigned long)atomic_load(&G.ul_nack),
            (unsigned long)atomic_load(&G.dl_ack),
            (unsigned long)atomic_load(&G.dl_nack));
    }
  }
  return NULL;
}

void macemu_bler_worker_init(void)
{
  if (atomic_load(&G.running)) return; /* idempotent */
  memset((void *)G.state, 0, sizeof(G.state));
  pthread_mutex_init(&G.qlock, NULL);
  pthread_cond_init(&G.qcond, NULL);
  G.q_head = G.q_tail = G.q_count = 0;
  atomic_store(&G.enqueued, 0);
  atomic_store(&G.processed, 0);
  atomic_store(&G.queue_max_depth, 0);
  atomic_store(&G.worker_busy_ns, 0);
  atomic_store(&G.enqueue_sync_fallback, 0);
  atomic_store(&G.running, true);

  int rc = pthread_create(&G.worker_thread, NULL, worker_thread_fn, NULL);
  AssertFatal(rc == 0, "[MACEMU] failed to spawn BLER worker thread: %d\n", rc);
  pthread_setname_np(G.worker_thread, "macemu_bler");

  const char *cpu_env = getenv("MACEMU_BLER_CPU");
  if (cpu_env && *cpu_env) {
    int cpu = atoi(cpu_env);
    cpu_set_t cset;
    CPU_ZERO(&cset);
    CPU_SET(cpu, &cset);
    if (pthread_setaffinity_np(G.worker_thread, sizeof(cset), &cset) == 0)
      LOG_I(MAC, "[MACEMU] BLER worker pinned to CPU %d\n", cpu);
    else
      LOG_W(MAC, "[MACEMU] BLER worker pin to CPU %d failed (not in cpuset?)\n", cpu);
  } else {
    LOG_I(MAC, "[MACEMU] BLER worker started (no CPU pin — set MACEMU_BLER_CPU to pin)\n");
  }
}

void macemu_bler_worker_stop(void)
{
  if (!atomic_load(&G.running)) return;
  atomic_store(&G.running, false);
  pthread_mutex_lock(&G.qlock);
  pthread_cond_broadcast(&G.qcond);
  pthread_mutex_unlock(&G.qlock);
  pthread_join(G.worker_thread, NULL);
  pthread_cond_destroy(&G.qcond);
  pthread_mutex_destroy(&G.qlock);
  LOG_I(MAC, "[MACEMU] BLER worker stopped\n");
}

macemu_bler_state_t macemu_bler_evaluate(const macemu_bler_work_t *w)
{
  if (!w || w->ue_id >= MACEMU_MAX_UES || w->harq_id >= MACEMU_BLER_MAX_HARQ)
    return MACEMU_BLER_NACK; /* fail-safe NACK */

  const int d = dir_idx(w->is_downlink);
  uint8_t cur = atomic_load(&G.state[d][w->ue_id][w->harq_id]);

  if (cur == MACEMU_BLER_ACK || cur == MACEMU_BLER_NACK) {
    atomic_store(&G.state[d][w->ue_id][w->harq_id], MACEMU_BLER_NOT_QUEUED);
    return (macemu_bler_state_t)cur;
  }
  if (cur == MACEMU_BLER_PENDING)
    return MACEMU_BLER_PENDING;

  /* NOT_QUEUED → publish PENDING + push to queue. */
  atomic_store(&G.state[d][w->ue_id][w->harq_id], MACEMU_BLER_PENDING);

  pthread_mutex_lock(&G.qlock);
  if (G.q_count >= MACEMU_BLER_QUEUE_SIZE) {
    /* Backpressure: queue saturated. Compute synchronously to keep
     * forward progress. Should be rare with a 1024-deep queue. */
    pthread_mutex_unlock(&G.qlock);
    atomic_fetch_add(&G.enqueue_sync_fallback, 1);
    bool err = macemu_channel_block_error(w->ue_id, w->is_downlink,
                                          w->mcs, w->mcs_table,
                                          w->start_prb, w->num_prbs,
                                          w->time_s, w->ul_tx_power_dbm,
                                          w->harq_id, w->harq_round,
                                          w->n_layers, w->pm_index,
                                          w->ul_n_layers, w->ul_tpmi);
    atomic_store(&G.state[d][w->ue_id][w->harq_id], MACEMU_BLER_NOT_QUEUED);
    return err ? MACEMU_BLER_NACK : MACEMU_BLER_ACK;
  }
  G.queue[G.q_tail] = *w;
  G.q_tail = (G.q_tail + 1) % MACEMU_BLER_QUEUE_SIZE;
  G.q_count++;
  uint64_t depth = (uint64_t)G.q_count;
  pthread_cond_signal(&G.qcond);
  pthread_mutex_unlock(&G.qlock);

  atomic_fetch_add(&G.enqueued, 1);
  uint64_t prev_max = atomic_load(&G.queue_max_depth);
  while (depth > prev_max
         && !atomic_compare_exchange_weak(&G.queue_max_depth, &prev_max, depth)) {}

  return MACEMU_BLER_PENDING;
}

void macemu_bler_cancel(uint8_t ue_id, bool is_downlink, uint8_t harq_id)
{
  if (ue_id >= MACEMU_MAX_UES || harq_id >= MACEMU_BLER_MAX_HARQ) return;
  atomic_store(&G.state[dir_idx(is_downlink)][ue_id][harq_id], MACEMU_BLER_NOT_QUEUED);
}

void macemu_bler_worker_get_prof(uint64_t *enqueued, uint64_t *processed,
                                  uint64_t *queue_max_depth, uint64_t *worker_busy_ns)
{
  *enqueued        = atomic_exchange(&G.enqueued, 0);
  *processed       = atomic_exchange(&G.processed, 0);
  *queue_max_depth = atomic_exchange(&G.queue_max_depth, 0);
  *worker_busy_ns  = atomic_exchange(&G.worker_busy_ns, 0);
}
