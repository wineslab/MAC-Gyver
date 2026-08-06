/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * Jakes sum-of-sinusoids fading channel generator.
 *
 * Shared between macemu (MAC emulator) and rfsim (RF simulator) so that
 * both produce identical channel impulse responses for a given {seed, channel_type}.
 *
 * Pure math — no OAI dependencies.
 */

#ifndef JAKES_FADER_H
#define JAKES_FADER_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define JAKES_MAX_TAPS      24   /* TDL-C has 24 taps */
#define JAKES_N_SINUSOIDS   34   /* sinusoids per tap (Clarke's model) */

/* ---- Deterministic PRNG (xorshift32) ---- */

static inline uint32_t jakes_xorshift32(uint32_t *state)
{
  uint32_t x = *state;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  *state = x;
  return x;
}

/* Returns uniform (0, 1) — xorshift32 never produces 0 */
static inline double jakes_xorshift_uniform(uint32_t *state)
{
  return (double)jakes_xorshift32(state) / 4294967296.0;
}

/* ---- Fader state ---- */

typedef struct {
  int n_taps;
  bool deterministic;   /* true for TWO-TAP: real-valued sqrt(power), no random phases */
  double tap_powers[JAKES_MAX_TAPS];                       /* normalized linear power per tap */
  double weights[JAKES_MAX_TAPS];                           /* sqrt(power / N_SINUSOIDS) */
  double doppler[JAKES_MAX_TAPS][JAKES_N_SINUSOIDS];       /* per-sinusoid Doppler shifts */
  double phi[JAKES_MAX_TAPS][JAKES_N_SINUSOIDS];           /* per-sinusoid random phases */
} jakes_fader_t;

/* ---- API ---- */

/*
 * Initialize fader from normalized linear tap powers (must sum to 1).
 *
 * deterministic: if true, evaluate() returns real-valued sqrt(power) per tap
 *                (for TWO-TAP test channels — produces exact frequency nulls).
 * f_d:           maximum Doppler frequency in Hz (0 = static channel).
 * seed:          deterministic PRNG seed. Same seed → same channel realization.
 */
void jakes_fader_init(jakes_fader_t *f, int n_taps, const double *powers_lin,
                      bool deterministic, double f_d, uint32_t seed);

/*
 * Evaluate CIR at time t (seconds).
 * Output: n_taps complex tap coefficients in cir_out[].
 * For static channels (f_d=0), t is irrelevant.
 */
void jakes_fader_evaluate(const jakes_fader_t *f, double t,
                          double _Complex *cir_out);

#endif /* JAKES_FADER_H */
