/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * Jakes sum-of-sinusoids fading channel generator — implementation.
 *
 * Clarke's model: each tap is the sum of N sinusoids with random arrival
 * angles and phases, producing a Rayleigh-faded complex coefficient.
 *
 * For deterministic (TWO-TAP) channels, taps are real-valued sqrt(power)
 * to produce exact frequency nulls matching rfsim's TWO_TAP code path.
 */

#include "jakes_fader.h"
#include <complex.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void jakes_fader_init(jakes_fader_t *f, int n_taps, const double *powers_lin,
                      bool deterministic, double f_d, uint32_t seed)
{
  memset(f, 0, sizeof(*f));
  f->n_taps = n_taps;
  f->deterministic = deterministic;

  for (int l = 0; l < n_taps; l++)
    f->tap_powers[l] = powers_lin[l];

  if (deterministic)
    return;

  for (int l = 0; l < n_taps; l++)
    f->weights[l] = sqrt(powers_lin[l] / JAKES_N_SINUSOIDS);

  uint32_t rng = seed;
  if (rng == 0) rng = 1; /* xorshift32 cannot be seeded with 0 */
  for (int l = 0; l < n_taps; l++) {
    for (int n = 0; n < JAKES_N_SINUSOIDS; n++) {
      double alpha = jakes_xorshift_uniform(&rng) * 2.0 * M_PI;
      f->doppler[l][n] = f_d * cos(alpha);
      f->phi[l][n] = jakes_xorshift_uniform(&rng) * 2.0 * M_PI;
    }
  }
}

void jakes_fader_evaluate(const jakes_fader_t *f, double t,
                          double _Complex *cir_out)
{
  if (f->deterministic) {
    for (int l = 0; l < f->n_taps; l++)
      cir_out[l] = sqrt(f->tap_powers[l]);
    return;
  }

  for (int l = 0; l < f->n_taps; l++) {
    double _Complex h = 0;
    for (int n = 0; n < JAKES_N_SINUSOIDS; n++)
      h += cexp(I * (2.0 * M_PI * f->doppler[l][n] * t + f->phi[l][n]));
    cir_out[l] = h * f->weights[l];
  }
}
