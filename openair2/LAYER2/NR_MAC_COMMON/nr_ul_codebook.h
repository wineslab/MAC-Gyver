/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*! \brief UL precoding codebook for 2-TX UEs, TS 38.211 V15 §6.3.1.5
 *
 * Numeric (complex) form of Tables 6.3.1.5-1 (1 layer, 2 ports; TPMI 0-5)
 * and 6.3.1.5-4 (2 layers, 2 ports; TPMI 0-2), the non-transform-precoding
 * codepoints.  The canonical char-encoded tables live in
 * openair1/PHY/MODULATION/nr_modulation.c (UE-side precoding); this header
 * is the shared numeric source for gNB-side consumers that need W as
 * complex coefficients (UL scheduling policies, the MAC channel emulator).
 *
 * W is laid out as W[ue_port][layer].
 */

#ifndef NR_UL_CODEBOOK_H
#define NR_UL_CODEBOOK_H

#include <complex.h>
#include <stdbool.h>

#define NR_UL_CB_SQRT1_2 0.70710678118654752440

/* Returns false on unsupported (n_ports, n_layers, tpmi); W zeroed first.
 * 1-TX UE: identity scalar (no codebook). */
static inline bool nr_ul_codebook_get_W(int n_ports, int n_layers, int tpmi,
                                        double complex W[2][2])
{
  static const double complex cb_r1[6][2] = {
      /* TPMI 0: antenna selection port 0 */ {1.0, 0.0},
      /* TPMI 1: antenna selection port 1 */ {0.0, 1.0},
      /* TPMI 2 */ {NR_UL_CB_SQRT1_2, NR_UL_CB_SQRT1_2},
      /* TPMI 3 */ {NR_UL_CB_SQRT1_2, -NR_UL_CB_SQRT1_2},
      /* TPMI 4 */ {NR_UL_CB_SQRT1_2, NR_UL_CB_SQRT1_2 * I},
      /* TPMI 5 */ {NR_UL_CB_SQRT1_2, -NR_UL_CB_SQRT1_2 * I},
  };
  static const double complex cb_r2[3][2][2] = {
      /* TPMI 0: (1/sqrt2) I */
      {{NR_UL_CB_SQRT1_2, 0.0}, {0.0, NR_UL_CB_SQRT1_2}},
      /* TPMI 1 */ {{0.5, 0.5}, {0.5, -0.5}},
      /* TPMI 2 */ {{0.5, 0.5}, {0.5 * I, -0.5 * I}},
  };

  for (int p = 0; p < 2; p++)
    for (int l = 0; l < 2; l++)
      W[p][l] = 0.0;

  if (n_ports == 1) {
    W[0][0] = 1.0;
    return true;
  }
  if (n_ports != 2)
    return false;
  if (n_layers == 1 && tpmi >= 0 && tpmi <= 5) {
    W[0][0] = cb_r1[tpmi][0];
    W[1][0] = cb_r1[tpmi][1];
    return true;
  }
  if (n_layers == 2 && tpmi >= 0 && tpmi <= 2) {
    W[0][0] = cb_r2[tpmi][0][0];
    W[0][1] = cb_r2[tpmi][0][1];
    W[1][0] = cb_r2[tpmi][1][0];
    W[1][1] = cb_r2[tpmi][1][1];
    return true;
  }
  return false;
}

#endif /* NR_UL_CODEBOOK_H */
