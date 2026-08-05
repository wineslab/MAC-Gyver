/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief Per-RB channel-energy extraction from the SRS FAPI IQ matrix.
 *
 * Kept free of gNB_MAC_INST/RRC dependencies so the arithmetic is unit
 * testable (tests/test_srs_channel_extract.c).
 */

#include "nr_srs_channel_extract.h"
#include "common/platform_types.h"

void nr_srs_extract_rb_channel_energy(nr_srs_feedback_t *fb,
                                      const nfapi_nr_srs_normalized_channel_iq_matrix_t *iq,
                                      uint16_t srs_start_rb)
{
  const uint16_t num_prgs = iq->num_prgs;
  const uint16_t prg_size = iq->prg_size;
  const uint16_t num_rbs = num_prgs * prg_size;

  AssertFatal(num_rbs <= MAX_BWP_SIZE, "SRS num_rbs %d exceeds MAX_BWP_SIZE\n", num_rbs);

  const uint16_t Ng = iq->num_gnb_antenna_elements;
  const uint16_t Nu = iq->num_ue_srs_ports;
  const c16_t *m16 = (const c16_t *)iq->channel_matrix;
  const c8_t *m8 = (const c8_t *)iq->channel_matrix;
  const bool is16 = (iq->normalized_iq_representation != 0);

  for (int pI = 0; pI < num_prgs; pI++) {
    /* Sum |H|² over all (uI, gI) port pairs for this PRG; also keep the raw
     * complex entries (≤2×2) so policies can compute post-MMSE per-layer
     * SINR shapes (relative scale only — reports are max-scaled). */
    float h2_sum = 0;
    int16_t h_re[2][2] = {{0}}, h_im[2][2] = {{0}};
    for (int uI = 0; uI < Nu; uI++) {
      for (int gI = 0; gI < Ng; gI++) {
        uint16_t idx = uI * Ng * num_prgs + gI * num_prgs + pI;
        float re, im;
        if (is16) {
          re = (float)m16[idx].r;
          im = (float)m16[idx].i;
        } else {
          re = (float)m8[idx].r;
          im = (float)m8[idx].i;
        }
        h2_sum += re * re + im * im;
        if (uI < 2 && gI < 2) {
          h_re[gI][uI] = (int16_t)re;
          h_im[gI][uI] = (int16_t)im;
        }
      }
    }
    /* Replicate PRG value across its constituent RBs */
    for (int rb = 0; rb < prg_size; rb++) {
      int rb_idx = pI * prg_size + rb;
      if (rb_idx < MAX_BWP_SIZE) {
        fb->rb_channel_energy[rb_idx] = h2_sum;
        memcpy(fb->rb_h_re[rb_idx], h_re, sizeof(h_re));
        memcpy(fb->rb_h_im[rb_idx], h_im, sizeof(h_im));
      }
    }
  }
  fb->rb_h_ng = Ng < 2 ? Ng : 2;
  fb->rb_h_nu = Nu < 2 ? Nu : 2;
  fb->rb_h_valid = true;

  fb->srs_start_rb = srs_start_rb;
  fb->srs_num_rbs = num_rbs;
  fb->channel_est_valid = true;
}
