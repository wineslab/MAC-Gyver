/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief Unit test for nr_srs_extract_rb_channel_energy().
 *
 * Builds synthetic FAPI normalized-IQ channel matrices with known entries and
 * checks the extracted per-RB |H|² and raw H against hand-computed values:
 *  - the (uI, gI, pI) -> uI*Ng*num_prgs + gI*num_prgs + pI layout (the
 *    convention nr_srs_ri_computation reads),
 *  - 16-bit and 8-bit IQ representations,
 *  - PRG -> RB replication,
 *  - energy aggregation over ALL ports while raw H is clamped to 2x2,
 *  - start-RB / num-RBs / validity flags.
 */

#include <stdio.h>
#include <string.h>
#include "nr_srs_channel_extract.h"
#include "common/platform_types.h"

static int n_checks, n_fails;

#define CHECK(cond, ...)          \
  do {                            \
    n_checks++;                   \
    if (!(cond)) {                \
      n_fails++;                  \
      printf("FAIL %s:%d: ", __FILE__, __LINE__); \
      printf(__VA_ARGS__);        \
      printf("\n");               \
    }                             \
  } while (0)

/* Entry index in the FAPI matrix: UE-port-major, then gNB antenna, then PRG. */
static int iq_idx(int uI, int gI, int pI, int Ng, int num_prgs)
{
  return uI * Ng * num_prgs + gI * num_prgs + pI;
}

/* 2x2, 16-bit, 3 PRGs of size 2: per-PRG energy sums all four port pairs;
 * raw H lands at rb_h_re/im[rb][gI][uI]. */
static void test_16bit_2x2(void)
{
  enum { NG = 2, NU = 2, NPRG = 3, PRGSZ = 2 };
  static c16_t m[NU * NG * NPRG];
  for (int uI = 0; uI < NU; uI++)
    for (int gI = 0; gI < NG; gI++)
      for (int pI = 0; pI < NPRG; pI++) {
        /* distinct, easily recomputable values */
        m[iq_idx(uI, gI, pI, NG, NPRG)].r = (int16_t)(100 * (pI + 1) + 10 * gI + uI);
        m[iq_idx(uI, gI, pI, NG, NPRG)].i = (int16_t)(-(50 * (pI + 1) + 5 * gI + uI));
      }

  nfapi_nr_srs_normalized_channel_iq_matrix_t iq = {
      .normalized_iq_representation = 1,
      .num_gnb_antenna_elements = NG,
      .num_ue_srs_ports = NU,
      .num_prgs = NPRG,
      .prg_size = PRGSZ,
  };
  memcpy(iq.channel_matrix, m, sizeof(m));

  nr_srs_feedback_t fb = {0};
  nr_srs_extract_rb_channel_energy(&fb, &iq, 17);

  CHECK(fb.channel_est_valid, "channel_est_valid not set");
  CHECK(fb.rb_h_valid, "rb_h_valid not set");
  CHECK(fb.srs_start_rb == 17, "srs_start_rb %d != 17", fb.srs_start_rb);
  CHECK(fb.srs_num_rbs == NPRG * PRGSZ, "srs_num_rbs %d != %d", fb.srs_num_rbs, NPRG * PRGSZ);
  CHECK(fb.rb_h_ng == 2 && fb.rb_h_nu == 2, "dims %d/%d != 2/2", fb.rb_h_ng, fb.rb_h_nu);

  for (int pI = 0; pI < NPRG; pI++) {
    float expect = 0;
    for (int uI = 0; uI < NU; uI++)
      for (int gI = 0; gI < NG; gI++) {
        const c16_t *e = &m[iq_idx(uI, gI, pI, NG, NPRG)];
        expect += (float)e->r * e->r + (float)e->i * e->i;
      }
    for (int rb = pI * PRGSZ; rb < (pI + 1) * PRGSZ; rb++) {
      CHECK(fb.rb_channel_energy[rb] == expect,
            "energy[rb=%d] %f != %f", rb, fb.rb_channel_energy[rb], expect);
      for (int uI = 0; uI < NU; uI++)
        for (int gI = 0; gI < NG; gI++) {
          const c16_t *e = &m[iq_idx(uI, gI, pI, NG, NPRG)];
          CHECK(fb.rb_h_re[rb][gI][uI] == e->r && fb.rb_h_im[rb][gI][uI] == e->i,
                "raw H[rb=%d][g=%d][u=%d] (%d,%d) != (%d,%d)",
                rb, gI, uI, fb.rb_h_re[rb][gI][uI], fb.rb_h_im[rb][gI][uI], e->r, e->i);
        }
    }
  }
}

/* 1x1, 8-bit representation: energy from the c8 pair, dims clamp to 1x1. */
static void test_8bit_1x1(void)
{
  enum { NPRG = 4, PRGSZ = 1 };
  static c8_t m[NPRG];
  for (int pI = 0; pI < NPRG; pI++) {
    m[pI].r = (int8_t)(10 + pI);
    m[pI].i = (int8_t)(-(3 + pI));
  }

  nfapi_nr_srs_normalized_channel_iq_matrix_t iq = {
      .normalized_iq_representation = 0,
      .num_gnb_antenna_elements = 1,
      .num_ue_srs_ports = 1,
      .num_prgs = NPRG,
      .prg_size = PRGSZ,
  };
  memcpy(iq.channel_matrix, m, sizeof(m));

  nr_srs_feedback_t fb = {0};
  nr_srs_extract_rb_channel_energy(&fb, &iq, 0);

  CHECK(fb.rb_h_ng == 1 && fb.rb_h_nu == 1, "dims %d/%d != 1/1", fb.rb_h_ng, fb.rb_h_nu);
  for (int pI = 0; pI < NPRG; pI++) {
    const float expect = (float)m[pI].r * m[pI].r + (float)m[pI].i * m[pI].i;
    CHECK(fb.rb_channel_energy[pI] == expect,
          "8-bit energy[%d] %f != %f", pI, fb.rb_channel_energy[pI], expect);
    CHECK(fb.rb_h_re[pI][0][0] == m[pI].r && fb.rb_h_im[pI][0][0] == m[pI].i,
          "8-bit raw H[%d] (%d,%d) != (%d,%d)",
          pI, fb.rb_h_re[pI][0][0], fb.rb_h_im[pI][0][0], m[pI].r, m[pI].i);
  }
}

/* 4x1: energy must aggregate all four gNB antennas even though the stored raw
 * H is clamped to the first two. */
static void test_4x1_clamp(void)
{
  enum { NG = 4, NU = 1, NPRG = 2, PRGSZ = 3 };
  static c16_t m[NU * NG * NPRG];
  for (int gI = 0; gI < NG; gI++)
    for (int pI = 0; pI < NPRG; pI++) {
      m[iq_idx(0, gI, pI, NG, NPRG)].r = (int16_t)(7 * (gI + 1));
      m[iq_idx(0, gI, pI, NG, NPRG)].i = (int16_t)(2 * (pI + 1));
    }

  nfapi_nr_srs_normalized_channel_iq_matrix_t iq = {
      .normalized_iq_representation = 1,
      .num_gnb_antenna_elements = NG,
      .num_ue_srs_ports = NU,
      .num_prgs = NPRG,
      .prg_size = PRGSZ,
  };
  memcpy(iq.channel_matrix, m, sizeof(m));

  nr_srs_feedback_t fb = {0};
  nr_srs_extract_rb_channel_energy(&fb, &iq, 4);

  CHECK(fb.rb_h_ng == 2 && fb.rb_h_nu == 1, "dims %d/%d != 2/1", fb.rb_h_ng, fb.rb_h_nu);
  for (int pI = 0; pI < NPRG; pI++) {
    float expect = 0;
    for (int gI = 0; gI < NG; gI++) {
      const c16_t *e = &m[iq_idx(0, gI, pI, NG, NPRG)];
      expect += (float)e->r * e->r + (float)e->i * e->i;
    }
    for (int rb = pI * PRGSZ; rb < (pI + 1) * PRGSZ; rb++)
      CHECK(fb.rb_channel_energy[rb] == expect,
            "4x1 energy[rb=%d] %f != %f (must sum all 4 antennas)",
            rb, fb.rb_channel_energy[rb], expect);
  }
  /* Only the clamped 2x1 raw entries are stored */
  CHECK(fb.rb_h_re[0][0][0] == 7 && fb.rb_h_re[0][1][0] == 14,
        "clamped raw H wrong: %d/%d", fb.rb_h_re[0][0][0], fb.rb_h_re[0][1][0]);
}

/* A second report overwrites the covered range and updates the metadata. */
static void test_overwrite(void)
{
  nfapi_nr_srs_normalized_channel_iq_matrix_t iq = {
      .normalized_iq_representation = 1,
      .num_gnb_antenna_elements = 1,
      .num_ue_srs_ports = 1,
      .num_prgs = 2,
      .prg_size = 1,
  };
  c16_t first[2] = {{100, 0}, {100, 0}};
  memcpy(iq.channel_matrix, first, sizeof(first));

  nr_srs_feedback_t fb = {0};
  nr_srs_extract_rb_channel_energy(&fb, &iq, 0);
  CHECK(fb.rb_channel_energy[0] == 10000.0f, "first report energy %f", fb.rb_channel_energy[0]);

  c16_t second[2] = {{3, 4}, {3, 4}};
  memcpy(iq.channel_matrix, second, sizeof(second));
  nr_srs_extract_rb_channel_energy(&fb, &iq, 0);
  CHECK(fb.rb_channel_energy[0] == 25.0f, "second report energy %f", fb.rb_channel_energy[0]);
  CHECK(fb.rb_channel_energy[1] == 25.0f, "second report energy rb1 %f", fb.rb_channel_energy[1]);
}

int main(void)
{
  test_16bit_2x2();
  test_8bit_1x1();
  test_4x1_clamp();
  test_overwrite();
  printf("%d checks, %d failures\n", n_checks, n_fails);
  return n_fails ? 1 : 0;
}
