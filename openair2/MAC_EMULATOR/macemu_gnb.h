/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * MAC emulator gNB runtime state used by emulator-only scheduler policies.
 */

#ifndef MACEMU_GNB_H
#define MACEMU_GNB_H

#include <stdint.h>

int macemu_gnb_get_ue_id(uint16_t rnti);
double macemu_gnb_get_time_s(void);

#endif /* MACEMU_GNB_H */
