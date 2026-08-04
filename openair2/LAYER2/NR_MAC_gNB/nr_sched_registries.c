/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * Storage for the gNB scheduler-policy registries — see header.  The full
 * set of dispatch points is the NR_SCHED_HOOKS_LIST / NR_SCHED_OBSERVERS_LIST
 * macros in the header.
 */

#include "nr_sched_registries.h"

#define NR_SCHED_HOOK_DEFINE(reg, fn_type, member, def_name) \
  SCHED_REGISTRY_DEFINE(reg, fn_type);
NR_SCHED_HOOKS_LIST(NR_SCHED_HOOK_DEFINE)
#undef NR_SCHED_HOOK_DEFINE

#define NR_SCHED_OBSERVER_DEFINE(reg, fn_type, member) \
  SCHED_REGISTRY_DEFINE(reg, fn_type);
NR_SCHED_OBSERVERS_LIST(NR_SCHED_OBSERVER_DEFINE)
#undef NR_SCHED_OBSERVER_DEFINE
