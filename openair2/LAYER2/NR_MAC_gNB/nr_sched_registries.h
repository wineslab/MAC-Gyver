/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * Public API of the gNB scheduler-policy registries.  One typed registry per
 * dispatch point (function pointer on gNB_MAC_INST).
 *
 * The full set of dispatch points is the NR_SCHED_HOOKS_LIST macro below.
 * Add a row there to wire up a new dispatch point.  The same list is expanded
 * three ways: in this header (declarations), in nr_sched_registries.c
 * (storage), and in gnb_config.c (YAML lookup) — keeping them in sync.
 *
 * To add a new policy implementation of an existing dispatch point: drop a
 * source file with the function plus the one-liner
 *   SCHED_REGISTRY_ADD(<reg_name>, <policy_name>, <function>);
 * and add the file to the nr_dl_policies static lib in CMakeLists.txt.  The
 * registration runs before main() and the name becomes available to the
 * corresponding "<reg_name>_policy" YAML field under MACRLCs.
 */

#ifndef NR_SCHED_REGISTRIES_H
#define NR_SCHED_REGISTRIES_H

#include "common/utils/sched_registry.h"
#include "NR_MAC_gNB/nr_mac_gNB.h"

/* Master list of dispatch points.  Single source of truth: pass in a
 * "per-row" macro and the list expands to one invocation of that macro
 * per row.  (Same pattern as FOREACH_DFTSZ in openair1/PHY/TOOLS/tools_defs.h.)
 *
 * Per-row fields: PER_HOOK(reg_name, fn_type, member, default_yaml_name)
 *   reg_name : short identifier; the registry's name (also used to build
 *              <reg>_register, <reg>_lookup, <reg>_list symbols).
 *   fn_type  : function-pointer typedef from nr_mac_gNB.h.
 *   member   : field on gNB_MAC_INST to assign.
 *   def_name : default YAML string (must match a SCHED_REGISTRY_ADD name).
 *
 * Add a new dispatch point: ONE line below; recompile. */
#define NR_SCHED_HOOKS_LIST(PER_HOOK)                                                    \
  /*       reg_name           fn_type                   member             default */   \
  PER_HOOK ( dl_rb_alloc,       nr_dl_rb_alloc_fn,        dl_rb_alloc,       "proportional_fair" ) \
  PER_HOOK ( dl_mcs_select,     nr_dl_mcs_select_fn,      dl_mcs_select,     "default"           ) \
  PER_HOOK ( dl_beam_select,    nr_dl_beam_select_fn,     dl_beam_select,    "default"           ) \
  PER_HOOK ( dl_tda_select,     nr_dl_tda_select_fn,      dl_tda_select,     "default"           ) \
  PER_HOOK ( dl_ri_pmi_select,  nr_dl_ri_pmi_select_fn,   dl_ri_pmi_select,  "default"           ) \
  PER_HOOK ( dl_lcid_alloc,     nr_dl_lcid_alloc_fn,      dl_lcid_alloc,     "default"           ) \
  PER_HOOK ( pre_processor_dl,  nr_pp_impl_dl,            pre_processor_dl,  "default"           ) \
  PER_HOOK ( ul_rb_alloc,       nr_ul_rb_alloc_fn,        ul_rb_alloc,       "proportional_fair" ) \
  PER_HOOK ( ul_mcs_select,     nr_ul_mcs_select_fn,      ul_mcs_select,     "default"           ) \
  PER_HOOK ( ul_beam_select,    nr_ul_beam_select_fn,     ul_beam_select,    "default"           ) \
  PER_HOOK ( ul_tda_select,     nr_ul_tda_select_fn,      ul_tda_select,     "default"           ) \
  PER_HOOK ( ul_ri_tpmi_select, nr_ul_ri_tpmi_select_fn,  ul_ri_tpmi_select, "default"           ) \
  PER_HOOK ( pre_processor_ul,  nr_pp_impl_ul,            pre_processor_ul,  "default"           )

/* Expand the list to one SCHED_REGISTRY_DECLARE per row. */
#define NR_SCHED_HOOK_DECLARE(reg, fn_type, member, def_name) \
  SCHED_REGISTRY_DECLARE(reg, fn_type);
NR_SCHED_HOOKS_LIST(NR_SCHED_HOOK_DECLARE)
#undef NR_SCHED_HOOK_DECLARE

#endif /* NR_SCHED_REGISTRIES_H */
