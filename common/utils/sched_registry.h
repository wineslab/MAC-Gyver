/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * Generic name->function-pointer registry, intended for scheduler policy
 * dispatch but usable for any "named callback" lookup.
 *
 * Each registry instance is typed.  The caller defines the function-pointer
 * typedef (function-pointer typedef syntax doesn't paste cleanly through a
 * macro), then declares the registry with SCHED_REGISTRY_DECLARE in a header
 * and defines it with SCHED_REGISTRY_DEFINE in exactly one TU.  Entries are
 * added by SCHED_REGISTRY_ADD in any TU; the registration runs at program
 * load via __attribute__((constructor)), so all entries are present before
 * main() begins.
 *
 * Lookups return NULL when the name is unknown; callers decide on a default.
 * Listing is provided for discoverability (e.g. logging registered names at
 * startup so config typos are obvious).
 *
 * Portability: requires __attribute__((constructor)).  Supported by GCC,
 * Clang, and ICC — the only compilers OAI builds on.
 *
 * Linker note: a constructor in a static-archive TU runs only if the linker
 * pulls in that TU.  Either (a) link policy files into the executable via an
 * OBJECT library, or (b) link the static archive with --whole-archive.
 *
 * Example:
 *   // header
 *   typedef int (*dl_rb_alloc_fn_t)(...);
 *   SCHED_REGISTRY_DECLARE(dl_rb_alloc, dl_rb_alloc_fn_t);
 *
 *   // exactly one TU
 *   SCHED_REGISTRY_DEFINE(dl_rb_alloc, dl_rb_alloc_fn_t);
 *
 *   // any TU defining a policy
 *   int my_policy(...) { ... }
 *   SCHED_REGISTRY_ADD(dl_rb_alloc, my_name, my_policy);
 */

#ifndef COMMON_UTILS_SCHED_REGISTRY_H
#define COMMON_UTILS_SCHED_REGISTRY_H

#include <stdlib.h>
#include <string.h>

/* Declare the registry's public API in a header.
 * REG  : short identifier, e.g. dl_rb_alloc
 * FN_T : function-pointer typedef defined by the caller */
#define SCHED_REGISTRY_DECLARE(REG, FN_T)                                      \
  void REG##_register(const char *name, FN_T fn);                              \
  FN_T REG##_lookup(const char *name);   /* NULL if unknown */                 \
  int REG##_list(const char **out, int max)   /* returns count */

/* Define the registry's storage and functions in exactly one TU. */
#define SCHED_REGISTRY_DEFINE(REG, FN_T)                                       \
  typedef struct REG##_node {                                                  \
    const char *name;                                                          \
    FN_T fn;                                                                   \
    struct REG##_node *next;                                                   \
  } REG##_node_t;                                                              \
  static REG##_node_t *REG##_head;                                             \
  void REG##_register(const char *name, FN_T fn)                               \
  {                                                                            \
    REG##_node_t *e = (REG##_node_t *)calloc(1, sizeof(*e));                   \
    if (!e) return;                                                            \
    e->name = name;                                                            \
    e->fn = fn;                                                                \
    e->next = REG##_head;                                                      \
    REG##_head = e;                                                            \
  }                                                                            \
  FN_T REG##_lookup(const char *name)                                          \
  {                                                                            \
    if (!name) return NULL;                                                    \
    for (REG##_node_t *e = REG##_head; e; e = e->next)                         \
      if (strcmp(e->name, name) == 0) return e->fn;                            \
    return NULL;                                                               \
  }                                                                            \
  int REG##_list(const char **out, int max)                                    \
  {                                                                            \
    int n = 0;                                                                 \
    for (REG##_node_t *e = REG##_head; e && n < max; e = e->next)              \
      out[n++] = e->name;                                                      \
    return n;                                                                  \
  }                                                                            \
  struct __sched_reg_define_##REG##_force_semicolon

/* Register an entry from any TU.  Runs as a load-time constructor.
 * NAME is a bare identifier (becomes a string); FN must be visible here. */
#define SCHED_REGISTRY_ADD(REG, NAME, FN)                                      \
  __attribute__((constructor)) static void __sched_reg_##REG##_##NAME(void)    \
  {                                                                            \
    REG##_register(#NAME, FN);                                                 \
  }                                                                            \
  struct __sched_reg_add_##REG##_##NAME##_force_semicolon


#endif /* COMMON_UTILS_SCHED_REGISTRY_H */
