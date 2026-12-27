/****************************************************************************
 * include/nuttx/hg_internal.h
 *
 * hg_internal.h - internal shared structures (not part of public API)
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __HG_INTERNAL_H__
#define __HG_INTERNAL_H__

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdio.h>
#include "heapguard.h"
#include "hg_port.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define HG_MAGIC_ALIVE   0x4847414c5645000ULL   /* "HGALIVE" */
#define HG_MAGIC_FREED   0x4847465245454400ULL  /* "HGFREED" */
#define HG_CANARY_SEED   0xA5C3E71B4D2F6000ULL

#ifndef HG_MAX_BT
#define HG_MAX_BT        16
#endif
#ifndef HG_COMM_LEN
#define HG_COMM_LEN      32
#endif
#ifndef HG_DEFAULT_QUARANTINE
#define HG_DEFAULT_QUARANTINE 32
#endif
#ifndef HG_DEFAULT_CANARY
#define HG_DEFAULT_CANARY 8
#endif

/* Per-block header, stored before the user pointer. --------------------- */

struct hg_block_s
{
  uint64_t magic;                 /* HG_MAGIC_ALIVE / HG_MAGIC_FREED       */
  size_t   size;                  /* requested size                        */
  uint64_t seq;                   /* allocation sequence                   */
  uint64_t alloc_tick;            /* allocation time (ms)                  */
  void    *user;                  /* pointer returned to caller            */
  void    *base;                  /* raw allocation base                   */
  size_t   total;                 /* total raw size incl header+canary     */
  int      guarded;               /* 1 if backed by guard page             */
  void    *guard_region;          /* guard mapping base (guarded blocks)   */
  size_t   page_size;
  int      pid;
  char     comm[HG_COMM_LEN];
  void    *alloc_stack[HG_MAX_BT];
  int      alloc_depth;
  void    *free_stack[HG_MAX_BT];
  int      free_depth;
  struct hg_block_s *next;        /* doubly-linked live list link          */
  struct hg_block_s *prev;        /* doubly-linked live list link          */
  struct hg_block_s *hash_next;   /* live hash bucket link                 */
};

/* Quarantine entry for UAF / double-free detection. ---------------------- */

struct hg_quarantine_s
{
  void  *user;
  size_t size;
  size_t accounted;               /* bytes held by this slot for accounting */
  struct hg_block_s snapshot;     /* copy of header at time of free        */
};

/* Per call-site aggregation for leak scoring. ---------------------------- */

struct hg_site_s
{
  void     *site;                 /* call-site return address (key)        */
  uint64_t  live;                 /* currently live blocks from this site  */
  uint64_t  live_bytes;
  uint64_t  alloc_count;
  uint64_t  free_count;
  uint64_t  first_tick;
  uint64_t  last_tick;
  uint64_t  first_live_tick;      /* start of current non-zero live episode */
  void     *stack[HG_MAX_BT];
  int       depth;
  struct hg_site_s *next;
  struct hg_site_s *hash_next;
};

/* Globals shared across core/leak/report (defined in hg_core.c). --------- */

extern struct hg_config_s   g_hg_cfg;
extern struct hg_block_s   *g_hg_live;
extern uint64_t             g_hg_seq;
extern uint64_t             g_hg_errors;
extern struct hg_stats_s    g_hg_stats;

/* internal helpers ------------------------------------------------------- */

struct hg_block_s *hg_find_live(void *user);
void  hg_insert_live(struct hg_block_s *b);
void  hg_remove_live(struct hg_block_s *b);
void  hg_report_raw(enum hg_error_e err, struct hg_block_s *b,
                    void *fault_addr, void **fault_stack, int fault_depth);
void *hg_guard_alloc(size_t size, struct hg_block_s *b);
void  hg_guard_free(struct hg_block_s *b);
void  hg_guard_release(struct hg_block_s *b);

/* NuttX MMU guard backend (hg_nuttx_guard.c); no-op without MMU. --------- */

void *hg_nuttx_guard_alloc(size_t size, struct hg_block_s *b);
void  hg_nuttx_guard_free(struct hg_block_s *b);
void  hg_nuttx_guard_release(struct hg_block_s *b);
void  hg_nuttx_guard_signal_init(void);
void  hg_leak_on_alloc(struct hg_block_s *b);
void  hg_leak_on_free(struct hg_block_s *b);

#ifdef __cplusplus
}
#endif

#endif /* __HG_INTERNAL_H__ */
