/****************************************************************************
 * mm/heapguard/hg_mm_hook.c
 ****************************************************************************
 * hg_mm_hook.c - transparent heap anomaly detection for NuttX mm_heap.
 ****************************************************************************
 * Metadata lives in a fixed-size side table indexed by the user pointer;
 * the allocator's return value and mm_allocnode_s layout are untouched.
 * This lets every existing caller (libc malloc/free, kernel, apps, NSH)
 * be monitored without modifying or recompiling the program under test.
 ****************************************************************************
 * Detected classes:
 *   Double-Free   : free of a pointer already in quarantine
 *   Invalid-Free  : free of a pointer never returned by mm_malloc
 *   Use-After-Free: explicit hg_mm_uaf_check() on a quarantined pointer
 *   Leak          : weighted per-call-site scan over live side-table entries
 ****************************************************************************
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_HEAPGUARD

#include <nuttx/arch.h>
#include <nuttx/heapguard.h>
#include <nuttx/irq.h>
#include <nuttx/sched.h>
#include <stdio.h>
#include <string.h>

#include "hg_internal.h"
#include "hg_mm_hook.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_HEAPGUARD_MM_SLOTS
#  define CONFIG_HEAPGUARD_MM_SLOTS 1024
#endif

#if (CONFIG_HEAPGUARD_MM_SLOTS & (CONFIG_HEAPGUARD_MM_SLOTS - 1)) != 0
#  error CONFIG_HEAPGUARD_MM_SLOTS must be a power of two
#endif

#define HG_MM_SLOTS  CONFIG_HEAPGUARD_MM_SLOTS
#define HG_MM_MASK   (HG_MM_SLOTS - 1)
#define HG_MM_BT     8
#define HG_CAP(v, c) ((v) > (c) ? (c) : (v))

enum hg_mm_state_e
{
  HG_MM_EMPTY = 0,
  HG_MM_LIVE  = 1,
  HG_MM_QUAR  = 2
};

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct hg_mm_entry_s
{
  FAR void *ptr;
  FAR void *site;                 /* real caller frame, not backtrace self */

  size_t    size;
  uint64_t  seq;
  uint64_t  alloc_tick;
  uint64_t  free_tick;
  int       pid;
  char      comm[HG_COMM_LEN];
  FAR void *alloc_stack[HG_MM_BT];
  int       alloc_depth;
  FAR void *free_stack[HG_MM_BT];
  int       free_depth;
  uint8_t   state;
  uint8_t   canary_valid;
};

struct hg_mm_site_s
{
  FAR void *site;
  uint64_t  live;
  uint64_t  live_bytes;
  uint64_t  first_tick;
  FAR void *stack[HG_MM_BT];
  int       depth;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct hg_mm_entry_s g_hg_mm[HG_MM_SLOTS];
static bool                 g_hg_mm_ready;
static bool                 g_hg_mm_busy;
static int                  g_hg_mm_internal;
static uint64_t             g_hg_mm_start_tick;
static uint64_t             g_hg_mm_seq;
static uint64_t             g_hg_mm_live;
static struct hg_mm_site_s  g_hg_mm_prev[32];
static uint64_t             g_hg_mm_df;
static uint64_t             g_hg_mm_invalid;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static unsigned int hg_mm_hash(FAR void *p)
{
  uintptr_t v = (uintptr_t)p;

  v ^= v >> 16;
  return (unsigned int)((v * 2654435761UL) & HG_MM_MASK);
}

/* Look up an exact pointer, or return a slot for insertion.  Empty slots
 * are preferred; otherwise the oldest quarantined entry is reclaimed.
 */

static int hg_mm_find_or_slot(FAR void *p, bool *found)
{
  unsigned int start = hg_mm_hash(p);
  int          quar  = -1;
  int          i;

  for (i = 0; i < HG_MM_SLOTS; i++)
    {
      unsigned int idx = (start + (unsigned int)i) & HG_MM_MASK;
      FAR struct hg_mm_entry_s *e = &g_hg_mm[idx];

      if (e->state == HG_MM_EMPTY)
        {
          *found = false;
          return (int)idx;
        }

      if (e->ptr == p && e->state != HG_MM_EMPTY)
        {
          *found = true;
          return (int)idx;
        }

      if (e->state == HG_MM_QUAR && quar < 0)
        {
          quar = (int)idx;
        }
    }

  *found = false;
  return quar;
}

static int hg_mm_find_exact(FAR const void *p)
{
  unsigned int start = hg_mm_hash((FAR void *)p);
  int          i;

  for (i = 0; i < HG_MM_SLOTS; i++)
    {
      unsigned int idx = (start + (unsigned int)i) & HG_MM_MASK;
      FAR struct hg_mm_entry_s *e = &g_hg_mm[idx];

      if (e->state == HG_MM_EMPTY)
        {
          return -1;
        }

      if (e->ptr == p)
        {
          return (int)idx;
        }
    }

  return -1;
}

static uint64_t hg_mm_canary(size_t size, uint64_t seq)
{
  return HG_CANARY_SEED ^ ((uint64_t)size << 32) ^ (seq & 0xffffffffull);
}

static void hg_mm_canary_write(FAR struct hg_mm_entry_s *e)
{
  size_t   n = CONFIG_HEAPGUARD_CANARY_BYTES < 8 ?
               CONFIG_HEAPGUARD_CANARY_BYTES : 8;
  uint64_t v = hg_mm_canary(e->size, e->seq);

  memcpy((FAR char *)e->ptr + e->size, &v, n);
}

static bool hg_mm_canary_ok(FAR struct hg_mm_entry_s *e)
{
  size_t   n = CONFIG_HEAPGUARD_CANARY_BYTES < 8 ?
               CONFIG_HEAPGUARD_CANARY_BYTES : 8;
  uint64_t expect = hg_mm_canary(e->size, e->seq);
  uint64_t actual = 0;

  memcpy(&actual, (FAR char *)e->ptr + e->size, n);
  return actual == expect;
}

/* Strip backtrace-internal and hook frames so reported stacks start at
 * the real caller of malloc/free.
 */

static void hg_mm_copy_stack(FAR void **dst, int *dst_depth,
                             FAR void * const *src, int src_depth,
                             int skip)
{
  int n = src_depth > skip ? src_depth - skip : 0;

  if (n > 16)
    {
      n = 16;
    }

  if (n > 0)
    {
      memcpy(dst, src + skip, (size_t)n * sizeof(FAR void *));
    }

  *dst_depth = n;
}

static void hg_mm_report(enum hg_error_e err,
                         FAR struct hg_mm_entry_s *e,
                         FAR void **fault_stack, int fault_depth)
{
  struct hg_report_s r;

  memset(&r, 0, sizeof(r));
  r.err         = err;
  r.addr        = e->ptr;
  r.size        = e->size;
  r.seq         = e->seq;
  r.pid         = e->pid;
  memcpy(r.comm, e->comm, sizeof(r.comm));
  hg_mm_copy_stack(r.alloc_stack, &r.alloc_depth,
                   e->alloc_stack, e->alloc_depth, 6);
  hg_mm_copy_stack(r.free_stack, &r.free_depth,
                   e->free_stack, e->free_depth, 6);

  if (fault_stack && fault_depth > 0)
    {
      hg_mm_copy_stack(r.fault_stack, &r.fault_depth,
                       fault_stack, fault_depth, 3);
    }

  g_hg_errors++;
  if (err == HG_ERR_DOUBLE_FREE)
    {
      g_hg_mm_df++;
    }
  else if (err == HG_ERR_INVALID_FREE)
    {
      g_hg_mm_invalid++;
    }

  hg_report_print(&r);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

void hg_mm_enable(void)
{
  irqstate_t flags = enter_critical_section();

  g_hg_mm_ready = true;
  g_hg_mm_start_tick = hg_port_now_ms();
  leave_critical_section(flags);
}

void hg_mm_begin_internal(void)
{
  irqstate_t flags = enter_critical_section();

  g_hg_mm_internal++;
  leave_critical_section(flags);
}

void hg_mm_end_internal(void)
{
  irqstate_t flags = enter_critical_section();

  if (g_hg_mm_internal > 0)
    {
      g_hg_mm_internal--;
    }

  leave_critical_section(flags);
}

void hg_mm_on_alloc(FAR void *ptr, size_t size)
{
  irqstate_t flags;
  FAR void  *bt[HG_MM_BT];
  int        depth = 0;
  bool       found = false;
  int        idx;

  if (ptr == NULL)
    {
      return;
    }

  flags = enter_critical_section();
  if (g_hg_mm_busy || g_hg_mm_internal > 0)
    {
      leave_critical_section(flags);
      return;
    }

  g_hg_mm_busy = true;

  if (g_hg_mm_ready)
    {
      /* Keep the critical section held across backtrace: on sim,
       * host backtrace() allocates via NuttX malloc and must not be
       * recorded as a program allocation.
       */

      depth = hg_port_backtrace(bt, HG_MM_BT);
      if (depth < 0)
        {
          depth = 0;
        }
    }

  idx = hg_mm_find_or_slot(ptr, &found);
  if (idx >= 0)
    {
      FAR struct hg_mm_entry_s *e = &g_hg_mm[idx];
      uint64_t now = g_hg_mm_ready ? hg_port_now_ms() : 0;

      if (found && e->state == HG_MM_LIVE)
        {
          /* Allocator returned an address still tracked as live. */

          g_hg_mm_live--;
        }

      memset(e, 0, sizeof(*e));
      e->ptr        = ptr;
      e->size       = size;
      e->seq        = ++g_hg_mm_seq;
      e->alloc_tick = now;
      e->state      = HG_MM_LIVE;

      if (g_hg_mm_ready)
        {
          memcpy(e->alloc_stack, bt, (size_t)depth * sizeof(FAR void *));
          e->alloc_depth = depth;
          /* On sim the first 3 frames are host_backtrace/up_backtrace/
           * hg_port_backtrace, followed by hg_mm_on_alloc/mm_malloc/malloc.
           * Frame 6 is the actual caller of malloc.
           */

          e->site = depth > 6 ? bt[6] :
                    (depth > 0 ? bt[depth - 1] : NULL);
          e->pid = hg_port_getpid();
          hg_port_getcomm(e->comm, sizeof(e->comm));
          hg_mm_canary_write(e);
          e->canary_valid = 1;
        }

      g_hg_mm_live++;
    }

  g_hg_mm_busy = false;
  leave_critical_section(flags);
}

bool hg_mm_on_free(FAR void *ptr)
{
  irqstate_t flags;
  struct hg_mm_entry_s report_entry;
  enum hg_error_e err = HG_OK;
  bool       suppress = false;
  int        idx;

  if (ptr == NULL)
    {
      return true;
    }

  memset(&report_entry, 0, sizeof(report_entry));
  flags = enter_critical_section();
  if (g_hg_mm_busy || g_hg_mm_internal > 0)
    {
      leave_critical_section(flags);
      return true;
    }

  g_hg_mm_busy = true;
  idx = hg_mm_find_exact(ptr);

  if (idx < 0)
    {
      /* Unknown pointer: invalid free, unless it predates tracking init. */

      if (g_hg_mm_ready)
        {
          report_entry.ptr = ptr;
          err = HG_ERR_INVALID_FREE;
          suppress = true;
        }
    }
  else
    {
      FAR struct hg_mm_entry_s *e = &g_hg_mm[idx];

      if (e->state == HG_MM_QUAR)
        {
          report_entry = *e;
          err = HG_ERR_DOUBLE_FREE;
          suppress = true;
        }
      else if (e->state == HG_MM_LIVE)
        {
          if (e->canary_valid && !hg_mm_canary_ok(e))
            {
              report_entry = *e;
              err = HG_ERR_HEAP_OVERFLOW;
            }

          e->state = HG_MM_QUAR;
          e->free_tick = g_hg_mm_ready ? hg_port_now_ms() : 0;
          e->free_depth = g_hg_mm_ready ?
            hg_port_backtrace(e->free_stack, HG_MM_BT) : 0;
          if (e->free_depth < 0)
            {
              e->free_depth = 0;
            }

          if (g_hg_mm_live > 0)
            {
              g_hg_mm_live--;
            }
        }
    }

  leave_critical_section(flags);

  if (err != HG_OK)
    {
      /* Report outside the critical section; busy stays set to avoid
       * recursion if the logging path allocates memory.
       */

      hg_mm_report(err, &report_entry, NULL, 0);
      g_hg_mm_busy = false;
      return !suppress;
    }

  g_hg_mm_busy = false;
  return true;
}

void hg_mm_on_realloc(FAR void *oldptr, FAR void *newptr, size_t size)
{
  irqstate_t flags;
  int        idx;

  if (newptr == NULL)
    {
      return;
    }

  flags = enter_critical_section();
  if (g_hg_mm_busy || g_hg_mm_internal > 0)
    {
      leave_critical_section(flags);
      return;
    }

  g_hg_mm_busy = true;
  idx = hg_mm_find_exact(newptr);
  if (idx >= 0 && g_hg_mm[idx].state == HG_MM_LIVE)
    {
      g_hg_mm[idx].size = size;
      if (g_hg_mm_ready)
        {
          hg_mm_canary_write(&g_hg_mm[idx]);
          g_hg_mm[idx].canary_valid = 1;
        }
    }

  if (oldptr && oldptr != newptr)
    {
      int oidx = hg_mm_find_exact(oldptr);

      if (oidx >= 0 && g_hg_mm[oidx].state == HG_MM_LIVE)
        {
          g_hg_mm[oidx].state = HG_MM_QUAR;
          g_hg_mm[oidx].free_tick = g_hg_mm_ready ?
            hg_port_now_ms() : 0;
          if (g_hg_mm_live > 0)
            {
              g_hg_mm_live--;
            }
        }
    }

  g_hg_mm_busy = false;
  leave_critical_section(flags);
}

int hg_mm_uaf_check(FAR const void *ptr)
{
  irqstate_t flags;
  FAR void  *bt[HG_MM_BT];
  int        depth;
  int        idx;
  int        ret = 0;

  if (ptr == NULL || !g_hg_mm_ready)
    {
      return 0;
    }

  flags = enter_critical_section();
  if (g_hg_mm_busy || g_hg_mm_internal > 0)
    {
      leave_critical_section(flags);
      return 0;
    }

  g_hg_mm_busy = true;
  idx = hg_mm_find_exact(ptr);
  if (idx >= 0 && g_hg_mm[idx].state == HG_MM_QUAR)
    {
      struct hg_mm_entry_s snapshot = g_hg_mm[idx];

      leave_critical_section(flags);
      depth = hg_port_backtrace(bt, HG_MM_BT);
      g_hg_mm_busy = false;
      hg_mm_report(HG_ERR_USE_AFTER_FREE, &snapshot, bt,
                   depth > 0 ? depth : 0);
      return 1;
    }

  g_hg_mm_busy = false;
  leave_critical_section(flags);
  return ret;
}

/* Weighted per-call-site leak scan, mirroring hg_leak.c's four features. */

int hg_mm_leak_scan(int verbose)
{
  static struct hg_mm_site_s sites[32];
  static bool                baselined;
  uint64_t                   now;
  char                       line[256];
  int                        nsites = 0;
  int                        total  = 0;
  int                        i;

  if (g_hg_mm_ready == 0 || g_hg_cfg.leak_scan == 0)
    {
      return 0;
    }

  now = hg_port_now_ms();
  memset(sites, 0, sizeof(sites));

  for (i = 0; i < HG_MM_SLOTS; i++)
    {
      FAR struct hg_mm_entry_s *e = &g_hg_mm[i];
      FAR void *key;
      int       j;

      if (e->state != HG_MM_LIVE || e->site == NULL)
        {
          continue;
        }

      key = e->site;
      for (j = 0; j < nsites; j++)
        {
          if (sites[j].site == key)
            {
              break;
            }
        }

      if (j == nsites && nsites < 32)
        {
          sites[nsites].site = key;
          sites[nsites].first_tick = e->alloc_tick;
          sites[nsites].depth = e->alloc_depth;
          memcpy(sites[nsites].stack, e->alloc_stack,
                 sizeof(sites[j].stack));
          nsites++;
        }
      else if (j == nsites)
        {
          continue;
        }

      sites[j].live++;
      sites[j].live_bytes += e->size;
      if (e->alloc_tick < sites[j].first_tick)
        {
          sites[j].first_tick = e->alloc_tick;
        }
    }

  /* Scans during the first 10 seconds establish the baseline of persistent
   * boot/NSH allocations; later scans only warn on sites still growing.
   */

  if (baselined == 0 || now - g_hg_mm_start_tick < 10000)
    {
      baselined = true;
      memcpy(g_hg_mm_prev, sites, sizeof(sites));
      return 0;
    }

  for (i = 0; i < nsites; i++)
    {
      FAR struct hg_mm_site_s *prev = NULL;
      FAR struct hg_mm_site_s *s = &sites[i];
      int age;
      int dup;
      int sz;
      int score;
      int j;

      if (s->live < 2)
        {
          continue;
        }

      /* Look up previous live count from the saved per-site table. */

      for (j = 0; j < 32; j++)
        {
          if (g_hg_mm_prev[j].site == s->site)
            {
              prev = &g_hg_mm_prev[j];
              break;
            }
        }

      if (prev && s->live < prev->live + 2)
        {
          continue;                 /* stable persistent allocation site  */
        }

      age   = (int)HG_CAP((now > s->first_tick ?
                           now - s->first_tick : 0) / 1000, 60);
      dup   = (int)HG_CAP(s->live, 32);
      sz    = (int)HG_CAP(s->live_bytes / 256, 64);
      score = g_hg_cfg.w_age  * age
            + g_hg_cfg.w_dup  * dup
            + g_hg_cfg.w_size * sz
            + g_hg_cfg.w_grow * dup;

      if (score >= g_hg_cfg.leak_threshold)
        {
          total++;
          if (verbose)
            {
              snprintf(line, sizeof(line),
                "[MM-LEAK] score=%d thr=%d site=%p live=%llu bytes=%llu\n",
                score, g_hg_cfg.leak_threshold, s->site,
                (unsigned long long)s->live,
                (unsigned long long)s->live_bytes);
              hg_port_print(line);
            }
        }
    }

  memcpy(g_hg_mm_prev, sites, sizeof(sites));
  return total;
}

uint64_t hg_mm_error_count(void)
{
  return g_hg_mm_df + g_hg_mm_invalid;
}

#endif /* CONFIG_HEAPGUARD */
