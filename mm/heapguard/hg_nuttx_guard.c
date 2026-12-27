/****************************************************************************
 * mm/heapguard/hg_nuttx_guard.c
 *
 * hg_nuttx_guard.c - NuttX MMU guard-page object management (proj64)
 *
 * kfence-style guarded allocations: place the object at the tail of an
 * mmap'd page followed by a PROT_NONE guard page.  A right overflow faults
 * on the guard page; a freed object's page is reprotected so any access
 * faults as use-after-free.  The SIGSEGV handler classifies the fault and
 * prints a heapguard report, then unprotects the faulting page so the
 * target can resume (mirrors the proven Linux prototype in src/hg_linux.c).
 *
 * Built only when CONFIG_HEAPGUARD=y.  On targets without MMU
 * (CONFIG_ARCH_USE_MMU not set) all functions degrade to the software-only
 * path: alloc returns NULL, so the core falls back to
 * canary/poison/quarantine.
 ***************************************************************************
 */

/****************************************************************************
 * Included Files
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_HEAPGUARD

#include <stdint.h>
#include <string.h>
#include <signal.h>

#include <nuttx/heapguard.h>
#include <nuttx/hg_internal.h>
#include <nuttx/irq.h>               /* enter_critical_section()            */

#ifdef CONFIG_ARCH_USE_MMU

/* ---------------------------- guard object table ------------------------ */

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define HG_GUARD_MAX 128

struct hg_guard_obj_s
{
  void   *region;                    /* 2-page mapping base                */

  void   *obj_page;                  /* first (object) page                */

  void   *user;                      /* pointer returned to caller         */

  size_t  size;
  size_t  page_size;

  int     active;                    /* 1 alive, 0 freed (page PROT_NONE)  */

  int     used;
};

static struct hg_guard_obj_s g_guard_objs[HG_GUARD_MAX];

/****************************************************************************
 * Name: hg_nuttx_guard_alloc
 ***************************************************************************
 */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

void *hg_nuttx_guard_alloc(size_t size, struct hg_block_s *b)
{
  size_t page;
  void *region;
  void *user;
  int i;
  int slot = -1;

  if (size == 0 || size > 4096)
    {
      return NULL;                    /* guard only fits small objects      */
    }

  irqstate_t flags = enter_critical_section();

  for (i = 0; i < HG_GUARD_MAX; i++)
    {
      if (g_guard_objs[i].used == 0)
        {
          slot = i;
          break;
        }
    }

  leave_critical_section(flags);
  if (slot < 0)
    {
      return NULL;                    /* table full -> software path        */
    }

  region = hg_port_guard_map(&page);  /* provided by hg_nuttx.c (MMU path) */

  if (region == NULL)
    {
      return NULL;
    }

  /* Place object at the tail: overflow to the right hits the guard page. */

  user = (char *)region + page - size;

  b->guard_region = region;
  b->page_size = page;

  flags = enter_critical_section();
  g_guard_objs[slot].region = region;
  g_guard_objs[slot].obj_page = region;
  g_guard_objs[slot].user = user;
  g_guard_objs[slot].size = size;
  g_guard_objs[slot].page_size = page;
  g_guard_objs[slot].active = 1;
  g_guard_objs[slot].used = 1;
  leave_critical_section(flags);

  return user;
}

/****************************************************************************
 * Name: hg_nuttx_guard_free
 ***************************************************************************
 */

void hg_nuttx_guard_free(struct hg_block_s *b)
{
  int i;

  if (b == NULL || b->guard_region == NULL)
    {
      return;
    }

  irqstate_t flags = enter_critical_section();

  for (i = 0; i < HG_GUARD_MAX; i++)
    {
      if (g_guard_objs[i].used &&
          g_guard_objs[i].region == b->guard_region)
        {
          g_guard_objs[i].active = 0; /* any access now faults (UAF)       */

          hg_port_guard_protect(g_guard_objs[i].obj_page, b->page_size);
          break;
        }
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: hg_nuttx_guard_release
 ***************************************************************************
 * Reclaim guard mapping and object slot when quarantine evicts an entry.
 ****************************************************************************/

void hg_nuttx_guard_release(struct hg_block_s *b)
{
  int i;

  if (b == NULL || b->guard_region == NULL)
    {
      return;
    }

  irqstate_t flags = enter_critical_section();

  for (i = 0; i < HG_GUARD_MAX; i++)
    {
      if (g_guard_objs[i].used &&
          g_guard_objs[i].region == b->guard_region)
        {
          hg_port_guard_unmap(g_guard_objs[i].region,
                              g_guard_objs[i].page_size);
          memset(&g_guard_objs[i], 0, sizeof(g_guard_objs[i]));
          break;
        }
    }

  leave_critical_section(flags);

  if (b->base != NULL)
    {
      hg_port_raw_free(b->base);
    }
}

/****************************************************************************
 * Name: hg_nuttx_guard_fault
 *
 * Description:
 *   Classify a SIGSEGV originating from a guarded region.  Returns 1 if the
 *   fault belonged to us (and was reported + made resumable), 0 otherwise.
 ***************************************************************************
 */

static int hg_nuttx_guard_fault(uintptr_t fa)
{
  struct hg_report_s r;
  void *bt[HG_MAX_BT];
  int depth;
  int i;
  int k;

  depth = hg_port_backtrace(bt, HG_MAX_BT);

  irqstate_t flags = enter_critical_section();

  for (i = 0; i < HG_GUARD_MAX; i++)
    {
      uintptr_t page;
      size_t ps;
      int is_guard_page;

      enum hg_error_e e;
      struct hg_block_s *b;

      if (g_guard_objs[i].used == 0)
        {
          continue;
        }

      page = (uintptr_t)g_guard_objs[i].obj_page;
      ps = g_guard_objs[i].page_size;
      if (fa < page || fa >= page + ps * 2)
        {
          continue;
        }

      is_guard_page = (fa >= page + ps);
      e = g_guard_objs[i].active
            ? (is_guard_page ? HG_ERR_HEAP_OVERFLOW : HG_ERR_HEAP_UNDERFLOW)
            : HG_ERR_USE_AFTER_FREE;

      memset(&r, 0, sizeof(r));
      r.err = e;
      r.fault_addr = (void *)fa;
      r.addr = g_guard_objs[i].user;
      r.size = g_guard_objs[i].size;
      r.pid = hg_port_getpid();
      hg_port_getcomm(r.comm, sizeof(r.comm));
      r.fault_depth = depth < 16 ? depth : 16;
      for (k = 0; k < r.fault_depth; k++)
        {
          r.fault_stack[k] = bt[k];
        }

      b = hg_find_live(g_guard_objs[i].user);
      if (b != NULL)
        {
          r.seq = b->seq;
          r.alloc_depth = b->alloc_depth;
          for (k = 0; k < b->alloc_depth && k < 16; k++)
            {
              r.alloc_stack[k] = b->alloc_stack[k];
            }

          r.free_depth = b->free_depth;
          for (k = 0; k < b->free_depth && k < 16; k++)
            {
              r.free_stack[k] = b->free_stack[k];
            }
        }

      g_hg_errors++;
      if (e == HG_ERR_HEAP_OVERFLOW || e == HG_ERR_HEAP_UNDERFLOW)
        {
          g_hg_stats.err_overflow++;
        }
      else
        {
          g_hg_stats.err_uaf++;
        }

      /* Unprotect the faulting page so execution can resume after report. */

      hg_port_guard_unprotect((void *)(fa & ~((uintptr_t)ps - 1)), ps);
      leave_critical_section(flags);

      hg_report_print(&r);
      return 1;
    }

  leave_critical_section(flags);
  return 0;
}

/****************************************************************************
 * Name: hg_nuttx_segv_handler
 ***************************************************************************
 */

static void hg_nuttx_segv_handler(int signo, siginfo_t *siginfo,
                                  void *context)
{
  uintptr_t fa;

  (void)context;
  fa = siginfo != NULL ? (uintptr_t)siginfo->si_addr : 0;

  if (hg_nuttx_guard_fault(fa) == 0)
    {
      /* Not ours: nothing else we can safely do from a signal context. */

      (void)signo;
    }
}

/****************************************************************************
 * Name: hg_nuttx_guard_signal_init
 ***************************************************************************
 */

void hg_nuttx_guard_signal_init(void)
{
  struct sigaction sa;

  memset(&sa, 0, sizeof(sa));
  sa.sa_sigaction = hg_nuttx_segv_handler;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = SA_SIGINFO | SA_NODEFER;
  (void)sigaction(SIGSEGV, &sa, NULL);
}

#else  /* !CONFIG_ARCH_USE_MMU -- software-only path */

void *hg_nuttx_guard_alloc(size_t size, struct hg_block_s *b)
{
  (void)size;
  (void)b;
  return NULL;                       /* fall back to canary/poison/quarantine */
}

void hg_nuttx_guard_free(struct hg_block_s *b)
{
  (void)b;
}

void hg_nuttx_guard_signal_init(void)
{
  /* No MMU: rely on the software path; no fault handler needed. */
}

#endif /* CONFIG_ARCH_USE_MMU */

#endif /* CONFIG_HEAPGUARD */
