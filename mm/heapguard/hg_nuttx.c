/****************************************************************************
 * mm/heapguard/hg_nuttx.c
 *
 * hg_nuttx.c - NuttX kernel platform implementation of heapguard port layer.
 *
 * This file implements the hg_port_* interface for NuttX kernel space.
 * It is built into the kernel when CONFIG_HEAPGUARD is enabled.
 *
 * Key differences from the Linux prototype:
 *   - allocator: kmm_malloc/kmm_free (kernel heap), never our own hooks
 *   - lock:       irqspinlock / sem_t taken with sched_lock (simple, robust)
 *   - backtrace:  up_backtrace() (arch-provided)
 *   - identity:   getpid() + current task name via nxsched_get_tcb()
 *   - guard page: mprotect() is available in NuttX with MMU enabled
 *                 (CONFIG_MM_KERNEL_HEAP + CONFIG_ARCH_USE_MMU).  On
 *                 MMU-less
 *                 targets hg_port_guard_map returns NULL and the detector
 *                 transparently falls back to the pure-software path.
 *
 * SPDX-License-Identifier: Apache-2.0
 ***************************************************************************
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_HEAPGUARD

#include <nuttx/mm/mm.h>
#include <nuttx/sched.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>              /* up_backtrace() declaration          */
#include <nuttx/syslog/syslog.h>
#include <syslog.h>                 /* LOG_ERR priority macro              */
#include <sched.h>
#include <string.h>
#include <stdio.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>                 /* getpid() declaration                */

#include "hg_internal.h"
#ifdef CONFIG_HEAPGUARD_MM_TRANSPARENT
#  include "hg_mm_hook.h"
#endif

#ifdef CONFIG_ARCH_USE_MMU
#include <nuttx/mm/mmap.h>
#include <sys/mman.h>
#endif

/* ---------------------------- raw memory -------------------------------- */

/* Kernel heap allocator from NuttX.
 * kmm_malloc is declared in nuttx/mm/mm.h.
 */

void *hg_sys_malloc(size_t n)
{
  return kmm_malloc(n);
}
void  hg_sys_free(void *p)
{
  kmm_free(p);
}
void *hg_sys_realloc(void *p, size_t n)
{
  return kmm_realloc(p, n);
}

void *hg_port_raw_alloc(size_t size)
{
  return kmm_malloc(size);
}
void  hg_port_raw_free(void *p)
{
  kmm_free(p);
}
void *hg_port_raw_realloc(void *p, size_t size)
{
  return kmm_realloc(p, size);
}
void  hg_port_raw_memset(void *p, int c, size_t n)
{
  memset(p, c, n);
}
void  hg_port_raw_memcpy(void *d, const void *s, size_t n)
{
  memcpy(d, s, n);
}

/* ---------------------------- synchronization --------------------------- */

/* enter_critical_section() disables preemption/interrupts and returns the
 * previous state; we save it and restore it on unlock.  Heapguard critical
 * sections are tiny (list updates only), so this is both safe and cheap. --
 */

static irqstate_t g_hg_flags;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

void hg_port_lock(void)
{
  g_hg_flags = enter_critical_section();
}

void hg_port_unlock(void)
{
  leave_critical_section(g_hg_flags);
}

/* ---------------------------- backtrace --------------------------------- */

int hg_port_backtrace(void **bt, int max)
{
#ifdef CONFIG_SCHED_BACKTRACE
  /* NuttX master signature: up_backtrace(tcb, buffer, size, skip).
   * tcb=NULL means the currently running task; skip=0 includes this frame.
   */

#ifdef CONFIG_HEAPGUARD_MM_TRANSPARENT
  hg_mm_begin_internal();
#endif
  int n = up_backtrace(NULL, bt, max, 0);
#ifdef CONFIG_HEAPGUARD_MM_TRANSPARENT
  hg_mm_end_internal();
#endif
  return n;
#else
  return 0;
#endif
}

/* ---------------------------- identity ---------------------------------- */

int hg_port_getpid(void)
{
  return (int)getpid();
}

void hg_port_getcomm(char *buf, size_t len)
{
  FAR struct tcb_s *tcb = nxsched_self();

  if (tcb && tcb->name)
    {
      strncpy(buf, tcb->name, len - 1);
      buf[len - 1] = '\0';
    }
  else
    {
      snprintf(buf, len, "pid-%d", (int)getpid());
    }
}

/* ---------------------------- time -------------------------------------- */

uint64_t hg_port_now_ms(void)
{
  struct timespec ts;

  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

/* ---------------------------- output ------------------------------------ */

void hg_port_print(const char *s)
{
  /* syslog goes to the console and is safe from most contexts. */

  syslog(LOG_ERR, "%s", s);
}

/* ---------------------------- guard pages ------------------------------- */

/* NuttX mprotect() requires MMU.  When unavailable we return NULL and the
 * core uses the software-only path (canary + poison + quarantine). --------
 */
#ifdef CONFIG_ARCH_USE_MMU

void *hg_port_guard_map(size_t *page_size)
{
  long ps = sysconf(_SC_PAGESIZE);
  size_t page = ps > 0 ? (size_t)ps : 4096;

  void *region = mmap(NULL, page * 2, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);

  if (region == (void *)-1)
    {
      return NULL;
    }

  if (mprotect((char *)region + page, page, PROT_NONE) != 0)
    {
      munmap(region, page * 2);
      return NULL;
    }

  *page_size = page;
  return region;
}

void hg_port_guard_protect(void *obj_page, size_t page_size)
{
  mprotect(obj_page, page_size, PROT_NONE);
}

void hg_port_guard_unprotect(void *guard_page, size_t page_size)
{
  mprotect(guard_page, page_size, PROT_READ | PROT_WRITE);
}

void hg_port_guard_unmap(void *region, size_t page_size)
{
  munmap(region, page_size * 2);
}

/* NuttX guard object management mirrors the Linux prototype; omitted here
 * for brevity and included in nuttx/hg_nuttx_guard.c in the full patch. ---
 */
#else  /* !CONFIG_ARCH_USE_MMU */

void *hg_port_guard_map(size_t *page_size)
{
  (void)page_size;
  return NULL;                      /* software path only on MMU-less MCU   */
}

void hg_port_guard_protect(void *p, size_t s)
{
  (void)p;
  (void)s;
}

void hg_port_guard_unprotect(void *p, size_t s)
{
  (void)p;
  (void)s;
}

void hg_port_guard_unmap(void *p, size_t s)
{
  (void)p;
  (void)s;
}

#endif /* CONFIG_ARCH_USE_MMU */

/* Install MMU guard-page SIGSEGV handler (no-op on MMU-less targets). ---- */

void hg_port_signal_init(void)
{
  hg_nuttx_guard_signal_init();
}

/* ---------------------------- guard object mgmt ------------------------- */

/* On NuttX we use the SOFTWARE path by design: most target MCUs lack an MMU,
 * so guard pages are unavailable.  Returning NULL makes the core fall back
 * to canary + poison + quarantine automatically.  For MMU-enabled targets,
 * a port can implement kfence-style mmap objects here. --------------------
 */

void *hg_guard_alloc(size_t size, struct hg_block_s *b)
{
  return hg_nuttx_guard_alloc(size, b);  /* MMU: kfence object; else NULL */
}

void hg_guard_free(struct hg_block_s *b)
{
  hg_nuttx_guard_free(b);
}

void hg_guard_release(struct hg_block_s *b)
{
#ifdef CONFIG_ARCH_USE_MMU
  hg_nuttx_guard_release(b);
#else
  if (b != NULL && b->base != NULL)
    {
      hg_port_raw_free(b->base);
    }
#endif
}

#endif /* CONFIG_HEAPGUARD */
