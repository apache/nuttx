/****************************************************************************
 * include/nuttx/hg_port.h
 *
 * Core algorithm files (hg_core.c, hg_leak.c, hg_report.c) only talk to the
 * outside world through this header.  Two implementations exist:
 *   - src/hg_linux.c   : Linux user-space prototype (glibc + mmap/mprotect)
 *   - nuttx/hg_nuttx.c : NuttX kernel integration (mm + mprotect via MMU)
 ****************************************************************************/

#ifndef __HG_PORT_H__
#define __HG_PORT_H__

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stddef.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* ---- raw memory (must bypass our own hooks, never recurse) ------------- */

void  *hg_port_raw_alloc(size_t size);
void   hg_port_raw_free(void *p);
void  *hg_port_raw_realloc(void *p, size_t size);
void  *hg_port_raw_alloc_aligned(size_t size, size_t align);
void   hg_port_raw_memset(void *p, int c, size_t n);
void   hg_port_raw_memcpy(void *d, const void *s, size_t n);

/* ---- synchronization (per-core / per-process lock) -------------------- */

void   hg_port_lock(void);
void   hg_port_unlock(void);

/* ---- backtrace: fill bt[0..depth-1] with return addresses -------------- */

int    hg_port_backtrace(void **bt, int max_depth);

/* ---- identity ---------------------------------------------------------- */

int    hg_port_getpid(void);
void   hg_port_getcomm(char *buf, size_t len);

/* ---- guard page (MMU path).  Returns a 2*page-aligned region whose 2nd
 * page is PROT_NONE, or NULL on failure.  hg_port_guard_unprotect() marks
 * the guard page RW so execution can continue after a reported fault. ----
 ****************************************************************************/

void  *hg_port_guard_map(size_t *page_size);
void   hg_port_guard_protect(void *obj_page, size_t page_size);
void   hg_port_guard_unprotect(void *guard_page, size_t page_size);
void   hg_port_guard_unmap(void *region, size_t page_size);

/* ---- timestamp (monotonic ms) ------------------------------------------ */

uint64_t hg_port_now_ms(void);

/* ---- output (single line, already formatted) -------------------------- */

void   hg_port_print(const char *s);

/* ---- optional signal/fault init (Linux prototype installs SIGSEGV
 * handler here; NuttX provides a no-op and registers its own fault hook) -
 ****************************************************************************/

void   hg_port_signal_init(void);

#ifdef __cplusplus
}
#endif

#endif /* __HG_PORT_H__ */
