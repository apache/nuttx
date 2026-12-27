/****************************************************************************
 * include/nuttx/heapguard.h
 *
 * proj64 Heap anomaly detector for NuttX/Vela.  Captures Use-After-Free,
 * Heap-Buffer-Overflow, Double-Free and warns on probable heap leaks.
 *
 * Licensed under the Apache License, Version 2.0.
 ***************************************************************************
 */

#ifndef __HEAPGUARD_H__
#define __HEAPGUARD_H__

/****************************************************************************
 * Included Files
 ***************************************************************************
 */

#include <stddef.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ***************************************************************************
 */

#ifdef __cplusplus
extern "C"
{
#endif

/* Error classes ---------------------------------------------------------- */

enum hg_error_e
{
  HG_OK = 0,
  HG_ERR_DOUBLE_FREE,
  HG_ERR_INVALID_FREE,
  HG_ERR_HEAP_OVERFLOW,
  HG_ERR_HEAP_UNDERFLOW,
  HG_ERR_USE_AFTER_FREE,
  HG_ERR_CORRUPTION,
  HG_ERR_LEAK
};

/* A captured anomaly report ----------------------------------------------
 * Report fields carry exactly what the contest rubric asks for:
 *   - error class            : err
 *   - memory address         : addr / fault_addr
 *   - allocation size        : size
 *   - current process name   : comm
 *   - call stacks            : alloc_stack / free_stack / fault_stack
 * ------------------------------------------------------------------------
 */

struct hg_report_s
{
  enum hg_error_e   err;
  void             *addr;         /* object user address                */
  void             *fault_addr;   /* faulting access address (if any)   */
  size_t            size;         /* requested allocation size          */
  uint64_t          seq;          /* allocation sequence number         */
  int               pid;          /* owning task/pid                    */
  char              comm[32];     /* task/process name                  */
  void             *alloc_stack[16];
  int               alloc_depth;
  void             *free_stack[16];
  int               free_depth;
  void             *fault_stack[16];
  int               fault_depth;
};

/* Configuration (all fields have safe defaults) -------------------------- */

struct hg_config_s
{
  int  enabled;           /* master switch                              */
  int  guard_every;       /* sample 1 of N allocations to guard page; 0=off */
  int  canary_bytes;      /* redzone bytes at tail, default 8           */
  int  quarantine_slots;  /* delayed-free slots, default 32             */
  int  leak_scan;         /* enable leak scan, default 1                */
  int  leak_threshold;    /* weighted score threshold, default 60       */
  int  w_age;             /* leak feature weights                       */
  int  w_dup;
  int  w_size;
  int  w_grow;
  int  topn;              /* how many suspects to print                 */
};

/* Lifecycle -------------------------------------------------------------- */

void hg_init(void);
void hg_configure(const struct hg_config_s *cfg);
void hg_shutdown(void);

/* Optional periodic leak scan (NuttX, CONFIG_HEAPGUARD_AUTOSCAN=y).
 * hg_autoscan_init() is idempotent; call once after hg_init().
 */

void hg_autoscan_init(void);
void hg_autoscan_stop(void);

/* Allocation hooks.  On Linux prototype these back LD_PRELOAD malloc/free;
 * on NuttX they are called from the mm layer. -----------------------------
 */

void *hg_alloc(size_t size);
void *hg_realloc(void *ptr, size_t size);
void  hg_free(void *ptr);

/* Software UAF check for MMU-less targets: call after a stale-pointer
 * access to emit an independent Use-After-Free report if the object is
 * still in quarantine.  Returns 1 when an anomaly was reported. --------
 */

int  hg_uaf_check(const void *ptr);

/* Leak scan: aggregate per allocation-site and warn on high-score sites.
 * Safe to call from a timer / idle loop / NSH command. --------------------
 */

int  hg_leak_scan(int verbose);

/* Reporting -------------------------------------------------------------- */

typedef void (*hg_report_cb_t)(const struct hg_report_s *r);
void hg_set_report_cb(hg_report_cb_t cb);
void hg_set_stack_depth(int depth);   /* 1..16, 0=default 16 */
void hg_report_print(const struct hg_report_s *r);
uint64_t hg_error_count(void);

/* Statistics for self-tests ---------------------------------------------- */

struct hg_stats_s
{
  uint64_t total_alloc;
  uint64_t total_free;
  uint64_t guarded_alloc;
  uint64_t err_double_free;
  uint64_t err_invalid_free;
  uint64_t err_overflow;
  uint64_t err_uaf;
  uint64_t live_blocks;
  uint64_t quarantine_bytes;    /* bytes retained by detector (bounded)   */
};
void hg_get_stats(struct hg_stats_s *s);

#ifdef __cplusplus
}
#endif

#endif /* __HEAPGUARD_H__ */
