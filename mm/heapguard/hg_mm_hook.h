/****************************************************************************
 * mm/heapguard/hg_mm_hook.h
 ****************************************************************************
 * Transparent heap interception hooks for the NuttX mm_heap core (proj64).
 * Side-table metadata only: never alters the pointer returned by the
 * allocator or the layout of mm_allocnode_s.
 ****************************************************************************
 * Licensed under Apache-2.0.
 ****************************************************************************/

#ifndef __HG_MM_HOOK_H__
#define __HG_MM_HOOK_H__

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Enable tracking.  Called from hg_init() once the detector is ready. */

void hg_mm_enable(void);

/* Suspend/resume side-table tracking around platform backtrace calls:
 * on sim, host backtrace() allocates via NuttX malloc and would otherwise
 * pollute the live table with runtime-internal blocks.
 */

void hg_mm_begin_internal(void);
void hg_mm_end_internal(void);

/* Called at the end of mm_malloc() with the pointer actually returned. */

void hg_mm_on_alloc(void *ptr, size_t size);

/* Called at the start of mm_free().  Returns false when a Double-Free or
 * Invalid-Free was detected and reported, so mm_free() can skip the
 * destructive deallocation and the target survives the anomaly.
 */

bool hg_mm_on_free(void *ptr);

/* Called at return points of mm_realloc() to keep size/address in sync. */

void hg_mm_on_realloc(void *oldptr, void *newptr, size_t size);

/* Software UAF check for a stale pointer still in quarantine. */

int hg_mm_uaf_check(const void *ptr);

/* Weighted leak scan over the transparent side table. */

int hg_mm_leak_scan(int verbose);

#ifdef __cplusplus
}
#endif

#endif /* __HG_MM_HOOK_H__ */
