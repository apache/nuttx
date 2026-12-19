/****************************************************************************
 * include/nuttx/mm/mm.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

#ifndef __INCLUDE_NUTTX_MM_MM_H
#define __INCLUDE_NUTTX_MM_MM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>
#include <nuttx/sched.h>
#include <nuttx/userspace.h>
#include <nuttx/tls.h>

#include <sys/types.h>
#include <stdbool.h>
#include <malloc.h>
#include <signal.h>
#include <string.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Callback type for mm_delayfreecb(). */

typedef CODE void (*mm_delaycb_t)(FAR void *mem);

/* Configuration ************************************************************/

#if CONFIG_MM_HEAP_MEMPOOL_THRESHOLD >= 0
#  define CONFIG_MM_HEAP_MEMPOOL
#endif

/* Heap forbid mask bits. The mm_forbid state of a heap is a bitmask of the
 * operation types that are currently forbidden. See mm_heap_forbid().
 */

#define MM_FORBID_NONE   0
#define MM_FORBID_ALLOC  (1 << 0)   /* malloc / memalign / realloc */
#define MM_FORBID_FREE   (1 << 1)   /* free */
#define MM_FORBID_BOTH   (MM_FORBID_ALLOC | MM_FORBID_FREE)

/* Classify a (mem, size) operation by its encoding:
 *   free:    (mem != NULL && size == 0)
 *   alloc:   (mem == NULL && size != 0)
 *   realloc: (mem != NULL && size != 0)
 */

#define MM_FORBID_IS_FREE(mem, size)    ((mem) != NULL && (size) == 0)
#define MM_FORBID_IS_ALLOC(mem, size)   ((mem) == NULL && (size) != 0)
#define MM_FORBID_IS_REALLOC(mem, size) ((mem) != NULL && (size) != 0)

/* Map a (mem, size) operation to the forbid mask bit(s) it must respect.
 * realloc may both allocate and free internally, so it is forbidden when
 * either alloc or free is forbidden (MM_FORBID_BOTH). Free maps to
 * MM_FORBID_FREE; alloc maps to MM_FORBID_ALLOC.
 */

#define MM_FORBID_TYPE(mem, size)                     \
  (MM_FORBID_IS_REALLOC(mem, size) ? MM_FORBID_BOTH : \
   MM_FORBID_IS_FREE(mem, size)    ? MM_FORBID_FREE : \
                                     MM_FORBID_ALLOC)

/* The initial forbid mask applied when a heap is created, derived from the
 * MM_HEAP_FORBID_INIT_* choice. Shared by all heap backends.
 */

#ifdef CONFIG_MM_HEAP_FORBID_INIT_ALLOC
#  define MM_FORBID_INIT  MM_FORBID_ALLOC
#elif defined(CONFIG_MM_HEAP_FORBID_INIT_FREE)
#  define MM_FORBID_INIT  MM_FORBID_FREE
#elif defined(CONFIG_MM_HEAP_FORBID_INIT_BOTH)
#  define MM_FORBID_INIT  MM_FORBID_BOTH
#else
#  define MM_FORBID_INIT  MM_FORBID_NONE
#endif

#if defined(CONFIG_MM_RECORD_PID) || defined(CONFIG_MM_RECORD_SEQNO) || \
    defined(CONFIG_MM_RECORD_STACK)
#  define CONFIG_MM_RECORD
#endif

/* If the MCU has a small (16-bit) address capability, then we will use
 * a smaller chunk header that contains 16-bit size/offset information.
 * We will also use the smaller header on MCUs with wider addresses if
 * CONFIG_MM_SMALL is selected.  This configuration is common with MCUs
 * that have a large FLASH space, but only a tiny internal SRAM.
 */

#ifdef CONFIG_SMALL_MEMORY
  /* If the MCU has a small addressing capability, then force the smaller
   * chunk header.
   */

#  undef  CONFIG_MM_SMALL
#  define CONFIG_MM_SMALL 1
#endif

/* Terminology:
 *
 * - Flat Build: In the flat build (CONFIG_BUILD_FLAT=y), there is only a
 *   single heap access with the standard allocations (malloc/free).  This
 *   heap is referred to as the user heap.  The kernel logic must
 *   initialize this single heap at boot time.
 * - Protected build: In the protected build (CONFIG_BUILD_PROTECTED=y)
 *   where an MPU is used to protect a region of otherwise flat memory,
 *   there will be two allocators:  One that allocates protected (kernel)
 *   memory and one that allocates unprotected (user) memory.  These are
 *   referred to as the kernel and user heaps, respectively.  Both must be
 *   initialized by the kernel logic at boot time.
 * - Kernel Build: If the architecture has an MMU, then it may support the
 *   kernel build (CONFIG_BUILD_KERNEL=y).  In this configuration, there
 *   is one kernel heap but multiple user heaps:  One per task group.
 *   However, in this case, the kernel need only be concerned about
 *   initializing the single kernel heap here.  User heaps will be created
 *   as tasks are created.
 *
 * These special definitions are provided:
 *
 *   MM_KERNEL_USRHEAP_INIT
 *     Special kernel interfaces to the kernel user-heap are required
 *     for heap initialization.
 *   CONFIG_MM_KERNEL_HEAP
 *     The configuration requires a kernel heap that must initialized
 *     at boot-up.
 */

#undef MM_KERNEL_USRHEAP_INIT
#if !defined(CONFIG_BUILD_KERNEL) && defined(__KERNEL__)
#  define MM_KERNEL_USRHEAP_INIT 1
#endif

/* When building the Userspace image under CONFIG_BUILD_KERNEL or
 * CONFIG_BUILD_PROTECTED (i.e. !defined(__KERNEL__)), CONFIG_MM_KERNEL_HEAP
 * must be undefined to ensure the kernel heap is never accessible from user
 * code.
 */

#if defined(CONFIG_BUILD_KERNEL) || defined(CONFIG_BUILD_PROTECTED)
#  ifndef __KERNEL__
#    undef CONFIG_MM_KERNEL_HEAP
#  endif
#endif

#define mm_memdump_s malltask

#ifdef CONFIG_MM_TASK_HEAP
#  define USR_HEAP (*umm_getheap())
#elif defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
/* In the kernel build, there are multiple user heaps; one for each task
 * group.  In this build configuration, the user heap structure lies
 * in a reserved region at the beginning of the .bss/.data address
 * space (CONFIG_ARCH_DATA_VBASE).  The size of that region is given by
 * ARCH_DATA_RESERVE_SIZE
 */

#  define USR_HEAP (ARCH_DATA_RESERVE->ar_usrheap)

#elif defined(CONFIG_BUILD_PROTECTED) && defined(__KERNEL__)
/* In the protected mode, there are two heaps:  A kernel heap and a single
 * user heap.  Kernel code must obtain the address of the user heap data
 * structure from the userspace interface.
 */

#  define USR_HEAP USERSPACE_HEAP

#else
/* Otherwise, the user heap data structures are in common .bss */

#  define USR_HEAP g_mmheap
#endif

#ifdef CONFIG_MM_TASK_HEAP
FAR struct mm_heap_s **umm_getheap(void);
unsigned int mm_heap_ref(FAR struct mm_heap_s *heap, int delta);
#endif

/* MM_INTERNAL_HEAP() selects the heaps whose failed allocations mm_malloc()
 * reports.  The heap of a process in the kernel build is not one of them:
 * it starts small, and a failed allocation makes it grow with sbrk() (see
 * umm_memalign.c).  The user allocator reports a failure of sbrk() (the
 * warning and CONFIG_MM_PANIC_ON_FAILURE).
 */

#ifdef CONFIG_MM_KERNEL_HEAP
#  define KNR_HEAP g_kmmheap
#  if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
#    define MM_INTERNAL_HEAP(heap) ((heap) == g_kmmheap)
#  else
#    define MM_INTERNAL_HEAP(heap) ((heap) == USR_HEAP || (heap) == g_kmmheap)
#  endif
#else
#  define KNR_HEAP USR_HEAP
#  if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
#    define MM_INTERNAL_HEAP(heap) 0
#  else
#    define MM_INTERNAL_HEAP(heap) ((heap) == USR_HEAP)
#  endif
#endif

#ifdef CONFIG_MM_RECORD_PID
#  define MM_DUMP_ALLOC(dump, node) \
    ((node) != NULL && (dump)->pid == PID_MM_ALLOC && \
     (node)->pid != PID_MM_MEMPOOL)
#  define MM_DUMP_ASSIGN(dump, node) \
    ((node) != NULL && (dump)->pid == (node)->pid)
#  define MM_DUMP_LEAK(dump, node) \
    ((node) != NULL && (dump)->pid == PID_MM_LEAK && (node)->pid >= 0 && \
     kill((node)->pid, 0) != 0)
#else
#  define MM_DUMP_ALLOC(dump, node) \
    ((node) != NULL && (dump)->pid == PID_MM_ALLOC)
#  define MM_DUMP_ASSIGN(dump, node) (false)
#  define MM_DUMP_LEAK(dump, pid)    (false)
#endif

#ifdef CONFIG_MM_RECORD_SEQNO
#  define MM_DUMP_SEQNO(dump, node) \
    ((node)->seqno >= (dump)->seqmin && (node)->seqno <= (dump)->seqmax)
#else
#  define MM_DUMP_SEQNO(dump,node)  (true)
#endif

#if CONFIG_MM_DEFAULT_ALIGNMENT == 0
#  define MM_ALIGN       sizeof(uintptr_t)
#else
#  define MM_ALIGN       CONFIG_MM_DEFAULT_ALIGNMENT
#endif

#define MM_INIT_MAGIC    0xcc
#define MM_ALLOC_MAGIC   0xaa
#define MM_FREE_MAGIC    0x55

#ifdef CONFIG_MM_RECORD_SEQNO
#  define MM_INCSEQNO(p) ((p)->seqno = g_mm_seqno++)
#else
#  define MM_INCSEQNO(p)
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct mm_heap_s; /* Forward reference */

struct mm_heap_config_s
{
  /* If allocheap == false, means use the heap memory ([start, start + size])
   * to construct the heap struct.
   * If allocheap == true, means malloc struct mm_heap_s from this heap.
   */

  FAR const char *name;
  FAR void       *start;
  size_t          size;
  bool            nokasan;
  bool            allocheap;
};

struct mm_pool_config_s
{
  FAR const size_t *poolsize;
  size_t            npools;
  size_t            throttle;
  size_t            threshold;
  size_t            chunksize;
  size_t            init_chunksize;
  size_t            expandsize;
  size_t            dict_expandsize;
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

#ifdef CONFIG_MM_RECORD_SEQNO
DECLARE_PER_CPU_BMP(unsigned long, g_mm_seqno);
#  define g_mm_seqno this_cpu_var_bmp(g_mm_seqno)
#endif

/* User heap structure:
 *
 * - Flat build:  In the FLAT build, the user heap structure is a globally
 *   accessible variable.
 * - Protected build:  The user heap structure is directly available only
 *   in user space.
 * - Kernel build: There are multiple heaps, one per process.  The heap
 *   structure is associated with the address environment and there is
 *   no global user heap structure.
 */

/* In the kernel build, there a multiple user heaps; one for each task
 * group.  In this build configuration, the user heap structure lies
 * in a reserved region at the beginning of the .bss/.data address
 * space (CONFIG_ARCH_DATA_VBASE).  The size of that region is given by
 * ARCH_DATA_RESERVE_SIZE
 */

/* In the protected mode, there are two heaps:  A kernel heap and a single
 * user heap.  In that case the user heap structure lies in the user space
 * (with a reference in the userspace interface).
 */

#if defined(CONFIG_BUILD_FLAT) || !defined(__KERNEL__)
/* Otherwise, the user heap data structures are in common .bss */

DECLARE_PER_CPU_BMP(FAR struct mm_heap_s *, g_mmheap);
#define g_mmheap this_cpu_var_bmp(g_mmheap)
#endif

#ifdef CONFIG_MM_KERNEL_HEAP
/* This is the kernel heap */

DECLARE_PER_CPU_BMP(FAR struct mm_heap_s *, g_kmmheap);
#define g_kmmheap this_cpu_var_bmp(g_kmmheap)
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* Functions contained in mm_initialize.c ***********************************/

void mm_initialize_heap(FAR const struct mm_heap_config_s *config,
                        FAR struct mm_heap_s **heap);

static inline_function FAR struct mm_heap_s *
mm_initialize(FAR const char *name, FAR void *heapstart, size_t heapsize)
{
  struct mm_heap_config_s config;
  FAR struct mm_heap_s *heap;

  memset(&config, 0, sizeof(config));
  config.name  = name;
  config.start = heapstart;
  config.size  = heapsize;

  mm_initialize_heap(&config, &heap);

  return heap;
}

/* mm_initialize_pool: initialize heap with optional mempool */

#ifdef CONFIG_MM_HEAP_MEMPOOL
void mm_initialize_pool(FAR const struct mm_heap_config_s *config,
                        FAR const struct mm_pool_config_s *poolconfig,
                        FAR struct mm_heap_s **heap);
#else
#  define mm_initialize_pool(config, poolconfig, heap) \
          mm_initialize_heap(config, heap)
#endif

void mm_addregion(FAR struct mm_heap_s *heap, FAR void *heapstart,
                  size_t heapsize);
void mm_uninitialize(FAR struct mm_heap_s *heap);

/* Keep the heap whole in the child of fork().  Not with a customized
 * manager of the user heap.
 */

#if defined(CONFIG_ARCH_HAVE_FORK) && !defined(CONFIG_MM_CUSTOMIZE_MANAGER) && \
    !defined(CONFIG_MM_UMM_CUSTOMIZE_MANAGER)
bool mm_fork_prepare(FAR struct mm_heap_s *heap, FAR pid_t *holder);
void mm_fork_parent(FAR struct mm_heap_s *heap);
void mm_fork_child(FAR struct mm_heap_s *heap);
#endif

/* Functions contained in umm_initialize.c **********************************/

void umm_initialize(FAR void *heap_start, size_t heap_size);

/* Functions contained in kmm_initialize.c **********************************/

#ifdef CONFIG_MM_KERNEL_HEAP
void kmm_initialize(FAR void *heap_start, size_t heap_size);
#endif

/* Functions contained in umm_addregion.c ***********************************/

void umm_addregion(FAR void *heap_start, size_t heap_size);

/* Functions contained in kmm_addregion.c ***********************************/

#ifdef CONFIG_MM_KERNEL_HEAP
void kmm_addregion(FAR void *heap_start, size_t heap_size);
#endif

/* Functions contained in mm_malloc.c ***************************************/

FAR void *mm_malloc(FAR struct mm_heap_s *heap, size_t size) malloc_like1(2);

/* Functions contained in kmm_malloc.c **************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
FAR void *kmm_malloc(size_t size) malloc_like1(1);
#endif

/* Functions contained in mm_malloc_size.c **********************************/

size_t mm_malloc_size(FAR struct mm_heap_s *heap, FAR void *mem);

/* Functions contained in kmm_malloc_size.c *********************************/

#ifdef CONFIG_MM_KERNEL_HEAP
size_t kmm_malloc_size(FAR void *mem);
#endif

/* Functions contained in mm_free.c *****************************************/

void mm_free(FAR struct mm_heap_s *heap, FAR void *mem);
void mm_delayfreecb(FAR struct mm_heap_s *heap, FAR void *mem,
                    mm_delaycb_t cb);

static inline_function
void mm_delayfree(FAR struct mm_heap_s *heap, FAR void *mem)
{
  mm_delayfreecb(heap, mem, NULL);
}

#ifdef CONFIG_MM_HEAP_FORBID
int mm_heap_forbid(FAR struct mm_heap_s *heap, int mask);
int mm_heap_is_forbid(FAR struct mm_heap_s *heap);
#endif

/* Functions contained in kmm_free.c ****************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
void kmm_free(FAR void *mem);
void kmm_delayfreecb(FAR void *mem, mm_delaycb_t cb);

static inline_function void kmm_delayfree(FAR void *mem)
{
  kmm_delayfreecb(mem, NULL);
}
#endif

/* Functions contained in umm_free.c ****************************************/

void umm_delayfreecb(FAR void *mem, mm_delaycb_t cb);

static inline_function void umm_delayfree(FAR void *mem)
{
  umm_delayfreecb(mem, NULL);
}

/* Functions contained in mm_realloc.c **************************************/

FAR void *mm_realloc(FAR struct mm_heap_s *heap, FAR void *oldmem,
                     size_t size) realloc_like(3);

/* Functions contained in kmm_realloc.c *************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
FAR void *kmm_realloc(FAR void *oldmem, size_t newsize) realloc_like(2);
#endif

/* Functions contained in mm_calloc.c ***************************************/

FAR void *mm_calloc(FAR struct mm_heap_s *heap, size_t n,
                    size_t elem_size) malloc_like2(2, 3);

/* Functions contained in kmm_calloc.c **************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
FAR void *kmm_calloc(size_t n, size_t elem_size) malloc_like2(1, 2);
#endif

/* Functions contained in mm_zalloc.c ***************************************/

FAR void *mm_zalloc(FAR struct mm_heap_s *heap, size_t size) malloc_like1(2);

/* Functions contained in kmm_zalloc.c **************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
FAR void *kmm_zalloc(size_t size) malloc_like1(1);
#endif

/* Functions contained in kmm_memdump.c *************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
void kmm_memdump(FAR const struct mm_memdump_s *dump);
#endif

/* Functions contained in mm_memalign.c *************************************/

FAR void *mm_memalign(FAR struct mm_heap_s *heap, size_t alignment,
                      size_t size) malloc_like1(3);

/* Functions contained in kmm_memalign.c ************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
FAR void *kmm_memalign(size_t alignment, size_t size) malloc_like1(2);
#endif

/* Functions contained in mm_heapmember.c ***********************************/

bool mm_heapmember(FAR struct mm_heap_s *heap, FAR void *mem);

/* Functions contained in mm_uheapmember.c **********************************/

bool umm_heapmember(FAR void *mem);

/* Functions contained in kmm_heapmember.c **********************************/

#ifdef CONFIG_MM_KERNEL_HEAP
bool kmm_heapmember(FAR void *mem);
#endif

/* Functions contained in mm_brkaddr.c **************************************/

FAR void *mm_brkaddr(FAR struct mm_heap_s *heap, int region);

/* Functions contained in mm_sbrk.c *****************************************/

#ifdef CONFIG_BUILD_KERNEL
int mm_sbrk(FAR struct mm_heap_s *heap, intptr_t incr, FAR void **mem);
#endif

/* Functions contained in umm_brkaddr.c *************************************/

FAR void *umm_brkaddr(int region);

/* Functions contained in kmm_brkaddr.c *************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
FAR void *kmm_brkaddr(int region);
#endif

/* Functions contained in mm_extend.c ***************************************/

void mm_extend(FAR struct mm_heap_s *heap, FAR void *mem, size_t size,
               int region);

/* Functions contained in umm_extend.c **************************************/

void umm_extend(FAR void *mem, size_t size, int region);

/* Functions contained in kmm_extend.c **************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
void kmm_extend(FAR void *mem, size_t size, int region);
#endif

/* Functions contained in mm_mallinfo.c *************************************/

struct mallinfo mm_mallinfo(FAR struct mm_heap_s *heap);
struct mallinfo_task mm_mallinfo_task(FAR struct mm_heap_s *heap,
                                      FAR const struct malltask *task);

size_t mm_heapfree(FAR struct mm_heap_s *heap);
size_t mm_heapfree_largest(FAR struct mm_heap_s *heap);

/* Functions contained in kmm_mallinfo.c ************************************/

#ifdef CONFIG_MM_KERNEL_HEAP
struct mallinfo kmm_mallinfo(void);
#  ifdef CONFIG_MM_RECORD_PID
struct mallinfo_task kmm_mallinfo_task(FAR const struct malltask *task);
#  endif
#endif

/* Functions contained in mm_memdump.c **************************************/

void mm_memdump(FAR struct mm_heap_s *heap,
                FAR const struct mm_memdump_s *dump);

/* Functions contained in umm_memdump.c *************************************/

void umm_memdump(FAR const struct mm_memdump_s *dump);

#ifdef CONFIG_DEBUG_MM
/* Functions contained in mm_checkcorruption.c ******************************/

void mm_checkcorruption(FAR struct mm_heap_s *heap);

/* Functions contained in umm_checkcorruption.c *****************************/

void umm_checkcorruption(void);

/* Functions contained in kmm_checkcorruption.c *****************************/

#ifdef CONFIG_MM_KERNEL_HEAP
void kmm_checkcorruption(void);
#else
#define kmm_checkcorruption()  umm_checkcorruption()
#endif

#else /* CONFIG_DEBUG_MM */

#define mm_checkcorruption(h)
#define umm_checkcorruption()
#define kmm_checkcorruption()

#endif /* CONFIG_DEBUG_MM */

/* Functions contained in fs_procfspressure.c *******************************/

#ifdef CONFIG_FS_PROCFS_INCLUDE_PRESSURE
void mm_notify_pressure(FAR struct mm_heap_s *heap);
#else
#  define mm_notify_pressure(heap)
#endif

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_MM_MM_H */
