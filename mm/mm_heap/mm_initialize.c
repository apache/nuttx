/****************************************************************************
 * mm/mm_heap/mm_initialize.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <string.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/lib/lib.h>
#include <nuttx/sched_note.h>
#include <nuttx/atomic.h>
#include <nuttx/mm/mm.h>
#include <nuttx/mm/kasan.h>

#include "mm_heap/mm.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if CONFIG_MM_HEAP_MEMPOOL_THRESHOLD > 0
#  if CONFIG_MM_MIN_BLKSIZE != 0
#    define MEMPOOL_STEP CONFIG_MM_MIN_BLKSIZE
#  else
#    define MEMPOOL_STEP MM_MIN_CHUNK
#  endif

/* A pool block is reused as a struct mm_delaynode_s by delay free, so
 * skip the pools whose block is smaller than it.
 */

#  define MEMPOOL_SKIP \
     (ALIGN_UP(sizeof(struct mm_delaynode_s), MEMPOOL_STEP) / \
      MEMPOOL_STEP - 1)
#  define MEMPOOL_NPOOLS \
     (CONFIG_MM_HEAP_MEMPOOL_THRESHOLD / MM_MIN_CHUNK - MEMPOOL_SKIP)
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#if defined(CONFIG_MM_HEAP_MEMPOOL) && defined(CONFIG_MM_RECORD_PID)

/****************************************************************************
 * Name: mempool_memalign
 *
 * Description:
 *   This function call mm_memalign and set mm_backtrace pid to free pid
 *   avoid repeated calculation.
 ****************************************************************************/

static FAR void *mempool_memalign(FAR void *arg, size_t alignment,
                                  size_t size)
{
  FAR struct mm_allocnode_s *node;
  FAR void *ret;

  ret = mm_memalign(arg, alignment, size);
  if (ret)
    {
      bool bypass = kasan_bypass(true);

      node = (FAR struct mm_allocnode_s *)
      ((uintptr_t)ret - MM_SIZEOF_ALLOCNODE);
      node->pid = PID_MM_MEMPOOL;
      kasan_bypass(bypass);
    }

  return ret;
}
#else
#  define mempool_memalign ((mempool_multiple_alloc_t)mm_memalign)
#endif

#  define mempool_malloc_size ((mempool_multiple_alloc_size_t)mm_malloc_size)
#  define mempool_free ((mempool_multiple_free_t)mm_free)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mm_addregion
 *
 * Description:
 *   This function adds a region of contiguous memory to the selected heap.
 *
 * Input Parameters:
 *   heap      - The selected heap
 *   heapstart - Start of the heap region
 *   heapsize  - Size of the heap region
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

void mm_addregion(FAR struct mm_heap_s *heap, FAR void *heapstart,
                  size_t heapsize)
{
  FAR struct mm_freenode_s *node;
  uintptr_t heapbase;
  uintptr_t heapend;
  bool bypass;
#if CONFIG_MM_REGIONS > 1
  int idx;

  /* The lock can fail (see mm_malloc()): then add nothing */

  if (mm_lock(heap) < 0)
    {
      return;
    }

  bypass = kasan_bypass(true);

  idx = heap->mm_nregions;

  /* Writing past CONFIG_MM_REGIONS would have catastrophic consequences */

  DEBUGASSERT(idx < CONFIG_MM_REGIONS);
  if (idx >= CONFIG_MM_REGIONS)
    {
      kasan_bypass(bypass);
      mm_unlock(heap);
      return;
    }

#else
#  define idx 0

  /* The lock can fail (see mm_malloc()): then add nothing */

  if (mm_lock(heap) < 0)
    {
      return;
    }

  bypass = kasan_bypass(true);
#endif

#if defined(CONFIG_MM_SMALL) && !defined(CONFIG_SMALL_MEMORY)
  /* If the MCU handles wide addresses but the memory manager is configured
   * for a small heap, then verify that the caller is  not doing something
   * crazy.
   */

  DEBUGASSERT(heapsize <= MMSIZE_MAX + 1);
#endif

#ifdef CONFIG_MM_FILL_ALLOCATIONS
  /* Use the fill value to mark uninitialized user memory */

  memset(heapstart, MM_INIT_MAGIC, heapsize);
#endif

  /* Adjust the provided heap start and size.
   *
   * Note: (uintptr_t)node + MM_SIZEOF_ALLOCNODE is what's actually
   * returned to the malloc user, which should have natural alignment.
   * (that is, in this implementation, MM_MIN_CHUNK-alignment.)
   */

  heapbase = MM_ALIGN_UP((uintptr_t)heapstart + 2 * MM_SIZEOF_ALLOCNODE) -
             2 * MM_SIZEOF_ALLOCNODE;

  /* A region that cannot hold the aligned base and the two guard nodes has
   * no usable space: subtracting the adjustment below would wrap heapsize
   * and the free node would cover the whole address space.
   */

  if (heapsize <= heapbase - (uintptr_t)heapstart +
                 2 * MM_SIZEOF_ALLOCNODE)
    {
      kasan_bypass(bypass);
      mm_unlock(heap);
      return;
    }

  heapsize = MM_ALIGN_DOWN(heapsize - (heapbase - (uintptr_t)heapstart));

  /* Register KASan for access rights check. We need to register after
   * address alignment.
   */

  if (!heap->mm_nokasan)
    {
      kasan_register((void *)heapbase, &heapsize);
    }

  heapend  = MM_ALIGN_DOWN((uintptr_t)heapbase + (uintptr_t)heapsize);
  heap->mm_regionsize[idx] = heapsize;
  heapsize = heapend - heapbase;

#if defined(CONFIG_FS_PROCFS) && \
    !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMINFO) && \
    (defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__))
  minfo("[%s] Region %d: base=%p size=%zu\n",
        heap->mm_procfs ? heap->mm_procfs->name : "unknown",
        idx + 1, heapstart, heapsize);
#else
  minfo("Region %d: base=%p size=%zu\n", idx + 1, heapstart, heapsize);
#endif

  /* Add the size of this region to the total size of the heap */

  heap->mm_heapsize += heapsize;

  /* Create two "allocated" guard nodes at the beginning and end of
   * the heap.  These only serve to keep us from allocating outside
   * of the heap.
   *
   * And create one free node between the guard nodes that contains
   * all available memory.
   */

  heap->mm_heapstart[idx]          = (FAR struct mm_allocnode_s *)heapbase;
  MM_RECORD(heap, heap->mm_heapstart[idx]);
  heap->mm_heapstart[idx]->size    = MM_SIZEOF_ALLOCNODE | MM_ALLOC_BIT;
  node                             = (FAR struct mm_freenode_s *)
                                     (heapbase + MM_SIZEOF_ALLOCNODE);
  DEBUGASSERT((((uintptr_t)node + MM_SIZEOF_ALLOCNODE) % MM_ALIGN) == 0);
  node->size                       = heapsize - 2 * MM_SIZEOF_ALLOCNODE;
  heap->mm_heapend[idx]            = (FAR struct mm_allocnode_s *)
                                     (heapend - MM_SIZEOF_ALLOCNODE);
  heap->mm_heapend[idx]->size      = MM_SIZEOF_ALLOCNODE | MM_ALLOC_BIT |
                                     MM_PREVFREE_BIT;
  heap->mm_heapend[idx]->preceding = node->size;
  MM_RECORD(heap, heap->mm_heapend[idx]);

#undef idx

#if CONFIG_MM_REGIONS > 1
  heap->mm_nregions++;
#endif

  /* Add the single, large free node to the nodelist */

  mm_addfreechunk(heap, node);
  heap->mm_curused += 2 * MM_SIZEOF_ALLOCNODE;
  sched_note_heap_add(heap, heapstart, heapsize,
                      heap->mm_curused);

  kasan_bypass(bypass);
  mm_unlock(heap);
}

/****************************************************************************
 * Name: mm_initialize_heap
 *
 * Description:
 *   Initialize the selected heap data structures, providing the initial
 *   heap region.
 *
 * Input Parameters:
 *   config - The heap config structure
 *   heap - The heap instance
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

void mm_initialize_heap(FAR const struct mm_heap_config_s *config,
                        FAR struct mm_heap_s **heap)
{
  FAR const char *name = config->name;
  FAR void *heapstart = config->start;
  size_t heapsize = config->size;
  int i;

  minfo("Heap: name=%s, start=%p size=%zu\n", name, heapstart, heapsize);
  if (!config->allocheap)
    {
      /* First ensure the memory to be used is aligned */

      uintptr_t heap_adj = MM_ALIGN_UP((uintptr_t)heapstart);

      heapsize -= heap_adj - (uintptr_t)heapstart;

      /* Reserve a block space for mm_heap_s context */

      DEBUGASSERT(heapsize > sizeof(struct mm_heap_s));
      *heap = (FAR struct mm_heap_s *)heap_adj;
      heapsize -= sizeof(struct mm_heap_s);
      heapstart = (FAR char *)heap_adj + sizeof(struct mm_heap_s);

      DEBUGASSERT(MM_MIN_CHUNK >= MM_SIZEOF_ALLOCNODE);

      memset(*heap, 0, sizeof(struct mm_heap_s));
      (*heap)->mm_curused = sizeof(struct mm_heap_s);
    }
  else
    {
      /* malloc() alignment is sufficient, and memalign() adds code */

      *heap = lib_malloc(sizeof(struct mm_heap_s));
      if (*heap == NULL)
        {
          return;
        }

      memset(*heap, 0, sizeof(struct mm_heap_s));
    }

  /* Set up global variables */

  (*heap)->mm_nokasan = config->nokasan;
  (*heap)->mm_allocheap = config->allocheap;

#ifdef CONFIG_MM_TASK_HEAP
  (*heap)->mm_refs = 1;
#endif

  /* Initialize the node array */

  for (i = 1; i < MM_NNODES; i++)
    {
      (*heap)->mm_nodelist[i - 1].flink = &(*heap)->mm_nodelist[i];
      (*heap)->mm_nodelist[i].blink     = &(*heap)->mm_nodelist[i - 1];
    }

  /* Initialize the malloc mutex to one (to support one-at-
   * a-time access to private data sets).
   */

  nxrmutex_init(&(*heap)->mm_lock);
#ifdef CONFIG_BUILD_KERNEL
  nxmutex_init(&(*heap)->mm_brklock);
#endif

  /* Add the initial region of memory to the heap */

  mm_addregion(*heap, heapstart, heapsize);

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMINFO)
#  if !defined(CONFIG_BUILD_KERNEL) || defined(__KERNEL__)
  (*heap)->mm_procfs = procfs_register_meminfo(name, *heap, NULL, NULL);
#  endif
#endif
}

#ifdef CONFIG_MM_TASK_HEAP
/****************************************************************************
 * Name: mm_heap_ref
 *
 * Description:
 *   Add a reference to a task heap and return the new count.
 *
 ****************************************************************************/

unsigned int mm_heap_ref(FAR struct mm_heap_s *heap, int delta)
{
  return atomic_add(&heap->mm_refs, delta) + delta;
}
#endif

#ifdef CONFIG_MM_HEAP_MEMPOOL
void mm_initialize_pool(FAR const struct mm_heap_config_s *config,
                        FAR const struct mm_pool_config_s *poolconfig,
                        FAR struct mm_heap_s **heap)
{
#if CONFIG_MM_HEAP_MEMPOOL_THRESHOLD > 0
  size_t poolsize[MEMPOOL_NPOOLS];
#endif
  struct mm_pool_config_s def;

  if (poolconfig)
    {
      memcpy(&def, poolconfig, sizeof(struct mm_pool_config_s));
    }
  else
    {
      memset(&def, 0, sizeof(struct mm_pool_config_s));
    }

#if CONFIG_MM_HEAP_MEMPOOL_THRESHOLD > 0
  if (def.poolsize == 0 || def.npools == 0)
    {
      int i;

      for (i = 0; i < MEMPOOL_NPOOLS; i++)
        {
          poolsize[i] = (i + 1 + MEMPOOL_SKIP) * MEMPOOL_STEP;
        }

      def.poolsize = poolsize;
      def.npools = MEMPOOL_NPOOLS;
    }

  if (def.threshold == 0)
    {
      def.threshold = CONFIG_MM_HEAP_MEMPOOL_THRESHOLD;
    }

  if (def.chunksize == 0)
    {
      def.chunksize = CONFIG_MM_HEAP_MEMPOOL_CHUNK_SIZE;
    }

  if (def.init_chunksize == 0)
    {
      def.init_chunksize = CONFIG_MM_HEAP_MEMPOOL_INIT_CHUNK_SIZE;
    }

  if (def.expandsize == 0)
    {
      def.expandsize = CONFIG_MM_HEAP_MEMPOOL_EXPAND_SIZE;
    }

  if (def.dict_expandsize == 0)
    {
      def.dict_expandsize = CONFIG_MM_HEAP_MEMPOOL_DICTIONARY_EXPAND_SIZE;
    }
#endif

  mm_initialize_heap(config, heap);

  /* Initialize the multiple mempool in heap */

  (*heap)->mm_threshold = def.threshold;
  if (def.poolsize != NULL && def.npools != 0)
    {
      (*heap)->mm_mpool = mempool_multiple_init(config->name,
                                                &def,
                                                mempool_memalign,
                                                mempool_malloc_size,
                                                mempool_free,
                                                *heap);
    }
}
#endif

/****************************************************************************
 * Name: mm_uninitialize
 *
 * Description:
 *   Uninitialize the selected heap data structures.
 *
 * Input Parameters:
 *   heap - The heap to uninitialize
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void mm_uninitialize(FAR struct mm_heap_s *heap)
{
  int i;

#ifdef CONFIG_MM_HEAP_MEMPOOL
  mempool_multiple_deinit(heap->mm_mpool);
#endif

  mm_free_delaylist(heap);

  for (i = 0; i < CONFIG_MM_REGIONS; i++)
    {
      if (!heap->mm_nokasan)
        {
          kasan_unregister(heap->mm_heapstart[i],
                           heap->mm_regionsize[i]);
        }

      sched_note_heap_remove(heap, heap->mm_heapstart[i],
                             (uintptr_t)heap->mm_heapend[i] -
                             (uintptr_t)heap->mm_heapstart[i],
                             heap->mm_curused);
    }

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMINFO)
#  if !defined(CONFIG_BUILD_KERNEL) || defined(__KERNEL__)
  procfs_unregister_meminfo(heap->mm_procfs);
#  endif
#endif
  nxrmutex_destroy(&heap->mm_lock);
#ifdef CONFIG_BUILD_KERNEL
  nxmutex_destroy(&heap->mm_brklock);
#endif

  if (heap->mm_allocheap)
    {
      lib_free(heap);
    }
}
