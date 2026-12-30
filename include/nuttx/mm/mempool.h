/****************************************************************************
 * include/nuttx/mm/mempool.h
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

#ifndef __INCLUDE_NUTTX_MM_MEMPOOL_H
#define __INCLUDE_NUTTX_MM_MEMPOOL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <sys/types.h>
#include <stdbool.h>
#include <limits.h>

#include <nuttx/queue.h>
#include <nuttx/mm/mm.h>
#include <nuttx/nuttx.h>
#include <nuttx/fs/procfs.h>
#include <nuttx/macro.h>
#include <nuttx/spinlock.h>
#include <nuttx/semaphore.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define MEMPOOL_HEADER_SIZE        ALIGN_UP(sizeof(sq_entry_t), MM_ALIGN)

#ifdef CONFIG_MM_RECORD
#  define MEMPOOL_RECORD_SIZE         (ALIGN_UP( \
                                       sizeof(struct mempool_record_s), \
                                       MM_ALIGN))
#  define MEMPOOL_REALBLOCKSIZE(s) (ALIGN_UP((s) + \
                                    MEMPOOL_RECORD_SIZE, \
                                    MM_ALIGN))
#else
#  define MEMPOOL_REALBLOCKSIZE(s) (ALIGN_UP((s), MM_ALIGN))
#endif

/* Helper macros to support optional section argument in static mempool
 * definition. If section is specified, the mempool will be placed in the
 * section, otherwise it will be placed in the default data section.
 */

#define MEMPOOL_LOCATE_DATA_0()
#define MEMPOOL_LOCATE_DATA_1(section) locate_data(section)
#define MEMPOOL_LOCATE_DATA_APPLY(count)  \
        CONCATENATE(MEMPOOL_LOCATE_DATA_, count)

/* Select the worker for zero or one optional section argument without
 * GNU ", ##__VA_ARGS__" comma elision or __VA_OPT__.  Under strict C modes
 * such as -std=c99 (__STRICT_ANSI__), comma elision is disabled and an
 * empty __VA_ARGS__ would be miscounted as one argument.  The probe
 * expands to a comma only when __VA_ARGS__ is empty so that COUNT sees
 * two arguments (expanding to 0) or one argument (expanding to 1).
 */

#define MEMPOOL_LOCATE_DATA_PROBE() , 0
#define MEMPOOL_LOCATE_DATA_ARG2(_0, _1, ...) _1
#define MEMPOOL_LOCATE_DATA_COUNT(...) \
        MEMPOOL_LOCATE_DATA_ARG2(__VA_ARGS__, 1, 1)
#define MEMPOOL_LOCATE_DATA(...) \
        MEMPOOL_LOCATE_DATA_APPLY( \
            MEMPOOL_LOCATE_DATA_COUNT( \
                MEMPOOL_LOCATE_DATA_PROBE __VA_ARGS__ ()))(__VA_ARGS__)

/* Static mempool definition related macros, in which:
 *   name:     The name of the static mempool
 *   blksize:  The size of each node in the mempool
 *   prealloc: The number of pre-allocated buffers
 *   maxalloc: The number of max allocations, 0 means no limit
 *   dynalloc: The number per dynamic allocations
 *   throttle: The throttle number when mempool is exhausted,
 *             0 means no limit
 *   alignsize: The alignment size of each node in the mempool
 *   section:  The section attribute of the mempool buffer,
 */

#define MEMPOOL_DEFINE_WITH_THROTTLE_ALIGN_ATTR(name, priv, blksize, \
                                               prealloc, maxalloc, \
                                               dynalloc, throttle, \
                                               alignsize, alloc_func, \
                                               free_func, attr) \
  attr aligned_data(alignsize) static char CONCATENATE(name, _buffer) \
  [(prealloc) * MEMPOOL_REALBLOCKSIZE(blksize) + MEMPOOL_HEADER_SIZE]; \
  static struct mempool_s name = \
    { \
      CONCATENATE(name, _buffer), \
      MEMPOOL_REALBLOCKSIZE(blksize) * (prealloc) + MEMPOOL_HEADER_SIZE, \
      ALIGN_UP((blksize), alignsize), \
      MEMPOOL_REALBLOCKSIZE(blksize) * (dynalloc) + MEMPOOL_HEADER_SIZE, \
      (maxalloc), \
      (throttle), \
      true, \
      priv, \
      STRINGIFY(name), \
      alloc_func, \
      free_func, \
      NULL, \
    }

#define MEMPOOL_DEFINE_WITH_THROTTLE_ALIGN(name, priv, blksize, prealloc, \
                                           maxalloc, dynalloc, throttle, \
                                           alignsize) \
  MEMPOOL_DEFINE_WITH_THROTTLE_ALIGN_ATTR(name, priv, blksize, prealloc, \
                                          maxalloc, dynalloc, throttle, \
                                          alignsize, NULL, NULL, )

#define MEMPOOL_DEFINE_WITH_THROTTLE_ALIGN_SECTION(name, priv, blksize, \
                                                   prealloc, maxalloc, \
                                                   dynalloc, throttle, \
                                                   alignsize, ...) \
  MEMPOOL_DEFINE_WITH_THROTTLE_ALIGN_ATTR(name, priv, blksize, prealloc, \
                                          maxalloc, dynalloc, throttle, \
                                          alignsize, NULL, NULL, \
                                          MEMPOOL_LOCATE_DATA(__VA_ARGS__))

#define MEMPOOL_DEFINE(name, blksize, prealloc, maxalloc, dynalloc) \
  MEMPOOL_DEFINE_WITH_THROTTLE_ALIGN(name, NULL, blksize, prealloc, \
                                     maxalloc, dynalloc, 0, MM_ALIGN)

#define MEMPOOL_DEFINE_WITH_ALLOC(name, blksize, prealloc, maxalloc, \
                                  dynalloc, alloc_func, free_func) \
  MEMPOOL_DEFINE_WITH_THROTTLE_ALIGN_ATTR(name, NULL, blksize, prealloc, \
                                          maxalloc, dynalloc, 0, \
                                          MM_ALIGN, alloc_func, free_func, )

/* Static mempool definition related macros for bmp mode, in which:
 *   name:     The name of the static mempool
 *   blksize:  The size of each node in the mempool
 *   prealloc: The number of pre-allocated buffers
 *   maxalloc: The number of max allocations, 0 means no limit
 *   dynalloc: The number per dynamic allocations
 *   throttle: The throttle number when mempool is exhausted,
 *             0 means no limit
 *   alignsize: The alignment size of each node in the mempool
 *   section:  The section attribute of the mempool buffer,
 */

#define MEMPOOL_DEFINE_BMP_WITH_THROTTLE_ALIGN_ATTR(name, priv, blksize, \
                                                   prealloc, maxalloc, \
                                                   dynalloc, throttle, \
                                                   alignsize, alloc_func, \
                                                   free_func, attr) \
  attr aligned_data(alignsize) \
  static DEFINE_PER_CPU_BSS_BMP(char, CONCATENATE(name, _buffer) \
  [(prealloc) * MEMPOOL_REALBLOCKSIZE(blksize) + MEMPOOL_HEADER_SIZE]); \
  static DEFINE_PER_CPU_BMP(struct mempool_s, name) = \
    { \
      CONCATENATE(name, _buffer), \
      MEMPOOL_REALBLOCKSIZE(blksize) * (prealloc) + MEMPOOL_HEADER_SIZE, \
      ALIGN_UP((blksize), alignsize), \
      MEMPOOL_REALBLOCKSIZE(blksize) * (dynalloc) + MEMPOOL_HEADER_SIZE, \
      (maxalloc), \
      (throttle), \
      true, \
      priv, \
      "bmp_" STRINGIFY(name), \
      alloc_func, \
      free_func, \
      NULL, \
    }

#define MEMPOOL_DEFINE_BMP_WITH_THROTTLE_ALIGN(name, priv, blksize, prealloc, \
                                              maxalloc, dynalloc, throttle, \
                                              alignsize) \
  MEMPOOL_DEFINE_BMP_WITH_THROTTLE_ALIGN_ATTR(name, priv, blksize, prealloc, \
                                              maxalloc, dynalloc, throttle, \
                                              alignsize, NULL, NULL, )

#define MEMPOOL_DEFINE_BMP_WITH_THROTTLE_ALIGN_SECTION(name, priv, blksize, \
                                                       prealloc, maxalloc, \
                                                       dynalloc, throttle, \
                                                       alignsize, ...) \
  MEMPOOL_DEFINE_BMP_WITH_THROTTLE_ALIGN_ATTR(name, priv, blksize, prealloc, \
                                              maxalloc, dynalloc, throttle, \
                                              alignsize, NULL, NULL, \
                                              MEMPOOL_LOCATE_DATA(__VA_ARGS__))

#define MEMPOOL_DEFINE_BMP(name, blksize, prealloc, maxalloc, dynalloc) \
  MEMPOOL_DEFINE_BMP_WITH_THROTTLE_ALIGN(name, NULL, blksize, prealloc, \
                                         maxalloc, dynalloc, 0, MM_ALIGN)

#ifdef CONFIG_BMP
#  define MEMPOOL_DEFINE_BMP_WITH_ALLOC(name, blksize, prealloc, maxalloc, \
                                        dynalloc, alloc_func, free_func) \
  MEMPOOL_DEFINE_BMP_WITH_THROTTLE_ALIGN_ATTR(name, NULL, blksize, \
                                              prealloc, maxalloc, \
                                              dynalloc, 0, MM_ALIGN, \
                                              alloc_func, free_func, )
#else
#  define MEMPOOL_DEFINE_BMP_WITH_ALLOC MEMPOOL_DEFINE_WITH_ALLOC
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct mempool_s;
typedef CODE FAR void *(*mempool_alloc_t)(FAR struct mempool_s *pool,
                                          size_t size);
typedef CODE void (*mempool_free_t)(FAR struct mempool_s *pool,
                                    FAR void *addr);
typedef CODE void (*mempool_check_t)(FAR struct mempool_s *pool,
                                     FAR void *addr);

typedef CODE FAR void *(*mempool_multiple_alloc_t)(FAR void *arg,
                                                   size_t alignment,
                                                   size_t size);
typedef CODE void (*mempool_multiple_free_t)(FAR void *arg, FAR void *addr);
typedef CODE size_t (*mempool_multiple_alloc_size_t)(FAR void *arg,
                                                     FAR void *addr);

typedef CODE void (mempool_multiple_foreach_t)(FAR struct mempool_s *pool,
                                               FAR void *arg);

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMPOOL)
struct mempool_procfs_entry_s
{
  FAR const char *name;
  FAR struct mempool_procfs_entry_s *next;
#ifdef CONFIG_MM_RECORD_STACK

  /* This is dynamic control flag whether to turn on backtrace in the heap,
   * you can set it by /proc/mempool.
   */

  bool backtrace;
#endif
};
#endif

/* This structure describes memory buffer pool */

struct mempool_s
{
  FAR void  *initialbase;   /* The initial base pointer of normal mempool */
  size_t     initialsize;   /* The initialize size in normal mempool */
  size_t     blocksize;     /* The size for every block in mempool */
  size_t     expandsize;    /* The size of expand block every time for mempool */
  size_t     maxalloc;      /* The maximum allowed alloc number, 0 means not limit */
  size_t     throttle;      /* The throttle number when mempool is exhausted, 0 means no limit */
  bool       wait;          /* The flag of need to wait when mempool is empty */
  FAR void  *priv;          /* This pointer is used to store the user's private data */
  FAR const char *name;     /* The name of the mempool */
  mempool_alloc_t alloc;    /* The alloc function for mempool */
  mempool_free_t  free;     /* The free function for mempool */
  mempool_check_t check;    /* The check function for mempool */

  /* Private data for memory pool */

  sq_queue_t queue;   /* The free block queue in normal mempool */
  sq_queue_t equeue;  /* The expand block queue for normal mempool */
  size_t     ntotal;  /* The number of total block in mempool */
  size_t     nalloc;  /* The number of used block in mempool */
  spinlock_t lock;    /* The protect lock to mempool */
  sem_t      waitsem; /* The semaphore of waiter get free block */
  sem_t      tsem;    /* The semaphore of throttled waiter */
  bool       init;    /* The flag indicates whether the mempool initialize finished */
#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMPOOL)
  struct mempool_procfs_entry_s procfs; /* The entry of procfs */
#endif
};

struct mpool_dict_s;
struct mempool_multiple_s
{
  FAR struct mempool_s         *pools;       /* The memory pool array */
  size_t                        npools;      /* The number of memory pool array elements */
  size_t                        expandsize;  /* The number not will use it to init erery
                                              * pool expandsize
                                              */
  size_t                        minpoolsize; /* The number is align for each memory pool */
  FAR void                     *arg;         /* This pointer is used to store the user's
                                              * private data
                                              */
  mempool_multiple_alloc_t      alloc;       /* The alloc function for mempool */
  mempool_multiple_alloc_size_t alloc_size;  /* Get the address size of the
                                              * alloc function
                                              */
  mempool_multiple_free_t       free;        /* The free function for mempool */
  size_t                        alloced;     /* Total size of alloc */

  /* This delta describes the relationship between the block size of each
   * mempool in multiple mempool by user initialized. It is automatically
   * detected by the mempool_multiple_init function. If the delta is not
   * equal to 0, the block size of the pool in the multiple mempool is an
   * arithmetic progressions, otherwise it is an increasing progressions.
   */

  size_t                        delta;

  /* It is used to record the information recorded by the mempool during
   * expansion, and find the mempool by adding an index
   */

  rmutex_t                      lock;
  sq_queue_t                    chunk_queue;
  size_t                        chunksize;
  size_t                        init_chunksize;
  size_t                        dict_used;
  size_t                        dict_col_num_log2;
  size_t                        dict_row_num;
  FAR struct mpool_dict_s     **dict;
};

#ifdef CONFIG_MM_RECORD
struct mempool_record_s
{
  unsigned int magic; /* The guard byte, mark is alloc / free, and check
                       * if there is any out of bounds.
                       */
#  ifdef CONFIG_MM_RECORD_PID
  pid_t pid;
  pid_t freepid;
#  endif
#  ifdef CONFIG_MM_RECORD_SEQNO
  unsigned long seqno; /* The sequence of memory malloc */
#  endif
#  ifdef CONFIG_MM_RECORD_STACK
  FAR void *stack;
  FAR void *freestack;
#  endif
};
#endif

struct mempoolinfo_s
{
  unsigned long arena;    /* This is the total size of mempool */
  unsigned long ordblks;  /* This is the number of free blocks for normal mempool */
  unsigned long aordblks; /* This is the number of used blocks */
  unsigned long sizeblks; /* This is the size of a mempool blocks */
  unsigned long nwaiter;  /* This is the number of waiter for mempool */
  unsigned long maxalloc; /* This is the maximum allowed alloc number, 0 means not limit */
  unsigned long throttle; /* This is the number of free blocks throttle limit */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: mempool_init
 *
 * Description:
 *   Initialize a memory pool.
 *   The user needs to specify the initialization information of mempool
 *   including blocksize, initialsize, expandsize.
 *
 * Input Parameters:
 *   pool - Address of the memory pool to be used.
 *
 * Returned Value:
 *   Zero on success; A negated errno value is returned on any failure.
 *
 ****************************************************************************/

int mempool_init(FAR struct mempool_s *pool);

/****************************************************************************
 * Name: mempool_allocate_throttled
 *
 * Description:
 *   Allocate an block from a specific memory pool.
 *
 *   If `throttled` is true, the allocation will be denied and return NULL
 *   if the number of currently free blocks is less than or equal to the
 *   throttle limit.
 *
 *   If there isn't enough memory blocks, This function will expand memory
 *   pool if expandsize isn't zero.
 *
 * Input Parameters:
 *   pool    - Address of the memory pool to be used.
 *   timeout - The maximum time (ms) to wait for a buffer to become
 *             available.
 *   throttled - An indication of the mempool allocation is "throttled".
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

FAR void *mempool_allocate_throttled(FAR struct mempool_s *pool,
                                     unsigned int timeout, bool throttled);

/****************************************************************************
 * Name: mempool_allocate
 *
 * Description:
 *   Allocate an block from a specific memory pool.
 *
 *   If there isn't enough memory blocks, This function will expand memory
 *   pool if expandsize isn't zero.
 *
 * Input Parameters:
 *   pool    - Address of the memory pool to be used.
 *   timeout - The maximum time (ms) to wait for a buffer to become
 *             available.
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

static inline_function
FAR void *mempool_allocate(FAR struct mempool_s *pool, unsigned int timeout)
{
  return mempool_allocate_throttled(pool, timeout, true);
}

/****************************************************************************
 * Name: mempool_tryallocate_throttled
 *
 * Description:
 *   Try to allocate a block from a specific memory pool without waiting.
 *   This is a simplified, non-blocking version that does not support
 *   waiting or pool expansion.
 *
 *   If `throttled` is true, the allocation will be denied and return NULL
 *   if the number of currently free blocks is less than or equal to the
 *   throttle limit.
 *
 * Input Parameters:
 *   pool      - Address of the memory pool to be used.
 *   throttled - An indication of the mempool allocation is "throttled".
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

FAR void *mempool_tryallocate_throttled(FAR struct mempool_s *pool,
                                        bool throttled);

/****************************************************************************
 * Name: mempool_tryallocate
 *
 * Description:
 *   Try to allocate a block from a specific memory pool without waiting.
 *   This is equivalent to mempool_tryallocate_throttled() with
 *   throttled=true.
 *
 * Input Parameters:
 *   pool - Address of the memory pool to be used.
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

static inline_function
FAR void *mempool_tryallocate(FAR struct mempool_s *pool)
{
  return mempool_tryallocate_throttled(pool, true);
}

/****************************************************************************
 * Name: mempool_zallocate_throttled
 *
 * Description:
 *   Allocate an block from a specific memory pool and zero the allocated
 *   block.
 *
 *   If `throttled` is true, the allocation will be denied and return NULL
 *   if the number of currently free blocks is less than or equal to the
 *   throttle limit.
 *
 *   If there isn't enough memory blocks, This function will expand memory
 *   pool if expandsize isn't zero.
 *
 * Input Parameters:
 *   pool    - Address of the memory pool to be used.
 *   timeout - The maximum time (ms) to wait for a buffer to become
 *             available.
 *   throttled - An indication of the mempool allocation is "throttled".
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

FAR void *mempool_zallocate_throttled(FAR struct mempool_s *pool,
                                      unsigned int timeout,
                                      bool throttled);

/****************************************************************************
 * Name: mempool_zallocate
 *
 * Description:
 *   Allocate an block from a specific memory pool and zero the allocated
 *   block.
 *
 *   If there isn't enough memory blocks, This function will expand memory
 *   pool if expandsize isn't zero.
 *
 * Input Parameters:
 *   pool    - Address of the memory pool to be used.
 *   timeout - The maximum time (ms) to wait for a buffer to become
 *             available.
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

static inline_function
FAR void *mempool_zallocate(FAR struct mempool_s *pool,
                            unsigned int timeout)
{
  return mempool_zallocate_throttled(pool, timeout, true);
}

/****************************************************************************
 * Name: mempool_release
 *
 * Description:
 *   Release an memory block to the pool.
 *
 * Input Parameters:
 *   pool - Address of the memory pool to be used.
 *   blk  - The pointer of memory block.
 ****************************************************************************/

void mempool_release(FAR struct mempool_s *pool, FAR void *blk);

/****************************************************************************
 * Name: mempool_member
 *
 * Description:
 *   Test whether 'blk' was handed out by this pool: it lies within the
 *   initial static region or, for an expandable pool, within one of the
 *   heap chunks recorded on expansion.  Lets a caller tell a pool block
 *   from memory obtained elsewhere using only the pointer.
 *
 * Input Parameters:
 *   pool - Address of the memory pool to be used.
 *   blk  - The pointer to test.
 *
 * Returned Value:
 *   true if 'blk' belongs to the pool, false otherwise.
 *
 ****************************************************************************/

bool mempool_member(FAR struct mempool_s *pool, FAR void *blk);

/****************************************************************************
 * Name: mempool_navail_throttled
 *
 * Description:
 *   Return the number of available buffers in the mempool.
 *
 * Input Parameters:
 *   pool      - Address of the memory pool to be used.
 *   throttled - An indication of the mempool allocation is "throttled".
 *
 * Returned Value:
 *   Return the number of available buffers in the mempool, 0 means no room.
 *
 ****************************************************************************/

size_t mempool_navail_throttled(FAR struct mempool_s *pool, bool throttled);

/****************************************************************************
 * Name: mempool_navail
 *
 * Description:
 *   Return the number of available buffers in the mempool.
 *
 * Input Parameters:
 *   pool - Address of the memory pool to be used.
 *
 * Returned Value:
 *   Return the number of available buffers in the mempool, 0 means no room.
 *   SIZE_MAX means no limit: the pool expands on demand and has no
 *   maxalloc.
 *
 ****************************************************************************/

static inline_function size_t mempool_navail(FAR struct mempool_s *pool)
{
  return mempool_navail_throttled(pool, true);
}

/****************************************************************************
 * Name: mempool_info
 *
 * Description:
 *   mempool_info returns a copy of updated current mempool information.
 *
 * Input Parameters:
 *   pool    - Address of the memory pool to be used.
 *   info    - The pointer of mempoolinfo.
 *
 * Returned Value:
 *   OK on success; A negated errno value on any failure.
 ****************************************************************************/

int mempool_info(FAR struct mempool_s *pool, FAR struct mempoolinfo_s *info);

/****************************************************************************
 * Name: mempool_foreach_used
 *
 * Description:
 *   Iterate over all allocated (in-use) blocks in the mempool and invoke
 *   the callback for each one. The callback is invoked without holding
 *   the pool lock, so it may sleep, but the block may be freed or
 *   reallocated concurrently.
 *
 * Input Parameters:
 *   pool     - Address of the memory pool.
 *   callback - Function called for each allocated block.
 *   arg      - Opaque argument passed to callback.
 *
 ****************************************************************************/

typedef void (*mempool_foreach_used_cb_t)(FAR void *blk, FAR void *arg);
void mempool_foreach_used(FAR struct mempool_s *pool,
                          mempool_foreach_used_cb_t callback,
                          FAR void *arg);

/****************************************************************************
 * Name: mempool_foreach_free
 *
 * Description:
 *   Iterate over all free blocks in the mempool and invoke the callback
 *   for each one. The callback is invoked without holding the pool lock,
 *   so it may sleep, but the block may be allocated concurrently.
 *
 * Input Parameters:
 *   pool     - Address of the memory pool.
 *   callback - Function called for each free block.
 *   arg      - Opaque argument passed to callback.
 *
 ****************************************************************************/

typedef void (*mempool_foreach_free_cb_t)(FAR void *blk, FAR void *arg);
void mempool_foreach_free(FAR struct mempool_s *pool,
                          mempool_foreach_free_cb_t callback,
                          FAR void *arg);

/****************************************************************************
 * Name: mempool_memdump
 *
 * Description:
 *   mempool_memdump returns a memory info about specified pid of
 *   task/thread. if pid equals -1, this function will dump all allocated
 *   node and output backtrace for every allocated node for this mempool,
 *   if pid equals -2, this function will dump all free node for this
 *   mempool, and if pid is greater than or equal to 0, will dump pid
 *   allocated node and output backtrace.
 *
 * Input Parameters:
 *   pool    - Address of the memory pool to be used.
 *   dump    - The information of what need dump.
 *
 * Returned Value:
 *   OK on success; A negated errno value on any failure.
 ****************************************************************************/

void mempool_memdump(FAR struct mempool_s *pool,
                     FAR const struct mm_memdump_s *dump);

/****************************************************************************
 * Name: mempool_deinit
 *
 * Description:
 *   Deallocate a memory pool.
 *
 * Input Parameters:
 *   pool    - Address of the memory pool to be used.
 ****************************************************************************/

int mempool_deinit(FAR struct mempool_s *pool);

/****************************************************************************
 * Name: mempool_info_task
 *
 * Description:
 *   Get memory pool's memory used info.
 *
 * Input Parameters:
 *   pool    - Address of the memory pool to be used.
 *   task    - The information of what need retrieve.
 *
 * Returned Value:
 *   Statistics of memory information based on dump.
 ****************************************************************************/

struct mallinfo_task
mempool_info_task(FAR struct mempool_s *pool,
                  FAR const struct malltask *task);

/****************************************************************************
 * Name: mempool_procfs_register
 *
 * Description:
 *   Add a new mempool entry to the procfs file system.
 *
 * Input Parameters:
 *   entry - Describes the entry to be registered.
 *   name  - The name of mempool.
 *
 ****************************************************************************/

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMPOOL)
void mempool_procfs_register(FAR struct mempool_procfs_entry_s *entry,
                             FAR const char *name);
#endif

/****************************************************************************
 * Name: mempool_procfs_unregister
 *
 * Description:
 *   Remove a mempool entry from the procfs file system.
 *
 * Input Parameters:
 *   entry - Describes the entry to be unregistered.
 *
 ****************************************************************************/

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMPOOL)
void mempool_procfs_unregister(FAR struct mempool_procfs_entry_s *entry);
#endif

/****************************************************************************
 * Name: mempool_multiple_init
 *
 * Description:
 *   Initialize multiple memory pool, each element represents a memory pool.
 *   The user needs to specify the initialization information of each mempool
 *   in the array, including blocksize, initialsize, expandsize,
 *   wait. These mempool will be initialized by mempool_init.
 *   The name of all mempool are "name".
 *
 *   This function will initialize the member delta by detecting the
 *   relationship between the each block size of mempool in multiple mempool.
 *
 * Input Parameters:
 *   name            - The name of memory pool.
 *   config          - The mempool config info.
 *   alloc           - The alloc memory function for multiples pool.
 *   alloc_size      - Get the address size of the alloc function.
 *   free            - The free memory function for multiples pool.
 *   arg             - The alloc & free memory functions used arg.
 * Returned Value:
 *   Return an initialized multiple pool pointer on success,
 *   otherwise NULL is returned.
 *
 ****************************************************************************/

FAR struct mempool_multiple_s *
mempool_multiple_init(FAR const char *name,
                      FAR const struct mm_pool_config_s *config,
                      mempool_multiple_alloc_t alloc,
                      mempool_multiple_alloc_size_t allocsize,
                      mempool_multiple_free_t free, FAR void *arg);

/****************************************************************************
 * Name: mempool_multiple_alloc_throttled
 *
 * Description:
 *   Allocate an block from specific multiple memory pool.
 *   If the mempool of the corresponding size doesn't have free block,
 *   it will continue to alloc memory for a larger memory pool until last
 *   mempool in multiple mempools.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   size  - The size of alloc blk.
 *   timeout - The maximum time (ms) to wait for a buffer to become
 *             available.
 *   throttled - The flag to indicate whether the allocation is throttled.
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

FAR void *
mempool_multiple_alloc_throttled(FAR struct mempool_multiple_s *mpool,
                                 size_t size, unsigned int timeout,
                                 bool throttled);

/****************************************************************************
 * Name: mempool_multiple_alloc
 *
 * Description:
 *   Allocate an block from specific multiple memory pool.
 *   If the mempool of the corresponding size doesn't have free block,
 *   it will continue to alloc memory for a larger memory pool until last
 *   mempool in multiple mempools.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   size  - The size of alloc blk.
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

static inline_function
FAR void *mempool_multiple_alloc(FAR struct mempool_multiple_s *mpool,
                                 size_t size)
{
  return mempool_multiple_alloc_throttled(mpool, size, UINT_MAX, true);
}

/****************************************************************************
 * Name: mempool_multiple_realloc
 *
 * Description:
 *   Change the size of the block memory pointed to by oldblk to size bytes.
 *
 * Input Parameters:
 *   mpool  - The handle of multiple memory pool to be used.
 *   oldblk - The pointer to change the size of the block memory.
 *   size   - The size of alloc blk.
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

FAR void *mempool_multiple_realloc(FAR struct mempool_multiple_s *mpool,
                                   FAR void *oldblk, size_t size);

/****************************************************************************
 * Name: mempool_multiple_free
 *
 * Description:
 *   Release an memory block to the multiple memory pool. The blk must have
 *   been returned by a previous call to mempool_multiple_alloc.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   blk  - The pointer of memory block.
 *
 * Returned Value:
 *   Zero on success; Negative number mean the block doesn't come from pool.
 *
 ****************************************************************************/

int mempool_multiple_free(FAR struct mempool_multiple_s *mpool,
                          FAR void *blk);

/****************************************************************************
 * Name: mempool_multiple_alloc_size
 *
 * Description:
 *   Get size of memory block from multiple memory.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   blk  - The pointer of memory block.
 *
 * Returned Value:
 *   The size of memory block on success. Negative number mean the block
 *   doesn't come from pool.
 *
 ****************************************************************************/

ssize_t mempool_multiple_alloc_size(FAR struct mempool_multiple_s *mpool,
                                    FAR void *blk);

/****************************************************************************
 * Name: mempool_multiple_memalign
 *
 * Description:
 *   This function requests more than enough space from malloc, finds a
 *   region within that chunk that meets the alignment request.
 *
 *   The alignment argument must be a power of two.
 *
 *   The memalign is special to multiple mempool because multiple mempool
 *   doesn't support split and shrink chunk operate. So When you alloc a
 *   memory block and find an aligned address in this block, you need to
 *   occupy 8 bytes before the address to save the address of the padding
 *   size and pool to ensure correct use in realloc and free operations.
 *   So we will use bit1 in the previous address of the address to represent
 *   that it is applied by memalign.
 *
 * Input Parameters:
 *   mpool     - The handle of multiple memory pool to be used.
 *   alignment - The alignment request of memory block.
 *   size      - The size of alloc blk.
 *
 * Returned Value:
 *   The size of memory block.
 *
 ****************************************************************************/

FAR void *mempool_multiple_memalign(FAR struct mempool_multiple_s *mpool,
                                    size_t alignment, size_t size);

/****************************************************************************
 * Name: mempool_multiple_memdump
 *
 * Description:
 *   mempool_multiple_memdump returns a memory info about specified pid of
 *   task/thread. if pid equals -1, this function will dump all allocated
 *   node and output backtrace for every allocated node for this multiple
 *   mempool, if pid equals -2, this function will dump all free node for
 *   this multiple mempool, and if pid is greater than or equal to 0, will
 *   dump pid allocated node and output backtrace.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   dump  - The information of what need dump.
 *
 ****************************************************************************/

void mempool_multiple_memdump(FAR struct mempool_multiple_s *mpool,
                              FAR const struct mm_memdump_s *dump);

/****************************************************************************
 * Name: mempool_multiple_deinit
 *
 * Description:
 *   Deallocate multiple memory pool.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *
 ****************************************************************************/

void mempool_multiple_deinit(FAR struct mempool_multiple_s *mpool);

/****************************************************************************
 * Name: mempool_multiple_foreach
 * Description:
 *   Traverse mempool under multiple pool to execute handle.
 ****************************************************************************/

void mempool_multiple_foreach(FAR struct mempool_multiple_s *mpool,
                              mempool_multiple_foreach_t handle,
                              FAR void *arg);

/****************************************************************************
 * Name: mempool_multiple_mallinfo
 * Description:
 *   mallinfo returns a copy of updated current multiples pool information.
 ****************************************************************************/

struct mallinfo
mempool_multiple_mallinfo(FAR struct mempool_multiple_s *mpool);

/****************************************************************************
 * Name: mempool_multiple_info_task
 * Description:
 *   Get multiple memory pool's memory used info.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   task  - The information of what need retrieve.
 *
 * Returned Value:
 *    Statistics of memory information based on dump.
 ****************************************************************************/

struct mallinfo_task
mempool_multiple_info_task(FAR struct mempool_multiple_s *mpool,
                           FAR const struct malltask *task);

/****************************************************************************
 * Name: mempool_multiple_member
 *
 * Description:
 *   Check if an address lies in the mempool.
 *
 * Input Parameters:
 *   mpool - The handle of the multiple memory pool to be used.
 *   blk   - The pointer of memory block.
 *
 * Returned Value:
 *   true if the address is a member of the mempool.  false if not.
 *
 ****************************************************************************/

bool mempool_multiple_member(FAR struct mempool_multiple_s *mpool,
                             FAR void *blk);

/****************************************************************************
 * Name: mempool_get_block_from_record
 * Description:
 *   Get the usr mem blk from record instance, handle alignment correctly.
 *
 * Input Parameters:
 *   record - The struct mempool_record_s already have.
 *
 * Returned Value:
 *   The usr mem blk ptr.
 ****************************************************************************/

#ifdef CONFIG_MM_RECORD
static inline_function FAR void *
mempool_get_block_from_record(FAR struct mempool_record_s *record)
{
  FAR void *blk = (FAR char *)record + MEMPOOL_RECORD_SIZE;
  return blk;
}
#endif

/****************************************************************************
 * Name: mempool_get_record_from_block
 * Description:
 *   Get the record from usr mem blk ptr, handle alignment correctly.
 *
 * Input Parameters:
 *   blk - The usr memblk begin address ptr, If ptr is alloc from memalign
 *         should backward to the address before alignment.
 *
 * Returned Value:
 *   The usr mem blk ptr.
 ****************************************************************************/

#ifdef CONFIG_MM_RECORD
static inline_function
FAR struct mempool_record_s *mempool_get_record_from_block(FAR void *blk)
{
  blk = (FAR char *)blk - MEMPOOL_RECORD_SIZE;
  return (FAR struct mempool_record_s *)blk;
}
#endif

#if defined(__cplusplus)
}
#endif
#endif
