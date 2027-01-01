/****************************************************************************
 * mm/mempool/mempool.c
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

#include <assert.h>
#include <debug.h>
#include <execinfo.h>
#include <stdbool.h>
#include <stdio.h>
#include <syslog.h>
#include <sys/param.h>

#include <nuttx/addrenv.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mm/kasan.h>
#include <nuttx/mm/mempool.h>
#include <nuttx/mutex.h>
#include <nuttx/nuttx.h>
#include <nuttx/percpu.h>
#include <nuttx/sched.h>
#include <nuttx/trace.h>
#include <unistd.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The default callbacks expand a pool of the kernel from the kernel heap.
 * In a flat build with task heaps, this file has no __KERNEL__, and the
 * pools of the kernel must not use the heap of a task.
 */

#if (defined(CONFIG_MM_KERNEL_HEAP) && defined(__KERNEL__)) || \
    (defined(CONFIG_MM_TASK_HEAP) && defined(CONFIG_BUILD_FLAT))
#  define MEMPOOL_USE_KHEAP 1
#endif

/* procfs registration pulls in fs/procfs, a kernel-only library.  Enable it
 * only where that code links: the kernel side of a protected build, or a
 * flat build's single address space.  A protected build's user side keeps
 * the procfs field but never registers, avoiding an undefined reference.
 */

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMPOOL) && \
    (defined(__KERNEL__) || defined(CONFIG_BUILD_FLAT))
#  define MEMPOOL_HAVE_PROCFS 1
#endif

#ifdef CONFIG_MM_RECORD_PID
#  define MEMDUMP_PID_FORMAT      "%6d"
#  define MEMDUMP_PID_ARG(n)      (n),
#else
#  define MEMDUMP_PID_FORMAT      ""
#  define MEMDUMP_PID_ARG(n)
#endif

#ifdef CONFIG_MM_RECORD_SEQNO
#  define MEMDUMP_SEQNO_FORMAT    "%12lu"
#  define MEMDUMP_SEQNO_ARG(n)    (n),
#else
#  define MEMDUMP_SEQNO_FORMAT    ""
#  define MEMDUMP_SEQNO_ARG(n)
#endif

#ifdef CONFIG_MM_RECORD
#define MEMPOOL_MAGIC_FREE  0x55555555
#define MEMPOOL_MAGIC_ALLOC 0xAAAAAAAA

/****************************************************************************
 * Private Types
 ****************************************************************************/

typedef void (*mempool_callback_t)(FAR struct mempool_s *pool,
                                   FAR struct mempool_record_s *record,
                                   FAR const void *input, FAR void *output);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* A pool can wait for a free block only when it cannot expand on demand.
 * MEMPOOL_DEFINE() leaves expandsize at MEMPOOL_HEADER_SIZE, so testing for
 * zero misses every statically defined pool and leaves its waitsem unused.
 */

static inline bool mempool_can_wait(FAR struct mempool_s *pool)
{
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);

  return pool->wait && pool->expandsize < blocksize + MEMPOOL_HEADER_SIZE;
}

static int mempool_wait(FAR sem_t *sem, unsigned int timeout)
{
  if (timeout == UINT_MAX)
    {
      return nxsem_wait_uninterruptible(sem);
    }

  return nxsem_tickwait_uninterruptible(sem, MSEC2TICK(timeout));
}

static inline FAR sq_entry_t *
mempool_remove_queue(FAR struct mempool_s *pool, FAR sq_queue_t *queue)
{
  FAR sq_entry_t *ret = queue->head;
  FAR void *addr = ret;

  if (ret)
    {
      if (!ret->flink)
        {
          queue->tail = NULL;
        }
      else if (pool->check != NULL &&
               (pool->initialbase == NULL || addr < pool->initialbase ||
                addr >= (void *)((char *)pool->initialbase +
                                 pool->initialsize)))
        {
          pool->check(pool, addr);
        }

      queue->head = ret->flink;
      ret->flink = NULL;
    }

  return ret;
}

static inline void mempool_add_queue(FAR struct mempool_s *pool,
                                     FAR sq_queue_t *queue,
                                     FAR char *base, size_t nblks,
                                     size_t blocksize)
{
  while (nblks-- > 0u)
    {
      FAR sq_entry_t *node = (FAR sq_entry_t *)(base + blocksize * nblks);
      bool bypass;
#ifdef CONFIG_MM_RECORD
      FAR struct mempool_record_s *record = (FAR void *)node;

      /* Usr mem layout after record payload,  keep record when overlap. */

      node = (FAR void *)mempool_get_block_from_record(record);
#  ifdef CONFIG_MM_RECORD_STACK
      record->stack = NULL;
      record->freestack = NULL;
#  endif
      record->magic = MEMPOOL_MAGIC_FREE;
#endif
      bypass = kasan_bypass(true);
      sq_addlast(node, queue);
      kasan_bypass(bypass);
    }
}

static bool mempool_is_used(FAR struct mempool_s *pool, FAR void *blkaddr)
{
#ifdef CONFIG_MM_RECORD
  FAR struct mempool_record_s *record =
    (FAR struct mempool_record_s *)blkaddr;

  if (record->magic == MEMPOOL_MAGIC_ALLOC)
    {
      return true;
    }

  return false;
#else
  FAR sq_entry_t *fentry;

  sq_for_every(&pool->queue, fentry)
    {
      if ((FAR void *)fentry == blkaddr)
        {
          return false;
        }
    }

  return true;
#endif
}

static void mempool_foreach_chunk(FAR struct mempool_s *pool,
                                  FAR char *base, size_t nblks, bool used,
                                  mempool_foreach_used_cb_t callback,
                                  FAR void *arg)
{
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  irqstate_t flags;
  bool bypass;
  bool match;
  size_t n;

  for (n = 0; n < nblks; n++)
    {
      FAR char *blkaddr = base + n * blocksize;

      flags = spin_lock_irqsave_notrace(&pool->lock);
      bypass = kasan_bypass(true);
      match = mempool_is_used(pool, blkaddr) == used;
      kasan_bypass(bypass);
      spin_unlock_irqrestore_notrace(&pool->lock, flags);

      if (match)
        {
#ifdef CONFIG_MM_RECORD
          blkaddr += MEMPOOL_RECORD_SIZE;
#endif
          callback(blkaddr, arg);
        }
    }
}

/* Scan blocks chunk by chunk instead of walking pool->queue: the free list
 * changes under concurrent alloc/free once the lock is dropped, while
 * initialbase is fixed and equeue is append-only until mempool_deinit().
 * The pool lock is only held to classify a block, so callbacks may sleep.
 */

static void mempool_foreach_block(FAR struct mempool_s *pool, bool used,
                                  mempool_foreach_used_cb_t callback,
                                  FAR void *arg)
{
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  FAR sq_entry_t *entry;
  FAR char *base;
  size_t chunksize = pool->expandsize;
  irqstate_t flags;
  size_t nblks;

  if (pool->initialsize >= blocksize + MEMPOOL_HEADER_SIZE)
    {
      if (pool->initialbase != NULL)
        {
          nblks = (pool->initialsize - MEMPOOL_HEADER_SIZE) / blocksize;
          mempool_foreach_chunk(pool, pool->initialbase, nblks, used,
                                callback, arg);
        }
      else
        {
          chunksize = pool->initialsize;
        }
    }

  flags = spin_lock_irqsave_notrace(&pool->lock);
  entry = sq_peek(&pool->equeue);
  spin_unlock_irqrestore_notrace(&pool->lock, flags);

  while (entry != NULL)
    {
      nblks = (chunksize - MEMPOOL_HEADER_SIZE) / blocksize;
      base = (FAR char *)entry - (nblks * blocksize);

      mempool_foreach_chunk(pool, base, nblks, used, callback, arg);

      flags = spin_lock_irqsave_notrace(&pool->lock);
      entry = sq_next(entry);
      spin_unlock_irqrestore_notrace(&pool->lock, flags);

      chunksize = pool->expandsize;
    }
}

#ifdef CONFIG_MM_RECORD
static inline void mempool_record(FAR struct mempool_s *pool,
                                  FAR struct mempool_record_s *record,
                                  unsigned int magic)
{
#  ifdef CONFIG_MM_RECORD_STACK
  FAR void **stack;
#  endif

  record->magic = magic;
#  ifdef CONFIG_MM_RECORD_PID
  if (magic == MEMPOOL_MAGIC_ALLOC)
    {
      record->pid = gettid();
    }
  else
    {
      record->freepid = gettid();
    }
#  endif

  MM_INCSEQNO(record);

#  ifdef CONFIG_MM_RECORD_STACK
  stack = (magic == MEMPOOL_MAGIC_ALLOC ?
           &record->stack : &record->freestack);
  backtrace_remove(*stack);
#    ifdef MEMPOOL_HAVE_PROCFS
  if (pool->procfs.backtrace)
    {
      *stack = backtrace_record(
          CONFIG_MM_HEAP_MEMPOOL_RECORD_STACK_SKIP);
    }
  else
#    endif
    {
      *stack = NULL;
    }
#  endif
}

static void mempool_foreach(FAR struct mempool_s *pool,
                            mempool_callback_t callback,
                            FAR const void *input, FAR void *output)
{
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  size_t chunksize = pool->expandsize;
  FAR struct mempool_record_s *record;
  FAR sq_entry_t *entry;
  FAR char *base;
  size_t nblks;

  if (pool->initialsize >= blocksize + MEMPOOL_HEADER_SIZE)
    {
      if (pool->initialbase != NULL)
        {
          /* Static storage is not linked into the expansion queue. */

          nblks = (pool->initialsize - MEMPOOL_HEADER_SIZE) / blocksize;
          base = pool->initialbase;
          while (nblks--)
            {
              record = (FAR struct mempool_record_s *)
                       (base + nblks * blocksize);
              callback(pool, record, input, output);
            }
        }
      else
        {
          /* The first queued chunk can differ from subsequent expansions. */

          chunksize = pool->initialsize;
        }
    }

  sq_for_every(&pool->equeue, entry)
    {
      nblks = (chunksize - MEMPOOL_HEADER_SIZE) / blocksize;
      base = (FAR char *)entry - (nblks * blocksize);

      while (nblks--)
        {
          record = (FAR struct mempool_record_s *)
                   (base + nblks * blocksize);
          callback(pool, record, input, output);
        }

      chunksize = pool->expandsize;
    }
}

#ifdef CONFIG_MM_RECORD_PID
static void mempool_info_task_callback(FAR struct mempool_s *pool,
                                       FAR struct mempool_record_s *record,
                                       FAR const void *input,
                                       FAR void *output)
{
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  FAR const struct malltask *task = input;
  FAR struct mallinfo_task *info = output;

  if (record->magic == MEMPOOL_MAGIC_FREE)
    {
      return;
    }

  if ((MM_DUMP_ASSIGN(task, record) || MM_DUMP_ALLOC(task, record) ||
       MM_DUMP_LEAK(task, record)) && MM_DUMP_SEQNO(task, record))
    {
      info->aordblks++;
      info->uordblks += blocksize;
    }
}
#endif

static void mempool_memdump_callback(FAR struct mempool_s *pool,
                                     FAR struct mempool_record_s *record,
                                     FAR const void *input, FAR void *output)
{
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  size_t overhead = blocksize - pool->blocksize;
  FAR const struct mm_memdump_s *dump = input;

  UNUSED(dump);

  if (record->magic == MEMPOOL_MAGIC_FREE)
    {
      return;
    }

  if ((MM_DUMP_ASSIGN(dump, record) || MM_DUMP_ALLOC(dump, record) ||
       MM_DUMP_LEAK(dump, record)) && MM_DUMP_SEQNO(dump, record))
    {
#  ifdef CONFIG_MM_RECORD_STACK
      char tmp[BACKTRACE_BUFFER_SIZE(CONFIG_LIBC_BACKTRACE_DEPTH)] = "";
      FAR void **stack;
      int stacksize;

      stack = backtrace_get(record->stack, &stacksize);
      if (stack && stacksize)
        {
          backtrace_format(tmp, sizeof(tmp), stack, stacksize);
        }
#  else
      FAR const char *tmp = "";
#  endif

      syslog(LOG_INFO, MEMDUMP_PID_FORMAT "%12zu%9zu"
             MEMDUMP_SEQNO_FORMAT
             "%*p %s\n",
             MEMDUMP_PID_ARG(record->pid)
             blocksize, overhead,
             MEMDUMP_SEQNO_ARG(record->seqno)
             BACKTRACE_PTR_FMT_WIDTH,
             ((FAR char *)record - pool->blocksize), tmp);
    }
}

static void
mempool_memdump_free_callback(FAR struct mempool_s *pool,
                              FAR struct mempool_record_s *record,
                              FAR const void *input, FAR void *output)
{
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  size_t overhead = blocksize - pool->blocksize;

  if (record->magic == MEMPOOL_MAGIC_FREE)
    {
#ifdef CONFIG_MM_RECORD_STACK
      char tmp[BACKTRACE_BUFFER_SIZE(CONFIG_LIBC_BACKTRACE_DEPTH)] = "";
      FAR void **stack;
      int stacksize;

      stack = backtrace_get(record->freestack, &stacksize);
      if (stack && stacksize)
        {
          backtrace_format(tmp, sizeof(tmp), stack, stacksize);
        }
#else
      FAR const char *tmp = "";
#endif
      syslog(LOG_INFO, MEMDUMP_PID_FORMAT "%12zu%9zu%*p %s\n",
             MEMDUMP_PID_ARG(record->freepid)
             blocksize, overhead, BACKTRACE_PTR_FMT_WIDTH,
             mempool_get_block_from_record(record), tmp);
    }
}
#endif

/****************************************************************************
 * Name: mempool_alloc_callback
 *
 * Description:
 *   The static mempool alloc callback function.
 *
 ****************************************************************************/

static FAR void *mempool_alloc_callback(FAR struct mempool_s *pool,
                                        size_t size)
{
#ifdef MEMPOOL_USE_KHEAP
  return kmm_malloc(size);
#else
  return malloc(size);
#endif
}

/****************************************************************************
 * Name: mempool_free_callback
 *
 * Description:
 *   The static mempool free callback function.
 *
 ****************************************************************************/

static void mempool_free_callback(FAR struct mempool_s *pool, FAR void *addr)
{
#ifdef MEMPOOL_USE_KHEAP
  kmm_free(addr);
#else
  free(addr);
#endif
}

/****************************************************************************
 * Name: mempool_check_callback
 *
 * Description:
 *   The static mempool check callback function.
 *
 ****************************************************************************/

static void mempool_check_callback(FAR struct mempool_s *pool,
                                   FAR void *addr)
{
#ifdef MEMPOOL_USE_KHEAP
  DEBUGASSERT(kmm_heapmember(addr));
#else
  DEBUGASSERT(umm_heapmember(addr));
#endif
}

/****************************************************************************
 * Name: mempool_try_init
 *
 * Description:
 *   Try to initialize the memory pool if it is not initialized.
 *
 * Input Parameters:
 *   pool - Address of the memory pool to be used.
 *
 ****************************************************************************/

static inline_function void mempool_try_init(FAR struct mempool_s *pool)
{
  if (!pool->init)
    {
      mempool_init(pool);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mempool_init
 *
 * Description:
 *   Initialize a memory pool.
 *   The user needs to specify the initialization information of mempool
 *   including blocksize, initialsize, expandsize.
 *   This function is also used to auto init the mempool if user do not
 *   call the mempool_init() explicitly.
 *   And if user do not specified the `priv`, `alloc`, `free` and `check`
 *   elements, mempool_init() will use a default dynamic expand method
 *   (expand memory from USER_HEAP/KNR_HEAP) and MEMPOOL_DEFINE defined
 *   mempool will use this method too.
 *
 * Input Parameters:
 *   pool - Address of the memory pool to be used.
 *
 * Returned Value:
 *   Zero on success; A negated errno value is returned on any failure.
 *
 ****************************************************************************/

int mempool_init(FAR struct mempool_s *pool)
{
  static spinlock_t g_mempool_init_lock = SP_UNLOCKED;
  size_t blocksize;
  int ret = OK;

  /* A zero block size would make the initial block count calculation
   * divide by zero.
   */

  if (pool->blocksize == 0)
    {
      return -EINVAL;
    }

  blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);

  if (!pool->init)
    {
      irqstate_t flags;

      flags = spin_lock_irqsave_notrace(&g_mempool_init_lock);
      if (!pool->init)
        {
#ifdef CONFIG_PERCPU_SECTION
          /* MEMPOOL_DEFINE_BMP puts the pool structure and its buffer in
           * the per-CPU data sections.  The link-time initialbase points
           * into CPU 0's copy, so relocate it for the CPU that is
           * initializing this copy of the pool.
           */

          if (strncmp(pool->name, "bmp_", 4) == 0)
            {
              pool->initialbase = (FAR char *)pool->initialbase +
                                  PERCPU_OFFSET * this_cpu();
            }
#endif

          if (pool->alloc == NULL && pool->free == NULL &&
              pool->check == NULL)
            {
              /* Default dynamic expand feature */

              pool->alloc = mempool_alloc_callback;
              pool->free  = mempool_free_callback;
              pool->check = mempool_check_callback;
            }

          sq_init(&pool->queue);
          sq_init(&pool->equeue);
          pool->nalloc = 0;
          pool->ntotal = 0;

          /* Without an alloc callback the pool has no memory for its
           * initial blocks when there is no initialbase, or to expand
           * with.
           */

          if (pool->alloc == NULL &&
              ((pool->initialbase == NULL &&
                pool->initialsize >= blocksize + MEMPOOL_HEADER_SIZE) ||
               pool->expandsize >= blocksize + MEMPOOL_HEADER_SIZE))
            {
              ret = -EINVAL;
            }

          if (ret >= 0 &&
              pool->initialsize >= blocksize + MEMPOOL_HEADER_SIZE)
            {
              size_t ninitial = (pool->initialsize - MEMPOOL_HEADER_SIZE)
                                / blocksize;
              size_t size = ninitial * blocksize + MEMPOOL_HEADER_SIZE;
              FAR char *base;

              if (pool->initialbase == NULL)
                {
                  base = pool->alloc(pool, size);
                  if (base == NULL)
                    {
                      ret = -ENOMEM;
                    }
                  else
                    {
                      mempool_add_queue(pool, &pool->queue, base,
                                        ninitial, blocksize);
                      pool->ntotal = ninitial;
                      sq_addlast((FAR sq_entry_t *)(base + ninitial *
                                 blocksize), &pool->equeue);
                      kasan_poison(base, size);
                    }
                }
              else
                {
                  DEBUGASSERT(pool->initialsize >= size);
                  base = pool->initialbase;
                  mempool_add_queue(pool, &pool->queue, base, ninitial,
                                    blocksize);
                  pool->ntotal = ninitial;
                }
            }

          if (ret >= 0)
            {
              spin_lock_init(&pool->lock);
              if (mempool_can_wait(pool))
                {
                  nxsem_init(&pool->waitsem, 0, 0);
                  nxsem_init(&pool->tsem, 0, 0);
                }

#ifdef MEMPOOL_HAVE_PROCFS
              mempool_procfs_register(&pool->procfs, pool->name);
#  ifdef CONFIG_MM_RECORD_STACK_DEFAULT
              pool->procfs.backtrace = true;
#  elif defined(CONFIG_MM_RECORD_STACK)
              pool->procfs.backtrace = false;
#  endif
#endif

              pool->init = true;
            }
        }

      spin_unlock_irqrestore_notrace(&g_mempool_init_lock, flags);
    }

  return ret;
}

/****************************************************************************
 * Name: mempool_tryallocate_throttled
 *
 * Description:
 *   Try to allocate a block from a specific memory pool without waiting.
 *   This is a simplified, non-blocking version of mempool_allocate_throttled
 *   that does not support:
 *   - Waiting on semaphore
 *   - Pool expansion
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
                                        bool throttled)
{
#ifdef CONFIG_MM_RECORD
  FAR struct mempool_record_s *record;
#endif
  FAR sq_entry_t *blk;
  irqstate_t flags;
  bool bypass;

  mempool_try_init(pool);

  flags = spin_lock_irqsave_notrace(&pool->lock);

  /* The maximum number of concurrent allocations applies whether or not a
   * free block is queued.
   */

  if (pool->maxalloc > 0u && pool->nalloc >= pool->maxalloc)
    {
      spin_unlock_irqrestore_notrace(&pool->lock, flags);
      return NULL;
    }

  /* Check throttle limit */

  if (throttled && pool->throttle &&
      (pool->ntotal - pool->nalloc <= pool->throttle))
    {
      spin_unlock_irqrestore_notrace(&pool->lock, flags);
      minfo("INFO: mempool_tryallocate: free:%zu throttle=%zu\n",
            pool->ntotal - pool->nalloc, pool->throttle);
      return NULL;
    }

  /* Try to get a block from the queue (no waiting, no expansion) */

  bypass = kasan_bypass(true);
  blk = mempool_remove_queue(pool, &pool->queue);

  if (blk != NULL)
    {
      pool->nalloc++;
      spin_unlock_irqrestore_notrace(&pool->lock, flags);

      /* mempool_record() may sleep via backtrace_record() ->
       * backtrace_expand() -> mm_malloc(), so it must run after the
       * pool spinlock is released to avoid sleep-in-atomic deadlock.
       * kasan_bypass is kept active across this call so that reading
       * record->magic does not trip a kasan poison check on the
       * record area.
       */

#ifdef CONFIG_MM_RECORD
      record = mempool_get_record_from_block(blk);
      DEBUGASSERT(record->magic == MEMPOOL_MAGIC_FREE);
      mempool_record(pool, record, MEMPOOL_MAGIC_ALLOC);
#endif
      kasan_bypass(bypass);

      blk = kasan_unpoison(blk, pool->blocksize);
#ifdef CONFIG_MM_FILL_ALLOCATIONS
      memset(blk, MM_ALLOC_MAGIC, pool->blocksize);
#endif
    }
  else
    {
      kasan_bypass(bypass);
      spin_unlock_irqrestore_notrace(&pool->lock, flags);
    }

  return blk;
}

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
                                     unsigned int timeout, bool throttled)
{
#ifdef CONFIG_MM_RECORD
  FAR struct mempool_record_s *record;
#endif
  FAR sq_entry_t *blk = NULL;
  irqstate_t flags;
  bool bypass;
  bool retry;

  mempool_try_init(pool);

  do
    {
      retry = false;
      flags = spin_lock_irqsave_notrace(&pool->lock);
      if (throttled && pool->throttle &&
          (pool->ntotal - pool->nalloc <= pool->throttle))
        {
          spin_unlock_irqrestore_notrace(&pool->lock, flags);
          minfo("INFO: mempool_allocate: free:%zu throttle=%zu\n",
                pool->ntotal - pool->nalloc, pool->throttle);

          /* Wait until a release leaves more free blocks than the
           * throttle limit.
           */

          if (mempool_can_wait(pool) && timeout)
            {
              retry = mempool_wait(&pool->tsem, timeout) >= 0;
            }
        }
      else if (pool->maxalloc > 0u && pool->nalloc >= pool->maxalloc)
        {
          /* The maximum number of concurrent allocations is reached,
           * whether or not a free block is queued.
           */

          spin_unlock_irqrestore_notrace(&pool->lock, flags);
          merr("ERROR: mempool_allocate: maxalloc=%zu\n",
               pool->maxalloc);
          mm_trace_event(LOG_EMERG, DIAG_MM_ALLOC_FAIL,
                        "Pool:%p,BlockSize:%zu,Total:%zu,Alloc:%zu",
                        pool, pool->blocksize, pool->ntotal, pool->nalloc);
          break;
        }
      else
        {
          bypass = kasan_bypass(true);

          blk = mempool_remove_queue(pool, &pool->queue);
          if (blk == NULL)
            {
              size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);

              kasan_bypass(bypass);
              spin_unlock_irqrestore_notrace(&pool->lock, flags);
              if (pool->expandsize >= blocksize + MEMPOOL_HEADER_SIZE)
                {
                  size_t nexpand = (pool->expandsize -
                                    MEMPOOL_HEADER_SIZE) / blocksize;
                  size_t size = nexpand * blocksize +
                                MEMPOOL_HEADER_SIZE;
                  FAR char *base = pool->alloc(pool, size);

                  if (base != NULL)
                    {
                      kasan_poison(base, size);

                      flags = spin_lock_irqsave_notrace(&pool->lock);
                      bypass = kasan_bypass(true);

                      mempool_add_queue(pool, &pool->queue,
                                        base, nexpand, blocksize);
                      pool->ntotal += nexpand;
                      sq_addlast((FAR sq_entry_t *)(base + nexpand *
                                 blocksize), &pool->equeue);
                      blk = mempool_remove_queue(pool, &pool->queue);
                    }
                  else
                    {
                      mm_trace_event(LOG_EMERG, DIAG_MM_ALLOC_FAIL,
                                    "Pool:%p,BlockSize:%zu,Total:%zu,"
                                    "Alloc:%zu", pool, pool->blocksize,
                                    pool->ntotal, pool->nalloc);
                    }
                }
              else if (mempool_can_wait(pool) && timeout)
                {
                  retry = mempool_wait(&pool->waitsem, timeout) >= 0;
                }
            }
        }
    }
  while (retry);

  if (blk != NULL)
    {
      pool->nalloc++;
      spin_unlock_irqrestore_notrace(&pool->lock, flags);

      /* mempool_record() may sleep via backtrace_record() ->
       * backtrace_expand() -> mm_malloc(), so it must run after the
       * pool spinlock is released to avoid sleep-in-atomic deadlock.
       * kasan_bypass is kept active across this call so that reading
       * record->magic does not trip a kasan poison check on the
       * record area.
       */

#ifdef CONFIG_MM_RECORD
      record = mempool_get_record_from_block(blk);
      DEBUGASSERT(record->magic == MEMPOOL_MAGIC_FREE);
      mempool_record(pool, record, MEMPOOL_MAGIC_ALLOC);
#endif
      kasan_bypass(bypass);

      blk = kasan_unpoison(blk, pool->blocksize);
#ifdef CONFIG_MM_FILL_ALLOCATIONS
      memset(blk, MM_ALLOC_MAGIC, pool->blocksize);
#endif
    }

  return blk;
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
                                      bool throttled)
{
  FAR void *blk = mempool_allocate_throttled(pool, timeout, throttled);

  if (blk != NULL)
    {
      memset(blk, 0, pool->blocksize);
    }

  return blk;
}

/****************************************************************************
 * Name: mempool_release
 *
 * Description:
 *   Release a memory block to the pool.
 *
 * Input Parameters:
 *   pool - Address of the memory pool to be used.
 *   blk  - The pointer of memory block.
 ****************************************************************************/

void mempool_release(FAR struct mempool_s *pool, FAR void *blk)
{
  irqstate_t flags;
  size_t nfree;
  bool bypass;
#ifdef CONFIG_MM_RECORD
  FAR struct mempool_record_s *record;

  /* Backward to real record, not really free, blk don't have to update */

  bypass = kasan_bypass(true);
  record = mempool_get_record_from_block(blk);

  /* Check double free or out of out of bounds */

  if (record->magic != MEMPOOL_MAGIC_ALLOC)
    {
      mm_trace_event(LOG_EMERG, DIAG_MM_FREE_FAIL,
                    "Address:%p,Reason:double-free", blk);
      DEBUGPANIC();
      return;
    }

  mempool_record(pool, record, MEMPOOL_MAGIC_FREE);
#else
  bypass = kasan_bypass(true);
#endif

  flags = spin_lock_irqsave_notrace(&pool->lock);

  pool->nalloc--;

  /* The fill memset below is instrumented, so clear any poison a nested
   * pool may have left inside this block first, mirroring the alloc path.
   */

  blk = kasan_unpoison(blk, pool->blocksize);
#ifdef CONFIG_MM_FILL_ALLOCATIONS
  memset(blk, MM_FREE_MAGIC, pool->blocksize);
#endif

  sq_addlast(blk, &pool->queue);
  nfree = pool->ntotal - pool->nalloc;

  kasan_poison(blk, pool->blocksize);
  kasan_bypass(bypass);
  spin_unlock_irqrestore_notrace(&pool->lock, flags);
  if (mempool_can_wait(pool))
    {
      int semcount = 0;

      nxsem_get_value(&pool->waitsem, &semcount);
      if (semcount < 1)
        {
          nxsem_post(&pool->waitsem);
        }

      if (pool->throttle && nfree > pool->throttle)
        {
          nxsem_get_value(&pool->tsem, &semcount);
          if (semcount < 1)
            {
              nxsem_post(&pool->tsem);
            }
        }
    }
}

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

bool mempool_member(FAR struct mempool_s *pool, FAR void *blk)
{
  FAR char *addr = blk;
  FAR sq_entry_t *entry;
  irqstate_t flags;
  size_t blocksize;
  FAR char *base;
  bool ret = false;

  if (pool == NULL || blk == NULL)
    {
      return false;
    }

  /* The initial static region is fixed after init, so needs no lock. */

  base = pool->initialbase;
  if (addr >= base && addr < base + pool->initialsize)
    {
      return true;
    }

  /* Only an expandable pool records heap chunks in equeue; a pool that
   * never expands returns here without taking the lock.
   */

  blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  if (pool->expandsize >= blocksize + MEMPOOL_HEADER_SIZE)
    {
      size_t nblks = (pool->expandsize - MEMPOOL_HEADER_SIZE) / blocksize;

      flags = spin_lock_irqsave_notrace(&pool->lock);
      sq_for_every(&pool->equeue, entry)
        {
          base = (FAR char *)entry - nblks * blocksize;

          if (addr >= base && addr < base + nblks * blocksize)
            {
              ret = true;
              break;
            }
        }

      spin_unlock_irqrestore_notrace(&pool->lock, flags);
    }

  return ret;
}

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
 *   SIZE_MAX means no limit: the pool expands on demand and has no
 *   maxalloc.
 *
 ****************************************************************************/

size_t mempool_navail_throttled(FAR struct mempool_s *pool, bool throttled)
{
  irqstate_t flags;
  size_t ret;
  size_t left;

  DEBUGASSERT(pool != NULL);
  mempool_try_init(pool);

  flags = spin_lock_irqsave_notrace(&pool->lock);
  ret = pool->ntotal - pool->nalloc;
  if (pool->maxalloc > 0u)
    {
      /* Allocations stop at maxalloc even when free blocks remain. */

      left = pool->nalloc < pool->maxalloc ?
             pool->maxalloc - pool->nalloc : 0;
      if (ret > left)
        {
          ret = left;
        }
    }

  if (throttled && pool->throttle)
    {
      if (ret > pool->throttle)
        {
          ret -= pool->throttle;
        }
      else
        {
          ret = 0;
        }
    }

  spin_unlock_irqrestore_notrace(&pool->lock, flags);
  return ret;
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

int mempool_info(FAR struct mempool_s *pool, FAR struct mempoolinfo_s *info)
{
  size_t blocksize;
  irqstate_t flags;
  bool bypass;

  DEBUGASSERT(pool != NULL && info != NULL);

  if (pool == NULL || info == NULL)
    {
      return -EINVAL;
    }

  mempool_try_init(pool);

  blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  flags = spin_lock_irqsave_notrace(&pool->lock);
  bypass = kasan_bypass(true);
  info->ordblks = sq_count(&pool->queue);
  info->aordblks = pool->nalloc;
  info->arena = sq_count(&pool->equeue) * MEMPOOL_HEADER_SIZE +
    (info->aordblks + info->ordblks) * blocksize;
  info->maxalloc = pool->maxalloc;
  info->throttle = 0;
  if (info->ordblks > pool->throttle)
    {
      info->throttle = info->ordblks - pool->throttle;
    }

  kasan_bypass(bypass);
  spin_unlock_irqrestore_notrace(&pool->lock, flags);
  info->sizeblks = blocksize;
  if (mempool_can_wait(pool))
    {
      int semcount = 0;

      nxsem_get_value(&pool->waitsem, &semcount);
      info->nwaiter = semcount >= 0 ? 0 : (unsigned long)-semcount;
      nxsem_get_value(&pool->tsem, &semcount);
      info->nwaiter += semcount >= 0 ? 0 : (unsigned long)-semcount;
    }
  else
    {
      info->nwaiter = 0;
    }

  return 0;
}

/****************************************************************************
 * Name: mempool_info_task
 ****************************************************************************/

struct mallinfo_task
mempool_info_task(FAR struct mempool_s *pool,
                  FAR const struct malltask *task)
{
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  struct mallinfo_task info =
    {
      0, 0
    };

  mempool_try_init(pool);

  if (task->pid == PID_MM_FREE)
    {
      irqstate_t flags = spin_lock_irqsave_notrace(&pool->lock);
      size_t count = pool->ntotal - pool->nalloc;

      spin_unlock_irqrestore_notrace(&pool->lock, flags);
      info.aordblks += count;
      info.uordblks += count * blocksize;
    }
  else if (task->pid == PID_MM_ALLOC)
    {
      irqstate_t flags = spin_lock_irqsave_notrace(&pool->lock);
      size_t nalloc = pool->nalloc;

      spin_unlock_irqrestore_notrace(&pool->lock, flags);

      info.aordblks += nalloc;
      info.uordblks += nalloc * blocksize;
    }
#ifdef CONFIG_MM_RECORD_PID
  else
    {
      mempool_foreach(pool, mempool_info_task_callback, task, &info);
    }
#endif

  return info;
}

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
                     FAR const struct mm_memdump_s *dump)
{
  mempool_try_init(pool);

#ifdef CONFIG_MM_RECORD
  if (dump->pid == PID_MM_FREE)
    {
      mempool_foreach(pool, mempool_memdump_free_callback, NULL, NULL);
    }
  else
    {
      mempool_foreach(pool, mempool_memdump_callback, dump, NULL);
    }
#else
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  size_t overhead = blocksize - pool->blocksize;

  /* Avoid race condition.
   * When backtrace is not enabled, printing all nodes requires traversing
   * the linked list, but there is no safe way to protect it. So we only
   * print the block dump when backtrace is enabled, and this is done by
   * magic to perform a safe traversal.
   */

  syslog(LOG_INFO, "%12zu%9zu%*p skip block dump\n",
         blocksize, overhead, BACKTRACE_PTR_FMT_WIDTH, pool);
#endif
}

/****************************************************************************
 * Name: mempool_foreach_used
 *
 * Description:
 *   Iterate over all allocated (in-use) blocks in the mempool and invoke
 *   the callback for each one. The callback is invoked without holding
 *   the pool lock, so it may sleep, but the block may be freed or
 *   reallocated concurrently.
 *
 ****************************************************************************/

void mempool_foreach_used(FAR struct mempool_s *pool,
                          mempool_foreach_used_cb_t callback,
                          FAR void *arg)
{
  mempool_try_init(pool);
  mempool_foreach_block(pool, true, callback, arg);
}

/****************************************************************************
 * Name: mempool_foreach_free
 *
 * Description:
 *   Iterate over all free blocks in the mempool and invoke the callback
 *   for each one. The callback is invoked without holding the pool lock,
 *   so it may sleep, but the block may be allocated concurrently.
 *
 ****************************************************************************/

void mempool_foreach_free(FAR struct mempool_s *pool,
                          mempool_foreach_free_cb_t callback,
                          FAR void *arg)
{
  mempool_try_init(pool);
  mempool_foreach_block(pool, false, callback, arg);
}

/****************************************************************************
 * Name: mempool_deinit
 *
 * Description:
 *   Deallocate a memory pool.
 *
 * Input Parameters:
 *   pool    - Address of the memory pool to be used.
 ****************************************************************************/

int mempool_deinit(FAR struct mempool_s *pool)
{
  size_t blocksize = MEMPOOL_REALBLOCKSIZE(pool->blocksize);
  FAR sq_entry_t *blk;
  size_t count = 0;
  int ret = -EBUSY;
  bool bypass;

  if (pool->nalloc == 0u)
    {
      bypass = kasan_bypass(true);

      /* The initial blocks are only queued when mempool_init() allocated
       * them; a caller-provided initialbase is not part of equeue, so the
       * queued chunks are all expansions of expandsize blocks.
       */

      if (pool->initialbase == NULL &&
          pool->initialsize >= blocksize + MEMPOOL_HEADER_SIZE)
        {
          count = (pool->initialsize - MEMPOOL_HEADER_SIZE) / blocksize;
        }

      if (count == 0u)
        {
          if (pool->expandsize >= blocksize + MEMPOOL_HEADER_SIZE)
            {
              count = (pool->expandsize - MEMPOOL_HEADER_SIZE) / blocksize;
            }
        }

#ifdef MEMPOOL_HAVE_PROCFS
      mempool_procfs_unregister(&pool->procfs);
#endif

      while ((blk = mempool_remove_queue(pool, &pool->equeue)) != NULL)
        {
          blk = (FAR sq_entry_t *)((FAR char *)blk - count * blocksize);

          blk = kasan_unpoison(blk, count * blocksize + MEMPOOL_HEADER_SIZE);
          pool->free(pool, blk);
          if (pool->expandsize >= blocksize + MEMPOOL_HEADER_SIZE)
            {
              count = (pool->expandsize - MEMPOOL_HEADER_SIZE) / blocksize;
            }
        }

      if (mempool_can_wait(pool))
        {
          nxsem_destroy(&pool->waitsem);
          nxsem_destroy(&pool->tsem);
        }

      kasan_bypass(bypass);
      pool->init = false;
      ret = OK;
    }

  return ret;
}
