/****************************************************************************
 * mm/tlsf/mm_tlsf.c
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

#include <unistd.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <execinfo.h>
#include <sched.h>
#include <nuttx/atomic.h>
#include <stdio.h>
#include <string.h>
#include <syslog.h>
#include <sys/param.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/fs/procfs.h>
#include <nuttx/lib/lib.h>
#include <nuttx/mutex.h>
#include <nuttx/atomic.h>
#include <nuttx/mm/mm.h>
#include <nuttx/mm/kasan.h>
#include <nuttx/mm/mempool.h>
#include <nuttx/sched.h>
#include <nuttx/sched_note.h>
#include <nuttx/trace.h>
#include <nuttx/pgalloc.h>

#include "tlsf/tlsf.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_MM_RECORD_PID
#  define MEMDUMP_PID_FORMAT      "%6d"
#  define MEMDUMP_PID_HEADER      "%6s"
#  define MEMDUMP_PID_ARG(n)      (n),
#else
#  define MEMDUMP_PID_FORMAT      ""
#  define MEMDUMP_PID_HEADER      ""
#  define MEMDUMP_PID_ARG(n)
#endif

#ifdef CONFIG_MM_RECORD_SEQNO
#  define MEMDUMP_SEQNO_FORMAT    "%12lu"
#  define MEMDUMP_SEQNO_HEADER    "%12s"
#  define MEMDUMP_SEQNO_ARG(n)    (n),
#else
#  define MEMDUMP_SEQNO_FORMAT    ""
#  define MEMDUMP_SEQNO_HEADER    ""
#  define MEMDUMP_SEQNO_ARG(n)
#endif

#ifdef CONFIG_MM_RECORD_STACK
#  define MEMDUMP_STACK_HEADER    "%s"
#  define MEMDUMP_STACK_ARG(s)    , (s)
#else
#  define MEMDUMP_STACK_HEADER    ""
#  define MEMDUMP_STACK_ARG(s)
#endif

#if CONFIG_MM_HEAP_MEMPOOL_THRESHOLD > 0
#  if CONFIG_MM_MIN_BLKSIZE != 0
#    define MEMPOOL_STEP CONFIG_MM_MIN_BLKSIZE
#  else
#    define MEMPOOL_STEP tlsf_align_size()
#  endif

/* A pool block is reused as a struct mm_delaynode_s by delay free, so
 * skip the pools whose block is smaller than it.
 */

#  define MEMPOOL_SKIP \
     (ALIGN_UP(sizeof(struct mm_delaynode_s), MEMPOOL_STEP) / \
      MEMPOOL_STEP - 1)
#  define MEMPOOL_NPOOLS \
     (CONFIG_MM_HEAP_MEMPOOL_THRESHOLD / tlsf_align_size() - MEMPOOL_SKIP)
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mm_delaynode_s
{
  FAR struct mm_delaynode_s *flink;
  mm_delaycb_t cb;  /* Optional callback, NULL means free */
};

struct mm_delayhead_s
{
  FAR struct mm_delaynode_s *head;

#if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  size_t delaycount;
#endif
};

typedef struct mm_delayhead_s mm_delaylist_t[CPU_SETSIZE];

struct mm_heap_s
{
  /* Mutually exclusive access to this data set is enforced with
   * the following un-named mutex.
   */

  mutex_t mm_lock;

#ifdef CONFIG_BUILD_KERNEL
  /* Mutex for the growth of the heap with sbrk() */

  mutex_t mm_brklock;
#endif

  /* This is the size of the heap provided to mm */

  size_t mm_heapsize;

  /* This is the heap maximum used memory size */

  size_t mm_maxused;

  /* This is the current used size of the heap */

  size_t mm_curused;

  /* This is the first and last of the heap */

  FAR void *mm_heapstart[CONFIG_MM_REGIONS];
  FAR void *mm_heapend[CONFIG_MM_REGIONS];

#if CONFIG_MM_REGIONS > 1
  int mm_nregions;
#endif

  tlsf_t mm_tlsf; /* The tlfs context */

  /* The is a multiple mempool of the heap */

#ifdef CONFIG_MM_HEAP_MEMPOOL
  size_t                         mm_threshold;
  FAR struct mempool_multiple_s *mm_mpool;
#endif

  /* Free delay list, for some situation can't do free immediately */

  mm_delaylist_t mm_delay;

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMINFO)
  FAR struct procfs_meminfo_entry_s *mm_procfs;
#endif

#ifdef CONFIG_MM_HEAP_FORBID
  atomic_t mm_forbid;
#endif

  /* Kasan is disable or enable for this heap */

  bool mm_nokasan;

  /* The heap structure itself is allocated by this manager */

  bool mm_allocheap;

#ifdef CONFIG_MM_TASK_HEAP
  /* Number of task groups sharing this heap */

  unsigned int mm_refs;
#endif
};

#ifdef CONFIG_MM_RECORD
struct memdump_record_s
{
#ifdef CONFIG_MM_RECORD_PID
  pid_t pid;                                /* The pid for caller */
#endif
#ifdef CONFIG_MM_RECORD_SEQNO
  unsigned long seqno;                      /* The sequence of memory malloc */
#endif
#ifdef CONFIG_MM_RECORD_STACK
  FAR void *stack;                          /* The backtrace buffer for caller */
#endif
};
#endif

struct mm_mallinfo_handler_s
{
  FAR const struct malltask *task;
  FAR struct mallinfo_task *info;
};

#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
struct mm_tlsf_node_s
{
  FAR void *ptr;
  size_t size;
};
#endif

struct mm_memdump_priv_s
{
  struct mm_memdump_s dump;
  struct mallinfo_task info;
#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
  struct mm_tlsf_node_s node[CONFIG_MM_HEAP_BIGGEST_COUNT];
  size_t filled;
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int mm_lock(FAR struct mm_heap_s *heap);
static void mm_unlock(FAR struct mm_heap_s *heap);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifndef CONFIG_MM_HEAP_FORBID
#  define mm_skip_operation(heap, mem, size) false
#else
static inline_function bool mm_skip_operation(FAR struct mm_heap_s *heap,
                                              FAR void *mem, size_t size)
{
  int mask = atomic_read(&heap->mm_forbid);
  int type;

  if (mask == MM_FORBID_NONE)
    {
      return false;
    }

  /* Classify the operation by its (mem, size) encoding:
   *   free:     (mem != NULL && size == 0)     -> MM_FORBID_FREE
   *   alloc:    (mem == NULL && size != 0)     -> MM_FORBID_ALLOC
   *   realloc:  (mem != NULL && size != 0)     -> MM_FORBID_BOTH
   */

  type = MM_FORBID_TYPE(mem, size);

  if ((mask & type) == 0)
    {
      return false;
    }

  return board_heap_forbid_hook(heap, mem, size);
}
#endif

#ifdef CONFIG_MM_HEAP_MEMPOOL
static inline_function
void memdump_info_pool(FAR struct mm_memdump_priv_s *priv,
                       FAR struct mm_heap_s *heap)
{
  priv->info = mempool_multiple_info_task(heap->mm_mpool, &priv->dump);
}

static inline_function
void memdump_dump_pool(FAR struct mm_memdump_priv_s *priv,
                       FAR struct mm_heap_s *heap)
{
  if (priv->info.aordblks > 0)
    {
      mempool_multiple_memdump(heap->mm_mpool, &priv->dump);
    }
}
#else
#  define memdump_info_pool(priv,heap)
#  define memdump_dump_pool(priv,heap)
#endif

#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)

/****************************************************************************
 * Name: mm_lock_irq
 *
 * Description:
 *   Locking by pausing interruption
 *
 ****************************************************************************/

static irqstate_t mm_lock_irq(FAR struct mm_heap_s *heap)
{
  UNUSED(heap);
  return irq_save();
}

/****************************************************************************
 * Name: mm_unlock_irq
 *
 * Description:
 *   Release the lock by resuming the interrupt
 *
 ****************************************************************************/

static void mm_unlock_irq(FAR struct mm_heap_s *heap, irqstate_t state)
{
  UNUSED(heap);
  irq_restore(state);
}

#endif

static void memdump_allocnode(FAR void *ptr, size_t size)
{
#ifdef CONFIG_MM_RECORD
  FAR struct memdump_record_s *buf =
    ptr + size - sizeof(struct memdump_record_s);
#endif
#ifdef CONFIG_MM_RECORD_STACK
  char tmp[BACKTRACE_BUFFER_SIZE(CONFIG_LIBC_BACKTRACE_DEPTH)] = "";
  FAR void **stack;
  int stacksize;

  stack = backtrace_get(buf->stack, &stacksize);
  if (stack && stacksize)
    {
      backtrace_format(tmp, sizeof(tmp), stack, stacksize);
    }
#else
  const char *tmp = "";
#endif

  syslog(LOG_INFO, MEMDUMP_PID_FORMAT "%12zu"
         MEMDUMP_SEQNO_FORMAT
         "%*p %s\n",
         MEMDUMP_PID_ARG(buf->pid)
         size,
         MEMDUMP_SEQNO_ARG(buf->seqno)
         BACKTRACE_PTR_FMT_WIDTH, ptr, tmp);
}

#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
static int memdump_record_comare(FAR const void *a, FAR const void *b)
{
  FAR struct mm_tlsf_node_s *node_a = (FAR struct mm_tlsf_node_s *)a;
  FAR struct mm_tlsf_node_s *node_b = (FAR struct mm_tlsf_node_s *)b;
  size_t size_a = node_a->size;
  size_t size_b = node_b->size;

  return size_a > size_b ? 1 : -1;
}

static void memdump_record_biggest(FAR struct mm_memdump_priv_s *priv,
                                   FAR void *ptr, size_t size)
{
  if (priv->filled < CONFIG_MM_HEAP_BIGGEST_COUNT)
    {
      priv->node[priv->filled].ptr  = ptr;
      priv->node[priv->filled].size = size;
      priv->filled++;
    }
  else
    {
      if (size <= priv->node[0].size)
        {
          return;
        }

      priv->node[0].ptr  = ptr;
      priv->node[0].size = size;
    }

  if (priv->filled > 1)
    {
      qsort(priv->node, priv->filled, sizeof(struct mm_tlsf_node_s),
            memdump_record_comare);
    }
}

static void memdump_dump_biggestnodes(FAR struct mm_memdump_priv_s *priv)
{
  size_t i;

  for (i = 0; i < priv->filled; i++)
    {
      priv->info.uordblks += priv->node[i].size;
      memdump_allocnode(priv->node[i].ptr, priv->node[i].size);
    }

  priv->info.aordblks = priv->filled;
}
#endif

#ifdef CONFIG_MM_RECORD
/****************************************************************************
 * Name: memdump_backtrace
 ****************************************************************************/

static void memdump_backtrace(FAR struct mm_heap_s *heap,
                              FAR struct memdump_record_s *buf)
{
#  ifdef CONFIG_MM_RECORD_STACK
  FAR struct tls_info_s *info = tls_get_info();
#  endif

#  ifdef CONFIG_MM_RECORD_PID
  buf->pid = _SCHED_GETTID();
#  endif
  MM_INCSEQNO(buf);
#  ifdef CONFIG_MM_RECORD_STACK
  if ((heap->mm_procfs && heap->mm_procfs->backtrace) ||
      (info && info->tl_flags & TLS_FLAG_HEAP_DUMP))
    {
      buf->stack = backtrace_record(CONFIG_MM_RECORD_STACK_SKIP);
    }
  else
    {
      buf->stack = NULL;
    }
#  endif
}
#endif

/****************************************************************************
 * Name: get_delayhead
 ****************************************************************************/

static inline_function
FAR struct mm_delayhead_s *get_delayhead(FAR struct mm_heap_s *heap)
{
  return &heap->mm_delay[CPU_SETSIZE > 1 ? this_cpu() : 0];
}

/****************************************************************************
 * Name: add_delaylist
 ****************************************************************************/

static void add_delaylist(FAR struct mm_heap_s *heap, FAR void *mem,
                          mm_delaycb_t cb, bool asan_check)
{
#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
  FAR struct mm_delayhead_s *delay;
  FAR struct mm_delaynode_s *tmp = mem;
  irqstate_t flags;

  /* Delay the deallocation until a more appropriate time. */

  flags = mm_lock_irq(heap);
  delay = get_delayhead(heap);

  if (asan_check)
    {
      size_t size = mm_malloc_size(heap, mem);
#  ifdef CONFIG_MM_FILL_ALLOCATIONS
      memset(mem, MM_FREE_MAGIC, size);
#  endif
      kasan_poison(mem, size);
      UNUSED(size);
    }

  tmp->flink  = delay->head;
  tmp->cb     = cb;
  delay->head = tmp;

#  if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  delay->delaycount++;
#  endif

  mm_unlock_irq(heap, flags);
#endif
}

/****************************************************************************
 * Name: forcefree
 *
 * Description:
 *   Free memory immediately.
 *
 ****************************************************************************/

static void forcefree(FAR struct mm_heap_s *heap, FAR void *mem)
{
  size_t size;

  /* Free mempool blk first */

#ifdef CONFIG_MM_HEAP_MEMPOOL
  if (heap->mm_mpool && mempool_multiple_free(heap->mm_mpool, mem) >= 0)
    {
      return;
    }
#endif

  if (mm_lock(heap) < 0)
    {
      /* Add to the delay list(see the comment in mm_lock) */

      add_delaylist(heap, mem, NULL, false);
      return;
    }

  /* Sanity check against double-frees */

  if (tlsf_block_is_free(mem))
    {
      mm_trace_diag(DIAG_MM_FREE_FAIL, "address:%p, reason:%s",
                    mem, "double-free");
      mm_unlock(heap);
      DEBUGPANIC();
      return;
    }

  size = mm_malloc_size(heap, mem);
#ifdef CONFIG_MM_RECORD_STACK
  backtrace_remove(((FAR struct memdump_record_s *)
                    ((FAR char *)mem + size))->stack);
#endif

#if defined(CONFIG_MM_FILL_ALLOCATIONS) && CONFIG_MM_FREE_DELAYCOUNT_MAX == 0
  /* With the delay count enabled, mm_free() has already filled and
   * poisoned the block when it was queued on the delay list.
   */

  memset(mem, MM_FREE_MAGIC, size);
#endif
  kasan_poison(mem, size);

  /* Update heap statistics */

  heap->mm_curused -= size;
  sched_note_heap_free(heap, mem, size, heap->mm_curused);
  tlsf_free(heap->mm_tlsf, mem);
  mm_unlock(heap);
}

/****************************************************************************
 * Name: free_delaylist
 ****************************************************************************/

static bool free_delaylist(FAR struct mm_heap_s *heap, bool force)
{
  bool ret = false;
#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
  FAR struct mm_delayhead_s *delay;
  FAR struct mm_delaynode_s *tmp;
  irqstate_t flags;

  /* Move the delay list to local */

  flags = mm_lock_irq(heap);
  delay = get_delayhead(heap);

  tmp = delay->head;

#  if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  if (tmp == NULL || (!force &&
      delay->delaycount < CONFIG_MM_FREE_DELAYCOUNT_MAX))
    {
      mm_unlock_irq(heap, flags);
      return false;
    }

  delay->delaycount = 0;
#  endif

  delay->head = NULL;

  mm_unlock_irq(heap, flags);

  /* Test if the delayed is empty */

  ret = !!tmp;

  while (tmp)
    {
      FAR struct mm_delaynode_s *next = tmp->flink;

      if (tmp->cb)
        {
          tmp->cb(tmp);
        }

      forcefree(heap, tmp);
      tmp = next;
    }

#endif
  return ret;
}

/****************************************************************************
 * Name: mempool_memalign
 *
 * Description:
 *   This function call mm_memalign and set mm_backtrace pid to free pid
 *   avoid repeated calculation.
 ****************************************************************************/

#if defined(CONFIG_MM_HEAP_MEMPOOL) && defined(CONFIG_MM_RECORD_PID)
static FAR void *mempool_memalign(FAR void *arg, size_t alignment,
                                  size_t size)
{
  FAR struct memdump_record_s *buf;
  FAR void *ret;

  ret = mm_memalign(arg, alignment, size);
  if (ret)
    {
      buf = ret + mm_malloc_size(arg, ret);
      buf->pid = PID_MM_MEMPOOL;
    }

  return ret;
}
#else
#  define mempool_memalign ((mempool_multiple_alloc_t)mm_memalign)
#endif

#  define mempool_malloc_size ((mempool_multiple_alloc_size_t)mm_malloc_size)
#  define mempool_free ((mempool_multiple_free_t)mm_free)

/****************************************************************************
 * Name: mallinfo_handler
 ****************************************************************************/

static void mallinfo_handler(FAR void *ptr, size_t size, int used,
                             FAR void *user)
{
  FAR struct mallinfo *info = user;

  if (!used)
    {
      info->ordblks++;
      info->fordblks += size;
      if (size > info->mxordblk)
        {
          info->mxordblk = size;
        }
    }
  else
    {
      info->aordblks++;
    }
}

/****************************************************************************
 * Name: mallinfo_task_handler
 ****************************************************************************/

static void mallinfo_task_handler(FAR void *ptr, size_t size, int used,
                                  FAR void *user)
{
  FAR struct mm_mallinfo_handler_s *handler = user;
  FAR const struct malltask *task = handler->task;
  FAR struct mallinfo_task *info = handler->info;

  if (used)
    {
#ifdef CONFIG_MM_RECORD
      FAR struct memdump_record_s *buf =
        ptr + size - sizeof(struct memdump_record_s);
#else
#  define buf NULL
#endif

      if ((MM_DUMP_ASSIGN(task, buf) || MM_DUMP_ALLOC(task, buf) ||
           MM_DUMP_LEAK(task, buf)) && MM_DUMP_SEQNO(task, buf))
        {
          info->aordblks++;
          info->uordblks += size;
        }
#undef buf
    }
  else if (task->pid == PID_MM_FREE)
    {
      info->aordblks++;
      info->uordblks += size;
    }
}

/****************************************************************************
 * Name: mm_lock
 *
 * Description:
 *   Take the MM mutex. This may be called from the OS in certain conditions
 *   when it is impossible to wait on a mutex:
 *     1.The idle process performs the memory corruption check.
 *     2.The task/thread free the memory in the exiting process.
 *
 * Input Parameters:
 *   heap  - heap instance want to take mutex
 *
 * Returned Value:
 *   0 if the lock can be taken, otherwise negative errno.
 *
 ****************************************************************************/

static int mm_lock(FAR struct mm_heap_s *heap)
{
#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
  /* Check current environment */

  if (up_interrupt_context())
    {
#  ifndef CONFIG_SMP
      /* Check the mutex value, if held by someone, then return false.
       * Or, touch the heap internal data directly.
       */

      return nxmutex_is_locked(&heap->mm_lock) ? -EAGAIN : 0;
#  else
      /* Can't take mutex in SMP interrupt handler */

      return -EAGAIN;
#  endif
    }
  else
#endif

  /* _SCHED_GETTID() returns the task ID of the task at the head of the
   * ready-to-run task list.  mm_lock() may be called during context
   * switches.  There are certain situations during context switching when
   * the OS data structures are in flux and then can't be freed immediately
   * (e.g. the running thread stack).
   *
   * This is handled by _SCHED_GETTID() to return the special value
   * -ESRCH to indicate this special situation.
   */

  if (_SCHED_GETTID() < 0)
    {
      return -ESRCH;
    }
  else
    {
      int ret;

      /* Not nxmutex_lock(): it retries -ECANCELED, and the end of the
       * process must end the wait for a heap in user memory (see
       * mm_malloc()).
       */

      do
        {
          ret = nxsem_wait(&heap->mm_lock.sem);
        }
      while (ret == -EINTR);

      if (ret >= 0)
        {
          nxmutex_add_backtrace(&heap->mm_lock);
        }

      return ret;
    }
}

/****************************************************************************
 * Name: mm_unlock
 *
 * Description:
 *   Release the MM mutex when it is not longer needed.
 *
 ****************************************************************************/

static void mm_unlock(FAR struct mm_heap_s *heap)
{
#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
  if (up_interrupt_context())
    {
      return;
    }
#endif

  DEBUGVERIFY(nxmutex_unlock(&heap->mm_lock));
}

/****************************************************************************
 * Name: memdump_handler
 ****************************************************************************/

static void memdump_handler(FAR void *ptr, size_t size, int used,
                            FAR void *user)
{
  FAR struct mm_memdump_priv_s *priv = user;
  FAR struct mm_memdump_s *dump = &priv->dump;

  if (used)
    {
#ifdef CONFIG_MM_RECORD
      FAR struct memdump_record_s *buf =
        ptr + size - sizeof(struct memdump_record_s);
#else
#  define buf NULL
#endif
#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
      if (dump->pid == PID_MM_BIGGEST && MM_DUMP_SEQNO(dump, buf))
        {
          memdump_record_biggest(priv, ptr, size);
        }
      else
#endif
      if ((MM_DUMP_ASSIGN(dump, buf) || MM_DUMP_ALLOC(dump, buf) ||
           MM_DUMP_LEAK(dump, buf)) && MM_DUMP_SEQNO(dump, buf))
        {
          priv->info.aordblks++;
          priv->info.uordblks += size;
          memdump_allocnode(ptr, size);
        }
#undef buf
    }
  else if (dump->pid == PID_MM_FREE)
    {
      priv->info.aordblks++;
      priv->info.uordblks += size;
      syslog(LOG_INFO, "%12zu%*p\n", size, BACKTRACE_PTR_FMT_WIDTH, ptr);
    }
}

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
#if CONFIG_MM_REGIONS > 1
  int idx;

  idx = heap->mm_nregions;

  /* Writing past CONFIG_MM_REGIONS would have catastrophic consequences */

  DEBUGASSERT(idx < CONFIG_MM_REGIONS);
  if (idx >= CONFIG_MM_REGIONS)
    {
      return;
    }

#else
#  define idx 0
#endif

#ifdef CONFIG_MM_FILL_ALLOCATIONS
  /* Use the fill value to mark uninitialized user memory */

  memset(heapstart, MM_INIT_MAGIC, heapsize);
#endif

  /* Register to KASan for access check */

  if (!heap->mm_nokasan)
    {
      kasan_register(heapstart, &heapsize);
    }

  /* When the lock fails (see mm_malloc()), add nothing */

  if (mm_lock(heap) < 0)
    {
      return;
    }

  /* Reject a region that would wrap the region end or the total heap size. */

  if (heapsize > SIZE_MAX - (uintptr_t)heapstart ||
      heapsize > SIZE_MAX - heap->mm_heapsize)
    {
      mm_unlock(heap);
      return;
    }

  minfo("Region %d: base=%p size=%zu\n", idx + 1, heapstart, heapsize);

  /* Add the size of this region to the total size of the heap */

  heap->mm_heapsize += heapsize;

  /* Save the start and end of the heap */

  heap->mm_heapstart[idx] = heapstart;
  heap->mm_heapend[idx]   = heapstart + heapsize;

#undef idx

#if CONFIG_MM_REGIONS > 1
  heap->mm_nregions++;
#endif

  /* Add memory to the tlsf pool */

  tlsf_add_pool(heap->mm_tlsf, heapstart, heapsize);
  sched_note_heap_add(heap, heapstart, heapsize,
                      heap->mm_curused);
  mm_unlock(heap);
}

/****************************************************************************
 * Name: mm_brkaddr
 *
 * Description:
 *   Return the break address of a heap region.  Zero is returned if the
 *   memory region is not initialized.
 *
 ****************************************************************************/

FAR void *mm_brkaddr(FAR struct mm_heap_s *heap, int region)
{
#if CONFIG_MM_REGIONS > 1
  DEBUGASSERT(region >= 0 && region < heap->mm_nregions);
#else
  DEBUGASSERT(region == 0);
#endif

  return heap->mm_heapend[region];
}

/****************************************************************************
 * Name: mm_sbrk
 *
 * Description:
 *    The sbrk() function is used to change the amount of space allocated
 *    for the calling process. The change is made by resetting the process's
 *    break value and allocating the appropriate amount of space.  The amount
 *    of allocated space increases as the break value increases.
 *
 *    The sbrk() function adds 'incr' bytes to the break value and changes
 *    the allocated space accordingly. If incr is negative, the amount of
 *    allocated space is decreased by incr bytes. The current value of the
 *    program break is returned by sbrk(0).
 *
 * Input Parameters:
 *    heap - The heap to be used.
 *    incr - Specifies the number of bytes to add or to remove from the
 *      space allocated for the process.
 *    mem  - The address of the new program break.
 *
 * Returned Value:
 *    ENOMEM - The requested change would allocate more space than
 *      allowed under system limits.
 *    EAGAIN - The total amount of system memory available for allocation
 *      to this process is temporarily insufficient. This may occur even
 *      though the space requested was less than the maximum data segment
 *      size.
 *
 ****************************************************************************/

#ifdef CONFIG_BUILD_KERNEL
int mm_sbrk(FAR struct mm_heap_s *heap, intptr_t incr, FAR void **mem)
{
  uintptr_t brkaddr;
  uintptr_t allocbase;
  unsigned int pgincr;
  size_t bytesize;
  int ret;

  DEBUGASSERT(incr >= 0);
  if (incr < 0)
    {
      return -ENOSYS;
    }

  /* Other threads of the process, and the kernel, can grow the heap at the
   * same time.  Hold the break until the heap includes the new pages.  Not
   * nxmutex_lock(): see mm_lock().
   */

  do
    {
      ret = nxsem_wait(&heap->mm_brklock.sem);
    }
  while (ret == -EINTR);

  if (ret < 0)
    {
      return ret;
    }

  nxmutex_add_backtrace(&heap->mm_brklock);

  /* Get the current break address (NOTE: assumes region 0). */

  brkaddr = (uintptr_t)mm_brkaddr(heap, 0);
  if (incr > 0)
    {
      /* Convert the increment to multiples of the page size */

      pgincr = MM_NPAGES(incr);
      if (pgincr != MM_NPAGES(incr))
        {
          /* The page count does not fit in pgalloc() */

          ret = -ENOMEM;
          goto out;
        }

      /* Allocate the requested number of pages and map them to the
       * break address.
       */

      allocbase = pgalloc(brkaddr, pgincr);
      if (allocbase == 0)
        {
          ret = -EAGAIN;
          goto out;
        }

      /* Extend the heap (region 0).  mm_extend() leaves the heap as it is
       * when the caller cannot take its lock: then the break does not
       * move.
       */

      bytesize = (size_t)pgincr << MM_PGSHIFT;
      mm_extend(heap, (FAR void *)allocbase, bytesize, 0);
      if ((uintptr_t)mm_brkaddr(heap, 0) == brkaddr)
        {
          ret = -EAGAIN;
          goto out;
        }
    }

  if (mem)
    {
      *mem = (FAR void *)brkaddr;
    }

out:
  nxmutex_unlock(&heap->mm_brklock);
  return ret;
}

#endif

/****************************************************************************
 * Name: mm_calloc
 *
 * Descriptor:
 *   mm_calloc() calculates the size of the allocation and calls mm_zalloc()
 *
 ****************************************************************************/

FAR void *mm_calloc(FAR struct mm_heap_s *heap, size_t n, size_t elem_size)
{
  FAR void *mem = NULL;

  /* Verify input parameters
   *
   * elem_size or n is zero treats as valid input.
   *
   * Assure that the following multiplication cannot overflow the size_t
   * type, i.e., that:  SIZE_MAX >= n * elem_size
   *
   * Refer to SEI CERT C Coding Standard.
   */

  if (elem_size == 0 || n <= (SIZE_MAX / elem_size))
    {
      mem = mm_zalloc(heap, n * elem_size);
    }

  return mem;
}

#ifdef CONFIG_DEBUG_MM
/****************************************************************************
 * Name: mm_checkcorruption
 *
 * Description:
 *   mm_checkcorruption is used to check whether memory heap is normal.
 *
 ****************************************************************************/

void mm_checkcorruption(FAR struct mm_heap_s *heap)
{
#if CONFIG_MM_REGIONS > 1
  int region;
#else
#  define region 0
#endif

  free_delaylist(heap, true);

  /* Visit each region */

#if CONFIG_MM_REGIONS > 1
  for (region = 0; region < heap->mm_nregions; region++)
#endif
    {
      /* Retake the mutex for each region to reduce latencies */

      if (mm_lock(heap) < 0)
        {
          return;
        }

      /* Check tlsf control block in the first pass */

      if (region == 0)
        {
          tlsf_check(heap->mm_tlsf);
        }

      /* Check tlsf pool in each iteration temporarily */

      tlsf_check_pool(heap->mm_heapstart[region]);

      /* Release the mutex */

      mm_unlock(heap);
    }
#undef region
}
#endif

/****************************************************************************
 * Name: mm_extend
 *
 * Description:
 *   Extend a heap region by add a block of (virtually) contiguous memory
 *   to the end of the heap.
 *
 ****************************************************************************/

void mm_extend(FAR struct mm_heap_s *heap, FAR void *mem, size_t size,
               int region)
{
  size_t oldsize;

  /* Make sure that we were passed valid parameters */

#if CONFIG_MM_REGIONS > 1
  DEBUGASSERT(region >= 0 && region < heap->mm_nregions);
#else
  DEBUGASSERT(region == 0);
#endif
  DEBUGASSERT(mem == heap->mm_heapend[region]);

  /* Take the memory manager mutex.  When the lock fails (see mm_malloc()),
   * leave the heap as it is: the break does not move, and sbrk() fails.
   */

  if (mm_lock(heap) < 0)
    {
      return;
    }

  /* Reject an extension that would wrap the heap size or region end. */

  if (size > SIZE_MAX - heap->mm_heapsize ||
      size > SIZE_MAX - (uintptr_t)heap->mm_heapend[region])
    {
      mm_unlock(heap);
      return;
    }

  /* Extend the tlsf pool */

  oldsize = heap->mm_heapend[region] - heap->mm_heapstart[region];
  tlsf_extend_pool(heap->mm_tlsf, heap->mm_heapstart[region], oldsize, size);

  /* Save the new size */

  heap->mm_heapsize += size;
  heap->mm_heapend[region] += size;

  mm_unlock(heap);
}

/****************************************************************************
 * Name: mm_free
 *
 * Description:
 *   Returns a chunk of memory to the list of free nodes,  merging with
 *   adjacent free chunks if possible.
 *
 ****************************************************************************/

void mm_free(FAR struct mm_heap_s *heap, FAR void *mem)
{
  minfo("Freeing %p\n", mem);

  /* Protect against attempts to free a NULL reference */

  if (mem == NULL)
    {
      return;
    }

  if (mm_skip_operation(heap, mem, 0))
    {
      return;
    }

  DEBUGASSERT(mm_heapmember(heap, mem));

#ifdef CONFIG_MM_HEAP_MEMPOOL
  /* A mempool block is filled and poisoned by the mempool itself, so do
   * not queue it on the delay list where it would be filled again.
   */

  if (heap->mm_mpool && mempool_multiple_free(heap->mm_mpool, mem) >= 0)
    {
      return;
    }
#endif

#if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  if (mm_lock(heap) < 0)
    {
      /* Add to the delay list(see the comment in mm_lock), the block may
       * be the running thread stack, don't touch it.
       */

      add_delaylist(heap, mem, NULL, false);
      return;
    }

  mm_unlock(heap);
  add_delaylist(heap, mem, NULL, true);
#else
  forcefree(heap, mem);
#endif
}

/****************************************************************************
 * Name: mm_delayfreecb
 *
 * Description:
 *   Add mem to delaylist with optional callback. mem is always freed instead
 *   heap manager, the callback is for freeing the sub field only.
 *   If cb is provided, cb(mem) will be called instead.
 *
 ****************************************************************************/

void mm_delayfreecb(FAR struct mm_heap_s *heap, FAR void *mem,
                    mm_delaycb_t cb)
{
  minfo("Adding delaylist %p\n", mem);

  /* Protect against attempts to free a NULL reference */

  if (mem == NULL)
    {
      return;
    }

  if (mm_skip_operation(heap, mem, 0))
    {
      return;
    }

  DEBUGASSERT(mm_heapmember(heap, mem));
  add_delaylist(heap, mem, cb, false);
}

/****************************************************************************
 * Name: mm_heap_forbid
 *
 * Description:
 *   Set the forbid mask for a heap. Any alloc/free whose type is in the
 *   mask will invoke board_heap_forbid_hook() when attempted.
 *
 * Parameters:
 *   heap - The heap to control.
 *   mask - Bitmask of MM_FORBID_ALLOC / MM_FORBID_FREE (MM_FORBID_NONE
 *          to allow all).
 *
 * Return:
 *   The previous forbid mask.
 *
 ****************************************************************************/

#ifdef CONFIG_MM_HEAP_FORBID
int mm_heap_forbid(FAR struct mm_heap_s *heap, int mask)
{
  DEBUGASSERT(heap != NULL);

  return atomic_xchg(&heap->mm_forbid, mask);
}

int mm_heap_is_forbid(FAR struct mm_heap_s *heap)
{
  DEBUGASSERT(heap != NULL);

  return atomic_read(&heap->mm_forbid);
}
#endif

/****************************************************************************
 * Name: board_heap_forbid_hook
 *
 * Description:
 *   Weak default for the board-level forbid policy: allow the operation.
 *   A board that enforces heap sealing overrides this function and returns
 *   true to skip the forbidden operation.
 *
 * Input Parameters:
 *   heap - The heap the operation targets.
 *   mem  - The address of the allocation or deallocation.
 *   size - The size of the operation.
 *
 * Returned Value:
 *   false - allow the operation to proceed.
 *
 ****************************************************************************/

bool weak_function board_heap_forbid_hook(FAR struct mm_heap_s *heap,
                                          FAR void *mem, size_t size)
{
  UNUSED(heap);
  UNUSED(mem);
  UNUSED(size);

  return false;
}

/****************************************************************************
 * Name: mm_heapmember
 *
 * Description:
 *   Check if an address lies in the heap.
 *
 * Parameters:
 *   heap - The heap to check
 *   mem  - The address to check
 *
 * Return Value:
 *   true if the address is a member of the heap.  false if not
 *   not.  If the address is not a member of the heap, then it
 *   must be a member of the user-space heap (unchecked)
 *
 ****************************************************************************/

bool mm_heapmember(FAR struct mm_heap_s *heap, FAR void *mem)
{
#if CONFIG_MM_REGIONS > 1
  int i;

  /* A valid address from the heap for this region would have to lie
   * between the region's two guard nodes.
   */

  for (i = 0; i < heap->mm_nregions; i++)
    {
      if (mem >= heap->mm_heapstart[i] &&
          mem < heap->mm_heapend[i])
        {
          return true;
        }
    }

  /* The address does not like any any region assigned to the heap */

  return false;

#else
  /* A valid address from the heap would have to lie between the
   * two guard nodes.
   */

  if (mem >= heap->mm_heapstart[0] &&
      mem < heap->mm_heapend[0])
    {
      return true;
    }

  /* Otherwise, the address does not lie in the heap */

  return false;

#endif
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

  minfo("Heap: name=%s start=%p size=%zu\n", name, heapstart, heapsize);
  if (!config->allocheap)
    {
      /* Reserve a block space for mm_heap_s context */

      DEBUGASSERT(heapsize > sizeof(struct mm_heap_s));
      *heap = (FAR struct mm_heap_s *)heapstart;
      heapstart += sizeof(struct mm_heap_s);
      heapsize -= sizeof(struct mm_heap_s);

      memset(*heap, 0, sizeof(struct mm_heap_s));
      (*heap)->mm_curused = sizeof(struct mm_heap_s);
    }
  else
    {
      *heap = lib_memalign(MM_ALIGN, sizeof(struct mm_heap_s));
      if (*heap == NULL)
        {
          return;
        }

      memset(*heap, 0, sizeof(struct mm_heap_s));
    }

  (*heap)->mm_nokasan = config->nokasan;
  (*heap)->mm_allocheap = config->allocheap;

#ifdef CONFIG_MM_TASK_HEAP
  (*heap)->mm_refs = 1;
#endif

  /* Allocate and create TLSF context */

  DEBUGASSERT(heapsize > tlsf_size());
  (*heap)->mm_tlsf = tlsf_create(heapstart);
  heapstart += tlsf_size();
  heapsize -= tlsf_size();

  /* Initialize the malloc mutex (to support one-at-
   * a-time access to private data sets).
   */

  nxmutex_init(&(*heap)->mm_lock);
#ifdef CONFIG_BUILD_KERNEL
  nxmutex_init(&(*heap)->mm_brklock);
#endif

  /* Add the initial region of memory to the heap */

  mm_addregion(*heap, heapstart, heapsize);

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMINFO)
#if !defined(CONFIG_BUILD_KERNEL) || defined(__KERNEL__)
  (*heap)->mm_procfs = procfs_register_meminfo(name, *heap, NULL, NULL);
#endif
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
 * Name: mm_mallinfo
 *
 * Description:
 *   mallinfo returns a copy of updated current heap information.
 *
 ****************************************************************************/

struct mallinfo mm_mallinfo(FAR struct mm_heap_s *heap)
{
  struct mallinfo info;
#ifdef CONFIG_MM_HEAP_MEMPOOL
  struct mallinfo poolinfo;
#endif
#if CONFIG_MM_REGIONS > 1
  int region;
#else
#  define region 0
#endif

  memset(&info, 0, sizeof(struct mallinfo));

  free_delaylist(heap, true);

  /* Visit each region */

#if CONFIG_MM_REGIONS > 1
  for (region = 0; region < heap->mm_nregions; region++)
#endif
    {
      /* Retake the mutex for each region to reduce latencies */

      /* A lock that fails (see mm_malloc()) leaves the region out */

      if (mm_lock(heap) >= 0)
        {
          tlsf_walk_pool(heap->mm_heapstart[region],
                         mallinfo_handler, &info);
          mm_unlock(heap);
        }
    }
#undef region

  info.arena    = heap->mm_heapsize;
  info.uordblks = info.arena - info.fordblks;
  info.usmblks  = heap->mm_maxused;

#ifdef CONFIG_MM_HEAP_MEMPOOL
  poolinfo = mempool_multiple_mallinfo(heap->mm_mpool);

  info.uordblks -= poolinfo.fordblks;
  info.fordblks += poolinfo.fordblks;
#endif

  return info;
}

struct mallinfo_task mm_mallinfo_task(FAR struct mm_heap_s *heap,
                                      FAR const struct malltask *task)
{
  struct mm_mallinfo_handler_s handle;
  struct mallinfo_task info =
    {
      0, 0
    };

#if CONFIG_MM_REGIONS > 1
  int region;
#else
#  define region 0
#endif

  free_delaylist(heap, true);

#ifdef CONFIG_MM_HEAP_MEMPOOL
  info = mempool_multiple_info_task(heap->mm_mpool, task);
#endif

  handle.task = task;
  handle.info = &info;
#if CONFIG_MM_REGIONS > 1
  for (region = 0; region < heap->mm_nregions; region++)
#endif
    {
      /* Retake the mutex for each region to reduce latencies */

      /* A lock that fails (see mm_malloc()) leaves the region out */

      if (mm_lock(heap) >= 0)
        {
          tlsf_walk_pool(heap->mm_heapstart[region],
                         mallinfo_task_handler, &handle);
          mm_unlock(heap);
        }
    }
#undef region

  return info;
}

/****************************************************************************
 * Name: mm_memdump
 *
 * Description:
 *   mm_memdump returns a memory info about specified pid of task/thread.
 *   if pid equals -1, this function will dump all allocated node and output
 *   backtrace for every allocated node for this heap, if pid equals -2, this
 *   function will dump all free node for this heap, and if pid is greater
 *   than or equal to 0, will dump pid allocated node and output backtrace.
 ****************************************************************************/

void mm_memdump(FAR struct mm_heap_s *heap,
                FAR const struct mm_memdump_s *dump)
{
#if CONFIG_MM_REGIONS > 1
  int region;
#else
#  define region 0
#endif
  struct mm_memdump_priv_s priv;
  pid_t pid = dump->pid;

  memset(&priv, 0, sizeof(struct mm_memdump_priv_s));

#ifdef CONFIG_MM_RECORD_SEQNO
  if (dump->seqmin == 0 && dump->seqmax == 0)
    {
      priv.dump.seqmin = 0;
      priv.dump.seqmax = ULONG_MAX;
    }
  else
    {
      priv.dump.seqmin = dump->seqmin;
      priv.dump.seqmax = dump->seqmax;
    }
#endif

  free_delaylist(heap, true);

  if (pid == PID_MM_MEMPOOL)
    {
      syslog(LOG_INFO, "Memdump mempool\n");
    }
  else if (pid == PID_MM_LEAK)
    {
      syslog(LOG_INFO, "Memdump leak\n");
      memdump_info_pool(&priv, heap);
    }
  else if (pid == PID_MM_ALLOC || pid >= 0)
    {
      FAR struct tcb_s *tcb = NULL;
      FAR const char   *name;

      if (pid == PID_MM_ALLOC)
        {
          name = "ALL";
        }
      else
        {
          name = "Unknown";
#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
          tcb  = nxsched_get_tcb(pid);
#endif
        }

      if (tcb == NULL)
        {
          syslog(LOG_INFO, "Memdump task %s\n", name);
        }
      else
        {
          name = get_task_name(tcb);
          syslog(LOG_INFO, "Memdump task stack_alloc_ptr: %p,"
                           " adj_stack_size: %zu, name: %s\n",
                           tcb->stack_alloc_ptr, tcb->adj_stack_size, name);
        }

      memdump_info_pool(&priv, heap);
    }
  else if (pid == PID_MM_FREE)
    {
      syslog(LOG_INFO, "Dump all free memory node info\n");
      memdump_info_pool(&priv, heap);
    }
#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
  else if (pid == PID_MM_BIGGEST)
    {
      syslog(LOG_INFO, "Memdump biggest allocated top %d\n",
                       CONFIG_MM_HEAP_BIGGEST_COUNT);
    }
#endif

  syslog(LOG_INFO, MEMDUMP_PID_HEADER "%12s" MEMDUMP_SEQNO_HEADER
         "%*s " MEMDUMP_STACK_HEADER "\n",
         MEMDUMP_PID_ARG("PID")
         "Size",
         MEMDUMP_SEQNO_ARG("Sequence")
         BACKTRACE_PTR_FMT_WIDTH, "Address"
         MEMDUMP_STACK_ARG("Backtrace"));

  memdump_dump_pool(&priv, heap);

#if CONFIG_MM_REGIONS > 1
  for (region = 0; region < heap->mm_nregions; region++)
#endif
    {
      /* A lock that fails (see mm_malloc()) leaves the region out */

      if (mm_lock(heap) >= 0)
        {
          tlsf_walk_pool(heap->mm_heapstart[region],
                         memdump_handler, &priv);
          mm_unlock(heap);
        }
    }
#undef region

#if CONFIG_MM_HEAP_BIGGEST_COUNT > 0
  if (pid == PID_MM_BIGGEST)
    {
      memdump_dump_biggestnodes(&priv);
    }
#endif

  syslog(LOG_INFO, "%12s%12s\n", "Total Blks", "Total Size");
  syslog(LOG_INFO, "%12zu%12zu\n", priv.info.aordblks, priv.info.uordblks);
}

/****************************************************************************
 * Name: mm_malloc_size
 ****************************************************************************/

size_t mm_malloc_size(FAR struct mm_heap_s *heap, FAR void *mem)
{
  /* Protect against attempts to query a NULL reference */

  if (mem == NULL)
    {
      return 0;
    }

#ifdef CONFIG_MM_HEAP_MEMPOOL
  if (heap->mm_mpool)
    {
      ssize_t size = mempool_multiple_alloc_size(heap->mm_mpool, mem);

      if (size >= 0)
        {
          return size;
        }
    }
#endif

#ifdef CONFIG_MM_RECORD
  return tlsf_block_size(mem) - sizeof(struct memdump_record_s);
#else
  return tlsf_block_size(mem);
#endif
}

/****************************************************************************
 * Name: mm_malloc
 *
 * Description:
 *  Find the smallest chunk that satisfies the request. Take the memory from
 *  that chunk, save the remaining, smaller chunk (if any).
 *
 *  8-byte alignment of the allocated data is assured.
 *
 ****************************************************************************/

FAR void *mm_malloc(FAR struct mm_heap_s *heap, size_t size)
{
  size_t nodesize;
  FAR void *ret;

  if (mm_skip_operation(heap, NULL, size))
    {
      return NULL;
    }

  /* In case of zero-length allocations allocate the minimum size object */

  if (size < 1)
    {
      size = 1;
    }

#ifdef CONFIG_MM_RECORD
  /* The record header is allocated on top of the user size; reject a size
   * whose addition would wrap.
   */

  if (size > SIZE_MAX - sizeof(struct memdump_record_s))
    {
      return NULL;
    }
#endif

#ifdef CONFIG_MM_HEAP_MEMPOOL
  if (heap->mm_mpool)
    {
      ret = mempool_multiple_alloc(heap->mm_mpool, size);
      if (ret != NULL)
        {
          return ret;
        }
    }
#endif

  /* Free the delay list first */

  free_delaylist(heap, false);

  /* Allocate from the tlsf pool.  The wait for the lock of a heap in user
   * memory ends with ECANCELED when the end of the process cancels the
   * caller: then there is no memory.
   */

  if (mm_lock(heap) < 0)
    {
      return NULL;
    }

#ifdef CONFIG_MM_RECORD
  ret = tlsf_malloc(heap->mm_tlsf, size +
                    sizeof(struct memdump_record_s));
#else
  ret = tlsf_malloc(heap->mm_tlsf, size);
#endif

  nodesize = mm_malloc_size(heap, ret);
  heap->mm_curused += nodesize;
  if (heap->mm_curused > heap->mm_maxused)
    {
      heap->mm_maxused = heap->mm_curused;
    }

  if (ret)
    {
      sched_note_heap_alloc(heap, ret, nodesize,
                            heap->mm_curused);
    }

  mm_unlock(heap);

  if (ret)
    {
#ifdef CONFIG_MM_RECORD
      FAR struct memdump_record_s *buf = ret + nodesize;

      memdump_backtrace(heap, buf);
#endif

      ret = kasan_unpoison(ret, nodesize);

#ifdef CONFIG_MM_FILL_ALLOCATIONS
      memset(ret, MM_ALLOC_MAGIC, nodesize);
#endif
    }

#if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  /* Try again after free delay list */

  else if (free_delaylist(heap, true))
    {
      return mm_malloc(heap, size);
    }
#endif

  else if (MM_INTERNAL_HEAP(heap))
    {
      mm_trace_diag(DIAG_MM_ALLOC_FAIL, "Size:%zu", size);
    }

  return ret;
}

/****************************************************************************
 * Name: mm_memalign
 *
 * Description:
 *   memalign requests more than enough space from malloc, finds a region
 *   within that chunk that meets the alignment request and then frees any
 *   leading or trailing space.
 *
 *   The alignment argument must be a power of two.  8-byte alignment is
 *   guaranteed by normal malloc calls.
 *
 ****************************************************************************/

FAR void *mm_memalign(FAR struct mm_heap_s *heap, size_t alignment,
                      size_t size)
{
  size_t nodesize;
  FAR void *ret;

  if (mm_skip_operation(heap, NULL, size))
    {
      return NULL;
    }

  /* Like mm_malloc() and mm_realloc(), allocate the minimum object for a
   * zero-length request instead of failing.
   */

  if (size < 1)
    {
      size = 1;
    }

  /* Treat zero as a request for the natural malloc alignment.  Some
   * internal callers pass zero when no extra alignment is required.
   */

  if (alignment == 0)
    {
      alignment = MM_ALIGN;
    }

  /* Make sure that alignment is less than half max size_t and that it is
   * a power of two, so the alignment arithmetic cannot wrap or misalign
   * the result.
   */

  if (alignment >= (SIZE_MAX / 2) ||
      (alignment & (alignment - 1u)) != 0u)
    {
      return NULL;
    }

#ifdef CONFIG_MM_RECORD
  /* The record header is allocated on top of the user size; reject a size
   * whose addition would wrap.
   */

  if (size > SIZE_MAX - sizeof(struct memdump_record_s))
    {
      return NULL;
    }
#endif

#ifdef CONFIG_MM_HEAP_MEMPOOL
  if (heap->mm_mpool)
    {
      ret = mempool_multiple_memalign(heap->mm_mpool, alignment, size);
      if (ret != NULL)
        {
          return ret;
        }
    }
#endif

  /* Free the delay list first */

  free_delaylist(heap, false);

  /* Allocate from the tlsf pool.  The wait for the lock of a heap in user
   * memory ends with ECANCELED when the end of the process cancels the
   * caller: then there is no memory.
   */

  if (mm_lock(heap) < 0)
    {
      return NULL;
    }

#ifdef CONFIG_MM_RECORD
  ret = tlsf_memalign(heap->mm_tlsf, alignment, size +
                      sizeof(struct memdump_record_s));
#else
  ret = tlsf_memalign(heap->mm_tlsf, alignment, size);
#endif

  nodesize = mm_malloc_size(heap, ret);
  heap->mm_curused += nodesize;
  if (heap->mm_curused > heap->mm_maxused)
    {
      heap->mm_maxused = heap->mm_curused;
    }

  if (ret)
    {
      sched_note_heap_alloc(heap, ret, nodesize,
                            heap->mm_curused);
    }

  mm_unlock(heap);

  if (ret)
    {
#ifdef CONFIG_MM_RECORD
      FAR struct memdump_record_s *buf = ret + nodesize;

      memdump_backtrace(heap, buf);
#endif
      ret = kasan_unpoison(ret, nodesize);
    }

#if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  /* Try again after free delay list */

  else if (free_delaylist(heap, true))
    {
      return mm_memalign(heap, alignment, size);
    }
#endif

  return ret;
}

/****************************************************************************
 * Name: mm_realloc
 *
 * Description:
 *   If the reallocation is for less space, then:
 *
 *     (1) the current allocation is reduced in size
 *     (2) the remainder at the end of the allocation is returned to the
 *         free list.
 *
 *  If the request is for more space and the current allocation can be
 *  extended, it will be extended by:
 *
 *     (1) Taking the additional space from the following free chunk, or
 *     (2) Taking the additional space from the preceding free chunk.
 *     (3) Or both
 *
 *  If the request is for more space but the current chunk cannot be
 *  extended, then malloc a new buffer, copy the data into the new buffer,
 *  and free the old buffer.
 *
 ****************************************************************************/

FAR void *mm_realloc(FAR struct mm_heap_s *heap, FAR void *oldmem,
                     size_t size)
{
  FAR void *newmem;
#ifndef CONFIG_MM_KASAN
  size_t oldsize;
  size_t newsize;
#  ifdef CONFIG_MM_RECORD_STACK
  FAR void *oldstack;
#  endif
#endif

  if (mm_skip_operation(heap, oldmem, size))
    {
      return NULL;
    }

  /* If oldmem is NULL, then realloc is equivalent to malloc */

  if (oldmem == NULL)
    {
      return mm_malloc(heap, size);
    }

  /* If size is zero, reallocate to the minim size object, so
   * the memory pointed by oldmem is freed
   */

  if (size < 1)
    {
      size = 1;
    }

#ifdef CONFIG_MM_RECORD
  /* The record header is allocated on top of the user size; reject a size
   * whose addition would wrap.
   */

  if (size > SIZE_MAX - sizeof(struct memdump_record_s))
    {
      return NULL;
    }
#endif

#ifdef CONFIG_MM_HEAP_MEMPOOL
  if (heap->mm_mpool)
    {
      bool from_mpool;

      from_mpool = mempool_multiple_alloc_size(heap->mm_mpool, oldmem) >= 0;

      newmem = mempool_multiple_realloc(heap->mm_mpool, oldmem, size);
      if (newmem != NULL)
        {
          return newmem;
        }
      else if (size <= heap->mm_threshold || from_mpool)
        {
          newmem = mm_malloc(heap, size);
          if (newmem != 0)
            {
              memcpy(newmem, oldmem,
                     MIN(size, mm_malloc_size(heap, oldmem)));
              mm_free(heap, oldmem);
              return newmem;
            }

          if (from_mpool)
            {
              /* Do not send a mempool pointer to tlsf_realloc(). */

              return NULL;
            }
        }
    }
#endif

#ifdef CONFIG_MM_KASAN
  newmem = mm_malloc(heap, size);
  if (newmem)
    {
      if (size > mm_malloc_size(heap, oldmem))
        {
          size = mm_malloc_size(heap, oldmem);
        }

      memcpy(newmem, oldmem, size);
      mm_free(heap, oldmem);
    }
#else
  /* Free the delay list first */

  free_delaylist(heap, false);

  /* Allocate from the tlsf pool.  When the lock fails (see mm_malloc()),
   * the old memory stays as it is.
   */

  if (mm_lock(heap) < 0)
    {
      return NULL;
    }

  oldsize = mm_malloc_size(heap, oldmem);
#ifdef CONFIG_MM_RECORD_STACK
  oldstack = ((FAR struct memdump_record_s *)
              ((FAR char *)oldmem + oldsize))->stack;
#endif

  heap->mm_curused -= oldsize;
#ifdef CONFIG_MM_RECORD
  newmem = tlsf_realloc(heap->mm_tlsf, oldmem, size +
                        sizeof(struct memdump_record_s));
#else
  newmem = tlsf_realloc(heap->mm_tlsf, oldmem, size);
#endif

  newsize = mm_malloc_size(heap, newmem);
  heap->mm_curused += newmem ? newsize : oldsize;
  if (heap->mm_curused > heap->mm_maxused)
    {
      heap->mm_maxused = heap->mm_curused;
    }

  if (newmem)
    {
      sched_note_heap_free(heap, oldmem, oldsize,
                           heap->mm_curused - newsize);
      sched_note_heap_alloc(heap, newmem, newsize,
                            heap->mm_curused);
    }

  mm_unlock(heap);

  if (newmem)
    {
#ifdef CONFIG_MM_RECORD
      FAR struct memdump_record_s *buf = newmem + newsize;

#  ifdef CONFIG_MM_RECORD_STACK
      backtrace_remove(oldstack);
#  endif
      memdump_backtrace(heap, buf);
#endif
    }

#if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  /* Try again after free delay list */

  else if (free_delaylist(heap, true))
    {
      return mm_realloc(heap, oldmem, size);
    }
#endif

#endif
  return newmem;
}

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

  free_delaylist(heap, true);

  for (i = 0; i < CONFIG_MM_REGIONS; i++)
    {
      if (!heap->mm_nokasan)
        {
          kasan_unregister(heap->mm_heapstart[i],
                           (uintptr_t)heap->mm_heapend[i] -
                           (uintptr_t)heap->mm_heapstart[i]);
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
  nxmutex_destroy(&heap->mm_lock);
#ifdef CONFIG_BUILD_KERNEL
  nxmutex_destroy(&heap->mm_brklock);
#endif
  tlsf_destroy(&heap->mm_tlsf);

  if (heap->mm_allocheap)
    {
      lib_free(heap);
    }
}

/****************************************************************************
 * Name: mm_zalloc
 *
 * Description:
 *   mm_zalloc calls mm_malloc, then zeroes out the allocated chunk.
 *
 ****************************************************************************/

FAR void *mm_zalloc(FAR struct mm_heap_s *heap, size_t size)
{
  FAR void *alloc = mm_malloc(heap, size);

  if (alloc)
    {
      memset(alloc, 0, size);
    }

  return alloc;
}

/****************************************************************************
 * Name: mm_heapfree
 *
 * Description:
 *   Return the total free size (in bytes) in the heap
 *
 ****************************************************************************/

size_t mm_heapfree(FAR struct mm_heap_s *heap)
{
  free_delaylist(heap, true);
  return heap->mm_heapsize - heap->mm_curused;
}

/****************************************************************************
 * Name: mm_heapfree_largest
 *
 * Description:
 *   Return the largest size that can be allocated from the heap in a single
 *   mm_malloc call.
 *
 ****************************************************************************/

size_t mm_heapfree_largest(FAR struct mm_heap_s *heap)
{
  size_t max_free;

  free_delaylist(heap, true);

  DEBUGVERIFY(mm_lock(heap));
  max_free = tlsf_largest_free_block(heap->mm_tlsf);
  mm_unlock(heap);

  return max_free;
}

#if defined(CONFIG_ARCH_HAVE_FORK) && !defined(CONFIG_MM_UMM_CUSTOMIZE_MANAGER)
/****************************************************************************
 * Name: mm_fork_prepare, mm_fork_parent and mm_fork_child
 *
 * Description:
 *   fork() copies the heap of the parent.  Another thread of the parent can
 *   change the heap at that time: then the child gets a heap that is half
 *   changed, and a lock whose holder is not in the child.  fork() takes the
 *   lock before the copy (mm_fork_prepare()), releases it after the copy
 *   (mm_fork_parent()), and makes the copy of the lock in the child free
 *   (mm_fork_child(), with the address environment of the child selected).
 *
 *   mm_fork_prepare() does not wait.  The caller tries again, or copies the
 *   heap without the lock when a wait would not end.
 *
 * Input Parameters:
 *   heap   - The heap
 *   holder - mm_fork_prepare(): the holder of the lock when the caller
 *            does not get it (-1: no holder any more)
 *
 * Returned Value:
 *   mm_fork_prepare(): true if the caller holds the lock now.
 *
 ****************************************************************************/

bool mm_fork_prepare(FAR struct mm_heap_s *heap, FAR pid_t *holder)
{
  if (nxmutex_trylock(&heap->mm_lock) >= 0)
    {
      return true;
    }

  *holder = nxmutex_get_holder(&heap->mm_lock);
  return false;
}

void mm_fork_parent(FAR struct mm_heap_s *heap)
{
  mm_unlock(heap);
}

void mm_fork_child(FAR struct mm_heap_s *heap)
{
  nxmutex_init(&heap->mm_lock);
}
#endif
