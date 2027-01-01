/****************************************************************************
 * arch/sim/src/sim/sim_ummheap.c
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

#include <assert.h>
#include <nuttx/debug.h>
#include <execinfo.h>
#include <malloc.h>
#include <string.h>
#include <stdbool.h>

#include <nuttx/arch.h>
#include <nuttx/atomic.h>
#include <nuttx/board.h>
#include <nuttx/fs/procfs.h>
#include <nuttx/list.h>
#include <nuttx/mm/mm.h>
#include <nuttx/nuttx.h>
#include <nuttx/sched_note.h>
#include <nuttx/spinlock.h>
#include <nuttx/trace.h>
#include <unistd.h>

#include "sched/sched.h"
#include "sim_internal.h"

#ifdef CONFIG_MM_UMM_CUSTOMIZE_MANAGER

/* Keep the NuttX allocator symbols hidden so host code in sim_hostmemory.c
 * resolves free/realloc/malloc_size to the host C library on macOS, where
 * the Linux objcopy rename step is not used.
 */

#pragma GCC visibility push(hidden)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_MM_RECORD_PID
#  define MM_RECORD_PID(node, tid) ((node)->pid = (tid))
#else
#  define MM_RECORD_PID(node, tid)
#endif

#ifdef CONFIG_MM_RECORD
#  define MM_RECORD(heap, ptr) \
     do \
       { \
         struct mm_allocnode_s *tmp = (struct mm_allocnode_s *)(ptr); \
         pid_t tid = gettid(); \
         UNUSED(tid); \
         MM_INCSEQNO(tmp); \
         MM_RECORD_PID(tmp, tid); \
       } \
     while (0)
#else
#  define MM_RECORD(heap, ptr)
#endif

#define MM_ALLOCNODE_SIZE    sizeof(struct mm_allocnode_s)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This describes an allocated chunk */

struct mm_allocnode_s
{
  struct list_node node;            /* Supports a doubly linked list */
  size_t size;                      /* Size of this chunk */
  size_t padding;                   /* Padding size for alignment */
  void *allocmem;                   /* Start address of this chunk */
#ifdef CONFIG_MM_RECORD_PID
  pid_t pid;                        /* The pid for caller */
#endif
#ifdef CONFIG_MM_RECORD_SEQNO
  unsigned long seqno;              /* The sequence of memory malloc */
#endif
#ifdef CONFIG_MM_RECORD_STACK
  void *stack;                      /* The backtrace buffer for caller */
#endif
};

struct mm_delaynode_s
{
  struct mm_delaynode_s *flink;
  mm_delaycb_t cb;  /* Optional callback, NULL just free */
};

struct mm_delayhead_s
{
  struct mm_delaynode_s *head;

#if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  size_t delaycount;
#endif
};

typedef struct mm_delayhead_s mm_delaylist_t[CPU_SETSIZE];

struct mm_heap_s
{
  spinlock_t lock;

  struct list_node alloclist;

  mm_delaylist_t delay;

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMINFO)
  struct procfs_meminfo_entry_s *procfs;
#endif

#ifdef CONFIG_MM_HEAP_FORBID
  atomic_t forbid;
#endif

  atomic_t aordblks;
  atomic_t uordblks;
  atomic_t usmblks;
};

/* Independent implementation of sim umm list,
 * xor the address,
 * so that the memory address will not be recorded in the global variable,
 * otherwise Lasan cannot detect the leak
 * */

#define xor_addr(addr) \
  ((struct list_node *)((uintptr_t)(addr) ^ ~0ul))

#undef list_initialize
#define list_initialize(list)                         \
  do                                                  \
    {                                                 \
      struct list_node *__list = (list);              \
      __list->prev = __list->next = xor_addr(__list); \
    }                                                 \
  while(0)

#undef list_add_tail
#define list_add_tail(list, item)                      \
  do                                                   \
    {                                                  \
      struct list_node *__list = (list);               \
      struct list_node *__item = (item);               \
      __item->prev       = __list->prev;               \
      __item->next       = xor_addr(__list);           \
      xor_addr(__list->prev)->next = xor_addr(__item); \
      __list->prev       = xor_addr(__item);           \
    }                                                  \
  while (0)

#undef list_delete
#define list_delete(item)                          \
  do                                               \
    {                                              \
      struct list_node *__item = (item);           \
      xor_addr(__item->next)->prev = __item->prev; \
      xor_addr(__item->prev)->next = __item->next; \
      __item->prev = __item->next = NULL;          \
    }                                              \
  while (0)

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct mm_heap_s g_sim_heap;

/****************************************************************************
 * Public Data
 ****************************************************************************/

struct mm_heap_s *g_mmheap = &g_sim_heap;

#ifdef CONFIG_MM_RECORD_SEQNO
unsigned long g_mm_seqno;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void update_stats(struct mm_heap_s *heap, void *mem, size_t size,
                         bool alloc)
{
  struct mm_allocnode_s *node;
  irqstate_t flags;
  int uordblks;
  int usmblks;

  node = (struct mm_allocnode_s *)((uintptr_t)mem - MM_ALLOCNODE_SIZE);
  flags = spin_lock_irqsave(&heap->lock);

  if (alloc)
    {
      list_add_tail(&heap->alloclist, &node->node);
      spin_unlock_irqrestore(&heap->lock, flags);

      atomic_add(&heap->aordblks, 1);
      atomic_add(&heap->uordblks, size);
      usmblks = atomic_read(&heap->usmblks);
      do
        {
          uordblks = atomic_read(&heap->uordblks);
          if (uordblks <= usmblks)
            {
              break;
            }
        }
      while (!atomic_try_cmpxchg(&heap->usmblks, &usmblks, uordblks));

      if (uordblks > SIM_HEAP_SIZE)
        {
          merr("WARNING: Heap usage %d exceeds limit %d\n",
                uordblks, SIM_HEAP_SIZE);

          DEBUGPANIC();
        }
    }
  else
    {
      list_delete(&node->node);
      spin_unlock_irqrestore(&heap->lock, flags);

      atomic_sub(&heap->aordblks, 1);
      atomic_sub(&heap->uordblks, size);
    }
}

static void *init_allocnode(struct mm_heap_s *heap, void *alloc_mem,
                            size_t aligned_size, size_t padding_size)
{
  uintptr_t node_addr;
  struct mm_allocnode_s *node;
  void *mem;

  node_addr = (uintptr_t)alloc_mem + padding_size;
  node = (struct mm_allocnode_s *)node_addr;
  mem = (void *)(node_addr + MM_ALLOCNODE_SIZE);

  node->size = aligned_size;
  node->padding = padding_size;
  node->allocmem = alloc_mem;

  MM_RECORD(heap, node);
  update_stats(heap, mem, aligned_size, true);

  return mem;
}

static inline_function
struct mm_delayhead_s *get_delayhead(struct mm_heap_s *heap)
{
  return &heap->delay[CPU_SETSIZE > 1 ? this_cpu() : 0];
}

static void add_delaylist(struct mm_heap_s *heap, void *mem, mm_delaycb_t cb)
{
  struct mm_delayhead_s *delay = get_delayhead(heap);
  struct mm_delaynode_s *tmp = mem;
  irqstate_t flags;

  /* Delay the deallocation until a more appropriate time. */

  flags = spin_lock_irqsave(&heap->lock);

  tmp->flink  = delay->head;
  tmp->cb     = cb;
  delay->head = tmp;

#if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  delay->delaycount++;
#endif

  spin_unlock_irqrestore(&heap->lock, flags);
}

/****************************************************************************
 * Name: forcefree
 *
 * Description:
 *   Delay free memory if `delay` is true, otherwise free it immediately.
 *
 ****************************************************************************/

static void forcefree(struct mm_heap_s *heap, void *mem)
{
  struct mm_allocnode_s *node;

  if (up_interrupt_context() || this_task() == NULL ||
      this_task()->task_state != TSTATE_TASK_RUNNING)
    {
      /* In ISR, or the current TCB is not running (during context
       * switching): the block may be the running thread stack,
       * add it to the delay list.
       */

      add_delaylist(heap, mem, NULL);
      return;
    }

  node = (struct mm_allocnode_s *)((uintptr_t)mem - MM_ALLOCNODE_SIZE);
#ifdef CONFIG_MM_FILL_ALLOCATIONS
  memset(mem, MM_FREE_MAGIC,
         node->size - MM_ALLOCNODE_SIZE - node->padding);
#endif
  update_stats(heap, mem, node->size, false);
  sched_note_heap_free(heap, mem, node->size, 0);
  host_free(node->allocmem);
}

static bool free_delaylist(struct mm_heap_s *heap, bool force)
{
  struct mm_delayhead_s *delay = get_delayhead(heap);
  struct mm_delaynode_s *tmp;
  irqstate_t flags;
  bool ret = false;

  /* Move the delay list to local */

  flags = spin_lock_irqsave(&heap->lock);

  tmp = delay->head;

#if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  if (tmp == NULL || (!force &&
       delay->delaycount < CONFIG_MM_FREE_DELAYCOUNT_MAX))
    {
      spin_unlock_irqrestore(&heap->lock, flags);
      return false;
    }

  delay->delaycount = 0;
#endif
  delay->head = NULL;

  spin_unlock_irqrestore(&heap->lock, flags);

  /* Test if the delayed is empty */

  ret = !!tmp;

  while (tmp)
    {
      struct mm_delaynode_s *next = tmp->flink;

      if (tmp->cb)
        {
          tmp->cb(tmp);
        }

      forcefree(heap, tmp);
      tmp = next;
    }

  return ret;
}

#ifndef CONFIG_MM_HEAP_FORBID
#  define mm_skip_operation(heap, mem, size) false
#else
static inline_function bool mm_skip_operation(FAR struct mm_heap_s *heap,
                                              FAR void *mem, size_t size)
{
  int mask = atomic_read(&heap->forbid);
  int type;

  if (mask == MM_FORBID_NONE)
    {
      return false;
    }

  type = MM_FORBID_TYPE(mem, size);

  if ((mask & type) == 0)
    {
      return false;
    }

  return board_heap_forbid_hook(heap, mem, size);
}
#endif

static void *reallocate(FAR struct mm_heap_s *heap, void *oldmem,
                        size_t alignment, size_t size)
{
  size_t aligned_size;
  size_t padding_size;
  void *new_alloc_addr;
  struct mm_allocnode_s *old_node;
  size_t old_size;
  size_t old_user_size;
  void *old_alloc_addr;
  void *mem = oldmem;

  free_delaylist(heap, false);

  /* NEW ALLOCATION (MALLOC/MEMALIGN) */

  if (oldmem == NULL)
    {
      size = size ? size : 1;
      if (alignment > MM_ALIGN)  /* CUSTOM ALIGNMENT HANDLING (MEMALIGN) */
        {
          if ((alignment & (alignment - 1)) != 0 || alignment > SIZE_MAX / 2)
            {
              return NULL;
            }

          padding_size = (MM_ALLOCNODE_SIZE < alignment)
                       ? (alignment - MM_ALLOCNODE_SIZE)
                       : (-MM_ALLOCNODE_SIZE) & (alignment - 1);

          if (padding_size > SIZE_MAX - MM_ALLOCNODE_SIZE - size)
            {
              return NULL;
            }

          aligned_size = padding_size + MM_ALLOCNODE_SIZE + size;
          new_alloc_addr = host_memalign(alignment, aligned_size);
        }
      else  /* DEFAULT ALIGNMENT HANDLING (MALLOC) */
        {
          padding_size = ALIGN_UP_MASK(MM_ALLOCNODE_SIZE, MM_ALIGN - 1)
                         - MM_ALLOCNODE_SIZE;
          aligned_size = padding_size + MM_ALLOCNODE_SIZE + size;
          new_alloc_addr = host_realloc(NULL, aligned_size);
        }

      if (new_alloc_addr == NULL)
        {
          mm_trace_event(LOG_EMERG, DIAG_MM_ALLOC_FAIL, "Size:%zu", size);
          return NULL;
        }

      mem = init_allocnode(heap, new_alloc_addr, aligned_size,
                           padding_size);
#ifdef CONFIG_MM_FILL_ALLOCATIONS
      memset(mem, MM_ALLOC_MAGIC,
             aligned_size - MM_ALLOCNODE_SIZE - padding_size);
#endif
      sched_note_heap_alloc(heap, mem, aligned_size, 0);
      return mem;
    }

  /* DEALLOCATION (FREE) */

  if (size == 0)
    {
      free(oldmem);
      return NULL;
    }

  /* REALLOCATION (REALLOC) */

  old_node = (struct mm_allocnode_s *)
             ((uintptr_t)oldmem - MM_ALLOCNODE_SIZE);
  old_alloc_addr = old_node->allocmem;
  old_size = old_node->size;
  old_user_size = old_size - MM_ALLOCNODE_SIZE - old_node->padding;
  UNUSED(old_user_size);

  update_stats(heap, oldmem, old_size, false);

  padding_size = ALIGN_UP_MASK(MM_ALLOCNODE_SIZE, MM_ALIGN - 1)
                 - MM_ALLOCNODE_SIZE;
  aligned_size = padding_size + MM_ALLOCNODE_SIZE + size;

  new_alloc_addr = host_realloc(old_alloc_addr, aligned_size);
  if (new_alloc_addr == NULL)
    {
      mm_trace_event(LOG_EMERG, DIAG_MM_ALLOC_FAIL, "Size:%zu", size);
      update_stats(heap, oldmem, old_size, true);
      return NULL;
    }

  if (new_alloc_addr == old_alloc_addr)
    {
      old_node->size = aligned_size;
      old_node->padding = padding_size;
      MM_RECORD(heap, old_node);
      update_stats(heap, oldmem, aligned_size, true);
#ifdef CONFIG_MM_FILL_ALLOCATIONS
      if (aligned_size > old_size)
        {
          memset(oldmem + old_user_size, MM_ALLOC_MAGIC,
                 aligned_size - old_size);
        }
#endif

      sched_note_heap_alloc(heap, oldmem, aligned_size, 0);
      return oldmem;
    }

  sched_note_heap_free(heap, oldmem, old_size, 0);
  mem = init_allocnode(heap, new_alloc_addr, aligned_size, padding_size);
#ifdef CONFIG_MM_FILL_ALLOCATIONS
  if (aligned_size > old_size)
    {
      memset(mem + old_user_size, MM_ALLOC_MAGIC,
             aligned_size - old_size);
    }
#endif

  sched_note_heap_alloc(heap, mem, aligned_size, 0);
  return mem;
}

/****************************************************************************
 * Name: mallinfo_callback
 *
 * Description:
 *   mallinfo callback function of the procfs filesystem.
 *
 ****************************************************************************/

static struct mallinfo mallinfo_callback(struct mm_heap_s *heap)
{
  struct mallinfo info;

  memset(&info, 0, sizeof(struct mallinfo));

  info.aordblks = atomic_read(&heap->aordblks);
  info.ordblks  = 1;
  info.uordblks = atomic_read(&heap->uordblks);
  info.usmblks  = atomic_read(&heap->usmblks);
  info.arena    = SIM_HEAP_SIZE;
  info.fordblks = SIM_HEAP_SIZE - info.uordblks;
  info.mxordblk = info.fordblks;

  return info;
}

/****************************************************************************
 * Name: memdump_callback
 *
 * Description:
 *   memdump callback function of the procfs filesystem.
 *
 ****************************************************************************/

static void memdump_callback(struct mm_heap_s *heap,
                             const struct mm_memdump_s *dump)
{
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: umm_addregion
 *
 * Description:
 *   This function adds a region of contiguous memory to the selected heap.
 *
 * Input Parameters:
 *   heapstart - Start of the heap region
 *   heapsize  - Size of the heap region
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

void umm_addregion(void *heapstart, size_t heapsize)
{
}

/****************************************************************************
 * Name: malloc
 *
 * Description:
 *  Find the smallest chunk that satisfies the request. Take the memory from
 *  that chunk, save the remaining, smaller chunk (if any).
 *
 *  8-byte alignment of the allocated data is assured.
 *
 ****************************************************************************/

void *malloc(size_t size)
{
  if (mm_skip_operation(g_mmheap, NULL, size))
    {
      return NULL;
    }

  return reallocate(g_mmheap, NULL, 1, size);
}

/****************************************************************************
 * Name: free
 *
 * Description:
 *   Returns a chunk of memory to the list of free nodes,  merging with
 *   adjacent free chunks if possible.
 *
 ****************************************************************************/

void free(void *mem)
{
  /* Protect against attempts to free a NULL reference */

  if (mem == NULL)
    {
      return;
    }

  if (mm_skip_operation(g_mmheap, mem, 0))
    {
      return;
    }

#if CONFIG_MM_FREE_DELAYCOUNT_MAX > 0
  add_delaylist(g_mmheap, mem, NULL);
#else
  forcefree(g_mmheap, mem);
#endif
}

/****************************************************************************
 * Name: umm_delayfreecb
 *
 * Description:
 *   Add mem to delaylist with optional callback. mem is always freed instead
 *   heap manager, the callback is for freeing the sub field only.
 *   If cb is provided, cb(mem) will be called instead.
 *
 ****************************************************************************/

void umm_delayfreecb(void *mem, mm_delaycb_t cb)
{
  /* Protect against attempts to free a NULL reference */

  if (mem == NULL)
    {
      return;
    }

  if (mm_skip_operation(g_mmheap, mem, 0))
    {
      return;
    }

  add_delaylist(g_mmheap, mem, cb);
}

/****************************************************************************
 * Name: realloc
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

void *realloc(void *oldmem, size_t size)
{
  if (mm_skip_operation(g_mmheap, oldmem, size))
    {
      return NULL;
    }

  return reallocate(g_mmheap, oldmem, 1, size);
}

/****************************************************************************
 * Name: calloc
 *
 * Descriptor:
 *   calloc() calculates the size of the allocation and calls zalloc()
 *
 ****************************************************************************/

void *calloc(size_t n, size_t elem_size)
{
  size_t size = n * elem_size;

  if (size < elem_size)
    {
      return NULL;
    }

  return zalloc(size);
}

/****************************************************************************
 * Name: zalloc
 *
 * Description:
 *   zalloc calls malloc, then zeroes out the allocated chunk.
 *
 ****************************************************************************/

void *zalloc(size_t size)
{
  void *ptr;

  ptr = malloc(size);
  if (ptr != NULL)
    {
      memset(ptr, 0, size);
    }

  return ptr;
}

/****************************************************************************
 * Name: memalign
 *
 * Description:
 *   memalign requests more than enough space from malloc, finds a region
 *   within that chunk that meets the alignment request and then frees any
 *   leading or trailing space.
 *
 *   The alignment argument must be a power of two (not checked).  8-byte
 *   alignment is guaranteed by normal malloc calls.
 *
 ****************************************************************************/

void *memalign(size_t alignment, size_t size)
{
  if (mm_skip_operation(g_mmheap, NULL, size))
    {
      return NULL;
    }

  return reallocate(g_mmheap, NULL, alignment, size);
}

/****************************************************************************
 * Name: umm_heapmember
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

bool umm_heapmember(void *mem)
{
  return true;
}

/****************************************************************************
 * Name: umm_brkaddr
 *
 * Description:
 *   Return the break address of a heap region.  Zero is returned if the
 *   memory region is not initialized.
 *
 ****************************************************************************/

void *umm_brkaddr(int region)
{
  return NULL;
}

/****************************************************************************
 * Name: umm_extend
 *
 * Description:
 *   Extend a heap region by add a block of (virtually) contiguous memory
 *   to the end of the heap.
 *
 ****************************************************************************/

void umm_extend(void *mem, size_t size, int region)
{
}

/****************************************************************************
 * Name: mallinfo
 *
 * Description:
 *   mallinfo returns a copy of updated current heap information.
 *
 ****************************************************************************/

struct mallinfo mallinfo(void)
{
  return mallinfo_callback(g_mmheap);
}

/****************************************************************************
 * Name: mallinfo_task
 *
 * Description:
 *   mallinfo_task returns a copy of updated current task's heap information.
 *
 ****************************************************************************/

struct mallinfo_task mallinfo_task(const struct malltask *task)
{
  struct mallinfo_task info =
    {
      0, 0
    };

  return info;
}

/****************************************************************************
 * Name: umm_memdump
 *
 * Description:
 *   umm_memdump returns a memory info about specified pid of task/thread.
 *
 ****************************************************************************/

void umm_memdump(const struct mm_memdump_s *dump)
{
  memdump_callback(g_mmheap, dump);
}

#ifdef CONFIG_DEBUG_MM

/****************************************************************************
 * Name:umm_checkcorruption
 *
 * Description:
 *   umm_checkcorruption is used to check whether memory heap is normal.
 *
 ****************************************************************************/

void umm_checkcorruption(void)
{
}

#endif /* CONFIG_DEBUG_MM */

/****************************************************************************
 * Name: malloc_size
 ****************************************************************************/

size_t malloc_size(void *mem)
{
  struct mm_allocnode_s *node;

  if (mem == NULL)
    {
      return 0;
    }

  node = (struct mm_allocnode_s *)((uintptr_t)mem - MM_ALLOCNODE_SIZE);
  return node->size - MM_ALLOCNODE_SIZE - node->padding;
}

/****************************************************************************
 * Name: up_allocate_heap
 *
 * Description:
 *   This function will be called to dynamically set aside the heap region.
 *
 *   If a protected kernel-space heap is provided, the kernel heap must be
 *   allocated (and protected) by an analogous up_allocate_kheap().
 *
 ****************************************************************************/

void up_allocate_heap(void **heap_start, size_t *heap_size)
{
  *heap_start = NULL;
  *heap_size  = 0;
}

/****************************************************************************
 * Name: umm_initialize
 *
 * Description:
 *   Initialize the selected heap data structures, providing the initial
 *   heap region.
 *
 ****************************************************************************/

void umm_initialize(void *heap_start, size_t heap_size)
{
  sched_note_heap_add(g_mmheap, heap_start, heap_size, 0);

  list_initialize(&g_mmheap->alloclist);
  spin_lock_init(&g_mmheap->lock);

#ifdef CONFIG_MM_HEAP_FORBID
  atomic_set(&g_mmheap->forbid, MM_FORBID_INIT);
#endif

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMINFO)
  g_mmheap->procfs = procfs_register_meminfo("Umem", g_mmheap,
                                             mallinfo_callback,
                                             memdump_callback);
#endif
}

/****************************************************************************
 * Name: mm_heap_forbid
 *
 * Description:
 *   Forbid or allow dynamic memory allocation and free.
 *
 ****************************************************************************/

#ifdef CONFIG_MM_HEAP_FORBID
int mm_heap_forbid(FAR struct mm_heap_s *heap, int mask)
{
  DEBUGASSERT(heap != NULL);

  return atomic_xchg(&heap->forbid, mask);
}

int mm_heap_is_forbid(FAR struct mm_heap_s *heap)
{
  DEBUGASSERT(heap != NULL);

  return atomic_read(&heap->forbid);
}
#endif

#pragma GCC visibility pop

#else /* CONFIG_MM_UMM_CUSTOMIZE_MANAGER */

void up_allocate_heap(void **heap_start, size_t *heap_size)
{
  *heap_start = host_allocheap(SIM_HEAP_SIZE, false);
  *heap_size  = SIM_HEAP_SIZE;
}

#endif /* CONFIG_MM_UMM_CUSTOMIZE_MANAGER */
