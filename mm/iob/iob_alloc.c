/****************************************************************************
 * mm/iob/iob_alloc.c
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
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/sched.h>
#include <nuttx/nuttx.h>
#include <nuttx/mm/iob.h>
#include <nuttx/mm/mempool.h>
#include <nuttx/ratelimit.h>

#include "iob.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_DEBUG_FEATURES
/* Rate-limit state: at most one shortage dump (burst = 1) per
 * CONFIG_IOB_DUMP_INTERVAL seconds.  The ratelimit facility handles the
 * locking internally (spinlock in kernel/flat builds, mutex otherwise) so a
 * concurrent burst of shortage events still collapses to a single dump per
 * interval, and the first event always emits because the accounting window
 * starts empty.
 */

static DEFINE_RATELIMIT_STATE(g_iob_dump_rl, CONFIG_IOB_DUMP_INTERVAL, 1);
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_alloc_internal
 *
 * Description:
 *   Internal allocation using mempool with specific size.
 *
 ****************************************************************************/

static FAR struct iob_s *iob_alloc_internal(size_t size, bool throttled,
                                            unsigned int timeout)
{
  FAR struct mempool_s *mempool;
  FAR struct iob_s *iob;

  mempool = iob_find_mempool(size);
  if (mempool == NULL)
    {
      return NULL;
    }

#ifdef CONFIG_DEBUG_FEATURES
  /* Detect starvation BEFORE attempting the allocation.  A non-throttled
   * blocking caller (timeout != 0) sleeps inside mempool_allocate_throttled
   * when the pool is exhausted and only returns once a buffer is freed, so a
   * "dump on final failure" approach would never emit anything while the
   * system is starved.  mempool_navail_throttled() is a cheap, side-effect
   * free spinlock read of (ntotal - nalloc); when it reports zero the
   * pending request is guaranteed to either fail (try path) or block
   * (wait path), so this is the right moment to emit the diagnostic dump.
   */

  if (mempool_navail_throttled(mempool, throttled) == 0 &&
      !ratelimit_islimited(&g_iob_dump_rl))
    {
      iob_dump_all("IOB shortage: no free node for size=%zu throttled=%d, "
                   "dumping pool state\n", size, throttled);
    }
#endif

  if (timeout == 0)
    {
      iob = mempool_tryallocate_throttled(mempool, throttled);
    }
  else
    {
      iob = mempool_allocate_throttled(mempool, timeout, throttled);
    }

  if (iob != NULL)
    {
      /* Verify IOB address alignment for flag bits in io_flink */

      DEBUGASSERT(((uintptr_t)iob & IOB_FLAGS_MASK) == 0);

      /* Initialize the IOB */

      atomic_set(&iob->io_refs, 1);
#if CONFIG_IOB_NPOOLS > 1
      iob->io_pool    = mempool;
#endif
      iob->io_flink   = NULL; /* Not in a chain */
      iob->io_len     = 0;    /* Length of the data in the entry */
      iob->io_offset  = 0;    /* Offset to the beginning of data */
      iob->io_pktlen  = 0;    /* Total length of the packet */
      iob->io_conn    = NULL;
#if CONFIG_IOB_EXTRA_HEADS > 0
      iob->io_alloc   = NULL; /* No per-chain continuation allocator */
      iob->io_arg     = NULL;
      iob->io_free    = NULL;
      iob->io_data    = iob->io_data_;
      iob->io_bufsize = (uint16_t)(uintptr_t)mempool->priv;
#endif
#ifdef CONFIG_DEBUG_IOB
      iob->io_owner[0] = '\0';
#endif
#ifdef CONFIG_NET_TIMESTAMP

      /* Clear the receive timestamp so that recycled IOBs do not
       * carry stale values from a previous allocation.
       */

      iob->io_time.tv_sec  = 0;
      iob->io_time.tv_nsec = 0;
#endif

      /* Verify IOB and IOB data address alignment */

      DEBUGASSERT((uintptr_t)iob % IOB_ALIGNMENT == 0);
      DEBUGASSERT((uintptr_t)iob->io_data % IOB_ALIGNMENT == 0);
    }

  return iob;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_timedalloc_with_size
 *
 * Description:
 *  Allocate an I/O buffer with specified size. This wait will be terminated
 *  when the specified timeout expires.
 *
 * Input Parameters:
 *   size       - The size of buffer to allocate
 *   throttled  - An indication of the IOB allocation is "throttled"
 *   timeout    - Timeout value in milliseconds.
 *
 ****************************************************************************/

FAR struct iob_s *iob_timedalloc_with_size(uint16_t size, bool throttled,
                                           unsigned int timeout)
{
  /* Were we called from the interrupt level? */

  if (up_interrupt_context() || sched_idletask())
    {
      /* Yes, then try to allocate an I/O buffer without waiting */

      return iob_alloc_internal(size, throttled, 0);
    }
  else
    {
      /* Then allocate an I/O buffer, with optional waiting */

      return iob_alloc_internal(size, throttled, timeout);
    }
}

#if CONFIG_IOB_EXTRA_HEADS > 0

/****************************************************************************
 * Name: iob_alloc_with_data
 *
 * Description:
 *   Allocate a fixed-size struct iob_s header from g_iob_head_pool and
 *   attach the caller-provided external payload.
 *
 * Input Parameters:
 *   data    - Make io_data point to a specific address, the caller is
 *             responsible for the memory management. The caller should
 *             ensure that the memory is not freed before the iob is freed.
 *   size     - The size of the data parameter
 *   alloc_cb - Per-chain continuation allocator stored in io_alloc, so the
 *              chain keeps growing from the caller instead of the global
 *              pool.  May be NULL to extend from the global pool.
 *   free_cb  - Notify the caller when the iob is freed. The caller can
 *              perform additional operations on the data before it is freed.
 *              The free_cb is called when the iob is freed.
 *   arg      - Private context stored in io_arg and handed back as the first
 *              argument of both callbacks.  May be NULL.
 *
 ****************************************************************************/

FAR struct iob_s *iob_alloc_with_data(FAR void *data, uint16_t size,
                                      iob_alloc_cb_t alloc_cb,
                                      iob_free_cb_t free_cb, FAR void *arg)
{
  FAR struct iob_s *iob;

  DEBUGASSERT(free_cb != NULL);

  iob = mempool_zallocate(g_iob_head_pool, 0);
  if (iob)
    {
      atomic_set(&iob->io_refs, 1);
      iob->io_bufsize = size;
      iob->io_alloc   = alloc_cb;
      iob->io_free    = free_cb;
      iob->io_arg     = arg;
      iob->io_data    = data;
    }

  return iob;
}

/****************************************************************************
 * Name: iob_init_with_data
 *
 * Description:
 *   Initialize an I/O buffer and playload
 *
 * Input Parameters:
 *   data    - Make io_data point to a specific address, the caller is
 *             responsible for the memory management. The caller should
 *             ensure that the memory is not freed before the iob is freed,
 *             and caller need to reserve space for alignment.
 *   size     - The size of the data parameter
 *   alloc_cb - Per-chain continuation allocator stored in io_alloc, so the
 *              chain keeps growing from the caller instead of the global
 *              pool.  May be NULL to extend from the global pool.
 *   free_cb  - Notify the caller when the iob is freed. The caller can
 *              perform additional operations on the data before it is freed.
 *   arg      - Private context stored in io_arg and handed back as the first
 *              argument of both callbacks.  May be NULL.
 *
 ****************************************************************************/

FAR struct iob_s *iob_init_with_data(FAR void *data, uint16_t size,
                                     iob_alloc_cb_t alloc_cb,
                                     iob_free_cb_t free_cb, FAR void *arg)
{
  FAR struct iob_s *iob = (FAR struct iob_s *)data;

  DEBUGASSERT(data != NULL);
  DEBUGASSERT(size >= sizeof(*iob));

  memset(iob, 0, sizeof(*iob));
  atomic_set(&iob->io_refs, 1);
  iob->io_alloc   = alloc_cb;
  iob->io_free    = free_cb;
  iob->io_arg     = arg;
  iob->io_data    = iob->io_data_;
  iob->io_bufsize = size - sizeof(*iob);

  return iob;
}

#endif
