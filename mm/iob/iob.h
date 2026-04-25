/****************************************************************************
 * mm/iob/iob.h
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

#ifndef __MM_IOB_IOB_H
#define __MM_IOB_IOB_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/debug.h>

#include <nuttx/mm/iob.h>
#include <nuttx/mm/mempool.h>

#ifdef CONFIG_MM_IOB

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Whether a chain head is also its tail.  A queued chain has a non-NULL
 * io_flink -- the link to the chain behind -- so only IOB_CHAIN_END tells
 * the two apart.
 */

#define IOB_IS_SINGLE(iob) (IOB_FLAG_TEST(iob, IOB_CHAIN_END) || \
                            IOB_LINK_GET(iob) == NULL)

/* Guard for writing the payload or resizing the packet, which only the sole
 * holder of the bytes does.  This tree hands out no head over someone
 * else's payload, so the buffer whose count it tests owns the bytes.
 */

#define IOB_ASSERT_DATA_UNSHARED(iob) DEBUGASSERT(!IOB_IS_SHARED(iob))

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Multiple mempool for I/O buffers */

#ifdef CONFIG_BMP
extern FAR struct mempool_s *g_iob_cpu_pool[CONFIG_NCPUS][CONFIG_IOB_NPOOLS];
#  define g_iob_pool g_iob_cpu_pool[this_cpu()]
#else
extern FAR struct mempool_s *g_iob_pool[CONFIG_IOB_NPOOLS];
#endif

#if CONFIG_IOB_EXTRA_HEADS > 0
/* Dedicated pool for fixed-size struct iob_s headers used by the
 * external-payload paths (iob_alloc_with_data / iob_init_with_data).
 *
 * Non-BMP: a single global head pool.
 * BMP    : one head pool per CPU, sized/sectioned per CPU; the
 *          g_iob_head_pool macro resolves to the current CPU's slot.
 *          CPUs whose IOB_NPOOLS_CPUn == 0 have a NULL slot, in which
 *          case external-payload allocations fail gracefully on that
 *          CPU (mempool_zallocate() returns NULL for a NULL pool).
 */

#  ifdef CONFIG_BMP
extern FAR struct mempool_s *g_iob_head_cpu_pool[CONFIG_NCPUS];
#    define g_iob_head_pool g_iob_head_cpu_pool[this_cpu()]
#  else
extern FAR struct mempool_s *g_iob_head_pool;
#  endif
#endif

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_chain_end
 *
 * Description:
 *   Find the buffer that ends a chain.  Stopping at IOB_CHAIN_END keeps the
 *   walk inside this chain: the link past it belongs to the chain behind.
 *
 ****************************************************************************/

static inline_function FAR struct iob_s *
iob_chain_end(FAR struct iob_s *iob)
{
  while (!IOB_IS_SINGLE(iob))
    {
      iob = IOB_LINK_GET(iob);
    }

  return iob;
}

/****************************************************************************
 * Name: iob_claim_chain_end
 *
 * Description:
 *   Mark the buffer that ends a chain, which records the chain boundary and
 *   claims io_flink for the queue in one step: shared holders may enqueue
 *   concurrently, and a loser has nothing to undo since the bit was already
 *   set.  A shared chain cannot be relinked, so no other io_flink access
 *   races this one.
 *
 * Returned Value:
 *   true if this caller took the claim, false if a queue already held it.
 *
 ****************************************************************************/

static inline_function bool iob_claim_chain_end(FAR struct iob_s *iob)
{
  uintptr_t prev = atomic_ptr_or((FAR atomic_ptr_t *)&iob->io_flink,
                                 IOB_CHAIN_END);

  return (prev & IOB_CHAIN_END) == 0;
}

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: iob_notifier_signal
 *
 * Description:
 *   An IOB has become available.  Signal all threads waiting for an IOB
 *   that an IOB is available.
 *
 *   When an IOB becomes available, *all* of the waiters in this thread will
 *   be signaled.  If there are multiple waiters then only the highest
 *   priority thread will get the IOB.  Lower priority threads will need to
 *   call iob_notifier_setup() once again.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

#ifdef CONFIG_IOB_NOTIFIER
static inline_function void iob_notifier_signal(void)
{
  work_notifier_signal(WORK_IOB_AVAIL, NULL);
}
#endif

/****************************************************************************
 * Name: iob_chain_next
 *
 * Description:
 *   Step to the buffer behind this one within the same chain.  io_flink is
 *   not that on its own: on the last buffer of a queued chain it links to
 *   the chain behind, so a walk that follows it there reads buffers another
 *   chain owns.
 *
 * Returned Value:
 *   The next buffer of this chain, or NULL if this one ends it.
 *
 ****************************************************************************/

static inline_function
FAR struct iob_s *iob_chain_next(FAR struct iob_s *iob)
{
  return IOB_IS_SINGLE(iob) ? NULL : IOB_LINK_GET(iob);
}

/****************************************************************************
 * Name: iob_find_mempool
 *
 * Description:
 *   Find the mempool that serves the requested buffer size.
 *
 * Input Parameters:
 *   size - Requested buffer size.
 *
 * Returned Value:
 *   The mempool on success; NULL if no pool can serve the size.
 *
 ****************************************************************************/

static inline_function
FAR struct mempool_s *
iob_find_mempool(size_t size)
{
  FAR struct mempool_s **pool = g_iob_pool;
  int i = CONFIG_IOB_NPOOLS - 1;

  if (size > CONFIG_IOB_BUFSIZE)
    {
      return NULL;
    }
  else if (CONFIG_IOB_NPOOLS == 1)
    {
      return pool[0];
    }

  do
    {
      if (pool[i] != NULL && pool[i]->blocksize > 0 &&
          IOB_ALIGN_SIZE(size) <= pool[i]->blocksize)
        {
          return pool[i];
        }
    }
  while (--i >= 0);

  return NULL;
}

#endif /* CONFIG_MM_IOB */
#endif /* __MM_IOB_IOB_H */
