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

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Multiple mempool for I/O buffers */

extern FAR struct mempool_s *g_iob_pool[];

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
void iob_notifier_signal(void);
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
 *   idx  - Location to return the index of the selected pool.
 *
 * Returned Value:
 *   The mempool on success; NULL if no pool can serve the size.
 *
 ****************************************************************************/

static inline_function
FAR struct mempool_s *
iob_find_mempool(size_t size, FAR int *idx)
{
  int i = CONFIG_IOB_NPOOLS - 1;

  if (size > CONFIG_IOB_BUFSIZE)
    {
      return NULL;
    }
  else if (CONFIG_IOB_NPOOLS == 1)
    {
      *idx = 0;
      return g_iob_pool[0];
    }

  do
    {
      if (IOB_ALIGN_SIZE(size) <= g_iob_pool[i]->blocksize)
        {
          *idx = i;
          return g_iob_pool[i];
        }
    }
  while (--i >= 0);

  return NULL;
}

#endif /* CONFIG_MM_IOB */
#endif /* __MM_IOB_IOB_H */
