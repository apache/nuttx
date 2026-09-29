/****************************************************************************
 * drivers/rpmsg/rpmsg_bmp.h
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

#ifndef __DRIVERS_RPMSG_RPMSG_BMP_H
#define __DRIVERS_RPMSG_RPMSG_BMP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/atomic.h>
#include <nuttx/compiler.h>
#include <nuttx/nuttx.h>

#ifdef CONFIG_RPMSG_BMP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Elements are pointers.  The first slot, each slot and the element in
 * it are aligned to one, so rpmsg_bmp_mpmc_copy() moves an element in a
 * single aligned access on any pointer width.  The descriptor itself must
 * be so aligned.  On 32-bit targets this adds no padding.
 */

#define RPMSG_BMP_MPMC_ALIGN           sizeof(FAR void *)
#define RPMSG_BMP_MPMC_HDR_SIZE \
  ALIGN_UP(sizeof(struct rpmsg_bmp_mpmc_s), RPMSG_BMP_MPMC_ALIGN)
#define RPMSG_BMP_MPMC_DATA_OFFSET \
  ALIGN_UP(sizeof(atomic_t), RPMSG_BMP_MPMC_ALIGN)

/* One MPMC slot: per-slot sequence counter, then one element */

#define RPMSG_BMP_MPMC_SLOT_SIZE(size) \
  ALIGN_UP(RPMSG_BMP_MPMC_DATA_OFFSET + (size), RPMSG_BMP_MPMC_ALIGN)

/* Total byte size of an MPMC queue descriptor + cap slots. */

#define RPMSG_BMP_MPMC_SIZE(type, cap) \
  (RPMSG_BMP_MPMC_HDR_SIZE + (cap) * RPMSG_BMP_MPMC_SLOT_SIZE(sizeof(type)))

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Bounded MPMC queue (Vyukov, per-slot sequence), used as the free queue */

struct rpmsg_bmp_mpmc_slot_s
{
  atomic_t seq;  /* The element follows at RPMSG_BMP_MPMC_DATA_OFFSET */
};

struct rpmsg_bmp_mpmc_s
{
  atomic_t enq;
  atomic_t deq;
  uint32_t mask;
};

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rpmsg_bmp_mpmc_slot
 *
 * Description:
 *   Get pointer to slot at given index.
 *
 ****************************************************************************/

static inline_function FAR struct rpmsg_bmp_mpmc_slot_s *
rpmsg_bmp_mpmc_slot(FAR struct rpmsg_bmp_mpmc_s *q, uint32_t idx,
                    size_t elem_size)
{
  return (FAR struct rpmsg_bmp_mpmc_slot_s *)
         ((FAR char *)q + RPMSG_BMP_MPMC_HDR_SIZE +
          idx * RPMSG_BMP_MPMC_SLOT_SIZE(elem_size));
}

/****************************************************************************
 * Name: rpmsg_bmp_mpmc_init
 *
 * Description:
 *   Initialize queue. Capacity must be power-of-2.
 *
 ****************************************************************************/

static inline_function void
rpmsg_bmp_mpmc_init(FAR struct rpmsg_bmp_mpmc_s *q,
                    uint32_t capacity, size_t elem_size)
{
  uint32_t i;

  q->mask = capacity - 1;

  for (i = 0; i < capacity; i++)
    {
      atomic_set(&rpmsg_bmp_mpmc_slot(q, i, elem_size)->seq, i);
    }

  atomic_set(&q->enq, 0);
  atomic_set(&q->deq, 0);
}

/****************************************************************************
 * Name: rpmsg_bmp_mpmc_copy
 *
 * Description:
 *   Size-optimized copy for common pointer widths.
 *
 ****************************************************************************/

static inline_function void
rpmsg_bmp_mpmc_copy(FAR void *dst, FAR const void *src, size_t size)
{
  if (size == sizeof(uint32_t))
    {
      *(FAR uint32_t *)dst = *(FAR const uint32_t *)src;
    }
  else if (size == sizeof(uint64_t))
    {
      *(FAR uint64_t *)dst = *(FAR const uint64_t *)src;
    }
  else
    {
      memcpy(dst, src, size);
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_mpmc_enqueue
 *
 * Description:
 *   Enqueue one element. Returns false if queue is full.
 *
 ****************************************************************************/

static inline_function bool
rpmsg_bmp_mpmc_enqueue(FAR struct rpmsg_bmp_mpmc_s *q, FAR const void *item,
                       size_t elem_size)
{
  FAR struct rpmsg_bmp_mpmc_slot_s *slot;
  uint32_t pos;
  int32_t diff;

  pos = atomic_read(&q->enq);
  for (; ; )
    {
      slot = rpmsg_bmp_mpmc_slot(q, pos & q->mask, elem_size);
      diff = atomic_read_acquire(&slot->seq) - pos;
      if (diff == 0)
        {
          if (atomic_try_cmpxchg_relaxed(&q->enq, &pos, pos + 1))
            {
              rpmsg_bmp_mpmc_copy((FAR char *)slot +
                                  RPMSG_BMP_MPMC_DATA_OFFSET,
                                  item, elem_size);
              atomic_set_release(&slot->seq, pos + 1);
              return true;
            }
        }
      else if (diff < 0)
        {
          return false;
        }
      else
        {
          pos = atomic_read(&q->enq);
        }
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_mpmc_dequeue
 *
 * Description:
 *   Dequeue one element. Returns false if queue is empty.
 *
 ****************************************************************************/

static inline_function bool
rpmsg_bmp_mpmc_dequeue(FAR struct rpmsg_bmp_mpmc_s *q,
                       FAR void *item, size_t elem_size)
{
  FAR struct rpmsg_bmp_mpmc_slot_s *slot;
  uint32_t pos;
  int32_t diff;

  pos = atomic_read(&q->deq);
  for (; ; )
    {
      slot = rpmsg_bmp_mpmc_slot(q, pos & q->mask, elem_size);
      diff = atomic_read_acquire(&slot->seq) - (pos + 1);
      if (diff == 0)
        {
          if (atomic_try_cmpxchg_relaxed(&q->deq, &pos, pos + 1))
            {
              rpmsg_bmp_mpmc_copy(item, (FAR char *)slot +
                                  RPMSG_BMP_MPMC_DATA_OFFSET,
                                  elem_size);
              atomic_set_release(&slot->seq, pos + q->mask + 1);
              return true;
            }
        }
      else if (diff < 0)
        {
          return false;
        }
      else
        {
          pos = atomic_read(&q->deq);
        }
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_mpmc_count
 *
 * Description:
 *   Return number of elements in the queue (racy snapshot).
 *
 ****************************************************************************/

static inline_function uint32_t
rpmsg_bmp_mpmc_count(FAR struct rpmsg_bmp_mpmc_s *q)
{
  return atomic_read(&q->enq) - atomic_read(&q->deq);
}

#endif /* CONFIG_RPMSG_BMP */
#endif /* __DRIVERS_RPMSG_RPMSG_BMP_H */
