/****************************************************************************
 * mm/iob/iob_add_queue.c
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

#include <nuttx/mm/iob.h>

#include "iob.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_queue_claim
 *
 * Description:
 *   Claim the link field of an I/O buffer chain for a queue.  Of the
 *   holders iob_ref() handed the buffer to, the first to mark the chain's
 *   end keeps it and a later one is given a copy of its own.  The caller's
 *   reference is transferred either way.
 *
 * Input Parameters:
 *   iob  - The chain the caller wants to enqueue.
 *   last - Receives the buffer that ends the returned chain, already marked
 *          by the claim, so the caller need not walk the chain again.
 *
 * Returned Value:
 *   The chain to enqueue, or NULL if a private one could not be allocated,
 *   in which case the reference is dropped and the packet lost.
 *
 ****************************************************************************/

static FAR struct iob_s *iob_queue_claim(FAR struct iob_s *iob,
                                         FAR struct iob_s **last)
{
  FAR struct iob_s *end = iob_chain_end(iob);
  bool claimed;

  /* The walk that finds the chain's end is also what tests the claim. */

  if (iob_claim_chain_end(end))
    {
      *last = end;
      return iob;
    }

  /* Give up this holder's reference for a private copy.  Nobody else can
   * give it up: iob_add_queue() is void and its caller treats the
   * reference as handed over, so failing here has to drop it.
   */

  if (iob_unshare(&iob, false) < 0)
    {
      iob_free_chain(iob);
      return NULL;
    }

  /* Claim again rather than ask how many holders are left: a holder that
   * dequeues in between drops its reference, and the count that follows
   * cannot tell a queue's claim apart from this caller's own.  Nothing
   * else holds what came back, so only a caller with no reference to give
   * can lose this claim.
   */

  *last = iob_chain_end(iob);
  claimed = iob_claim_chain_end(*last);
  DEBUGASSERT(claimed);

  return iob;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_add_queue
 *
 * Description:
 *   Add one I/O buffer chain to the end of a queue.
 *
 ****************************************************************************/

void iob_add_queue(FAR struct iob_s *iob, FAR struct iob_queue_s *iobq)
{
  FAR struct iob_s *last;

  DEBUGASSERT(iob != NULL && iobq != NULL);

  iob = iob_queue_claim(iob, &last);
  if (iob == NULL)
    {
      return;
    }

  /* The claim left 'last' marked, with a null link.  Add to the end of the
   * queue.
   */

  if (iobq->qh_head == NULL)
    {
      /* Empty queue */

      iobq->qh_head = iob;
      iobq->qh_tail = last;
    }
  else
    {
      /* Link after current tail, setting the chain end flag.
       *
       * The chain that is currently at the tail of the queue may have been
       * extended (e.g. via iob_copyin()) after it was enqueued.  In that
       * case the IOB_CHAIN_END flag has been carried forward to the new
       * last IOB while qh_tail still points at the original (now mid-chain)
       * IOB.  Advance to the real end of the tail chain so that we do not
       * overwrite its io_flink and corrupt/truncate the chain.
       */

      FAR struct iob_s *tail = iobq->qh_tail;

      DEBUGASSERT(tail != NULL);
      while (!IOB_FLAG_TEST(tail, IOB_CHAIN_END))
        {
          tail = IOB_LINK_GET(tail);
        }

      IOB_FLAG_SET(tail, iob, IOB_CHAIN_END);
      iobq->qh_tail = last;
    }
}

/****************************************************************************
 * Name: iob_concat_queue
 *
 * Description:
 *   Concatenate iob_s queue src to dest
 *
 ****************************************************************************/

void iob_concat_queue(FAR struct iob_queue_s *dest,
                      FAR struct iob_queue_s *src)
{
  FAR struct iob_s *iob;
  FAR struct iob_s *tail;

  /* Detach the list from the source queue */

  iob = src->qh_head;
  tail = src->qh_tail;
  src->qh_head = NULL;
  src->qh_tail = NULL;

  if (iob != NULL)
    {
      if (dest->qh_head == NULL)
        {
          /* Destination queue is empty */

          dest->qh_head = iob;
          dest->qh_tail = tail;
        }
      else
        {
          /* Link source to destination tail, preserving CHAIN_END flag.
           * The tail chain may have been extended after being enqueued, so
           * advance to its real end (marked by IOB_CHAIN_END) before
           * linking to avoid corrupting/truncating that chain.
           */

          FAR struct iob_s *dtail = dest->qh_tail;

          DEBUGASSERT(dtail != NULL);
          while (!IOB_FLAG_TEST(dtail, IOB_CHAIN_END))
            {
              dtail = IOB_LINK_GET(dtail);
            }

          IOB_FLAG_SET(dtail, iob, IOB_CHAIN_END);
          dest->qh_tail = tail;
        }
    }
}

/****************************************************************************
 * Name: iob_add_queue_head
 *
 * Description:
 *   Add one I/O buffer chain to the head of a queue.  This is the
 *   counterpart of iob_add_queue() which appends to the tail.
 *
 ****************************************************************************/

void iob_add_queue_head(FAR struct iob_s *iob,
                        FAR struct iob_queue_s *iobq)
{
  FAR struct iob_s *last;

  DEBUGASSERT(iob != NULL && iobq != NULL);

  iob = iob_queue_claim(iob, &last);
  if (iob == NULL)
    {
      return;
    }

  /* Link this chain's tail to the current head (NULL if empty) */

  IOB_FLAG_SET(last, iobq->qh_head, IOB_CHAIN_END);
  iobq->qh_head = iob;

  if (iobq->qh_tail == NULL)
    {
      iobq->qh_tail = last;
    }
}
