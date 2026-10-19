/****************************************************************************
 * mm/iob/iob_remove_queue.c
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

#include <nuttx/mm/iob.h>

#include "iob.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_remove_queue
 *
 * Description:
 *   Remove and return one I/O buffer chain from the head of a queue.
 *
 * Returned Value:
 *   Returns a reference to the I/O buffer chain at the head of the queue.
 *
 ****************************************************************************/

FAR struct iob_s *iob_remove_queue(FAR struct iob_queue_s *iobq)
{
  FAR struct iob_s *iob;
  FAR struct iob_s *last;

  /* Get the I/O buffer chain from the head of the queue */

  iob = iobq->qh_head;
  if (iob != NULL)
    {
      /* Find the last IOB in this chain (marked with IOB_CHAIN_END) */

      last = iob;
      while (!IOB_FLAG_TEST(last, IOB_CHAIN_END))
        {
          last = IOB_LINK_GET(last);
        }

      /* Update queue head to next chain (or NULL) */

      iobq->qh_head = IOB_LINK_GET(last);
      if (iobq->qh_head == NULL)
        {
          iobq->qh_tail = NULL;
        }

      /* Detach this chain.  Clearing the link releases the queue's claim
       * on it too: both live in that field.
       */

      last->io_flink = NULL;
    }

  return iob;
}
