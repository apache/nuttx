/****************************************************************************
 * sched/hrtimer/hrtimer_queue.c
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
#include <nuttx/compiler.h>
#include <nuttx/hrtimer.h>
#include <nuttx/list.h>
#include <sys/tree.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hrtimer/hrtimer.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: hrtimer_queue_initialize
 *
 * Description:
 *   Initialize the hrtimer queue.  The queue is embedded in the caller's
 *   data (zero-initialized BSS is also acceptable for tree mode, but
 *   explicit initialization keeps the sentinel consistent).
 *
 * Input Parameters:
 *   queue - Pointer to the hrtimer queue.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void hrtimer_queue_initialize(FAR struct hrtimer_queue_s *queue)
{
#ifdef CONFIG_HRTIMER_TREE
  RB_INIT(&queue->tree);
  queue->head = NULL;
#else
  list_initialize(&queue->list);
#endif
}

/****************************************************************************
 * Name: hrtimer_queue_insert
 *
 * Description:
 *   Insert a timer into the hrtimer queue according to its expiration
 *   time.
 *
 * Input Parameters:
 *   queue   - Pointer to the hrtimer queue.
 *   hrtimer - Pointer to the timer to insert.
 *
 * Returned Value:
 *   true if the timer is added at the head of the queue, false otherwise.
 *
 * Assumption:
 *   The caller must hold the queue lock.
 *   The caller must ensure that the timer is not already in the queue.
 *
 ****************************************************************************/

bool hrtimer_queue_insert(FAR struct hrtimer_queue_s *queue,
                          FAR hrtimer_t *hrtimer)
{
#ifdef CONFIG_HRTIMER_TREE
  bool is_head = false;

  RB_INSERT(hrtimer_tree_s, &queue->tree, hrtimer);

  /* An empty queue has a NULL head. */

  if (predict_false(queue->head == NULL) ||
      HRTIMER_TIME_BEFORE(hrtimer->expired, queue->head->expired))
    {
      queue->head = hrtimer;
      is_head     = true;
    }

  return is_head;
#else
  FAR hrtimer_t *curr;
  uint64_t expired = hrtimer->expired;

  list_for_every_entry(&queue->list, curr, hrtimer_t, node)
    {
      /* Until curr->expired has not timed out relative to expired */

      if (!HRTIMER_TIME_BEFORE_EQ(curr->expired, expired))
        {
          break;
        }
    }

  list_add_before(&curr->node, &hrtimer->node);
  return list_is_head(&queue->list, &hrtimer->node);
#endif
}

/****************************************************************************
 * Name: hrtimer_queue_remove
 *
 * Description:
 *   Remove a timer from the queue and mark it as dequeued.
 *
 * Input Parameters:
 *   queue    - Pointer to the hrtimer queue.
 *   hrtimer  - Pointer to the timer to remove.
 *
 * Returned Value:
 *   true if the timer was the head of the queue, false otherwise.
 *
 * Assumption:
 *   The caller must hold the queue lock.
 *   The caller must ensure that the timer is in the queue.
 *
 ****************************************************************************/

bool hrtimer_queue_remove(FAR struct hrtimer_queue_s *queue,
                          FAR hrtimer_t *hrtimer)
{
#ifdef CONFIG_HRTIMER_TREE
  bool is_head = queue->head == hrtimer;

  if (is_head)
    {
      queue->head = RB_NEXT(hrtimer_tree_s, &queue->tree, hrtimer);
    }

  RB_REMOVE(hrtimer_tree_s, &queue->tree, hrtimer);
#else
  bool is_head = list_is_head(&queue->list, &hrtimer->node);

  list_delete_fast(&hrtimer->node);
#endif

  /* Explicitly mark the timer as dequeued. */

  hrtimer->func = NULL;

  return is_head;
}
