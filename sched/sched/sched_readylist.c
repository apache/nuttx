/****************************************************************************
 * sched/sched/sched_readylist.c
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

#include <stdbool.h>
#include <stdint.h>
#include <assert.h>

#include <nuttx/irq.h>
#include <nuttx/queue.h>

#include "sched/sched.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

#undef g_readyindex
DEFINE_PER_CPU_BSS_BMP(struct readyindex_s, g_readyindex);
#define g_readyindex this_cpu_var_bmp(g_readyindex)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsched_readylist_setprio
 *
 * Description:
 *   Change the priority of the running task, the head of g_readytorun,
 *   where the caller has made sure that the task stays at the head.  The
 *   task keeps its place in the list, so only the index changes.
 *
 * Input Parameters:
 *   tcb            - The running task
 *   sched_priority - Its new priority
 *
 ****************************************************************************/

void nxsched_readylist_setprio(FAR struct tcb_s *tcb, int sched_priority)
{
  irqstate_t flags = enter_critical_section();

  DEBUGASSERT(tcb->blink == NULL);

  nxsched_readylist_unmark(tcb);
  tcb->sched_priority = (uint8_t)sched_priority;

  /* At the head, it is the last ready TCB at its new priority only if it
   * is the only one.
   */

  if (g_readyindex.tail[sched_priority] == NULL)
    {
      nxsched_readylist_mark(tcb);
    }

  nxsched_readylist_verify();
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: nxsched_readylist_verify
 *
 * Description:
 *   Check that the index matches g_readytorun.  This walks the whole list,
 *   so it is only built with CONFIG_DEBUG_ASSERTIONS.
 *
 ****************************************************************************/

#ifdef CONFIG_DEBUG_ASSERTIONS
void nxsched_readylist_verify(void)
{
  FAR struct tcb_s *tcb;
  FAR struct tcb_s *next;
  int groups = 0;
  int found = 0;
  int prio;

  for (tcb = (FAR struct tcb_s *)list_readytorun()->head; tcb != NULL;
       tcb = next)
    {
      next = tcb->flink;
      prio = tcb->sched_priority;

      DEBUGASSERT(next == NULL || next->sched_priority <= prio);

      if (next == NULL || next->sched_priority != prio)
        {
          DEBUGASSERT(g_readyindex.tail[prio] == tcb);
          DEBUGASSERT(g_readyindex.map[prio / LONG_BIT] &
                      (1ul << (prio % LONG_BIT)));
          groups++;
        }
    }

  for (prio = 0; prio <= SCHED_PRIORITY_MAX; prio++)
    {
      if (g_readyindex.tail[prio] != NULL)
        {
          DEBUGASSERT(g_readyindex.map[prio / LONG_BIT] &
                      (1ul << (prio % LONG_BIT)));
          found++;
        }
      else
        {
          DEBUGASSERT((g_readyindex.map[prio / LONG_BIT] &
                       (1ul << (prio % LONG_BIT))) == 0);
        }
    }

  for (prio = 0; prio < READYMAP_NWORDS; prio++)
    {
      DEBUGASSERT((g_readyindex.map[prio] != 0) ==
                  ((g_readyindex.summary & (1ul << prio)) != 0));
    }

  DEBUGASSERT(found == groups);
  UNUSED(found);
  UNUSED(groups);
}
#endif
