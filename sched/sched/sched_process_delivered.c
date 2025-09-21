/****************************************************************************
 * sched/sched/sched_process_delivered.c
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
#include <assert.h>

#include <nuttx/queue.h>

#include "irq/irq.h"
#include "sched/sched.h"
#include "sched/queue.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  nxsched_process_delivered
 *
 * Description:
 *    This function is used to process the tcb in g_delivertasks.
 * 1 We use direct locking instead of enter_critical_section
 * to save processing time
 * 2 If there is a higher priority task, we will still perform
 * the higher priority task
 * 3 If the schedule lock is on, the task will be placed in g_pendingtasks
 *
 * Input Parameters:
 *   cpu
 *
 * Returned Value:
 *   OK
 *
 * Assumptions:
 * - The caller must be in irq
 * - current cpu must not be locked
 *
 ****************************************************************************/

void nxsched_process_delivered(int cpu)
{
  enum task_deliver_e priority;

  DEBUGASSERT(g_cpu_nestcount[cpu] == 0);
  DEBUGASSERT(up_interrupt_context());

  if ((g_cpu_irqset & (1 << cpu)) == 0)
    {
      /* If CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0,
       * start counting time of busy-waiting.
       */

      nxsched_critmon_busywait(true, return_address(0));

      spin_lock_notrace(&g_cpu_irqlock);

      /* Get the lock, end counting busy-waiting */

      nxsched_critmon_busywait(false, return_address(0));

      g_cpu_irqset |= (1 << cpu);
    }

  priority = per_cpu_var_smp(g_delivertasks, cpu);
  per_cpu_var_smp(g_delivertasks, cpu) = SWITCH_NONE;

  if (priority != SWITCH_NONE &&
      !nxsched_switch_running(cpu, priority == SWITCH_EQUAL))
    {
      /* Manage the (rare) case that task delivery to this CPU was not
       * successful. This can happen in two cases:
       * 1) The currently running task on this CPU just entered sched_lock
       * 2) This CPU just picked a higher priority task to execute
       *    before this SMP call was executed
       * To avoid schedule latency/priority inversion, just check once more
       * if there is another CPU eglible to run the delivered task, and
       * pass it forward.
       */

      FAR struct tcb_s *tcb = (FAR struct tcb_s *)dq_peek(list_readytorun());

      if (tcb)
        {
          int target_cpu = atomic_read(&tcb->shared_flags) &
                           TCB_FLAG_CPU_LOCKED ?
            tcb->cpu : nxsched_select_cpu(tcb->affinity);

          if (target_cpu != cpu &&
              current_task(target_cpu)->sched_priority < tcb->sched_priority)
            {
              nxsched_deliver_task(cpu, target_cpu, priority);
            }
        }
    }

  if (current_task(cpu)->irqcount <= 0)
    {
      cpu_irqlock_clear();
    }
}
