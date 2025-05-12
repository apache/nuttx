/****************************************************************************
 * sched/sched/sched_getparam.c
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

#include <sys/types.h>
#include <sched.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/sched.h>

#include "clock/clock.h"
#include "sched/sched.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsched_get_sporadic_param
 *
 * Description:
 *   Fill in the SCHED_SPORADIC related members of param from the TCB.
 *   Must be called within a critical section since the sporadic scheduler
 *   state may be modified concurrently.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_SPORADIC
static void nxsched_get_sporadic_param(FAR struct tcb_s *tcb,
                                       FAR struct sched_param *param)
{
  if (nxsched_get_policy(tcb) == TCB_FLAG_SCHED_SPORADIC)
    {
      FAR struct sporadic_s *sporadic = tcb->sporadic;

      DEBUGASSERT(sporadic != NULL);

      /* Return parameters associated with SCHED_SPORADIC */

      param->sched_ss_low_priority = (int)sporadic->low_priority;
      param->sched_ss_max_repl     = (int)sporadic->max_repl;

      clock_ticks2time(&param->sched_ss_repl_period,
                       sporadic->repl_period);
      clock_ticks2time(&param->sched_ss_init_budget,
                       sporadic->budget);
    }
  else
    {
      param->sched_ss_low_priority        = 0;
      param->sched_ss_max_repl            = 0;
      param->sched_ss_repl_period.tv_sec  = 0;
      param->sched_ss_repl_period.tv_nsec = 0;
      param->sched_ss_init_budget.tv_sec  = 0;
      param->sched_ss_init_budget.tv_nsec = 0;
    }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsched_get_param
 *
 * Description:
 *   This function gets the scheduling priority of the task specified by
 *   pid.  It is identical to the function sched_getparam(), differing only
 *   in its return value:  This function does not modify the errno variable.
 *
 *   This is a non-standard, internal OS function and is not intended for
 *   use by application logic.  Applications should use the standard
 *   sched_getparam().
 *
 * Input Parameters:
 *   pid - the task ID of the task.  If pid is zero, the priority
 *     of the calling task is returned.
 *   param - A structure whose member sched_priority is the integer
 *     priority.  The task's priority is copied to the sched_priority
 *     element of this structure.
 *
 * Returned Value:
 *   0 (OK) if successful, otherwise a negated errno value is returned to
 *   indicate the nature of the failure..
 *
 *   This function can fail if param is null (EINVAL) or if pid does
 *   not correspond to any task (ESRCH).
 *
 ****************************************************************************/

int nxsched_get_param(pid_t pid, FAR struct sched_param *param)
{
  FAR struct tcb_s *rtcb;
  FAR struct tcb_s *tcb;
#ifdef CONFIG_SCHED_SPORADIC
  irqstate_t flags;
#endif
  int ret = OK;

  if (param == NULL)
    {
      ret = -EINVAL;
    }
  else
    {
      /* Check if the PID is that of the calling task */

      rtcb = this_task();
      if (pid == 0 || pid == rtcb->pid)
        {
          /* Return the base priority of the calling task where it is
           * tracked (POSIX: must not reflect temporary priority
           * inheritance or ceiling boosts).
           */

#ifdef CONFIG_PRIORITY_INHERITANCE
          param->sched_priority = rtcb->base_priority;
#else
          param->sched_priority = rtcb->sched_priority;
#endif

#ifdef CONFIG_SCHED_SPORADIC
          /* The sporadic state may be modified concurrently, e.g. by
           * sched_setparam() from another CPU, so it must be protected.
           */

          flags = enter_critical_section();
          nxsched_get_sporadic_param(rtcb, param);
          leave_critical_section(flags);
#endif
        }

      /* This PID is not for the calling task, we will have to look it up */

      else
        {
          /* Get the TCB associated with this PID */

          tcb = nxsched_get_tcb(pid);
          if (!tcb)
            {
              /* This PID does not correspond to any known task */

              ret = -ESRCH;
            }
          else
            {
              /* Return the base priority of the task where it is tracked
               * (POSIX: must not reflect temporary priority inheritance or
               * ceiling boosts).
               */

#ifdef CONFIG_PRIORITY_INHERITANCE
              param->sched_priority = tcb->base_priority;
#else
              param->sched_priority = tcb->sched_priority;
#endif

#ifdef CONFIG_SCHED_SPORADIC
              /* The sporadic state may be modified concurrently, e.g. by
               * sched_setscheduler() from another CPU, so it must be
               * protected.
               */

              flags = enter_critical_section();
              nxsched_get_sporadic_param(tcb, param);
              leave_critical_section(flags);
#endif
            }

          nxsched_put_tcb(tcb);
        }
    }

  return ret;
}

/****************************************************************************
 * Name: sched_getparam
 *
 * Description:
 *   This function gets the scheduling priority of the task specified by
 *   pid.  This function is a simply wrapper around nxsched_get_param() that
 *   sets the errno value in the event of an error.
 *
 * Input Parameters:
 *   pid - the task ID of the task.  If pid is zero, the priority
 *     of the calling task is returned.
 *   param - A structure whose member sched_priority is the integer
 *     priority.  The task's priority is copied to the sched_priority
 *     element of this structure.
 *
 * Returned Value:
 *   0 (OK) if successful, otherwise -1 (ERROR) with the errno value set
 *   to indicate the nature of the problem.
 *
 *   This function can fail if param is null (EINVAL) or if pid does
 *   not correspond to any task (ESRCH).
 *
 ****************************************************************************/

int sched_getparam(pid_t pid, FAR struct sched_param *param)
{
  int ret = nxsched_get_param(pid, param);

  if (ret < 0)
    {
      set_errno(-ret);
      ret = ERROR;
    }

  return ret;
}
