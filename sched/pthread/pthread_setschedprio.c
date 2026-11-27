/****************************************************************************
 * sched/pthread/pthread_setschedprio.c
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
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/sched.h>
#include <nuttx/arch.h>

#include "sched/sched.h"
#include "semaphore/semaphore.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  pthread_setschedprio
 *
 * Description:
 *   The pthread_setschedprio() function sets the scheduling priority for
 *   the thread whose thread ID is given by 'thread' to the value given by
 *   'prio'.  If the pthread_setschedprio() function fails, the scheduling
 *   priority of the target thread will not be changed.
 *
 *   Per POSIX XSH 2.8.4, for a running or runnable thread whose effective
 *   priority is raised, the thread is placed at the tail of its new
 *   priority list; if unchanged, it does not change position; if lowered,
 *   it is placed at the head of its new priority list.  When priority
 *   inheritance or priority protection is active, only base_priority is
 *   updated and effective priority remains elevated until release.
 *
 * Input Parameters:
 *   thread - the thread ID of the task to reprioritize.
 *   prio - The new thread priority.  The range of valid priority numbers is
 *     from SCHED_PRIORITY_MIN through SCHED_PRIORITY_MAX.
 *
 * Returned Value:
 *    OK if successful, otherwise an error number.  This function can
 *    fail for the following reasons:
 *
 *    EINVAL - prio is out of range.
 *    EPERM  - the caller does not have permission to control thread.
 *    ESRCH  - thread ID does not correspond to any thread.
 *
 * Assumptions:
 *
 ****************************************************************************/

int pthread_setschedprio(pthread_t thread, int prio)
{
  FAR struct tcb_s *rtcb;
  FAR struct tcb_s *tcb;
  irqstate_t flags;
  int old_eff;
  int eff_priority;
  int ret = OK;

  if (!nxsched_may_control((pid_t)thread))
    {
      return EPERM;
    }

  if (prio < SCHED_PRIORITY_MIN || prio > SCHED_PRIORITY_MAX)
    {
      return EINVAL;
    }

  flags = enter_critical_section();

  rtcb = this_task();
  if ((pid_t)thread == 0 || (pid_t)thread == rtcb->pid)
    {
      tcb = rtcb;
    }
  else
    {
      tcb = nxsched_get_tcb((pid_t)thread);
      if (tcb == NULL)
        {
          leave_critical_section(flags);
          return ESRCH;
        }
    }

#ifdef CONFIG_SCHED_SPORADIC
  if ((tcb->flags & TCB_FLAG_POLICY_MASK) == TCB_FLAG_SCHED_SPORADIC &&
      tcb->sporadic != NULL)
    {
      if (prio <= tcb->sporadic->low_priority)
        {
          leave_critical_section(flags);
          return EINVAL;
        }

      ret = nxsched_reset_sporadic(tcb);
      if (ret < 0)
        {
          leave_critical_section(flags);
          return -ret;
        }

      tcb->timeslice = tcb->sporadic->budget;
      tcb->sporadic->hi_priority = prio;
      ret = nxsched_start_sporadic(tcb);
      if (ret < 0)
        {
          leave_critical_section(flags);
          return -ret;
        }
    }
#endif

  old_eff = tcb->sched_priority;

#if defined(CONFIG_PRIORITY_INHERITANCE) || defined(CONFIG_PRIORITY_PROTECT)
  tcb->base_priority = (uint8_t)prio;
  eff_priority = prio;

#  ifdef CONFIG_PRIORITY_INHERITANCE
  if (tcb->boost_priority > eff_priority)
    {
      eff_priority = tcb->boost_priority;
    }

  {
    FAR struct semholder_s *pholder;

    for (pholder = tcb->holdsem; pholder != NULL;
         pholder = pholder->tlink)
      {
        FAR struct tcb_s *stcb =
          (FAR struct tcb_s *)dq_peek(SEM_WAITLIST(pholder->sem));

        if (stcb != NULL && stcb->sched_priority > eff_priority)
          {
            eff_priority = stcb->sched_priority;
          }
      }
  }
#  endif

#  ifdef CONFIG_PRIORITY_PROTECT
  {
    int ceiling = nxsem_protect_maxceiling(tcb);

    if (ceiling > eff_priority)
      {
        eff_priority = ceiling;
      }
  }
#  endif
#else
  eff_priority = prio;
#endif

  if (eff_priority > old_eff)
    {
      ret = nxsched_set_priority(tcb, eff_priority);
    }
  else if (eff_priority < old_eff)
    {
      ret = nxsched_set_priority_notail(tcb, eff_priority);
    }

  leave_critical_section(flags);
  return ret < 0 ? -ret : OK;
}
