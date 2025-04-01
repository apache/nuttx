/****************************************************************************
 * sched/sched/sched_getrusage.c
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

#include <sys/resource.h>
#include <sys/time.h>
#include <string.h>
#include <errno.h>

#include <nuttx/addrenv.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/nuttx.h>
#include <nuttx/pgalloc.h>
#include <nuttx/sched.h>
#include <nuttx/spinlock.h>

#include "sched/sched.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef HAVE_SCHED_RUSAGE

/****************************************************************************
 * Name: nxsched_add_usage
 *
 * Description:
 *   Add the resource use of a process to a total: the CPU times add up,
 *   and the largest resident set is the largest of the two.
 *
 ****************************************************************************/

void nxsched_add_usage(FAR struct sched_usage_s *total,
                       FAR const struct sched_usage_s *usage)
{
  total->run_time += usage->run_time;
  if (usage->maxrss > total->maxrss)
    {
      total->maxrss = usage->maxrss;
    }
}

/****************************************************************************
 * Name: nxsched_group_usage
 *
 * Description:
 *   Give the resource use of the process of tcb, without its children: the
 *   run time of its threads (of the threads that ended too), its CPU time
 *   before execve(), and its largest resident set so far.  The time of a
 *   thread that runs now includes the time until now.  The caller is tcb,
 *   ends tcb, or holds a reference on it (nxsched_get_tcb()).
 *
 ****************************************************************************/

void nxsched_group_usage(FAR struct tcb_s *tcb,
                         FAR struct sched_usage_s *usage)
{
  FAR struct task_group_s *group = tcb->group;
#ifdef HAVE_GROUP_MEMBERS
#  if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  FAR struct tcb_s *mtcb;
  FAR sq_entry_t *curr;
#  endif
  irqstate_t flags;

  /* A thread that leaves adds its run time to the group under the same
   * lock (group_leave())
   */

  flags  = spin_lock_irqsave(&group->tg_lock);
  *usage = group->tg_usage;
#  if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  usage->run_time += group->tg_run_time;
  sq_for_every(&group->tg_members, curr)
    {
      mtcb = container_of(curr, struct tcb_s, member);
      usage->run_time += nxsched_critmon_runtime(mtcb);
    }
#  endif

  spin_unlock_irqrestore(&group->tg_lock, flags);
#else
  *usage = group->tg_usage;

#  if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  /* Without group members, the task is the only thread of its group */

  usage->run_time += nxsched_critmon_runtime(tcb);
#  endif
#endif
}

/****************************************************************************
 * Name: nxsched_exec_usage
 *
 * Description:
 *   Give the resource use of the process of ptcb, which runs execve(), to
 *   the new image chtcb, which takes its process ID: its CPU time so far,
 *   its largest resident set, and the use of its waited-for children.  As
 *   on other systems, getrusage() of the new image and wait4() of its
 *   parent count the time before execve() too.  Called in a critical
 *   section, before the process IDs change.
 *
 ****************************************************************************/

void nxsched_exec_usage(FAR struct tcb_s *ptcb, FAR struct tcb_s *chtcb)
{
  FAR struct task_group_s *chgrp = chtcb->group;
#if defined(CONFIG_SCHED_HAVE_PARENT) && defined(CONFIG_SCHED_CHILD_STATUS)
  FAR struct task_group_s *pgrp = ptcb->group;
  struct sched_usage_s usage;

  /* The use of the waited-for children goes with the list of the children
   * (exec_swap())
   */

  usage            = chgrp->tg_cusage;
  chgrp->tg_cusage = pgrp->tg_cusage;
  pgrp->tg_cusage  = usage;
#endif

  nxsched_group_usage(ptcb, &chgrp->tg_usage);
}

#endif /* HAVE_SCHED_RUSAGE */

/****************************************************************************
 * Name: nxsched_update_maxrss
 *
 * Description:
 *   Count the pages in memory of the address environment of the process of
 *   tcb (up_addrenv_rss()), and keep the largest count of the process.
 *
 ****************************************************************************/

#ifdef HAVE_SCHED_MAXRSS
void nxsched_update_maxrss(FAR struct tcb_s *tcb)
{
  FAR struct task_group_s *group = tcb->group;
  FAR struct addrenv_s *addrenv = group != NULL ?
                                  group->tg_addrenv_own : NULL;
  irqstate_t flags;
  size_t maxrss;

  if (group == NULL || addrenv == NULL)
    {
      return;
    }

  maxrss = up_addrenv_rss(&addrenv->addrenv) * (MM_PGSIZE / 1024);

  /* Other threads of the process can count at the same time */

  flags = spin_lock_irqsave(&group->tg_lock);
  if (maxrss > group->tg_usage.maxrss)
    {
      group->tg_usage.maxrss = maxrss;
    }

  spin_unlock_irqrestore(&group->tg_lock, flags);
}
#endif

/****************************************************************************
 * Name: nxsched_rusage
 *
 * Description:
 *   Give a resource use in a struct rusage (user memory: not in a critical
 *   section).  All of the CPU time is in ru_utime: NuttX does not count the
 *   system time apart, and ru_stime is zero.  The other fields that NuttX
 *   does not count are zero too.
 *
 ****************************************************************************/

void nxsched_rusage(FAR const struct sched_usage_s *usage,
                    FAR struct rusage *rusage)
{
  struct rusage ru;
#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  struct timespec ts;
#endif

  memset(&ru, 0, sizeof(ru));

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  perf_convert(usage->run_time, &ts);
  ru.ru_utime.tv_sec  = ts.tv_sec;
  ru.ru_utime.tv_usec = ts.tv_nsec / NSEC_PER_USEC;
#endif
  ru.ru_maxrss = usage->maxrss;

  memcpy(rusage, &ru, sizeof(ru));
}

/****************************************************************************
 * Name: getrusage
 *
 * Description:
 *   Give the resource use of the calling process (RUSAGE_SELF): all of its
 *   threads, also those that ended, and its images before execve().  Or
 *   give the resource use of its children that ended and that it waited
 *   for, with their waited-for children (RUSAGE_CHILDREN).  A child that
 *   is not waited for (SIGCHLD is ignored, or SA_NOCLDWAIT) is not counted.
 *
 *   ru_utime is the CPU time.  It needs the run time of the threads
 *   (CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0), else it is zero.  The
 *   system time is not counted apart: ru_stime is zero.  ru_maxrss (in
 *   KiB) needs address environments (CONFIG_ARCH_ADDRENV) and the page
 *   count of the architecture (up_addrenv_rss()), else it is zero.  It is
 *   the largest count at the calls of getrusage(), at execve() and at the
 *   exit of the last thread of the process.  RUSAGE_CHILDREN needs
 *   CONFIG_SCHED_CHILD_STATUS, else it is zero.  The other fields are zero.
 *
 * Input Parameters:
 *   who     - RUSAGE_SELF or RUSAGE_CHILDREN
 *   r_usage - The location for the resource use
 *
 * Returned Value:
 *   Zero (OK) on success.  On failure, -1 (ERROR) is returned and errno is
 *   set:
 *
 *     EINVAL - who is not valid, or r_usage is NULL.
 *
 ****************************************************************************/

int getrusage(int who, FAR struct rusage *r_usage)
{
  struct sched_usage_s usage;
#if defined(HAVE_SCHED_RUSAGE) && defined(CONFIG_SCHED_CHILD_STATUS)
  irqstate_t flags;
#endif

  if (r_usage == NULL || (who != RUSAGE_SELF && who != RUSAGE_CHILDREN))
    {
      set_errno(EINVAL);
      return ERROR;
    }

  memset(&usage, 0, sizeof(usage));

#ifdef HAVE_SCHED_RUSAGE
  if (who == RUSAGE_SELF)
    {
      nxsched_update_maxrss(this_task());
      nxsched_group_usage(this_task(), &usage);
    }
#  ifdef CONFIG_SCHED_CHILD_STATUS
  else
    {
      /* A wait adds a child in a critical section (sched_waitid.c) */

      flags = enter_critical_section();
      usage = this_task()->group->tg_cusage;
      leave_critical_section(flags);
    }
#  endif
#endif

  nxsched_rusage(&usage, r_usage);
  return OK;
}
