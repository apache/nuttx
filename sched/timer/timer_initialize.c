/****************************************************************************
 * sched/timer/timer_initialize.c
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
#include <nuttx/sched.h>
#include <nuttx/compiler.h>

#include <sys/types.h>
#include <time.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/queue.h>
#include <nuttx/trace.h>

#include "sched/sched.h"
#include "timer/timer.h"

#ifndef CONFIG_DISABLE_POSIX_TIMERS

/****************************************************************************
 * Private Types
 ****************************************************************************/

#if CONFIG_PREALLOC_TIMERS > 0
typedef struct posix_timer_s posix_timer_prealloc_t[CONFIG_PREALLOC_TIMERS];
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if CONFIG_PREALLOC_TIMERS > 0
/* This is a list of free, preallocated timer structures */

#  undef g_freetimers
DEFINE_PER_CPU_BSS_BMP(volatile sq_queue_t, g_freetimers);
#  define g_freetimers this_cpu_var_bmp(g_freetimers)
#endif

/* This is a list of instantiated timer structures -- active and inactive.
 * The timers are place on this list by timer_create() and removed from the
 * list by timer_delete() or when the owning thread exits.
 */

#undef g_alloctimers
DEFINE_PER_CPU_BSS_BMP(volatile sq_queue_t, g_alloctimers);
#define g_alloctimers this_cpu_var_bmp(g_alloctimers)

#undef g_locktimers
DEFINE_PER_CPU_BMP(spinlock_t, g_locktimers) = SP_UNLOCKED;
#define g_locktimers this_cpu_var_bmp(g_locktimers)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: timer_initialize
 *
 * Description:
 *   Boot up configuration of the POSIX timer facility.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void timer_initialize(void)
{
  /* These are the preallocated times */

#if CONFIG_PREALLOC_TIMERS > 0
  static DEFINE_PER_CPU_BSS_BMP(posix_timer_prealloc_t, g_prealloctimers);
#  define g_prealloctimers this_cpu_var_bmp(g_prealloctimers)
#endif

  sched_trace_begin();

#if CONFIG_PREALLOC_TIMERS > 0
  int i;

  /* Place all of the pre-allocated timers into the free timer list */

  sq_init((FAR sq_queue_t *)&g_freetimers);

  for (i = 0; i < CONFIG_PREALLOC_TIMERS; i++)
    {
      g_prealloctimers[i].pt_flags = PT_FLAGS_PREALLOCATED;
      sq_addlast((FAR sq_entry_t *)&g_prealloctimers[i],
                 (FAR sq_queue_t *)&g_freetimers);
    }
#endif

  /* Initialize the list of allocated timers */

  sq_init((FAR sq_queue_t *)&g_alloctimers);
  sched_trace_end();
}

/****************************************************************************
 * Name: timer_deleteall
 *
 * Description:
 *   This function is called whenever a thread exits.  Any timers owned by
 *   that thread pass to another thread of the process.  If there is none,
 *   they are deleted as though called by timer_delete().
 *
 *   It is provided in this file so that it can be weakly defined but also,
 *   like timer_intitialize(), be brought into the link whenever the timer
 *   resources are referenced.
 *
 * Input Parameters:
 *   tcb - the thread that exits
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void timer_deleteall(FAR struct tcb_s *tcb)
{
  FAR struct posix_timer_s *timer;
  FAR struct posix_timer_s *next;
  FAR struct tcb_s *heir = NULL;
  sq_queue_t freetimers;
  irqstate_t flags;

  sq_init(&freetimers);

  /* The critical section keeps timer_delete() out: only one of the two takes
   * a timer from the list
   */

  flags = enter_critical_section();
  spin_lock(&g_locktimers);

#ifdef HAVE_GROUP_MEMBERS
  /* Kernel threads share a group but are not one process */

  if ((tcb->flags & TCB_FLAG_TTYPE_MASK) != TCB_FLAG_TTYPE_KERNEL)
    {
      spin_lock(&tcb->group->tg_lock);
      sq_for_every_entry(&tcb->group->tg_members, heir, struct tcb_s, member)
        {
          if ((atomic_read(&heir->shared_flags) &
               TCB_FLAG_EXIT_PROCESSING) == 0)
            {
              break;
            }
        }

      spin_unlock(&tcb->group->tg_lock);
    }
#endif

  for (timer = (FAR struct posix_timer_s *)g_alloctimers.head;
       timer != NULL;
       timer = next)
    {
      next = timer->flink;
      if (timer->pt_owner == tcb->pid && heir != NULL)
        {
          timer->pt_owner = heir->pid;
        }
      else if (timer->pt_owner == tcb->pid)
        {
          sq_rem((FAR sq_entry_t *)timer, (FAR sq_queue_t *)&g_alloctimers);
          sq_addlast((FAR sq_entry_t *)timer, (FAR sq_queue_t *)&freetimers);
        }
    }

  spin_unlock(&g_locktimers);
  leave_critical_section(flags);

  for (timer = (FAR struct posix_timer_s *)freetimers.head;
       timer != NULL;
       timer = next)
    {
      next = timer->flink;
      sq_rem((FAR sq_entry_t *)timer, (FAR sq_queue_t *)&freetimers);
      timer_release(timer);
    }
}

/****************************************************************************
 * Name: timer_gethandle
 *
 * Description:
 *   Returns the posix timer in the activity from the corresponding timerid
 *
 * Input Parameters:
 *   timerid - The pre-thread timer, previously created by the call to
 *     timer_create(), to be be set.
 *
 * Returned Value:
 *   On success, timer_gethandle() returns pointer to the posix_timer_s;
 *   On error, NULL is returned.
 *
 ****************************************************************************/

FAR struct posix_timer_s *timer_gethandle(timer_t timerid)
{
  FAR struct posix_timer_s *timer = NULL;
  FAR sq_entry_t *entry;
  irqstate_t flags;

  if (timerid != 0u)
    {
      flags = spin_lock_irqsave(&g_locktimers);

      sq_for_every(&g_alloctimers, entry)
        {
          if ((uintptr_t)entry == timerid)
            {
              timer = (FAR struct posix_timer_s *)timerid;
              break;
            }
        }

      spin_unlock_irqrestore(&g_locktimers, flags);
    }

  if (timer != NULL && !up_interrupt_context())
    {
      FAR struct tcb_s *owner = nxsched_get_tcb(timer->pt_owner);

      if (owner == NULL || owner->group != this_task()->group)
        {
          timer = NULL;
        }

      nxsched_put_tcb(owner);
    }

  return timer;
}

/****************************************************************************
 * Name: timer_getref
 *
 * Description:
 *   timer_gethandle() with a reference: the timer stays valid until
 *   timer_release(), also if another thread deletes it.
 *
 ****************************************************************************/

FAR struct posix_timer_s *timer_getref(timer_t timerid)
{
  FAR struct posix_timer_s *timer;
  irqstate_t flags;

  flags = enter_critical_section();
  timer = timer_gethandle(timerid);
  if (timer != NULL)
    {
      timer->pt_crefs++;
    }

  leave_critical_section(flags);
  return timer;
}

#endif /* CONFIG_DISABLE_POSIX_TIMERS */
