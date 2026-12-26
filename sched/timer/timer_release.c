/****************************************************************************
 * sched/timer/timer_release.c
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

#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/queue.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>

#include "timer/timer.h"

#ifndef CONFIG_DISABLE_POSIX_TIMERS

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: timer_free
 *
 * Description:
 *   Free the timer or return it to the free list (depending on whether or
 *   not the timer is one of the preallocated timers).  It is not in the list
 *   of the allocated timers any more: that list has a reference.
 *
 ****************************************************************************/

static inline void timer_free(struct posix_timer_s *timer)
{
  /* Return it to the free list if it is one of the preallocated timers */

#if CONFIG_PREALLOC_TIMERS > 0
  if ((timer->pt_flags & PT_FLAGS_PREALLOCATED) != 0u)
    {
      irqstate_t flags = spin_lock_irqsave(&g_locktimers);

      sq_addlast((FAR sq_entry_t *)timer, (FAR sq_queue_t *)&g_freetimers);
      spin_unlock_irqrestore(&g_locktimers, flags);
    }
  else
#endif
    {
      /* Otherwise, return it to the heap */

      kmm_free(timer);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: timer_release
 *
 * Description:
 *   Release one reference of a timer.  The list of the timers has one, and
 *   so has each function that uses the timer (timer_getref()).  The last
 *   one frees the timer.
 *
 * Input Parameters:
 *   timer - The POSIX timer
 *
 * Returned Value:
 *   0 (OK) if the timer was freed, 1 if it is still valid.
 *
 ****************************************************************************/

int timer_release(FAR struct posix_timer_s *timer)
{
  irqstate_t flags = enter_critical_section();

  if (--timer->pt_crefs > 0u)
    {
      leave_critical_section(flags);
      return 1;
    }

  /* A timer_settime() that had the timer when timer_delete() took it from
   * the list can have started it again.
   */

  wd_cancel(&timer->pt_wdog);
  nxsig_cancel_notification(&timer->pt_work);
  leave_critical_section(flags);

  /* The heap can wait: not in the critical section */

  timer_free(timer);
  return OK;
}

#endif /* CONFIG_DISABLE_POSIX_TIMERS */
