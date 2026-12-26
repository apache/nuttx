/****************************************************************************
 * sched/timer/timer_getoverrun.c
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

#include <time.h>
#include <errno.h>

#include <nuttx/irq.h>

#include "timer/timer.h"

#ifndef CONFIG_DISABLE_POSIX_TIMERS

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: timer_getoverrun
 *
 * Description:
 *   Only a single signal will be queued to the process for a given timer at
 *   any point in time.  When a timer for which a signal is still pending
 *   expires, no signal will be queued, and a timer overrun will occur. When
 *   a timer expiration signal is delivered to or accepted by a process, if
 *   the implementation  supports  the  Realtime Signals Extension, the
 *   timer_getoverrun() function will return the timer expiration overrun
 *   count for the specified timer. The overrun count returned contains the
 *   number of extra timer expirations that occurred between the time the
 *   signal was generated (queued) and when it was delivered or accepted, up
 *   to but not including an implementation-defined  maximum of
 *   DELAYTIMER_MAX. If the number of such extra expirations is greater than
 *   or equal to DELAYTIMER_MAX, then the overrun count will be set to
 *   DELAYTIMER_MAX. The value returned by timer_getoverrun() will apply to
 *   the most recent expiration signal delivery or acceptance for the timer.
 *   If no expiration signal has been delivered for the timer, or if the
 *   Realtime Signals Extension is not supported, the return value of
 *   timer_getoverrun() is unspecified.
 *
 * Input Parameters:
 *   timerid - The pre-thread timer, previously created by the call to
 *   timer_create(), whose overrun count will be returned..
 *
 * Returned Value:
 *   If the timer_getoverrun() function succeeds, it will return the timer
 *   expiration overrun count as explained above. timer_getoverrun() will
 *   fail if:
 *
 *   EINVAL - The timerid argument does not correspond to an ID returned by
 *     timer_create() but not yet deleted by timer_delete().
 *
 * Assumptions:
 *
 ****************************************************************************/

int timer_getoverrun(timer_t timerid)
{
  FAR struct posix_timer_s *timer = timer_getref(timerid);
  irqstate_t flags;
  int ret;

  if (!timer)
    {
      set_errno(EINVAL);
      ret = ERROR;
    }
  else
    {
      /* The count of the last signal of the timer that was delivered or
       * accepted (timer_signal_overrun()), as Linux: the expirations after
       * it count for the next signal.
       */

      flags = enter_critical_section();
      ret = timer->pt_lastovr;
      leave_critical_section(flags);
      timer_release(timer);
    }

  return ret;
}

/****************************************************************************
 * Name: timer_signal_overrun
 *
 * Description:
 *   A signal of the timer leaves its queue now: it is delivered to a signal
 *   handler, accepted (sigwaitinfo(), sigtimedwait(), signalfd) or taken
 *   from the pending signals when it is unblocked.  Keep its overrun count
 *   for timer_getoverrun() and return it: the signal gives it in
 *   si_overrun.  The expirations after this count for the next signal.
 *
 *   The timer is found in the list of the timers, so a deleted timer is
 *   never used.  signo tells the timer from a deleted timer that had the
 *   same address (nxsig_source_queued()).  The count is read under the
 *   lock of the list: timer_delete() cannot free the timer meanwhile.
 *
 *   A polled CPU-time timer (PT_FLAGS_POLL): the expirations since its last
 *   poll (timer_missed()) are not in the count.  Reading the CPU-time clock
 *   takes the critical section, which cannot be taken with the lock.
 *
 * Input Parameters:
 *   source - The POSIX timer of the signal (sigq_t, sigpendq_t)
 *   signo  - The signal number
 *
 * Returned Value:
 *   The overrun count, 0 to DELAYTIMER_MAX; 0 if source is no timer.
 *
 * Assumptions:
 *   Called in a critical section.
 *
 ****************************************************************************/

int timer_signal_overrun(FAR const void *source, int signo)
{
  FAR struct posix_timer_s *timer;
  FAR sq_entry_t *entry;
  irqstate_t flags;
  clock_t count = 0;

  flags = spin_lock_irqsave(&g_locktimers);

  sq_for_every(&g_alloctimers, entry)
    {
      if (entry == source)
        {
          timer = (FAR struct posix_timer_s *)entry;
          if (timer->pt_event.sigev_signo == signo)
            {
              count = timer->pt_overrun;
#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
              if (!timer_is_cputime(timer))
#endif
                {
                  count += timer_missed(timer, NULL);
                }

              if (count > DELAYTIMER_MAX)
                {
                  count = DELAYTIMER_MAX;
                }

              timer->pt_lastovr = count;
            }

          break;
        }
    }

  spin_unlock_irqrestore(&g_locktimers, flags);

  return count;
}

#endif /* CONFIG_DISABLE_POSIX_TIMERS */
