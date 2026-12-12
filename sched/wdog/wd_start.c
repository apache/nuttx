/****************************************************************************
 * sched/wdog/wd_start.c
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

#include <sys/types.h>

#include <stdint.h>
#include <stdbool.h>
#include <sys/param.h>
#include <unistd.h>
#include <sched.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/nuttx.h>
#include <nuttx/wdog.h>
#include <nuttx/sched_note.h>

#include "clock/clock.h"
#include "hrtimer/hrtimer.h"
#include "sched/sched.h"
#include "wdog/wdog.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_SCHED_CRITMONITOR_MAXTIME_WDOG
#  define CONFIG_SCHED_CRITMONITOR_MAXTIME_WDOG 0
#endif

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_WDOG > 0
#  define CALL_FUNC(func, arg) \
     do \
       { \
         clock_t start; \
         clock_t elapsed; \
         sched_note_wdog_enter(func, (FAR void *)arg); \
         start = perf_gettime(); \
         func(arg); \
         elapsed = perf_gettime() - start; \
         sched_note_wdog_leave(func, (FAR void *)arg); \
         if (elapsed > CONFIG_SCHED_CRITMONITOR_MAXTIME_WDOG) \
           { \
             CRITMONITOR_PANIC("WDOG %p, %s IRQ, execute too long %ju\n", \
                               func, up_interrupt_context() ? \
                               "IN" : "NOT", (uintmax_t)elapsed); \
           } \
       } \
     while (0)
#else
#  define CALL_FUNC(func, arg) \
      do \
        { \
          sched_note_wdog_enter(func, (FAR void *)arg); \
          func(arg); \
          sched_note_wdog_leave(func, (FAR void *)arg); \
        } \
      while (0)

#endif

#define wdparm_to_ptr(type, arg) ((type)arg)
#define ptr_to_wdparm(ptr)       wdparm_to_ptr(wdparm_t, ptr)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CLOCK_ADJTIME_SOFT
/****************************************************************************
 * Name: wd_clock2nsec
 *
 * Description:
 *   The system time (ns) at which the clock of a wait reaches its time.
 *
 ****************************************************************************/

static uint64_t wd_clock2nsec(uint8_t wclock, int64_t wtime)
{
  return wclock == WDOG_CLOCK_REALTIME ? clock_realtime2nsec(wtime) :
                                        clock_slewtime2nsec(wtime);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wd_start_abstick_internal
 *
 * Description:
 *   This function adds a watchdog timer to the active timer queue.  The
 *   specified watchdog function at 'wdentry' will be called from the
 *   interrupt level after the specified number of ticks has reached.
 *   Watchdog timers may be started from the interrupt level.
 *
 *   Watchdog timers execute in the address environment that was in effect
 *   when wd_start() is called.
 *
 *   Watchdog timers execute only once.
 *
 *   To replace either the timeout delay or the function to be executed,
 *   call wd_start again with the same wdog; only the most recent wdStart()
 *   on a given watchdog ID has any effect.
 *
 * Input Parameters:
 *   wdog     - Watchdog ID
 *   ticks    - Absolute time in clock ticks
 *   wdentry  - Function to call on timeout
 *   arg      - Parameter to pass to wdentry.
 *
 *   NOTE:  The parameter must be of type wdparm_t.
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is return to
 *   indicate the nature of any failure.
 *
 * Assumptions:
 *   The wdog and wdentry is not NULL.
 *   The watchdog routine runs in the context of the timer interrupt handler
 *   and is subject to all ISR restrictions.
 *
 ****************************************************************************/

int wd_start_abstick_internal(FAR struct wdog_s *wdog, uint64_t nsec,
                                wdentry_t wdentry, wdparm_t arg)
{
  bool       reassess = false;
  irqstate_t flags    = enter_critical_section();

  DEBUGASSERT(wdog && wdentry);

  /* If the wdog is already active, remove it from the wdog queue first. */

  if (hrtimer_is_pending(&wdog->timer))
    {
      reassess = hrtimer_queue_remove(&g_wdqueue, &wdog->timer);
    }

  /* Populate wdog fields.  The user callback (wdentry_t) is stored
   * directly in timer.func, reusing the hrtimer's func field.  This
   * is safe because the wdog queue is only processed by wd_timer(),
   * which casts it back to wdentry_t before invoking.
   */

  wdog->arg     = arg;
#ifdef CONFIG_PIC
  up_getpicbase(&wdog->picbase);
#endif
#ifdef CLOCK_ADJTIME_SOFT
  wdog->wclock  = WDOG_CLOCK_SYSTEM;
#endif

  wdog->timer.func    = (hrtimer_entry_t)wdentry;
  wdog->timer.expired = nsec;

  reassess |= hrtimer_queue_insert(&g_wdqueue, &wdog->timer);

  /* Re-arm the driver hrtimer if the queue head changed and we are
   * not currently inside wd_timer() processing (in which case wd_timer()
   * will return the correct next delay itself).
   */

  if (reassess && !wd_in_callback())
    {
      hrtimer_start_absolute(&g_wdtimer, wd_timer,
                             hrtimer_queue_first(&g_wdqueue)->expired);
    }

  leave_critical_section(flags);

  sched_note_wdog_start(wdentry, (FAR void *)(uintptr_t)nsec);

  return OK;
}

#ifdef CLOCK_ADJTIME_SOFT
/****************************************************************************
 * Name: wd_start_clock
 ****************************************************************************/

int wd_start_clock(FAR struct wdog_s *wdog, uint8_t wclock, int64_t wtime,
                   wdentry_t wdentry, wdparm_t arg)
{
  irqstate_t flags;
  uint64_t nsec;
  int ret;

  if (wdog == NULL || wdentry == NULL ||
      (wclock != WDOG_CLOCK_REALTIME && wclock != WDOG_CLOCK_SLEWED))
    {
      return -EINVAL;
    }

  nsec = wd_clock2nsec(wclock, wtime);

  /* wd_timer() must not see the watchdog before it has its clock */

  flags = enter_critical_section();
  ret   = wd_start_abstick_internal(wdog, nsec, wdentry, arg);
  wdog->wclock = wclock;
  wdog->wtime  = wtime;
  leave_critical_section(flags);

  return ret;
}

/****************************************************************************
 * Name: wd_start_realtime
 ****************************************************************************/

int wd_start_realtime(FAR struct wdog_s *wdog,
                      FAR const struct timespec *realtime,
                      wdentry_t wdentry, wdparm_t arg)
{
  const int64_t max = INT64_MAX / 4;
  int64_t wtime;

  /* A time that does not fit in 64 bits of ns is no wait */

  wtime = realtime->tv_sec >= max / NSEC_PER_SEC ? max :
          realtime->tv_sec <= -max / NSEC_PER_SEC ? -max :
          (int64_t)realtime->tv_sec * NSEC_PER_SEC + realtime->tv_nsec;

  return wd_start_clock(wdog, WDOG_CLOCK_REALTIME, wtime, wdentry, arg);
}

/****************************************************************************
 * Name: wd_start_realdelay
 ****************************************************************************/

int wd_start_realdelay(FAR struct wdog_s *wdog, clock_t delay,
                       wdentry_t wdentry, wdparm_t arg)
{
  if ((uint64_t)delay > WDOG_MAX_DELAY)
    {
      return -EINVAL;
    }

  /* The slewed time is read in ns: no tick more, as wd_start() adds */

  return wd_start_clock(wdog, WDOG_CLOCK_SLEWED,
                        clock_slewtime_nsec() + TICK2NSEC((int64_t)delay),
                        wdentry, arg);
}

/****************************************************************************
 * Name: wd_gettime_clock
 ****************************************************************************/

clock_t wd_gettime_clock(FAR struct wdog_s *wdog)
{
  struct timespec ts;
  irqstate_t flags;
  int64_t rest;

  if (wdog == NULL)
    {
      return 0;
    }

  flags = enter_critical_section();
  rest  = hrtimer_gettime(&wdog->timer);
  if (rest > 0 && (wdog->wclock == WDOG_CLOCK_REALTIME ||
                   wdog->wclock == WDOG_CLOCK_SLEWED))
    {
      /* Active: the time of the wait less its clock of now */

      if (wdog->wclock == WDOG_CLOCK_SLEWED)
        {
          rest = wdog->wtime - clock_slewtime_nsec();
        }
      else
        {
          nxclock_gettime(CLOCK_REALTIME, &ts);
          rest = wdog->wtime - (int64_t)clock_time2nsec(&ts);
        }
    }

  leave_critical_section(flags);

  return rest > 0 ? NSEC2TICK((uint64_t)rest) : 0;
}
#endif /* CLOCK_ADJTIME_SOFT */

/****************************************************************************
 * Name: wd_timer
 *
 * Description:
 *   This function is called from the timer interrupt handler to determine
 *   if it is time to execute a watchdog function.  If so, the watchdog
 *   function will be executed in the context of the timer interrupt
 *   handler.
 *
 * Input Parameters:
 *   ticks - If CONFIG_SCHED_TICKLESS is defined then the number of ticks
 *     in the interval that just expired is provided.  Otherwise,
 *     this function is called on each timer interrupt and a value of one
 *     is implicit.
 *
 * Returned Value:
 *   If CONFIG_SCHED_TICKLESS is defined then the number of ticks for the
 *   next delay is provided (CLOCK_MAX if no delay). Otherwise, this function
 *   has no returned value.
 *
 * Assumptions:
 *   Called from interrupt handler logic with interrupts disabled.
 *
 ****************************************************************************/

uint64_t wd_timer(FAR const struct hrtimer_s *timer, uint64_t expired)
{
  wdentry_t          func;
  wdparm_t            arg;
  FAR struct wdog_s *wdog;
  uint64_t   next_expired = expired;
  irqstate_t        flags = enter_critical_section();
  FAR hrtimer_t    *first = hrtimer_queue_first(&g_wdqueue);

  /* wd_in_callback() below distinguishes the in-progress processing
   * through the hrtimer running slot, so wd_start()/wd_cancel() called
   * from the callbacks skip re-arming the driver hrtimer: wd_timer()
   * computes and returns the next delay itself.
   */

  /* Process all watchdog timers that have expired.  The queue may be
   * empty, in which case hrtimer_queue_first() returns NULL.
   */

  for (; first != NULL; first = hrtimer_queue_first(&g_wdqueue))
    {
      if (!HRTIMER_TIME_BEFORE_EQ(first->expired, expired))
        {
          next_expired = first->expired;
          break;
        }

      wdog = container_of(first, struct wdog_s, timer);
      func = (wdentry_t)first->func;
      arg  = wdog->arg;

      hrtimer_queue_remove(&g_wdqueue, first);

#ifdef CLOCK_ADJTIME_SOFT
      /* A wait on CLOCK_REALTIME ends when its clock reaches its time, not
       * earlier: the clock was set back, or it runs slower than when the
       * wait started.  Then start it again for the rest.
       */

      if (wdog->wclock != WDOG_CLOCK_SYSTEM)
        {
          uint64_t at = wd_clock2nsec(wdog->wclock, wdog->wtime);

          if (HRTIMER_TIME_BEFORE(expired, at))
            {
              first->func    = (hrtimer_entry_t)func;
              first->expired = at;
              hrtimer_queue_insert(&g_wdqueue, first);
              continue;
            }
        }
#endif

#ifdef CONFIG_PIC
      up_setpicbase(wdog->picbase);
#endif

      /* Invoke the user callback with critical-sections. */

      CALL_FUNC(func, arg);
    }

  leave_critical_section(flags);

  return next_expired - expired <= HRTIMER_MAX_DELAY ?
         next_expired - expired : HRTIMER_MAX_DELAY;
}
