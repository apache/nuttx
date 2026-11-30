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

  /* Mark callback processing in progress on this CPU.  wd_start()/
   * wd_cancel() called from the callbacks below check this via
   * wd_in_callback() and skip re-arming the driver hrtimer since
   * wd_timer() computes and returns the next delay itself.
   */

  g_wdtimernested = true;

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

#ifdef CONFIG_PIC
      up_setpicbase(wdog->picbase);
#endif

      /* Invoke the user callback with critical-sections. */

      CALL_FUNC(func, arg);
    }

  /* Callback processing finished, clear the in-callback marker. */

  g_wdtimernested = false;

  leave_critical_section(flags);

  return next_expired - expired <= HRTIMER_MAX_DELAY ?
         next_expired - expired : HRTIMER_MAX_DELAY;
}
