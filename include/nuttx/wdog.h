/****************************************************************************
 * include/nuttx/wdog.h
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

#ifndef __INCLUDE_NUTTX_WDOG_H
#define __INCLUDE_NUTTX_WDOG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/list_type.h>
#include <nuttx/compiler.h>
#include <nuttx/clock.h>
#include <nuttx/hrtimer.h>
#include <nuttx/list.h>
#include <errno.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define WDOG_ISACTIVE(w)   ((w)->timer.func != NULL)

/* The wdog delay is limited to the maximum time span the hrtimer can
 * represent: HRTIMER_MAX_DELAY (2^62 nanoseconds) converted to ticks.
 * Any request beyond that is rejected with -EINVAL at wd_start() /
 * wd_start_next().
 */

#define WDOG_MAX_DELAY     (HRTIMER_MAX_DELAY / NSEC_PER_TICK)

/* The clock of a wait on CLOCK_REALTIME (struct wdog_s, wd_start_clock()):
 * the watchdog expires when that clock reaches the time of the wait, not
 * earlier.  WDOG_CLOCK_REALTIME is CLOCK_REALTIME (absolute waits);
 * WDOG_CLOCK_SLEWED is the system time with the slew of CLOCK_REALTIME
 * (adjtime(), clock_adjtime()) but without its sets (clock_settime()):
 * relative waits on CLOCK_REALTIME.  WDOG_CLOCK_SYSTEM is the system time
 * (all other watchdogs).
 */

#define WDOG_CLOCK_SYSTEM   0
#define WDOG_CLOCK_REALTIME 1
#define WDOG_CLOCK_SLEWED   2

/****************************************************************************
 * Public Type Declarations
 ****************************************************************************/

/* The arguments are passed as scalar wdparm_t values.  For systems where
 * the sizeof(pointer) < sizeof(uint32_t), the following union defines the
 * alignment of the pointer within the uint32_t.  For example, the SDCC
 * MCS51 general pointer is 24-bits, but uint32_t is 32-bits (of course).
 *
 * We always have sizeof(pointer) <= sizeof(uintptr_t) by definition.
 */

#if UINTPTR_MAX >= UINT32_MAX
typedef uintptr_t wdparm_t;
#else
typedef uint32_t  wdparm_t;
#endif

/* This is the form of the function that is called when the
 * watchdog function expires.
 */

typedef CODE void (*wdentry_t)(wdparm_t arg);

/* Support a doubly linked list of watchdog timers */

struct wdog_s
{
  struct hrtimer_s timer;   /* Embedded high-resolution timer; func stores
                             * the user callback (wdentry_t) cast to
                             * hrtimer_entry_t; expired stores the absolute
                             * expiration time in nanoseconds */
  wdparm_t         arg;     /* Callback argument */
#ifdef CONFIG_PIC
  FAR void        *picbase; /* PIC base address */
#endif
#ifdef CLOCK_ADJTIME_SOFT
  int64_t          wtime;   /* Time of a wait on CLOCK_REALTIME (ns) */
  uint8_t          wclock;  /* The clock of wtime: WDOG_CLOCK_* */
#endif
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: wd_start_abstick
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
 *   The wdog and wdentry should not be NULL.
 *   The watchdog routine runs in the context of the timer interrupt handler
 *   and is subject to all ISR restrictions.
 *
 ****************************************************************************/

int wd_start_abstick_internal(FAR struct wdog_s *wdog, uint64_t nsec,
                              wdentry_t wdentry, wdparm_t arg);

static inline_function
int wd_start_abstick(FAR struct wdog_s *wdog, clock_t ticks,
                     wdentry_t wdentry, wdparm_t arg)
{
  return wdog && wdentry ?
         wd_start_abstick_internal(wdog, TICK2NSEC((uint64_t)ticks),
                                   wdentry, arg) :
         -EINVAL;
}

/****************************************************************************
 * Name: wd_start
 *
 * Description:
 *   This function adds a watchdog timer to the active timer queue.  The
 *   specified watchdog function at 'wdentry' will be called from the
 *   interrupt level after the specified number of ticks has elapsed.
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
 *   delay    - Delay count in clock ticks
 *   wdentry  - Function to call on timeout
 *   arg      - Parameter to pass to wdentry
 *
 *   NOTE:  The parameter must be of type wdparm_t.
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is return to
 *   indicate the nature of any failure.
 *
 * Assumptions:
 *   The watchdog routine runs in the context of the timer interrupt handler
 *   and is subject to all ISR restrictions.
 *
 ****************************************************************************/

static inline_function
int wd_start(FAR struct wdog_s *wdog, clock_t delay,
             wdentry_t wdentry, wdparm_t arg)
{
  /* Ensure delay is within the range the wdog can handle. */

  return (uint64_t)delay <= WDOG_MAX_DELAY ?
         wd_start_abstick(wdog, clock_delay2abstick(delay), wdentry, arg) :
         -EINVAL;
}

/****************************************************************************
 * Name: wd_start_abstime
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
 *   abstime  - Absolute time with struct timespec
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
 *   The watchdog routine runs in the context of the timer interrupt handler
 *   and is subject to all ISR restrictions.
 *
 ****************************************************************************/

#define wd_start_abstime(wdog, abstime, wdentry, arg) \
        wd_start_abstick(wdog, clock_time2ticks(abstime), wdentry, arg)

/****************************************************************************
 * Name: wd_start_realtime
 *
 * Description:
 *   This function adds a watchdog timer to the active timer queue.  The
 *   specified watchdog function at 'wdentry' will be called from the
 *   interrupt level when CLOCK_REALTIME has reached the specified time.
 *   With the software slew of adjtime() (CLOCK_ADJTIME_SOFT), not earlier:
 *   a slew or a set of CLOCK_REALTIME during the wait does not end it
 *   early (wd_start_clock()).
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
 *   realtime - Realtime with struct timespec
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
 *   The watchdog routine runs in the context of the timer interrupt handler
 *   and is subject to all ISR restrictions.
 *
 ****************************************************************************/

#ifndef CLOCK_ADJTIME_SOFT
static inline_function
int wd_start_realtime(FAR struct wdog_s *wdog,
                      FAR const struct timespec *realtime,
                      wdentry_t wdentry,
                      wdparm_t arg)
{
#ifdef CONFIG_CLOCK_TIMEKEEPING
  irqstate_t flags;
  clock_t ticks;
  int ret;

  flags = irq_save();
  clock_abstime2ticks(CLOCK_REALTIME, realtime, &ticks);
  ret = wd_start(wdog, ticks, wdentry, arg);
  irq_restore(flags);

  return ret;
#else
  clock_t absticks;

  clock_realtime2absticks(realtime, &absticks);
  return wd_start_abstick(wdog, absticks, wdentry, arg);
#endif
}

#  define wd_start_realdelay(wdog, delay, wdentry, arg) \
          wd_start(wdog, delay, wdentry, arg)
#else
int wd_start_realtime(FAR struct wdog_s *wdog,
                      FAR const struct timespec *realtime,
                      wdentry_t wdentry, wdparm_t arg);

/****************************************************************************
 * Name: wd_start_realdelay
 *
 * Description:
 *   Start a watchdog that expires after delay ticks of CLOCK_REALTIME: at
 *   the rate of CLOCK_REALTIME (the slew of adjtime() and clock_adjtime()),
 *   but a set of CLOCK_REALTIME (clock_settime()) does not move it.  This
 *   is the time of a relative wait on CLOCK_REALTIME (nanosleep(), a
 *   relative CLOCK_REALTIME timer).  Without a slew it is wd_start().
 *
 * Input Parameters:
 *   wdog     - Watchdog ID
 *   delay    - Delay in clock ticks
 *   wdentry  - Function to call on timeout
 *   arg      - Parameter to pass to wdentry
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is return to
 *   indicate the nature of any failure.
 *
 ****************************************************************************/

int wd_start_realdelay(FAR struct wdog_s *wdog, clock_t delay,
                       wdentry_t wdentry, wdparm_t arg);

/****************************************************************************
 * Name: wd_start_clock
 *
 * Description:
 *   Start a watchdog that expires when the clock wclock
 *   (WDOG_CLOCK_REALTIME or WDOG_CLOCK_SLEWED) reaches the time wtime (ns),
 *   not earlier.  The
 *   watchdog converts the time into the system time with the clock of now,
 *   and when it expires it checks the clock again: if the clock was set
 *   back or runs slower than before, it starts again for the rest.
 *   wd_start_realtime() and wd_start_realdelay() use it; a periodic
 *   timer uses it to keep the period on the clock of its first expiration.
 *
 * Input Parameters:
 *   wdog     - Watchdog ID
 *   wclock   - WDOG_CLOCK_REALTIME or WDOG_CLOCK_SLEWED
 *   wtime    - The time on that clock (ns)
 *   wdentry  - Function to call on timeout
 *   arg      - Parameter to pass to wdentry
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is return to
 *   indicate the nature of any failure.
 *
 ****************************************************************************/

int wd_start_clock(FAR struct wdog_s *wdog, uint8_t wclock, int64_t wtime,
                   wdentry_t wdentry, wdparm_t arg);

/****************************************************************************
 * Name: wd_gettime_clock
 *
 * Description:
 *   The time remaining before a watchdog of wd_start_clock() expires, on
 *   the clock of its wait (the time of the wait less the clock of now), not
 *   on the system time.  wd_gettime() uses it for such a watchdog.
 *
 * Input Parameters:
 *   wdog - watchdog ID
 *
 * Returned Value:
 *   The time in ticks of the clock of the wait, rounded down.  Zero if the
 *   watchdog is not active or its clock has reached the time.
 *
 ****************************************************************************/

clock_t wd_gettime_clock(FAR struct wdog_s *wdog);
#endif

/****************************************************************************
 * Name: wd_start_next
 *
 * Description:
 *   This function restart watchdog timer based on the last expiration time.
 *   It can be used to implement a periodic watchdog timer. E.g, Call this
 *   function instead of wd_start in the watchdog callback to restart the
 *   next timer for better timing accuracy.
 *   Note that calling this function outside the watchdog callback requires
 *   the wdog->expired being set.
 *
 * Input Parameters:
 *   wdog     - Pointer of the periodic watchdog.
 *   delay    - Positive delay in system ticks.
 *   wdentry  - Function to call on timeout.
 *   arg      - Parameter to pass to wdentry.
 *
 *   NOTE:  The parameter must be of type wdparm_t.
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is return to
 *   indicate the nature of any failure.
 *
 * Assumptions:
 *   The watchdog routine runs in the context of the timer interrupt handler
 *   and is subject to all ISR restrictions.
 *
 ****************************************************************************/

static inline_function
int wd_start_next(FAR struct wdog_s *wdog, clock_t delay,
                  wdentry_t wdentry, wdparm_t arg)
{
  /* Ensure delay is within the range the wdog can handle. */

  return delay <= WDOG_MAX_DELAY && wdog && wdentry ?
         wd_start_abstick_internal(wdog,
                          wdog->timer.expired + TICK2NSEC((uint64_t)delay),
                          wdentry, arg) : -EINVAL;
}

/****************************************************************************
 * Name: wd_cancel
 *
 * Description:
 *   This function cancels a currently running watchdog timer. Watchdog
 *   timers may be cancelled from the interrupt level.
 *
 * Input Parameters:
 *   wdog - ID of the watchdog to cancel.
 *
 * Returned Value:
 *   Zero (OK) is returned on success;  A negated errno value is returned to
 *   indicate the nature of any failure.
 *
 * Assumptions:
 *   The wdog is not NULL.
 *
 ****************************************************************************/

int wd_cancel_internal(FAR struct wdog_s *wdog);

static inline_function int wd_cancel(FAR struct wdog_s *wdog)
{
  return wdog ? wd_cancel_internal(wdog) : -EINVAL;
}

/****************************************************************************
 * Name: wd_gettime
 *
 * Description:
 *   This function returns the time remaining before the specified watchdog
 *   timer expires.
 *
 * Input Parameters:
 *   wdog - watchdog ID
 *
 * Returned Value:
 *   The time in system ticks remaining until the watchdog time expires.
 *   Zero means either that wdog is not valid or that the wdog has already
 *   expired.
 *
 ****************************************************************************/

static inline_function clock_t wd_gettime(FAR struct wdog_s *wdog)
{
#ifdef CLOCK_ADJTIME_SOFT
  /* A wait on CLOCK_REALTIME: the time remaining on its own clock */

  if (wdog != NULL && wdog->wclock != WDOG_CLOCK_SYSTEM)
    {
      return wd_gettime_clock(wdog);
    }
#endif

  return wdog ? NSEC2TICK(hrtimer_gettime(&wdog->timer)) : 0;
}

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_WDOG_H */
