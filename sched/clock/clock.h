/****************************************************************************
 * sched/clock/clock.h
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

#ifndef __SCHED_CLOCK_CLOCK_H
#define __SCHED_CLOCK_CLOCK_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/percpu.h>
#include <nuttx/clock.h>
#include <nuttx/wdog.h>
#include <nuttx/compiler.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock_type.h>

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef CONFIG_CLOCK_TIMEKEEPING
DECLARE_PER_CPU_BMP(struct timespec, g_basetime);
DECLARE_PER_CPU_BMP(struct timespec, g_monotonic_basetime);
DECLARE_PER_CPU_BMP(spinlock_t, g_basetime_lock);

#  define g_basetime this_cpu_var_bmp(g_basetime)
#  define g_basetime_lock this_cpu_var_bmp(g_basetime_lock)
#endif

/* The software slew of CLOCK_REALTIME (clock_adjtime.c), under
 * g_basetime_lock
 */

#ifdef CLOCK_ADJTIME_SOFT
extern struct clock_slew_s g_clock_slew;
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: clock_delay_validate
 *
 * Description:
 *   Validate that a delay fits the watchdog.  A delay above
 *   TICK2SEC(WDOG_MAX_DELAY) cannot be expressed as a tick count within
 *   the hrtimer range, and tv_sec * TICK_PER_SEC would overflow.
 *
 * Input Parameters:
 *   ts - Pointer to the timespec to validate.
 *
 * Returned Value:
 *   true if the delay is valid, false otherwise.
 *
 ****************************************************************************/

static inline_function
bool clock_delay_validate(FAR const struct timespec *ts)
{
  DEBUGASSERT(ts);
  return ts->tv_sec < TICK2SEC(WDOG_MAX_DELAY);
}

/****************************************************************************
 * Name: clock_realtime2nsec
 *
 * Description:
 *   Convert an absolute time on the given clock to an absolute expiration
 *   time in nanoseconds, clamped to the current time.
 *
 * Input Parameters:
 *   clockid  - The clock the absolute time belongs to.
 *   abstime  - The absolute time.
 *
 * Returned Value:
 *   The absolute expiration time in nanoseconds.
 *
 ****************************************************************************/

uint64_t clock_realtime2nsec(clockid_t clockid,
                             FAR const struct timespec *abstime);

/****************************************************************************
 * Name: clock_basetime
 *
 * Description:
 *   Get the initial time value from the best source available.
 *
 ****************************************************************************/

int  clock_basetime(FAR struct timespec *tp);

/****************************************************************************
 * Name: clock_initialize
 *
 * Description:
 *   Perform one-time initialization of the timing facilities.
 *
 ****************************************************************************/

void clock_initialize(void);

/****************************************************************************
 * Name: clock_update_sched_ticks
 *
 * Description:
 *   Update the scheduler tick counter to a specific value. This function
 *   directly sets the system tick counter to the given value (rather than
 *   incrementing it), typically used for synchronizing or resetting the
 *   scheduler tick count to a known state.
 *
 * Input Parameters:
 *   ticks - The new value to set for the scheduler tick counter
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void clock_update_sched_ticks(clock_t ticks);

/****************************************************************************
 * Name: clock_increase_sched_ticks
 *
 * Description:
 *   Increment the scheduler tick counter. This function should be called
 *   each time the real-time clock interrupt occurs, indicating the passage
 *   of one or more scheduling ticks.
 *
 * Input Parameters:
 *   ticks - The number of ticks to increment (typically 1)
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void clock_increase_sched_ticks(clock_t ticks);

/****************************************************************************
 * Name: clock_get_sched_ticks
 *
 * Description:
 *   Return the current value of the scheduler tick counter. This counter
 *   only increases while the scheduler is running, and is independent of
 *   the real-time clock.
 *
 * Returned Value:
 *   The current number of scheduler ticks.
 *
 ****************************************************************************/

clock_t clock_get_sched_ticks(void);

#ifndef CONFIG_CLOCK_TIMEKEEPING
/****************************************************************************
 * Name: clock_basetime_lock
 *
 * Description:
 *   Read the system time into ts and take g_basetime_lock, so that the base
 *   time and the software slew of adjtime() do not change between the two.
 *   With CONFIG_RTC_HIRES, clock_systime_timespec() takes g_basetime_lock
 *   itself: then the system time is read before the lock.  Release the
 *   lock with spin_unlock_irqrestore(&g_basetime_lock, flags).
 *
 * Returned Value:
 *   The flags of the lock.
 *
 ****************************************************************************/

irqstate_t clock_basetime_lock(FAR struct timespec *ts);

/****************************************************************************
 * Name: clock_slew_realtime
 *
 * Description:
 *   Convert the system time ts into CLOCK_REALTIME: add the base time and,
 *   with the software slew of adjtime() (CLOCK_ADJTIME_SOFT), the slew at
 *   that time.  The caller holds g_basetime_lock.
 *
 ****************************************************************************/

#  ifdef CLOCK_ADJTIME_SOFT
void clock_slew_realtime(FAR struct timespec *ts);
#  else
#    define clock_slew_realtime(ts) clock_timespec_add(&g_basetime, ts, ts)
#  endif

/****************************************************************************
 * Name: clock_slew_settime
 *
 * Description:
 *   CLOCK_REALTIME was set (the new base time is in g_basetime): end the
 *   adjtime() slew at the system time now (ns), keep the frequency offset,
 *   and mark the clock not synchronized, as Linux does.  Without the
 *   software slew it does nothing.  The caller holds g_basetime_lock.
 *
 ****************************************************************************/

#  ifdef CLOCK_ADJTIME_SOFT
void clock_slew_settime(int64_t now);
#  else
#    define clock_slew_settime(now)
#  endif
#endif /* !CONFIG_CLOCK_TIMEKEEPING */

#ifdef CONFIG_SCHED_CPULOAD_SYSCLK

/****************************************************************************
 * Name: cpuload_init
 *
 * Description:
 *   Initialize the CPU load measurement logic.
 *
 ****************************************************************************/

void cpuload_init(void);
#endif

#endif /* __SCHED_CLOCK_CLOCK_H */
