/****************************************************************************
 * sched/wdog/wd_gettime.c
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

#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/wdog.h>

#include "clock/clock.h"
#include "wdog/wdog.h"

#ifdef CLOCK_ADJTIME_SOFT

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wd_gettime_clock
 *
 * Description:
 *   The time remaining before an active watchdog of wd_start_clock()
 *   expires, on the clock of its wait: the time of the wait less the clock
 *   of now.
 *
 * Input Parameters:
 *   wdog  - watchdog ID
 *   delay - The time remaining on the system time, in ticks
 *
 * Returned Value:
 *   The time in ticks of the clock of the wait, rounded up; zero if the
 *   clock has reached the time.  delay if the watchdog does not wait on
 *   CLOCK_REALTIME any more.
 *
 ****************************************************************************/

static clock_t wd_gettime_clock(FAR const struct wdog_s *wdog, clock_t delay)
{
  struct timespec ts;
  irqstate_t flags = enter_critical_section();
  int64_t rest;

  if (wdog->wclock != WDOG_CLOCK_SYSTEM)
    {
      if (wdog->wclock == WDOG_CLOCK_SLEWED)
        {
          rest = wdog->wtime - clock_slewtime_nsec();
        }
      else
        {
          nxclock_gettime(CLOCK_REALTIME, &ts);
          rest = wdog->wtime - clock_wait_nsec(&ts);
        }

      delay = rest > 0 ? NSEC2TICK(rest) : 0;
    }

  leave_critical_section(flags);
  return delay;
}

#endif /* CLOCK_ADJTIME_SOFT */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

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

clock_t wd_gettime(FAR const struct wdog_s *wdog)
{
  uint64_t expired;
  uint64_t now;
  clock_t  delay = 0;

  if (wdog != NULL)
    {
      expired = wd_expired(wdog);
      now     = clock_systime_nsec();
      delay   = HRTIMER_TIME_BEFORE(now, expired) ?
                NSEC2TICK(expired - now) : 0;

#ifdef CLOCK_ADJTIME_SOFT
      /* A wait on CLOCK_REALTIME: the time remaining on its own clock */

      if (delay > 0 && wdog->wclock != WDOG_CLOCK_SYSTEM)
        {
          delay = wd_gettime_clock(wdog, delay);
        }
#endif
    }

  return delay;
}
