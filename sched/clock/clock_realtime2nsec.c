/****************************************************************************
 * sched/clock/clock_realtime2nsec.c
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

#include <nuttx/clock.h>
#include <nuttx/hrtimer.h>

#include "clock/clock.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: clock_realtime2nsec
 *
 * Description:
 *   Convert an absolute time on the given clock to an absolute expiration
 *   time in nanoseconds, clamped to the current time.
 *
 ****************************************************************************/

uint64_t clock_realtime2nsec(clockid_t clockid,
                             FAR const struct timespec *abstime)
{
  uint64_t now;
  uint64_t expected;

  if (clockid == CLOCK_REALTIME)
    {
      struct timespec rt;

      /* Read CLOCK_REALTIME (with the software slew of adjtime() up to
       * now) before the system time: then the wait does not end before
       * CLOCK_REALTIME reaches abstime.  A slew that runs until the time
       * comes moves that time by at most its rate (for example 500 ppm:
       * 0.5 ms per second of wait).
       */

      nxclock_gettime(CLOCK_REALTIME, &rt);
      now = clock_systime_nsec();
      clock_timespec_subtract(abstime, &rt, &rt);
      expected = clock_time2nsec(&rt) + now;
    }
  else
    {
      now = clock_systime_nsec();
      DEBUGASSERT(abstime->tv_sec >= 0);
      expected = clock_time2nsec(abstime);
      expected = HRTIMER_TIME_BEFORE(now, expected) ? expected : now;
    }

  return expected;
}
