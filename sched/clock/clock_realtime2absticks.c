/****************************************************************************
 * sched/clock/clock_realtime2absticks.c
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

#include <stdbool.h>
#include <stdint.h>
#include <time.h>
#include <errno.h>
#include <nuttx/debug.h>
#include <nuttx/spinlock.h>
#include "clock/clock.h"

#ifdef CLOCK_ADJTIME_SOFT

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The range of the times that the conversion takes, so that no sum
 * overflows (about 73 years either way of the epoch: more is no wait)
 */

#define CLOCK_WAIT_MAX (INT64_MAX / 4)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: clock_wait_clamp
 ****************************************************************************/

static int64_t clock_wait_clamp(int64_t t)
{
  return t > CLOCK_WAIT_MAX ? CLOCK_WAIT_MAX :
         t < -CLOCK_WAIT_MAX ? -CLOCK_WAIT_MAX : t;
}

/****************************************************************************
 * Name: clock_wait_slew
 *
 * Description:
 *   The software slew of now (system time in ns).  The caller holds
 *   g_basetime_lock.
 *
 ****************************************************************************/

static int64_t clock_wait_slew(int64_t now)
{
  FAR struct clock_slew_s *s = &g_clock_slew;

  return clock_slew_ns(now, s->start, s->end, s->rate, s->freq);
}

/****************************************************************************
 * Name: clock_wait_inverse
 *
 * Description:
 *   The first system time r (ns) with r + slew(r) >= x.  The slew rate is
 *   the rate of adjtime() (CONFIG_CLOCK_ADJTIME_SLEWLIMIT_PPM, 500 ppm by
 *   default) plus the frequency (500 ppm at most).  So each step
 *   r += x - (r + slew(r)) makes the error about 1000 times smaller: from
 *   2^61 ns, eight steps reach 1 ns.  Steps of 1 ns after them make sure
 *   that r is not too early.  With a much larger slew limit the steps can
 *   end before r is exact: then the check of the clock at the expiry of
 *   the wait (wd_timer()) keeps it from ending early.  The caller holds
 *   g_basetime_lock.
 *
 ****************************************************************************/

static int64_t clock_wait_inverse(int64_t x)
{
  int64_t r = x;
  int64_t v;
  int i;

  for (i = 0; i < 8; i++)
    {
      v = r + clock_wait_slew(r);
      if (v == x)
        {
          return r;
        }

      r += x - v;
    }

  for (i = 0; i < 8 && r + clock_wait_slew(r) < x; i++)
    {
      r++;
    }

  return r;
}

/****************************************************************************
 * Name: clock_wait2nsec
 *
 * Description:
 *   The system time (ns) at which the time base + system time + slew
 *   reaches t.  realtime: the base is the base time of CLOCK_REALTIME, else
 *   the slew of the past (the slewed time).
 *
 ****************************************************************************/

static uint64_t clock_wait2nsec(int64_t t, bool realtime)
{
  irqstate_t flags;
  int64_t base;
  int64_t r;

  flags = spin_lock_irqsave(&g_basetime_lock);
  if (realtime)
    {
      base = (int64_t)g_basetime.tv_sec * NSEC_PER_SEC + g_basetime.tv_nsec;
    }
  else
    {
      base = g_clock_slewsum;
    }

  r = clock_wait_inverse(clock_wait_clamp(t) - clock_wait_clamp(base));
  spin_unlock_irqrestore(&g_basetime_lock, flags);

  return r > 0 ? (uint64_t)r : 0;
}
#endif /* CLOCK_ADJTIME_SOFT */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CLOCK_ADJTIME_SOFT
/****************************************************************************
 * Name: clock_slewtime_nsec
 ****************************************************************************/

int64_t clock_slewtime_nsec(void)
{
  struct timespec ts;
  irqstate_t flags;
  int64_t now;

#ifdef CONFIG_RTC_HIRES
  clock_systime_timespec(&ts);
  flags = spin_lock_irqsave(&g_basetime_lock);
#else
  flags = spin_lock_irqsave(&g_basetime_lock);
  clock_systime_timespec(&ts);
#endif

  now  = clock_time2nsec(&ts);
  now += g_clock_slewsum + clock_wait_slew(now);
  spin_unlock_irqrestore(&g_basetime_lock, flags);

  return now;
}

/****************************************************************************
 * Name: clock_realtime2nsec
 ****************************************************************************/

uint64_t clock_realtime2nsec(int64_t t)
{
  return clock_wait2nsec(t, true);
}

/****************************************************************************
 * Name: clock_slewtime2nsec
 ****************************************************************************/

uint64_t clock_slewtime2nsec(int64_t t)
{
  return clock_wait2nsec(t, false);
}
#endif /* CLOCK_ADJTIME_SOFT */

/****************************************************************************
 * Name: clock_realtime2absticks
 *
 * Description:
 *   Convert real time to monotonic ticks.
 *
 * Input Parameters:
 *   mono - Return the converted time here.
 *   abstime - Convert this absolute time to ticks
 *
 * Returned Value:
 *   OK (0) on success; a negated errno value on failure.
 *
 * Assumptions:
 *   Interrupts should be disabled so that the time is not changing during
 *   the calculation
 *
 ****************************************************************************/

int clock_realtime2absticks(FAR const struct timespec *reltime,
                            FAR clock_t *absticks)
{
#ifdef CLOCK_ADJTIME_SOFT
  int64_t t;

  /* The tick at which CLOCK_REALTIME reaches the time, rounded up: the
   * exact inverse of the software slew of now.
   */

  t = reltime->tv_sec >= CLOCK_WAIT_MAX / NSEC_PER_SEC ? CLOCK_WAIT_MAX :
      reltime->tv_sec <= -CLOCK_WAIT_MAX / NSEC_PER_SEC ? -CLOCK_WAIT_MAX :
      (int64_t)reltime->tv_sec * NSEC_PER_SEC + reltime->tv_nsec;

  *absticks = NSEC2TICK(clock_realtime2nsec(t));

  return OK;
#elif !defined(CONFIG_CLOCK_TIMEKEEPING)
  struct timespec mono;

  clock_timespec_subtract(reltime, &g_basetime, &mono);
  *absticks = clock_time2ticks(&mono);

  return OK;
#else
  return -ENOSYS;
#endif
}
