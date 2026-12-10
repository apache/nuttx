/****************************************************************************
 * sched/clock/clock_gettime.c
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

#include <stdint.h>
#include <time.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/fs/fs.h>
#include <nuttx/nuttx.h>
#include <nuttx/arch.h>
#include <nuttx/sched.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/ptp_clock.h>

#include "clock/clock.h"
#include "sched/sched.h"
#ifdef CONFIG_CLOCK_TIMEKEEPING
#  include "clock/clock_timekeeping.h"
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
static clock_t clock_process_runtime(FAR struct tcb_s *tcb)
{
# ifdef HAVE_GROUP_MEMBERS
  FAR struct task_group_s *group;
  FAR sq_entry_t *curr;
  clock_t runtime;
  irqstate_t flags;

  group = tcb->group;

  /* The threads that left the group count too */

  flags = spin_lock_irqsave(&group->tg_lock);
  runtime = group->tg_run_time;
  sq_for_every(&group->tg_members, curr)
    {
      tcb = container_of(curr, struct tcb_s, member);

      runtime += nxsched_critmon_runtime(tcb);
    }

  spin_unlock_irqrestore(&group->tg_lock, flags);
  return runtime;
# else  /* HAVE_GROUP_MEMBERS */
  return nxsched_critmon_runtime(tcb);
# endif /* HAVE_GROUP_MEMBERS */
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifndef CONFIG_CLOCK_TIMEKEEPING
/****************************************************************************
 * Name: clock_basetime_lock
 ****************************************************************************/

irqstate_t clock_basetime_lock(FAR struct timespec *ts)
{
  irqstate_t flags;

#ifdef CONFIG_RTC_HIRES
  /* clock_systime_timespec() takes g_basetime_lock: read it before */

  clock_systime_timespec(ts);
  flags = spin_lock_irqsave(&g_basetime_lock);
#else
  flags = spin_lock_irqsave(&g_basetime_lock);
  clock_systime_timespec(ts);
#endif

  return flags;
}
#endif

/****************************************************************************
 * Name: nxclock_gettime
 *
 * Description:
 *   Get the current value of the specified time clock.
 *
 ****************************************************************************/

int nxclock_gettime(clockid_t clock_id, FAR struct timespec *tp)
{
  struct timespec ts;
  int ret = 0;

  if (tp == NULL)
    {
      return -EINVAL;
    }

  /* Get the time into ts, and write tp only at the end, with no lock held:
   * tp can be a bad address of the caller.
   */

  if (clock_id == CLOCK_MONOTONIC || clock_id == CLOCK_BOOTTIME)
    {
      /* The time elapsed since the timer was initialized at power on
       * reset.  Must be a live read: the sched tick counter is frozen
       * while no timeout is armed on SCHED_TICKLESS.
       */

      clock_systime_timespec(&ts);

#ifndef CONFIG_CLOCK_TIMEKEEPING
      {
        irqstate_t flags;

        flags = spin_lock_irqsave(&g_basetime_lock);
        clock_timespec_add(&g_monotonic_basetime, &ts, &ts);
        spin_unlock_irqrestore(&g_basetime_lock, flags);
      }
#endif
    }
  else if (clock_id == CLOCK_REALTIME)
    {
#ifndef CONFIG_CLOCK_TIMEKEEPING
      irqstate_t flags;

      /* Add the base time to the system time.  The base time is the
       * time-of-day setting.  When added to the elapsed time since the
       * time-of-day was last set, this gives us the current time.  With the
       * software slew of adjtime(), add the slew up to now as well.
       */

      flags = clock_basetime_lock(&ts);
      clock_slew_realtime(&ts);
      spin_unlock_irqrestore(&g_basetime_lock, flags);
#else
      clock_timekeeping_get_wall_time(&ts);
#endif
    }
#ifdef CONFIG_PTP_CLOCK
  else if ((clock_id & CLOCK_MASK) == CLOCK_FD)
    {
      FAR struct file *filep;

      ret = ptp_clockid_to_filep(clock_id, &filep);
      if (ret < 0)
        {
          return ret;
        }

      ret = file_ioctl(filep, PTP_CLOCK_GETTIME, &ts);
      file_put(filep);
    }
#endif
  else
    {
#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
      clockid_t clock_type = clock_id & CLOCK_MASK;
      pid_t pid = clock_id >> CLOCK_SHIFT;
      FAR struct tcb_s *tcb;

      if (pid == 0)
        {
          tcb = this_task();
        }
      else
        {
          tcb = nxsched_get_tcb(pid);
        }

      if (tcb)
        {
          if (clock_type == CLOCK_PROCESS_CPUTIME_ID)
            {
              perf_convert(clock_process_runtime(tcb), &ts);
            }
          else if (clock_type == CLOCK_THREAD_CPUTIME_ID)
            {
              perf_convert(nxsched_critmon_runtime(tcb), &ts);
            }
          else
            {
              ret = -EINVAL;
            }
        }
      else
        {
          ret = -EINVAL;
        }

      if (pid != 0)
        {
          nxsched_put_tcb(tcb);
        }
#else
      ret = -EINVAL;
#endif
    }

  if (ret >= 0)
    {
      *tp = ts;
    }

  return ret;
}

/****************************************************************************
 * Name: clock_gettime
 *
 * Description:
 *   Clock Functions based on POSIX APIs
 *
 *   CLOCK_MONOTONIC is an optional under POSIX: "If the Monotonic Clock
 *   option is supported, all implementations shall support a clock_id
 *   of CLOCK_MONOTONIC defined in <time.h>. This clock represents the
 *   monotonic clock for the system. For this clock, the value returned
 *   by clock_gettime() represents the amount of time (in seconds and
 *   nanoseconds) since an unspecified point in the past (for example,
 *   system start-up time, or the Epoch). This point does not change
 *   after system start-up time. The value of the CLOCK_MONOTONIC clock
 *   cannot be set via clock_settime(). This function shall fail if it
 *   is invoked with a clock_id argument of CLOCK_MONOTONIC."
 *
 *   CLOCK_REALTIME - POSIX demands this to be present.  CLOCK_REALTIME
 *   represents the machine's best-guess as to the current wall-clock,
 *   time-of-day time. This means that CLOCK_REALTIME can jump forward and
 *   backward as the system time-of-day clock is changed.
 *
 ****************************************************************************/

int clock_gettime(clockid_t clock_id, FAR struct timespec *tp)
{
  int ret;

  ret = nxclock_gettime(clock_id, tp);
  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return OK;
}
