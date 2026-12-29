/****************************************************************************
 * sched/timer/timer_settime.c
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

#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>
#include <string.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/irq.h>

#include "clock/clock.h"
#include "signal/signal.h"
#include "timer/timer.h"

#ifndef CONFIG_DISABLE_POSIX_TIMERS

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The shortest time from an expiration of a periodic timer that is behind
 * to its next one (timer_restart())
 */

#define TIMER_POLL_TICKS (MSEC2TICK(1) > 0 ? MSEC2TICK(1) : 1)

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static inline bool timer_signotify(FAR struct posix_timer_s *timer);
static inline void timer_restart(FAR struct posix_timer_s *timer,
                                 wdparm_t itimer, bool notified);
static void timer_timeout(wdparm_t itimer);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: timer_overrun
 *
 * Description:
 *   Count n more overruns of the timer, up to DELAYTIMER_MAX (INT_MAX).
 *   pt_overrun is an int from 0 to DELAYTIMER_MAX, so the difference below
 *   cannot overflow: the count stays at the limit.
 *
 ****************************************************************************/

static inline void timer_overrun(FAR struct posix_timer_s *timer, clock_t n)
{
  if (n >= (clock_t)(DELAYTIMER_MAX - timer->pt_overrun))
    {
      timer->pt_overrun = DELAYTIMER_MAX;
    }
  else
    {
      timer->pt_overrun += (int)n;
    }
}

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
/****************************************************************************
 * Name: timer_cpu_getticks
 *
 * Description:
 *   Read the CPU-time clock of the timer, in ticks rounded down.
 *
 ****************************************************************************/

static int timer_cpu_getticks(FAR struct posix_timer_s *timer,
                              FAR clock_t *ticks)
{
  struct timespec ts;
  int ret;

  ret = nxclock_gettime(timer->pt_clock, &ts);
  if (ret >= 0)
    {
      *ticks = clock_time2ticks_floor(&ts);
    }

  return ret;
}

/****************************************************************************
 * Name: timer_cpu_start
 *
 * Description:
 *   Start the watchdog of a CPU-time timer.  The CPU time cannot reach
 *   pt_expected before the watchdog expires.  timer_timeout() then reads
 *   the clock again and starts the watchdog again if that is necessary.
 *
 ****************************************************************************/

static int timer_cpu_start(FAR struct posix_timer_s *timer, clock_t ticks)
{
  clock_t delay = timer->pt_expected - ticks;

  if (delay < 0)
    {
      delay = 0;
    }

  /* A polled timer (timer_restart()) */

  if ((timer->pt_flags & PT_FLAGS_POLL) != 0 && delay < TIMER_POLL_TICKS)
    {
      delay = TIMER_POLL_TICKS;
    }

#ifdef CONFIG_SMP
  /* The threads of a process can run on all CPUs at the same time */

  if ((timer->pt_clock & CLOCK_MASK) == CLOCK_PROCESS_CPUTIME_ID)
    {
      delay = div_round_up(delay, CPU_SETSIZE);
    }
#endif

  return wd_start(&timer->pt_wdog, delay, timer_timeout, (wdparm_t)timer);
}

/****************************************************************************
 * Name: timer_cpu_settime
 *
 * Description:
 *   Arm a CPU-time timer.  pt_expected is a time on the CPU-time clock.
 *
 ****************************************************************************/

static int timer_cpu_settime(FAR struct posix_timer_s *timer, int flags,
                             FAR const struct timespec *value)
{
  struct timespec ts;
  int ret;

  ret = nxclock_gettime(timer->pt_clock, &ts);
  if (ret < 0)
    {
      return ret;
    }

  if ((flags & TIMER_ABSTIME) != 0)
    {
      timer->pt_expected = clock_time2ticks(value);
    }
  else
    {
      struct timespec expected;

      clock_timespec_add(&ts, value, &expected);
      timer->pt_expected = clock_time2ticks(&expected);
    }

  return timer_cpu_start(timer, clock_time2ticks_floor(&ts));
}
#endif /* CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0 */

#ifdef CLOCK_ADJTIME_SOFT
/****************************************************************************
 * Name: timer_real_now
 *
 * Description:
 *   The time now on the clock of a CLOCK_REALTIME timer (pt_wclock).
 *
 ****************************************************************************/

static int64_t timer_real_now(FAR struct posix_timer_s *timer)
{
  struct timespec ts;

  if (timer->pt_wclock == WDOG_CLOCK_SLEWED)
    {
      return clock_slewtime_nsec();
    }

  nxclock_gettime(CLOCK_REALTIME, &ts);
  return clock_wait_nsec(&ts);
}

/****************************************************************************
 * Name: timer_real_start
 *
 * Description:
 *   Start the watchdog of a CLOCK_REALTIME timer at the time at (ns) of its
 *   clock, not earlier (wd_start_clock()).  An absolute timer counts on
 *   CLOCK_REALTIME, a relative one on the slewed time, as Linux runs
 *   relative CLOCK_REALTIME timers on its slewed CLOCK_MONOTONIC.  The
 *   period of a periodic timer counts on the same clock.  pt_expected
 *   keeps the system tick of pt_wtime.
 *
 ****************************************************************************/

static int timer_real_start(FAR struct posix_timer_s *timer, int64_t at,
                            wdparm_t itimer)
{
  bool realtime = timer->pt_wclock == WDOG_CLOCK_REALTIME;

  timer->pt_expected = NSEC2TICK(clock_wait2nsec(realtime, timer->pt_wtime));

  return wd_start_clock(&timer->pt_wdog, timer->pt_wclock, at,
                        timer_timeout, itimer);
}

/****************************************************************************
 * Name: timer_real_restart
 *
 * Description:
 *   timer_restart() of a CLOCK_REALTIME timer: the same count of the
 *   overruns and the same poll of a short period, on the clock of the
 *   timer.
 *
 ****************************************************************************/

static void timer_real_restart(FAR struct posix_timer_s *timer,
                               wdparm_t itimer, bool notified)
{
  int64_t period = TICK2NSEC((int64_t)timer->pt_delay);
  int64_t now = timer_real_now(timer);
  int64_t frame = 1;
  int64_t start;

  if (now >= timer->pt_wtime)
    {
      frame = (now - timer->pt_wtime) / period + 1;
    }

  timer_overrun(timer, frame - 1);
  timer->pt_wtime += frame * period;

  /* Poll a short periodic timer that is behind */

  start = timer->pt_wtime;
  timer->pt_flags &= ~PT_FLAGS_POLL;
  if (timer->pt_delay < TIMER_POLL_TICKS && (!notified || frame > 1))
    {
      start = now + TICK2NSEC((int64_t)TIMER_POLL_TICKS);
      timer->pt_flags |= PT_FLAGS_POLL;
    }

  timer_real_start(timer, start, itimer);
}
#endif /* CLOCK_ADJTIME_SOFT */

/****************************************************************************
 * Name: timer_signotify
 *
 * Description:
 *   This function basically re-implements nxsig_queue() so that the si_code
 *   can be correctly set to SI_TIMER.
 *
 *   POSIX queues one signal of a timer at a time: while the last one is
 *   still pending or queued for a signal handler, an expiration is only an
 *   overrun.  An expiration whose signal cannot be queued (no free pending
 *   signal in an interrupt handler) is an overrun too.  The overrun count
 *   starts again with each signal that is queued (timer_getoverrun()).
 *
 * Input Parameters:
 *   timer - A reference to the POSIX timer that just timed out
 *
 * Returned Value:
 *   true if a notification went out; false if the expiration is only an
 *   overrun.
 *
 * Assumptions:
 *   This function executes in the context of the watchod timer interrupt.
 *
 ****************************************************************************/

static inline bool timer_signotify(FAR struct posix_timer_s *timer)
{
  pid_t pid = timer->pt_owner;
  int ret;

  if ((timer->pt_event.sigev_notify & SIGEV_THREAD_ID) != 0)
    {
      pid = timer->pt_event.sigev_notify_thread_id;
    }

  if (nxsig_source_queued(pid, timer, timer->pt_event.sigev_signo))
    {
      timer_overrun(timer, 1);
      return false;
    }

  timer->pt_overrun = 0;
#ifdef CONFIG_SIG_EVTHREAD
  ret = nxsig_notification_source(timer->pt_owner, &timer->pt_event,
                                  SI_TIMER, &timer->pt_work, timer);
#else
  ret = nxsig_notification_source(timer->pt_owner, &timer->pt_event,
                                  SI_TIMER, NULL, timer);
#endif
  if (ret < 0)
    {
      timer_overrun(timer, 1);
      return false;
    }

  return true;
}

/****************************************************************************
 * Name: timer_restart
 *
 * Description:
 *   If a periodic timer has been selected, then restart the watchdog.
 *
 *   A periodic timer with a period shorter than TIMER_POLL_TICKS is behind
 *   if an expiration sent no notification (the last signal still waits)
 *   or came one period late or more.  If the period is shorter than the
 *   time that an expiration takes, the next expiration is always due at
 *   once, and the CPU never leaves the timer interrupt.  So the watchdog
 *   of a timer that is behind expires again TIMER_POLL_TICKS later at the
 *   earliest (PT_FLAGS_POLL).  The expected time keeps the period: the
 *   next expiration counts the overruns of the time between, and
 *   timer_getoverrun() and timer_gettime() count the expirations that the
 *   watchdog did not handle yet (timer_missed()).
 *
 * Input Parameters:
 *   timer    - A reference to the POSIX timer that just timed out
 *   itimer   - The argument of the watchdog
 *   notified - True if the expiration sent a notification
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   This function executes in the context of the watchdog timer interrupt.
 *
 ****************************************************************************/

static inline void timer_restart(FAR struct posix_timer_s *timer,
                                 wdparm_t itimer, bool notified)
{
  clock_t ticks;
  clock_t delay;
  clock_t frame;
  clock_t start;

  /* If this is a repetitive timer, then restart the watchdog */

#ifdef CLOCK_ADJTIME_SOFT
  if (timer->pt_delay && timer->pt_wclock != WDOG_CLOCK_SYSTEM)
    {
      timer_real_restart(timer, itimer, notified);
      return;
    }
#endif

  if (timer->pt_delay)
    {
      /* Check whether next expected time is reached */

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
      if (timer_is_cputime(timer))
        {
          if (timer_cpu_getticks(timer, &ticks) < 0)
            {
              return;
            }
        }
      else
#endif
        {
          ticks = clock_systime_ticks();
        }

      delay = ticks - timer->pt_expected;

      /* Calculate the number of timer overruns and the next expected tick.
       * The next expired tick frame can be computed as align up:
       * frame <- (elapsed_ticks + pt_delay) / pt_delay
       * For instance:
       *  |   pt_delay   |   pt_delay   |   pt_delay   | ... |
       *  ^ pt_expected                    ^ ticks     ^ next pt_expected
       * In this case, frame equals 3.
       * Then, pt_overrun <- pt_overrun + frame - 1 and
       * the next pt_expected <- pt_expected + frame * pt_delay.
       * Assumption of correctness:
       * (delay + timer->pt_delay) should not overflow.
       */

      frame = (delay + timer->pt_delay) / timer->pt_delay;
      timer_overrun(timer, frame - 1u);
      timer->pt_expected += frame * timer->pt_delay;

      /* Poll a short periodic timer that is behind */

      start = timer->pt_expected;
      timer->pt_flags &= ~PT_FLAGS_POLL;
      if (timer->pt_delay < TIMER_POLL_TICKS && (!notified || frame > 1))
        {
          start = ticks + TIMER_POLL_TICKS;
          timer->pt_flags |= PT_FLAGS_POLL;
        }

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
      if (timer_is_cputime(timer))
        {
          timer_cpu_start(timer, ticks);
        }
      else
#endif
        {
          wd_start_abstick(&timer->pt_wdog, start, timer_timeout, itimer);
        }
    }
}

/****************************************************************************
 * Name: timer_timeout
 *
 * Description:
 *   This function is called if the timeout elapses before the condition is
 *   signaled.
 *
 * Input Parameters:
 *   itimer - A reference to the POSIX timer that just timed out
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   This function executes in the context of the watchod timer interrupt.
 *
 ****************************************************************************/

static void timer_timeout(wdparm_t itimer)
{
  FAR struct posix_timer_s *timer = timer_gethandle((timer_t)itimer);

  if (timer)
    {
      bool notified;
#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
      clock_t ticks;

      /* Wait until the CPU time reaches the expiration time.  Stop if the
       * thread or the process of the clock does not exist any more.
       */

      if (timer_is_cputime(timer))
        {
          if (timer_cpu_getticks(timer, &ticks) < 0)
            {
              return;
            }

          if (!clock_compare(timer->pt_expected, ticks))
            {
              timer_cpu_start(timer, ticks);
              return;
            }
        }
#endif

      /* Send the specified signal to the specified task.   Increment the
       * reference count on the timer first so that will not be deleted until
       * after the signal handler returns.
       */

      timer->pt_crefs++;
      notified = timer_signotify(timer);

      /* Release the reference. timer_release will return nonzero if
       * the timer was not deleted.
       */

      if (timer_release(timer))
        {
          /* If this is a repetitive timer, the restart the watchdog */

          timer_restart(timer, itimer, notified);
        }
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: timer_missed
 *
 * Description:
 *   Count the expirations of a polled periodic timer (PT_FLAGS_POLL) that
 *   its watchdog did not handle yet: the expected time and every period
 *   after it, up to now.  Each one is an overrun (timer_restart()).
 *
 * Input Parameters:
 *   timer - The POSIX timer
 *   next  - Location to return the ticks to the next expiration of the
 *           period, or NULL.  Only set for a polled timer.
 *
 * Returned Value:
 *   The count of the expirations; 0 for a timer that is not polled.
 *
 * Assumptions:
 *   Called in a critical section.
 *
 ****************************************************************************/

clock_t timer_missed(FAR struct posix_timer_s *timer, FAR clock_t *next)
{
  clock_t ticks;
  clock_t late;

  /* No period is shorter than one tick: with TIMER_POLL_TICKS of 1 no timer
   * is polled, and the compiler drops the code below.
   */

  if (TIMER_POLL_TICKS <= 1 || (timer->pt_flags & PT_FLAGS_POLL) == 0 ||
      timer->pt_delay == 0 || !WDOG_ISACTIVE(&timer->pt_wdog))
    {
      return 0;
    }

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  if (timer_is_cputime(timer))
    {
      if (timer_cpu_getticks(timer, &ticks) < 0)
        {
          return 0;
        }
    }
  else
#endif
    {
      ticks = clock_systime_ticks();
    }

  if (ticks < timer->pt_expected)
    {
      if (next != NULL)
        {
          *next = timer->pt_expected - ticks;
        }

      return 0;
    }

  late = ticks - timer->pt_expected;
  if (next != NULL)
    {
      *next = timer->pt_delay - late % timer->pt_delay;
    }

  return late / timer->pt_delay + 1;
}

/****************************************************************************
 * Name: timer_settime
 *
 * Description:
 *   The timer_settime() function sets the time until the next expiration of
 *   the timer specified by timerid from the it_value member of the value
 *   argument and arm the timer if the it_value member of value is non-zero.
 *   If the specified timer was already armed when timer_settime() is
 *   called, this call will reset the time until next expiration to the
 *   value specified. If the it_value member of value is zero, the timer
 *   will be disarmed. The effect of disarming or resetting a timer with
 *   pending expiration notifications is unspecified.
 *
 *   If the flag TIMER_ABSTIME is not set in the argument flags,
 *   timer_settime() will behave as if the time until next expiration is set
 *   to be equal to the interval specified by the it_value member of value.
 *   That is, the timer will expire in it_value nanoseconds from when the
 *   call is made. If the flag TIMER_ABSTIME is set in the argument flags,
 *   timer_settime() will behave as if the time until next expiration is set
 *   to be equal to the difference between the absolute time specified by
 *   the it_value member of value and the current value of the clock
 *   associated with timerid.  That is, the timer will expire when the clock
 *   reaches the value specified by the it_value member of value.  If the
 *   specified time has already passed, the function will succeed and the
 *   expiration notification will be made.
 *
 *   The reload value of the timer will be set to the value specified by the
 *   it_interval member of value.  When a timer is armed with a non-zero
 *   it_interval, a periodic (or repetitive) timer is specified.
 *
 *   Time values that are between two consecutive non-negative integer
 *   multiples of the resolution of the specified timer will be rounded up
 *   to the larger multiple of the resolution. Quantization error will not
 *   cause the timer to expire earlier than the rounded time value.
 *
 *   If the argument ovalue is not NULL, the timer_settime() function will
 *   store, in the location referenced by ovalue, a value representing the
 *   previous amount of time before the timer would have expired, or zero if
 *   the timer was disarmed, together with the previous timer reload value.
 *   Timers will not expire before their scheduled time.
 *
 * Input Parameters:
 *   timerid - The pre-thread timer, previously created by the call to
 *     timer_create(), to be be set.
 *   flags - Specifies characteristics of the timer (see above)
 *   value - Specifies the timer value to set
 *   ovalue - A location in which to return the time remaining from the
 *     previous timer setting.
 *
 * Returned Value:
 *   If the timer_settime() succeeds, a value of 0 (OK) will be returned.
 *   If an error occurs, the value -1 (ERROR) will be returned, and errno set
 *   to indicate the error.
 *
 *   EINVAL - The timerid argument does not correspond to an ID returned by
 *     timer_create() but not yet deleted by timer_delete().
 *   EINVAL - A value structure specified a nanosecond value less than zero
 *     or greater than or equal to 1000 million, and the it_value member of
 *     that structure did not specify zero seconds and nanoseconds.
 *
 * Assumptions:
 *
 ****************************************************************************/

int timer_settime(timer_t timerid, int flags,
                  FAR const struct itimerspec *value,
                  FAR struct itimerspec *ovalue)
{
  FAR struct posix_timer_s *timer = timer_gethandle(timerid);
  irqstate_t irqflags;
  clock_t delay;
  int ret = -EINVAL;

  /* Some sanity checks */

  if (timer != NULL && value != NULL &&
      clock_timespec_validate(&value->it_interval) &&
      clock_timespec_validate(&value->it_value) &&
      clock_delay_validate(&value->it_interval))
    {
      ret = OK;

      if (ovalue)
        {
#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
          if (timer_is_cputime(timer))
            {
              timer_cpu_gettime(timer, &ovalue->it_value);
            }
          else
#endif
            {
              /* Get the number of ticks before the watchdog expires, or
               * for a polled timer before its next period
               */

              irqflags = enter_critical_section();
              delay = wd_gettime(&timer->pt_wdog);
              timer_missed(timer, &delay);
              leave_critical_section(irqflags);

              clock_ticks2time(&ovalue->it_value, delay);
            }

          clock_ticks2time(&ovalue->it_interval, timer->pt_delay);
        }

      /* Disarm the timer (in case the timer was already armed when
       * timer_settime() is called).
       */

      wd_cancel(&timer->pt_wdog);
      timer->pt_flags &= ~PT_FLAGS_POLL;
#ifdef CLOCK_ADJTIME_SOFT
      timer->pt_wclock = WDOG_CLOCK_SYSTEM;
#endif

      /* A new setting starts the overrun counts again (as Linux):
       * timer_getoverrun() gives 0 until a signal of the new setting is
       * delivered or accepted.
       */

      irqflags = enter_critical_section();
      timer->pt_overrun = 0;
      timer->pt_lastovr = 0;
      leave_critical_section(irqflags);

      /* Cancel any pending notification */

      nxsig_cancel_notification(&timer->pt_work);

      /* Set the reload value, also when the timer is disarmed */

      if (value->it_interval.tv_sec > 0 || value->it_interval.tv_nsec > 0)
        {
          delay = clock_time2ticks(&value->it_interval);
          timer->pt_delay = delay;
        }
      else
        {
          timer->pt_delay = 0u;
        }

      /* If the it_value member of value is zero, the timer will not be
       * re-armed
       */

      if (value->it_value.tv_sec > 0 || value->it_value.tv_nsec > 0)
        {
#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
          if (timer_is_cputime(timer))
            {
              ret = timer_cpu_settime(timer, flags, &value->it_value);
            }
          else
#endif
#ifdef CLOCK_ADJTIME_SOFT
          if (timer->pt_clock == CLOCK_REALTIME)
            {
              /* Not before CLOCK_REALTIME reaches an absolute time, nor
               * before a relative time of CLOCK_REALTIME has passed,
               * whatever the slew (adjtime()) or a set of the clock
               */

              if ((flags & TIMER_ABSTIME) != 0)
                {
                  timer->pt_wclock = WDOG_CLOCK_REALTIME;
                  timer->pt_wtime  = clock_wait_nsec(&value->it_value);
                }
              else
                {
                  /* One tick is added so the wait is at least as long as
                   * requested, as wd_start() does
                   */

                  timer->pt_wclock = WDOG_CLOCK_SLEWED;
                  timer->pt_wtime  = clock_slewtime_nsec() + NSEC_PER_TICK +
                                     clock_wait_nsec(&value->it_value);
                }

              ret = timer_real_start(timer, timer->pt_wtime,
                                     (wdparm_t)timer);
            }
          else
#endif
            {
              /* Check if abstime is selected */

              if ((flags & TIMER_ABSTIME) != 0)
                {
                  /* Calculate a delay corresponding to the
                   * absolute time in 'value'.
                   */

                  /* Note the timespec->tick conversion here may overflow. */

                  clock_abstime2ticks(timer->pt_clock, &value->it_value,
                                      &delay);
                }
              else
                {
                  /* Calculate a delay assuming that 'value' holds the
                   * relative time to wait.
                   * We have internal knowledge that clock_time2ticks always
                   * returns success.
                   */

                  delay = clock_time2ticks(&value->it_value);
                }

              timer->pt_expected = clock_delay2abstick(delay);

              /* Then start the watchdog */

              ret = wd_start(&timer->pt_wdog, delay, timer_timeout,
                             (wdparm_t)timer);
            }
        }
    }

  if (ret < 0)
    {
      set_errno(-ret);
      ret = ERROR;
    }

  return ret;
}

#endif /* CONFIG_DISABLE_POSIX_TIMERS */
