/****************************************************************************
 * sched/clock/clock_adjtime.c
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

#ifdef CONFIG_CLOCK_ADJTIME

#include <sys/time.h>
#include <sys/timex.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>
#include <errno.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/spinlock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/hrtimer.h>
#include <nuttx/timers/ptp_clock.h>

#include "clock/clock.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The maximum and estimated error after the clock was set, in us (the
 * NTP_PHASE_LIMIT of Linux)
 */

#define CLOCK_PHASE_LIMIT   16000000L

/* The adjtime() modes of struct timex: ADJ_OFFSET_SINGLESHOT and
 * ADJ_OFFSET_SS_READ are these bits with ADJ_OFFSET
 */

#define CLOCK_ADJ_ADJTIME   0x8000
#define CLOCK_ADJ_READONLY  0x2000

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef CLOCK_ADJTIME_SOFT
/* The software slew of CLOCK_REALTIME, under g_basetime_lock */

struct clock_slew_s g_clock_slew;

/* The sum of the slews before g_clock_slew.start, under g_basetime_lock */

int64_t g_clock_slewsum;
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CLOCK_ADJTIME_SOFT
/* The other values of clock_adjtime(CLOCK_REALTIME), under g_basetime_lock.
 * The frequency offset keeps the value that the caller gave (scaled ppm);
 * g_clock_slew.freq has it as a factor (struct clock_slew_s).
 */

static long g_adj_freq;
static int  g_adj_status    = STA_UNSYNC;
static long g_adj_maxerror  = CLOCK_PHASE_LIMIT;
static long g_adj_esterror  = CLOCK_PHASE_LIMIT;
static long g_adj_constant;
#endif

/* CLOCK_TIMEKEEPING provides its own software-based adjtime(), and the
 * software slew its own below.
 */

#if !defined(CONFIG_CLOCK_TIMEKEEPING) && !defined(CLOCK_ADJTIME_SOFT)
static hrtimer_t g_adjtime_timer;
static long g_adjtime_ppb;
static spinlock_t g_adjtime_lock = SP_UNLOCKED;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Restore default rate after adjustment period expires */

static uint64_t adjtime_timer_callback(FAR const hrtimer_t *timer,
                                       uint64_t expired)
{
  irqstate_t flags = spin_lock_irqsave(&g_adjtime_lock);

  if (g_adjtime_ppb != 0)
    {
#ifdef CONFIG_ARCH_HAVE_ADJTIME
      up_adjtime(0);
#endif

#ifdef CONFIG_RTC_ADJTIME
      up_rtc_adjtime(0);
#endif

      g_adjtime_ppb = 0;
    }

  spin_unlock_irqrestore(&g_adjtime_lock, flags);
  return 0;
}

/* Query remaining adjustment in microseconds */

static long long adjtime_remaining_usec(void)
{
  return g_adjtime_ppb * hrtimer_gettime(&g_adjtime_timer) /
         NSEC_PER_SEC / NSEC_PER_USEC;
}

/* Start new adjustment period */

static int adjtime_start(long long adjust_us)
{
  long long ppb_limit = CONFIG_CLOCK_ADJTIME_SLEWLIMIT_PPM * 1000ll;
  long long ppb;
  irqstate_t flags;
  int ret = OK;

  /* Calculate rate adjustment to apply adjust_us over the
   * CONFIG_CLOCK_ADJTIME_PERIOD_NS.
   */

  ppb = adjust_us * NSEC_PER_USEC * NSEC_PER_SEC /
        CONFIG_CLOCK_ADJTIME_PERIOD_NS;

  /* Limit to maximum rate adjustment */

  if (ppb > ppb_limit)
    {
      ppb = ppb_limit;
    }
  else if (ppb < -ppb_limit)
    {
      ppb = -ppb_limit;
    }

  flags = spin_lock_irqsave_nopreempt(&g_adjtime_lock);

  /* Set new adjustment */

  g_adjtime_ppb = ppb;

#ifdef CONFIG_ARCH_HAVE_ADJTIME
  up_adjtime(g_adjtime_ppb);
#endif

#ifdef CONFIG_RTC_ADJTIME
  ret = up_rtc_adjtime(g_adjtime_ppb);
#endif

  /* Queue cancellation of adjustment after configured period */

  if (g_adjtime_ppb != 0)
    {
      hrtimer_start(&g_adjtime_timer, adjtime_timer_callback,
                    CONFIG_CLOCK_ADJTIME_PERIOD_NS, HRTIMER_MODE_REL);
    }
  else
    {
      hrtimer_cancel(&g_adjtime_timer);
    }

  spin_unlock_irqrestore_nopreempt(&g_adjtime_lock, flags);

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: adjtime
 *
 * Description:
 *   The adjtime() function gradually adjusts the system clock (as returned
 *   by gettimeofday(2)).  The amount of time by which the clock is to be
 *   adjusted is specified in the structure pointed to by delta.
 *
 *   This structure has the following form:
 *
 *     struct timeval
 *       {
 *         time_t      tv_sec;     (seconds)
 *         long        tv_usec;    (microseconds)
 *       };
 *
 *   If the adjustment in delta is positive, then the system clock is
 *   speeded up by some small percentage until the adjustment has been
 *   completed.  If the adjustment in delta is negative, then the clock is
 *   slowed down in a similar fashion.
 *
 *   If a clock adjustment from an earlier adjtime() call is already in
 *   progress at the time of a later adjtime() call, and delta is not NULL
 *   for the later call, then the earlier adjustment is stopped, but any
 *   already completed part of that adjustment is not undone.
 *
 *   If olddelta is not NULL, then the buffer that it points to is used to
 *   return the amount of time remaining from any previous adjustment that
 *   has not yet been completed.
 *
 *   NOTE: This is not a POSIX interface but derives from 4.3BSD, System V.
 *   It is also supported for Linux compatibility.
 *
 ****************************************************************************/

int adjtime(FAR const struct timeval *delta, FAR struct timeval *olddelta)
{
  long long adjust_usec = 0;
  long long adjust_usec_old = 0;
  int ret = OK;

  if (olddelta)
    {
      adjust_usec_old   = adjtime_remaining_usec();
      olddelta->tv_sec  = adjust_usec_old / USEC_PER_SEC;
      olddelta->tv_usec = adjust_usec_old % USEC_PER_SEC;
    }

  if (delta)
    {
      adjust_usec = delta->tv_sec * USEC_PER_SEC + delta->tv_usec;
      ret = adjtime_start(adjust_usec);
    }

  if (ret < 0)
    {
      set_errno(-ret);
      return -1;
    }
  else
    {
      return OK;
    }
}
#endif /* !CONFIG_CLOCK_TIMEKEEPING && !CLOCK_ADJTIME_SOFT */

#ifdef CLOCK_ADJTIME_SOFT
/****************************************************************************
 * Name: clock_slew_now
 *
 * Description:
 *   The system time in ns, the time base of the slew.
 *
 ****************************************************************************/

static int64_t clock_slew_now(void)
{
  struct timespec ts;

  clock_systime_timespec(&ts);
  return clock_time2nsec(&ts);
}

/****************************************************************************
 * Name: clock_slew_lock
 *
 * Description:
 *   Take g_basetime_lock and read the system time (ns) under it, so that
 *   the slew does not change between the two.  With CONFIG_RTC_HIRES the
 *   system time itself takes the lock: read it before.
 *
 ****************************************************************************/

static irqstate_t clock_slew_lock(FAR int64_t *now)
{
  irqstate_t flags;

#ifdef CONFIG_RTC_HIRES
  *now  = clock_slew_now();
  flags = spin_lock_irqsave(&g_basetime_lock);
#else
  flags = spin_lock_irqsave(&g_basetime_lock);
  *now  = clock_slew_now();
#endif

  return flags;
}

/****************************************************************************
 * Name: clock_slew_addns
 *
 * Description:
 *   Add ns (positive or negative) to ts and keep tv_nsec in its range.
 *
 ****************************************************************************/

static void clock_slew_addns(FAR struct timespec *ts, int64_t ns)
{
  int64_t nsec = ts->tv_nsec + ns % NSEC_PER_SEC;

  ts->tv_sec += ns / NSEC_PER_SEC;
  if (nsec < 0)
    {
      nsec += NSEC_PER_SEC;
      ts->tv_sec--;
    }
  else if (nsec >= NSEC_PER_SEC)
    {
      nsec -= NSEC_PER_SEC;
      ts->tv_sec++;
    }

  ts->tv_nsec = (long)nsec;
}

/****************************************************************************
 * Name: clock_slew_fold
 *
 * Description:
 *   Move the start of the slew to now: add the slew up to now to the base
 *   time.  CLOCK_REALTIME does not change.  The caller holds
 *   g_basetime_lock.
 *
 ****************************************************************************/

static void clock_slew_fold(int64_t now)
{
  FAR struct clock_slew_s *s = &g_clock_slew;
  int64_t slew = clock_slew_ns(now, s->start, s->end, s->rate, s->freq);

  clock_slew_addns(&g_basetime, slew);
  g_clock_slewsum += slew;
  s->start = now;
  if (now >= s->end)
    {
      s->end  = now;
      s->rate = s->freq;
    }
}

/****************************************************************************
 * Name: clock_slew_left
 *
 * Description:
 *   The part of the adjtime() slew that is still to come at now (ns).
 *
 ****************************************************************************/

static int64_t clock_slew_left(int64_t now)
{
  FAR struct clock_slew_s *s = &g_clock_slew;

  if (now >= s->end)
    {
      return 0;
    }

  return clock_slew_mul(s->end - now, s->rate - s->freq);
}

/****************************************************************************
 * Name: clock_slew_start
 *
 * Description:
 *   Start an adjtime() slew of delta ns at now (after clock_slew_fold()):
 *   CLOCK_REALTIME runs CLOCK_SLEW_PPM faster (delta > 0) or slower until
 *   it has moved by delta.  0 ends the slew.  The caller holds
 *   g_basetime_lock.
 *
 ****************************************************************************/

static void clock_slew_start(int64_t now, int64_t delta)
{
  FAR struct clock_slew_s *s = &g_clock_slew;
  const int64_t limit = INT64_MAX / 2;
  uint64_t a;
  uint64_t q;
  uint64_t r;
  int64_t dur;

  if (delta == 0)
    {
      s->end  = now;
      s->rate = s->freq;
      return;
    }

  /* The time to slew |delta| at CLOCK_SLEW_RATE (units of 2^-32), rounded
   * up so that the whole delta is slewed: |delta| * 2^32 / CLOCK_SLEW_RATE
   */

  a = delta > 0 ? (uint64_t)delta : -(uint64_t)delta;
  q = a / CLOCK_SLEW_RATE;
  r = a % CLOCK_SLEW_RATE;
  if (q > ((uint64_t)(limit - now) >> 32))
    {
      dur = limit - now;
    }
  else
    {
      dur = (q << 32) + ((r << 32) + CLOCK_SLEW_RATE - 1) / CLOCK_SLEW_RATE;
    }

  s->end  = now + dur;
  s->rate = s->freq + (delta > 0 ? CLOCK_SLEW_RATE : -CLOCK_SLEW_RATE);
}

/****************************************************************************
 * Name: clock_slew_adjtime
 *
 * Description:
 *   The adjtime() part: return the rest of the running slew (ns); if set,
 *   start a new slew of delta ns.
 *
 ****************************************************************************/

static int64_t clock_slew_adjtime(bool set, int64_t delta)
{
  irqstate_t flags;
  int64_t left;
  int64_t now;

  flags = clock_slew_lock(&now);
  left  = clock_slew_left(now);
  if (set)
    {
      clock_slew_fold(now);
      clock_slew_start(now, delta);
    }

  spin_unlock_irqrestore(&g_basetime_lock, flags);
  return left;
}

/****************************************************************************
 * Name: clock_slew_timex
 *
 * Description:
 *   clock_adjtime() of CLOCK_REALTIME with the software slew, as Linux's
 *   adjtimex(): ADJ_OFFSET_SINGLESHOT and ADJ_OFFSET_SS_READ (adjtime(),
 *   the offset in us), ADJ_FREQUENCY (limited to +-500 ppm), ADJ_SETOFFSET
 *   (a step, as clock_settime()), ADJ_STATUS, ADJ_MAXERROR, ADJ_ESTERROR,
 *   ADJ_TIMECONST (kept and given back), ADJ_MICRO and ADJ_NANO.  The
 *   phase-locked loop (ADJ_OFFSET alone), ADJ_TICK and ADJ_TAI are not
 *   supported (EOPNOTSUPP).  tx is a copy in kernel memory.
 *
 * Returned Value:
 *   TIME_OK, TIME_ERROR (STA_UNSYNC is set) or a negated errno value.
 *
 ****************************************************************************/

static int clock_slew_timex(FAR struct timex *tx)
{
  FAR struct clock_slew_s *s = &g_clock_slew;
  unsigned int modes = tx->modes;
  struct timespec ts;
  irqstate_t flags;
  int64_t now;
  int ret;

  /* The checks of Linux (timekeeping_validate_timex()) */

  if ((modes & CLOCK_ADJ_ADJTIME) != 0)
    {
      if ((modes & ADJ_OFFSET) == 0)
        {
          return -EINVAL;
        }
    }
  else if ((modes & (ADJ_OFFSET | ADJ_TICK | ADJ_TAI)) != 0)
    {
      return -EOPNOTSUPP;
    }

  if ((modes & ADJ_SETOFFSET) != 0 && (modes & CLOCK_ADJ_ADJTIME) == 0)
    {
      long max = (modes & ADJ_NANO) != 0 ? NSEC_PER_SEC : USEC_PER_SEC;

      if (tx->time.tv_usec < 0 || tx->time.tv_usec >= max)
        {
          return -EINVAL;
        }

      /* A step, as clock_settime(): it ends the adjtime() slew */

      ret = nxclock_gettime(CLOCK_REALTIME, &ts);
      if (ret < 0)
        {
          return ret;
        }

      ts.tv_sec += tx->time.tv_sec;
      clock_slew_addns(&ts, (modes & ADJ_NANO) != 0 ?
                            tx->time.tv_usec :
                            tx->time.tv_usec * NSEC_PER_USEC);
      if (clock_settime(CLOCK_REALTIME, &ts) < 0)
        {
          return -EINVAL;
        }
    }

  flags = clock_slew_lock(&now);

  if ((modes & CLOCK_ADJ_ADJTIME) != 0)
    {
      int64_t left = clock_slew_left(now);

      if ((modes & CLOCK_ADJ_READONLY) == 0)
        {
          clock_slew_fold(now);
          clock_slew_start(now, (int64_t)tx->offset * NSEC_PER_USEC);
        }

      tx->offset = (long)(left / NSEC_PER_USEC);
    }
  else
    {
      if ((modes & ADJ_FREQUENCY) != 0)
        {
          int32_t slew = s->rate - s->freq;
          long freq = tx->freq;

          if (freq > CLOCK_FREQ_MAX_SCALED)
            {
              freq = CLOCK_FREQ_MAX_SCALED;
            }
          else if (freq < -CLOCK_FREQ_MAX_SCALED)
            {
              freq = -CLOCK_FREQ_MAX_SCALED;
            }

          clock_slew_fold(now);
          slew        = now < s->end ? slew : 0;
          g_adj_freq  = freq;
          s->freq     = (int32_t)(((int64_t)freq << 16) / 1000000);
          s->rate     = s->freq + slew;
        }

      if ((modes & ADJ_STATUS) != 0)
        {
          g_adj_status = (g_adj_status & STA_RONLY) |
                         (tx->status & ~STA_RONLY);
        }

      if ((modes & ADJ_MAXERROR) != 0)
        {
          g_adj_maxerror = tx->maxerror;
        }

      if ((modes & ADJ_ESTERROR) != 0)
        {
          g_adj_esterror = tx->esterror;
        }

      if ((modes & ADJ_TIMECONST) != 0)
        {
          g_adj_constant = tx->constant;
        }

      if ((modes & ADJ_NANO) != 0)
        {
          g_adj_status |= STA_NANO;
        }
      else if ((modes & ADJ_MICRO) != 0)
        {
          g_adj_status &= ~STA_NANO;
        }

      tx->offset = 0;
    }

  /* What the clock has now */

  ts.tv_sec  = 0;
  ts.tv_nsec = 0;
  clock_slew_addns(&ts, now);
  clock_slew_realtime(&ts);

  tx->freq      = g_adj_freq;
  tx->maxerror  = g_adj_maxerror;
  tx->esterror  = g_adj_esterror;
  tx->status    = g_adj_status;
  tx->constant  = g_adj_constant;
  ret = (g_adj_status & STA_UNSYNC) != 0 ? TIME_ERROR : TIME_OK;
  spin_unlock_irqrestore(&g_basetime_lock, flags);

  tx->precision = 1;
  tx->tolerance = CLOCK_FREQ_MAX_SCALED;
  tx->time.tv_sec  = ts.tv_sec;
  tx->time.tv_usec = (g_adj_status & STA_NANO) != 0 ?
                     ts.tv_nsec : ts.tv_nsec / NSEC_PER_USEC;
  tx->tick      = USEC_PER_TICK;
  tx->ppsfreq   = 0;
  tx->jitter    = 0;
  tx->shift     = 0;
  tx->stabil    = 0;
  tx->jitcnt    = 0;
  tx->calcnt    = 0;
  tx->errcnt    = 0;
  tx->stbcnt    = 0;
  tx->tai       = 0;
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: clock_slew_realtime
 ****************************************************************************/

void clock_slew_realtime(FAR struct timespec *ts)
{
  FAR struct clock_slew_s *s = &g_clock_slew;
  int64_t now = clock_time2nsec(ts);

  clock_timespec_add(&g_basetime, ts, ts);
  clock_slew_addns(ts, clock_slew_ns(now, s->start, s->end, s->rate,
                                     s->freq));
}

/****************************************************************************
 * Name: clock_slew_settime
 ****************************************************************************/

void clock_slew_settime(int64_t now)
{
  FAR struct clock_slew_s *s = &g_clock_slew;

  /* The slewed time does not move: keep the slew up to now */

  g_clock_slewsum += clock_slew_ns(now, s->start, s->end, s->rate, s->freq);
  s->start        = now;
  s->end          = now;
  s->rate         = s->freq;
  g_adj_status   |= STA_UNSYNC;
  g_adj_maxerror  = CLOCK_PHASE_LIMIT;
  g_adj_esterror  = CLOCK_PHASE_LIMIT;
}

/****************************************************************************
 * Name: adjtime
 *
 * Description:
 *   The adjtime() function gradually adjusts the system clock (as returned
 *   by gettimeofday(2)) by delta: CLOCK_REALTIME runs faster (delta > 0)
 *   or slower by CONFIG_CLOCK_ADJTIME_SLEWLIMIT_PPM until it has moved by
 *   delta, and it stays monotonic.  A new delta replaces the rest of the
 *   earlier one.  olddelta (if not NULL) gives the rest of the earlier one.
 *   delta NULL changes nothing.  clock_settime() ends a slew.
 *
 *   NOTE: This is not a POSIX interface but derives from 4.3BSD, System V.
 *   It is also supported for Linux compatibility.
 *
 ****************************************************************************/

int adjtime(FAR const struct timeval *delta, FAR struct timeval *olddelta)
{
  int64_t left;
  int64_t us = 0;

  /* Read the caller's memory outside the lock */

  if (delta != NULL)
    {
      us = (int64_t)delta->tv_sec * USEC_PER_SEC + delta->tv_usec;
    }

  left = clock_slew_adjtime(delta != NULL, us * NSEC_PER_USEC);
  if (olddelta != NULL)
    {
      us = left / NSEC_PER_USEC;
      olddelta->tv_sec  = us / USEC_PER_SEC;
      olddelta->tv_usec = us % USEC_PER_SEC;
    }

  return OK;
}
#endif /* CLOCK_ADJTIME_SOFT */

/****************************************************************************
 * Name: nxclock_adjtime
 *
 * Description:
 *   Adjust the frequency and/or phase of a clock.
 *   This function allows the adjustment of the frequency and/or phase of a
 *   specified clock. It can be used to synchronize the clock with an
 *   external time source or to apply a frequency offset.
 *
 * Input Parameters:
 *   clk_id - The identifier of the clock to be adjusted. This is typically
 *            one of the predefined clock IDs such as CLOCK_REALTIME,
 *            CLOCK_MONOTONIC, or CLOCK_BOOTTIME.
 *
 *   buf    - A pointer to a `timex` structure that specifies the adjustment
 *            parameters. This structure includes fields for the frequency
 *            adjustment (`freq`), the maximum frequency error (`maxerror`),
 *            the estimated error (`esterror`), the phase offset (`offset`),
 *            and flags to indicate the type of adjustment (`status`).
 *
 * Returned Value:
 *            Return On success, the function returns 0. On error, it returns
 *            -1 and sets 'errno` to indicate the specific error that
 *            occurred.
 *
 ****************************************************************************/

int nxclock_adjtime(clockid_t clock_id, FAR struct timex *buf)
{
  int ret = -EINVAL;

#ifdef CLOCK_ADJTIME_SOFT
  if (clock_id == CLOCK_REALTIME)
    {
      struct timex tx;

      /* Copy the caller's memory in and out, outside the lock */

      tx  = *buf;
      ret = clock_slew_timex(&tx);
      if (ret >= 0)
        {
          *buf = tx;
        }

      return ret;
    }
#endif

#ifdef CONFIG_PTP_CLOCK
  if ((clock_id & CLOCK_MASK) == CLOCK_FD)
    {
      FAR struct file *filep;

      ret = ptp_clockid_to_filep(clock_id, &filep);
      if (ret < 0)
        {
          return ret;
        }

      ret = file_ioctl(filep, PTP_CLOCK_ADJTIME,
                       (unsigned long)(uintptr_t)buf);
      file_put(filep);
    }
#endif

  return ret;
}

/****************************************************************************
 * Name: clock_adjtime
 *
 * Description:
 *   Adjust the frequency and/or phase of a clock.
 *   This function allows the adjustment of the frequency and/or phase of a
 *   specified clock. It can be used to synchronize the clock with an
 *   external time source or to apply a frequency offset.
 *
 * Input Parameters:
 *   clk_id - The identifier of the clock to be adjusted. This is typically
 *            one of the predefined clock IDs such as CLOCK_REALTIME,
 *            CLOCK_MONOTONIC, or CLOCK_BOOTTIME.
 *
 *   buf    - A pointer to a `timex` structure that specifies the adjustment
 *            parameters. This structure includes fields for the frequency
 *            adjustment (`freq`), the maximum frequency error (`maxerror`),
 *            the estimated error (`esterror`), the phase offset (`offset`),
 *            and flags to indicate the type of adjustment (`status`).
 *
 * Returned Value:
 *            Return On success, the function returns 0. On error, it returns
 *            -1 and sets 'errno` to indicate the specific error that
 *            occurred.
 *
 ****************************************************************************/

int clock_adjtime(clockid_t clk_id, FAR struct timex *buf)
{
  int ret;

  ret = nxclock_adjtime(clk_id, buf);
  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return ret;
}

#endif /* CONFIG_CLOCK_ADJTIME */
