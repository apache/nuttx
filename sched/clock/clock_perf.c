/****************************************************************************
 * sched/clock/clock_perf.c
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

#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/sched.h>
#include <nuttx/hrtimer.h>

/****************************************************************************
 * Preprocessors
 ****************************************************************************/

/* Use up_perf_*() only when they count: the arch counter runs only with
 * ARCH_PERF_EVENTS, and arch_alarm.c or arch_timer.c give up_perf_*() only
 * without ARCH_HAVE_PERF_EVENTS.  Else use the system ticks.
 */

#if defined(CONFIG_ARCH_PERF_EVENTS) || \
    (!defined(CONFIG_ARCH_HAVE_PERF_EVENTS) && \
     (defined(CONFIG_ALARM_ARCH) || defined(CONFIG_TIMER_ARCH)))
#  define USE_UP_PERF
#endif

#ifndef CONFIG_ARCH_PERF_EVENTS_USER_ACCESS
#  if defined(USE_UP_PERF) && defined(CONFIG_PERF_OVERFLOW_CORRECTION) && \
      ULONG_MAX != UINT64_MAX

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct perf_s
{
  hrtimer_t              timer;
  uint64_t               period_ns;
#ifdef CONFIG_SMP
  struct cpu_call_data_s call;
#endif
  unsigned long          last;
  clock_t                overflow;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Each CPU has its own counter, so each CPU has its own overflow state */

static struct perf_s g_perf[CPU_SETSIZE];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * perf_update_cpu
 ****************************************************************************/

#ifdef CONFIG_SMP
static int perf_update_cpu(FAR void *arg)
{
  perf_gettime();
  return OK;
}
#endif

/****************************************************************************
 * perf_update
 ****************************************************************************/

static uint64_t perf_update(FAR const hrtimer_t *timer, uint64_t expired)
{
  FAR struct perf_s *perf = container_of(timer, struct perf_s, timer);

#ifdef CONFIG_SMP
  /* The timer can fire on any CPU: read the counter of the state's CPU */

  nxsched_cpu_call_single_async(perf - g_perf, &perf->call);
#else
  perf_gettime();
#endif

  return perf->period_ns;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * perf_gettime
 ****************************************************************************/

clock_t perf_gettime(void)
{
  irqstate_t flags = up_irq_save();
  FAR struct perf_s *perf = &g_perf[this_cpu()];
  clock_t now = up_perf_gettime();
  clock_t result;

  if (perf->period_ns == 0)
    {
#ifdef CONFIG_SMP
      nxsched_cpu_call_init(&perf->call, perf_update_cpu, NULL);
#endif

      /* Periodic check for overflow */

      perf->period_ns =
        ((uint64_t)1 << (CONFIG_ARCH_PERF_COUNT_BITWIDTH - 1)) *
        NSEC_PER_SEC / up_perf_getfreq();

      /* In case of starvation of the periodic timer */

      DEBUGASSERT(perf->period_ns >= NSEC_PER_TICK);
      hrtimer_start(&perf->timer, perf_update, perf->period_ns,
                    HRTIMER_MODE_REL);
    }
  else if (now < perf->last)
    {
      perf->overflow++;
    }

  perf->last = now;
  result = now | (perf->overflow << CONFIG_ARCH_PERF_COUNT_BITWIDTH);
  up_irq_restore(flags);
  return result;
}

#  elif defined(USE_UP_PERF)

/****************************************************************************
 * perf_gettime
 ****************************************************************************/

clock_t perf_gettime(void)
{
  return up_perf_gettime();
}

#  else

/****************************************************************************
 * perf_gettime
 ****************************************************************************/

clock_t perf_gettime(void)
{
  return clock_systime_ticks();
}

#  endif
#endif /* !CONFIG_ARCH_PERF_EVENTS_USER_ACCESS */

#ifdef USE_UP_PERF

/****************************************************************************
 * perf_convert
 ****************************************************************************/

void perf_convert(clock_t elapsed, FAR struct timespec *ts)
{
  up_perf_convert(elapsed, ts);
}

/****************************************************************************
 * perf_getfreq
 ****************************************************************************/

unsigned long perf_getfreq(void)
{
  return up_perf_getfreq();
}

#else

/****************************************************************************
 * perf_convert
 ****************************************************************************/

void perf_convert(clock_t elapsed, FAR struct timespec *ts)
{
  clock_ticks2time(ts, elapsed);
}

/****************************************************************************
 * perf_getfreq
 ****************************************************************************/

unsigned long perf_getfreq(void)
{
  return TICK_PER_SEC;
}

#endif
