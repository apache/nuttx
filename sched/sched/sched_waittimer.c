/****************************************************************************
 * sched/sched/sched_waittimer.c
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

#include <nuttx/clock.h>
#include <nuttx/hrtimer.h>
#include <nuttx/irq.h>
#include <nuttx/nuttx.h>
#include <nuttx/wdog.h>

#include "clock/clock.h"
#include "sched/sched.h"

#ifdef CLOCK_ADJTIME_SOFT

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tcb_timer_clock_timeout
 *
 * Description:
 *   The wait timer of a wait on CLOCK_REALTIME expired.  If the clock of
 *   the wait did not reach its time (the clock was set back, or it runs
 *   slower than at the start of the wait), start again for the rest.  Else
 *   call the timeout function of the wait.
 *
 * Input Parameters:
 *   timer   - The wait timer of the TCB.
 *   expired - The expiration time snapshot captured at dispatch time.
 *
 * Returned Value:
 *   The time to the next expiration (ns), or 0.
 *
 ****************************************************************************/

static uint64_t tcb_timer_clock_timeout(FAR const hrtimer_t *timer,
                                        uint64_t expired)
{
  FAR struct tcb_s *tcb = container_of(timer, struct tcb_s, waittimer);
  hrtimer_entry_t func;
  irqstate_t flags;
  uint64_t at;

  flags = enter_critical_section();
  func  = tcb->waitfunc;

  /* A wait that was cancelled or started again has another expired */

  if (expired == timer->expired)
    {
      at = clock_wait2nsec(tcb->waitclock == WDOG_CLOCK_REALTIME,
                           tcb->waittime);
      if (HRTIMER_TIME_BEFORE(expired, at))
        {
          leave_critical_section(flags);
          return at - expired <= HRTIMER_MAX_DELAY ?
                 at - expired : HRTIMER_MAX_DELAY;
        }
    }

  leave_critical_section(flags);
  return func(timer, expired);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tcb_timer_start_clock
 ****************************************************************************/

uint64_t tcb_timer_start_clock(FAR struct tcb_s *tcb, uint8_t wclock,
                               FAR const struct timespec *ts,
                               hrtimer_entry_t func)
{
  int64_t wtime = clock_wait_nsec(ts);
  uint64_t expected;

  if (wclock == WDOG_CLOCK_SLEWED)
    {
      /* One tick is added so the wait is at least as long as requested */

      wtime += clock_slewtime_nsec() + NSEC_PER_TICK;
    }

  tcb->waitfunc  = func;
  tcb->waittime  = wtime;
  tcb->waitclock = wclock;

  expected = clock_wait2nsec(wclock == WDOG_CLOCK_REALTIME, wtime);
  hrtimer_start(&tcb->waittimer, tcb_timer_clock_timeout, expected,
                HRTIMER_MODE_ABS);
  return expected;
}

#endif /* CLOCK_ADJTIME_SOFT */
