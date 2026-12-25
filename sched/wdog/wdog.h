/****************************************************************************
 * sched/wdog/wdog.h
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

#ifndef __SCHED_WDOG_WDOG_H
#define __SCHED_WDOG_WDOG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>

#include <nuttx/compiler.h>
#include <nuttx/clock.h>
#include <nuttx/queue.h>
#include <nuttx/wdog.h>
#include <nuttx/arch.h>
#include <nuttx/sched.h>
#include <nuttx/hrtimer.h>

#include "hrtimer/hrtimer.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* HRTimer queue for all active watchdog timers.
 * The queue is ordered by absolute expiration time and may be empty.
 * All queue mutations are protected by enter_critical_section() to
 * guarantee that the timeout processing executes atomically.
 */

DECLARE_PER_CPU_BMP(struct hrtimer_queue_s, g_wdqueue);
#define g_wdqueue this_cpu_var_bmp(g_wdqueue)

/* HRTimer that sits in the default (system) hrtimer queue.
 * When it fires, its callback wd_timer() processes all expired watchdog
 * timers from g_wdqueue.
 */

DECLARE_PER_CPU_BMP(struct hrtimer_s, g_wdtimer);
#define g_wdtimer this_cpu_var_bmp(g_wdtimer)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: wd_timer
 *
 * Description:
 *   This function is called from the timer interrupt handler to determine
 *   if it is time to execute a watchdog function.  If so, the watchdog
 *   function will be executed in the context of the timer interrupt
 *   handler.
 *
 * Input Parameters:
 *   ticks - If CONFIG_SCHED_TICKLESS is defined then the number of ticks
 *     in the interval that just expired is provided.  Otherwise,
 *     this function is called on each timer interrupt and a value of one
 *     is implicit.
 *   noswitches - True: Can't do context switches now.
 *
 * Returned Value:
 *   If CONFIG_SCHED_TICKLESS is defined then the number of ticks for the
 *   next delay is provided (zero if no delay).  Otherwise, this function
 *   has no returned value.
 *
 * Assumptions:
 *   Called from interrupt handler logic with interrupts disabled.
 *
 ****************************************************************************/

uint64_t wd_timer(FAR const struct hrtimer_s *timer, uint64_t expired);

/****************************************************************************
 * Inline functions
 ****************************************************************************/

/* While wd_timer() runs, the hrtimer core keeps this CPU's running slot
 * (g_hrtimer_running) set to g_wdtimer, so wd_start()/wd_cancel()
 * invoked from a watchdog callback can detect the in-progress processing
 * via wd_in_callback() and skip re-arming the driver hrtimer.  The
 * XOR-compare also matches the cancel-marked form (slot = timer | 1).
 */

#define wd_in_callback()   hrtimer_is_referenced(&g_wdtimer, this_cpu())

/****************************************************************************
 * Inline functions
 ****************************************************************************/

/* Return the absolute expiration time of a watchdog.  On 64-bit
 * architectures the expiration is read atomically; on 32-bit
 * architectures the read needs a critical section.
 */

static inline_function uint64_t wd_expired(FAR const struct wdog_s *wdog)
{
  DEBUGASSERT(wdog != NULL);

#ifdef CONFIG_ARCH_64BIT
  return wdog->timer.expired;
#else
  irqstate_t flags = enter_critical_section();
  uint64_t expired = wdog->timer.expired;

  leave_critical_section(flags);
  return expired;
#endif
}

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

static inline_function clock_t wd_get_next_expire(clock_t curr)
{
  clock_t          next = curr;
  irqstate_t       flags = enter_critical_section();
  FAR hrtimer_t   *first = hrtimer_queue_first(&g_wdqueue);

  if (first != NULL)
    {
      next = NSEC2TICK(first->expired);
    }

  leave_critical_section(flags);
  return next - curr <= 0 ? 0 : next;
}

/****************************************************************************
 * Name: wdlist_initialize
 *
 * Description:
 *   This function do list initialize, list should prefer runtime init.
 *
 ****************************************************************************/

static inline_function void wdlist_initialize(void)
{
  hrtimer_queue_initialize(&g_wdqueue);
}

#ifdef __cplusplus
}
#endif

#endif /* __SCHED_WDOG_WDOG_H */
