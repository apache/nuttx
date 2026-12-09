/****************************************************************************
 * arch/arm/src/pp502x/pp502x_oneshot.c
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

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/timers/oneshot.h>

#include <arch/irq.h>

#include "arm_internal.h"
#include "hardware/pp502x_timer.h"
#include "pp502x_oneshot.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Timer 2 and USEC_TIMER count microseconds */

#define PP502X_ONESHOT_FREQUENCY  1000000

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static clkcnt_t pp502x_oneshot_max_delay(struct oneshot_lowerhalf_s *lower);
static clkcnt_t pp502x_oneshot_current(struct oneshot_lowerhalf_s *lower);
static void pp502x_oneshot_start(struct oneshot_lowerhalf_s *lower,
                                 clkcnt_t delay);
static void pp502x_oneshot_cancel(struct oneshot_lowerhalf_s *lower);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct oneshot_operations_s g_oneshot_ops =
{
  .current   = pp502x_oneshot_current,
  .start     = pp502x_oneshot_start,
  .cancel    = pp502x_oneshot_cancel,
  .max_delay = pp502x_oneshot_max_delay,
};

static struct oneshot_lowerhalf_s g_oneshot =
{
  .ops       = &g_oneshot_ops,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_oneshot_interrupt
 *
 * Description:
 *   The Timer 2 interrupt handler.  Reading TIMER2_VAL acknowledges the
 *   interrupt.
 *
 ****************************************************************************/

static int pp502x_oneshot_interrupt(int irq, void *context, void *arg)
{
  struct oneshot_lowerhalf_s *lower = arg;

  getreg32(PP502X_TIMER2_VAL);
  putreg32(0, PP502X_TIMER2_CFG);

  oneshot_process_callback(lower);
  return 0;
}

/****************************************************************************
 * Name: pp502x_oneshot_max_delay
 *
 * Description:
 *   Return the longest delay, in counts of a microsecond.
 *
 ****************************************************************************/

static clkcnt_t pp502x_oneshot_max_delay(struct oneshot_lowerhalf_s *lower)
{
  return PP502X_TIMER_CFG_PERIOD_MASK;
}

/****************************************************************************
 * Name: pp502x_oneshot_current
 *
 * Description:
 *   Return the free-running microsecond counter, which has 32 bits.
 *
 ****************************************************************************/

static clkcnt_t pp502x_oneshot_current(struct oneshot_lowerhalf_s *lower)
{
  return getreg32(PP502X_USEC_TIMER);
}

/****************************************************************************
 * Name: pp502x_oneshot_start
 *
 * Description:
 *   Start Timer 2 without reload.  It interrupts once after the delay,
 *   which is limited to the longest one.
 *
 * Input Parameters:
 *   lower - The lower half returned by pp502x_oneshot_initialize()
 *   delay - The delay in counts of a microsecond
 *
 ****************************************************************************/

static void pp502x_oneshot_start(struct oneshot_lowerhalf_s *lower,
                                 clkcnt_t delay)
{
  uint32_t period;

  if (delay > PP502X_TIMER_CFG_PERIOD_MASK)
    {
      delay = PP502X_TIMER_CFG_PERIOD_MASK;
    }

  period = delay > 0 ? delay - 1 : 0;

  putreg32(0, PP502X_TIMER2_CFG);
  getreg32(PP502X_TIMER2_VAL);

  putreg32(PP502X_TIMER_CFG_ENABLE | period, PP502X_TIMER2_CFG);
}

/****************************************************************************
 * Name: pp502x_oneshot_cancel
 *
 * Description:
 *   Stop Timer 2 and acknowledge an interrupt that is pending.
 *
 ****************************************************************************/

static void pp502x_oneshot_cancel(struct oneshot_lowerhalf_s *lower)
{
  putreg32(0, PP502X_TIMER2_CFG);
  getreg32(PP502X_TIMER2_VAL);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_oneshot_initialize
 *
 * Description:
 *   Stop Timer 2, attach its interrupt and return the oneshot lower half.
 *
 * Returned Value:
 *   The oneshot lower half.
 *
 ****************************************************************************/

struct oneshot_lowerhalf_s *pp502x_oneshot_initialize(void)
{
  up_disable_irq(PP502X_IRQ_TIMER2);

  oneshot_count_init(&g_oneshot, PP502X_ONESHOT_FREQUENCY);

  putreg32(0, PP502X_TIMER2_CFG);
  getreg32(PP502X_TIMER2_VAL);

  irq_attach(PP502X_IRQ_TIMER2, pp502x_oneshot_interrupt, &g_oneshot);
  up_enable_irq(PP502X_IRQ_TIMER2);

  return &g_oneshot;
}
