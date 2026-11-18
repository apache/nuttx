/****************************************************************************
 * arch/mips/src/mips32/mips_cp0timer.c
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

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/timers/oneshot.h>

#include <arch/irq.h>

#include "mips_cp0timer.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* CP0 Count is a 32-bit counter, extended to 64 bits in software.  Keeping
 * every programmed match within half of the 32-bit range makes the low 32
 * bits of a deadline unambiguous, and guarantees a timer interrupt, and so
 * an update of the extension, at least once per Count wrap.
 */

#define CP0TIMER_MAX_DELAY  0x7fffffffu

/* Compare only matches on equality, so a match value that Count has
 * already passed would fire only after a full wrap.  When that happens the
 * match is moved ahead by this many cycles, doubling until it is ahead.
 */

#define CP0TIMER_MIN_LEAD   16u

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mips_cp0timer_s
{
  struct oneshot_lowerhalf_s lower;
  uint32_t high;      /* Upper 32 bits of the extended count */
  uint32_t last;      /* Count read by the previous extension */
  clkcnt_t expected;  /* Deadline of the pending alarm */
  bool     armed;     /* An alarm is pending */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static clkcnt_t mips_cp0timer_max_delay(struct oneshot_lowerhalf_s *lower);
static clkcnt_t mips_cp0timer_current(struct oneshot_lowerhalf_s *lower);
static void mips_cp0timer_start_absolute(struct oneshot_lowerhalf_s *lower,
                                         clkcnt_t expected);
static void mips_cp0timer_start(struct oneshot_lowerhalf_s *lower,
                                clkcnt_t delta);
static void mips_cp0timer_cancel(struct oneshot_lowerhalf_s *lower);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct oneshot_operations_s g_mips_cp0timer_ops =
{
  .current        = mips_cp0timer_current,
  .start          = mips_cp0timer_start,
  .start_absolute = mips_cp0timer_start_absolute,
  .cancel         = mips_cp0timer_cancel,
  .max_delay      = mips_cp0timer_max_delay
};

static struct mips_cp0timer_s g_mips_cp0timer =
{
  .lower.ops = &g_mips_cp0timer_ops
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mips_cp0timer_count
 *
 * Description:
 *   Return the 64-bit extended count.  Must be called with interrupts
 *   disabled.
 *
 ****************************************************************************/

static clkcnt_t mips_cp0timer_count(struct mips_cp0timer_s *priv)
{
  uint32_t count = cp0_getcount();

  if (count < priv->last)
    {
      priv->high++;
    }

  priv->last = count;
  return ((clkcnt_t)priv->high << 32) | count;
}

/****************************************************************************
 * Name: mips_cp0timer_program
 *
 * Description:
 *   Program the next Compare match for the deadline, or for the furthest
 *   allowed match if the deadline is further away.  Writing Compare also
 *   acknowledges a pending timer interrupt.  Must be called with interrupts
 *   disabled.
 *
 ****************************************************************************/

static void mips_cp0timer_program(struct mips_cp0timer_s *priv,
                                  clkcnt_t deadline)
{
  clkcnt_t now = mips_cp0timer_count(priv);
  uint32_t lead = CP0TIMER_MIN_LEAD;
  uint32_t match;

  if (deadline > now + CP0TIMER_MAX_DELAY)
    {
      deadline = now + CP0TIMER_MAX_DELAY;
    }
  else if (deadline < now + CP0TIMER_MIN_LEAD)
    {
      /* Already due: a deadline more than half a wrap in the past would
       * otherwise look like a match in the future to the 32-bit Compare.
       */

      deadline = now + CP0TIMER_MIN_LEAD;
    }

  match = (uint32_t)deadline;
  cp0_putcompare(match);

  while ((int32_t)(match - cp0_getcount()) <= 0)
    {
      match = cp0_getcount() + lead;
      cp0_putcompare(match);
      lead <<= 1;
    }
}

/****************************************************************************
 * Name: mips_cp0timer_interrupt
 ****************************************************************************/

static int mips_cp0timer_interrupt(int irq, void *context, void *arg)
{
  struct mips_cp0timer_s *priv = arg;
  clkcnt_t now = mips_cp0timer_count(priv);

  if (priv->armed && now >= priv->expected)
    {
      priv->armed = false;
      mips_cp0timer_program(priv, now + CP0TIMER_MAX_DELAY);
      oneshot_process_callback(&priv->lower);
    }
  else
    {
      /* An intermediate match: either the deadline was beyond the furthest
       * allowed match, or no alarm is pending and the match only keeps the
       * count extension up to date.
       */

      mips_cp0timer_program(priv, priv->armed ? priv->expected :
                                  now + CP0TIMER_MAX_DELAY);
    }

  return OK;
}

/****************************************************************************
 * Name: mips_cp0timer_max_delay
 ****************************************************************************/

static clkcnt_t mips_cp0timer_max_delay(struct oneshot_lowerhalf_s *lower)
{
  return CP0TIMER_MAX_DELAY;
}

/****************************************************************************
 * Name: mips_cp0timer_current
 ****************************************************************************/

static clkcnt_t mips_cp0timer_current(struct oneshot_lowerhalf_s *lower)
{
  struct mips_cp0timer_s *priv = (struct mips_cp0timer_s *)lower;
  irqstate_t flags = up_irq_save();
  clkcnt_t now = mips_cp0timer_count(priv);

  up_irq_restore(flags);
  return now;
}

/****************************************************************************
 * Name: mips_cp0timer_start_absolute
 ****************************************************************************/

static void mips_cp0timer_start_absolute(struct oneshot_lowerhalf_s *lower,
                                         clkcnt_t expected)
{
  struct mips_cp0timer_s *priv = (struct mips_cp0timer_s *)lower;
  irqstate_t flags = up_irq_save();

  priv->expected = expected;
  priv->armed    = true;
  mips_cp0timer_program(priv, expected);
  up_irq_restore(flags);
}

/****************************************************************************
 * Name: mips_cp0timer_start
 ****************************************************************************/

static void mips_cp0timer_start(struct oneshot_lowerhalf_s *lower,
                                clkcnt_t delta)
{
  struct mips_cp0timer_s *priv = (struct mips_cp0timer_s *)lower;
  irqstate_t flags = up_irq_save();

  priv->expected = mips_cp0timer_count(priv) + delta;
  priv->armed    = true;
  mips_cp0timer_program(priv, priv->expected);
  up_irq_restore(flags);
}

/****************************************************************************
 * Name: mips_cp0timer_cancel
 ****************************************************************************/

static void mips_cp0timer_cancel(struct oneshot_lowerhalf_s *lower)
{
  struct mips_cp0timer_s *priv = (struct mips_cp0timer_s *)lower;
  irqstate_t flags = up_irq_save();

  /* Keep the timer interrupt running to maintain the count extension */

  priv->armed = false;
  mips_cp0timer_program(priv, mips_cp0timer_count(priv) +
                              CP0TIMER_MAX_DELAY);
  up_irq_restore(flags);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mips_cp0timer_initialize
 ****************************************************************************/

struct oneshot_lowerhalf_s *mips_cp0timer_initialize(int irq, uint32_t freq)
{
  struct mips_cp0timer_s *priv = &g_mips_cp0timer;
  irqstate_t flags;

  oneshot_count_init(&priv->lower, freq);

  flags = up_irq_save();
  priv->high  = 0;
  priv->last  = cp0_getcount();
  priv->armed = false;
  mips_cp0timer_program(priv, mips_cp0timer_count(priv) +
                              CP0TIMER_MAX_DELAY);
  up_irq_restore(flags);

  irq_attach(irq, mips_cp0timer_interrupt, priv);
  up_enable_irq(irq);

  return &priv->lower;
}
