/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_oneshot_lowerhalf.c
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

/* The basic timers have no compare channel.  The counter runs all the time
 * and the driver keeps in software the count of the periods that already
 * ended ('base').  To fire at a count, the auto reload value is lowered so
 * that the period ends at that count; the update interrupt adds the period
 * to 'base', puts the auto reload value back at its maximum and calls the
 * upper half.  The auto reload value is not buffered (ARSE = 0): a new
 * value applies at once, so the driver checks that the counter has not
 * already passed it.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>
#include <inttypes.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/timers/oneshot.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_timer.h"

#ifdef CONFIG_GD32H7_ONESHOT

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Counts between the counter and a new auto reload value: the register
 * write takes far less than one count, the prescaler being at least 1 us.
 */

#define GD32_ONESHOT_MARGIN  2

/* TIMER5 and TIMER6 also trigger the ADC and the DAC (gd32h7_trigsel.c) */

#if defined(CONFIG_GD32H7_TIMER5_ONESHOT) && \
    (defined(CONFIG_GD32H7_ADC_TIMTRIG_TIMER5) || \
     defined(CONFIG_GD32H7_DAC_TIMTRIG_TIMER5))
#  error "TIMER5 is the ADC or DAC trigger timer"
#endif

#if defined(CONFIG_GD32H7_TIMER6_ONESHOT) && \
    (defined(CONFIG_GD32H7_ADC_TIMTRIG_TIMER6) || \
     defined(CONFIG_GD32H7_DAC_TIMTRIG_TIMER6))
#  error "TIMER6 is the ADC or DAC trigger timer"
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_oneshot_s
{
  struct oneshot_lowerhalf_s lh;   /* Lower half (first) */
  uint32_t base;                   /* Register base address */
  uint32_t rcubit;                 /* Bit in APB1EN and APB1RST */
  uint32_t clock;                  /* Frequency of CK_TIMER */
  int      irq;                    /* Update interrupt */
  uint8_t  timid;                  /* Timer number */
  bool     wide;                   /* 64-bit counter (TIMER50/51) */
  bool     init;                   /* Initialized */
  bool     armed;                  /* An expiration is pending */
  clkcnt_t done;                   /* Counts of the ended periods */
  clkcnt_t car;                    /* Current auto reload value */
  clkcnt_t target;                 /* Count of the pending expiration */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static clkcnt_t gd32_oneshot_carmax(struct gd32_oneshot_s *priv);
static clkcnt_t gd32_oneshot_getcnt(struct gd32_oneshot_s *priv);
static void     gd32_oneshot_setcar(struct gd32_oneshot_s *priv,
                                    clkcnt_t car);
static clkcnt_t gd32_oneshot_now(struct gd32_oneshot_s *priv);
static void     gd32_oneshot_release(struct gd32_oneshot_s *priv);
static void     gd32_oneshot_arm(struct gd32_oneshot_s *priv);
static int      gd32_oneshot_interrupt(int irq, void *context, void *arg);

/* Lower half methods */

static clkcnt_t gd32_oneshot_current(struct oneshot_lowerhalf_s *lower);
static void     gd32_oneshot_start(struct oneshot_lowerhalf_s *lower,
                                   clkcnt_t delay);
static void     gd32_oneshot_start_absolute(
                  struct oneshot_lowerhalf_s *lower, clkcnt_t cnt);
static void     gd32_oneshot_cancel(struct oneshot_lowerhalf_s *lower);
static clkcnt_t gd32_oneshot_max_delay(struct oneshot_lowerhalf_s *lower);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct oneshot_operations_s g_gd32_oneshot_ops =
{
  .current        = gd32_oneshot_current,
  .start          = gd32_oneshot_start,
  .start_absolute = gd32_oneshot_start_absolute,
  .cancel         = gd32_oneshot_cancel,
  .max_delay      = gd32_oneshot_max_delay,
};

#ifdef CONFIG_GD32H7_TIMER5_ONESHOT
static struct gd32_oneshot_s g_oneshot5 =
{
  .lh.ops = &g_gd32_oneshot_ops,
  .base   = GD32H7_TIMER5_BASE,
  .rcubit = RCU_APB1EN_TIMER5EN,
  .clock  = BOARD_TIMER5_FREQUENCY,
  .irq    = GD32H7_IRQ_TIMER5_DAC_UDR,
  .timid  = 5,
};
#endif

#ifdef CONFIG_GD32H7_TIMER6_ONESHOT
static struct gd32_oneshot_s g_oneshot6 =
{
  .lh.ops = &g_gd32_oneshot_ops,
  .base   = GD32H7_TIMER6_BASE,
  .rcubit = RCU_APB1EN_TIMER6EN,
  .clock  = BOARD_TIMER6_FREQUENCY,
  .irq    = GD32H7_IRQ_TIMER6,
  .timid  = 6,
};
#endif

#ifdef CONFIG_GD32H7_TIMER50_ONESHOT
static struct gd32_oneshot_s g_oneshot50 =
{
  .lh.ops = &g_gd32_oneshot_ops,
  .base   = GD32H7_TIMER50_BASE,
  .rcubit = RCU_APB1EN_TIMER50EN,
  .clock  = BOARD_TIMER50_FREQUENCY,
  .irq    = GD32H7_IRQ_TIMER50,
  .timid  = 50,
  .wide   = true,
};
#endif

#ifdef CONFIG_GD32H7_TIMER51_ONESHOT
static struct gd32_oneshot_s g_oneshot51 =
{
  .lh.ops = &g_gd32_oneshot_ops,
  .base   = GD32H7_TIMER51_BASE,
  .rcubit = RCU_APB1EN_TIMER51EN,
  .clock  = BOARD_TIMER51_FREQUENCY,
  .irq    = GD32H7_IRQ_TIMER51,
  .timid  = 51,
  .wide   = true,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_oneshot_carmax
 ****************************************************************************/

static clkcnt_t gd32_oneshot_carmax(struct gd32_oneshot_s *priv)
{
  return priv->wide ? TIMER_CAR_MAX64 : UINT32_MAX;
}

/****************************************************************************
 * Name: gd32_oneshot_getcnt
 *
 * Description:
 *   Read the counter.  The 64-bit counter is read high, low, high, until
 *   the high half does not change.
 *
 ****************************************************************************/

static clkcnt_t gd32_oneshot_getcnt(struct gd32_oneshot_s *priv)
{
  uint32_t high;
  uint32_t low;

  if (!priv->wide)
    {
      return getreg32(priv->base + GD32H7_TIMER_CNT_OFFSET);
    }

  do
    {
      high = getreg32(priv->base + GD32H7_TIMER_CNTH_OFFSET);
      low  = getreg32(priv->base + GD32H7_TIMER_CNT_OFFSET);
    }
  while (high != getreg32(priv->base + GD32H7_TIMER_CNTH_OFFSET));

  return ((clkcnt_t)high << 32) | low;
}

/****************************************************************************
 * Name: gd32_oneshot_setcar
 *
 * Description:
 *   Write the auto reload value.  On the 64-bit timers the halves are
 *   written so that the value in between is never below both the old and
 *   the new value: low half first when lowering, high half first when
 *   raising.
 *
 ****************************************************************************/

static void gd32_oneshot_setcar(struct gd32_oneshot_s *priv, clkcnt_t car)
{
  uint32_t lowaddr = priv->base + GD32H7_TIMER_CAR_OFFSET;
  uint32_t highaddr = priv->base + GD32H7_TIMER_CARH_OFFSET;

  if (!priv->wide)
    {
      putreg32((uint32_t)car, lowaddr);
    }
  else if (car < priv->car)
    {
      putreg32((uint32_t)car, lowaddr);
      putreg32((uint32_t)(car >> 32), highaddr);
    }
  else
    {
      putreg32((uint32_t)(car >> 32), highaddr);
      putreg32((uint32_t)car, lowaddr);
    }

  priv->car = car;
}

/****************************************************************************
 * Name: gd32_oneshot_now
 *
 * Description:
 *   Return the count since initialization.  An update flag still pending
 *   means that the period has ended but the interrupt has not run yet.
 *   Called with interrupts disabled.
 *
 ****************************************************************************/

static clkcnt_t gd32_oneshot_now(struct gd32_oneshot_s *priv)
{
  clkcnt_t cnt = gd32_oneshot_getcnt(priv);

  if ((getreg32(priv->base + GD32H7_TIMER_INTF_OFFSET) &
       TIMER_INTF_UPIF) != 0)
    {
      return priv->done + priv->car + 1 + gd32_oneshot_getcnt(priv);
    }

  return priv->done + cnt;
}

/****************************************************************************
 * Name: gd32_oneshot_release
 *
 * Description:
 *   Put the auto reload value back at its maximum and account for a period
 *   that ended meanwhile.  Called with interrupts disabled.
 *
 ****************************************************************************/

static void gd32_oneshot_release(struct gd32_oneshot_s *priv)
{
  clkcnt_t old = priv->car;
  clkcnt_t max = gd32_oneshot_carmax(priv);

  if (old != max)
    {
      gd32_oneshot_setcar(priv, max);
    }

  if ((getreg32(priv->base + GD32H7_TIMER_INTF_OFFSET) &
       TIMER_INTF_UPIF) != 0)
    {
      putreg32(~TIMER_INTF_UPIF, priv->base + GD32H7_TIMER_INTF_OFFSET);
      priv->done += old + 1;
    }
}

/****************************************************************************
 * Name: gd32_oneshot_arm
 *
 * Description:
 *   Lower the auto reload value so that the current period ends at
 *   'target', or as soon as possible if 'target' is already near.  A
 *   target beyond the end of the counter range is reached in more than one
 *   period: the interrupt arms again.  Called with interrupts disabled,
 *   the auto reload value at its maximum.
 *
 ****************************************************************************/

static void gd32_oneshot_arm(struct gd32_oneshot_s *priv)
{
  clkcnt_t cnt = gd32_oneshot_getcnt(priv);
  clkcnt_t car;

  if (priv->target < priv->done + cnt + GD32_ONESHOT_MARGIN)
    {
      car = cnt + GD32_ONESHOT_MARGIN;
    }
  else if (priv->target - priv->done - 1 >= gd32_oneshot_carmax(priv))
    {
      return;
    }
  else
    {
      car = priv->target - priv->done - 1;
    }

  gd32_oneshot_setcar(priv, car);

  /* If the counter passed the new value before it was written, it would
   * run to the end of its range: move the value ahead of it.  A counter
   * that wrapped meanwhile reads below the value.
   */

  while ((cnt = gd32_oneshot_getcnt(priv)) > car)
    {
      car = cnt + GD32_ONESHOT_MARGIN;
      gd32_oneshot_setcar(priv, car);
    }
}

/****************************************************************************
 * Name: gd32_oneshot_interrupt
 ****************************************************************************/

static int gd32_oneshot_interrupt(int irq, void *context, void *arg)
{
  struct gd32_oneshot_s *priv = arg;

  if ((getreg32(priv->base + GD32H7_TIMER_INTF_OFFSET) &
       TIMER_INTF_UPIF) == 0)
    {
      return OK;
    }

  gd32_oneshot_release(priv);

  if (priv->armed)
    {
      if (priv->done + gd32_oneshot_getcnt(priv) >= priv->target)
        {
          priv->armed = false;
          oneshot_process_callback(&priv->lh);
        }
      else
        {
          gd32_oneshot_arm(priv);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_oneshot_current
 ****************************************************************************/

static clkcnt_t gd32_oneshot_current(struct oneshot_lowerhalf_s *lower)
{
  struct gd32_oneshot_s *priv = (struct gd32_oneshot_s *)lower;
  irqstate_t flags;
  clkcnt_t now;

  flags = enter_critical_section();
  now = gd32_oneshot_now(priv);
  leave_critical_section(flags);

  return now;
}

/****************************************************************************
 * Name: gd32_oneshot_start
 ****************************************************************************/

static void gd32_oneshot_start(struct oneshot_lowerhalf_s *lower,
                               clkcnt_t delay)
{
  struct gd32_oneshot_s *priv = (struct gd32_oneshot_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();

  gd32_oneshot_release(priv);
  priv->target = priv->done + gd32_oneshot_getcnt(priv) + delay;
  priv->armed  = true;
  gd32_oneshot_arm(priv);

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_oneshot_start_absolute
 ****************************************************************************/

static void gd32_oneshot_start_absolute(struct oneshot_lowerhalf_s *lower,
                                        clkcnt_t cnt)
{
  struct gd32_oneshot_s *priv = (struct gd32_oneshot_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();

  gd32_oneshot_release(priv);
  priv->target = cnt;
  priv->armed  = true;
  gd32_oneshot_arm(priv);

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_oneshot_cancel
 ****************************************************************************/

static void gd32_oneshot_cancel(struct oneshot_lowerhalf_s *lower)
{
  struct gd32_oneshot_s *priv = (struct gd32_oneshot_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();

  priv->armed = false;
  gd32_oneshot_release(priv);

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_oneshot_max_delay
 ****************************************************************************/

static clkcnt_t gd32_oneshot_max_delay(struct oneshot_lowerhalf_s *lower)
{
  struct gd32_oneshot_s *priv = (struct gd32_oneshot_s *)lower;

  /* Leave room for the current count in the 64-bit target */

  return priv->wide ? TIMER_CAR_MAX64 >> 1 : UINT32_MAX;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: oneshot_initialize
 *
 * Description:
 *   Start a basic timer as a free running counter and return its oneshot
 *   lower half.
 *
 * Input Parameters:
 *   chan       - The timer number: 5, 6, 50 or 51
 *   resolution - The period of one count, in microseconds.  The prescaler
 *                limits it to 65536 periods of CK_TIMER.
 *
 * Returned Value:
 *   The lower half on success; NULL on failure.
 *
 ****************************************************************************/

struct oneshot_lowerhalf_s *oneshot_initialize(int chan,
                                               uint16_t resolution)
{
  struct gd32_oneshot_s *priv;
  uint64_t div;

  switch (chan)
    {
#ifdef CONFIG_GD32H7_TIMER5_ONESHOT
      case 5:
        priv = &g_oneshot5;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER6_ONESHOT
      case 6:
        priv = &g_oneshot6;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER50_ONESHOT
      case 50:
        priv = &g_oneshot50;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER51_ONESHOT
      case 51:
        priv = &g_oneshot51;
        break;
#endif

      default:
        tmrerr("ERROR: TIMER%d is not a configured oneshot timer\n", chan);
        return NULL;
    }

  if (priv->init)
    {
      return &priv->lh;
    }

  /* CK_TIMER / (PSC + 1) = 1 / resolution */

  div = ((uint64_t)priv->clock * resolution + USEC_PER_SEC / 2) /
        USEC_PER_SEC;
  if (resolution == 0 || div == 0 || div > TIMER_PSC_MAX + 1)
    {
      tmrerr("ERROR: TIMER%d cannot count %u us\n", chan, resolution);
      return NULL;
    }

  /* Clock the timer and reset it: the auto reload value is at its
   * maximum, the counter at zero.
   */

  modifyreg32(GD32H7_RCU_APB1EN, 0, priv->rcubit);
  modifyreg32(GD32H7_RCU_APB1RST, 0, priv->rcubit);
  modifyreg32(GD32H7_RCU_APB1RST, priv->rcubit, 0);

  priv->car  = gd32_oneshot_carmax(priv);
  priv->done = 0;

  /* Up counting, auto reload not buffered, update interrupt on overflow
   * only.  The software update event loads the prescaler.
   */

  putreg32(TIMER_CTL0_UPS, priv->base + GD32H7_TIMER_CTL0_OFFSET);
  putreg32((uint32_t)div - 1, priv->base + GD32H7_TIMER_PSC_OFFSET);
  putreg32(TIMER_SWEVG_UPG, priv->base + GD32H7_TIMER_SWEVG_OFFSET);
  putreg32(~TIMER_INTF_UPIF, priv->base + GD32H7_TIMER_INTF_OFFSET);

  oneshot_count_init(&priv->lh, priv->clock / (uint32_t)div);

  irq_attach(priv->irq, gd32_oneshot_interrupt, priv);
  up_enable_irq(priv->irq);

  putreg32(TIMER_DMAINTEN_UPIE, priv->base + GD32H7_TIMER_DMAINTEN_OFFSET);
  modifyreg32(priv->base + GD32H7_TIMER_CTL0_OFFSET, 0, TIMER_CTL0_CEN);

  priv->init = true;

  tmrinfo("TIMER%d: %" PRIu32 " Hz\n", chan, priv->lh.frequency);
  return &priv->lh;
}

#endif /* CONFIG_GD32H7_ONESHOT */
