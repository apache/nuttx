/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_tim_lowerhalf.c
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
#include <inttypes.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/timers/timer.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_tim_lowerhalf.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_timer.h"

#ifdef CONFIG_GD32H7_TIM_LOWERHALF

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The counter counts microseconds: the timeout of the upper half is the
 * reload value plus one.
 */

#define GD32_TIM_COUNTFREQ   1000000

/* TIMER5 and TIMER6 also trigger the ADC and the DAC (gd32h7_trigsel.c) */

#if defined(CONFIG_GD32H7_TIMER5_TIM) && \
    (defined(CONFIG_GD32H7_ADC_TIMTRIG_TIMER5) || \
     defined(CONFIG_GD32H7_DAC_TIMTRIG_TIMER5))
#  error "TIMER5 is the ADC or DAC trigger timer"
#endif

#if defined(CONFIG_GD32H7_TIMER6_TIM) && \
    (defined(CONFIG_GD32H7_ADC_TIMTRIG_TIMER6) || \
     defined(CONFIG_GD32H7_DAC_TIMTRIG_TIMER6))
#  error "TIMER6 is the ADC or DAC trigger timer"
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_tim_s
{
  const struct timer_ops_s *ops;   /* Lower half operations (first) */
  uint32_t base;                   /* Register base address */
  uint32_t rcubit;                 /* Bit in APB1EN and APB1RST */
  uint32_t clock;                  /* Frequency of CK_TIMER */
  int      irq;                    /* Update interrupt */
  uint8_t  timid;                  /* Timer number */
  bool     wide;                   /* 64-bit counter (TIMER50/51) */
  bool     started;                /* The counter runs */
  uint32_t timeout;                /* Period in microseconds */
  tccb_t   callback;               /* Upper half callback */
  void    *arg;                    /* Its argument */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  gd32_tim_interrupt(int irq, void *context, void *arg);
static void gd32_tim_setreload(struct gd32_tim_s *priv, uint32_t timeout);

/* Lower half methods */

static int  gd32_tim_start(struct timer_lowerhalf_s *lower);
static int  gd32_tim_stop(struct timer_lowerhalf_s *lower);
static int  gd32_tim_getstatus(struct timer_lowerhalf_s *lower,
                               struct timer_status_s *status);
static int  gd32_tim_settimeout(struct timer_lowerhalf_s *lower,
                                uint32_t timeout);
static void gd32_tim_setcallback(struct timer_lowerhalf_s *lower,
                                 tccb_t callback, void *arg);
static int  gd32_tim_maxtimeout(struct timer_lowerhalf_s *lower,
                                uint32_t *maxtimeout);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct timer_ops_s g_gd32_tim_ops =
{
  .start       = gd32_tim_start,
  .stop        = gd32_tim_stop,
  .getstatus   = gd32_tim_getstatus,
  .settimeout  = gd32_tim_settimeout,
  .setcallback = gd32_tim_setcallback,
  .maxtimeout  = gd32_tim_maxtimeout,
};

#ifdef CONFIG_GD32H7_TIMER5_TIM
static struct gd32_tim_s g_tim5 =
{
  .ops    = &g_gd32_tim_ops,
  .base   = GD32H7_TIMER5_BASE,
  .rcubit = RCU_APB1EN_TIMER5EN,
  .clock  = BOARD_TIMER5_FREQUENCY,
  .irq    = GD32H7_IRQ_TIMER5_DAC_UDR,
  .timid  = 5,
};
#endif

#ifdef CONFIG_GD32H7_TIMER6_TIM
static struct gd32_tim_s g_tim6 =
{
  .ops    = &g_gd32_tim_ops,
  .base   = GD32H7_TIMER6_BASE,
  .rcubit = RCU_APB1EN_TIMER6EN,
  .clock  = BOARD_TIMER6_FREQUENCY,
  .irq    = GD32H7_IRQ_TIMER6,
  .timid  = 6,
};
#endif

#ifdef CONFIG_GD32H7_TIMER50_TIM
static struct gd32_tim_s g_tim50 =
{
  .ops    = &g_gd32_tim_ops,
  .base   = GD32H7_TIMER50_BASE,
  .rcubit = RCU_APB1EN_TIMER50EN,
  .clock  = BOARD_TIMER50_FREQUENCY,
  .irq    = GD32H7_IRQ_TIMER50,
  .timid  = 50,
  .wide   = true,
};
#endif

#ifdef CONFIG_GD32H7_TIMER51_TIM
static struct gd32_tim_s g_tim51 =
{
  .ops    = &g_gd32_tim_ops,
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
 * Name: gd32_tim_setreload
 *
 * Description:
 *   Program the reload value of a period of 'timeout' microseconds.  The
 *   reload register is buffered (ARSE): the value applies from the next
 *   update event.
 *
 ****************************************************************************/

static void gd32_tim_setreload(struct gd32_tim_s *priv, uint32_t timeout)
{
  putreg32(timeout - 1, priv->base + GD32H7_TIMER_CAR_OFFSET);
  if (priv->wide)
    {
      putreg32(0, priv->base + GD32H7_TIMER_CARH_OFFSET);
    }
}

/****************************************************************************
 * Name: gd32_tim_interrupt
 *
 * Description:
 *   Update interrupt: one period has elapsed.
 *
 ****************************************************************************/

static int gd32_tim_interrupt(int irq, void *context, void *arg)
{
  struct gd32_tim_s *priv = arg;
  uint32_t next = 0;

  if ((getreg32(priv->base + GD32H7_TIMER_INTF_OFFSET) &
       TIMER_INTF_UPIF) == 0)
    {
      return OK;
    }

  putreg32(~TIMER_INTF_UPIF, priv->base + GD32H7_TIMER_INTF_OFFSET);

  if (priv->callback != NULL && priv->callback(&next, priv->arg))
    {
      if (next != 0 && next != priv->timeout)
        {
          /* The counter just restarted: load the new period at once.
           * UPS keeps the software update event from raising UPIF.
           */

          priv->timeout = next;
          gd32_tim_setreload(priv, next);
          putreg32(TIMER_SWEVG_UPG, priv->base + GD32H7_TIMER_SWEVG_OFFSET);
        }
    }
  else
    {
      gd32_tim_stop((struct timer_lowerhalf_s *)priv);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_tim_start
 ****************************************************************************/

static int gd32_tim_start(struct timer_lowerhalf_s *lower)
{
  struct gd32_tim_s *priv = (struct gd32_tim_s *)lower;
  irqstate_t flags;
  uint32_t psc;

  if (priv->started)
    {
      return -EBUSY;
    }

  if (priv->timeout == 0)
    {
      return -EPERM;
    }

  /* CK_TIMER / (PSC + 1) = 1 MHz */

  psc = (priv->clock + GD32_TIM_COUNTFREQ / 2) / GD32_TIM_COUNTFREQ - 1;

  flags = enter_critical_section();

  /* Up counting, buffered reload, update interrupt on overflow only */

  putreg32(TIMER_CTL0_ARSE | TIMER_CTL0_UPS,
           priv->base + GD32H7_TIMER_CTL0_OFFSET);
  putreg32(psc, priv->base + GD32H7_TIMER_PSC_OFFSET);
  gd32_tim_setreload(priv, priv->timeout);
  putreg32(0, priv->base + GD32H7_TIMER_CNT_OFFSET);
  if (priv->wide)
    {
      putreg32(0, priv->base + GD32H7_TIMER_CNTH_OFFSET);
    }

  /* Load the prescaler and the reload value */

  putreg32(TIMER_SWEVG_UPG, priv->base + GD32H7_TIMER_SWEVG_OFFSET);
  putreg32(~TIMER_INTF_UPIF, priv->base + GD32H7_TIMER_INTF_OFFSET);

  putreg32(priv->callback != NULL ? TIMER_DMAINTEN_UPIE : 0,
           priv->base + GD32H7_TIMER_DMAINTEN_OFFSET);
  modifyreg32(priv->base + GD32H7_TIMER_CTL0_OFFSET, 0, TIMER_CTL0_CEN);
  priv->started = true;

  leave_critical_section(flags);

  return OK;
}

/****************************************************************************
 * Name: gd32_tim_stop
 ****************************************************************************/

static int gd32_tim_stop(struct timer_lowerhalf_s *lower)
{
  struct gd32_tim_s *priv = (struct gd32_tim_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();

  modifyreg32(priv->base + GD32H7_TIMER_CTL0_OFFSET, TIMER_CTL0_CEN, 0);
  putreg32(0, priv->base + GD32H7_TIMER_DMAINTEN_OFFSET);
  putreg32(~TIMER_INTF_UPIF, priv->base + GD32H7_TIMER_INTF_OFFSET);
  priv->started = false;

  leave_critical_section(flags);

  return OK;
}

/****************************************************************************
 * Name: gd32_tim_getstatus
 ****************************************************************************/

static int gd32_tim_getstatus(struct timer_lowerhalf_s *lower,
                              struct timer_status_s *status)
{
  struct gd32_tim_s *priv = (struct gd32_tim_s *)lower;
  uint32_t car;
  uint32_t cnt;

  status->flags = 0;
  if (priv->started)
    {
      status->flags |= TCFLAGS_ACTIVE;
    }

  if (priv->callback != NULL)
    {
      status->flags |= TCFLAGS_HANDLER;
    }

  status->timeout  = priv->timeout;
  status->timeleft = 0;

  if (priv->started)
    {
      /* The counter counts microseconds; the reload value is below 2^32
       * on the 64-bit timers too.
       */

      car = getreg32(priv->base + GD32H7_TIMER_CAR_OFFSET);
      cnt = getreg32(priv->base + GD32H7_TIMER_CNT_OFFSET);
      status->timeleft = car >= cnt ? car - cnt + 1 : 0;
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_tim_settimeout
 ****************************************************************************/

static int gd32_tim_settimeout(struct timer_lowerhalf_s *lower,
                               uint32_t timeout)
{
  struct gd32_tim_s *priv = (struct gd32_tim_s *)lower;
  irqstate_t flags;

  if (timeout == 0)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();

  priv->timeout = timeout;
  if (priv->started)
    {
      /* Restart the period with the new value */

      gd32_tim_setreload(priv, timeout);
      putreg32(TIMER_SWEVG_UPG, priv->base + GD32H7_TIMER_SWEVG_OFFSET);
      putreg32(~TIMER_INTF_UPIF, priv->base + GD32H7_TIMER_INTF_OFFSET);
    }

  leave_critical_section(flags);

  tmrinfo("TIMER%u: %" PRIu32 " us\n", priv->timid, timeout);
  return OK;
}

/****************************************************************************
 * Name: gd32_tim_setcallback
 ****************************************************************************/

static void gd32_tim_setcallback(struct timer_lowerhalf_s *lower,
                                 tccb_t callback, void *arg)
{
  struct gd32_tim_s *priv = (struct gd32_tim_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();

  priv->callback = callback;
  priv->arg      = arg;

  if (priv->started)
    {
      putreg32(callback != NULL ? TIMER_DMAINTEN_UPIE : 0,
               priv->base + GD32H7_TIMER_DMAINTEN_OFFSET);
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_tim_maxtimeout
 ****************************************************************************/

static int gd32_tim_maxtimeout(struct timer_lowerhalf_s *lower,
                               uint32_t *maxtimeout)
{
  *maxtimeout = UINT32_MAX;
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_timer_initialize
 *
 * Description:
 *   Bind a basic timer to the timer upper half and register it at
 *   'devpath'.
 *
 ****************************************************************************/

int gd32_timer_initialize(const char *devpath, int timer)
{
  struct gd32_tim_s *priv;
  int ret;

  switch (timer)
    {
#ifdef CONFIG_GD32H7_TIMER5_TIM
      case 5:
        priv = &g_tim5;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER6_TIM
      case 6:
        priv = &g_tim6;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER50_TIM
      case 50:
        priv = &g_tim50;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER51_TIM
      case 51:
        priv = &g_tim51;
        break;
#endif

      default:
        tmrerr("ERROR: TIMER%d is not a configured timer\n", timer);
        return -ENODEV;
    }

  /* The prescaler divides by 65536 at most */

  if (priv->clock < GD32_TIM_COUNTFREQ ||
      priv->clock / GD32_TIM_COUNTFREQ > TIMER_PSC_MAX + 1)
    {
      return -EINVAL;
    }

  /* Clock the timer and reset it */

  modifyreg32(GD32H7_RCU_APB1EN, 0, priv->rcubit);
  modifyreg32(GD32H7_RCU_APB1RST, 0, priv->rcubit);
  modifyreg32(GD32H7_RCU_APB1RST, priv->rcubit, 0);

  ret = irq_attach(priv->irq, gd32_tim_interrupt, priv);
  if (ret < 0)
    {
      return ret;
    }

  up_enable_irq(priv->irq);

  if (timer_register(devpath, (struct timer_lowerhalf_s *)priv) == NULL)
    {
      up_disable_irq(priv->irq);
      irq_detach(priv->irq);
      return -EEXIST;
    }

  return OK;
}

#endif /* CONFIG_GD32H7_TIM_LOWERHALF */
