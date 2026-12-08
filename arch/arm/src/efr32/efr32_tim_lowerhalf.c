/****************************************************************************
 * arch/arm/src/efr32/efr32_tim_lowerhalf.c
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
#include <stdbool.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/timers/timer.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/efr32_cmu.h"
#include "hardware/efr32_memorymap.h"
#include "hardware/efr32_timer.h"
#include "efr32_tim_lowerhalf.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The counter is prescaled from EM01GRPACLK to 1 MHz, one count per
 * microsecond.
 */

#ifndef BOARD_EM01GRPACLK_FREQUENCY
#  error "BOARD_EM01GRPACLK_FREQUENCY must be defined in board.h"
#endif

#define TIM_COUNT_FREQUENCY  1000000

#if (BOARD_EM01GRPACLK_FREQUENCY % TIM_COUNT_FREQUENCY) != 0
#  error "BOARD_EM01GRPACLK_FREQUENCY must be a multiple of 1 MHz"
#endif

#define TIM_PRESC            (BOARD_EM01GRPACLK_FREQUENCY / \
                              TIM_COUNT_FREQUENCY - 1)

#if TIM_PRESC > TIMER_CFG_PRESC_MAX
#  error "BOARD_EM01GRPACLK_FREQUENCY is too high for a 1 MHz count"
#endif

/* Maximum counter values of the 32-bit (TIMER0/1) and 16-bit (TIMER2-4)
 * timers.
 */

#define TIM_TOP32_MAX        UINT32_C(0xffffffff)
#define TIM_TOP16_MAX        UINT32_C(0x0000ffff)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* The lower half state; cast-compatible with timer_lowerhalf_s */

struct efr32_tim_s
{
  FAR const struct timer_ops_s *ops;  /* Lower half operations */
  uintptr_t     base;                 /* TIMER register base */
  uint32_t      clkenbit;             /* Bus clock bit in CLKEN0 */
  uint32_t      maxtop;               /* Counter width */
  uint8_t       irq;                  /* TIMER interrupt */
  bool          started;              /* The timer is running */
  uint32_t      timeout;              /* Interval (us) */
  tccb_t        callback;             /* Upper half callback */
  FAR void     *arg;                  /* Callback argument */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int efr32_tim_start(FAR struct timer_lowerhalf_s *lower);
static int efr32_tim_stop(FAR struct timer_lowerhalf_s *lower);
static int efr32_tim_getstatus(FAR struct timer_lowerhalf_s *lower,
                               FAR struct timer_status_s *status);
static int efr32_tim_settimeout(FAR struct timer_lowerhalf_s *lower,
                                uint32_t timeout);
static void efr32_tim_setcallback(FAR struct timer_lowerhalf_s *lower,
                                  tccb_t callback, FAR void *arg);
static int efr32_tim_maxtimeout(FAR struct timer_lowerhalf_s *lower,
                                FAR uint32_t *maxtimeout);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct timer_ops_s g_efr32_tim_ops =
{
  .start       = efr32_tim_start,
  .stop        = efr32_tim_stop,
  .getstatus   = efr32_tim_getstatus,
  .settimeout  = efr32_tim_settimeout,
  .setcallback = efr32_tim_setcallback,
  .ioctl       = NULL,
  .maxtimeout  = efr32_tim_maxtimeout,
};

#ifdef CONFIG_EFR32_TIMER0_TIMER
static struct efr32_tim_s g_efr32_tim0 =
{
  .ops      = &g_efr32_tim_ops,
  .base     = EFR32_TIMER0_BASE,
  .clkenbit = CMU_CLKEN0_TIMER0,
  .maxtop   = TIM_TOP32_MAX,
  .irq      = EFR32_IRQ_TIMER0,
};
#endif

#ifdef CONFIG_EFR32_TIMER1_TIMER
static struct efr32_tim_s g_efr32_tim1 =
{
  .ops      = &g_efr32_tim_ops,
  .base     = EFR32_TIMER1_BASE,
  .clkenbit = CMU_CLKEN0_TIMER1,
  .maxtop   = TIM_TOP32_MAX,
  .irq      = EFR32_IRQ_TIMER1,
};
#endif

#ifdef CONFIG_EFR32_TIMER2_TIMER
static struct efr32_tim_s g_efr32_tim2 =
{
  .ops      = &g_efr32_tim_ops,
  .base     = EFR32_TIMER2_BASE,
  .clkenbit = CMU_CLKEN0_TIMER2,
  .maxtop   = TIM_TOP16_MAX,
  .irq      = EFR32_IRQ_TIMER2,
};
#endif

#ifdef CONFIG_EFR32_TIMER3_TIMER
static struct efr32_tim_s g_efr32_tim3 =
{
  .ops      = &g_efr32_tim_ops,
  .base     = EFR32_TIMER3_BASE,
  .clkenbit = CMU_CLKEN0_TIMER3,
  .maxtop   = TIM_TOP16_MAX,
  .irq      = EFR32_IRQ_TIMER3,
};
#endif

#ifdef CONFIG_EFR32_TIMER4_TIMER
static struct efr32_tim_s g_efr32_tim4 =
{
  .ops      = &g_efr32_tim_ops,
  .base     = EFR32_TIMER4_BASE,
  .clkenbit = CMU_CLKEN0_TIMER4,
  .maxtop   = TIM_TOP16_MAX,
  .irq      = EFR32_IRQ_TIMER4,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline uint32_t efr32_tim_getreg(FAR struct efr32_tim_s *priv,
                                        unsigned int offset)
{
  return getreg32(priv->base + offset);
}

static inline void efr32_tim_putreg(FAR struct efr32_tim_s *priv,
                                    unsigned int offset, uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: efr32_tim_putsync
 *
 * Description:
 *   Write a SYNC register (CMD, TOP, TOPB, CNT) of the enabled TIMER, once
 *   the previous write has reached the counter clock domain.
 *
 ****************************************************************************/

static void efr32_tim_putsync(FAR struct efr32_tim_s *priv,
                              unsigned int offset, uint32_t value)
{
  while ((efr32_tim_getreg(priv, EFR32_TIMER_EN_OFFSET) &
          TIMER_EN_EN) != 0 &&
         (efr32_tim_getreg(priv, EFR32_TIMER_STATUS_OFFSET) &
          TIMER_STATUS_SYNCBUSY) != 0)
    {
    }

  efr32_tim_putreg(priv, offset, value);
}

/****************************************************************************
 * Name: efr32_tim_disable
 *
 * Description:
 *   Stop the counter, disable the TIMER and clear its interrupts.
 *
 ****************************************************************************/

static void efr32_tim_disable(FAR struct efr32_tim_s *priv)
{
  efr32_tim_putreg(priv, EFR32_TIMER_IEN_OFFSET, 0);

  if ((efr32_tim_getreg(priv, EFR32_TIMER_EN_OFFSET) & TIMER_EN_EN) != 0)
    {
      efr32_tim_putsync(priv, EFR32_TIMER_CMD_OFFSET, TIMER_CMD_STOP);
      efr32_tim_putsync(priv, EFR32_TIMER_EN_OFFSET, 0);
    }

  while ((efr32_tim_getreg(priv, EFR32_TIMER_EN_OFFSET) &
          TIMER_EN_DISABLING) != 0)
    {
    }

  efr32_tim_putreg(priv, EFR32_TIMER_IF_OFFSET + EFR32_CLR_OFFSET,
                   TIMER_INT_OF);
}

/****************************************************************************
 * Name: efr32_tim_interrupt
 *
 * Description:
 *   Counter overflow: one interval has elapsed.  Call the upper half, which
 *   may ask for a different next interval or for the timer to stop.
 *
 ****************************************************************************/

static int efr32_tim_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct efr32_tim_s *priv = (FAR struct efr32_tim_s *)arg;
  uint32_t next;
  uint32_t cnt;

  efr32_tim_putreg(priv, EFR32_TIMER_IF_OFFSET + EFR32_CLR_OFFSET,
                   TIMER_INT_OF);

  if (priv->callback == NULL)
    {
      return OK;
    }

  next = priv->timeout;
  if (!priv->callback(&next, priv->arg))
    {
      efr32_tim_stop((FAR struct timer_lowerhalf_s *)priv);
      return OK;
    }

  if (next != priv->timeout && next != 0 &&
      (uint64_t)next <= (uint64_t)priv->maxtop + 1)
    {
      /* The new interval starts now: write TOP directly.  The counter has
       * only counted the interrupt latency since the overflow; if it has
       * already passed the new top, overflow on the next count.
       */

      priv->timeout = next;
      efr32_tim_putsync(priv, EFR32_TIMER_TOP_OFFSET, next - 1);

      cnt = efr32_tim_getreg(priv, EFR32_TIMER_CNT_OFFSET);
      if (cnt > next - 1)
        {
          efr32_tim_putsync(priv, EFR32_TIMER_CNT_OFFSET, next - 1);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: efr32_tim_start
 *
 * Description:
 *   Start the timer from zero with the current interval.
 *
 ****************************************************************************/

static int efr32_tim_start(FAR struct timer_lowerhalf_s *lower)
{
  FAR struct efr32_tim_s *priv = (FAR struct efr32_tim_s *)lower;
  irqstate_t flags;

  if (priv->started)
    {
      return -EBUSY;
    }

  flags = enter_critical_section();

  /* CFG may only be written with the TIMER disabled */

  efr32_tim_disable(priv);
  efr32_tim_putreg(priv, EFR32_TIMER_CFG_OFFSET,
                   TIMER_CFG_MODE_UP | TIMER_CFG_CLKSEL_PRESC |
                   TIMER_CFG_PRESC(TIM_PRESC));
  efr32_tim_putreg(priv, EFR32_TIMER_EN_OFFSET, TIMER_EN_EN);

  efr32_tim_putsync(priv, EFR32_TIMER_TOP_OFFSET, priv->timeout - 1);
  efr32_tim_putsync(priv, EFR32_TIMER_CNT_OFFSET, 0);

  if (priv->callback != NULL)
    {
      efr32_tim_putreg(priv, EFR32_TIMER_IEN_OFFSET, TIMER_INT_OF);
    }

  efr32_tim_putsync(priv, EFR32_TIMER_CMD_OFFSET, TIMER_CMD_START);
  priv->started = true;

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: efr32_tim_stop
 *
 * Description:
 *   Stop the timer.
 *
 ****************************************************************************/

static int efr32_tim_stop(FAR struct timer_lowerhalf_s *lower)
{
  FAR struct efr32_tim_s *priv = (FAR struct efr32_tim_s *)lower;
  irqstate_t flags;

  if (!priv->started)
    {
      return -ENODEV;
    }

  flags = enter_critical_section();
  efr32_tim_disable(priv);
  priv->started = false;
  leave_critical_section(flags);

  return OK;
}

/****************************************************************************
 * Name: efr32_tim_getstatus
 *
 * Description:
 *   Return the state, the interval and the time to the next expiry, in
 *   microseconds.
 *
 ****************************************************************************/

static int efr32_tim_getstatus(FAR struct timer_lowerhalf_s *lower,
                               FAR struct timer_status_s *status)
{
  FAR struct efr32_tim_s *priv = (FAR struct efr32_tim_s *)lower;
  irqstate_t flags;
  uint32_t top;
  uint32_t cnt;

  DEBUGASSERT(status != NULL);

  flags = enter_critical_section();

  status->flags    = 0;
  status->timeout  = priv->timeout;
  status->timeleft = 0;

  if (priv->callback != NULL)
    {
      status->flags |= TCFLAGS_HANDLER;
    }

  if (priv->started)
    {
      status->flags |= TCFLAGS_ACTIVE;

      top = efr32_tim_getreg(priv, EFR32_TIMER_TOP_OFFSET);
      cnt = efr32_tim_getreg(priv, EFR32_TIMER_CNT_OFFSET);
      if (cnt <= top)
        {
          status->timeleft = top - cnt + 1;
        }
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: efr32_tim_settimeout
 *
 * Description:
 *   Set the interval in microseconds.  While the timer runs, the new
 *   interval starts after the current one, through the TOPB buffer.
 *
 ****************************************************************************/

static int efr32_tim_settimeout(FAR struct timer_lowerhalf_s *lower,
                                uint32_t timeout)
{
  FAR struct efr32_tim_s *priv = (FAR struct efr32_tim_s *)lower;
  irqstate_t flags;

  if (timeout == 0 || (uint64_t)timeout > (uint64_t)priv->maxtop + 1)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();

  priv->timeout = timeout;
  if (priv->started)
    {
      efr32_tim_putsync(priv, EFR32_TIMER_TOPB_OFFSET, timeout - 1);
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: efr32_tim_setcallback
 *
 * Description:
 *   Set the function called at each expiry, or NULL for none.
 *
 ****************************************************************************/

static void efr32_tim_setcallback(FAR struct timer_lowerhalf_s *lower,
                                  tccb_t callback, FAR void *arg)
{
  FAR struct efr32_tim_s *priv = (FAR struct efr32_tim_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();

  priv->callback = callback;
  priv->arg      = arg;

  if (priv->started)
    {
      efr32_tim_putreg(priv, EFR32_TIMER_IEN_OFFSET,
                       callback != NULL ? TIMER_INT_OF : 0);
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: efr32_tim_maxtimeout
 *
 * Description:
 *   Return the longest interval: 65536 us for a 16-bit TIMER, and
 *   UINT32_MAX us (about 71.6 minutes) for a 32-bit one.
 *
 ****************************************************************************/

static int efr32_tim_maxtimeout(FAR struct timer_lowerhalf_s *lower,
                                FAR uint32_t *maxtimeout)
{
  FAR struct efr32_tim_s *priv = (FAR struct efr32_tim_s *)lower;

  DEBUGASSERT(maxtimeout != NULL);

  *maxtimeout = priv->maxtop == TIM_TOP32_MAX ? UINT32_MAX :
                priv->maxtop + 1;
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_timer_initialize
 *
 * Description:
 *   Register one TIMER as a timer device, counting microseconds.
 *
 * Input Parameters:
 *   devpath - The full path of the timer device, such as /dev/timer0
 *   timer   - The TIMER instance, 0-4
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int efr32_timer_initialize(FAR const char *devpath, int timer)
{
  FAR struct efr32_tim_s *priv;
  FAR void *handle;
  int ret;

  DEBUGASSERT(devpath != NULL);

  switch (timer)
    {
#ifdef CONFIG_EFR32_TIMER0_TIMER
      case 0:
        priv = &g_efr32_tim0;
        break;
#endif

#ifdef CONFIG_EFR32_TIMER1_TIMER
      case 1:
        priv = &g_efr32_tim1;
        break;
#endif

#ifdef CONFIG_EFR32_TIMER2_TIMER
      case 2:
        priv = &g_efr32_tim2;
        break;
#endif

#ifdef CONFIG_EFR32_TIMER3_TIMER
      case 3:
        priv = &g_efr32_tim3;
        break;
#endif

#ifdef CONFIG_EFR32_TIMER4_TIMER
      case 4:
        priv = &g_efr32_tim4;
        break;
#endif

      default:
        return -ENODEV;
    }

  /* Until the application sets one, the interval is the longest */

  efr32_tim_maxtimeout((FAR struct timer_lowerhalf_s *)priv,
                       &priv->timeout);
  priv->started  = false;
  priv->callback = NULL;

  putreg32(priv->clkenbit, EFR32_CMU_CLKEN0_SET);
  efr32_tim_disable(priv);

  ret = irq_attach(priv->irq, efr32_tim_interrupt, priv);
  if (ret < 0)
    {
      return ret;
    }

  up_enable_irq(priv->irq);

  handle = timer_register(devpath, (FAR struct timer_lowerhalf_s *)priv);
  if (handle == NULL)
    {
      up_disable_irq(priv->irq);
      irq_detach(priv->irq);
      return -EEXIST;
    }

  return OK;
}
