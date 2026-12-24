/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_qencoder.c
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

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/sensors/qencoder.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_gpio.h"
#include "gd32h7_qencoder.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_syscfg.h"
#include "hardware/gd32h7_timer.h"

#ifdef CONFIG_GD32H7_QENCODER

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The quadrature decoder mode 2 counts on both edges of CI0 and CI1 (four
 * counts per encoder cycle).  The GigaDevice library writes 0x1f to the
 * TSCFG field: any non-zero value enables the mode.
 */

#define GD32_QE_DECODER_MODE   SYSCFG_TIMERCFG0_TSCFG2_MASK

/* Input mode of CH0 and CH1 in CHCTL0: CIx mapped on its own channel, no
 * prescaler, the Kconfig filter.
 */

#define GD32_QE_CHCTL(n) \
  ((TIMER_CHCTL_CHMS_INPUT | \
    (CONFIG_GD32H7_QENCODER_FILTER << TIMER_CHCTL_CHCAPFLT_SHIFT)) << \
   TIMER_CHCTL_SHIFT(n))

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_qe_s
{
  struct qe_lowerhalf_s lower;     /* Must be first: upper half view */
  uint32_t base;                   /* Timer base address */
  uint32_t rcuen;                  /* RCU clock enable register */
  uint32_t rcurst;                 /* RCU reset register */
  uint32_t rcubit;                 /* Bit of the timer in both registers */
  uint32_t cfg0;                   /* SYSCFG_TIMERxCFG0 address */
  uint32_t ch0pin;                 /* CH0 input pin configuration */
  uint32_t ch1pin;                 /* CH1 input pin configuration */
  uint16_t irq;                    /* Update interrupt (16-bit timers) */
  bool wide;                       /* 32-bit counter, no extension */
  bool inuse;                      /* Device opened */
  spinlock_t lock;                 /* Protects position */
  volatile int32_t position;       /* Upper 16 bits on 16-bit timers */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static uint32_t qe_getreg(struct gd32_qe_s *priv, int offset);
static void qe_putreg(struct gd32_qe_s *priv, int offset, uint32_t value);
static int qe_interrupt(int irq, void *context, void *arg);

static int qe_setup(struct qe_lowerhalf_s *lower);
static int qe_shutdown(struct qe_lowerhalf_s *lower);
static int qe_position(struct qe_lowerhalf_s *lower, int32_t *pos);
static int qe_setposmax(struct qe_lowerhalf_s *lower, uint32_t pos);
static int qe_reset(struct qe_lowerhalf_s *lower);
static int qe_setindex(struct qe_lowerhalf_s *lower, uint32_t pos);
static int qe_ioctl(struct qe_lowerhalf_s *lower, int cmd,
                    unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct qe_ops_s g_qe_ops =
{
  .setup     = qe_setup,
  .shutdown  = qe_shutdown,
  .position  = qe_position,
  .setposmax = qe_setposmax,
  .reset     = qe_reset,
  .setindex  = qe_setindex,
  .ioctl     = qe_ioctl,
};

#ifdef CONFIG_GD32H7_TIMER0_QE
static struct gd32_qe_s g_qe0 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER0_BASE,
  .rcuen  = GD32H7_RCU_APB2EN,
  .rcurst = GD32H7_RCU_APB2RST,
  .rcubit = RCU_APB2EN_TIMER0EN,
  .cfg0   = GD32H7_SYSCFG_TIMER0CFG0,
  .ch0pin = GPIO_TIMER0_QE_CH0IN,
  .ch1pin = GPIO_TIMER0_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER0_UP,
  .wide   = false,
};
#endif

#ifdef CONFIG_GD32H7_TIMER1_QE
static struct gd32_qe_s g_qe1 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER1_BASE,
  .rcuen  = GD32H7_RCU_APB1EN,
  .rcurst = GD32H7_RCU_APB1RST,
  .rcubit = RCU_APB1EN_TIMER1EN,
  .cfg0   = GD32H7_SYSCFG_TIMER1CFG0,
  .ch0pin = GPIO_TIMER1_QE_CH0IN,
  .ch1pin = GPIO_TIMER1_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER1,
  .wide   = true,
};
#endif

#ifdef CONFIG_GD32H7_TIMER2_QE
static struct gd32_qe_s g_qe2 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER2_BASE,
  .rcuen  = GD32H7_RCU_APB1EN,
  .rcurst = GD32H7_RCU_APB1RST,
  .rcubit = RCU_APB1EN_TIMER2EN,
  .cfg0   = GD32H7_SYSCFG_TIMER2CFG0,
  .ch0pin = GPIO_TIMER2_QE_CH0IN,
  .ch1pin = GPIO_TIMER2_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER2,
  .wide   = false,
};
#endif

#ifdef CONFIG_GD32H7_TIMER3_QE
static struct gd32_qe_s g_qe3 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER3_BASE,
  .rcuen  = GD32H7_RCU_APB1EN,
  .rcurst = GD32H7_RCU_APB1RST,
  .rcubit = RCU_APB1EN_TIMER3EN,
  .cfg0   = GD32H7_SYSCFG_TIMER3CFG0,
  .ch0pin = GPIO_TIMER3_QE_CH0IN,
  .ch1pin = GPIO_TIMER3_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER3,
  .wide   = false,
};
#endif

#ifdef CONFIG_GD32H7_TIMER4_QE
static struct gd32_qe_s g_qe4 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER4_BASE,
  .rcuen  = GD32H7_RCU_APB1EN,
  .rcurst = GD32H7_RCU_APB1RST,
  .rcubit = RCU_APB1EN_TIMER4EN,
  .cfg0   = GD32H7_SYSCFG_TIMER4CFG0,
  .ch0pin = GPIO_TIMER4_QE_CH0IN,
  .ch1pin = GPIO_TIMER4_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER4,
  .wide   = true,
};
#endif

#ifdef CONFIG_GD32H7_TIMER7_QE
static struct gd32_qe_s g_qe7 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER7_BASE,
  .rcuen  = GD32H7_RCU_APB2EN,
  .rcurst = GD32H7_RCU_APB2RST,
  .rcubit = RCU_APB2EN_TIMER7EN,
  .cfg0   = GD32H7_SYSCFG_TIMER7CFG0,
  .ch0pin = GPIO_TIMER7_QE_CH0IN,
  .ch1pin = GPIO_TIMER7_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER7_UP,
  .wide   = false,
};
#endif

#ifdef CONFIG_GD32H7_TIMER22_QE
static struct gd32_qe_s g_qe22 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER22_BASE,
  .rcuen  = GD32H7_RCU_APB1EN,
  .rcurst = GD32H7_RCU_APB1RST,
  .rcubit = RCU_APB1EN_TIMER22EN,
  .cfg0   = GD32H7_SYSCFG_TIMER22CFG0,
  .ch0pin = GPIO_TIMER22_QE_CH0IN,
  .ch1pin = GPIO_TIMER22_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER22,
  .wide   = true,
};
#endif

#ifdef CONFIG_GD32H7_TIMER23_QE
static struct gd32_qe_s g_qe23 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER23_BASE,
  .rcuen  = GD32H7_RCU_APB1EN,
  .rcurst = GD32H7_RCU_APB1RST,
  .rcubit = RCU_APB1EN_TIMER23EN,
  .cfg0   = GD32H7_SYSCFG_TIMER23CFG0,
  .ch0pin = GPIO_TIMER23_QE_CH0IN,
  .ch1pin = GPIO_TIMER23_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER23,
  .wide   = true,
};
#endif

#ifdef CONFIG_GD32H7_TIMER30_QE
static struct gd32_qe_s g_qe30 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER30_BASE,
  .rcuen  = GD32H7_RCU_APB1EN,
  .rcurst = GD32H7_RCU_APB1RST,
  .rcubit = RCU_APB1EN_TIMER30EN,
  .cfg0   = GD32H7_SYSCFG_TIMER30CFG0,
  .ch0pin = GPIO_TIMER30_QE_CH0IN,
  .ch1pin = GPIO_TIMER30_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER30,
  .wide   = false,
};
#endif

#ifdef CONFIG_GD32H7_TIMER31_QE
static struct gd32_qe_s g_qe31 =
{
  .lower  =
  {
    .ops  = &g_qe_ops,
  },
  .base   = GD32H7_TIMER31_BASE,
  .rcuen  = GD32H7_RCU_APB1EN,
  .rcurst = GD32H7_RCU_APB1RST,
  .rcubit = RCU_APB1EN_TIMER31EN,
  .cfg0   = GD32H7_SYSCFG_TIMER31CFG0,
  .ch0pin = GPIO_TIMER31_QE_CH0IN,
  .ch1pin = GPIO_TIMER31_QE_CH1IN,
  .irq    = GD32H7_IRQ_TIMER31,
  .wide   = false,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: qe_getreg
 ****************************************************************************/

static uint32_t qe_getreg(struct gd32_qe_s *priv, int offset)
{
  return getreg32(priv->base + offset);
}

/****************************************************************************
 * Name: qe_putreg
 ****************************************************************************/

static void qe_putreg(struct gd32_qe_s *priv, int offset, uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: qe_wrap
 *
 * Description:
 *   Return the change of the upper 16 bits for an update event of a 16-bit
 *   counter.  The counter has just wrapped: a value in the lower half means
 *   that it overflowed upwards (0xffff to 0), one in the upper half that it
 *   underflowed (0 to 0xffff).  This holds while the encoder moves less
 *   than 32768 counts before the wrap is seen, and does not depend on the
 *   direction bit, which may have changed since the wrap.
 *
 ****************************************************************************/

static int32_t qe_wrap(uint32_t count)
{
  return (count & TIMER_CNT16_MASK) < 0x8000 ? 0x10000 : -0x10000;
}

/****************************************************************************
 * Name: qe_interrupt
 *
 * Description:
 *   Update interrupt of a 16-bit timer: carry the wrap into the upper 16
 *   bits of the position.
 *
 ****************************************************************************/

static int qe_interrupt(int irq, void *context, void *arg)
{
  struct gd32_qe_s *priv = (struct gd32_qe_s *)arg;
  irqstate_t flags;
  uint32_t count;

  flags = spin_lock_irqsave(&priv->lock);

  /* The flag may already have been taken by qe_reset() */

  if ((qe_getreg(priv, GD32H7_TIMER_INTF_OFFSET) & TIMER_INTF_UPIF) != 0)
    {
      qe_putreg(priv, GD32H7_TIMER_INTF_OFFSET, ~TIMER_INTF_UPIF);
      count = qe_getreg(priv, GD32H7_TIMER_CNT_OFFSET);
      priv->position += qe_wrap(count);
    }

  spin_unlock_irqrestore(&priv->lock, flags);
  return OK;
}

/****************************************************************************
 * Name: qe_setup
 *
 * Description:
 *   Configure the timer in the quadrature decoder mode 2, from position 0.
 *
 ****************************************************************************/

static int qe_setup(struct qe_lowerhalf_s *lower)
{
  struct gd32_qe_s *priv = (struct gd32_qe_s *)lower;
  uint32_t ctl0;
  int ret;

  if (priv->inuse)
    {
      return -EBUSY;
    }

  /* Clock on and a reset pulse, as the PWM driver does */

  modifyreg32(priv->rcuen, 0, priv->rcubit);
  modifyreg32(priv->rcurst, 0, priv->rcubit);
  modifyreg32(priv->rcurst, priv->rcubit, 0);

  gd32_gpio_config(priv->ch0pin);
  gd32_gpio_config(priv->ch1pin);

  /* Full counter range, no prescaler: the encoder edges are the clock */

  qe_putreg(priv, GD32H7_TIMER_PSC_OFFSET, 0);
  qe_putreg(priv, GD32H7_TIMER_CAR_OFFSET,
            priv->wide ? TIMER_CAR_MAX32 : TIMER_CAR_MAX16);

  /* CH0 and CH1 as inputs on CI0 and CI1, rising edge (CHxP = 0) */

  qe_putreg(priv, GD32H7_TIMER_CHCTL0_OFFSET,
            GD32_QE_CHCTL(0) | GD32_QE_CHCTL(1));
  qe_putreg(priv, GD32H7_TIMER_CHCTL2_OFFSET, 0);

  /* The decoder mode is selected in SYSCFG, not in TIMERx_SMCFG */

  putreg32(GD32_QE_DECODER_MODE, priv->cfg0);

  /* Load the registers, then start from 0 with no update pending */

  qe_putreg(priv, GD32H7_TIMER_SWEVG_OFFSET, TIMER_SWEVG_UPG);
  qe_putreg(priv, GD32H7_TIMER_CNT_OFFSET, 0);
  qe_putreg(priv, GD32H7_TIMER_INTF_OFFSET, 0);
  priv->position = 0;

  ctl0 = TIMER_CTL0_CEN;
  if (!priv->wide)
    {
      /* UPIFBU in CNT[31] tells qe_position() of a wrap that the
       * interrupt has not counted yet.
       */

      ctl0 |= TIMER_CTL0_UPIFBUEN;

      ret = irq_attach(priv->irq, qe_interrupt, priv);
      if (ret < 0)
        {
          putreg32(0, priv->cfg0);
          modifyreg32(priv->rcuen, priv->rcubit, 0);
          return ret;
        }

      qe_putreg(priv, GD32H7_TIMER_DMAINTEN_OFFSET, TIMER_DMAINTEN_UPIE);
      up_enable_irq(priv->irq);
    }

  qe_putreg(priv, GD32H7_TIMER_CTL0_OFFSET, ctl0);
  priv->inuse = true;
  return OK;
}

/****************************************************************************
 * Name: qe_shutdown
 ****************************************************************************/

static int qe_shutdown(struct qe_lowerhalf_s *lower)
{
  struct gd32_qe_s *priv = (struct gd32_qe_s *)lower;

  if (!priv->wide)
    {
      up_disable_irq(priv->irq);
      irq_detach(priv->irq);
    }

  qe_putreg(priv, GD32H7_TIMER_CTL0_OFFSET, 0);
  qe_putreg(priv, GD32H7_TIMER_DMAINTEN_OFFSET, 0);
  putreg32(0, priv->cfg0);

  modifyreg32(priv->rcurst, 0, priv->rcubit);
  modifyreg32(priv->rcurst, priv->rcubit, 0);
  modifyreg32(priv->rcuen, priv->rcubit, 0);

  gd32_gpio_unconfig(priv->ch0pin);
  gd32_gpio_unconfig(priv->ch1pin);

  priv->inuse = false;
  return OK;
}

/****************************************************************************
 * Name: qe_position
 *
 * Description:
 *   Return the position.  On a 16-bit timer, a wrap whose interrupt has
 *   not run yet shows in UPIFBU (CNT[31]) of the same read and is added
 *   here, so that the two halves always match.
 *
 ****************************************************************************/

static int qe_position(struct qe_lowerhalf_s *lower, int32_t *pos)
{
  struct gd32_qe_s *priv = (struct gd32_qe_s *)lower;
  irqstate_t flags;
  uint32_t count;
  int32_t position;

  if (priv->wide)
    {
      *pos = (int32_t)qe_getreg(priv, GD32H7_TIMER_CNT_OFFSET);
      return OK;
    }

  flags    = spin_lock_irqsave(&priv->lock);
  count    = qe_getreg(priv, GD32H7_TIMER_CNT_OFFSET);
  position = priv->position;
  spin_unlock_irqrestore(&priv->lock, flags);

  if ((count & TIMER_CNT_UPIFBU) != 0)
    {
      position += qe_wrap(count);
    }

  *pos = position + (int32_t)(count & TIMER_CNT16_MASK);
  return OK;
}

/****************************************************************************
 * Name: qe_setposmax
 *
 * Description:
 *   Make the counter wrap after pos.  Only on the 32-bit timers: the
 *   16-bit ones need the full range for the extension to 32 bits.
 *
 ****************************************************************************/

static int qe_setposmax(struct qe_lowerhalf_s *lower, uint32_t pos)
{
  struct gd32_qe_s *priv = (struct gd32_qe_s *)lower;

  if (!priv->wide)
    {
      return -ENOTTY;
    }

  qe_putreg(priv, GD32H7_TIMER_CAR_OFFSET, pos);
  return OK;
}

/****************************************************************************
 * Name: qe_reset
 ****************************************************************************/

static int qe_reset(struct qe_lowerhalf_s *lower)
{
  struct gd32_qe_s *priv = (struct gd32_qe_s *)lower;
  irqstate_t flags;

  flags = spin_lock_irqsave(&priv->lock);
  qe_putreg(priv, GD32H7_TIMER_CNT_OFFSET, 0);
  qe_putreg(priv, GD32H7_TIMER_INTF_OFFSET, ~TIMER_INTF_UPIF);
  priv->position = 0;
  spin_unlock_irqrestore(&priv->lock, flags);
  return OK;
}

/****************************************************************************
 * Name: qe_setindex
 *
 * Description:
 *   No index input is supported.
 *
 ****************************************************************************/

static int qe_setindex(struct qe_lowerhalf_s *lower, uint32_t pos)
{
  return -ENOTTY;
}

/****************************************************************************
 * Name: qe_ioctl
 ****************************************************************************/

static int qe_ioctl(struct qe_lowerhalf_s *lower, int cmd,
                    unsigned long arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_qeinitialize
 *
 * Description:
 *   Initialize a quadrature encoder on a timer and register it.
 *
 * Input Parameters:
 *   devpath - The full path to the driver to register, e.g. "/dev/qe0"
 *   timer   - The timer number: 0..4, 7, 22, 23, 30 or 31
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_qeinitialize(FAR const char *devpath, int timer)
{
  struct gd32_qe_s *priv;

  switch (timer)
    {
#ifdef CONFIG_GD32H7_TIMER0_QE
      case 0:
        priv = &g_qe0;
        break;
#endif
#ifdef CONFIG_GD32H7_TIMER1_QE
      case 1:
        priv = &g_qe1;
        break;
#endif
#ifdef CONFIG_GD32H7_TIMER2_QE
      case 2:
        priv = &g_qe2;
        break;
#endif
#ifdef CONFIG_GD32H7_TIMER3_QE
      case 3:
        priv = &g_qe3;
        break;
#endif
#ifdef CONFIG_GD32H7_TIMER4_QE
      case 4:
        priv = &g_qe4;
        break;
#endif
#ifdef CONFIG_GD32H7_TIMER7_QE
      case 7:
        priv = &g_qe7;
        break;
#endif
#ifdef CONFIG_GD32H7_TIMER22_QE
      case 22:
        priv = &g_qe22;
        break;
#endif
#ifdef CONFIG_GD32H7_TIMER23_QE
      case 23:
        priv = &g_qe23;
        break;
#endif
#ifdef CONFIG_GD32H7_TIMER30_QE
      case 30:
        priv = &g_qe30;
        break;
#endif
#ifdef CONFIG_GD32H7_TIMER31_QE
      case 31:
        priv = &g_qe31;
        break;
#endif
      default:
        return -ENODEV;
    }

  spin_lock_init(&priv->lock);
  return qe_register(devpath, &priv->lower);
}

#endif /* CONFIG_GD32H7_QENCODER */
