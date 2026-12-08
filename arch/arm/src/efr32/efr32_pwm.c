/****************************************************************************
 * arch/arm/src/efr32/efr32_pwm.c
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

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/timers/pwm.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/efr32_cmu.h"
#include "hardware/efr32_gpio.h"
#include "hardware/efr32_memorymap.h"
#include "hardware/efr32_timer.h"
#include "efr32_gpio.h"
#include "efr32_pwm.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The TIMERs count EM01GRPACLK, which the board must describe */

#ifndef BOARD_EM01GRPACLK_FREQUENCY
#  error "BOARD_EM01GRPACLK_FREQUENCY must be defined in board.h"
#endif

/* Maximum counter values of the 32-bit (TIMER0/1) and 16-bit (TIMER2-4)
 * timers.
 */

#define PWM_TOP32_MAX   UINT32_C(0xffffffff)
#define PWM_TOP16_MAX   UINT32_C(0x0000ffff)

/* The board defines the output pin of each channel it uses, as
 * GPIO_TIMERn_CCc in board.h (a push-pull output).  Channels without a pin
 * are not available.
 */

#ifndef GPIO_TIMER0_CC0
#  define GPIO_TIMER0_CC0 0
#endif
#ifndef GPIO_TIMER0_CC1
#  define GPIO_TIMER0_CC1 0
#endif
#ifndef GPIO_TIMER0_CC2
#  define GPIO_TIMER0_CC2 0
#endif
#ifndef GPIO_TIMER1_CC0
#  define GPIO_TIMER1_CC0 0
#endif
#ifndef GPIO_TIMER1_CC1
#  define GPIO_TIMER1_CC1 0
#endif
#ifndef GPIO_TIMER1_CC2
#  define GPIO_TIMER1_CC2 0
#endif
#ifndef GPIO_TIMER2_CC0
#  define GPIO_TIMER2_CC0 0
#endif
#ifndef GPIO_TIMER2_CC1
#  define GPIO_TIMER2_CC1 0
#endif
#ifndef GPIO_TIMER2_CC2
#  define GPIO_TIMER2_CC2 0
#endif
#ifndef GPIO_TIMER3_CC0
#  define GPIO_TIMER3_CC0 0
#endif
#ifndef GPIO_TIMER3_CC1
#  define GPIO_TIMER3_CC1 0
#endif
#ifndef GPIO_TIMER3_CC2
#  define GPIO_TIMER3_CC2 0
#endif
#ifndef GPIO_TIMER4_CC0
#  define GPIO_TIMER4_CC0 0
#endif
#ifndef GPIO_TIMER4_CC1
#  define GPIO_TIMER4_CC1 0
#endif
#ifndef GPIO_TIMER4_CC2
#  define GPIO_TIMER4_CC2 0
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* The lower half state; cast-compatible with pwm_lowerhalf_s */

struct efr32_pwm_s
{
  FAR const struct pwm_ops_s *ops;          /* PWM operations */
  uintptr_t     base;                       /* TIMER register base */
  uint32_t      clkenbit;                   /* Bus clock bit in CLKEN0 */
  uint32_t      maxtop;                     /* Counter width */
  gpio_pinset_t pins[EFR32_TIMER_NCC];      /* Output pins, 0 = none */
  uint8_t       timer;                      /* TIMER instance */
  bool          started;                    /* Output is running */
  uint8_t       actmask;                    /* Channels in PWM mode */
  uint8_t       invmask;                    /* Channels with OUTINV */
  uint8_t       idlemask;                   /* Channels idle high */
  uint32_t      presc;                      /* Prescaler value */
  uint32_t      top;                        /* Counter top value */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int efr32_pwm_setup(FAR struct pwm_lowerhalf_s *dev);
static int efr32_pwm_shutdown(FAR struct pwm_lowerhalf_s *dev);
static int efr32_pwm_start(FAR struct pwm_lowerhalf_s *dev,
                           FAR const struct pwm_info_s *info);
static int efr32_pwm_stop(FAR struct pwm_lowerhalf_s *dev);
static int efr32_pwm_ioctl(FAR struct pwm_lowerhalf_s *dev,
                           int cmd, unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct pwm_ops_s g_efr32_pwm_ops =
{
  .setup    = efr32_pwm_setup,
  .shutdown = efr32_pwm_shutdown,
  .start    = efr32_pwm_start,
  .stop     = efr32_pwm_stop,
  .ioctl    = efr32_pwm_ioctl,
};

#ifdef CONFIG_EFR32_TIMER0_PWM
static struct efr32_pwm_s g_efr32_pwm0 =
{
  .ops      = &g_efr32_pwm_ops,
  .base     = EFR32_TIMER0_BASE,
  .clkenbit = CMU_CLKEN0_TIMER0,
  .maxtop   = PWM_TOP32_MAX,
  .pins     =
  {
    GPIO_TIMER0_CC0, GPIO_TIMER0_CC1, GPIO_TIMER0_CC2
  },
  .timer    = 0,
};
#endif

#ifdef CONFIG_EFR32_TIMER1_PWM
static struct efr32_pwm_s g_efr32_pwm1 =
{
  .ops      = &g_efr32_pwm_ops,
  .base     = EFR32_TIMER1_BASE,
  .clkenbit = CMU_CLKEN0_TIMER1,
  .maxtop   = PWM_TOP32_MAX,
  .pins     =
  {
    GPIO_TIMER1_CC0, GPIO_TIMER1_CC1, GPIO_TIMER1_CC2
  },
  .timer    = 1,
};
#endif

#ifdef CONFIG_EFR32_TIMER2_PWM
static struct efr32_pwm_s g_efr32_pwm2 =
{
  .ops      = &g_efr32_pwm_ops,
  .base     = EFR32_TIMER2_BASE,
  .clkenbit = CMU_CLKEN0_TIMER2,
  .maxtop   = PWM_TOP16_MAX,
  .pins     =
  {
    GPIO_TIMER2_CC0, GPIO_TIMER2_CC1, GPIO_TIMER2_CC2
  },
  .timer    = 2,
};
#endif

#ifdef CONFIG_EFR32_TIMER3_PWM
static struct efr32_pwm_s g_efr32_pwm3 =
{
  .ops      = &g_efr32_pwm_ops,
  .base     = EFR32_TIMER3_BASE,
  .clkenbit = CMU_CLKEN0_TIMER3,
  .maxtop   = PWM_TOP16_MAX,
  .pins     =
  {
    GPIO_TIMER3_CC0, GPIO_TIMER3_CC1, GPIO_TIMER3_CC2
  },
  .timer    = 3,
};
#endif

#ifdef CONFIG_EFR32_TIMER4_PWM
static struct efr32_pwm_s g_efr32_pwm4 =
{
  .ops      = &g_efr32_pwm_ops,
  .base     = EFR32_TIMER4_BASE,
  .clkenbit = CMU_CLKEN0_TIMER4,
  .maxtop   = PWM_TOP16_MAX,
  .pins     =
  {
    GPIO_TIMER4_CC0, GPIO_TIMER4_CC1, GPIO_TIMER4_CC2
  },
  .timer    = 4,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline uint32_t efr32_pwm_getreg(FAR struct efr32_pwm_s *priv,
                                        unsigned int offset)
{
  return getreg32(priv->base + offset);
}

static inline void efr32_pwm_putreg(FAR struct efr32_pwm_s *priv,
                                    unsigned int offset, uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: efr32_pwm_syncwait
 *
 * Description:
 *   Wait until the previous write to a SYNC register has reached the
 *   counter clock domain.  Only meaningful while the TIMER is enabled.
 *
 ****************************************************************************/

static void efr32_pwm_syncwait(FAR struct efr32_pwm_s *priv)
{
  while ((efr32_pwm_getreg(priv, EFR32_TIMER_EN_OFFSET) &
          TIMER_EN_EN) != 0 &&
         (efr32_pwm_getreg(priv, EFR32_TIMER_STATUS_OFFSET) &
          TIMER_STATUS_SYNCBUSY) != 0)
    {
    }
}

/****************************************************************************
 * Name: efr32_pwm_putsync
 *
 * Description:
 *   Write a SYNC register (CMD, TOP, TOPB, CNT, CCn_CTRL, CCn_OC, CCn_OCB).
 *   These may only be written while the TIMER is enabled.
 *
 ****************************************************************************/

static void efr32_pwm_putsync(FAR struct efr32_pwm_s *priv,
                              unsigned int offset, uint32_t value)
{
  efr32_pwm_syncwait(priv);
  efr32_pwm_putreg(priv, offset, value);
}

/****************************************************************************
 * Name: efr32_pwm_disable
 *
 * Description:
 *   Stop the counter and disable the TIMER, so that its CONFIG registers
 *   can be written.
 *
 ****************************************************************************/

static void efr32_pwm_disable(FAR struct efr32_pwm_s *priv)
{
  if ((efr32_pwm_getreg(priv, EFR32_TIMER_EN_OFFSET) & TIMER_EN_EN) != 0)
    {
      efr32_pwm_putsync(priv, EFR32_TIMER_CMD_OFFSET, TIMER_CMD_STOP);
      efr32_pwm_syncwait(priv);
      efr32_pwm_putreg(priv, EFR32_TIMER_EN_OFFSET, 0);
    }

  while ((efr32_pwm_getreg(priv, EFR32_TIMER_EN_OFFSET) &
          TIMER_EN_DISABLING) != 0)
    {
    }
}

/****************************************************************************
 * Name: efr32_pwm_idle
 *
 * Description:
 *   Detach the channel outputs from the TIMER.  The pins then return to
 *   GPIO control, driven at the idle level of each channel.
 *
 ****************************************************************************/

static void efr32_pwm_idle(FAR struct efr32_pwm_s *priv)
{
  int cc;

  putreg32(0, EFR32_GPIO_TIMER_ROUTEEN(priv->timer));

  for (cc = 0; cc < EFR32_TIMER_NCC; cc++)
    {
      if (priv->pins[cc] != 0)
        {
          efr32_gpiowrite(priv->pins[cc], (priv->idlemask & (1 << cc)) != 0);
        }
    }
}

/****************************************************************************
 * Name: efr32_pwm_frequency
 *
 * Description:
 *   Find the smallest prescaler, then the top value, for a frequency.
 *   PWM period = (PRESC + 1) * (TOP + 1) clocks.
 *
 ****************************************************************************/

static int efr32_pwm_frequency(FAR struct efr32_pwm_s *priv,
                               uint32_t frequency, FAR uint32_t *presc,
                               FAR uint32_t *top)
{
  uint32_t cycles;
  uint32_t div;
  uint32_t count;

  if (frequency == 0 || frequency > BOARD_EM01GRPACLK_FREQUENCY / 2)
    {
      return -EINVAL;
    }

  /* Clocks per period, rounded to the nearest */

  cycles = (BOARD_EM01GRPACLK_FREQUENCY + frequency / 2) / frequency;

  div = (uint32_t)((cycles - 1) / ((uint64_t)priv->maxtop + 1));
  if (div > TIMER_CFG_PRESC_MAX)
    {
      return -EINVAL;
    }

  count = (cycles + (div + 1) / 2) / (div + 1);
  if (count < 2)
    {
      count = 2;
    }
  else if (count - 1 > priv->maxtop)
    {
      count = priv->maxtop + 1;
    }

  *presc = div;
  *top   = count - 1;
  return OK;
}

/****************************************************************************
 * Name: efr32_pwm_compare
 *
 * Description:
 *   Convert a duty cycle to a compare value.  The output is high while the
 *   counter is below the compare value: 0 gives a constant low and TOP + 1
 *   a constant high.  A duty of 0xffff or more counts as 100 %, which is
 *   how the applications pass 100 % in ub16.
 *
 ****************************************************************************/

static uint32_t efr32_pwm_compare(uint32_t top, ub16_t duty)
{
  if (duty >= b16ONE - 1)
    {
      return top + 1;
    }

  return (uint32_t)(((uint64_t)duty * ((uint64_t)top + 1) + b16HALF) >> 16);
}

/****************************************************************************
 * Name: efr32_pwm_setup
 *
 * Description:
 *   Enable the TIMER bus clock and configure the output pins at their idle
 *   level.  The pins are not routed to the TIMER until start.
 *
 ****************************************************************************/

static int efr32_pwm_setup(FAR struct pwm_lowerhalf_s *dev)
{
  FAR struct efr32_pwm_s *priv = (FAR struct efr32_pwm_s *)dev;
  int cc;

  pwminfo("TIMER%u\n", priv->timer);

  putreg32(priv->clkenbit, EFR32_CMU_CLKEN0_SET);

  efr32_pwm_disable(priv);
  putreg32(0, EFR32_GPIO_TIMER_ROUTEEN(priv->timer));

  priv->started  = false;
  priv->idlemask = 0;

  for (cc = 0; cc < EFR32_TIMER_NCC; cc++)
    {
      if (priv->pins[cc] != 0)
        {
          efr32_configgpio(priv->pins[cc]);
          efr32_gpiowrite(priv->pins[cc], false);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: efr32_pwm_shutdown
 *
 * Description:
 *   Stop the output, disable the TIMER and its bus clock, and disable the
 *   output pins.
 *
 ****************************************************************************/

static int efr32_pwm_shutdown(FAR struct pwm_lowerhalf_s *dev)
{
  FAR struct efr32_pwm_s *priv = (FAR struct efr32_pwm_s *)dev;
  int cc;

  pwminfo("TIMER%u\n", priv->timer);

  efr32_pwm_stop(dev);

  for (cc = 0; cc < EFR32_TIMER_NCC; cc++)
    {
      if (priv->pins[cc] != 0)
        {
          efr32_unconfiggpio(priv->pins[cc]);
        }
    }

  putreg32(priv->clkenbit, EFR32_CMU_CLKEN0_CLR);
  return OK;
}

/****************************************************************************
 * Name: efr32_pwm_start
 *
 * Description:
 *   Start the output, or change a running output.  A change of duty, or of
 *   frequency with the same prescaler, goes through the buffer registers
 *   and takes effect at the end of the current period.  Any other change
 *   restarts the counter.
 *
 ****************************************************************************/

static int efr32_pwm_start(FAR struct pwm_lowerhalf_s *dev,
                           FAR const struct pwm_info_s *info)
{
  FAR struct efr32_pwm_s *priv = (FAR struct efr32_pwm_s *)dev;
  uint32_t oc[EFR32_TIMER_NCC];
  uint32_t presc;
  uint32_t top;
  uint8_t actmask = 0;
  uint8_t invmask = 0;
  uint8_t idlemask = 0;
  irqstate_t flags;
  int ret;
  int cc;
  int i;

  DEBUGASSERT(info != NULL);

  ret = efr32_pwm_frequency(priv, info->frequency, &presc, &top);
  if (ret < 0)
    {
      pwmerr("ERROR: TIMER%u cannot make %" PRIu32 " Hz\n",
             priv->timer, (uint32_t)info->frequency);
      return ret;
    }

  /* Channel numbers 1-3 are the compare/capture channels CC0-CC2 */

  for (i = 0; i < CONFIG_PWM_NCHANNELS; i++)
    {
      FAR const struct pwm_chan_s *chan = &info->channels[i];

      if (chan->channel < 0)
        {
          break;
        }

      if (chan->channel == 0)
        {
          continue;
        }

      cc = chan->channel - 1;
      if (cc >= EFR32_TIMER_NCC || priv->pins[cc] == 0 ||
          chan->duty > b16ONE)
        {
          pwmerr("ERROR: TIMER%u channel %d not available\n",
                 priv->timer, chan->channel);
          return -EINVAL;
        }

      oc[cc]   = efr32_pwm_compare(top, chan->duty);
      actmask |= 1 << cc;

      if (chan->cpol == PWM_CPOL_LOW)
        {
          invmask |= 1 << cc;
        }

      if (chan->dcpol == PWM_DCPOL_HIGH)
        {
          idlemask |= 1 << cc;
        }
    }

  if (actmask == 0)
    {
      return -EINVAL;
    }

  pwminfo("TIMER%u %" PRIu32 " Hz presc %" PRIu32 " top %" PRIu32 "\n",
          priv->timer, (uint32_t)info->frequency, presc, top);

  flags = enter_critical_section();

  priv->idlemask = idlemask;

  if (priv->started && presc == priv->presc &&
      actmask == priv->actmask && invmask == priv->invmask)
    {
      /* Same layout: update through the buffers at the next overflow */

      if (top != priv->top)
        {
          efr32_pwm_putsync(priv, EFR32_TIMER_TOPB_OFFSET, top);
        }

      for (cc = 0; cc < EFR32_TIMER_NCC; cc++)
        {
          if ((actmask & (1 << cc)) != 0)
            {
              efr32_pwm_putsync(priv, EFR32_TIMER_CC_OCB_OFFSET(cc), oc[cc]);
            }
        }
    }
  else
    {
      /* CFG and CCn_CFG may only be written with the TIMER disabled */

      efr32_pwm_idle(priv);
      efr32_pwm_disable(priv);

      efr32_pwm_putreg(priv, EFR32_TIMER_CFG_OFFSET,
                       TIMER_CFG_MODE_UP | TIMER_CFG_CLKSEL_PRESC |
                       TIMER_CFG_PRESC(presc));

      for (cc = 0; cc < EFR32_TIMER_NCC; cc++)
        {
          efr32_pwm_putreg(priv, EFR32_TIMER_CC_CFG_OFFSET(cc),
                           (actmask & (1 << cc)) != 0 ?
                           TIMER_CC_CFG_MODE_PWM : TIMER_CC_CFG_MODE_OFF);
        }

      efr32_pwm_putreg(priv, EFR32_TIMER_EN_OFFSET, TIMER_EN_EN);

      for (cc = 0; cc < EFR32_TIMER_NCC; cc++)
        {
          if ((actmask & (1 << cc)) != 0)
            {
              efr32_pwm_putsync(priv, EFR32_TIMER_CC_CTRL_OFFSET(cc),
                                (invmask & (1 << cc)) != 0 ?
                                TIMER_CC_CTRL_OUTINV : 0);
              efr32_pwm_putsync(priv, EFR32_TIMER_CC_OC_OFFSET(cc), oc[cc]);
              putreg32(GPIO_ROUTE(GPIO_PORTNO(priv->pins[cc]),
                                  GPIO_PINNO(priv->pins[cc])),
                       EFR32_GPIO_TIMER_CCROUTE(priv->timer, cc));
            }
        }

      /* The output goes active on overflow.  Start the counter at TOP so
       * that the first overflow comes one clock after start, and the
       * first period is complete.
       */

      efr32_pwm_putsync(priv, EFR32_TIMER_TOP_OFFSET, top);
      efr32_pwm_putsync(priv, EFR32_TIMER_CNT_OFFSET, top);

      putreg32(actmask, EFR32_GPIO_TIMER_ROUTEEN(priv->timer));

      efr32_pwm_putsync(priv, EFR32_TIMER_CMD_OFFSET, TIMER_CMD_START);
    }

  priv->presc   = presc;
  priv->top     = top;
  priv->actmask = actmask;
  priv->invmask = invmask;
  priv->started = true;

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: efr32_pwm_stop
 *
 * Description:
 *   Stop the output.  The pins return to GPIO control at their idle level
 *   (low, or high for channels started with dcpol PWM_DCPOL_HIGH).
 *
 ****************************************************************************/

static int efr32_pwm_stop(FAR struct pwm_lowerhalf_s *dev)
{
  FAR struct efr32_pwm_s *priv = (FAR struct efr32_pwm_s *)dev;
  irqstate_t flags;

  pwminfo("TIMER%u\n", priv->timer);

  flags = enter_critical_section();

  efr32_pwm_idle(priv);
  efr32_pwm_disable(priv);
  priv->started = false;

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: efr32_pwm_ioctl
 *
 * Description:
 *   No platform-specific commands.
 *
 ****************************************************************************/

static int efr32_pwm_ioctl(FAR struct pwm_lowerhalf_s *dev,
                           int cmd, unsigned long arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_pwminitialize
 *
 * Description:
 *   Return the PWM lower half of one TIMER, to be registered with
 *   pwm_register().
 *
 * Input Parameters:
 *   timer - The TIMER instance, 0-4
 *
 * Returned Value:
 *   The lower half on success; NULL if the TIMER is not enabled for PWM
 *   or the board defines no output pin for it.
 *
 ****************************************************************************/

FAR struct pwm_lowerhalf_s *efr32_pwminitialize(int timer)
{
  FAR struct efr32_pwm_s *priv;

  switch (timer)
    {
#ifdef CONFIG_EFR32_TIMER0_PWM
      case 0:
        priv = &g_efr32_pwm0;
        break;
#endif

#ifdef CONFIG_EFR32_TIMER1_PWM
      case 1:
        priv = &g_efr32_pwm1;
        break;
#endif

#ifdef CONFIG_EFR32_TIMER2_PWM
      case 2:
        priv = &g_efr32_pwm2;
        break;
#endif

#ifdef CONFIG_EFR32_TIMER3_PWM
      case 3:
        priv = &g_efr32_pwm3;
        break;
#endif

#ifdef CONFIG_EFR32_TIMER4_PWM
      case 4:
        priv = &g_efr32_pwm4;
        break;
#endif

      default:
        pwmerr("ERROR: TIMER%d is not enabled for PWM\n", timer);
        return NULL;
    }

  if (priv->pins[0] == 0 && priv->pins[1] == 0 && priv->pins[2] == 0)
    {
      pwmerr("ERROR: no GPIO_TIMER%d_CCn pin in board.h\n", timer);
      return NULL;
    }

  return (FAR struct pwm_lowerhalf_s *)priv;
}
