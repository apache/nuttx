/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_pwm.c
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
#include <inttypes.h>
#include <errno.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/timers/pwm.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_gpio.h"
#include "gd32h7_pwm.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_timer.h"

#ifdef CONFIG_GD32H7_PWM

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Number of output channels (CH0..CH3) of a timer */

#define GD32_PWM_CHAN_MAX      4

/* Output pin of each channel.  A channel that is not enabled in Kconfig
 * has no pin (0) and is refused by pwm_start().
 */

#ifdef CONFIG_GD32H7_TIMER0_CH0
#  ifndef GPIO_TIMER0_CH0OUT
#    error "CONFIG_GD32H7_TIMER0_CH0 needs GPIO_TIMER0_CH0OUT in board.h"
#  endif
#  define PWM_TIMER0_CH0_PIN  GPIO_TIMER0_CH0OUT
#else
#  define PWM_TIMER0_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_CH1
#  ifndef GPIO_TIMER0_CH1OUT
#    error "CONFIG_GD32H7_TIMER0_CH1 needs GPIO_TIMER0_CH1OUT in board.h"
#  endif
#  define PWM_TIMER0_CH1_PIN  GPIO_TIMER0_CH1OUT
#else
#  define PWM_TIMER0_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_CH2
#  ifndef GPIO_TIMER0_CH2OUT
#    error "CONFIG_GD32H7_TIMER0_CH2 needs GPIO_TIMER0_CH2OUT in board.h"
#  endif
#  define PWM_TIMER0_CH2_PIN  GPIO_TIMER0_CH2OUT
#else
#  define PWM_TIMER0_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER0_CH3
#  ifndef GPIO_TIMER0_CH3OUT
#    error "CONFIG_GD32H7_TIMER0_CH3 needs GPIO_TIMER0_CH3OUT in board.h"
#  endif
#  define PWM_TIMER0_CH3_PIN  GPIO_TIMER0_CH3OUT
#else
#  define PWM_TIMER0_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER1_CH0
#  ifndef GPIO_TIMER1_CH0OUT
#    error "CONFIG_GD32H7_TIMER1_CH0 needs GPIO_TIMER1_CH0OUT in board.h"
#  endif
#  define PWM_TIMER1_CH0_PIN  GPIO_TIMER1_CH0OUT
#else
#  define PWM_TIMER1_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER1_CH1
#  ifndef GPIO_TIMER1_CH1OUT
#    error "CONFIG_GD32H7_TIMER1_CH1 needs GPIO_TIMER1_CH1OUT in board.h"
#  endif
#  define PWM_TIMER1_CH1_PIN  GPIO_TIMER1_CH1OUT
#else
#  define PWM_TIMER1_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER1_CH2
#  ifndef GPIO_TIMER1_CH2OUT
#    error "CONFIG_GD32H7_TIMER1_CH2 needs GPIO_TIMER1_CH2OUT in board.h"
#  endif
#  define PWM_TIMER1_CH2_PIN  GPIO_TIMER1_CH2OUT
#else
#  define PWM_TIMER1_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER1_CH3
#  ifndef GPIO_TIMER1_CH3OUT
#    error "CONFIG_GD32H7_TIMER1_CH3 needs GPIO_TIMER1_CH3OUT in board.h"
#  endif
#  define PWM_TIMER1_CH3_PIN  GPIO_TIMER1_CH3OUT
#else
#  define PWM_TIMER1_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER2_CH0
#  ifndef GPIO_TIMER2_CH0OUT
#    error "CONFIG_GD32H7_TIMER2_CH0 needs GPIO_TIMER2_CH0OUT in board.h"
#  endif
#  define PWM_TIMER2_CH0_PIN  GPIO_TIMER2_CH0OUT
#else
#  define PWM_TIMER2_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER2_CH1
#  ifndef GPIO_TIMER2_CH1OUT
#    error "CONFIG_GD32H7_TIMER2_CH1 needs GPIO_TIMER2_CH1OUT in board.h"
#  endif
#  define PWM_TIMER2_CH1_PIN  GPIO_TIMER2_CH1OUT
#else
#  define PWM_TIMER2_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER2_CH2
#  ifndef GPIO_TIMER2_CH2OUT
#    error "CONFIG_GD32H7_TIMER2_CH2 needs GPIO_TIMER2_CH2OUT in board.h"
#  endif
#  define PWM_TIMER2_CH2_PIN  GPIO_TIMER2_CH2OUT
#else
#  define PWM_TIMER2_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER2_CH3
#  ifndef GPIO_TIMER2_CH3OUT
#    error "CONFIG_GD32H7_TIMER2_CH3 needs GPIO_TIMER2_CH3OUT in board.h"
#  endif
#  define PWM_TIMER2_CH3_PIN  GPIO_TIMER2_CH3OUT
#else
#  define PWM_TIMER2_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER3_CH0
#  ifndef GPIO_TIMER3_CH0OUT
#    error "CONFIG_GD32H7_TIMER3_CH0 needs GPIO_TIMER3_CH0OUT in board.h"
#  endif
#  define PWM_TIMER3_CH0_PIN  GPIO_TIMER3_CH0OUT
#else
#  define PWM_TIMER3_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER3_CH1
#  ifndef GPIO_TIMER3_CH1OUT
#    error "CONFIG_GD32H7_TIMER3_CH1 needs GPIO_TIMER3_CH1OUT in board.h"
#  endif
#  define PWM_TIMER3_CH1_PIN  GPIO_TIMER3_CH1OUT
#else
#  define PWM_TIMER3_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER3_CH2
#  ifndef GPIO_TIMER3_CH2OUT
#    error "CONFIG_GD32H7_TIMER3_CH2 needs GPIO_TIMER3_CH2OUT in board.h"
#  endif
#  define PWM_TIMER3_CH2_PIN  GPIO_TIMER3_CH2OUT
#else
#  define PWM_TIMER3_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER3_CH3
#  ifndef GPIO_TIMER3_CH3OUT
#    error "CONFIG_GD32H7_TIMER3_CH3 needs GPIO_TIMER3_CH3OUT in board.h"
#  endif
#  define PWM_TIMER3_CH3_PIN  GPIO_TIMER3_CH3OUT
#else
#  define PWM_TIMER3_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER4_CH0
#  ifndef GPIO_TIMER4_CH0OUT
#    error "CONFIG_GD32H7_TIMER4_CH0 needs GPIO_TIMER4_CH0OUT in board.h"
#  endif
#  define PWM_TIMER4_CH0_PIN  GPIO_TIMER4_CH0OUT
#else
#  define PWM_TIMER4_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER4_CH1
#  ifndef GPIO_TIMER4_CH1OUT
#    error "CONFIG_GD32H7_TIMER4_CH1 needs GPIO_TIMER4_CH1OUT in board.h"
#  endif
#  define PWM_TIMER4_CH1_PIN  GPIO_TIMER4_CH1OUT
#else
#  define PWM_TIMER4_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER4_CH2
#  ifndef GPIO_TIMER4_CH2OUT
#    error "CONFIG_GD32H7_TIMER4_CH2 needs GPIO_TIMER4_CH2OUT in board.h"
#  endif
#  define PWM_TIMER4_CH2_PIN  GPIO_TIMER4_CH2OUT
#else
#  define PWM_TIMER4_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER4_CH3
#  ifndef GPIO_TIMER4_CH3OUT
#    error "CONFIG_GD32H7_TIMER4_CH3 needs GPIO_TIMER4_CH3OUT in board.h"
#  endif
#  define PWM_TIMER4_CH3_PIN  GPIO_TIMER4_CH3OUT
#else
#  define PWM_TIMER4_CH3_PIN  0
#endif

#ifdef CONFIG_GD32H7_TIMER7_CH0
#  ifndef GPIO_TIMER7_CH0OUT
#    error "CONFIG_GD32H7_TIMER7_CH0 needs GPIO_TIMER7_CH0OUT in board.h"
#  endif
#  define PWM_TIMER7_CH0_PIN  GPIO_TIMER7_CH0OUT
#else
#  define PWM_TIMER7_CH0_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_CH1
#  ifndef GPIO_TIMER7_CH1OUT
#    error "CONFIG_GD32H7_TIMER7_CH1 needs GPIO_TIMER7_CH1OUT in board.h"
#  endif
#  define PWM_TIMER7_CH1_PIN  GPIO_TIMER7_CH1OUT
#else
#  define PWM_TIMER7_CH1_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_CH2
#  ifndef GPIO_TIMER7_CH2OUT
#    error "CONFIG_GD32H7_TIMER7_CH2 needs GPIO_TIMER7_CH2OUT in board.h"
#  endif
#  define PWM_TIMER7_CH2_PIN  GPIO_TIMER7_CH2OUT
#else
#  define PWM_TIMER7_CH2_PIN  0
#endif
#ifdef CONFIG_GD32H7_TIMER7_CH3
#  ifndef GPIO_TIMER7_CH3OUT
#    error "CONFIG_GD32H7_TIMER7_CH3 needs GPIO_TIMER7_CH3OUT in board.h"
#  endif
#  define PWM_TIMER7_CH3_PIN  GPIO_TIMER7_CH3OUT
#else
#  define PWM_TIMER7_CH3_PIN  0
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This structure represents the state of one PWM timer */

struct gd32_pwmtimer_s
{
  const struct pwm_ops_s *ops;     /* PWM operations (must be first) */
  uint8_t  timid;                  /* Timer ID {0,1,2,3,4,7} */
  bool     advanced;               /* Advanced: CCHP output enable, CREP0 */
  bool     timer32;                /* 32-bit counter (TIMER1/4) */
  bool     mode1;                  /* PWM mode 1: pulse at period end */
  uint32_t base;                   /* Timer register base address */
  uint32_t rcuen;                  /* RCU clock enable register */
  uint32_t rcurst;                 /* RCU reset register */
  uint32_t rcubit;                 /* Bit of the timer in both registers */
  uint32_t pclk;                   /* Frequency of CK_TIMER */

  /* Output pin of each channel CHm, 0 if the channel is not used */

  uint32_t pincfg[GD32_PWM_CHAN_MAX];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Register access */

static uint32_t pwm_getreg(struct gd32_pwmtimer_s *priv, int offset);
static void pwm_putreg(struct gd32_pwmtimer_s *priv, int offset,
                       uint32_t value);
static void pwm_modifyreg(struct gd32_pwmtimer_s *priv, int offset,
                          uint32_t clrbits, uint32_t setbits);

/* Helpers */

static int  pwm_timer(struct gd32_pwmtimer_s *priv,
                      const struct pwm_info_s *info);
static void pwm_disable_outputs(struct gd32_pwmtimer_s *priv);

/* PWM driver methods */

static int pwm_setup(struct pwm_lowerhalf_s *dev);
static int pwm_shutdown(struct pwm_lowerhalf_s *dev);
static int pwm_start(struct pwm_lowerhalf_s *dev,
                     const struct pwm_info_s *info);
static int pwm_stop(struct pwm_lowerhalf_s *dev);
static int pwm_ioctl(struct pwm_lowerhalf_s *dev, int cmd,
                     unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct pwm_ops_s g_pwmops =
{
  .setup       = pwm_setup,
  .shutdown    = pwm_shutdown,
  .start       = pwm_start,
  .stop        = pwm_stop,
  .ioctl       = pwm_ioctl,
};

#ifdef CONFIG_GD32H7_TIMER0_PWM
static struct gd32_pwmtimer_s g_pwm0 =
{
  .ops         = &g_pwmops,
  .timid       = 0,
  .advanced    = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER0_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER0_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER0EN,
  .pclk        = BOARD_TIMER0_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER0_CH0_PIN, PWM_TIMER0_CH1_PIN,
    PWM_TIMER0_CH2_PIN, PWM_TIMER0_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER1_PWM
static struct gd32_pwmtimer_s g_pwm1 =
{
  .ops         = &g_pwmops,
  .timid       = 1,
  .advanced    = false,
  .timer32     = true,
#ifdef CONFIG_GD32H7_TIMER1_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER1_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER1EN,
  .pclk        = BOARD_TIMER1_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER1_CH0_PIN, PWM_TIMER1_CH1_PIN,
    PWM_TIMER1_CH2_PIN, PWM_TIMER1_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER2_PWM
static struct gd32_pwmtimer_s g_pwm2 =
{
  .ops         = &g_pwmops,
  .timid       = 2,
  .advanced    = false,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER2_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER2_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER2EN,
  .pclk        = BOARD_TIMER2_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER2_CH0_PIN, PWM_TIMER2_CH1_PIN,
    PWM_TIMER2_CH2_PIN, PWM_TIMER2_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER3_PWM
static struct gd32_pwmtimer_s g_pwm3 =
{
  .ops         = &g_pwmops,
  .timid       = 3,
  .advanced    = false,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER3_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER3_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER3EN,
  .pclk        = BOARD_TIMER3_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER3_CH0_PIN, PWM_TIMER3_CH1_PIN,
    PWM_TIMER3_CH2_PIN, PWM_TIMER3_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER4_PWM
static struct gd32_pwmtimer_s g_pwm4 =
{
  .ops         = &g_pwmops,
  .timid       = 4,
  .advanced    = false,
  .timer32     = true,
#ifdef CONFIG_GD32H7_TIMER4_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER4_BASE,
  .rcuen       = GD32H7_RCU_APB1EN,
  .rcurst      = GD32H7_RCU_APB1RST,
  .rcubit      = RCU_APB1EN_TIMER4EN,
  .pclk        = BOARD_TIMER4_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER4_CH0_PIN, PWM_TIMER4_CH1_PIN,
    PWM_TIMER4_CH2_PIN, PWM_TIMER4_CH3_PIN
  },
};
#endif

#ifdef CONFIG_GD32H7_TIMER7_PWM
static struct gd32_pwmtimer_s g_pwm7 =
{
  .ops         = &g_pwmops,
  .timid       = 7,
  .advanced    = true,
  .timer32     = false,
#ifdef CONFIG_GD32H7_TIMER7_PWM_MODE1
  .mode1       = true,
#endif
  .base        = GD32H7_TIMER7_BASE,
  .rcuen       = GD32H7_RCU_APB2EN,
  .rcurst      = GD32H7_RCU_APB2RST,
  .rcubit      = RCU_APB2EN_TIMER7EN,
  .pclk        = BOARD_TIMER7_FREQUENCY,
  .pincfg      =
  {
    PWM_TIMER7_CH0_PIN, PWM_TIMER7_CH1_PIN,
    PWM_TIMER7_CH2_PIN, PWM_TIMER7_CH3_PIN
  },
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pwm_getreg
 ****************************************************************************/

static uint32_t pwm_getreg(struct gd32_pwmtimer_s *priv, int offset)
{
  return getreg32(priv->base + offset);
}

/****************************************************************************
 * Name: pwm_putreg
 ****************************************************************************/

static void pwm_putreg(struct gd32_pwmtimer_s *priv, int offset,
                       uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: pwm_modifyreg
 ****************************************************************************/

static void pwm_modifyreg(struct gd32_pwmtimer_s *priv, int offset,
                          uint32_t clrbits, uint32_t setbits)
{
  modifyreg32(priv->base + offset, clrbits, setbits);
}

/****************************************************************************
 * Name: pwm_disable_outputs
 *
 * Description:
 *   Disable every output of the timer and stop the counter.
 *
 ****************************************************************************/

static void pwm_disable_outputs(struct gd32_pwmtimer_s *priv)
{
  /* Disable the counter and all of the channel outputs */

  pwm_modifyreg(priv, GD32H7_TIMER_CTL0_OFFSET, TIMER_CTL0_CEN, 0);
  pwm_putreg(priv, GD32H7_TIMER_CHCTL2_OFFSET, 0);

  /* Disable the primary output of the advanced timers */

  if (priv->advanced)
    {
      pwm_modifyreg(priv, GD32H7_TIMER_CCHP_OFFSET, TIMER_CCHP_POEN, 0);
#ifdef CONFIG_GD32H7_GD32H77X_78X
      pwm_modifyreg(priv, GD32H7_TIMER_CHBRKCTL_OFFSET,
                    TIMER_CHBRKCTL_CHPOEN_MASK, 0);
#endif
    }
}

/****************************************************************************
 * Name: pwm_timer
 *
 * Description:
 *   (Re-)configure the timer resolution and the channel duty cycles.
 *
 ****************************************************************************/

static int pwm_timer(struct gd32_pwmtimer_s *priv,
                     const struct pwm_info_s *info)
{
  uint64_t ticks;
  uint64_t carmax;
  uint64_t prescaler;
  uint32_t period;
  uint32_t chctl0;
  uint32_t chctl1;
  uint32_t chctl2;
  uint32_t ctl0;
  bool     reload;
  int      i;

  if (info->frequency == 0)
    {
      return -EINVAL;
    }

  /* Number of CK_TIMER cycles in one period of the pulse train */

#ifdef CONFIG_PWM_FREQUENCY_FIXED
  ticks = ((uint64_t)priv->pclk << 32) / info->frequency;
#else
  ticks = (uint64_t)priv->pclk / info->frequency;
#endif

  /* The period is at most carmax counter cycles, so that a compare value
   * of 'period' (100 % duty) still fits in the CHxCV register.  Select the
   * smallest prescaler that brings the period within that range, for the
   * best duty cycle resolution.
   */

  carmax    = priv->timer32 ? TIMER_CAR_MAX32 : TIMER_CAR_MAX16;
  prescaler = (ticks + carmax - 1) / carmax;
  if (prescaler < 1)
    {
      prescaler = 1;
    }

  if (prescaler > TIMER_PSC_MAX + 1)
    {
      pwmerr("ERROR: TIMER%u frequency too low\n", priv->timid);
      return -EINVAL;
    }

  period = (uint32_t)(ticks / prescaler);
  if (period < 2)
    {
      pwmerr("ERROR: TIMER%u frequency too high\n", priv->timid);
      return -EINVAL;
    }

  pwminfo("TIMER%u CK_TIMER: %" PRIu32 " PSC: %" PRIu32 " CAR: %" PRIu32
          "\n", priv->timid, priv->pclk, (uint32_t)prescaler - 1,
          period - 1);

  /* Check the requested channels before the timer is touched.  The upper
   * half numbers the channels from 1; channel 0 is skipped and channel -1
   * ends the list.
   */

  for (i = 0; i < CONFIG_PWM_NCHANNELS; i++)
    {
      int8_t channel = info->channels[i].channel;

      if (channel < 0)
        {
          break;
        }

      if (channel > 0 && (channel > GD32_PWM_CHAN_MAX ||
                          priv->pincfg[channel - 1] == 0))
        {
          pwmerr("ERROR: TIMER%u has no channel %d\n",
                 priv->timid, channel);
          return -EINVAL;
        }
    }

  /* A running timer with the same time base only gets new compare values,
   * which its shadow registers load at the next update event: the period
   * in progress is not cut.  Otherwise the timer is stopped and set up
   * again.
   */

  ctl0   = pwm_getreg(priv, GD32H7_TIMER_CTL0_OFFSET);
  reload = (ctl0 & TIMER_CTL0_CEN) == 0 ||
           pwm_getreg(priv, GD32H7_TIMER_PSC_OFFSET) != prescaler - 1 ||
           pwm_getreg(priv, GD32H7_TIMER_CAR_OFFSET) != period - 1;

  if (reload)
    {
      /* Stop the timer, then edge aligned, up counting, auto-reload
       * preloaded.
       */

      ctl0 &= ~(TIMER_CTL0_CEN | TIMER_CTL0_DIR | TIMER_CTL0_CAM_MASK |
                TIMER_CTL0_CKDIV_MASK | TIMER_CTL0_SPM |
                TIMER_CTL0_UPIFBUEN);
      ctl0 |= TIMER_CTL0_CAM_EDGE | TIMER_CTL0_CKDIV_DIV1 | TIMER_CTL0_ARSE;
      pwm_putreg(priv, GD32H7_TIMER_CTL0_OFFSET, ctl0);

      pwm_putreg(priv, GD32H7_TIMER_PSC_OFFSET, prescaler - 1);
      pwm_putreg(priv, GD32H7_TIMER_CAR_OFFSET, period - 1);

      /* No repetition on the timers that have a repetition counter */

      if (priv->advanced)
        {
          pwm_putreg(priv, GD32H7_TIMER_CREP0_OFFSET, 0);
        }
    }

  chctl0 = pwm_getreg(priv, GD32H7_TIMER_CHCTL0_OFFSET);
  chctl1 = pwm_getreg(priv, GD32H7_TIMER_CHCTL1_OFFSET);
  chctl2 = pwm_getreg(priv, GD32H7_TIMER_CHCTL2_OFFSET);

  /* Configure the requested channels */

  for (i = 0; i < CONFIG_PWM_NCHANNELS; i++)
    {
      uint32_t chctl;
      uint32_t ccr;
      int8_t   channel;
      int      index;

      channel = info->channels[i].channel;

      if (channel < 0)
        {
          break;
        }

      if (channel == 0)
        {
          continue;
        }

      index = channel - 1;

      /* Number of counter cycles of the active pulse, rounded to the
       * nearest cycle (at high frequencies a period has only a few
       * cycles and truncation would always shorten the pulse):
       *
       *   ccr / period = duty / 65536
       */

      ccr = ((uint64_t)period * info->channels[i].duty + 0x8000) >> 16;
      if (ccr > period)
        {
          ccr = period;
        }

      /* PWM mode 0 keeps the output active while CNT < CHxCV, PWM mode 1
       * while CNT >= CHxCV.  Both give the same duty cycle; with mode 1
       * the pulse ends the period instead of starting it.
       */

      chctl = TIMER_CHCTL_CHMS_OUTPUT | TIMER_CHCTL_CHCOMSEN;

      if (priv->mode1)
        {
          chctl |= TIMER_CHCTL_CHCOMCTL_PWM1;
          ccr    = period - ccr;
        }
      else
        {
          chctl |= TIMER_CHCTL_CHCOMCTL_PWM0;
        }

      if (index < 2)
        {
          chctl0 &= ~TIMER_CHCTL_MASK(index);
          chctl0 |= chctl << TIMER_CHCTL_SHIFT(index);
        }
      else
        {
          chctl1 &= ~TIMER_CHCTL_MASK(index);
          chctl1 |= chctl << TIMER_CHCTL_SHIFT(index);
        }

      /* Output polarity and output enable.  The multi mode channel of the
       * advanced timers (MCHxEN) stays disabled.
       */

      chctl2 &= ~TIMER_CHCTL2_MASK(index);
      chctl2 |= TIMER_CHCTL2_CHEN(index);

      if (info->channels[i].cpol == PWM_CPOL_LOW)
        {
          chctl2 |= TIMER_CHCTL2_CHP(index);
        }

      pwm_putreg(priv, GD32H7_TIMER_CHCV_OFFSET(index), ccr);

#ifdef CONFIG_GD32H7_GD32H77X_78X
      /* This line has one more output enable per channel */

      if (priv->advanced)
        {
          pwm_modifyreg(priv, GD32H7_TIMER_CHBRKCTL_OFFSET, 0,
                        TIMER_CHBRKCTL_CHPOEN(index));
        }
#endif
    }

  pwm_putreg(priv, GD32H7_TIMER_CHCTL0_OFFSET, chctl0);
  pwm_putreg(priv, GD32H7_TIMER_CHCTL1_OFFSET, chctl1);
  pwm_putreg(priv, GD32H7_TIMER_CHCTL2_OFFSET, chctl2);

  /* Enable the primary output of the advanced timers */

  if (priv->advanced)
    {
      pwm_modifyreg(priv, GD32H7_TIMER_CCHP_OFFSET, 0, TIMER_CCHP_POEN);
    }

  if (reload)
    {
      /* Generate an update event to load the shadow registers, then start
       * the counter.
       */

      pwm_putreg(priv, GD32H7_TIMER_SWEVG_OFFSET, TIMER_SWEVG_UPG);
      pwm_modifyreg(priv, GD32H7_TIMER_CTL0_OFFSET, 0, TIMER_CTL0_CEN);
    }

  return OK;
}

/****************************************************************************
 * Name: pwm_setup
 *
 * Description:
 *   This method is called when the driver is opened.  The lower half driver
 *   configures and initializes the device so that it is ready for use.  It
 *   does not start the timer.
 *
 ****************************************************************************/

static int pwm_setup(struct pwm_lowerhalf_s *dev)
{
  struct gd32_pwmtimer_s *priv = (struct gd32_pwmtimer_s *)dev;
  int i;

  /* Enable the timer clock and reset the timer */

  modifyreg32(priv->rcuen, 0, priv->rcubit);
  modifyreg32(priv->rcurst, 0, priv->rcubit);
  modifyreg32(priv->rcurst, priv->rcubit, 0);

  /* Configure the output pins of the enabled channels */

  for (i = 0; i < GD32_PWM_CHAN_MAX; i++)
    {
      if (priv->pincfg[i] != 0)
        {
          gd32_gpio_config(priv->pincfg[i]);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: pwm_shutdown
 *
 * Description:
 *   This method is called when the driver is closed.  The lower half driver
 *   stops the pulsed output and puts the timer in its reset state.
 *
 ****************************************************************************/

static int pwm_shutdown(struct pwm_lowerhalf_s *dev)
{
  struct gd32_pwmtimer_s *priv = (struct gd32_pwmtimer_s *)dev;

  /* Make sure that the outputs are inactive */

  pwm_stop(dev);

  /* Turn the timer clock off */

  modifyreg32(priv->rcuen, priv->rcubit, 0);

  return OK;
}

/****************************************************************************
 * Name: pwm_start
 *
 * Description:
 *   (Re-)initialize the timer resources and start the pulsed output.
 *
 ****************************************************************************/

static int pwm_start(struct pwm_lowerhalf_s *dev,
                     const struct pwm_info_s *info)
{
  struct gd32_pwmtimer_s *priv = (struct gd32_pwmtimer_s *)dev;

  return pwm_timer(priv, info);
}

/****************************************************************************
 * Name: pwm_stop
 *
 * Description:
 *   Stop the pulsed output and reset the timer resources.
 *
 ****************************************************************************/

static int pwm_stop(struct pwm_lowerhalf_s *dev)
{
  struct gd32_pwmtimer_s *priv = (struct gd32_pwmtimer_s *)dev;
  irqstate_t flags;

  flags = enter_critical_section();

  pwm_disable_outputs(priv);

  /* Reset the channel configuration and the counter */

  pwm_putreg(priv, GD32H7_TIMER_CHCTL0_OFFSET, 0);
  pwm_putreg(priv, GD32H7_TIMER_CHCTL1_OFFSET, 0);
  pwm_putreg(priv, GD32H7_TIMER_DMAINTEN_OFFSET, 0);
  pwm_putreg(priv, GD32H7_TIMER_INTF_OFFSET, 0);
  pwm_putreg(priv, GD32H7_TIMER_CNT_OFFSET, 0);

  leave_critical_section(flags);

  return OK;
}

/****************************************************************************
 * Name: pwm_ioctl
 *
 * Description:
 *   Lower half logic may support platform-specific ioctl commands.
 *
 ****************************************************************************/

static int pwm_ioctl(struct pwm_lowerhalf_s *dev, int cmd,
                     unsigned long arg)
{
  /* There are no platform-specific ioctl commands */

  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_pwminitialize
 *
 * Description:
 *   Initialize one timer for use with the upper level PWM driver.
 *
 * Input Parameters:
 *   timer - A number identifying the timer use: {0,1,2,3,4,7}
 *
 * Returned Value:
 *   On success, a pointer to the lower half PWM driver is returned.  NULL
 *   is returned on any failure.
 *
 ****************************************************************************/

struct pwm_lowerhalf_s *gd32_pwminitialize(int timer)
{
  struct gd32_pwmtimer_s *lower;

  pwminfo("TIMER%d\n", timer);

  switch (timer)
    {
#ifdef CONFIG_GD32H7_TIMER0_PWM
      case 0:
        lower = &g_pwm0;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER1_PWM
      case 1:
        lower = &g_pwm1;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER2_PWM
      case 2:
        lower = &g_pwm2;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER3_PWM
      case 3:
        lower = &g_pwm3;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER4_PWM
      case 4:
        lower = &g_pwm4;
        break;
#endif

#ifdef CONFIG_GD32H7_TIMER7_PWM
      case 7:
        lower = &g_pwm7;
        break;
#endif

      default:
        pwmerr("ERROR: No such timer configured: %d\n", timer);
        return NULL;
    }

  return (struct pwm_lowerhalf_s *)lower;
}

#endif /* CONFIG_GD32H7_PWM */
