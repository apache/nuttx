/****************************************************************************
 * arch/arm/src/common/stm32/stm32_pulsecount.c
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
#include <stdio.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "stm32_pulsecount.h"
#include "stm32.h"
#include "stm32_tim.h"

/* Generalized pulse count support for all STM32 families */

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Timer Definitions ********************************************************/

/* Pulsecount is supported by advanced timers only. */

#define TIMTYPE_ADVANCED  5
#define TIMTYPE_TIM1      TIMTYPE_ADVANCED
#define TIMTYPE_TIM8      TIMTYPE_ADVANCED

/* Advanced timer clock source, RCC EN offset, enable bit,
 * RCC RST offset, reset bit to use
 */

#define TIMCLK_TIM1      STM32_TIM1_CLKIN
#define TIMRCCEN_TIM1    STM32_RCC_APB2ENR
#define TIMEN_TIM1       RCC_APB2ENR_TIM1EN
#define TIMRCCRST_TIM1   STM32_RCC_APB2RSTR
#define TIMRST_TIM1      RCC_APB2RSTR_TIM1RST
#define TIMCLK_TIM8      STM32_TIM8_CLKIN
#define TIMRCCEN_TIM8    STM32_RCC_APB2ENR
#define TIMEN_TIM8       RCC_APB2ENR_TIM8EN
#define TIMRCCRST_TIM8   STM32_RCC_APB2RSTR
#define TIMRST_TIM8      RCC_APB2RSTR_TIM8RST

/* Default GPIO pins state */

#if defined(CONFIG_STM32_STM32F10XX)
#  define PINCFG_DEFAULT (GPIO_INPUT | GPIO_CNF_INFLOAT | GPIO_MODE_INPUT)
#else
#  define PINCFG_DEFAULT (GPIO_INPUT | GPIO_FLOAT)
#endif

#define PULSECOUNT_POL_NEG      1
#define PULSECOUNT_IDLE_ACTIVE  1

/* A pulse train is given to the timer in batches: one batch is the number
 * of pulses that one load of the repetition counter generates.  The update
 * interrupt at the start of a batch prepares what follows that batch, and
 * it has to be done before the batch ends.  No batch that is followed by
 * another one is shorter than this time.
 */

#define PULSECOUNT_GUARD_USEC   CONFIG_STM32_PULSECOUNT_GUARD_USEC

/* Debug ********************************************************************/

#ifdef CONFIG_DEBUG_TIMER_INFO
#  define pulsecount_dumpgpio(p,m) stm32_dumpgpio(p,m)
#else
#  define pulsecount_dumpgpio(p,m)
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Pulsecount output configuration */

struct stm32_out_s
{
  uint8_t  in_use:1;
  uint8_t  pol:1;
  uint8_t  idle:1;
  uint8_t  nout:1;    /* The complementary output (CHxN) of the channel */
  uint8_t  _res:4;
  uint32_t pincfg;
};

/* Pulsecount channel configuration */

struct stm32_chan_s
{
  uint8_t            channel;
  struct stm32_out_s out1;
};

/* The timing of a pulse train in timer units */

struct stm32_train_s
{
  uint16_t psc;    /* Prescaler register value */
  uint16_t arr;    /* Auto-reload register value: the period minus one */
  uint16_t ccr;    /* Compare register value: the low time */
  uint32_t count;  /* Number of pulses */
  uint32_t guard;  /* Number of pulses in PULSECOUNT_GUARD_USEC */
};

/* This structure represents the state of one pulsecount timer */

struct stm32_tim_s
{
  struct stm32_chan_s  channel;
  uint8_t              timid:5;
  uint8_t              timtype:3;
  uint8_t              t_dts:3;
  uint8_t              _res:5;
  uint8_t              irq;
  bool                 stopping;  /* The timer stops after the active batch */
  bool                 queued;    /* 'next' is to follow the running train */
  bool                 chained;   /* 'next' is loaded on the next update */
  uint32_t             remaining; /* Pulses not yet given to the timer */
  uint32_t             guard;     /* Pulses in PULSECOUNT_GUARD_USEC */
  uint32_t             base;
  uint32_t             pclk;
  void                *handle;
  struct stm32_train_s next;      /* The queued pulse train */
};

struct stm32_pulsecount_s
{
  const struct pulsecount_ops_s *ops;
  struct stm32_tim_s *timer;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Register access */

static uint32_t pulsecount_getreg(struct stm32_tim_s *priv, int offset);
static void pulsecount_putreg(struct stm32_tim_s *priv, int offset,
                              uint32_t value);
static void pulsecount_modifyreg(struct stm32_tim_s *priv, uint32_t offset,
                                 uint32_t clearbits, uint32_t setbits);

#ifdef CONFIG_DEBUG_TIMER_INFO
static void pulsecount_dumpregs(struct pulsecount_lowerhalf_s *dev,
                                const char *msg);
#else
#  define pulsecount_dumpregs(priv,msg)
#endif

/* Timer management */

static int pulsecount_ccr_update(struct pulsecount_lowerhalf_s *dev,
                                 uint8_t index, uint32_t ccr);
static int pulsecount_timing(struct stm32_tim_s *priv,
                             const struct pulsecount_info_s *info,
                             struct stm32_train_s *train);
static uint32_t pulsecount_batch(uint32_t remaining, uint32_t guard);
static void pulsecount_launch(struct stm32_tim_s *priv,
                              const struct stm32_train_s *train);
static int pulsecount_timer_configure(struct stm32_tim_s *priv);
static int pulsecount_channel_configure(struct pulsecount_lowerhalf_s *dev,
                                        uint8_t channel);
static int pulsecount_output_configure(struct stm32_tim_s *priv,
                                       struct stm32_chan_s *chan);
static int pulsecount_outputs_enable(struct pulsecount_lowerhalf_s *dev,
                                     uint16_t outputs, bool state);
static void pulsecount_moe_enable(struct pulsecount_lowerhalf_s *dev,
                                  bool enable);
static int pulsecount_configure(struct pulsecount_lowerhalf_s *dev);
static int pulsecount_timer(struct pulsecount_lowerhalf_s *dev,
                            const struct pulsecount_info_s *info);
static int pulsecount_interrupt(struct pulsecount_lowerhalf_s *dev);
#  ifdef CONFIG_STM32_TIM1_PULSECOUNT
static int pulsecount_tim1interrupt(int irq, void *context, void *arg);
#  endif
#  ifdef CONFIG_STM32_TIM8_PULSECOUNT
static int pulsecount_tim8interrupt(int irq, void *context, void *arg);
#  endif

/* Pulsecount driver methods */

static int pulsecount_ll_setup(struct pulsecount_lowerhalf_s *dev);
static int pulsecount_ll_shutdown(struct pulsecount_lowerhalf_s *dev);

static int pulsecount_ll_stop(struct pulsecount_lowerhalf_s *dev);
static int pulsecount_ll_ioctl(struct pulsecount_lowerhalf_s *dev,
                               int cmd, unsigned long arg);

static int pulsecount_setup(struct pulsecount_lowerhalf_s *dev);
static int pulsecount_shutdown(struct pulsecount_lowerhalf_s *dev);
static int pulsecount_start(struct pulsecount_lowerhalf_s *dev,
                            const struct pulsecount_info_s *info,
                            void *handle);
static int pulsecount_stop(struct pulsecount_lowerhalf_s *dev);
static int pulsecount_ioctl(struct pulsecount_lowerhalf_s *dev,
                            int cmd, unsigned long arg);
static int pulsecount_queue(struct pulsecount_lowerhalf_s *dev,
                            const struct pulsecount_info_s *info);

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_STM32_TIM1_PULSECOUNT

static struct stm32_tim_s g_pulsecount1dev =
{
  .channel =
  {
    .channel = CONFIG_STM32_TIM1_PULSECOUNT_CHANNEL,
#if CONFIG_STM32_TIM1_PULSECOUNT_CHANNEL == 1
    .out1 =
    {
      .in_use  = 1,
      .pol     = CONFIG_STM32_TIM1_PULSECOUNT_POL,
      .idle    = CONFIG_STM32_TIM1_PULSECOUNT_IDLE,
#ifdef CONFIG_STM32_TIM1_PULSECOUNT_NOUT
      .nout    = 1,
      .pincfg  = GPIO_TIM1_CH1NOUT,
#else
      .pincfg  = GPIO_TIM1_CH1OUT,
#endif
    },
#elif CONFIG_STM32_TIM1_PULSECOUNT_CHANNEL == 2
    .out1 =
    {
      .in_use  = 1,
      .pol     = CONFIG_STM32_TIM1_PULSECOUNT_POL,
      .idle    = CONFIG_STM32_TIM1_PULSECOUNT_IDLE,
#ifdef CONFIG_STM32_TIM1_PULSECOUNT_NOUT
      .nout    = 1,
      .pincfg  = GPIO_TIM1_CH2NOUT,
#else
      .pincfg  = GPIO_TIM1_CH2OUT,
#endif
    },
#elif CONFIG_STM32_TIM1_PULSECOUNT_CHANNEL == 3
    .out1 =
    {
      .in_use  = 1,
      .pol     = CONFIG_STM32_TIM1_PULSECOUNT_POL,
      .idle    = CONFIG_STM32_TIM1_PULSECOUNT_IDLE,
#ifdef CONFIG_STM32_TIM1_PULSECOUNT_NOUT
      .nout    = 1,
      .pincfg  = GPIO_TIM1_CH3NOUT,
#else
      .pincfg  = GPIO_TIM1_CH3OUT,
#endif
    },
#elif CONFIG_STM32_TIM1_PULSECOUNT_CHANNEL == 4
    .out1 =
    {
      .in_use  = 1,
      .pol     = CONFIG_STM32_TIM1_PULSECOUNT_POL,
      .idle    = CONFIG_STM32_TIM1_PULSECOUNT_IDLE,
      .pincfg  = GPIO_TIM1_CH4OUT,
    },
#endif
  },
  .timid       = 1,
  .timtype     = TIMTYPE_TIM1,
  .t_dts       = CONFIG_STM32_TIM1_PULSECOUNT_TDTS,
  .irq         = STM32_IRQ_TIM1UP,
  .base        = STM32_TIM1_BASE,
  .pclk        = TIMCLK_TIM1,
};

#endif /* CONFIG_STM32_TIM1_PULSECOUNT */

#ifdef CONFIG_STM32_TIM8_PULSECOUNT

static struct stm32_tim_s g_pulsecount8dev =
{
  .channel =
  {
    .channel = CONFIG_STM32_TIM8_PULSECOUNT_CHANNEL,
#if CONFIG_STM32_TIM8_PULSECOUNT_CHANNEL == 1
    .out1 =
    {
      .in_use  = 1,
      .pol     = CONFIG_STM32_TIM8_PULSECOUNT_POL,
      .idle    = CONFIG_STM32_TIM8_PULSECOUNT_IDLE,
#ifdef CONFIG_STM32_TIM8_PULSECOUNT_NOUT
      .nout    = 1,
      .pincfg  = GPIO_TIM8_CH1NOUT,
#else
      .pincfg  = GPIO_TIM8_CH1OUT,
#endif
    },
#elif CONFIG_STM32_TIM8_PULSECOUNT_CHANNEL == 2
    .out1 =
    {
      .in_use  = 1,
      .pol     = CONFIG_STM32_TIM8_PULSECOUNT_POL,
      .idle    = CONFIG_STM32_TIM8_PULSECOUNT_IDLE,
#ifdef CONFIG_STM32_TIM8_PULSECOUNT_NOUT
      .nout    = 1,
      .pincfg  = GPIO_TIM8_CH2NOUT,
#else
      .pincfg  = GPIO_TIM8_CH2OUT,
#endif
    },
#elif CONFIG_STM32_TIM8_PULSECOUNT_CHANNEL == 3
    .out1 =
    {
      .in_use  = 1,
      .pol     = CONFIG_STM32_TIM8_PULSECOUNT_POL,
      .idle    = CONFIG_STM32_TIM8_PULSECOUNT_IDLE,
#ifdef CONFIG_STM32_TIM8_PULSECOUNT_NOUT
      .nout    = 1,
      .pincfg  = GPIO_TIM8_CH3NOUT,
#else
      .pincfg  = GPIO_TIM8_CH3OUT,
#endif
    },
#elif CONFIG_STM32_TIM8_PULSECOUNT_CHANNEL == 4
    .out1 =
    {
      .in_use  = 1,
      .pol     = CONFIG_STM32_TIM8_PULSECOUNT_POL,
      .idle    = CONFIG_STM32_TIM8_PULSECOUNT_IDLE,
      .pincfg  = GPIO_TIM8_CH4OUT,
    },
#endif
  },
  .timid       = 8,
  .timtype     = TIMTYPE_TIM8,
  .t_dts       = CONFIG_STM32_TIM8_PULSECOUNT_TDTS,
  .irq         = STM32_IRQ_TIM8UP,
  .base        = STM32_TIM8_BASE,
  .pclk        = TIMCLK_TIM8,
};

#endif /* CONFIG_STM32_TIM8_PULSECOUNT */

static const struct pulsecount_ops_s g_pulsecountops =
{
  .setup       = pulsecount_setup,
  .shutdown    = pulsecount_shutdown,
  .start       = pulsecount_start,
  .stop        = pulsecount_stop,
  .ioctl       = pulsecount_ioctl,
  .queue       = pulsecount_queue,
};

#ifdef CONFIG_STM32_TIM1_PULSECOUNT
static struct stm32_pulsecount_s g_pulsecount1lower =
{
  .ops = &g_pulsecountops,
  .timer = &g_pulsecount1dev,
};
#endif

#ifdef CONFIG_STM32_TIM8_PULSECOUNT
static struct stm32_pulsecount_s g_pulsecount8lower =
{
  .ops = &g_pulsecountops,
  .timer = &g_pulsecount8dev,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pulsecount_reg_is_32bit
 ****************************************************************************/

static bool pulsecount_reg_is_32bit(uint8_t timtype, uint32_t offset)
{
  bool ret = false;

  /* TODO: If all the advanced-timer registers are safely word-accessible
   * then this helper could be dropped and every access made 32-bit.
   * This is NOT verified yet.
   */

  if (timtype == TIMTYPE_ADVANCED)
    {
      if (offset == STM32_ATIM_CR2_OFFSET ||
          offset == STM32_ATIM_CCMR1_OFFSET ||
          offset == STM32_ATIM_CCMR2_OFFSET ||
          offset == STM32_ATIM_CCER_OFFSET ||
          offset == STM32_ATIM_BDTR_OFFSET)
        {
          ret = true;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: pulsecount_getreg
 *
 * Description:
 *   Read the value of an pulsecount timer register
 *
 * Input Parameters:
 *   priv   - A reference to the pulsecount block status
 *   offset - The offset to the register to read
 *
 * Returned Value:
 *   The current contents of the specified register
 *
 ****************************************************************************/

static uint32_t pulsecount_getreg(struct stm32_tim_s *priv, int offset)
{
  uint32_t retval = 0;

  if (pulsecount_reg_is_32bit(priv->timtype, offset) == true)
    {
      /* 32-bit register */

      retval = getreg32(priv->base + offset);
    }
  else
    {
      /* 16-bit register */

      retval = getreg16(priv->base + offset);
    }

  /* Return 32-bit value */

  return retval;
}

/****************************************************************************
 * Name: pulsecount_putreg
 *
 * Description:
 *   Read the value of an pulsecount timer register
 *
 * Input Parameters:
 *   priv   - A reference to the pulsecount block status
 *   offset - The offset to the register to read
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void pulsecount_putreg(struct stm32_tim_s *priv, int offset,
                              uint32_t value)
{
  if (pulsecount_reg_is_32bit(priv->timtype, offset) == true)
    {
      /* 32-bit register */

      putreg32(value, priv->base + offset);
    }
  else
    {
      /* 16-bit register */

      putreg16((uint16_t)value, priv->base + offset);
    }
}

/****************************************************************************
 * Name: pulsecount_modifyreg
 *
 * Description:
 *   Modify timer register (32-bit or 16-bit)
 *
 * Input Parameters:
 *   priv    - A reference to the pulsecount block status
 *   offset  - The offset to the register to read
 *   clrbits - The bits to clear
 *   setbits - The bits to set
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void pulsecount_modifyreg(struct stm32_tim_s *priv, uint32_t offset,
                                 uint32_t clearbits, uint32_t setbits)
{
  if (pulsecount_reg_is_32bit(priv->timtype, offset) == true)
    {
      /* 32-bit register */

      modifyreg32(priv->base + offset, clearbits, setbits);
    }
  else
    {
      /* 16-bit register */

      modifyreg16(priv->base + offset, (uint16_t)clearbits,
                  (uint16_t)setbits);
    }
}

/****************************************************************************
 * Name: pulsecount_dumpregs
 *
 * Description:
 *   Dump all timer registers.
 *
 * Input Parameters:
 *   dev - A reference to the lower half pulsecount driver state structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef CONFIG_DEBUG_TIMER_INFO
static void pulsecount_dumpregs(struct pulsecount_lowerhalf_s *dev,
                                const char *msg)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;

  _info("%s:\n", msg);
  _info("  CR1: %04x CR2:  %04x SMCR:  %04x DIER:  %04x\n",
          pulsecount_getreg(priv, STM32_GTIM_CR1_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_CR2_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_SMCR_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_DIER_OFFSET));

  _info("   SR: %04x EGR:  %04x CCMR1: %04x CCMR2: %04x\n",
          pulsecount_getreg(priv, STM32_GTIM_SR_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_EGR_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_CCMR1_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_CCMR2_OFFSET));

  _info(" CCER: %04x CNT:  %04x PSC:   %04x ARR:   %04x\n",
          pulsecount_getreg(priv, STM32_GTIM_CCER_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_CNT_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_PSC_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_ARR_OFFSET));

  if (priv->timid == 1 || priv->timid == 8)
    {
      _info("  RCR: %04x BDTR: %04x\n",
          pulsecount_getreg(priv, STM32_ATIM_RCR_OFFSET),
          pulsecount_getreg(priv, STM32_ATIM_BDTR_OFFSET));
    }

  _info(" CCR1: %04x CCR2: %04x CCR3:  %04x CCR4:  %04x\n",
          pulsecount_getreg(priv, STM32_GTIM_CCR1_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_CCR2_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_CCR3_OFFSET),
          pulsecount_getreg(priv, STM32_GTIM_CCR4_OFFSET));

  _info("  DCR: %04x DMAR: %04x\n",
      pulsecount_getreg(priv, STM32_GTIM_DCR_OFFSET),
      pulsecount_getreg(priv, STM32_GTIM_DMAR_OFFSET));
}
#endif

/****************************************************************************
 * Name: pulsecount_ccr_update
 ****************************************************************************/

static int pulsecount_ccr_update(struct pulsecount_lowerhalf_s *dev,
                                 uint8_t index, uint32_t ccr)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;
  uint32_t offset = 0;

  /* CCR channel indices are one-based to match timer channel numbers. */

  switch (index)
    {
      case 1:
        {
          offset = STM32_GTIM_CCR1_OFFSET;
          break;
        }

      case 2:
        {
          offset = STM32_GTIM_CCR2_OFFSET;
          break;
        }

      case 3:
        {
          offset = STM32_GTIM_CCR3_OFFSET;
          break;
        }

      case 4:
        {
          offset = STM32_GTIM_CCR4_OFFSET;
          break;
        }

      default:
        {
          _err("ERROR: No such CCR: %u\n", index);
          return -EINVAL;
        }
    }

  /* Update CCR register */

  pulsecount_putreg(priv, offset, ccr);

  return OK;
}

/****************************************************************************
 * Name: pulsecount_timing
 *
 * Description:
 *   Convert the high and low time of a pulse train to the prescaler,
 *   period and compare values of the timer.
 *
 *   The period in counts of the timer is the period in cycles of the timer
 *   input clock divided by the prescaler:
 *
 *     period = high_ns + low_ns
 *     counts = period * pclk / presc / 1000000000
 *
 *   The smallest prescaler that brings the period into the 16-bit counter
 *   gives the best resolution, subject to:
 *
 *     1 <= presc  <= 65536
 *     2 <= counts <= 65536
 *
 *   The times are rounded to the nearest count.  The high and the low time
 *   are at least one count each.
 *
 *   Example:
 *
 *     pclk   = 56 MHz
 *     period = 900 ms
 *
 *     cycles = 0.9 * 56,000,000
 *            = 50,400,000
 *     presc  = 50,400,000 / 65,536
 *            = 769.04 (or 770 -- taking the ceiling always)
 *     counts = 50,400,000 / 770
 *            = 65,455 (65,454.5 rounded)
 *     period = 65,455 * 770 / 56,000,000
 *            = 900.006 ms
 *
 * Input Parameters:
 *   priv  - A reference to the pulsecount block status
 *   info  - The characteristics of the pulsed output
 *   train - The location to return the timing in timer units
 *
 * Returned Value:
 *   Zero on success; -EINVAL if a time or the count is zero; -ERANGE if the
 *   period is outside of the range of the timer.
 *
 ****************************************************************************/

static int pulsecount_timing(struct stm32_tim_s *priv,
                             const struct pulsecount_info_s *info,
                             struct stm32_train_s *train)
{
  uint64_t cycles;
  uint64_t div;
  uint32_t presc;
  uint32_t period;
  uint32_t high;
  uint32_t guard;

  if (info->high_ns == 0 || info->low_ns == 0 || info->count == 0)
    {
      return -EINVAL;
    }

  /* The period in cycles of the timer input clock, and the prescaler */

  cycles = pulsecount_period_ns(info) * priv->pclk;
  presc  = (cycles / NSEC_PER_SEC + 65535) / 65536;

  if (presc < 1)
    {
      presc = 1;
    }
  else if (presc > 65536)
    {
      return -ERANGE;
    }

  /* The period and the high time in counts of the timer */

  div    = (uint64_t)presc * NSEC_PER_SEC;
  period = (cycles + div / 2) / div;
  high   = ((uint64_t)info->high_ns * priv->pclk + div / 2) / div;

  if (period < 2)
    {
      return -ERANGE;
    }
  else if (period > 65536)
    {
      period = 65536;
    }

  if (high < 1)
    {
      high = 1;
    }
  else if (high > period - 1)
    {
      high = period - 1;
    }

  /* The number of pulses in the guard time.  The repetition counter has to
   * hold two of them.
   */

  div   = (uint64_t)presc * period;
  guard = ((uint64_t)priv->pclk * PULSECOUNT_GUARD_USEC / USEC_PER_SEC +
           div - 1) / div;

  if (guard < 1)
    {
      guard = 1;
    }
  else if (guard > ATIM_RCR_REP_MAX / 2)
    {
      guard = ATIM_RCR_REP_MAX / 2;
    }

  /* The output is in PWM mode 2: it is inactive while the counter is below
   * CCR and active from CCR to the end of the period, so the low time of
   * the pulse comes first and CCR is the low time.
   */

  train->psc   = presc - 1;
  train->arr   = period - 1;
  train->ccr   = period - high;
  train->count = info->count;
  train->guard = guard;

  _info("TIM%u PCLK: %" PRIu32 " prescaler: %" PRIu32 " period: %" PRIu32
        " high: %" PRIu32 " guard: %" PRIu32 "\n",
        priv->timid, priv->pclk, presc, period, high, guard);

  return OK;
}

/****************************************************************************
 * Name: pulsecount_timer_configure
 *
 * Description:
 *   Initial configuration for pulsecount timer
 *
 ****************************************************************************/

static int pulsecount_timer_configure(struct stm32_tim_s *priv)
{
  uint16_t cr1 = 0;

  /* Set up the advanced timer CR1 register. */

  cr1 = pulsecount_getreg(priv, STM32_GTIM_CR1_OFFSET);

  /* Pulsecount always uses edge-aligned up-counting mode. */

  cr1 &= ~(GTIM_CR1_DIR | GTIM_CR1_CMS_MASK);
  cr1 |= GTIM_CR1_EDGE;
  cr1 &= ~GTIM_CR1_CKD_MASK;
  cr1 |= priv->t_dts << GTIM_CR1_CKD_SHIFT;

  /* Enable ARR preload: a period written while the timer runs takes effect
   * at the next update event.  Only a counter overflow sets the update
   * interrupt flag, not the update events generated by software.
   */

  cr1 |= GTIM_CR1_ARPE | GTIM_CR1_URS;
  cr1 &= ~GTIM_CR1_OPM;

  /* Write CR1 */

  pulsecount_putreg(priv, STM32_GTIM_CR1_OFFSET, cr1);

  return OK;
}

/****************************************************************************
 * Name: pulsecount_channel_configure
 *
 * Description:
 *   Configure pulsecount output compare for a channel
 *
 ****************************************************************************/

static int pulsecount_channel_configure(struct pulsecount_lowerhalf_s *dev,
                                        uint8_t channel)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;
  uint32_t chanmode = 0;
  uint32_t ocmode   = 0;
  uint32_t ccmr     = 0;
  uint32_t offset   = 0;
  int      ret      = OK;

  /* Configure output compare mode.  In PWM mode 2 the output is inactive
   * while the counter is below CCR: a stopped timer, with its counter at
   * zero, drives the inactive level, and the pulse ends at the update event
   * which is where a pulse train ends.
   */

  chanmode = GTIM_CCMR_MODE_PWM2;

  /* Get CCMR offset */

  switch (channel)
    {
      case 1:
      case 2:
        {
          offset = STM32_GTIM_CCMR1_OFFSET;
          break;
        }

      case 3:
      case 4:
        {
          offset = STM32_GTIM_CCMR2_OFFSET;
          break;
        }

      default:
        {
          _err("ERROR: No such channel: %u\n", channel);
          ret = -EINVAL;
          goto errout;
        }
    }

  /* Get current registers */

  ccmr = pulsecount_getreg(priv, offset);

  /* output compare configuration.
   * NOTE: The CCMRx registers are identical if the channels are outputs.
   */

  switch (channel)
    {
      /* Configure channel 1/3 */

      case 1:
      case 3:
        {
          ccmr &= ~(ATIM_CCMR1_CC1S_MASK | ATIM_CCMR1_OC1M_MASK |
                     ATIM_CCMR1_OC1PE);
          ocmode |= (ATIM_CCMR_CCS_CCOUT << ATIM_CCMR1_CC1S_SHIFT);
          ocmode |= (chanmode << ATIM_CCMR1_OC1M_SHIFT);
          ocmode |= ATIM_CCMR1_OC1PE;
#ifdef ATIM_CCMR1_OC1M
          /* Clear the extended (bit 3) output-compare-mode bit on the timer
           * IP versions that have it.
           */

          ccmr &= ~(ATIM_CCMR1_OC1M);
#endif
          break;
        }

      /* Configure channel 2/4 */

      case 2:
      case 4:
        {
          ccmr &= ~(ATIM_CCMR1_CC2S_MASK | ATIM_CCMR1_OC2M_MASK |
                     ATIM_CCMR1_OC2PE);
          ocmode |= (ATIM_CCMR_CCS_CCOUT << ATIM_CCMR1_CC2S_SHIFT);
          ocmode |= (chanmode << ATIM_CCMR1_OC2M_SHIFT);
          ocmode |= ATIM_CCMR1_OC2PE;
#ifdef ATIM_CCMR1_OC2M
          /* Clear the extended (bit 3) output-compare-mode bit on the timer
           * IP versions that have it.
           */

          ccmr &= ~(ATIM_CCMR1_OC2M);
#endif
          break;
        }
    }

  /* Set the selected output compare configuration */

  ccmr |= ocmode;

  /* Write CCMRx registers */

  pulsecount_putreg(priv, offset, ccmr);

errout:
  return ret;
}

/****************************************************************************
 * Name: pulsecount_output_configure
 *
 * Description:
 *   Configure pulsecount output for given channel
 *
 ****************************************************************************/

static int pulsecount_output_configure(struct stm32_tim_s *priv,
                                       struct stm32_chan_s *chan)
{
  uint32_t cr2  = 0;
  uint32_t ccer = 0;
  uint32_t polbit  = 0;
  uint32_t idlebit = 0;
  uint8_t  channel = 0;

  /* Get channel */

  channel = chan->channel;

  /* Get current registers state */

  cr2  = pulsecount_getreg(priv, STM32_GTIM_CR2_OFFSET);
  ccer = pulsecount_getreg(priv, STM32_GTIM_CCER_OFFSET);

  /* | OISx  | IDLE | advanced timers | CR2 register
   * | CCxP  | POL  | all pulsecount timers | CCER register
   * | OISxN | IDLE | advanced timers, complementary output | CR2 register
   * | CCxNP | POL  | advanced timers, complementary output | CCER register
   *
   * With only the complementary output enabled (CCxE = 0, CCxNE = 1) that
   * output is the output reference XOR CCxNP, so POL and IDLE mean the
   * same on both outputs.
   */

  if (chan->out1.nout == 1)
    {
      polbit  = (ATIM_CCER_CC1NP << ((channel - 1) * 4));
      idlebit = (ATIM_CR2_OIS1N << ((channel - 1) * 2));
    }
  else
    {
      polbit  = (GTIM_CCER_CC1P << ((channel - 1) * 4));
      idlebit = (ATIM_CR2_OIS1 << ((channel - 1) * 2));
    }

  /* Configure output polarity (all pulsecount timers) */

  if (chan->out1.pol == PULSECOUNT_POL_NEG)
    {
      ccer |= polbit;
    }
  else
    {
      ccer &= ~polbit;
    }

  if (priv->timtype == TIMTYPE_ADVANCED)
    {
      /* Configure output IDLE State */

      if (chan->out1.idle == PULSECOUNT_IDLE_ACTIVE)
        {
          cr2 |= idlebit;
        }
      else
        {
          cr2 &= ~idlebit;
        }
    }

  /* Write registers */

  pulsecount_modifyreg(priv, STM32_GTIM_CR2_OFFSET, 0, cr2);
  pulsecount_modifyreg(priv, STM32_GTIM_CCER_OFFSET, 0, ccer);

  return OK;
}

/****************************************************************************
 * Name: pulsecount_outputs_enable
 *
 * Description:
 *   Enable/disable given timer pulsecount outputs.
 *
 *   NOTE: This is bulk operation - we can enable/disable many outputs
 *   at one time
 *
 * Input Parameters:
 *   dev     - A reference to the lower half driver state structure
 *   outputs - outputs to set (look at enum stm32_pulsecount_chan_e)
 *   state   - Enable/disable operation
 *
 ****************************************************************************/

static int pulsecount_outputs_enable(struct pulsecount_lowerhalf_s *dev,
                                     uint16_t outputs, bool state)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;
  uint32_t ccer   = 0;
  uint32_t regval = 0;

  /* Get current register state */

  ccer = pulsecount_getreg(priv, STM32_GTIM_CCER_OFFSET);

  /* Get outputs configuration */

  regval |= ((outputs & (1 << 0))  ? GTIM_CCER_CC1E  : 0);
  regval |= ((outputs & (1 << 2))  ? GTIM_CCER_CC2E  : 0);
  regval |= ((outputs & (1 << 4))  ? GTIM_CCER_CC3E  : 0);
  regval |= ((outputs & (1 << 6))  ? GTIM_CCER_CC4E  : 0);

  /* The complementary outputs (advanced timers) */

  regval |= ((outputs & (1 << 1))  ? ATIM_CCER_CC1NE : 0);
  regval |= ((outputs & (1 << 3))  ? ATIM_CCER_CC2NE : 0);
  regval |= ((outputs & (1 << 5))  ? ATIM_CCER_CC3NE : 0);

  if (state == true)
    {
      /* Enable outputs - set bits */

      ccer |= regval;
    }
  else
    {
      /* Disable outputs - reset bits */

      ccer &= ~regval;
    }

  /* Write register */

  pulsecount_putreg(priv, STM32_GTIM_CCER_OFFSET, ccer);

  return OK;
}

/****************************************************************************
 * Name: pulsecount_moe_enable
 ****************************************************************************/

static void pulsecount_moe_enable(struct pulsecount_lowerhalf_s *dev,
                                  bool enable)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;

  if (enable)
    {
      pulsecount_modifyreg(priv, STM32_ATIM_BDTR_OFFSET, 0, ATIM_BDTR_MOE);
    }
  else
    {
      pulsecount_modifyreg(priv, STM32_ATIM_BDTR_OFFSET, ATIM_BDTR_MOE, 0);
    }
}

/****************************************************************************
 * Name: pulsecount_outputs_from_channels
 *
 * Description:
 *   Get enabled outputs configuration from the pulsecount timer state
 *
 ****************************************************************************/

static uint16_t
pulsecount_outputs_from_channels(struct stm32_tim_s *priv, uint8_t selected)
{
  uint16_t outputs = 0;
  uint8_t  channel;

  channel = priv->channel.channel;

  if (channel != 0 && (selected == 0 || channel == selected) &&
      priv->channel.out1.in_use == 1)
    {
      /* Bit 2(n-1) is the output of channel n, bit 2(n-1)+1 is its
       * complementary output.
       */

      outputs = (1 << ((channel - 1) * 2 + priv->channel.out1.nout));
    }

  return outputs;
}

/****************************************************************************
 * Name: pulsecount_configure
 *
 * Description:
 *   Configure pulsecount timer in PULSECOUNT mode.  The timer is left
 *   stopped with its output enabled at the inactive level and the pin is
 *   handed over to it.
 *
 ****************************************************************************/

static int pulsecount_configure(struct pulsecount_lowerhalf_s *dev)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;
  uint16_t outputs = 0;
  uint32_t pincfg  = 0;
  int      ret     = OK;

  /* Disable the timer until we get it configured */

  pulsecount_modifyreg(priv, STM32_GTIM_CR1_OFFSET, GTIM_CR1_CEN, 0);

  /* Get configured outputs */

  outputs = pulsecount_outputs_from_channels(priv, 0);

  /* Disable configured outputs before the timer is reconfigured. */

  ret = pulsecount_outputs_enable(dev, outputs, false);
  if (ret < 0)
    {
      goto errout;
    }

  /* Initial timer configuration */

  ret = pulsecount_timer_configure(priv);
  if (ret < 0)
    {
      goto errout;
    }

  /* Put the counter at zero below a non-zero compare value, where the
   * output reference of PWM mode 2 is inactive.
   */

  pulsecount_putreg(priv, STM32_GTIM_ARR_OFFSET, 0xffff);
  pulsecount_ccr_update(dev, priv->channel.channel, 0xffff);
  pulsecount_putreg(priv, STM32_GTIM_EGR_OFFSET, GTIM_EGR_UG);

  /* Configure timer channels */

  if (priv->channel.channel != 0)
    {
      pulsecount_channel_configure(dev, priv->channel.channel);
      pulsecount_output_configure(priv, &priv->channel);
    }

  /* Enable the output, which drives the inactive level from now on until
   * the device is closed.
   */

  pulsecount_moe_enable(dev, true);
  ret = pulsecount_outputs_enable(dev, outputs, true);
  if (ret < 0)
    {
      goto errout;
    }

  /* Configure the pulsecount output pin.  Do not configure the pin if
   * pincfg is not specified.
   */

  if (priv->channel.out1.in_use == 1)
    {
      pincfg = priv->channel.out1.pincfg;
      if (pincfg != 0)
        {
          _info("pincfg: %08" PRIx32 "\n", pincfg);

          stm32_configgpio(pincfg);
          pulsecount_dumpgpio(pincfg, "pulsecount setup");
        }
    }

errout:
  return ret;
}

/****************************************************************************
 * Name: pulsecount_timer
 *
 * Description:
 *   (Re-)initialize the timer resources and start the pulsed output
 *
 * Input Parameters:
 *   dev  - A reference to the lower half pulsecount driver state structure
 *   info - A reference to the characteristics of the pulsed output
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 * This split keeps pulsecount as the existing single-channel mode.
 *
 ****************************************************************************/

static int pulsecount_timer(struct pulsecount_lowerhalf_s *dev,
                            const struct pulsecount_info_s *info)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;
  struct stm32_train_s train;
  irqstate_t flags;
  int ret;

  /* If we got here then the timer instance supports pulsecount output. */

  DEBUGASSERT(priv != NULL && info != NULL);

  _info("TIM%u channel: %u high: %" PRIu32 " ns low: %" PRIu32
          " ns count: %" PRIu32 "\n",
          priv->timid, priv->channel.channel, info->high_ns,
          info->low_ns, info->count);

  ret = pulsecount_timing(priv, info, &train);
  if (ret < 0)
    {
      return ret;
    }

  flags = enter_critical_section();

  /* Stop the timer, disable all interrupts and DMA requests, clear all
   * pending status
   */

  pulsecount_modifyreg(priv, STM32_GTIM_CR1_OFFSET, GTIM_CR1_CEN, 0);
  pulsecount_putreg(priv, STM32_GTIM_DIER_OFFSET, 0);
  pulsecount_putreg(priv, STM32_GTIM_SR_OFFSET, 0);

  /* Start the pulse train */

  pulsecount_launch(priv, &train);

  /* And enable timer interrupts at the NVIC */

  up_enable_irq(priv->irq);

  leave_critical_section(flags);

  pulsecount_dumpregs(dev, "After starting");
  return OK;
}

/****************************************************************************
 * Name: pulsecount_interrupt
 *
 * Description:
 *   Handle timer interrupts.
 *
 * Input Parameters:
 *   dev - A reference to the lower half pulsecount driver state structure
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pulsecount_interrupt(struct pulsecount_lowerhalf_s *dev)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;
  uint32_t batch;
  uint16_t regval;

  /* Verify that this is an update interrupt.  Nothing else is expected. */

  regval = pulsecount_getreg(priv, STM32_ATIM_SR_OFFSET);
  if ((regval & ATIM_SR_UIF) == 0)
    {
      return OK;
    }

  /* Clear the UIF interrupt bit */

  pulsecount_putreg(priv, STM32_ATIM_SR_OFFSET, (regval & ~ATIM_SR_UIF));

  if (priv->stopping)
    {
      /* That was the end of the last batch: the timer has stopped itself
       * at this update event, after the last pulse, with its output
       * inactive.
       */

      priv->stopping = false;

      if (priv->queued)
        {
          /* A pulse train was queued after the last batch had started, or
           * it is too short to be handed over by the update event.  Start
           * it now: no pulse is lost or added, the low time of its first
           * pulse is longer by the latency of this interrupt.
           */

          priv->queued = false;
          pulsecount_launch(priv, &priv->next);
          pulsecount_next(priv->handle);
        }
      else
        {
          /* We are finished */

          pulsecount_putreg(priv, STM32_GTIM_DIER_OFFSET, 0);

          /* Then perform the callback into the upper half driver */

          pulsecount_expired(priv->handle);
          priv->handle = NULL;
        }

      return OK;
    }

  if (priv->chained)
    {
      /* This update event has loaded the timing and the first batch of the
       * queued pulse train, at the end of the last pulse of the train
       * before it.
       */

      priv->chained = false;
      priv->queued  = false;
      priv->guard   = priv->next.guard;
      pulsecount_next(priv->handle);
    }

  if (priv->remaining > 0)
    {
      /* The batch that was in the repetition counter register has started.
       * Set up the batch after it, which is loaded on the next update
       * event.
       */

      batch = pulsecount_batch(priv->remaining, priv->guard);
      pulsecount_putreg(priv, STM32_ATIM_RCR_OFFSET, batch - 1);
      priv->remaining -= batch;
    }
  else if (priv->queued && priv->next.count >= priv->next.guard)
    {
      /* The last batch has started and a pulse train is queued.  The
       * prescaler, the period, the compare value and the repetition
       * counter are all preloaded: the update event that ends the last
       * pulse of this train loads the queued one and the timer runs on.
       *
       * A queued train that is shorter than the guard time is not handed
       * over like this, because the interrupt of that update event has to
       * prepare the end of it before it ends.
       */

      pulsecount_putreg(priv, STM32_GTIM_PSC_OFFSET, priv->next.psc);
      pulsecount_putreg(priv, STM32_GTIM_ARR_OFFSET, priv->next.arr);
      pulsecount_ccr_update(dev, priv->channel.channel, priv->next.ccr);

      batch = pulsecount_batch(priv->next.count, priv->next.guard);
      pulsecount_putreg(priv, STM32_ATIM_RCR_OFFSET, batch - 1);

      priv->remaining = priv->next.count - batch;
      priv->chained   = true;
    }
  else
    {
      /* The last batch has started: the timer stops at the update event
       * that ends it.
       */

      pulsecount_modifyreg(priv, STM32_GTIM_CR1_OFFSET, 0, GTIM_CR1_OPM);
      priv->stopping = true;
    }

  /* Now all of the time critical stuff is done so we can do some debug
   * output.
   */

  _info("Update interrupt SR: %04" PRIx16 " remaining: %" PRIu32 "\n",
          regval, priv->remaining);

  return OK;
}

/****************************************************************************
 * Name: pulsecount_tim1/8interrupt
 *
 * Description:
 *   Handle timer 1 and 8 interrupts.
 *
 * Input Parameters:
 *   Standard NuttX interrupt inputs
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 ****************************************************************************/

#ifdef CONFIG_STM32_TIM1_PULSECOUNT
static int pulsecount_tim1interrupt(int irq, void *context, void *arg)
{
  return pulsecount_interrupt((struct pulsecount_lowerhalf_s *)
                              &g_pulsecount1dev);
}
#endif /* CONFIG_STM32_TIM1_PULSECOUNT */

#ifdef CONFIG_STM32_TIM8_PULSECOUNT
static int pulsecount_tim8interrupt(int irq, void *context, void *arg)
{
  return pulsecount_interrupt((struct pulsecount_lowerhalf_s *)
                              &g_pulsecount8dev);
}
#endif /* CONFIG_STM32_TIM8_PULSECOUNT */

/****************************************************************************
 * Name: pulsecount_batch
 *
 * Description:
 *   Pick the number of pulses of the next batch.
 *
 *   The update interrupt at the start of a batch programs what follows
 *   that batch, so a batch that is not the last one must not end before
 *   the interrupt handler has run: it is given at least the guard number
 *   of pulses.  The last batch of a pulse train is given at least the
 *   guard number as well when the train is long enough to be split.
 *
 * Input Parameters:
 *   remaining - The total count remaining
 *   guard     - The number of pulses in the guard time, not more than half
 *               of the repetition counter range
 *
 * Returned Value:
 *   The pulse count of the batch
 *
 ****************************************************************************/

static uint32_t pulsecount_batch(uint32_t remaining, uint32_t guard)
{
  if (remaining > ATIM_RCR_REP_MAX)
    {
      /* More than one batch.  Do not leave less than the guard. */

      if (remaining - ATIM_RCR_REP_MAX < guard)
        {
          return remaining - guard;
        }

      return ATIM_RCR_REP_MAX;
    }

  if (remaining >= 2 * guard)
    {
      /* Split, so that there is an update interrupt before the end */

      return remaining - guard;
    }

  return remaining;
}

/****************************************************************************
 * Name: pulsecount_launch
 *
 * Description:
 *   Start the stopped timer on a pulse train.
 *
 ****************************************************************************/

static void pulsecount_launch(struct stm32_tim_s *priv,
                              const struct stm32_train_s *train)
{
  uint32_t batch;

  /* The timing of the train */

  pulsecount_putreg(priv, STM32_GTIM_PSC_OFFSET, train->psc);
  pulsecount_putreg(priv, STM32_GTIM_ARR_OFFSET, train->arr);
  pulsecount_ccr_update((struct pulsecount_lowerhalf_s *)priv,
                        priv->channel.channel, train->ccr);

  priv->guard     = train->guard;
  priv->remaining = train->count;

  /* The first batch.  The update event generated here loads the prescaler,
   * the period, the compare value and the repetition counter, and puts the
   * counter at zero: the output stays inactive.
   */

  batch = pulsecount_batch(priv->remaining, priv->guard);
  priv->remaining -= batch;

  pulsecount_putreg(priv, STM32_ATIM_RCR_OFFSET, batch - 1);
  pulsecount_putreg(priv, STM32_GTIM_EGR_OFFSET, GTIM_EGR_UG);

  if (priv->remaining > 0)
    {
      /* The batch that is loaded on the first update event */

      batch = pulsecount_batch(priv->remaining, priv->guard);
      priv->remaining -= batch;

      pulsecount_putreg(priv, STM32_ATIM_RCR_OFFSET, batch - 1);
      pulsecount_modifyreg(priv, STM32_GTIM_CR1_OFFSET, GTIM_CR1_OPM, 0);
      priv->stopping = false;
    }
  else
    {
      /* There is only one batch: the timer stops at the update event that
       * ends it, by hardware and without another edge on the output.
       */

      pulsecount_modifyreg(priv, STM32_GTIM_CR1_OFFSET, 0, GTIM_CR1_OPM);
      priv->stopping = true;
    }

  /* Clear all pending interrupts, enable the update interrupt and the
   * timer.
   */

  pulsecount_putreg(priv, STM32_GTIM_SR_OFFSET, 0);
  pulsecount_putreg(priv, STM32_GTIM_DIER_OFFSET, GTIM_DIER_UIE);
  pulsecount_modifyreg(priv, STM32_GTIM_CR1_OFFSET, 0, GTIM_CR1_CEN);
}

/****************************************************************************
 * Name: pulsecount_set_apb_clock
 *
 * Description:
 *   Enable or disable APB clock for the timer peripheral
 *
 * Input Parameters:
 *   priv - A reference to the pulsecount block status
 *   on   - Enable clock if 'on' is 'true' and disable if 'false'
 *
 ****************************************************************************/

static int pulsecount_set_apb_clock(struct stm32_tim_s *priv, bool on)
{
  uint32_t en_bit  = 0;
  uint32_t regaddr = 0;
  int      ret     = OK;

  _info("timer %d clock enable: %d\n", priv->timid, on ? 1 : 0);

  /* Determine which timer to configure */

  switch (priv->timid)
    {
#ifdef CONFIG_STM32_TIM1_PULSECOUNT
      case 1:
        {
          regaddr = TIMRCCEN_TIM1;
          en_bit  = TIMEN_TIM1;
          break;
        }
#endif

#ifdef CONFIG_STM32_TIM8_PULSECOUNT
      case 8:
        {
          regaddr = TIMRCCEN_TIM8;
          en_bit  = TIMEN_TIM8;
          break;
        }
#endif

      default:
        {
          _err("ERROR: No such timer configured %d\n", priv->timid);
          ret = -EINVAL;
          goto errout;
        }
    }

  /* Enable/disable APB 1/2 clock for timer */

  _info("RCC_APBxENR base: %08" PRIx32 "  bits: %04" PRIx32 "\n",
          regaddr, en_bit);

  if (on)
    {
      modifyreg32(regaddr, 0, en_bit);
    }
  else
    {
      modifyreg32(regaddr, en_bit, 0);
    }

errout:
  return ret;
}

/****************************************************************************
 * Name: pulsecount_ll_setup
 *
 * Description:
 *   This method is called when the driver is opened.  The lower half driver
 *   should configure and initialize the device so that it is ready for use.
 *   It should not, however, output pulses until the start method is called.
 *
 * Input Parameters:
 *   dev - A reference to the lower half pulsecount driver state structure
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 * Assumptions:
 *   APB1 or 2 clocking for the GPIOs has already been configured by the RCC
 *   logic at power up.
 *
 ****************************************************************************/

static int pulsecount_ll_setup(struct pulsecount_lowerhalf_s *dev)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;
  int ret;

  _info("TIM%u\n", priv->timid);

  /* Enable APB1/2 clocking for timer. */

  ret = pulsecount_set_apb_clock(priv, true);
  if (ret < 0)
    {
      return ret;
    }

  pulsecount_dumpregs(dev, "Initially");

  /* The output pin is configured when the timer drives it, see
   * pulsecount_configure().
   */

  return OK;
}

/****************************************************************************
 * Name: pulsecount_ll_shutdown
 *
 * Description:
 *   This method is called when the driver is closed.  The lower half driver
 *   stop pulsed output, free any resources, disable the timer hardware, and
 *   put the system into the lowest possible power usage state
 *
 * Input Parameters:
 *   dev - A reference to the lower half pulsecount driver state structure
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pulsecount_ll_shutdown(struct pulsecount_lowerhalf_s *dev)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;
  uint32_t pincfg  = 0;
  uint16_t outputs = 0;
  int      ret     = OK;

  _info("TIM%u\n", priv->timid);

  /* Make sure that the output has been stopped */

  pulsecount_ll_stop(dev);

  /* Put the GPIO pin back to the default state, then release the output */

  pincfg = priv->channel.out1.pincfg;
  if (pincfg != 0)
    {
      _info("pincfg: %08" PRIx32 "\n", pincfg);

      pincfg &= (GPIO_PORT_MASK | GPIO_PIN_MASK);
      pincfg |= PINCFG_DEFAULT;

      stm32_configgpio(pincfg);
    }

  outputs = pulsecount_outputs_from_channels(priv, 0);
  pulsecount_outputs_enable(dev, outputs, false);
  pulsecount_moe_enable(dev, false);

  /* Disable APB1/2 clocking for timer. */

  ret = pulsecount_set_apb_clock(priv, false);

  return ret;
}

/****************************************************************************
 * Name: pulsecount_ll_stop
 *
 * Description:
 *   Stop the pulsed output and reset the timer resources
 *
 * Input Parameters:
 *   dev - A reference to the lower half pulsecount driver state structure
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 * Assumptions:
 *   This function is called to stop the pulsed output at anytime: a pulse
 *   that is being generated is cut.  The output stays enabled and is left
 *   at its inactive level.
 *
 ****************************************************************************/

static int pulsecount_ll_stop(struct pulsecount_lowerhalf_s *dev)
{
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;
  irqstate_t flags = 0;

  _info("TIM%u\n", priv->timid);

  /* Disable interrupts momentary to stop any ongoing timer processing and
   * to prevent any concurrent access to the reset register.
   */

  flags = enter_critical_section();

  /* Stop the timer and disable further interrupts */

  pulsecount_modifyreg(priv, STM32_GTIM_CR1_OFFSET,
                       GTIM_CR1_CEN | GTIM_CR1_OPM, 0);
  pulsecount_putreg(priv, STM32_GTIM_DIER_OFFSET, 0);

  /* Put the counter back to zero: the output goes inactive */

  pulsecount_putreg(priv, STM32_GTIM_EGR_OFFSET, GTIM_EGR_UG);
  pulsecount_putreg(priv, STM32_GTIM_SR_OFFSET, 0);

  priv->stopping  = false;
  priv->queued    = false;
  priv->chained   = false;
  priv->remaining = 0;

  leave_critical_section(flags);

  pulsecount_dumpregs(dev, "After stop");
  return OK;
}

/****************************************************************************
 * Name: pulsecount_ll_ioctl
 *
 * Description:
 *   Lower-half logic may support platform-specific ioctl commands
 *
 * Input Parameters:
 *   dev - A reference to the lower half pulsecount driver state structure
 *   cmd - The ioctl command
 *   arg - The argument accompanying the ioctl command
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pulsecount_ll_ioctl(struct pulsecount_lowerhalf_s *dev, int cmd,
                               unsigned long arg)
{
#ifdef CONFIG_DEBUG_TIMER_INFO
  struct stm32_tim_s *priv = (struct stm32_tim_s *)dev;

  /* There are no platform-specific ioctl commands */

  _info("TIM%u\n", priv->timid);
#endif
  return -ENOTTY;
}

static int pulsecount_setup(struct pulsecount_lowerhalf_s *dev)
{
  struct stm32_pulsecount_s *pulse = (struct stm32_pulsecount_s *)dev;
  int ret;

  ret = pulsecount_ll_setup((struct pulsecount_lowerhalf_s *)pulse->timer);
  if (ret < 0)
    {
      return ret;
    }

  return pulsecount_configure((struct pulsecount_lowerhalf_s *)pulse->timer);
}

static int pulsecount_shutdown(struct pulsecount_lowerhalf_s *dev)
{
  struct stm32_pulsecount_s *pulse = (struct stm32_pulsecount_s *)dev;

  return pulsecount_ll_shutdown((struct pulsecount_lowerhalf_s *)
                                pulse->timer);
}

static int pulsecount_start(struct pulsecount_lowerhalf_s *dev,
                            const struct pulsecount_info_s *info,
                            void *handle)
{
  struct stm32_pulsecount_s *pulse = (struct stm32_pulsecount_s *)dev;
  struct stm32_tim_s *priv = pulse->timer;

  /* Check if a pulsecount has been selected */

  if (info->count > 0)
    {
      /* Only the advanced timers (TIM1,8 can support the pulse counting)
       */

      if (priv->timtype != TIMTYPE_ADVANCED)
        {
          _err("ERROR: TIM%u cannot support pulse count: %" PRIu32 "\n",
                 priv->timid, info->count);
          return -EPERM;
        }
    }

  /* Save the handle */

  priv->handle = handle;

  /* Start the time */

  return pulsecount_timer((struct pulsecount_lowerhalf_s *)priv, info);
}

static int pulsecount_stop(struct pulsecount_lowerhalf_s *dev)
{
  struct stm32_pulsecount_s *pulse = (struct stm32_pulsecount_s *)dev;

  return pulsecount_ll_stop((struct pulsecount_lowerhalf_s *)pulse->timer);
}

static int pulsecount_ioctl(struct pulsecount_lowerhalf_s *dev,
                            int cmd, unsigned long arg)
{
  struct stm32_pulsecount_s *pulse = (struct stm32_pulsecount_s *)dev;

  return pulsecount_ll_ioctl((struct pulsecount_lowerhalf_s *)pulse->timer,
                             cmd, arg);
}

static int pulsecount_queue(struct pulsecount_lowerhalf_s *dev,
                            const struct pulsecount_info_s *info)
{
  struct stm32_pulsecount_s *pulse = (struct stm32_pulsecount_s *)dev;
  struct stm32_tim_s *priv = pulse->timer;
  struct stm32_train_s train;
  irqstate_t flags;
  int ret;

  ret = pulsecount_timing(priv, info, &train);
  if (ret < 0)
    {
      return ret;
    }

  /* The update interrupt takes the train from here: it never touches the
   * timer registers at a time that is not known relative to the update
   * events.
   */

  flags = enter_critical_section();
  if (priv->queued)
    {
      ret = -EAGAIN;
    }
  else
    {
      priv->next   = train;
      priv->queued = true;
    }

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

struct pulsecount_lowerhalf_s *stm32_pulsecountinitialize(int timer)
{
  struct stm32_pulsecount_s *lower = NULL;

  _info("TIM%u\n", timer);

  switch (timer)
    {
#ifdef CONFIG_STM32_TIM1_PULSECOUNT
      case 1:
        {
          lower = &g_pulsecount1lower;
          irq_attach(lower->timer->irq, pulsecount_tim1interrupt, NULL);
          up_disable_irq(lower->timer->irq);
          break;
        }
#endif

#ifdef CONFIG_STM32_TIM8_PULSECOUNT
      case 8:
        {
          lower = &g_pulsecount8lower;
          irq_attach(lower->timer->irq, pulsecount_tim8interrupt, NULL);
          up_disable_irq(lower->timer->irq);
          break;
        }
#endif

      default:
        {
          _err("ERROR: TIM%d does not support pulse count\n", timer);
          return NULL;
        }
    }

  return (struct pulsecount_lowerhalf_s *)lower;
}
