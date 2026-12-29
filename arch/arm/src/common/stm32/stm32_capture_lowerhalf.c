/****************************************************************************
 * arch/arm/src/common/stm32/stm32_capture_lowerhalf.c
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

#include <sys/types.h>

#include <stdint.h>
#include <string.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/timers/capture.h>

#include <arch/board/board.h>

#include "stm32_capture.h"

#if defined(CONFIG_STM32_CAP)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define STM32_TIM1_RES   16
#ifdef CONFIG_STM32_HAVE_TIM2_32BITS
#  define STM32_TIM2_RES 32
#else
#  define STM32_TIM2_RES 16
#endif
#define STM32_TIM3_RES   16
#define STM32_TIM4_RES   16
#ifdef CONFIG_STM32_HAVE_TIM5_32BITS
#  define STM32_TIM5_RES 32
#else
#  define STM32_TIM5_RES 16
#endif
#define STM32_TIM8_RES   16
#define STM32_TIM9_RES   16
#define STM32_TIM10_RES  16
#define STM32_TIM11_RES  16
#define STM32_TIM12_RES  16
#define STM32_TIM13_RES  16
#define STM32_TIM14_RES  16
#define STM32_TIM15_RES  16
#define STM32_TIM16_RES  16
#define STM32_TIM17_RES  16

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This structure provides the private representation of the "lower-half"
 * driver state structure.  This structure must be cast-compatible with the
 * cap_lowerhalf_s structure.
 */

struct stm32_lowerhalf_s
{
  const struct cap_ops_s *ops;       /* Lower half operations */
  struct stm32_cap_dev_s *cap;       /* stm32 capture driver */
  bool                   started;    /* True: Timer has been started */
  const uint8_t          resolution; /* Number of bits in the timer */
  uint8_t                channel;    /* pwm input channel */
  const bool             single;     /* Timer has only channel 1 */
  uint32_t               clock;      /* Timer clock frequency */
  uint8_t                duty;       /* Result pwm frequency */
  uint32_t               freq;       /* Result pwm frequency */
  uint32_t               edges;      /* Result pwm edges */
  uint32_t               rise;       /* Counter at the last rising edge */
  uint32_t               capture;    /* Counter at the last notified edge */
  bool                   valid;      /* rise holds a previous edge */
#ifdef CONFIG_CAPTURE_NOTIFY
  capture_notify_t       cb;         /* Edge notification callback */
  void                  *priv;       /* Argument of the callback */
  enum cap_type_e        type;       /* Edges that are notified */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int stm32_cap_handler(int irq, void * context, void * arg);

/* "Lower half" driver methods **********************************************/

static int stm32_start(struct cap_lowerhalf_s *lower);
static int stm32_stop(struct cap_lowerhalf_s *lower);
static int stm32_getduty(struct cap_lowerhalf_s *lower, uint8_t *duty);
static int stm32_getfreq(struct cap_lowerhalf_s *lower, uint32_t *freq);
static int stm32_getedges(struct cap_lowerhalf_s *lower, uint32_t *edges);
#ifdef CONFIG_CAPTURE_NOTIFY
static int stm32_bind(struct cap_lowerhalf_s *lower, enum cap_type_e type,
                      capture_notify_t cb, void *priv);
static int stm32_unbind(struct cap_lowerhalf_s *lower);
#endif
static int stm32_getcount(struct cap_lowerhalf_s *lower, uint32_t *count);
static int stm32_getcapture(struct cap_lowerhalf_s *lower,
                            uint32_t *count);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* "Lower half" driver methods */

static const struct cap_ops_s g_cap_ops =
{
  .start       = stm32_start,
  .stop        = stm32_stop,
  .getduty     = stm32_getduty,
  .getfreq     = stm32_getfreq,
  .getedges    = stm32_getedges,
#ifdef CONFIG_CAPTURE_NOTIFY
  .bind        = stm32_bind,
  .unbind      = stm32_unbind,
#endif
  .getcount    = stm32_getcount,
  .getcapture  = stm32_getcapture,
};

#ifdef CONFIG_STM32_TIM1_CAP
static struct stm32_lowerhalf_s g_cap1_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM1_RES,
  .channel     = CONFIG_STM32_TIM1_CHANNEL,
  .clock       = CONFIG_STM32_TIM1_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM2_CAP
static struct stm32_lowerhalf_s g_cap2_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM2_RES,
  .channel     = CONFIG_STM32_TIM2_CHANNEL,
  .clock       = CONFIG_STM32_TIM2_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM3_CAP
static struct stm32_lowerhalf_s g_cap3_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM3_RES,
  .channel     = CONFIG_STM32_TIM3_CHANNEL,
  .clock       = CONFIG_STM32_TIM3_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM4_CAP
static struct stm32_lowerhalf_s g_cap4_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM4_RES,
  .channel     = CONFIG_STM32_TIM4_CHANNEL,
  .clock       = CONFIG_STM32_TIM4_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM5_CAP
static struct stm32_lowerhalf_s g_cap5_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM5_RES,
  .channel     = CONFIG_STM32_TIM5_CHANNEL,
  .clock       = CONFIG_STM32_TIM5_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM8_CAP
static struct stm32_lowerhalf_s g_cap8_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM8_RES,
  .channel     = CONFIG_STM32_TIM8_CHANNEL,
  .clock       = CONFIG_STM32_TIM8_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM9_CAP
static struct stm32_lowerhalf_s g_cap9_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM9_RES,
  .channel     = CONFIG_STM32_TIM9_CHANNEL,
  .clock       = CONFIG_STM32_TIM9_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM10_CAP
static struct stm32_lowerhalf_s g_cap10_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM10_RES,
  .channel     = CONFIG_STM32_TIM10_CHANNEL,
  .single      = true,
  .clock       = CONFIG_STM32_TIM10_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM11_CAP
static struct stm32_lowerhalf_s g_cap11_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM11_RES,
  .channel     = CONFIG_STM32_TIM11_CHANNEL,
  .single      = true,
  .clock       = CONFIG_STM32_TIM11_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM12_CAP
static struct stm32_lowerhalf_s g_cap12_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM12_RES,
  .channel     = CONFIG_STM32_TIM12_CHANNEL,
  .clock       = CONFIG_STM32_TIM12_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM13_CAP
static struct stm32_lowerhalf_s g_cap13_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM13_RES,
  .channel     = CONFIG_STM32_TIM13_CHANNEL,
  .single      = true,
  .clock       = CONFIG_STM32_TIM13_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM14_CAP
static struct stm32_lowerhalf_s g_cap14_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM14_RES,
  .channel     = CONFIG_STM32_TIM14_CHANNEL,
  .single      = true,
  .clock       = CONFIG_STM32_TIM14_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM15_CAP
static struct stm32_lowerhalf_s g_cap15_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM15_RES,
  .channel     = CONFIG_STM32_TIM15_CHANNEL,
  .clock       = CONFIG_STM32_TIM15_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM16_CAP
static struct stm32_lowerhalf_s g_cap16_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM16_RES,
  .channel     = CONFIG_STM32_TIM16_CHANNEL,
  .single      = true,
  .clock       = CONFIG_STM32_TIM16_CLOCK,
};
#endif

#ifdef CONFIG_STM32_TIM17_CAP
static struct stm32_lowerhalf_s g_cap17_lowerhalf =
{
  .ops         = &g_cap_ops,
  .resolution  = STM32_TIM17_RES,
  .channel     = CONFIG_STM32_TIM17_CHANNEL,
  .single      = true,
  .clock       = CONFIG_STM32_TIM17_CLOCK,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_cap_handler
 *
 * Description:
 *   timer interrupt handler
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

static int stm32_cap_handler(int irq, void * context, void * arg)
{
  struct stm32_lowerhalf_s *lower = (struct stm32_lowerhalf_s *) arg;
  uint32_t mask = UINT32_MAX >> (32 - lower->resolution);
  uint8_t ch = 0x3 & lower->channel;
  uint8_t pair = 0x3 & (~ch);
  uint64_t high;
  uint32_t period;
  uint32_t rise;
  int flags = 0;

  flags = (int)STM32_CAP_GETFLAGS(lower->cap) ;

  STM32_CAP_ACKFLAGS(lower->cap, flags);

  /* The counter runs freely, channel 'ch' latches it on the rising edge
   * and channel 'pair' on the falling edge of the same input.  The period
   * is the difference between two rising edges and the high time the
   * difference between a rising edge and the next falling edge.  A timer
   * with only channel 1 has no 'pair' and measures the period only.
   */

  if (flags & STM32_CAP_FLAG_IRQ_CH(ch))
    {
      rise = STM32_CAP_GETCAPTURE(lower->cap, ch);

      if (lower->valid)
        {
          period = (rise - lower->rise) & mask;
          high   = lower->single ? 0 :
                   (STM32_CAP_GETCAPTURE(lower->cap, pair) - lower->rise) &
                   mask;

          if (period != 0)
            {
              lower->duty = 100 * high / period;
              lower->freq = lower->clock / period;
            }
          else
            {
              lower->duty = 0;
              lower->freq = 0;
            }
        }

      lower->rise  = rise;
      lower->valid = true;
      lower->edges++;

#ifdef CONFIG_CAPTURE_NOTIFY
      if (lower->cb != NULL && lower->type != CAP_TYPE_FALLING)
        {
          lower->capture = rise;
          lower->cb((struct cap_lowerhalf_s *)lower, lower->priv);
        }
#endif
    }

#ifdef CONFIG_CAPTURE_NOTIFY
  /* The interrupt of the falling edge is only enabled when it is notified */

  if ((flags & STM32_CAP_FLAG_IRQ_CH(pair)) && lower->cb != NULL &&
      lower->type != CAP_TYPE_RISING)
    {
      lower->capture = STM32_CAP_GETCAPTURE(lower->cap, pair);
      lower->cb((struct cap_lowerhalf_s *)lower, lower->priv);
    }
#endif

  return OK;
}

/****************************************************************************
 * Name: stm32_start
 *
 * Description:
 *   Start the timer, resetting the time to the current timeout,
 *
 * Input Parameters:
 *   lower - A pointer the publicly visible representation of the
 *           "lower-half" driver state structure.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int stm32_start(struct cap_lowerhalf_s *lower)
{
  struct stm32_lowerhalf_s *priv = (struct stm32_lowerhalf_s *)lower;
  int flags = 0;
  uint32_t maxtimeout = (uint32_t)(((uint64_t)1 << priv->resolution) - 1);

  if (priv->started)
    {
      /* Return EBUSY to indicate that the timer was already running */

      return -EBUSY;
    }

  priv->duty    = 0;
  priv->freq    = 0;
  priv->capture = 0;
  priv->edges   = 0;
  priv->valid   = false;

  switch (priv->channel)
    {
      case 1:
        STM32_CAP_SETSMC(priv->cap, STM32_CAP_SMS_INT);

        STM32_CAP_SETCLOCK(priv->cap, priv->clock, maxtimeout);

        STM32_CAP_SETCHANNEL(priv->cap, 1,
                             STM32_CAP_EDGE_RISING |
                             STM32_CAP_MAPPED_TI1);

        if (!priv->single)
          {
            STM32_CAP_SETCHANNEL(priv->cap, 2,
                                 STM32_CAP_EDGE_FALLING |
                                 STM32_CAP_MAPPED_TI2);
          }

        flags = (int)STM32_CAP_GETFLAGS(priv->cap);
        STM32_CAP_ACKFLAGS(priv->cap, flags);

        STM32_CAP_SETISR(priv->cap, stm32_cap_handler, priv);
        STM32_CAP_ENABLEINT(priv->cap, STM32_CAP_FLAG_IRQ_CH_1, true);

        priv->started = true;
        break;

      case 2:
        STM32_CAP_SETSMC(priv->cap, STM32_CAP_SMS_INT);

        STM32_CAP_SETCLOCK(priv->cap, priv->clock, maxtimeout);

        STM32_CAP_SETCHANNEL(priv->cap, 2,
                             STM32_CAP_EDGE_RISING |
                             STM32_CAP_MAPPED_TI1);
        STM32_CAP_SETCHANNEL(priv->cap, 1,
                             STM32_CAP_EDGE_FALLING |
                             STM32_CAP_MAPPED_TI2);

        flags = (int)STM32_CAP_GETFLAGS(priv->cap);
        STM32_CAP_ACKFLAGS(priv->cap, flags);

        STM32_CAP_SETISR(priv->cap, stm32_cap_handler, priv);
        STM32_CAP_ENABLEINT(priv->cap, STM32_CAP_FLAG_IRQ_CH_2, true);

        priv->started = true;
        break;

      default:
        return ERROR;
    }

  return OK;
}

/****************************************************************************
 * Name: stm32_stop
 *
 * Description:
 *   Stop the capture
 *
 * Input Parameters:
 *   lower - A pointer the publicly visible representation of the
 *           "lower-half" driver state structure.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int stm32_stop(struct cap_lowerhalf_s *lower)
{
  struct stm32_lowerhalf_s *priv = (struct stm32_lowerhalf_s *)lower;

  if (priv->started)
    {
      switch (priv->channel)
        {
          case 1:
            STM32_CAP_ENABLEINT(priv->cap, STM32_CAP_FLAG_IRQ_CH_1 |
                                STM32_CAP_FLAG_IRQ_CH_2, false);
            STM32_CAP_SETCHANNEL(priv->cap, 1,
                                 STM32_CAP_EDGE_DISABLED |
                                 STM32_CAP_MAPPED_TI1);

            if (!priv->single)
              {
                STM32_CAP_SETCHANNEL(priv->cap, 2,
                                     STM32_CAP_EDGE_DISABLED |
                                     STM32_CAP_MAPPED_TI2);
              }
            break;

          case 2:
            STM32_CAP_ENABLEINT(priv->cap, STM32_CAP_FLAG_IRQ_CH_1 |
                                STM32_CAP_FLAG_IRQ_CH_2, false);
            STM32_CAP_SETCHANNEL(priv->cap, 2,
                                 STM32_CAP_EDGE_DISABLED |
                                 STM32_CAP_MAPPED_TI1);
            STM32_CAP_SETCHANNEL(priv->cap, 1,
                                 STM32_CAP_EDGE_DISABLED |
                                 STM32_CAP_MAPPED_TI2);
            break;

          default:
            return ERROR;
        }

      STM32_CAP_SETISR(priv->cap, NULL, NULL);
      STM32_CAP_SETCLOCK(priv->cap, 0, 0);
      priv->started = false;
      return OK;
    }

  /* Return ENODEV to indicate that the timer was not running */

  return -ENODEV;
}

/****************************************************************************
 * Name: stm32_getduty
 *
 * Description:
 *   get result duty
 *
 * Input Parameters:
 *   lower - A pointer the publicly visible representation of the
 *             "lower-half" driver state structure.
 *   duty  - DutyCycle * 100.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int stm32_getduty(struct cap_lowerhalf_s *lower, uint8_t *duty)
{
  struct stm32_lowerhalf_s *priv = (struct stm32_lowerhalf_s *)lower;
  irqstate_t flags;

  if (priv->single)
    {
      return -ENOTSUP;
    }

  flags = enter_critical_section();

  *duty = priv->duty;

  leave_critical_section(flags);

  return OK;
}

/****************************************************************************
 * Name: stm32_getfreq
 *
 * Description:
 *   get result freq
 *
 * Input Parameters:
 *   lower - A pointer the publicly visible representation of the
 *             "lower-half" driver state structure.
 *   freq  - Frequency in Hz.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int stm32_getfreq(struct cap_lowerhalf_s *lower, uint32_t *freq)
{
  struct stm32_lowerhalf_s *priv = (struct stm32_lowerhalf_s *)lower;

  irqstate_t flags = enter_critical_section();

  *freq = priv->freq;

  leave_critical_section(flags);

  return OK;
}

/****************************************************************************
 * Name: stm32_getedges
 *
 * Description:
 *   get result edges
 *
 * Input Parameters:
 *   lower - A pointer the publicly visible representation of the
 *             "lower-half" driver state structure.
 *   edges - Number of edges seen.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int stm32_getedges(struct cap_lowerhalf_s *lower, uint32_t *edges)
{
  struct stm32_lowerhalf_s *priv = (struct stm32_lowerhalf_s *)lower;

  irqstate_t flags = enter_critical_section();

  *edges = priv->edges;

  leave_critical_section(flags);

  return OK;
}

#ifdef CONFIG_CAPTURE_NOTIFY
/****************************************************************************
 * Name: stm32_bind
 *
 * Description:
 *   Bind the edge notification callback.  The rising edge is captured by
 *   the configured channel and the falling edge by its paired channel,
 *   whose interrupt is only enabled when the falling edge is notified.
 *
 * Input Parameters:
 *   lower - A pointer the publicly visible representation of the
 *           "lower-half" driver state structure.
 *   type  - The edges to notify.
 *   cb    - The callback, called from the interrupt handler.
 *   priv  - The argument of the callback.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int stm32_bind(struct cap_lowerhalf_s *lower, enum cap_type_e type,
                      capture_notify_t cb, void *priv)
{
  struct stm32_lowerhalf_s *dev = (struct stm32_lowerhalf_s *)lower;
  uint8_t pair = 0x3 & (~dev->channel);
  irqstate_t flags;

  if (dev->channel != 1 && dev->channel != 2)
    {
      return -EINVAL;
    }

  if (dev->single && type != CAP_TYPE_RISING)
    {
      return -ENOTSUP;
    }

  flags = enter_critical_section();

  dev->cb   = cb;
  dev->priv = priv;
  dev->type = type;

  STM32_CAP_ACKFLAGS(dev->cap, STM32_CAP_FLAG_IRQ_CH(pair));
  STM32_CAP_ENABLEINT(dev->cap, STM32_CAP_FLAG_IRQ_CH(pair),
                      type != CAP_TYPE_RISING);

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: stm32_unbind
 *
 * Description:
 *   Unbind the edge notification callback.
 *
 * Input Parameters:
 *   lower - A pointer the publicly visible representation of the
 *           "lower-half" driver state structure.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int stm32_unbind(struct cap_lowerhalf_s *lower)
{
  struct stm32_lowerhalf_s *dev = (struct stm32_lowerhalf_s *)lower;
  uint8_t pair = 0x3 & (~dev->channel);
  irqstate_t flags;

  flags = enter_critical_section();

  STM32_CAP_ENABLEINT(dev->cap, STM32_CAP_FLAG_IRQ_CH(pair), false);
  dev->cb   = NULL;
  dev->priv = NULL;

  leave_critical_section(flags);
  return OK;
}
#endif

/****************************************************************************
 * Name: stm32_getcount
 *
 * Description:
 *   Get the current value of the free running counter.
 *
 * Input Parameters:
 *   lower - A pointer the publicly visible representation of the
 *           "lower-half" driver state structure.
 *   count - The counter value.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int stm32_getcount(struct cap_lowerhalf_s *lower, uint32_t *count)
{
  struct stm32_lowerhalf_s *priv = (struct stm32_lowerhalf_s *)lower;

  *count = STM32_CAP_GETCAPTURE(priv->cap, STM32_CAP_CHANNEL_COUNTER);
  return OK;
}

/****************************************************************************
 * Name: stm32_getcapture
 *
 * Description:
 *   Get the counter value latched by the hardware on the last notified
 *   edge.
 *
 * Input Parameters:
 *   lower - A pointer the publicly visible representation of the
 *           "lower-half" driver state structure.
 *   count - The latched counter value.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int stm32_getcapture(struct cap_lowerhalf_s *lower, uint32_t *count)
{
  struct stm32_lowerhalf_s *priv = (struct stm32_lowerhalf_s *)lower;

  *count = priv->capture;
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_cap_initialize
 *
 * Description:
 *   Initialize one timer for use with the upper_level capture driver.
 *
 * Input Parameters:
 *   timer - A number identifying the timer use.  The number of valid timer
 *     IDs varies with the STM32 MCU and MCU family but is somewhere in
 *     the range of {1,..,5 8,...,14}.
 *
 * Returned Value:
 *   On success, a pointer to the STM32 lower half capture driver returned.
 *   NULL is returned on any failure.
 *
 ****************************************************************************/

struct cap_lowerhalf_s *stm32_cap_initialize(int timer)
{
  struct stm32_lowerhalf_s *lower = NULL;

  switch (timer)
    {
#ifdef CONFIG_STM32_TIM1_CAP
      case 1:
        lower = &g_cap1_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM2_CAP
      case 2:
        lower = &g_cap2_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM3_CAP
      case 3:
        lower = &g_cap3_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM4_CAP
      case 4:
        lower = &g_cap4_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM5_CAP
      case 5:
        lower = &g_cap5_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM8_CAP
      case 8:
        lower = &g_cap8_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM9_CAP
      case 9:
        lower = &g_cap9_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM10_CAP
      case 10:
        lower = &g_cap10_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM11_CAP
      case 11:
        lower = &g_cap11_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM12_CAP
      case 12:
        lower = &g_cap12_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM13_CAP
      case 13:
        lower = &g_cap13_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM14_CAP
      case 14:
        lower = &g_cap14_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM15_CAP
      case 15:
        lower = &g_cap15_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM16_CAP
      case 16:
        lower = &g_cap16_lowerhalf;
        break;
#endif
#ifdef CONFIG_STM32_TIM17_CAP
      case 17:
        lower = &g_cap17_lowerhalf;
        break;
#endif
      default:
        {
          lower = NULL;
          goto errout;
        }
    }

  /* Initialize the elements of lower half state structure */

  lower->started  = false;
  lower->cap      = stm32_cap_init(timer);

  if (lower->cap == NULL)
    {
      lower = NULL;
    }

errout:
  return (struct cap_lowerhalf_s *)lower;
}

#endif /* CONFIG_STM32_CAP */
