/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_qencoder.c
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

#include <errno.h>
#include <stdio.h>
#include <nuttx/debug.h>

#include <nuttx/irq.h>
#include <nuttx/sensors/qencoder.h>

#include "stm32_gpio.h"
#include "portenta-h7.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PMC_ENC_PIN(port, pin)  (GPIO_INPUT | GPIO_FLOAT | GPIO_EXTI | \
                                 (port) | (pin))

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct stm32_qe_s
{
  FAR const struct qe_ops_s *ops;     /* Must be first */
  uint32_t                   enca;
  uint32_t                   encb;
  uint32_t                   encz;
  uint32_t                   position;
  uint32_t                   base;
  int32_t                    index;   /* Position at the index pulse */
  bool                       useindex;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int stm32_qe_setup(FAR struct qe_lowerhalf_s *lower);
static int stm32_qe_shutdown(FAR struct qe_lowerhalf_s *lower);
static int stm32_qe_position(FAR struct qe_lowerhalf_s *lower,
                             FAR int32_t *pos);
static int stm32_qe_reset(FAR struct qe_lowerhalf_s *lower);
static int stm32_qe_setindex(FAR struct qe_lowerhalf_s *lower,
                             uint32_t pos);
static int stm32_qe_ioctl(FAR struct qe_lowerhalf_s *lower, int cmd,
                          unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct qe_ops_s g_qe_ops =
{
  .setup     = stm32_qe_setup,
  .shutdown  = stm32_qe_shutdown,
  .position  = stm32_qe_position,
  .setposmax = NULL,
  .reset     = stm32_qe_reset,
  .setindex  = stm32_qe_setindex,
  .ioctl     = stm32_qe_ioctl,
};

/* ENC0: A PJ8, B PH12, Z PH11.  ENC1: A PC13, B PI7, Z PJ10. */

static struct stm32_qe_s g_qe[2] =
{
  {
    .ops  = &g_qe_ops,
    .enca = PMC_ENC_PIN(GPIO_PORTJ, GPIO_PIN8),
    .encb = PMC_ENC_PIN(GPIO_PORTH, GPIO_PIN12),
    .encz = PMC_ENC_PIN(GPIO_PORTH, GPIO_PIN11),
  },
  {
    .ops  = &g_qe_ops,
    .enca = PMC_ENC_PIN(GPIO_PORTC, GPIO_PIN13),
    .encb = PMC_ENC_PIN(GPIO_PORTI, GPIO_PIN7),
    .encz = PMC_ENC_PIN(GPIO_PORTJ, GPIO_PIN10),
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_qe_state
 *
 * Description:
 *   The 2-bit Gray state of the A/B pins as a count modulo 4.
 *
 ****************************************************************************/

static uint32_t stm32_qe_state(FAR struct stm32_qe_s *priv)
{
  uint32_t a = stm32_gpioread(priv->enca);
  uint32_t b = stm32_gpioread(priv->encb);

  return (b << 1) | (a ^ b);
}

/****************************************************************************
 * Name: stm32_qe_interrupt
 *
 * Description:
 *   A or B edge: step the position by the change of the Gray state.  A
 *   double step (missed edge) is ignored.
 *
 ****************************************************************************/

static int stm32_qe_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct stm32_qe_s *priv = arg;
  uint32_t delta = (stm32_qe_state(priv) - priv->position) & 3;

  if (delta == 1)
    {
      priv->position++;
    }
  else if (delta == 3)
    {
      priv->position--;
    }

  return OK;
}

/****************************************************************************
 * Name: stm32_qe_index
 *
 * Description:
 *   Index rising edge: force the position to the index position.
 *
 ****************************************************************************/

static int stm32_qe_index(int irq, FAR void *context, FAR void *arg)
{
  FAR struct stm32_qe_s *priv = arg;

  if (priv->useindex && stm32_gpioread(priv->encz))
    {
      /* Keep the low two bits, they track the Gray state */

      priv->base = priv->position - priv->index;
    }

  return OK;
}

/****************************************************************************
 * Name: stm32_qe_setup
 ****************************************************************************/

static int stm32_qe_setup(FAR struct qe_lowerhalf_s *lower)
{
  FAR struct stm32_qe_s *priv = (FAR struct stm32_qe_s *)lower;

  stm32_configgpio(priv->enca);
  stm32_configgpio(priv->encb);
  stm32_configgpio(priv->encz);

  priv->position = stm32_qe_state(priv);
  priv->base     = priv->position;

  stm32_gpiosetevent(priv->enca, true, true, false,
                     stm32_qe_interrupt, priv);
  stm32_gpiosetevent(priv->encb, true, true, false,
                     stm32_qe_interrupt, priv);
  stm32_gpiosetevent(priv->encz, true, false, false,
                     stm32_qe_index, priv);
  return OK;
}

/****************************************************************************
 * Name: stm32_qe_shutdown
 ****************************************************************************/

static int stm32_qe_shutdown(FAR struct qe_lowerhalf_s *lower)
{
  FAR struct stm32_qe_s *priv = (FAR struct stm32_qe_s *)lower;

  stm32_gpiosetevent(priv->enca, false, false, false, NULL, NULL);
  stm32_gpiosetevent(priv->encb, false, false, false, NULL, NULL);
  stm32_gpiosetevent(priv->encz, false, false, false, NULL, NULL);
  return OK;
}

/****************************************************************************
 * Name: stm32_qe_position
 ****************************************************************************/

static int stm32_qe_position(FAR struct qe_lowerhalf_s *lower,
                             FAR int32_t *pos)
{
  FAR struct stm32_qe_s *priv = (FAR struct stm32_qe_s *)lower;

  *pos = (int32_t)(priv->position - priv->base);
  return OK;
}

/****************************************************************************
 * Name: stm32_qe_reset
 ****************************************************************************/

static int stm32_qe_reset(FAR struct qe_lowerhalf_s *lower)
{
  FAR struct stm32_qe_s *priv = (FAR struct stm32_qe_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();
  priv->base = priv->position;
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: stm32_qe_setindex
 *
 * Description:
 *   Set the position the index pulse forces.
 *
 ****************************************************************************/

static int stm32_qe_setindex(FAR struct qe_lowerhalf_s *lower,
                             uint32_t pos)
{
  FAR struct stm32_qe_s *priv = (FAR struct stm32_qe_s *)lower;

  priv->index    = (int32_t)pos;
  priv->useindex = true;
  return OK;
}

/****************************************************************************
 * Name: stm32_qe_ioctl
 ****************************************************************************/

static int stm32_qe_ioctl(FAR struct qe_lowerhalf_s *lower, int cmd,
                          unsigned long arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_qencoder_initialize
 *
 * Description:
 *   Register the Machine Control encoders as /dev/qe0 and /dev/qe1.
 *
 ****************************************************************************/

int stm32_qencoder_initialize(void)
{
  char devpath[12];
  int ret;
  int i;

  for (i = 0; i < 2; i++)
    {
      snprintf(devpath, sizeof(devpath), "/dev/qe%d", i);
      ret = qe_register(devpath, (FAR struct qe_lowerhalf_s *)&g_qe[i]);
      if (ret < 0)
        {
          snerr("ERROR: qe_register(%s) failed: %d\n", devpath, ret);
          return ret;
        }
    }

  return OK;
}
