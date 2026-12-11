/****************************************************************************
 * arch/arm/src/pp502x/pp502x_serial_opto.c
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
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/wqueue.h>
#include <nuttx/input/ipod_clickwheel.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "hardware/pp502x_serial_opto.h"
#include "pp502x_gpio.h"
#include "pp502x_serial_opto.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define OPTO_RESET_USEC         5
#define OPTO_SETTLE_USEC        50    /* From the interrupt to the read */
#define OPTO_TX_TIMEOUT_USEC    1500
#define OPTO_RESYNC_TICKS       1     /* The next tick */

#define OPTO_NWORDS             16    /* Power of two */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pp502x_serial_opto_s
{
  struct ipod_clickwheel_lowerhalf_s lower;     /* Must be first */

  struct work_s work;
  struct work_s resyncwork;

  volatile bool started;
  volatile uint8_t head;        /* Written by the interrupt */
  volatile uint8_t tail;        /* Written by the worker */
  uint32_t words[OPTO_NWORDS];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int
pp502x_serial_opto_start(struct ipod_clickwheel_lowerhalf_s *lower);
static void
pp502x_serial_opto_stop(struct ipod_clickwheel_lowerhalf_s *lower);
static int
pp502x_serial_opto_send(struct ipod_clickwheel_lowerhalf_s *lower,
                        uint32_t command);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct ipod_clickwheel_ops_s g_optoops =
{
  .start = pp502x_serial_opto_start,
  .stop  = pp502x_serial_opto_stop,
  .send  = pp502x_serial_opto_send,
};

static struct pp502x_serial_opto_s g_opto =
{
  .lower.ops = &g_optoops,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_serial_opto_start
 *
 * Description:
 *   Enable and reset the port and arm its receiver.
 *
 ****************************************************************************/

static int
pp502x_serial_opto_start(struct ipod_clickwheel_lowerhalf_s *lower)
{
  struct pp502x_serial_opto_s *priv = (struct pp502x_serial_opto_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();

  modifyreg32(PP502X_DEV_EN, 0, PP502X_DEV_OPTO);

  modifyreg32(PP502X_DEV_RS, 0, PP502X_DEV_OPTO);
  up_udelay(OPTO_RESET_USEC);
  modifyreg32(PP502X_DEV_RS, PP502X_DEV_OPTO, 0);

  modifyreg32(PP502X_DEV_INIT1, 0, PP502X_DEV_INIT1_BIT18);

  putreg32(PP502X_SERIAL_OPTO_CTRL_ARM | PP502X_SERIAL_OPTO_CTRL_TIMING,
           PP502X_SERIAL_OPTO_CTRL);
  putreg32(PP502X_SERIAL_OPTO_STATUS_ACK, PP502X_SERIAL_OPTO_STATUS);
  modifyreg32(PP502X_SERIAL_OPTO_STATUS, 0, PP502X_SERIAL_OPTO_STATUS_BIT24);

  priv->tail    = priv->head;
  priv->started = true;

  leave_critical_section(flags);

  up_enable_irq(PP502X_IRQ_I2C);
  return OK;
}

/****************************************************************************
 * Name: pp502x_serial_opto_stop
 ****************************************************************************/

static void
pp502x_serial_opto_stop(struct ipod_clickwheel_lowerhalf_s *lower)
{
  struct pp502x_serial_opto_s *priv = (struct pp502x_serial_opto_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();

  priv->started = false;
  modifyreg32(PP502X_DEV_EN, PP502X_DEV_OPTO, 0);

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: pp502x_serial_opto_send
 *
 * Description:
 *   Send one word.  GPIO_OPTO_MODE is given to the port and GPIO_OPTO_LINE
 *   is driven low for the time of the transfer.
 *
 ****************************************************************************/

static int
pp502x_serial_opto_send(struct ipod_clickwheel_lowerhalf_s *lower,
                        uint32_t command)
{
  uint32_t start;
  int ret = OK;

  up_disable_irq(PP502X_IRQ_I2C);

  pp502x_gpio_set_function(GPIO_OPTO_MODE, false);
  modifyreg32(PP502X_SERIAL_OPTO_STATUS, 0, PP502X_SERIAL_OPTO_STATUS_ACK);
  putreg32(command, PP502X_SERIAL_OPTO_TX);
  modifyreg32(PP502X_SERIAL_OPTO_CTRL, 0, PP502X_SERIAL_OPTO_CTRL_START);

  pp502x_gpio_put(GPIO_OPTO_LINE, false);
  pp502x_gpio_setdir(GPIO_OPTO_LINE, true);

  start = getreg32(PP502X_USEC_TIMER);
  while ((getreg32(PP502X_SERIAL_OPTO_STATUS) &
          PP502X_SERIAL_OPTO_STATUS_BUSY) != 0)
    {
      if (getreg32(PP502X_USEC_TIMER) - start >= OPTO_TX_TIMEOUT_USEC)
        {
          ret = -ETIMEDOUT;
          break;
        }
    }

  modifyreg32(PP502X_SERIAL_OPTO_CTRL, PP502X_SERIAL_OPTO_CTRL_START, 0);

  pp502x_gpio_set_function(GPIO_OPTO_MODE, true);
  pp502x_gpio_put(GPIO_OPTO_LINE, true);
  pp502x_gpio_setdir(GPIO_OPTO_LINE, false);

  modifyreg32(PP502X_SERIAL_OPTO_STATUS, 0, PP502X_SERIAL_OPTO_STATUS_ACK);
  modifyreg32(PP502X_SERIAL_OPTO_CTRL, 0, PP502X_SERIAL_OPTO_CTRL_ARM);

  up_enable_irq(PP502X_IRQ_I2C);
  return ret;
}

/****************************************************************************
 * Name: pp502x_serial_opto_resync
 *
 * Description:
 *   Arm the receiver again after a word that the upper half refused.
 *
 ****************************************************************************/

static void pp502x_serial_opto_resync(void *arg)
{
  struct pp502x_serial_opto_s *priv = arg;
  irqstate_t flags;

  flags = enter_critical_section();

  if (priv->started)
    {
      modifyreg32(PP502X_SERIAL_OPTO_CTRL, PP502X_SERIAL_OPTO_CTRL_ARM, 0);
      modifyreg32(PP502X_SERIAL_OPTO_STATUS, 0,
                  PP502X_SERIAL_OPTO_STATUS_RXREADY);
      modifyreg32(PP502X_SERIAL_OPTO_CTRL, 0, PP502X_SERIAL_OPTO_CTRL_ARM);
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: pp502x_serial_opto_worker
 ****************************************************************************/

static void pp502x_serial_opto_worker(void *arg)
{
  struct pp502x_serial_opto_s *priv = arg;
  uint8_t tail;
  int ret;

  while (priv->tail != priv->head)
    {
      tail = priv->tail;

      ret = ipod_clickwheel_frame(&priv->lower, priv->words[tail]);
      if (ret < 0 && work_available(&priv->resyncwork))
        {
          work_queue(HPWORK, &priv->resyncwork, pp502x_serial_opto_resync,
                     priv, OPTO_RESYNC_TICKS);
        }

      priv->tail = (tail + 1) & (OPTO_NWORDS - 1);
    }
}

/****************************************************************************
 * Name: pp502x_serial_opto_interrupt
 ****************************************************************************/

static int pp502x_serial_opto_interrupt(int irq, void *context, void *arg)
{
  struct pp502x_serial_opto_s *priv = arg;
  uint32_t word;
  uint8_t next;

  up_udelay(OPTO_SETTLE_USEC);

  if ((getreg32(PP502X_SERIAL_OPTO_STATUS) &
       PP502X_SERIAL_OPTO_STATUS_RXREADY) != 0)
    {
      word = getreg32(PP502X_SERIAL_OPTO_RX);
      next = (priv->head + 1) & (OPTO_NWORDS - 1);

      if (next != priv->tail)
        {
          priv->words[priv->head] = word;
          priv->head = next;
        }
    }

  /* The interrupt stays active until the status is cleared */

  modifyreg32(PP502X_SERIAL_OPTO_STATUS, 0, PP502X_SERIAL_OPTO_STATUS_ACK);
  putreg32(PP502X_SERIAL_OPTO_CTRL_REARM | PP502X_SERIAL_OPTO_CTRL_TIMING,
           PP502X_SERIAL_OPTO_CTRL);

  if (work_available(&priv->work))
    {
      work_queue(HPWORK, &priv->work, pp502x_serial_opto_worker, priv, 0);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_serial_opto_initialize
 ****************************************************************************/

struct ipod_clickwheel_lowerhalf_s *pp502x_serial_opto_initialize(void)
{
  struct pp502x_serial_opto_s *priv = &g_opto;
  int ret;

  /* The port has the interrupt of the I2C controller */

  ret = irq_attach(PP502X_IRQ_I2C, pp502x_serial_opto_interrupt, priv);
  if (ret < 0)
    {
      ierr("ERROR: irq_attach() failed: %d\n", ret);
      return NULL;
    }

  return &priv->lower;
}
