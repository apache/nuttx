/****************************************************************************
 * arch/tricore/src/common/aurix/tricore_gpio_port.c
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
#include <errno.h>

#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>
#include <nuttx/ioexpander/ioexpander.h>

#include "tricore_gpio.h"
#include "tricore_gpio_port.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define TRICORE_GPIO_PORT_NPINS  16   /* Pins of a port */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct tricore_gpio_port_s
{
  struct ioexpander_dev_s dev;  /* Driver interface, must be first */
  uint8_t port;                 /* Port number */
  uint16_t out;                 /* Output level written to each pin */
  spinlock_t lock;              /* Protects out */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int tricore_gpio_port_direction(FAR struct ioexpander_dev_s *dev,
                                       uint8_t pin, int direction);
static int tricore_gpio_port_option(FAR struct ioexpander_dev_s *dev,
                                    uint8_t pin, int opt, FAR void *val);
static int tricore_gpio_port_writepin(FAR struct ioexpander_dev_s *dev,
                                      uint8_t pin, bool value);
static int tricore_gpio_port_readpin(FAR struct ioexpander_dev_s *dev,
                                     uint8_t pin, FAR bool *value);
static int tricore_gpio_port_readbuf(FAR struct ioexpander_dev_s *dev,
                                     uint8_t pin, FAR bool *value);
#ifdef CONFIG_IOEXPANDER_INT_ENABLE
static FAR void *tricore_gpio_port_attach(FAR struct ioexpander_dev_s *dev,
                                          ioe_pinset_t pinset,
                                          ioe_callback_t callback,
                                          FAR void *arg);
static int tricore_gpio_port_detach(FAR struct ioexpander_dev_s *dev,
                                    FAR void *handle);
#endif
static int tricore_gpio_port_toggle(FAR struct ioexpander_dev_s *dev,
                                    uint8_t pin, FAR bool *value);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct ioexpander_ops_s g_tricore_gpio_port_ops =
{
  .ioe_direction = tricore_gpio_port_direction,
  .ioe_option    = tricore_gpio_port_option,
  .ioe_writepin  = tricore_gpio_port_writepin,
  .ioe_readpin   = tricore_gpio_port_readpin,
  .ioe_readbuf   = tricore_gpio_port_readbuf,
#ifdef CONFIG_IOEXPANDER_INT_ENABLE
  .ioe_attach    = tricore_gpio_port_attach,
  .ioe_detach    = tricore_gpio_port_detach,
#endif
  .ioe_toggle    = tricore_gpio_port_toggle,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tricore_gpio_port_pinset
 *
 * Description:
 *   Return the pin set of a pin of the port.
 *
 ****************************************************************************/

static uint32_t
tricore_gpio_port_pinset(FAR struct tricore_gpio_port_s *priv, uint8_t pin)
{
  return GPIO_PORT(priv->port) | GPIO_PIN(pin);
}

/****************************************************************************
 * Name: tricore_gpio_port_direction
 *
 * Description:
 *   Make a pin a GPIO input or output.  An output starts with the level
 *   last written to the pin, low if none was written.
 *
 ****************************************************************************/

static int tricore_gpio_port_direction(FAR struct ioexpander_dev_s *dev,
                                       uint8_t pin, int direction)
{
  FAR struct tricore_gpio_port_s *priv =
    (FAR struct tricore_gpio_port_s *)dev;
  uint32_t pinset;

  if (pin >= TRICORE_GPIO_PORT_NPINS)
    {
      return -EINVAL;
    }

  pinset = tricore_gpio_port_pinset(priv, pin);

  switch (direction)
    {
      case IOEXPANDER_DIRECTION_IN:
        pinset |= GPIO_INPUT | GPIO_FLOAT;
        break;

      case IOEXPANDER_DIRECTION_IN_PULLUP:
        pinset |= GPIO_INPUT | GPIO_PULLUP;
        break;

      case IOEXPANDER_DIRECTION_IN_PULLDOWN:
        pinset |= GPIO_INPUT | GPIO_PULLDOWN;
        break;

      case IOEXPANDER_DIRECTION_OUT:
        pinset |= GPIO_OUTPUT;
        break;

      case IOEXPANDER_DIRECTION_OUT_OPENDRAIN:
        pinset |= GPIO_OUTPUT | GPIO_OPENDRAIN;
        break;

      default:
        return -EINVAL;
    }

  if ((priv->out & (1 << pin)) != 0)
    {
      pinset |= GPIO_OUTPUT_SET;
    }

  return tricore_gpio_config(pinset);
}

/****************************************************************************
 * Name: tricore_gpio_port_option
 *
 * Description:
 *   The pins have no interrupts yet, so only the options that disable an
 *   interrupt are accepted.
 *
 ****************************************************************************/

static int tricore_gpio_port_option(FAR struct ioexpander_dev_s *dev,
                                    uint8_t pin, int opt, FAR void *val)
{
  if (pin >= TRICORE_GPIO_PORT_NPINS)
    {
      return -EINVAL;
    }

  switch (opt)
    {
      case IOEXPANDER_OPTION_INTCFG:
      case IOEXPANDER_OPTION_WAKEUPCFG:
        return (uintptr_t)val == IOEXPANDER_VAL_DISABLE ? OK : -ENOTSUP;

      default:
        return -ENOTSUP;
    }
}

static int tricore_gpio_port_writepin(FAR struct ioexpander_dev_s *dev,
                                      uint8_t pin, bool value)
{
  FAR struct tricore_gpio_port_s *priv =
    (FAR struct tricore_gpio_port_s *)dev;
  irqstate_t flags;

  if (pin >= TRICORE_GPIO_PORT_NPINS)
    {
      return -EINVAL;
    }

  flags = spin_lock_irqsave(&priv->lock);

  if (value)
    {
      priv->out |= 1 << pin;
    }
  else
    {
      priv->out &= ~(1 << pin);
    }

  tricore_gpio_write(tricore_gpio_port_pinset(priv, pin), value);
  spin_unlock_irqrestore(&priv->lock, flags);
  return OK;
}

static int tricore_gpio_port_readpin(FAR struct ioexpander_dev_s *dev,
                                     uint8_t pin, FAR bool *value)
{
  FAR struct tricore_gpio_port_s *priv =
    (FAR struct tricore_gpio_port_s *)dev;

  if (pin >= TRICORE_GPIO_PORT_NPINS)
    {
      return -EINVAL;
    }

  *value = tricore_gpio_read(tricore_gpio_port_pinset(priv, pin));
  return OK;
}

static int tricore_gpio_port_readbuf(FAR struct ioexpander_dev_s *dev,
                                     uint8_t pin, FAR bool *value)
{
  FAR struct tricore_gpio_port_s *priv =
    (FAR struct tricore_gpio_port_s *)dev;

  if (pin >= TRICORE_GPIO_PORT_NPINS)
    {
      return -EINVAL;
    }

  *value = (priv->out & (1 << pin)) != 0;
  return OK;
}

#ifdef CONFIG_IOEXPANDER_INT_ENABLE
static FAR void *tricore_gpio_port_attach(FAR struct ioexpander_dev_s *dev,
                                          ioe_pinset_t pinset,
                                          ioe_callback_t callback,
                                          FAR void *arg)
{
  return NULL;
}

static int tricore_gpio_port_detach(FAR struct ioexpander_dev_s *dev,
                                    FAR void *handle)
{
  return -ENOTSUP;
}
#endif

static int tricore_gpio_port_toggle(FAR struct ioexpander_dev_s *dev,
                                    uint8_t pin, FAR bool *value)
{
  FAR struct tricore_gpio_port_s *priv =
    (FAR struct tricore_gpio_port_s *)dev;
  irqstate_t flags;
  bool level;

  if (pin >= TRICORE_GPIO_PORT_NPINS)
    {
      return -EINVAL;
    }

  flags = spin_lock_irqsave(&priv->lock);

  priv->out ^= 1 << pin;
  level = (priv->out & (1 << pin)) != 0;
  tricore_gpio_write(tricore_gpio_port_pinset(priv, pin), level);

  spin_unlock_irqrestore(&priv->lock, flags);

  if (value != NULL)
    {
      *value = level;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tricore_gpio_port_initialize
 ****************************************************************************/

FAR struct ioexpander_dev_s *tricore_gpio_port_initialize(int port)
{
  FAR struct tricore_gpio_port_s *priv;

  if (port < 0 || port > GPIO_PORT_OF(GPIO_PORT_MASK))
    {
      return NULL;
    }

  priv = kmm_zalloc(sizeof(struct tricore_gpio_port_s));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->dev.ops = &g_tricore_gpio_port_ops;
  priv->port    = port;
  spin_lock_init(&priv->lock);

  return &priv->dev;
}
