/****************************************************************************
 * boards/arm/pp502x/apple-ipod-video/src/pp502x_gpio.c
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

#include <sys/param.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <nuttx/ioexpander/gpio.h>
#include <nuttx/irq.h>

#include <arch/board/board.h>

#include "apple_ipod_video.h"
#include "pp502x_gpio.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pp502x_gpio_dev_s
{
  struct gpio_dev_s gpio;
  uint32_t          pin;
  uint8_t           minor;
  pin_interrupt_t   callback;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int pp502x_gpiodev_read(struct gpio_dev_s *dev, bool *value);
static int pp502x_gpiodev_write(struct gpio_dev_s *dev, bool value);
static int pp502x_gpiodev_attach(struct gpio_dev_s *dev,
                                 pin_interrupt_t callback);
static int pp502x_gpiodev_enable(struct gpio_dev_s *dev, bool enable);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct gpio_operations_s g_gpio_ops =
{
  .go_read   = pp502x_gpiodev_read,
  .go_write  = pp502x_gpiodev_write,
  .go_attach = pp502x_gpiodev_attach,
  .go_enable = pp502x_gpiodev_enable,
};

static struct pp502x_gpio_dev_s g_gpio_devs[] =
{
  {
    .gpio.gp_pintype = GPIO_INPUT_PIN,
    .pin             = GPIO_USB_VBUS,
    .minor           = 0,
  },
#ifndef CONFIG_APPLE_IPOD_VIDEO_LCD
  {
    .gpio.gp_pintype = GPIO_OUTPUT_PIN,
    .pin             = GPIO_BL_LED,
    .minor           = 1,
  },
#endif
  {
#ifdef CONFIG_PP502X_SERIAL_OPTO
    .gpio.gp_pintype = GPIO_INPUT_PIN,
#else
    .gpio.gp_pintype = GPIO_INTERRUPT_PIN,
#endif
    .pin             = GPIO_HOLD,
    .minor           = 2,
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int pp502x_gpiodev_read(struct gpio_dev_s *dev, bool *value)
{
  struct pp502x_gpio_dev_s *priv = (struct pp502x_gpio_dev_s *)dev;

  *value = pp502x_gpio_get(priv->pin);
  return OK;
}

static int pp502x_gpiodev_write(struct gpio_dev_s *dev, bool value)
{
  struct pp502x_gpio_dev_s *priv = (struct pp502x_gpio_dev_s *)dev;

  pp502x_gpio_put(priv->pin, value);
  return OK;
}

static int pp502x_gpiodev_interrupt(int irq, void *context, void *arg)
{
  struct pp502x_gpio_dev_s *priv = arg;

  priv->callback(&priv->gpio, priv->minor);
  return OK;
}

static int pp502x_gpiodev_attach(struct gpio_dev_s *dev,
                                 pin_interrupt_t callback)
{
  struct pp502x_gpio_dev_s *priv = (struct pp502x_gpio_dev_s *)dev;
  int ret;

  ret = pp502x_gpio_irq_attach(priv->pin, PP502X_GPIO_INTR_CHANGE,
                               callback != NULL ?
                               pp502x_gpiodev_interrupt : NULL, priv);
  if (ret >= 0)
    {
      priv->callback = callback;
    }

  return ret;
}

static int pp502x_gpiodev_enable(struct gpio_dev_s *dev, bool enable)
{
  struct pp502x_gpio_dev_s *priv = (struct pp502x_gpio_dev_s *)dev;

  if (enable)
    {
      pp502x_gpio_enable_irq(priv->pin);
    }
  else
    {
      pp502x_gpio_disable_irq(priv->pin);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_dev_gpio_init
 ****************************************************************************/

int pp502x_dev_gpio_init(void)
{
  struct pp502x_gpio_dev_s *priv;
  size_t i;
  int ret;

  for (i = 0; i < nitems(g_gpio_devs); i++)
    {
      priv = &g_gpio_devs[i];
      priv->gpio.gp_ops = &g_gpio_ops;

      pp502x_gpio_set_function(priv->pin, true);

      if (priv->gpio.gp_pintype == GPIO_OUTPUT_PIN)
        {
          pp502x_gpio_put(priv->pin, false);
          pp502x_gpio_setdir(priv->pin, true);
        }
      else
        {
          pp502x_gpio_setdir(priv->pin, false);
        }

      ret = gpio_pin_register(&priv->gpio, priv->minor);
      if (ret < 0)
        {
          return ret;
        }
    }

  return OK;
}
