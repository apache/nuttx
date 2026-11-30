/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_gpio.c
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
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/ioexpander/gpio.h>

#include <arch/board/board.h>

#include "chip.h"
#include "stm32_gpio.h"
#include "portenta-h7.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct stm32gpio_dev_s
{
  struct gpio_dev_s gpio;
  uint8_t id;
};

struct stm32gpio_info_s
{
  uint32_t pin;
  const char *pinname;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gpout_read(struct gpio_dev_s *dev, bool *value);
static int gpout_write(struct gpio_dev_s *dev, bool value);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct gpio_operations_s gpout_ops =
{
  .go_read   = gpout_read,
  .go_write  = gpout_write,
  .go_attach = NULL,
  .go_enable = NULL,
};

/* This array maps the GPIO pins used as OUTPUT */

static const struct stm32gpio_info_s g_gpio_outputs[] =
{
  { .pin = GPIO_PMC_DOUT0,       .pinname = "dout0" },
  { .pin = GPIO_PMC_DOUT1,       .pinname = "dout1" },
  { .pin = GPIO_PMC_DOUT2,       .pinname = "dout2" },
  { .pin = GPIO_PMC_DOUT3,       .pinname = "dout3" },
  { .pin = GPIO_PMC_DOUT4,       .pinname = "dout4" },
  { .pin = GPIO_PMC_DOUT5,       .pinname = "dout5" },
  { .pin = GPIO_PMC_DOUT6,       .pinname = "dout6" },
  { .pin = GPIO_PMC_DOUT7,       .pinname = "dout7" },
  { .pin = GPIO_PMC_DOUT_LATCH,  .pinname = "dout_latch" },
  { .pin = GPIO_PMC_PDOUT_LATCH, .pinname = "pdout_latch" },
};

#define BOARD_NGPIO_OUT nitems(g_gpio_outputs)

static struct stm32gpio_dev_s g_gpout[BOARD_NGPIO_OUT];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int gpout_read(struct gpio_dev_s *dev, bool *value)
{
  struct stm32gpio_dev_s *stm32gpio =
    (struct stm32gpio_dev_s *)dev;

  DEBUGASSERT(stm32gpio != NULL && value != NULL);
  DEBUGASSERT(stm32gpio->id < BOARD_NGPIO_OUT);
  gpioinfo("Reading...\n");

  *value = stm32_gpioread(g_gpio_outputs[stm32gpio->id].pin);
  return OK;
}

static int gpout_write(struct gpio_dev_s *dev, bool value)
{
  struct stm32gpio_dev_s *stm32gpio =
    (struct stm32gpio_dev_s *)dev;

  DEBUGASSERT(stm32gpio != NULL);
  DEBUGASSERT(stm32gpio->id < BOARD_NGPIO_OUT);
  gpioinfo("Writing %d\n", (int)value);

  stm32_gpiowrite(g_gpio_outputs[stm32gpio->id].pin, value);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_gpio_initialize
 *
 * Description:
 *   Initialize GPIO drivers for the Machine Control digital outputs.
 *
 ****************************************************************************/

int stm32_gpio_initialize(void)
{
  int i;

  for (i = 0; i < BOARD_NGPIO_OUT; i++)
    {
      /* Setup and register the GPIO pin */

      g_gpout[i].gpio.gp_pintype = GPIO_OUTPUT_PIN;
      g_gpout[i].gpio.gp_ops     = &gpout_ops;
      g_gpout[i].id              = i;
      gpio_pin_register_byname(&g_gpout[i].gpio, g_gpio_outputs[i].pinname);

      /* Configure the pin that will be used as output */

      stm32_gpiowrite(g_gpio_outputs[i].pin, 0);
      stm32_configgpio(g_gpio_outputs[i].pin);
    }

  return OK;
}
