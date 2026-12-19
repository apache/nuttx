/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_autoleds.c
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

#include <nuttx/board.h>
#include <arch/board/board.h>

#include "gd32h7_gpio.h"
#include "gd32h779i-eval.h"

#ifdef CONFIG_ARCH_LEDS

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_autoled_initialize
 ****************************************************************************/

void board_autoled_initialize(void)
{
  gd32_gpio_config(GPIO_LED1);
#ifndef CONFIG_GD32H7_I2C2
  gd32_gpio_config(GPIO_LED2);
#endif
}

/****************************************************************************
 * Name: board_autoled_on
 ****************************************************************************/

void board_autoled_on(int led)
{
  switch (led)
    {
      case LED_STACKCREATED:
        gd32_gpio_write(GPIO_LED1, true);
        break;

#ifndef CONFIG_GD32H7_I2C2
      case LED_ASSERTION:
      case LED_PANIC:
        gd32_gpio_write(GPIO_LED2, true);
        break;
#endif

      default:
        break;
    }
}

/****************************************************************************
 * Name: board_autoled_off
 ****************************************************************************/

void board_autoled_off(int led)
{
  switch (led)
    {
#ifndef CONFIG_GD32H7_I2C2
      case LED_ASSERTION:
      case LED_PANIC:
        gd32_gpio_write(GPIO_LED2, false);
        break;
#endif

      default:
        break;
    }
}

#endif /* CONFIG_ARCH_LEDS */
