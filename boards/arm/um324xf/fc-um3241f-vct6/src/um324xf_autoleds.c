/****************************************************************************
 * boards/arm/um324xf/fc-um3241f-vct6/src/um324xf_autoleds.c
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
#include <nuttx/board.h>
#include <arch/board/board.h>

#include "um324xf_gpio.h"
#include "fc_um3241f.h"

#ifdef CONFIG_ARCH_LEDS

/****************************************************************************
 * Public Functions
 ****************************************************************************/

void board_autoled_initialize(void)
{
  um324xf_configgpio(GPIO_LED_BLUE);
  um324xf_configgpio(GPIO_LED_GREEN);
}

void board_autoled_on(int led)
{
  switch (led)
    {
      case LED_STACKCREATED:
        um324xf_gpiowrite(GPIO_LED_GREEN, false);
        break;

      case LED_INIRQ:
      case LED_SIGNAL:
      case LED_ASSERTION:
      case LED_PANIC:
        um324xf_gpiowrite(GPIO_LED_BLUE, false);
        break;

      default:
        break;
    }
}

void board_autoled_off(int led)
{
  switch (led)
    {
      case LED_INIRQ:
      case LED_SIGNAL:
      case LED_ASSERTION:
      case LED_PANIC:
        um324xf_gpiowrite(GPIO_LED_BLUE, true);
        break;

      default:
        break;
    }
}

#endif /* CONFIG_ARCH_LEDS */
