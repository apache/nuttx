/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_buttons.c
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
#include <errno.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/irq.h>
#include <arch/board/board.h>

#include "gd32h7_gpio.h"
#include "gd32h779i-eval.h"

#ifdef CONFIG_ARCH_BUTTONS

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const uint32_t g_buttons[NUM_BUTTONS] =
{
#ifndef CONFIG_GD32H7_SPI5
  GPIO_KEY_WAKEUP,
#endif
  GPIO_KEY_TAMPER,
#ifndef CONFIG_GD32H7_EXMC_SDRAM
  GPIO_KEY_USER
#endif
};

/* Level of each pin with the key pressed */

static const bool g_pressed[NUM_BUTTONS] =
{
#ifndef CONFIG_GD32H7_SPI5
  true,
#endif
  false,
#ifndef CONFIG_GD32H7_EXMC_SDRAM
  false
#endif
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_button_initialize
 *
 * Description:
 *   board_button_initialize() must be called to initialize button resources.
 *   After that, board_buttons() may be called to collect the current state
 *   of all buttons or board_button_irq() may be called to register button
 *   interrupt handlers.
 *
 ****************************************************************************/

uint32_t board_button_initialize(void)
{
  int i;

  for (i = 0; i < NUM_BUTTONS; i++)
    {
      gd32_gpio_config(g_buttons[i]);
    }

  return NUM_BUTTONS;
}

/****************************************************************************
 * Name: board_buttons
 *
 * Description:
 *   Return a bit set with one bit per pressed button (BUTTON_*_BIT).
 *
 ****************************************************************************/

uint32_t board_buttons(void)
{
  uint32_t ret = 0;
  int i;

  for (i = 0; i < NUM_BUTTONS; i++)
    {
      if (gd32_gpio_read(g_buttons[i]) == g_pressed[i])
        {
          ret |= (1 << i);
        }
    }

  return ret;
}

/****************************************************************************
 * Name: board_button_irq
 *
 * Description:
 *   Attach (irqhandler != NULL) or detach the handler of a button.  The
 *   handler is called on the press and on the release.
 *
 ****************************************************************************/

#ifdef CONFIG_ARCH_IRQBUTTONS
int board_button_irq(int id, xcpt_t irqhandler, void *arg)
{
  if (id < 0 || id >= NUM_BUTTONS)
    {
      return -EINVAL;
    }

  return gd32_gpio_setevent(g_buttons[id], true, true, false,
                            irqhandler, arg);
}
#endif

#endif /* CONFIG_ARCH_BUTTONS */
