/****************************************************************************
 * boards/arm/common/stm32/src/stm32_uln2003.c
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
#include <stdio.h>

#include <nuttx/board.h>
#include <nuttx/motor/uln2003.h>
#include <arch/board/board.h>

#include "stm32.h"
#include "stm32_uln2003.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board.h file must define the four outputs connected to the ULN2003
 * inputs: GPIO_ULN2003_IN1, GPIO_ULN2003_IN2, GPIO_ULN2003_IN3 and
 * GPIO_ULN2003_IN4.
 */

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void uln2003_initialize(void);
static void uln2003_phases(uint8_t mask);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct uln2003_ops_s g_uln2003_ops =
{
  uln2003_initialize,    /* initialize */
  uln2003_phases         /* phases */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: uln2003_initialize
 *
 * Description:
 *   Initialize and configure the GPIOs.
 *
 ****************************************************************************/

static void uln2003_initialize(void)
{
  stm32_configgpio(GPIO_ULN2003_IN1);
  stm32_configgpio(GPIO_ULN2003_IN2);
  stm32_configgpio(GPIO_ULN2003_IN3);
  stm32_configgpio(GPIO_ULN2003_IN4);
}

/****************************************************************************
 * Name: uln2003_phases
 *
 * Description:
 *   Drive the four inputs of the ULN2003 (high = coil energized).
 *
 ****************************************************************************/

static void uln2003_phases(uint8_t mask)
{
  stm32_gpiowrite(GPIO_ULN2003_IN1, (mask & ULN2003_IN1) != 0);
  stm32_gpiowrite(GPIO_ULN2003_IN2, (mask & ULN2003_IN2) != 0);
  stm32_gpiowrite(GPIO_ULN2003_IN3, (mask & ULN2003_IN3) != 0);
  stm32_gpiowrite(GPIO_ULN2003_IN4, (mask & ULN2003_IN4) != 0);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_uln2003_initialize
 *
 * Description:
 *   Initialize the ULN2003 and register the stepper motor driver.
 *
 ****************************************************************************/

int board_uln2003_initialize(int devno)
{
  char devname[16];

  snprintf(devname, sizeof(devname), "/dev/stepper%d", devno);

  return uln2003_register(devname, &g_uln2003_ops);
}
