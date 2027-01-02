/****************************************************************************
 * boards/arm/um324xf/fc-um3241f-vct6/src/um324xf_boot.c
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

#include <debug.h>
#include <nuttx/board.h>
#include <arch/board/board.h>

#include "um324xf.h"
#include "fc_um3241f.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: um324xf_boardinitialize
 *
 * Description:
 *   All UM324xF boards must provide this entry point. Called early during
 *   startup after clocks and SRAM are configured.
 *
 ****************************************************************************/

void um324xf_boardinitialize(void)
{
  /* Keep PB7 (strapped to PB6 UART0_TX) as high-Z floating input */

  um324xf_configgpio(GPIO_PB7_STRAP);

#ifdef CONFIG_ARCH_LEDS
  board_autoled_initialize();
#endif
}

/****************************************************************************
 * Name: board_late_initialize
 *
 * Description:
 *   Perform board-level driver initialization immediately prior to starting
 *   the initial application task.
 *
 ****************************************************************************/

#ifdef CONFIG_BOARD_LATE_INITIALIZE
void board_late_initialize(void)
{
  (void)um324xf_bringup();
}
#endif
