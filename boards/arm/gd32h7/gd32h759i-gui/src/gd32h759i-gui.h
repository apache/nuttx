/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-gui/src/gd32h759i-gui.h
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

#ifndef __BOARDS_ARM_GD32H7_GD32H759I_GUI_SRC_GD32H759I_GUI_H
#define __BOARDS_ARM_GD32H7_GD32H759I_GUI_SRC_GD32H759I_GUI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include "gd32h7_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* LCD backlight: PB8, active high */

#define GPIO_LCD_BACKLIGHT  (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                             GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                             GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_B | \
                             GPIO_CFG_PIN_8)

/* GT911 touch controller on I2C0: INT on PA5, reset (active low) on PA7 */

#define GPIO_TOUCH_INT      (GPIO_CFG_MODE_INPUT | GPIO_CFG_PUPD_NONE | \
                             GPIO_CFG_EXTI | GPIO_CFG_PORT_A | \
                             GPIO_CFG_PIN_5)
#define GPIO_TOUCH_INT_LOW  (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                             GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                             GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_A | \
                             GPIO_CFG_PIN_5)
#define GPIO_TOUCH_RST      (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | \
                             GPIO_CFG_PUPD_NONE | GPIO_CFG_SPEED_12MHZ | \
                             GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_A | \
                             GPIO_CFG_PIN_7)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************
 * Name: gd32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization.
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=n && CONFIG_BOARDCTL=y :
 *     Called from the NSH library through board_app_initialize().
 *
 ****************************************************************************/

int gd32_bringup(void);

/****************************************************************************
 * Name: gd32_touchscreen_initialize
 *
 * Description:
 *   Reset the GT911 touch controller and register it as /dev/input0.
 *
 * Input Parameters:
 *   i2c - The I2C bus of the controller
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_INPUT_GT9XX
struct i2c_master_s;
int gd32_touchscreen_initialize(struct i2c_master_s *i2c);
#endif

/****************************************************************************
 * Name: gd32_sdio_setup
 *
 * Description:
 *   Initialize SDIO0 and register the TF card socket on it as /dev/mmcsd0.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_SDIO0) && defined(CONFIG_MMCSD_SDIO)
int gd32_sdio_setup(void);
#endif

/****************************************************************************
 * Name: gd32_ospi_setup
 *
 * Description:
 *   Register the GD25X512ME octal NOR flash on OSPI0 as /dev/ospiflash, and
 *   mount it on /flash if it holds a LittleFS file system.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_OSPI0) && defined(CONFIG_MTD_GD25X512ME)
int gd32_ospi_setup(void);
#endif

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_ARM_GD32H7_GD32H759I_GUI_SRC_GD32H759I_GUI_H */
