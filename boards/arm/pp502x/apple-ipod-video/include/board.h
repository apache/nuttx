/****************************************************************************
 * boards/arm/pp502x/apple-ipod-video/include/board.h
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

#ifndef __BOARDS_ARM_PP502X_APPLE_IPOD_VIDEO_INCLUDE_BOARD_H
#define __BOARDS_ARM_PP502X_APPLE_IPOD_VIDEO_INCLUDE_BOARD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Clocking: a 24 MHz crystal, which the system timers and the UART use.
 * The core runs from the 80 MHz PLL when CONFIG_PP502X_PLL_BOOST is set.
 */

#define BOARD_XTAL_FREQUENCY    24000000

/* GPIO pins, for the functions of pp502x_gpio.h: the hold switch (low with
 * hold on), 5 V on the USB connector (high), and the enable, step line and
 * LED switch of the backlight.
 */

#define GPIO_HOLD               PP502X_GPIO_PIN(PP502X_GPIO_PORTA, 5)
#define GPIO_BL_ENABLE          PP502X_GPIO_PIN(PP502X_GPIO_PORTB, 3)
#define GPIO_BL_STEP            PP502X_GPIO_PIN(PP502X_GPIO_PORTD, 7)
#define GPIO_USB_VBUS           PP502X_GPIO_PIN(PP502X_GPIO_PORTL, 4)
#define GPIO_BL_LED             PP502X_GPIO_PIN(PP502X_GPIO_PORTL, 7)

/* Pins of a transfer from the serial opto port to the click wheel module:
 * the first is driven low and the second is given to the port while a word
 * is sent.
 */

#define GPIO_OPTO_LINE          PP502X_GPIO_PIN(PP502X_GPIO_PORTB, 4)
#define GPIO_OPTO_MODE          PP502X_GPIO_PIN(PP502X_GPIO_PORTB, 7)

#endif /* __BOARDS_ARM_PP502X_APPLE_IPOD_VIDEO_INCLUDE_BOARD_H */
