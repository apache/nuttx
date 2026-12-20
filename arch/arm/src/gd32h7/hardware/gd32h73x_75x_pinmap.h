/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h73x_75x_pinmap.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H73X_75X_PINMAP_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H73X_75X_PINMAP_H

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Alternate function pin selections for the GD32H73x/75x.  The alternate
 * function numbers come from the pin data of the GigaDevice GD32 Embedded
 * Builder (AFIO/GD32H73x_75x/GD32H759.xml), which agree with the alternate
 * function tables of the GD32H759 datasheet.
 *
 * A signal that has more than one possible pin gets one definition per
 * pin, named after the pin.  The board.h file selects the one that matches
 * the board wiring, for example:
 *
 *   #define GPIO_USART0_TX GPIO_USART0_TX_PF4
 *
 * The pin sets are encoded as described in gd32h7_gpio.h.  Only the USART,
 * UART and I2C pins, the TIMER2 channels and some OSPIM port 0 pins are
 * listed for now; the pins of the other peripherals are added together
 * with their drivers.  The I2C pins are open drain with the internal
 * pull-up enabled.
 */

/* USART0 */

#define GPIO_USART0_TX_PA9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_USART0_TX_PB6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_USART0_TX_PF4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)

#define GPIO_USART0_RX_PA10       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_USART0_RX_PB7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_7)
#define GPIO_USART0_RX_PF5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)

#define GPIO_USART0_CTS_PA13      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)

#define GPIO_USART0_RTS_PA14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)

/* USART1 */

#define GPIO_USART1_TX_PA2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_USART1_TX_PD5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_5)

#define GPIO_USART1_RX_PA3        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_USART1_RX_PD6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)

#define GPIO_USART1_CTS_PA0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_USART1_CTS_PD3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)

#define GPIO_USART1_RTS_PA1       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_USART1_RTS_PD4       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_4)

/* USART2 */

#define GPIO_USART2_TX_PB10       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_USART2_TX_PC10       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_USART2_TX_PD8        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_8)

#define GPIO_USART2_RX_PB11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_USART2_RX_PC11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)
#define GPIO_USART2_RX_PD9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_9)

#define GPIO_USART2_CTS_PB13      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_USART2_CTS_PD11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_11)

#define GPIO_USART2_RTS_PD12      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)
#define GPIO_USART2_RTS_PF4       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)

/* UART3 */

#define GPIO_UART3_TX_PA0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_UART3_TX_PA14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)
#define GPIO_UART3_TX_PB9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_UART3_TX_PC10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_UART3_TX_PD1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_1)
#define GPIO_UART3_TX_PH13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_13)

#define GPIO_UART3_RX_PA1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_UART3_RX_PA13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)
#define GPIO_UART3_RX_PB8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_UART3_RX_PC11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)
#define GPIO_UART3_RX_PD0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_0)
#define GPIO_UART3_RX_PH14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)

#define GPIO_UART3_CTS_PB0        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_UART3_CTS_PF5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)

#define GPIO_UART3_RTS_PA15       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_UART3_RTS_PF4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)

/* UART4 */

#define GPIO_UART4_TX_PB6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_UART4_TX_PB13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_UART4_TX_PC12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)

#define GPIO_UART4_RX_PB5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_UART4_RX_PB12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)
#define GPIO_UART4_RX_PD2         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)

#define GPIO_UART4_CTS_PC9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)

#define GPIO_UART4_RTS_PC8        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_8)

/* USART5 */

#define GPIO_USART5_TX_PC6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)
#define GPIO_USART5_TX_PG14       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_14)

#define GPIO_USART5_RX_PC7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)
#define GPIO_USART5_RX_PG9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)

#define GPIO_USART5_CTS_PG13      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_13)
#define GPIO_USART5_CTS_PG15      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_15)

#define GPIO_USART5_RTS_PG8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)
#define GPIO_USART5_RTS_PG12      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)

/* UART6 */

#define GPIO_UART6_TX_PA15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_UART6_TX_PB4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_UART6_TX_PE8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)
#define GPIO_UART6_TX_PF7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)

#define GPIO_UART6_RX_PA8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)
#define GPIO_UART6_RX_PB3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_UART6_RX_PE7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)
#define GPIO_UART6_RX_PF6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)

#define GPIO_UART6_CTS_PE10       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)
#define GPIO_UART6_CTS_PF9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)

#define GPIO_UART6_RTS_PE9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)
#define GPIO_UART6_RTS_PF8        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)

/* UART7 */

#define GPIO_UART7_TX_PE1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_1)
#define GPIO_UART7_TX_PJ8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_8)

#define GPIO_UART7_RX_PE0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_0)
#define GPIO_UART7_RX_PJ9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_9)

#define GPIO_UART7_CTS_PD14       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_14)

#define GPIO_UART7_RTS_PD15       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_15)

/* I2C0 */

#define GPIO_I2C0_SCL_PB6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_I2C0_SCL_PB8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)

#define GPIO_I2C0_SDA_PB7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_7)
#define GPIO_I2C0_SDA_PB9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)

/* I2C1 */

#define GPIO_I2C1_SCL_PB10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_I2C1_SCL_PF1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_1)
#define GPIO_I2C1_SCL_PH4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_4)

#define GPIO_I2C1_SDA_PB11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_I2C1_SDA_PF0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_0)
#define GPIO_I2C1_SDA_PH5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_5)

/* I2C2 */

#define GPIO_I2C2_SCL_PA8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)
#define GPIO_I2C2_SCL_PH7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_7)

#define GPIO_I2C2_SDA_PC9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)
#define GPIO_I2C2_SDA_PH8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)

/* I2C3 */

#define GPIO_I2C3_SCL_PB6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_I2C3_SCL_PB8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_I2C3_SCL_PD12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)
#define GPIO_I2C3_SCL_PF14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_14)
#define GPIO_I2C3_SCL_PH11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)

#define GPIO_I2C3_SDA_PB7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_7)
#define GPIO_I2C3_SDA_PB9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_I2C3_SDA_PD13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)
#define GPIO_I2C3_SDA_PF15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_15)
#define GPIO_I2C3_SDA_PH12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)

/* CAN0.  PA13 and PA14 are also the SWD pins (SWDIO, SWCLK). */

#define GPIO_CAN0_RX_PA13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)
#define GPIO_CAN0_RX_PB8          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_CAN0_RX_PD0          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_0)
#define GPIO_CAN0_RX_PH14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)

#define GPIO_CAN0_TX_PA14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)
#define GPIO_CAN0_TX_PB9          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_CAN0_TX_PD1          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_1)
#define GPIO_CAN0_TX_PH13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_13)

/* CAN1 */

#define GPIO_CAN1_RX_PB5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_CAN1_RX_PB12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)

#define GPIO_CAN1_TX_PB6          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_CAN1_TX_PB13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)

/* CAN2 */

#define GPIO_CAN2_RX_PD12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)
#define GPIO_CAN2_RX_PF6          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)
#define GPIO_CAN2_RX_PG10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)

#define GPIO_CAN2_TX_PD13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)
#define GPIO_CAN2_TX_PF7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)
#define GPIO_CAN2_TX_PG9          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)

/* SPI3.  The NSS pin is usually driven as a GPIO by the board. */

#define GPIO_SPI3_MISO_PE13       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_SPI3_MOSI_PE14       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_SPI3_NSS_PE11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_11)
#define GPIO_SPI3_SCK_PE12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)

/* SDIO0.  4-bit bus only (D4-D7 not listed).  The driver adds the pull-up
 * of CMD and D0-D3 when CONFIG_GD32H7_SDIO0_PULLUP is set.
 */

#define GPIO_SDIO0_CK_PC12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_SDIO0_CMD_PD2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SDIO0_D0_PB13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_SDIO0_D0_PC8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_8)
#define GPIO_SDIO0_D1_PC9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)
#define GPIO_SDIO0_D2_PC10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_SDIO0_D3_PC11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)

/* SDIO1.  4-bit bus only (D4-D7 not listed).  The driver adds the pull-up
 * of CMD and D0-D3 when CONFIG_GD32H7_SDIO1_PULLUP is set.
 */

#define GPIO_SDIO1_CK_PC1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_SDIO1_CK_PD6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SDIO1_CMD_PA0        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_SDIO1_CMD_PD7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)
#define GPIO_SDIO1_D0_PF4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SDIO1_D0_PG9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)
#define GPIO_SDIO1_D1_PF5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SDIO1_D1_PG10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)
#define GPIO_SDIO1_D2_PB3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SDIO1_D2_PG11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)
#define GPIO_SDIO1_D3_PB4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SDIO1_D3_PG12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)

/* I2S0, I2S1, I2S2 and I2S5 are the I2S mode of SPI0, SPI1, SPI2 and
 * SPI5.  CK, WS and SD are needed; MCK only for a codec that wants a master
 * clock.
 */

/* I2S0 */

#define GPIO_I2S0_CK_PA5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_I2S0_CK_PB3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_I2S0_CK_PG11         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)

#define GPIO_I2S0_MCK_PC4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_4)

#define GPIO_I2S0_SD_PA7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_I2S0_SD_PB5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_I2S0_SD_PD7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)

#define GPIO_I2S0_WS_PA4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_I2S0_WS_PA15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_I2S0_WS_PG10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)

/* I2S1 */

#define GPIO_I2S1_CK_PA9          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_I2S1_CK_PA14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)
#define GPIO_I2S1_CK_PB10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_I2S1_CK_PB13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_I2S1_CK_PD3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)

#define GPIO_I2S1_MCK_PC6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)

#define GPIO_I2S1_SD_PC1          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_I2S1_SD_PC3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
#define GPIO_I2S1_SD_PG3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_3)

#define GPIO_I2S1_WS_PA13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)
#define GPIO_I2S1_WS_PB4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_I2S1_WS_PB9          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_I2S1_WS_PB12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)

/* I2S2 */

#define GPIO_I2S2_CK_PB3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_I2S2_CK_PC10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)

#define GPIO_I2S2_MCK_PC7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)

#define GPIO_I2S2_SD_PB2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)
#define GPIO_I2S2_SD_PB5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_I2S2_SD_PC12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_I2S2_SD_PD6          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)

#define GPIO_I2S2_WS_PA4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_I2S2_WS_PA15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)

/* I2S5 */

#define GPIO_I2S5_CK_PA5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_I2S5_CK_PB3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_I2S5_CK_PC12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_I2S5_CK_PG13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_13)

#define GPIO_I2S5_MCK_PA3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)

#define GPIO_I2S5_SD_PA7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_I2S5_SD_PB5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_I2S5_SD_PG14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_14)

#define GPIO_I2S5_WS_PA0          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_I2S5_WS_PA4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_I2S5_WS_PA15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_I2S5_WS_PG8          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)

/* DAC0.  The outputs have fixed pins, used in analog mode. */

#define GPIO_DAC0_OUT0            (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_DAC0_OUT1            (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)

/* CMP0 and CMP1.  The inputs have fixed pins, used in analog mode. */

#define GPIO_CMP0_IP0             (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_CMP0_IP1             (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)
#define GPIO_CMP0_IM6             (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_CMP0_IM7             (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_4)
#define GPIO_CMP1_IP0             (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)
#define GPIO_CMP1_IP1             (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_11)
#define GPIO_CMP1_IM6             (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)
#define GPIO_CMP1_IM7             (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)

/* TIMER2 */

#define GPIO_TIMER2_CH0_PA6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER2_CH0_PB4       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER2_CH0_PC6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)

#define GPIO_TIMER2_CH1_PA7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER2_CH1_PB5       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER2_CH1_PC7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)

#define GPIO_TIMER2_CH2_PB0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER2_CH2_PC8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_8)

#define GPIO_TIMER2_CH3_PB1       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER2_CH3_PC9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)

/* OSPIM port 0.  The OSPIM routes OSPI0 or OSPI1 to the port.  CSN and
 * IO0..IO7 have a pull-up: the data lines float during the dummy cycles
 * and CSN while the controller is reset.
 */

#define GPIO_OSPIM_P0_SCK_PF10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_10)
#define GPIO_OSPIM_P0_SCK_PB2     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)
#define GPIO_OSPIM_P0_CSN_PB10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_OSPIM_P0_CSN_PG6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)
#define GPIO_OSPIM_P0_IO0_PF8     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)
#define GPIO_OSPIM_P0_IO1_PF9     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)
#define GPIO_OSPIM_P0_IO2_PF7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)
#define GPIO_OSPIM_P0_IO3_PF6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)
#define GPIO_OSPIM_P0_IO4_PD4     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_4)
#define GPIO_OSPIM_P0_IO5_PD5     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_5)
#define GPIO_OSPIM_P0_IO6_PD6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_OSPIM_P0_IO7_PD7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)

/* EXMC, SDRAM device 0 on a 16-bit bus.  The address lines A14 and A15 are
 * the bank address BA0 and BA1.
 */

#define GPIO_EXMC_A0_PF0          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_A1_PF1          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_1)
#define GPIO_EXMC_A2_PF2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_A3_PF3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_A4_PF4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_A5_PF5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_A6_PF12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_A7_PF13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_13)
#define GPIO_EXMC_A8_PF14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_A9_PF15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_A10_PG0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_A11_PG1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_1)
#define GPIO_EXMC_A12_PG2         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_BA0_PG4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_BA1_PG5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_5)

#define GPIO_EXMC_D0_PD14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_D1_PD15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_D2_PD0          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_D3_PD1          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_1)
#define GPIO_EXMC_D4_PE7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_D5_PE8          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D6_PE9          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)
#define GPIO_EXMC_D7_PE10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_D8_PE11         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_D9_PE12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_D10_PE13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_EXMC_D11_PE14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_D12_PE15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_D13_PD8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D14_PD9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_9)
#define GPIO_EXMC_D15_PD10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_10)

#define GPIO_EXMC_NBL0_PE0        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_NBL1_PE1        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_1)

#define GPIO_EXMC_SDCLK_PG8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_SDCKE0_PC5      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_SDNE0_PC2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_SDNRAS_PF11     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_SDNCAS_PG15     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_SDNWE_PH5       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_5)

/* TLI.  The alternate function is 14 but on PA10 */

#define GPIO_TLI_PIXCLK_PG7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TLI_HSYNC_PC6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_VSYNC_PA4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TLI_DE_PF10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_10)

#define GPIO_TLI_R0_PH2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TLI_R1_PH3           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TLI_R2_PH8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_R3_PH9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TLI_R4_PH10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_R5_PH11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TLI_R6_PH12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_R7_PG6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)

#define GPIO_TLI_G0_PE5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TLI_G1_PE6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_G2_PH13          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TLI_G3_PH14          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TLI_G4_PH15          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_G5_PC1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_G6_PC7           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TLI_G7_PD3           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)

#define GPIO_TLI_B0_PE4           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TLI_B1_PG12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_B2_PG10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_B3_PG11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TLI_B4_PA10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_B5_PA3           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TLI_B6_PA15          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_B7_PB9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H73X_75X_PINMAP_H */
