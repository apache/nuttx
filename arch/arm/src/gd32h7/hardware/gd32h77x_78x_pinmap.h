/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h77x_78x_pinmap.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_PINMAP_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_PINMAP_H

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Alternate function pin selections for the GD32H77x/78x.  The alternate
 * function numbers come from the pin data of the GigaDevice GD32 Embedded
 * Builder (AFIO/GD32H77x/GD32H779.xml).  The Embedded Builder has no pin
 * data for the GD32H789 yet: check the pins against the GD32H789 datasheet
 * before using them on that part.
 *
 * A signal that has more than one possible pin gets one definition per
 * pin, named after the pin.  The board.h file selects the one that matches
 * the board wiring, for example:
 *
 *   #define GPIO_USART0_TX GPIO_USART0_TX_PF4
 *
 * The pin sets are encoded as described in gd32h7_gpio.h.  Only the USART
 * and UART pins and the TIMER2 output channels are listed for now; the
 * pins of the other peripherals are added together with their drivers.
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
#define GPIO_USART0_TX_PB14       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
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
#define GPIO_USART0_RX_PB15       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
#define GPIO_USART0_RX_PF3        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_3)
#define GPIO_USART0_RX_PF5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)

#define GPIO_USART0_CTS_PA11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)
#define GPIO_USART0_CTS_PA13      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)

#define GPIO_USART0_RTS_PA12      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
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

#define GPIO_USART2_RX_PB11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_USART2_RX_PC11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)

#define GPIO_USART2_CTS_PB13      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_USART2_CTS_PD11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_11)

#define GPIO_USART2_RTS_PB14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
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
#define GPIO_UART3_TX_PA12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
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

#define GPIO_UART3_RX_PA1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_UART3_RX_PA11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)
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

#define GPIO_UART3_CTS_PB0        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_UART3_CTS_PB15       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
#define GPIO_UART3_CTS_PF5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)

#define GPIO_UART3_RTS_PA15       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_UART3_RTS_PB14       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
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
#define GPIO_TIMER2_CH3_PC11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_PINMAP_H */
