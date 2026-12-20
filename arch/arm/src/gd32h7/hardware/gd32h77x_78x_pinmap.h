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
 * The pin sets are encoded as described in gd32h7_gpio.h.  Only the USART,
 * UART, I2C, HPDF, I2S1, SAI1, SPI5, SDIO0, SDRAM, OSPIM port 0, TLI, DCI
 * and CAN pins and some TIMER0 and TIMER2 output channels are listed for
 * now; the pins of the other peripherals are added together with their
 * drivers.
 * The I2C pins are open drain with the internal pull-up.
 *
 * The Embedded Builder data lacks most of the port H pins and some others.
 * PH7 and PH8 of I2C2, and PE13, PD8 to PD10 and the port H pins of the
 * SDRAM, come from the I2C and the SDRAM examples of the GD32H77x/78x
 * firmware library.  PE14, PE15, PH2 and PH3 of the TLI come from its TLI
 * example, and PH14 of the DCI, PH13 and PH14 of CAN0 and PH2 and PH3 of
 * SAI1 from the OV2640, the CAN and the HPDF/SAI examples of the
 * GD32H779I-EVAL demo suites.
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

#define GPIO_I2C1_SDA_PB11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_I2C1_SDA_PF0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_OD | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_0)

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

/* TIMER0.  Only the pins of the boards supported so far are listed. */

#define GPIO_TIMER0_CH0_PH6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_6)

/* HPDF.  Only the pins of the boards supported so far are listed. */

#define GPIO_HPDF_CKOUT_PB0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)

#define GPIO_HPDF_DATAIN1_PB1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)

/* I2S1, the I2S mode of SPI1.  Only the pins of the boards supported so
 * far are listed.  MCK is only needed by a codec that wants a master
 * clock.
 */

#define GPIO_I2S1_CK_PD3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)

#define GPIO_I2S1_MCK_PC6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)

#define GPIO_I2S1_SD_PC3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)

#define GPIO_I2S1_WS_PB9          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)

/* SAI1, audio block 1.  Only the pins of the boards supported so far are
 * listed.  MCLK is only needed by a codec that wants a master clock.
 */

#define GPIO_SAI1_FS1_PG9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)

#define GPIO_SAI1_MCLK1_PH3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_3)

#define GPIO_SAI1_SCK1_PH2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_2)

#define GPIO_SAI1_SD1_PG10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)

/* SPI5.  The NSS pin is usually driven as a GPIO by the board. */

#define GPIO_SPI5_MISO_PA6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SPI5_MISO_PB4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SPI5_MISO_PG12       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)

#define GPIO_SPI5_MOSI_PA7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_SPI5_MOSI_PB5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SPI5_MOSI_PG14       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_14)

#define GPIO_SPI5_SCK_PA5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SPI5_SCK_PB3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SPI5_SCK_PC12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_SPI5_SCK_PG13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_13)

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

/* EXMC, SDRAM device 0 on a 32-bit bus.  The address lines A14 and A15 are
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
#define GPIO_EXMC_D11_PB15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_D12_PC0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_0)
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
#define GPIO_EXMC_D16_PH8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D17_PH9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)
#define GPIO_EXMC_D18_PH10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_D19_PH11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_D20_PH12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_D21_PH13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_13)
#define GPIO_EXMC_D22_PH14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_D23_PH15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_D24_PF6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)
#define GPIO_EXMC_D25_PF7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_D26_PF8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D27_PF9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)
#define GPIO_EXMC_D28_PG7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_D29_PG11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_D30_PG9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)
#define GPIO_EXMC_D31_PG10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)

#define GPIO_EXMC_NBL0_PE0        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_NBL1_PE1        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_1)
#define GPIO_EXMC_NBL2_PC11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_NBL3_PH4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_4)

#define GPIO_EXMC_SDCLK_PG8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_SDCKE0_PC3      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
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

/* OSPIM port 0.  The OSPIM routes OSPI0 or OSPI1 to the port.  CSN and
 * IO0..IO7 have a pull-up: the data lines float during the dummy cycles
 * and CSN while the controller is reset.
 */

#define GPIO_OSPIM_P0_SCK_PA3     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_OSPIM_P0_CSN_PB6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_OSPIM_P0_IO0_PD11    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_11)
#define GPIO_OSPIM_P0_IO1_PD12    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)
#define GPIO_OSPIM_P0_IO2_PB13    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_OSPIM_P0_IO3_PD13    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)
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

/* TLI: 24-bit RGB interface */

#define GPIO_TLI_PIXCLK_PE14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TLI_HSYNC_PE15       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_VSYNC_PA7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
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
#define GPIO_TLI_R2_PA1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_R3_PA15          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_R4_PA5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TLI_R5_PA9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TLI_R6_PC12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_R7_PG6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_G0_PB1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_G1_PB0           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TLI_G2_PA6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_G3_PG2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TLI_G4_PB10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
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
#define GPIO_TLI_B1_PC10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_B2_PD6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_B3_PA8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_B4_PD2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TLI_B5_PB5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TLI_B6_PB8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_B7_PB9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)

/* DCI, 8-bit bus.  Only the pins of the boards supported so far are listed.
 */

#define GPIO_DCI_PIXCLK_PE3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_DCI_VSYNC_PB7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_7)
#define GPIO_DCI_HSYNC_PA4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_DCI_D0_PC6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)
#define GPIO_DCI_D1_PA10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_DCI_D2_PC8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_8)
#define GPIO_DCI_D3_PC9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)
#define GPIO_DCI_D4_PH14          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)
#define GPIO_DCI_D5_PB6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_DCI_D6_PE5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)
#define GPIO_DCI_D7_PE6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)

/* CAN0.  PA13 and PA14 are also the SWD pins (SWDIO, SWCLK). */

#define GPIO_CAN0_RX_PA11         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)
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

#define GPIO_CAN0_TX_PA12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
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

#define GPIO_CAN1_TX_PB4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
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

/* ENET0 and ENET1, RMII.  The alternate functions are those of the ENET
 * demo of the GD32H77x/78x firmware library, except ENET1 RXD1 on PD5:
 * AF9 as in the MII mode of the demo and as RXD0 on PD4, not AF6 as in
 * the RMII mode of the demo.
 */

#define GPIO_ENET0_RMII_REF_CLK_PA1 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_ENET0_MDIO_PA2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_ENET0_RMII_CRS_DV_PA7 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_ENET0_RMII_TX_EN_PB11 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_ENET0_RMII_TXD0_PB12 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)
#define GPIO_ENET0_RMII_TXD1_PG12 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)
#define GPIO_ENET0_MDC_PC1        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_ENET0_RMII_RXD0_PC4  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_4)
#define GPIO_ENET0_RMII_RXD1_PC5  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_5)

#define GPIO_ENET1_RMII_RXD0_PD4  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_4)
#define GPIO_ENET1_RMII_RXD1_PD5  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_5)
#define GPIO_ENET1_RMII_CRS_DV_PD2 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_ENET1_RMII_REF_CLK_PC12 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_ENET1_MDIO_PC6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)
#define GPIO_ENET1_MDC_PG6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)
#define GPIO_ENET1_RMII_TX_EN_PC7 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)
#define GPIO_ENET1_RMII_TXD0_PG13 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_13)
#define GPIO_ENET1_RMII_TXD1_PG14 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_14)

/* CKOUT0, the clock output that can drive the 50 MHz RMII reference
 * clock of the PHYs.
 */

#define GPIO_CKOUT0_PA8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_PINMAP_H */
