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
 * function numbers come from the alternate function tables of the GD32H779
 * and GD32H789 datasheets (Rev0.93), which are the same for both parts.
 * The pin data of the GigaDevice GD32 Embedded Builder
 * (AFIO/GD32H77x/GD32H779.xml) agrees where it has the pin, but lacks most
 * of the port H pins and some others.
 *
 * A signal that has more than one possible pin gets one definition per
 * pin, named after the pin.  The board.h file selects the one that matches
 * the board wiring, for example:
 *
 *   #define GPIO_USART0_TX GPIO_USART0_TX_PF4
 *
 * The pin sets are encoded as described in gd32h7_gpio.h.  The signals
 * that the drivers use are listed on every pin that has them: USART/UART
 * (TX, RX, CTS, RTS), I2C, SPI, I2S, SAI, SDIO (4-bit), CAN, the channels
 * CH0..CH3, the complementary channels MCH0..MCH3 and the break inputs
 * BRKIN0..BRKIN2 of the timers, OSPIM, the SDRAM of the EXMC, TLI, DCI
 * (8-bit), HPDF, ENET (RMII), CKOUT, RSPDIF, the MDIO slave, EDOUT, the CTC
 * synchronization input, EDIM and RDCM.  The EDIM pins carry the pin group
 * of the datasheet (GROUP0 or GROUP1) in their name.  The I2C pins are open
 * drain with the internal pull-up.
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
#define GPIO_USART1_TX_PH8        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)

#define GPIO_USART1_RX_PA3        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_USART1_RX_PD6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_USART1_RX_PH9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)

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
#define GPIO_USART2_TX_PH2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_2)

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
#define GPIO_USART2_RX_PH4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_4)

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
#define GPIO_UART3_TX_PH13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_13)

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
#define GPIO_UART3_RX_PH14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)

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

/* TIMER0 */

#define GPIO_TIMER0_CH0_PA8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER0_CH0_PE9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER0_CH0_PH6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER0_CH0_PK1       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_1)

#define GPIO_TIMER0_CH1_PA9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER0_CH1_PE11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TIMER0_CH1_PH8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER0_CH1_PJ11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_11)

#define GPIO_TIMER0_CH2_PA10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER0_CH2_PE13      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TIMER0_CH2_PG0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER0_CH2_PH10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER0_CH2_PJ9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_9)

#define GPIO_TIMER0_CH3_PA11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TIMER0_CH3_PC7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER0_CH3_PC10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER0_CH3_PE14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)

#define GPIO_TIMER0_MCH0_PA7      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER0_MCH0_PB13     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TIMER0_MCH0_PE8      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER0_MCH0_PE14     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TIMER0_MCH0_PH6      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER0_MCH0_PH7      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER0_MCH0_PK0      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_0)

#define GPIO_TIMER0_MCH1_PB0      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER0_MCH1_PB6      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER0_MCH1_PB14     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TIMER0_MCH1_PE10     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER0_MCH1_PF4      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER0_MCH1_PH9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER0_MCH1_PJ10     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_10)

#define GPIO_TIMER0_MCH2_PB1      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER0_MCH2_PB7      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER0_MCH2_PB15     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TIMER0_MCH2_PE12     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TIMER0_MCH2_PF5      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER0_MCH2_PG1      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER0_MCH2_PH11     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TIMER0_MCH2_PJ8      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_8)

#define GPIO_TIMER0_MCH3_PC9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)

#define GPIO_TIMER0_BRKIN0_PA6    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER0_BRKIN0_PB12   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TIMER0_BRKIN0_PE13   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TIMER0_BRKIN0_PE15   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TIMER0_BRKIN0_PH12   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TIMER0_BRKIN0_PK2    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_2)

#define GPIO_TIMER0_BRKIN1_PA13   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TIMER0_BRKIN1_PC6    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER0_BRKIN1_PE4    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER0_BRKIN1_PG2    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_2)

#define GPIO_TIMER0_BRKIN2_PA12   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TIMER0_BRKIN2_PA14   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TIMER0_BRKIN2_PE6    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER0_BRKIN2_PG4    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_4)

/* HPDF: clock output and data inputs */

#define GPIO_HPDF_CKOUT_PB0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_HPDF_CKOUT_PC2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_2)
#define GPIO_HPDF_CKOUT_PD3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)
#define GPIO_HPDF_CKOUT_PD10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_10)
#define GPIO_HPDF_CKOUT_PE9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)

#define GPIO_HPDF_DATAIN0_PC1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_HPDF_DATAIN0_PG6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)

#define GPIO_HPDF_DATAIN1_PB1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_HPDF_DATAIN1_PB12    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)
#define GPIO_HPDF_DATAIN1_PC3     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
#define GPIO_HPDF_DATAIN1_PD6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)

#define GPIO_HPDF_DATAIN2_PB14    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
#define GPIO_HPDF_DATAIN2_PC5     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_5)
#define GPIO_HPDF_DATAIN2_PE7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)
#define GPIO_HPDF_DATAIN2_PF4     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)

#define GPIO_HPDF_DATAIN3_PC7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)
#define GPIO_HPDF_DATAIN3_PD9     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_9)
#define GPIO_HPDF_DATAIN3_PE4     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)

#define GPIO_HPDF_DATAIN4_PC0     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_0)
#define GPIO_HPDF_DATAIN4_PD7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)
#define GPIO_HPDF_DATAIN4_PE10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)

#define GPIO_HPDF_DATAIN5_PB6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_HPDF_DATAIN5_PC11    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)
#define GPIO_HPDF_DATAIN5_PE12    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)

#define GPIO_HPDF_DATAIN6_PD1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_1)
#define GPIO_HPDF_DATAIN6_PF13    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_13)

#define GPIO_HPDF_DATAIN7_PB9     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_HPDF_DATAIN7_PB10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)

/* I2S0, the I2S mode of SPI0. */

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
#define GPIO_I2S0_WS_PF2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_2)
#define GPIO_I2S0_WS_PG10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)
#define GPIO_I2S0_WS_PG15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_15)

/* I2S1, the I2S mode of SPI1.  Only the pins of the boards supported so
 * far are listed.  MCK is only needed by a codec that wants a master
 * clock.
 */

#define GPIO_I2S1_CK_PA9          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_I2S1_CK_PA12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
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
#define GPIO_I2S1_CK_PC3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
#define GPIO_I2S1_CK_PD3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)
#define GPIO_I2S1_CK_PG4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_4)

#define GPIO_I2S1_MCK_PB11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_I2S1_MCK_PC6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)

#define GPIO_I2S1_SD_PB15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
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

#define GPIO_I2S1_WS_PA11         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)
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
#define GPIO_I2S1_WS_PG5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_5)

/* I2S2, the I2S mode of SPI2. */

#define GPIO_I2S2_CK_PB3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_I2S2_CK_PC10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)

#define GPIO_I2S2_MCK_PB6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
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

/* I2S5, the I2S mode of SPI5. */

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

/* SAI0, audio blocks 0 and 1 */

#define GPIO_SAI0_FS0_PD11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_11)
#define GPIO_SAI0_FS0_PE4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)

#define GPIO_SAI0_MCLK0_PE2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SAI0_MCLK0_PG7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_7)

#define GPIO_SAI0_SCK0_PE5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)

#define GPIO_SAI0_SD0_PB2         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SAI0_SD0_PC1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_SAI0_SD0_PD6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SAI0_SD0_PE6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)

#define GPIO_SAI0_FS1_PF9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)

#define GPIO_SAI0_MCLK1_PF7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)

#define GPIO_SAI0_SCK1_PF8        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)

#define GPIO_SAI0_SD1_PE3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SAI0_SD1_PF6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)

/* SAI1, audio blocks 0 and 1.  MCLK is only needed by a codec that wants a
 * master clock.
 */

#define GPIO_SAI1_FS0_PD12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)

#define GPIO_SAI1_MCLK0_PE0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_0)

#define GPIO_SAI1_SCK0_PD13       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)

#define GPIO_SAI1_SD0_PD11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_11)
#define GPIO_SAI1_SD0_PD14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_14)
#define GPIO_SAI1_SD0_PF0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_0)

#define GPIO_SAI1_FS1_PA12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
#define GPIO_SAI1_FS1_PA14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)
#define GPIO_SAI1_FS1_PC0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_0)
#define GPIO_SAI1_FS1_PE13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_SAI1_FS1_PG9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)

#define GPIO_SAI1_MCLK1_PA1       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_SAI1_MCLK1_PE6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SAI1_MCLK1_PE14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_SAI1_MCLK1_PH3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_3)

#define GPIO_SAI1_SCK1_PA2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SAI1_SCK1_PE12       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)
#define GPIO_SAI1_SCK1_PH2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_2)

#define GPIO_SAI1_SD1_PA0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_SAI1_SD1_PE11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_11)
#define GPIO_SAI1_SD1_PF11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_11)
#define GPIO_SAI1_SD1_PG10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)

/* SAI2, audio blocks 0 and 1 */

#define GPIO_SAI2_FS0_PE4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)

#define GPIO_SAI2_MCLK0_PE2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_2)

#define GPIO_SAI2_SCK0_PD15       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_15)
#define GPIO_SAI2_SCK0_PE5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SAI2_SCK0_PF1        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_1)

#define GPIO_SAI2_SD0_PB2         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SAI2_SD0_PC1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_SAI2_SD0_PD6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SAI2_SD0_PE6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)

#define GPIO_SAI2_FS1_PF9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)

#define GPIO_SAI2_MCLK1_PF7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)

#define GPIO_SAI2_SCK1_PF8        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)

#define GPIO_SAI2_SD1_PE3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SAI2_SD1_PF6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)

/* SAI3, audio blocks 0 and 1 */

#define GPIO_SAI3_FS0_PD3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SAI3_FS0_PE4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)

#define GPIO_SAI3_MCLK0_PD4       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SAI3_MCLK0_PE2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_2)

#define GPIO_SAI3_SCK0_PD5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SAI3_SCK0_PE5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)

#define GPIO_SAI3_SD0_PB2         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SAI3_SD0_PC1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_SAI3_SD0_PD6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SAI3_SD0_PE6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SAI3_SD0_PF10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_10)

#define GPIO_SAI3_FS1_PF9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)

#define GPIO_SAI3_MCLK1_PF7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)

#define GPIO_SAI3_SCK1_PF8        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)

#define GPIO_SAI3_SD1_PD7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)
#define GPIO_SAI3_SD1_PE3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SAI3_SD1_PF6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SAI3_SD1_PF12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_12)

/* SPI0.  The NSS pin is usually driven as a GPIO by the board. */

#define GPIO_SPI0_MISO_PA6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SPI0_MISO_PB4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SPI0_MISO_PG9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)

#define GPIO_SPI0_MOSI_PA7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_SPI0_MOSI_PB5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SPI0_MOSI_PD7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)

#define GPIO_SPI0_NSS_PA4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SPI0_NSS_PA15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_SPI0_NSS_PF2         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SPI0_NSS_PG10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)
#define GPIO_SPI0_NSS_PG15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_15)

#define GPIO_SPI0_SCK_PA5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SPI0_SCK_PB3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SPI0_SCK_PG11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)

/* SPI1.  The NSS pin is usually driven as a GPIO by the board. */

#define GPIO_SPI1_MISO_PB14       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
#define GPIO_SPI1_MISO_PC2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SPI1_MISO_PG2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_2)

#define GPIO_SPI1_MOSI_PB15       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
#define GPIO_SPI1_MOSI_PC1        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_SPI1_MOSI_PC3        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SPI1_MOSI_PG3        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_3)

#define GPIO_SPI1_NSS_PA11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)
#define GPIO_SPI1_NSS_PA13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)
#define GPIO_SPI1_NSS_PB4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SPI1_NSS_PB9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_SPI1_NSS_PB12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)
#define GPIO_SPI1_NSS_PG5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_5)

#define GPIO_SPI1_SCK_PA9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_SPI1_SCK_PA12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
#define GPIO_SPI1_SCK_PA14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)
#define GPIO_SPI1_SCK_PB10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_SPI1_SCK_PB13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_SPI1_SCK_PC3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SPI1_SCK_PD3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SPI1_SCK_PG4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_4)

/* SPI2.  The NSS pin is usually driven as a GPIO by the board. */

#define GPIO_SPI2_MISO_PB4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SPI2_MISO_PC11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)

#define GPIO_SPI2_MOSI_PB2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SPI2_MOSI_PB5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SPI2_MOSI_PC12       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_SPI2_MOSI_PD6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)

#define GPIO_SPI2_NSS_PA4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SPI2_NSS_PA15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)

#define GPIO_SPI2_SCK_PB3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SPI2_SCK_PC10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)

/* SPI3.  The NSS pin is usually driven as a GPIO by the board. */

#define GPIO_SPI3_MISO_PE5        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SPI3_MISO_PE13       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_SPI3_MISO_PF0        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_0)

#define GPIO_SPI3_MOSI_PE6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SPI3_MOSI_PE14       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_SPI3_MOSI_PF1        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_1)

#define GPIO_SPI3_NSS_PE4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SPI3_NSS_PE11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_11)

#define GPIO_SPI3_SCK_PE2         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_2)
#define GPIO_SPI3_SCK_PE3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SPI3_SCK_PE12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)

/* SPI4.  The NSS pin is usually driven as a GPIO by the board. */

#define GPIO_SPI4_MISO_PE3        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_SPI4_MISO_PF8        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)
#define GPIO_SPI4_MISO_PH7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_7)
#define GPIO_SPI4_MISO_PJ11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_11)

#define GPIO_SPI4_MOSI_PE7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)
#define GPIO_SPI4_MOSI_PF9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)
#define GPIO_SPI4_MOSI_PF11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_11)
#define GPIO_SPI4_MOSI_PJ10       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_10)

#define GPIO_SPI4_NSS_PE0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_0)
#define GPIO_SPI4_NSS_PF6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SPI4_NSS_PH5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_5)
#define GPIO_SPI4_NSS_PK1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_1)

#define GPIO_SPI4_SCK_PE1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_1)
#define GPIO_SPI4_SCK_PF7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)
#define GPIO_SPI4_SCK_PH6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_6)
#define GPIO_SPI4_SCK_PK0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_0)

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

#define GPIO_SPI5_NSS_PA0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_SPI5_NSS_PA4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SPI5_NSS_PA15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_SPI5_NSS_PG8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)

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

/* TIMER1 */

#define GPIO_TIMER1_CH0_PA0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER1_CH0_PA5       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER1_CH0_PA15      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TIMER1_CH0_PE7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER1_CH0_PE12      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)

#define GPIO_TIMER1_CH1_PA1       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER1_CH1_PB3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TIMER1_CH1_PE8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)

#define GPIO_TIMER1_CH2_PA2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TIMER1_CH2_PB10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER1_CH2_PE9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)

#define GPIO_TIMER1_CH3_PA3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TIMER1_CH3_PB11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TIMER1_CH3_PE10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)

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
#define GPIO_TIMER2_CH0_PE13      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)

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
#define GPIO_TIMER2_CH1_PE14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)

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

/* TIMER3 */

#define GPIO_TIMER3_CH0_PB6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER3_CH0_PD12      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)

#define GPIO_TIMER3_CH1_PB7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER3_CH1_PD13      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)

#define GPIO_TIMER3_CH2_PB8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER3_CH2_PD14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_14)

#define GPIO_TIMER3_CH3_PB9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER3_CH3_PD15      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_15)

/* TIMER4 */

#define GPIO_TIMER4_CH0_PA0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER4_CH0_PD1       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER4_CH0_PE7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER4_CH0_PH10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_10)

#define GPIO_TIMER4_CH1_PA1       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER4_CH1_PD2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TIMER4_CH1_PE8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER4_CH1_PH11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)

#define GPIO_TIMER4_CH2_PA2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TIMER4_CH2_PD3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TIMER4_CH2_PE9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER4_CH2_PH12      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)

#define GPIO_TIMER4_CH3_PA3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TIMER4_CH3_PD7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER4_CH3_PE10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)

/* TIMER7 */

#define GPIO_TIMER7_CH0_PC6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER7_CH0_PJ8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_8)

#define GPIO_TIMER7_CH1_PC7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER7_CH1_PJ10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_10)

#define GPIO_TIMER7_CH2_PC8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER7_CH2_PD0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER7_CH2_PK0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_0)

#define GPIO_TIMER7_CH3_PC9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER7_CH3_PD5       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_5)

#define GPIO_TIMER7_MCH0_PA5      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER7_MCH0_PA7      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER7_MCH0_PC10     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER7_MCH0_PE12     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TIMER7_MCH0_PE14     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TIMER7_MCH0_PH13     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TIMER7_MCH0_PJ9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_9)

#define GPIO_TIMER7_MCH1_PB0      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER7_MCH1_PB10     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER7_MCH1_PB14     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TIMER7_MCH1_PF4      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER7_MCH1_PH14     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TIMER7_MCH1_PJ11     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_11)

#define GPIO_TIMER7_MCH2_PB1      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER7_MCH2_PB11     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TIMER7_MCH2_PB15     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TIMER7_MCH2_PF5      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER7_MCH2_PH15     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TIMER7_MCH2_PK1      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_1)

#define GPIO_TIMER7_MCH3_PD4      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER7_MCH3_PD11     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_11)

#define GPIO_TIMER7_BRKIN0_PA6    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER7_BRKIN0_PE13   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TIMER7_BRKIN0_PG2    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TIMER7_BRKIN0_PK2    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_2)

#define GPIO_TIMER7_BRKIN1_PA13   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TIMER7_BRKIN1_PG4    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER7_BRKIN1_PG9    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)

#define GPIO_TIMER7_BRKIN2_PA8    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER7_BRKIN2_PG3    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_3)

/* TIMER14 */

#define GPIO_TIMER14_CH0_PA2      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TIMER14_CH0_PC12     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TIMER14_CH0_PD13     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TIMER14_CH0_PE5      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER14_CH0_PE9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)

#define GPIO_TIMER14_CH1_PA3      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TIMER14_CH1_PE6      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER14_CH1_PE10     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)

#define GPIO_TIMER14_MCH0_PA1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER14_MCH0_PD12    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TIMER14_MCH0_PE4     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER14_MCH0_PE8     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)

#define GPIO_TIMER14_BRKIN0_PA0   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER14_BRKIN0_PD2   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TIMER14_BRKIN0_PE3   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TIMER14_BRKIN0_PE7   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)

/* TIMER15 */

#define GPIO_TIMER15_CH0_PB8      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER15_CH0_PD9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER15_CH0_PF6      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)

#define GPIO_TIMER15_MCH0_PB6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER15_MCH0_PD0     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER15_MCH0_PF8     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)

#define GPIO_TIMER15_BRKIN0_PB4   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER15_BRKIN0_PD8   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER15_BRKIN0_PF10  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_10)

/* TIMER16 */

#define GPIO_TIMER16_CH0_PB9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER16_CH0_PD10     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER16_CH0_PF7      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)

#define GPIO_TIMER16_MCH0_PB7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER16_MCH0_PD1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER16_MCH0_PF9     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)

#define GPIO_TIMER16_BRKIN0_PB5   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER16_BRKIN0_PG6   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)

/* TIMER22 */

#define GPIO_TIMER22_CH0_PF0      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER22_CH0_PF6      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER22_CH0_PG12     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)

#define GPIO_TIMER22_CH1_PF1      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER22_CH1_PF7      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER22_CH1_PG13     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_13)

#define GPIO_TIMER22_CH2_PF2      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TIMER22_CH2_PF8      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER22_CH2_PG14     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_14)

#define GPIO_TIMER22_CH3_PA8      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER22_CH3_PF3      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TIMER22_CH3_PF9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)

/* TIMER23 */

#define GPIO_TIMER23_CH0_PE2      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TIMER23_CH0_PF11     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_11)

#define GPIO_TIMER23_CH1_PE3      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TIMER23_CH1_PF12     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_12)

#define GPIO_TIMER23_CH2_PA9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER23_CH2_PF13     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_13)

#define GPIO_TIMER23_CH3_PA10     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER23_CH3_PF14     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_14)

/* TIMER30 */

#define GPIO_TIMER30_CH0_PG5      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_5)

#define GPIO_TIMER30_CH1_PG6      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)

#define GPIO_TIMER30_CH2_PG7      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_7)

#define GPIO_TIMER30_CH3_PG8      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)

/* TIMER31 */

#define GPIO_TIMER31_CH0_PG0      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_0)

#define GPIO_TIMER31_CH1_PG1      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_1)

#define GPIO_TIMER31_CH2_PF14     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TIMER31_CH2_PG2      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_2)

#define GPIO_TIMER31_CH3_PF15     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TIMER31_CH3_PG3      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_3)

/* TIMER40 */

#define GPIO_TIMER40_CH0_PB9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER40_CH0_PC0      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER40_CH0_PD9      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TIMER40_CH0_PH2      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_2)

#define GPIO_TIMER40_CH1_PD11     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_11)

#define GPIO_TIMER40_MCH0_PB8     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER40_MCH0_PC1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER40_MCH0_PD10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TIMER40_MCH0_PH3     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_3)

#define GPIO_TIMER40_BRKIN0_PE5   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER40_BRKIN0_PH4   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_4)

/* TIMER41 */

#define GPIO_TIMER41_CH0_PC4      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER41_CH0_PD0      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER41_CH0_PF0      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TIMER41_CH0_PH5      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_5)

#define GPIO_TIMER41_CH1_PD12     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)

#define GPIO_TIMER41_MCH0_PC5     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER41_MCH0_PD1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER41_MCH0_PF1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TIMER41_MCH0_PH6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_6)

#define GPIO_TIMER41_BRKIN0_PH7   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_7)

/* TIMER42 */

#define GPIO_TIMER42_CH0_PG6      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TIMER42_CH0_PH8      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)

#define GPIO_TIMER42_CH1_PD13     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)

#define GPIO_TIMER42_MCH0_PG5     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TIMER42_MCH0_PH9     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)

#define GPIO_TIMER42_BRKIN0_PG4   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TIMER42_BRKIN0_PH10  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_10)

/* TIMER43 */

#define GPIO_TIMER43_CH0_PG8      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TIMER43_CH0_PH11     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)

#define GPIO_TIMER43_CH1_PD14     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_14)

#define GPIO_TIMER43_MCH0_PG7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TIMER43_MCH0_PH12    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)

#define GPIO_TIMER43_BRKIN0_PH13  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_13)

/* TIMER44 */

#define GPIO_TIMER44_CH0_PG13     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_13)

#define GPIO_TIMER44_CH1_PD15     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_15)

#define GPIO_TIMER44_MCH0_PG14    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_14)

#define GPIO_TIMER44_BRKIN0_PG15  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_15)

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
#define GPIO_SDIO0_D2_PD8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_8)
#define GPIO_SDIO0_D3_PC11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)
#define GPIO_SDIO0_D3_PD9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_9)

/* SDIO1.  4-bit bus only (D4-D7 not listed).  The driver adds the pull-up
 * of CMD and D0..D3.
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

#define GPIO_SDIO1_D0_PB14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
#define GPIO_SDIO1_D0_PF4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)
#define GPIO_SDIO1_D0_PG9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)

#define GPIO_SDIO1_D1_PB12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)
#define GPIO_SDIO1_D1_PB15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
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
#define GPIO_SDIO1_D2_PB13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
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

/* EXMC, SDRAM device 0 on a 32-bit bus.  The address lines A14 and A15 are
 * the bank address BA0 and BA1.
 */

#define GPIO_EXMC_A0_PB0          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_A0_PF0          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_A1_PB1          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_EXMC_A1_PF1          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_1)
#define GPIO_EXMC_A2_PB14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_A2_PE2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_A2_PF2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_A3_PE3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_A3_PF3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_A4_PE4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_A4_PF4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_A4_PF7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_A5_PE5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_A5_PF5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_A6_PD3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_A6_PD10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_A6_PF6          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)
#define GPIO_EXMC_A6_PF12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_A7_PA2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_A7_PF13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_13)
#define GPIO_EXMC_A8_PA3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_A8_PF14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_A9_PB5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_A9_PD11         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_A9_PF15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_A10_PB8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_A10_PD12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_A10_PG0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_A11_PB15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_A11_PD13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)
#define GPIO_EXMC_A11_PG1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_1)

#define GPIO_EXMC_A12_PB3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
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
#define GPIO_EXMC_D2_PG7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_D3_PD1          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_1)
#define GPIO_EXMC_D3_PG8          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D4_PA6          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_EXMC_D4_PE7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_D5_PB4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_D5_PE8          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D6_PC12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_D6_PE9          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)
#define GPIO_EXMC_D6_PG2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_D7_PD2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_D7_PE10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_D7_PG3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_D8_PA4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_D8_PE11         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_D8_PE15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_D8_PG4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_D9_PA5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_D9_PC2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_D9_PE12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_D9_PG5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_D10_PB2         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_D10_PB14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_D10_PE13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_EXMC_D11_PB6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_EXMC_D11_PB15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_D11_PE14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_D12_PC0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_D12_PE15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_D13_PA4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_D13_PD8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D13_PD10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_D14_PA5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_D14_PD9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_9)
#define GPIO_EXMC_D15_PA6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_EXMC_D15_PA12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_D15_PD10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_D16_PA8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D16_PH8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D17_PA9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_EXMC_D17_PC8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D17_PE14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_D17_PH9         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)
#define GPIO_EXMC_D18_PA10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_D18_PC3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_D18_PE13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_EXMC_D18_PH10        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_D19_PB0         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_EXMC_D19_PH11        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_D20_PB1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_EXMC_D20_PH12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_D21_PF4         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_D21_PH13        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_13)
#define GPIO_EXMC_D22_PF3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_D22_PH14        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EXMC_D23_PF2         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_D23_PH15        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_D24_PF6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)
#define GPIO_EXMC_D24_PF12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_D25_PB12        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EXMC_D25_PF7         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_D26_PB8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D26_PF8         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_D27_PC5         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_5)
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
#define GPIO_EXMC_NBL0_PH6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_6)
#define GPIO_EXMC_NBL1_PE1        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_1)
#define GPIO_EXMC_NBL1_PH7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_NBL2_PB11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_NBL2_PC11       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_NBL3_PB10       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_NBL3_PE3        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_NBL3_PH4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_4)

#define GPIO_EXMC_SDCLK_PG8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EXMC_SDCLK_PH3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_SDCKE0_PB4      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_SDCKE0_PC3      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_SDCKE0_PC5      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_SDCKE0_PH2      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_SDNE0_PB4       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_SDNE0_PB7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_SDNE0_PC2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EXMC_SDNE0_PC4       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_4)
#define GPIO_EXMC_SDNE0_PH3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EXMC_SDCKE1_PB5      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_EXMC_SDCKE1_PH7      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_SDNE1_PB6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_EXMC_SDNE1_PH6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_6)
#define GPIO_EXMC_SDNRAS_PF11     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_11)
#define GPIO_EXMC_SDNCAS_PG15     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_15)
#define GPIO_EXMC_SDNWE_PA7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_EXMC_SDNWE_PB10      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_EXMC_SDNWE_PC0       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_85MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_0)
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
#define GPIO_OSPIM_P0_SCK_PB2     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)
#define GPIO_OSPIM_P0_SCK_PF10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_10)
#define GPIO_OSPIM_P0_CSN_PB6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_OSPIM_P0_CSN_PB10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_OSPIM_P0_CSN_PB14    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
#define GPIO_OSPIM_P0_CSN_PC11    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)
#define GPIO_OSPIM_P0_CSN_PE11    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_11)
#define GPIO_OSPIM_P0_CSN_PG6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)
#define GPIO_OSPIM_P0_IO0_PA2     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_OSPIM_P0_IO0_PB1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_OSPIM_P0_IO0_PB12    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)
#define GPIO_OSPIM_P0_IO0_PC3     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
#define GPIO_OSPIM_P0_IO0_PC9     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)
#define GPIO_OSPIM_P0_IO0_PD11    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_11)
#define GPIO_OSPIM_P0_IO0_PF8     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)
#define GPIO_OSPIM_P0_IO1_PB0     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_OSPIM_P0_IO1_PC10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_OSPIM_P0_IO1_PD12    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)
#define GPIO_OSPIM_P0_IO1_PF9     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_9)
#define GPIO_OSPIM_P0_IO2_PA3     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_OSPIM_P0_IO2_PA7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_OSPIM_P0_IO2_PB13    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_OSPIM_P0_IO2_PC2     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_2)
#define GPIO_OSPIM_P0_IO2_PE2     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_2)
#define GPIO_OSPIM_P0_IO2_PF7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)
#define GPIO_OSPIM_P0_IO3_PA1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_OSPIM_P0_IO3_PA6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_OSPIM_P0_IO3_PD3     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)
#define GPIO_OSPIM_P0_IO3_PD13    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)
#define GPIO_OSPIM_P0_IO3_PF6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_6)
#define GPIO_OSPIM_P0_IO4_PC1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_OSPIM_P0_IO4_PD4     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_4)
#define GPIO_OSPIM_P0_IO4_PE7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)
#define GPIO_OSPIM_P0_IO4_PH2     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_2)
#define GPIO_OSPIM_P0_IO5_PC2     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_2)
#define GPIO_OSPIM_P0_IO5_PD5     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_5)
#define GPIO_OSPIM_P0_IO5_PE8     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)
#define GPIO_OSPIM_P0_IO5_PH3     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_3)
#define GPIO_OSPIM_P0_IO6_PA0     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_0)
#define GPIO_OSPIM_P0_IO6_PC3     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_3)
#define GPIO_OSPIM_P0_IO6_PD6     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_OSPIM_P0_IO6_PE9     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)
#define GPIO_OSPIM_P0_IO6_PG9     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)
#define GPIO_OSPIM_P0_IO7_PA4     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_OSPIM_P0_IO7_PD7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)
#define GPIO_OSPIM_P0_IO7_PE10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_10)
#define GPIO_OSPIM_P0_IO7_PG14    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_14)

/* OSPIM port 1 (OSPI1 by default).  Pulls as on port 0.  PF0..PF4,
 * PG0 and PG1 are also EXMC_A0..A4, A10 and A11: port 1 on these pins
 * and an SDRAM cannot be used together.
 */

#define GPIO_OSPIM_P1_SCK_PF4     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)
#define GPIO_OSPIM_P1_CSN_PG12    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)
#define GPIO_OSPIM_P1_IO0_PF0     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_0)
#define GPIO_OSPIM_P1_IO0_PF7     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_7)
#define GPIO_OSPIM_P1_IO1_PF1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_1)
#define GPIO_OSPIM_P1_IO1_PF8     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_8)
#define GPIO_OSPIM_P1_IO2_PF2     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_2)
#define GPIO_OSPIM_P1_IO3_PF3     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_3)
#define GPIO_OSPIM_P1_IO4_PG0     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_0)
#define GPIO_OSPIM_P1_IO5_PG1     (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_1)
#define GPIO_OSPIM_P1_IO6_PG10    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)
#define GPIO_OSPIM_P1_IO7_PG11    (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_PULLUP | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)

/* TLI: 24-bit RGB interface */

#define GPIO_TLI_PIXCLK_PB3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_2 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TLI_PIXCLK_PB14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TLI_PIXCLK_PE14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TLI_PIXCLK_PF4       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TLI_PIXCLK_PG7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TLI_HSYNC_PC6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_HSYNC_PE15       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_VSYNC_PA4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TLI_VSYNC_PA7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TLI_VSYNC_PD9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TLI_DE_PC5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TLI_DE_PE13          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TLI_DE_PF10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_R0_PE0           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TLI_R0_PG13          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TLI_R0_PH2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TLI_R1_PA2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TLI_R1_PH3           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TLI_R2_PA1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_R2_PC10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_R2_PH8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_R3_PA15          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_R3_PB0           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TLI_R3_PD4           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TLI_R3_PH9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TLI_R4_PA5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TLI_R4_PA11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TLI_R4_PA13          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TLI_R4_PD7           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TLI_R4_PH10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_R5_PA9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TLI_R5_PA12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_R5_PA14          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TLI_R5_PC0           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TLI_R5_PD8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_R5_PH11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TLI_R6_PA8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_R6_PB1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_R6_PC12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_R6_PE1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_R6_PH12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_R7_PC4           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TLI_R7_PE15          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_R7_PG6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_G0_PB1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_G0_PE5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TLI_G1_PB0           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TLI_G1_PE6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_G1_PJ8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_G2_PA6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_G2_PC0           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TLI_G2_PG1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_G2_PH13          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_13)
#define GPIO_TLI_G2_PJ9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TLI_G3_PC9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TLI_G3_PE11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TLI_G3_PG2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TLI_G3_PG10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_G3_PH3           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TLI_G3_PH14          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TLI_G3_PJ10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_G4_PB10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_G4_PG6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_G4_PH4           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TLI_G4_PH15          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_G4_PJ11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_J | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TLI_G5_PB11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TLI_G5_PC1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_G5_PG12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_G5_PH4           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TLI_G5_PK0           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TLI_G6_PC7           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)
#define GPIO_TLI_G6_PK1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_1)
#define GPIO_TLI_G7_PA14          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TLI_G7_PB15          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_G7_PD3           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TLI_G7_PF5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TLI_G7_PG8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_G7_PK2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TLI_B0_PE4           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)
#define GPIO_TLI_B0_PG14          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_14)
#define GPIO_TLI_B1_PA10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_B1_PC10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_B1_PD0           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_0)
#define GPIO_TLI_B1_PG12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_B2_PA3           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TLI_B2_PC9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TLI_B2_PD2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TLI_B2_PD6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_TLI_B2_PG10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_B3_PA8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_B3_PD10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_B3_PG11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TLI_B4_PA10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_TLI_B4_PC11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)
#define GPIO_TLI_B4_PD2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_7 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_TLI_B4_PE12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_B4_PG12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)
#define GPIO_TLI_B5_PA3           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_3)
#define GPIO_TLI_B5_PB5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_TLI_B6_PA15          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)
#define GPIO_TLI_B6_PB8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_TLI_B7_PB9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_TLI_B7_PD2           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)

/* DCI, 8-bit bus */

#define GPIO_DCI_PIXCLK_PA6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_DCI_PIXCLK_PE3       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_3)
#define GPIO_DCI_VSYNC_PB7        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_7)
#define GPIO_DCI_VSYNC_PG9        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)
#define GPIO_DCI_HSYNC_PA4        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_4)
#define GPIO_DCI_HSYNC_PH8        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)
#define GPIO_DCI_D0_PA9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_DCI_D0_PC6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)
#define GPIO_DCI_D0_PH9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)
#define GPIO_DCI_D1_PA10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_DCI_D1_PC7           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)
#define GPIO_DCI_D1_PH10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_10)
#define GPIO_DCI_D2_PB13          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_DCI_D2_PC8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_8)
#define GPIO_DCI_D2_PE0           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_0)
#define GPIO_DCI_D2_PG10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_10)
#define GPIO_DCI_D2_PH11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)
#define GPIO_DCI_D3_PC9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)
#define GPIO_DCI_D3_PE1           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_1)
#define GPIO_DCI_D3_PG11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)
#define GPIO_DCI_D3_PH12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)
#define GPIO_DCI_D4_PC11          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)
#define GPIO_DCI_D4_PE4           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_4)
#define GPIO_DCI_D4_PH14          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)
#define GPIO_DCI_D5_PB6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_DCI_D5_PD3           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_3)
#define GPIO_DCI_D6_PB8           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_8)
#define GPIO_DCI_D6_PE5           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_5)
#define GPIO_DCI_D7_PB9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_9)
#define GPIO_DCI_D7_PE6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_6)

/* D8 to D15: the 16 data lines of the GPSI, which shares the DCI pins */

#define GPIO_DCI_D8_PC10          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)
#define GPIO_DCI_D8_PH6           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_6)
#define GPIO_DCI_D9_PC12          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_DCI_D9_PH7           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_7)
#define GPIO_DCI_D10_PB5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_5)
#define GPIO_DCI_D10_PD6          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_6)
#define GPIO_DCI_D11_PD2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_DCI_D11_PF10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_10)
#define GPIO_DCI_D11_PH15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_15)
#define GPIO_DCI_D12_PD12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)
#define GPIO_DCI_D12_PF11         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_11)
#define GPIO_DCI_D12_PG6          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)
#define GPIO_DCI_D13_PD13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)
#define GPIO_DCI_D13_PG7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_7)
#define GPIO_DCI_D13_PG15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_15)
#define GPIO_DCI_D14_PA5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_DCI_D15_PC4          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_13 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_4)
#define GPIO_DCI_D15_PF10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_10)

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

/* ENET0 and ENET1, RMII.  ENET1 RXD1 on PD5 is AF9, as in the datasheet
 * and the MII mode of the ENET demo of the firmware library, not AF6 as in
 * its RMII mode.
 */

#define GPIO_ENET0_RMII_REF_CLK_PA1 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_1)
#define GPIO_ENET0_RMII_REF_CLK_PE12 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_12)
#define GPIO_ENET0_MDIO_PA2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_ENET0_MDIO_PF2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_2)
#define GPIO_ENET0_RMII_CRS_DV_PA7 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_7)
#define GPIO_ENET0_RMII_CRS_DV_PE13 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_13)
#define GPIO_ENET0_RMII_TX_EN_PB11 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_11)
#define GPIO_ENET0_RMII_TX_EN_PG11 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)
#define GPIO_ENET0_RMII_TXD0_PB12 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)
#define GPIO_ENET0_RMII_TXD0_PF11 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_11)
#define GPIO_ENET0_RMII_TXD0_PG13 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_13)
#define GPIO_ENET0_RMII_TXD1_PB13 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)
#define GPIO_ENET0_RMII_TXD1_PF12 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_12)
#define GPIO_ENET0_RMII_TXD1_PG12 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)
#define GPIO_ENET0_RMII_TXD1_PG14 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_14)
#define GPIO_ENET0_MDC_PC1        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)
#define GPIO_ENET0_MDC_PF3        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_3)
#define GPIO_ENET0_RMII_RXD0_PC4  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_4)
#define GPIO_ENET0_RMII_RXD0_PE8  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)
#define GPIO_ENET0_RMII_RXD1_PC5  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_5)
#define GPIO_ENET0_RMII_RXD1_PE9  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_9)

#define GPIO_ENET1_RMII_RXD0_PD4  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_4)
#define GPIO_ENET1_RMII_RXD0_PH8  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)
#define GPIO_ENET1_RMII_RXD1_PD5  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_5)
#define GPIO_ENET1_RMII_RXD1_PH9  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)
#define GPIO_ENET1_RMII_CRS_DV_PD2 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_ENET1_RMII_CRS_DV_PH11 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_11)
#define GPIO_ENET1_RMII_CRS_DV_PK2 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_2)
#define GPIO_ENET1_RMII_REF_CLK_PC12 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_ENET1_RMII_REF_CLK_PH12 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_12)
#define GPIO_ENET1_RMII_REF_CLK_PK1 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_K | \
                                   GPIO_CFG_PIN_1)
#define GPIO_ENET1_MDIO_PC6       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_6)
#define GPIO_ENET1_MDC_PF3        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_3)
#define GPIO_ENET1_MDIO_PF2       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_14 | GPIO_CFG_PORT_F | \
                                   GPIO_CFG_PIN_2)
#define GPIO_ENET1_MDIO_PH14      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_14)
#define GPIO_ENET1_MDC_PG6        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_6)
#define GPIO_ENET1_RMII_TX_EN_PB6 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_6)
#define GPIO_ENET1_RMII_TX_EN_PC7 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_7)
#define GPIO_ENET1_RMII_TX_EN_PG2 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_2)
#define GPIO_ENET1_RMII_TX_EN_PG11 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)
#define GPIO_ENET1_RMII_TXD0_PA10 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)
#define GPIO_ENET1_RMII_TXD0_PG3  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_3)
#define GPIO_ENET1_RMII_TXD0_PG13 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_13)
#define GPIO_ENET1_RMII_TXD1_PA9  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)
#define GPIO_ENET1_RMII_TXD1_PG4  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_4)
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

#define GPIO_CKOUT1_PC9           (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_9)

/* CTC: external synchronization input of the clock trim controller. */

#define GPIO_CTC_SYNC_PB3         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)

/* EDIM: encoder interface, pin groups 0 and 1. */

#define GPIO_EDIM_TCLK_GROUP0_PB3 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_16 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)
#define GPIO_EDIM_TCLK_GROUP0_PC12 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EDIM_TCLK_GROUP0_PG8 (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_1 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)

#define GPIO_EDIM_DE_GROUP0_PC11  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)

#define GPIO_EDIM_DO_GROUP0_PE7   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_7)

#define GPIO_EDIM_DI_GROUP0_PD2   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_10 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_2)
#define GPIO_EDIM_DI_GROUP0_PD8   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_5 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_8)
#define GPIO_EDIM_DI_GROUP0_PE8   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_E | \
                                   GPIO_CFG_PIN_8)

#define GPIO_EDIM_TCLK_GROUP1_PA10 \
                                  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)

#define GPIO_EDIM_DE_GROUP1_PA9   (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_9)

#define GPIO_EDIM_DO_GROUP1_PA12  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)

#define GPIO_EDIM_DI_GROUP1_PA11  (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_0 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)

/* EDOUT: encoder divided output (A, B and Z phases). */

#define GPIO_EDOUT_A_PD12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_12)
#define GPIO_EDOUT_A_PH7          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_7)

#define GPIO_EDOUT_B_PD13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_13)
#define GPIO_EDOUT_B_PH8          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_8)

#define GPIO_EDOUT_Z_PD14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_6 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_14)
#define GPIO_EDOUT_Z_PH9          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_3 | GPIO_CFG_PORT_H | \
                                   GPIO_CFG_PIN_9)

/* MDIO: MDIO slave (MDC, MDIO and the PHY address inputs A0..A4). */

#define GPIO_MDIO_MDC_PA6         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_6)
#define GPIO_MDIO_MDC_PC1         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_1)

#define GPIO_MDIO_MDIO_PA2        (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_2)
#define GPIO_MDIO_MDIO_PA10       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_10)

#define GPIO_MDIO_A0_PA5          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_5)
#define GPIO_MDIO_A0_PA15         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_15)

#define GPIO_MDIO_A1_PA11         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)
#define GPIO_MDIO_A1_PB0          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_0)
#define GPIO_MDIO_A1_PC10         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_10)

#define GPIO_MDIO_A2_PA12         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)
#define GPIO_MDIO_A2_PB1          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_1)
#define GPIO_MDIO_A2_PC11         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_11)

#define GPIO_MDIO_A3_PA13         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_13)
#define GPIO_MDIO_A3_PB2          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_2)

#define GPIO_MDIO_A4_PA14         (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_11 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_14)
#define GPIO_MDIO_A4_PB3          (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_12 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_3)

/* RDCM: resolver excitation PWM and the I/Q sign inputs. */

#define GPIO_RDCM_PWM_P_PA11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_11)

#define GPIO_RDCM_PWM_N_PA12      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_4 | GPIO_CFG_PORT_A | \
                                   GPIO_CFG_PIN_12)

#define GPIO_RDCM_ISIGN_PB12      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_12)

#define GPIO_RDCM_QSIGN_PB13      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_17 | GPIO_CFG_PORT_B | \
                                   GPIO_CFG_PIN_13)

/* RSPDIF: S/PDIF receiver inputs CH0..CH3. */

#define GPIO_RSPDIF_CH0_PD7       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_7)
#define GPIO_RSPDIF_CH0_PG11      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_11)

#define GPIO_RSPDIF_CH1_PD8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_D | \
                                   GPIO_CFG_PIN_8)
#define GPIO_RSPDIF_CH1_PG12      (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_12)

#define GPIO_RSPDIF_CH2_PC4       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_4)
#define GPIO_RSPDIF_CH2_PG8       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_8)

#define GPIO_RSPDIF_CH3_PC5       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_9 | GPIO_CFG_PORT_C | \
                                   GPIO_CFG_PIN_5)
#define GPIO_RSPDIF_CH3_PG9       (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                                   GPIO_CFG_PP | GPIO_CFG_SPEED_60MHZ | \
                                   GPIO_CFG_AF_8 | GPIO_CFG_PORT_G | \
                                   GPIO_CFG_PIN_9)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_PINMAP_H */
