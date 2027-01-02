/****************************************************************************
 * boards/arm/um324xf/fc-um3241f-vct6/include/board.h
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

#ifndef __BOARDS_ARM_UM324XF_FC_UM3241F_VCT6_INCLUDE_BOARD_H
#define __BOARDS_ARM_UM324XF_FC_UM3241F_VCT6_INCLUDE_BOARD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <stdint.h>
#  include <stdbool.h>
#endif

/* Do not include um324xf-specific header files here */

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Clocking *****************************************************************
 *
 * External X1 crystal = 8.000 MHz (PH0 / PH1)
 * PLL0: DM = 8, DN = 336, DP = 1 -> SYSCLK = HCLK = 336 MHz
 *   APB0 (PCLK0) = HCLK / 2 = 168 MHz (APB0 TIMx2 = 336 MHz)
 *   APB1 (PCLK1) = HCLK / 1 = 336 MHz (APB1 TIM   = 336 MHz)
 *   APB2 (PCLK2) = HCLK / 1 = 336 MHz (APB2 TIM   = 336 MHz)
 *   APB3 (PCLK3) = HCLK / 4 =  84 MHz (CAN0 / CAN1)
 *   USB / SDIO   = PLL0 / 7 =  48 MHz
 */

#define BOARD_XTAL_FREQUENCY       8000000ul
#define BOARD_SYSCLK_FREQUENCY     336000000ul
#define BOARD_HCLK_FREQUENCY       336000000ul
#define BOARD_PCLK0_FREQUENCY      168000000ul
#define BOARD_PCLK1_FREQUENCY      336000000ul
#define BOARD_PCLK2_FREQUENCY      336000000ul
#define BOARD_PCLK3_FREQUENCY      84000000ul
#define BOARD_APB1_TIM_CLOCK       336000000ul
#define BOARD_APB2_TIM_CLOCK       336000000ul

/* LED Definitions **********************************************************/

#define BOARD_LED1                 0 /* PC4: Blue status LED (active-low) */
#define BOARD_LED2                 1 /* PC5: Green status LED (active-low) */
#define BOARD_NLEDS                2

#define BOARD_LED1_BIT             (1 << BOARD_LED1)
#define BOARD_LED2_BIT             (1 << BOARD_LED2)

#define LED_STARTED                0
#define LED_HEAPALLOCATE           1
#define LED_IRQSENABLED            2
#define LED_STACKCREATED           3
#define LED_INIRQ                  4
#define LED_SIGNAL                 5
#define LED_ASSERTION              6
#define LED_PANIC                  7

/* UART Pin Selections (0-based hardware UART0..UART5 -> /dev/ttyS0..5) *****
 *
 *   UART0 (/dev/ttyS0, VTX / MSP, CN4): PB6 TX, PA10 RX (PB7 kept high-Z)
 *   UART1 (/dev/ttyS1, TEL1, CN8)     : PA2 TX, PA3 RX
 *   UART2 (/dev/ttyS2, RC, CN4)       : PD8 TX, PB11 RX
 *   UART3 (/dev/ttyS3, GPS1, CN5)     : PA0 TX, PA1 RX
 *   UART4 (/dev/ttyS4, Console)       : PC12 TX, PD2 RX
 *   UART5 (/dev/ttyS5, TEL2, CN11)    : PC6 TX, PC7 RX
 */

#define BOARD_UART0_TX_GPIO        GPIO_UART0_TX_PB6
#define BOARD_UART0_RX_GPIO        GPIO_UART0_RX_PA10

#define BOARD_UART1_TX_GPIO        GPIO_UART1_TX_PA2
#define BOARD_UART1_RX_GPIO        GPIO_UART1_RX_PA3

#define BOARD_UART2_TX_GPIO        GPIO_UART2_TX_PD8
#define BOARD_UART2_RX_GPIO        GPIO_UART2_RX_PB11

#define BOARD_UART3_TX_GPIO        GPIO_UART3_TX_PA0
#define BOARD_UART3_RX_GPIO        GPIO_UART3_RX_PA1

#define BOARD_UART4_TX_GPIO        GPIO_UART4_TX_PC12
#define BOARD_UART4_RX_GPIO        GPIO_UART4_RX_PD2

#define BOARD_UART5_TX_GPIO        GPIO_UART5_TX_PC6
#define BOARD_UART5_RX_GPIO        GPIO_UART5_RX_PC7

/* SPI Pin Selections (0-based SPI0..SPI3 -> NuttX 1-based bus 1..4) ********
 *
 *   SPI0 (Bus 1): PA5 SCK, PA6 MISO, PA7 MOSI, CS PA4  -> U5 AT7456E OSD
 *   SPI1 (Bus 2): PB10 SCK, PC2 MISO, PC3 MOSI, CS PC15 -> U9 W25Q128 16MB
 *   SPI2 (Bus 3): PC10 SCK, PC11 MISO, PB5 MOSI, CS PC14 -> U16 ICM-42688-P
 *   SPI3 (Bus 4): PE3 SCK, PE5 MISO, PE6 MOSI, CS PE4  -> U19 W25Q32 (4 MB)
 */

#define BOARD_SPI0_SCK_GPIO        GPIO_SPI0_SCK_PA5
#define BOARD_SPI0_MISO_GPIO       GPIO_SPI0_MISO_PA6
#define BOARD_SPI0_MOSI_GPIO       GPIO_SPI0_MOSI_PA7

#define BOARD_SPI1_SCK_GPIO        GPIO_SPI1_SCK_PB10
#define BOARD_SPI1_MISO_GPIO       GPIO_SPI1_MISO_PC2
#define BOARD_SPI1_MOSI_GPIO       GPIO_SPI1_MOSI_PC3

#define BOARD_SPI2_SCK_GPIO        GPIO_SPI2_SCK_PC10
#define BOARD_SPI2_MISO_GPIO       GPIO_SPI2_MISO_PC11
#define BOARD_SPI2_MOSI_GPIO       GPIO_SPI2_MOSI_PB5

#define BOARD_SPI3_SCK_GPIO        GPIO_SPI3_SCK_PE3
#define BOARD_SPI3_MISO_GPIO       GPIO_SPI3_MISO_PE5
#define BOARD_SPI3_MOSI_GPIO       GPIO_SPI3_MOSI_PE6

/* I2C Pin Selections (0-based I2C1 -> NuttX 1-based bus 2) *****************
 *
 *   I2C1 (Bus 2): PB14 SCL, PB15 SDA -> U10 SPA06-003 (0x76) + CN5 Compass
 */

#define BOARD_I2C1_SCL_GPIO        GPIO_I2C1_SCL_PB14
#define BOARD_I2C1_SDA_GPIO        GPIO_I2C1_SDA_PB15

/* CAN Pin Selections (CAN1 -> SocketCAN can0) ******************************
 *
 *   CAN1 (can0): PB12 RX, PB13 TX -> U6 SN65HVD230DR -> CN12 / CN13
 */

#define BOARD_CAN1_RX_GPIO         GPIO_CAN1_RX_PB12
#define BOARD_CAN1_TX_GPIO         GPIO_CAN1_TX_PB13

#endif /* __BOARDS_ARM_UM324XF_FC_UM3241F_VCT6_INCLUDE_BOARD_H */
