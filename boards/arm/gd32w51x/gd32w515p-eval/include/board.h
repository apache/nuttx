/****************************************************************************
 * boards/arm/gd32w51x/gd32w515p-eval/include/board.h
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

#ifndef __BOARDS_ARM_GD32W51X_GD32W515P_EVAL_INCLUDE_BOARD_H
#define __BOARDS_ARM_GD32W51X_GD32W515P_EVAL_INCLUDE_BOARD_H

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Clocking.  The GD32W515P-EVAL module has a 40 MHz crystal (the factory
 * firmware runs the PLL with PSC = 40; the Wi-Fi RF also needs 40 MHz).
 * The PLL brings SYSCLK to 180 MHz, or 168 MHz with
 * CONFIG_GD32W51X_SYSCLK_168MHZ (USBFS), see gd32w51x_clockconfig.c.
 */

#define BOARD_HXTAL_FREQUENCY   40000000
#define BOARD_IRC32K_FREQUENCY  32000     /* 32 kHz RC (FWDGT, RTC) */
#ifdef CONFIG_GD32W51X_SYSCLK_168MHZ
#  define BOARD_SYSCLK_FREQUENCY 168000000
#else
#  define BOARD_SYSCLK_FREQUENCY 180000000
#endif

/* Pin assignments, from the board schematic (GD32W515P-EVAL V1.1,
 * GigaDevice, 2021-03) and the GigaDevice demo suite of the board.
 */

/* LEDs: LED1..LED3 of the board schematic, push-pull outputs, active
 * high.  LED3 (PA6) shares the pin with IO0 of an optional QSPI flash, and
 * is also the PWM output (TIMER0_CH1).
 */

#define BOARD_NLEDS             3

#define BOARD_LED1              0
#define BOARD_LED2              1
#define BOARD_LED3              2

#define BOARD_LED1_BIT          (1 << BOARD_LED1)
#define BOARD_LED2_BIT          (1 << BOARD_LED2)
#define BOARD_LED3_BIT          (1 << BOARD_LED3)

#define GPIO_LED1               (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | \
                                 GPIO_CFG_PP | GPIO_CFG_SPEED_2MHZ | \
                                 GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_B | \
                                 GPIO_CFG_PIN_6)
#define GPIO_LED2               (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | \
                                 GPIO_CFG_PP | GPIO_CFG_SPEED_2MHZ | \
                                 GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_A | \
                                 GPIO_CFG_PIN_15)
#define GPIO_LED3               (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | \
                                 GPIO_CFG_PP | GPIO_CFG_SPEED_2MHZ | \
                                 GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_A | \
                                 GPIO_CFG_PIN_6)

/* Buttons.  Button 0 is the Tamper/Wakeup key K2 on PA2, pulled up by R8
 * (10 kOhm) and low while pressed (K1 is the reset key).
 */

#define NUM_BUTTONS             3

#define BUTTON_KEY              0
#define BUTTON_KEY_BIT          (1 << BUTTON_KEY)

#define GPIO_BTN_KEY            (GPIO_CFG_MODE_INPUT | GPIO_CFG_PUPD_NONE | \
                                 GPIO_CFG_PORT_A | GPIO_CFG_PIN_2)

/* Touch keys TK1 and TK2 (TSI group 1, CONFIG_GD32W51X_TSI), buttons 1 and
 * 2: PB0 (G1P0) to the sampling capacitor, PB1 (G1P1) to TK1 and PB2
 * (G1P2) to TK2.
 */

#define BUTTON_TK1              1
#define BUTTON_TK1_BIT          (1 << BUTTON_TK1)
#define BUTTON_TK2              2
#define BUTTON_TK2_BIT          (1 << BUTTON_TK2)

#define GPIO_TSI_SAMPCAP        (GPIO_TSI_G1_IO0_1 | GPIO_CFG_OD)
#define GPIO_TSI_TK1            GPIO_TSI_G1_IO1_1
#define GPIO_TSI_TK2            GPIO_TSI_G1_IO2_1
#define BOARD_TSI_GROUP         1
#define BOARD_TSI_SAMPLE_PIN    0
#define BOARD_TSI_TK1_PIN       1
#define BOARD_TSI_TK2_PIN       2

/* Console: USART2 (UART2 in NuttX) on PB10/PB11 (AF7), wired to the
 * CH340E USB to serial bridge on the CN5 mini-USB connector.
 */

#define BOARD_UART2_TX_GPIO     GD32W51X_GPIOB_BASE
#define BOARD_UART2_TX_PIN      10
#define BOARD_UART2_TX_AF       7
#define BOARD_UART2_RX_GPIO     GD32W51X_GPIOB_BASE
#define BOARD_UART2_RX_PIN      11
#define BOARD_UART2_RX_AF       7

/* I2C1: the AT24C02C EEPROM (U2, address 0x50), SCL PB15, SDA PA8, with
 * 4.7 kOhm pull-ups on the board.
 */

#define GPIO_I2C1_SCL           GPIO_I2C1_SCL_1
#define GPIO_I2C1_SDA           GPIO_I2C1_SDA_1

/* PWM: TIMER0_CH1 (AF8) on PA6 drives LED3, as /dev/pwm0 channel 2.  The
 * GigaDevice breath LED example uses TIMER0_CH0 on PA8 with a wire to LED1
 * instead, but PA8 is the SDA of the EEPROM here.
 */

#define GPIO_TIMER0_CH1OUT      GPIO_TIMER0_CH1OUT_2

/* SPI1: the 2.2" ILI9341 LCD module (240x320) on the JP20 connector.
 * PB12..PB14 also go to the USB connector: fit JP13..JP15 in position 2-3
 * (LCD).  The backlight of the module is always on.
 *
 *  PB13  SPI1_SCK (AF5)     PB12  LCD_CS (GPIO, 10 kOhm pull-up)
 *  PB14  SPI1_MISO (AF5)    PC7   LCD_D/C (GPIO, low for a command)
 *  PB9   SPI1_MOSI (AF5)    PC6   LCD_RESET (GPIO, 10 kOhm pull-up)
 */

#define GPIO_SPI1_SCK           GPIO_SPI1_SCK_3
#define GPIO_SPI1_MISO          GPIO_SPI1_MISO_2
#define GPIO_SPI1_MOSI          GPIO_SPI1_MOSI_2

#define GPIO_LCD_CS             (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | \
                                 GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                 GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_B | \
                                 GPIO_CFG_PIN_12)
#define GPIO_LCD_DC             (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | \
                                 GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                                 GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_C | \
                                 GPIO_CFG_PIN_7)
#define GPIO_LCD_RST            (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | \
                                 GPIO_CFG_PP | GPIO_CFG_SPEED_2MHZ | \
                                 GPIO_CFG_OUTPUT_RESET | GPIO_CFG_PORT_C | \
                                 GPIO_CFG_PIN_6)

/* USBFS: the CN1 connector, DP PB12 and DM PB13.  PB12..PB14 also
 * go to the LCD connector: fit JP13..JP15 in position 1-2 (USB).  JP21
 * selects between the USB ID and the console RX on PB11: keep it in
 * position 2-3 (USART).
 */

#define GPIO_USBFS_DM           GPIO_USBFS_DM_1
#define GPIO_USBFS_DP           GPIO_USBFS_DP_1

/* Host mode: PC4 (open drain, pulled up to 5 V by R18) drives the base of
 * the Q1 PNP transistor that supplies VBUS to CN1: low to supply it.  It
 * starts high (no VBUS).
 */

#define GPIO_USBFS_PWRON        (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | \
                                 GPIO_CFG_OD | GPIO_CFG_SPEED_2MHZ | \
                                 GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_C | \
                                 GPIO_CFG_PIN_4)

/* SDIO: the microSD socket on the base board, 4-bit bus with external
 * pull-ups and no card detect switch.
 *
 *  PA9   SDIO_CMD
 *  PA11  SDIO_CK
 *  PA10  SDIO_DAT0
 *  PA12  SDIO_DAT1
 *  PB3   SDIO_DAT2
 *  PB4   SDIO_DAT3
 */

#define GPIO_SDIO_CMD_PIN       GPIO_SDIO_CMD_1
#define GPIO_SDIO_CLK_PIN       GPIO_SDIO_CK_1
#define GPIO_SDIO_DAT0_PIN      GPIO_SDIO_D0_1
#define GPIO_SDIO_DAT1_PIN      GPIO_SDIO_D1_1
#define GPIO_SDIO_DAT2_PIN      GPIO_SDIO_D2_1
#define GPIO_SDIO_DAT3_PIN      GPIO_SDIO_D3_1

#endif /* __BOARDS_ARM_GD32W51X_GD32W515P_EVAL_INCLUDE_BOARD_H */
