/****************************************************************************
 * boards/risc-v/gd32vw55x/gd32vw553k-start/include/board.h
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

#ifndef __BOARDS_RISCV_GD32VW55X_GD32VW553K_START_INCLUDE_BOARD_H
#define __BOARDS_RISCV_GD32VW55X_GD32VW553K_START_INCLUDE_BOARD_H

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Clocking: 40 MHz HXTAL -> PLLDIG -> 160 MHz SYSCLK (see
 * gd32vw55x_clockconfig.c).  These are informational for board code.
 */

#define BOARD_HXTAL_FREQUENCY   40000000
#define BOARD_IRC32K_FREQUENCY  32000     /* Internal 32 kHz RC (FWDGT, RTC) */
#define BOARD_SYSCLK_FREQUENCY  160000000

/* UART pin muxing.  The GD32VW553K-START wires UART2 (PA6/PA7) to the
 * on-board GD-Link virtual COM port.  Pin/AF assignments follow the
 * vendor SDK (plf/src/uart/uart.h, ASIC boards).
 */

#define BOARD_UART2_TX_GPIO     GD32VW55X_GPIOA_BASE
#define BOARD_UART2_TX_PIN      6
#define BOARD_UART2_TX_AF       10
#define BOARD_UART2_RX_GPIO     GD32VW55X_GPIOA_BASE
#define BOARD_UART2_RX_PIN      7
#define BOARD_UART2_RX_AF       8

#define BOARD_UART1_TX_GPIO     GD32VW55X_GPIOB_BASE
#define BOARD_UART1_TX_PIN      15
#define BOARD_UART1_TX_AF       7
#define BOARD_UART1_RX_GPIO     GD32VW55X_GPIOA_BASE
#define BOARD_UART1_RX_PIN      8
#define BOARD_UART1_RX_AF       3

#define BOARD_USART0_TX_GPIO    GD32VW55X_GPIOB_BASE
#define BOARD_USART0_TX_PIN     15
#define BOARD_USART0_TX_AF      8
#define BOARD_USART0_RX_GPIO    GD32VW55X_GPIOA_BASE
#define BOARD_USART0_RX_PIN     8
#define BOARD_USART0_RX_AF      2

/* Peripheral pin selection *************************************************/

/* The pin options come from arch/risc-v/src/gd32vw55x/hardware/
 * gd32vw55x_pinmap.h.  Avoid PA6/PA7: they are the UART2 console.
 */

#ifdef CONFIG_GD32VW55X_SPI
#  define GPIO_SPI_SCK   GPIO_SPI_SCK_1    /* PA2, AF5 */
#  define GPIO_SPI_MISO  GPIO_SPI_MISO_1   /* PA1, AF5 */
#  define GPIO_SPI_MOSI  GPIO_SPI_MOSI_1   /* PA0, AF5 */

/* SPI0 chip select for the SD card: a plain GPIO output on PA4 (J1),
 * driven by gd32_spi0select().  Active low, idles high.
 */

#  define GPIO_SPI0_CSPIN (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | \
                           GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                           GPIO_CFG_OUTPUT_SET | GPIO_CFG_PORT_A | \
                           GPIO_CFG_PIN_4)
#endif

/* I2C0 uses PA2 (SCL) / PA3 (SDA) on AF4, the pins broken out on the J1
 * header (datasheet Table 2-5), so a sensor such as the SHT3x can be wired
 * there directly.  When SPI is enabled it claims PA2 (SPI SCK), so I2C0
 * falls back to PB15 (SCL, AF4, J1) / PA8 (SDA, AF5, J2).  PB0/PB1 are not
 * used for that: PB0 drives LED1.
 */

#ifdef CONFIG_GD32VW55X_I2C0
#  ifdef CONFIG_GD32VW55X_SPI
#    define GPIO_I2C0_SCL  GPIO_I2C0_SCL_4   /* PB15, AF4 (J1) */
#    define GPIO_I2C0_SDA  GPIO_I2C0_SDA_2   /* PA8, AF5 (J2) */
#  else
#    define GPIO_I2C0_SCL  GPIO_I2C0_SCL_1   /* PA2, AF4 (J1) */
#    define GPIO_I2C0_SDA  GPIO_I2C0_SDA_1   /* PA3, AF4 (J1) */
#  endif
#endif

/* I2C1 uses PB15 (SCL) / PA8 (SDA) on AF6, on the J1/J2 headers.  The
 * QFN32 package has no PB12/PB13, and the other I2C1 options are the
 * console or JTAG pins.  PB15/PA8 are also the I2C0 fallback (SPI on) and
 * the UART1/USART0 pins, so only one of them can be enabled.
 */

#ifdef CONFIG_GD32VW55X_I2C1
#  if defined(CONFIG_GD32VW55X_I2C0) && defined(CONFIG_GD32VW55X_SPI)
#    error "I2C1 and the I2C0 fallback (SPI on) both need PB15/PA8"
#  endif
#  define GPIO_I2C1_SCL  GPIO_I2C1_SCL_5   /* PB15, AF6 (J1) */
#  define GPIO_I2C1_SDA  GPIO_I2C1_SDA_2   /* PA8, AF6 (J2) */
#endif

/* PWM.  The board bringup registers /dev/pwm0 on TIMER1.  Route its channel
 * 0 (TIMER1_CH0) to PA0 on the J1 header (AF1; TIMER1 lives on AF1) so the
 * output can be probed there.  The other channels stay unrouted.
 */

#ifdef CONFIG_GD32VW55X_PWM
#  define GPIO_TIMER1_CH0OUT (GPIO_CFG_MODE_AF | GPIO_CFG_PUPD_NONE | \
                              GPIO_CFG_PP | GPIO_CFG_SPEED_MAX | \
                              GPIO_CFG_AF_1 | GPIO_CFG_PORT_A | GPIO_CFG_PIN_0)
#endif

/* ADC.  Route ADC channel 8 (ADC_IN8) to PB0 on the J1 header (datasheet
 * Table 2-5) so an analog signal can be applied there.  PB0 also drives
 * LED1 (see below), so the analog pin is only routed when the LEDs are not
 * in use; the red LED still loads the signal.  The board bringup samples
 * this channel when the macro is defined.
 */

#if defined(CONFIG_GD32VW55X_ADC) && !defined(CONFIG_ARCH_LEDS) && \
    !defined(CONFIG_USERLED)
#  define GPIO_ADC_IN8 (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PUPD_NONE | \
                        GPIO_CFG_PORT_B | GPIO_CFG_PIN_0)
#endif

/* LEDs *********************************************************************/

/* The GD32VW553K-START has three LEDs, driven push-pull and active HIGH.
 * The pins are also broken out on the J1 (PB0) and J2 (PA12, PB4) headers.
 *
 *   LED1  PB0   red
 *   LED2  PA12  green
 *   LED3  PB4   blue
 *
 * PB4 comes out of reset as JNTRST with its pull-up enabled, so the blue LED
 * is lit until the pin is configured as an output.  PB0 is shared with
 * ADC_IN8, which is only routed when the LEDs are not in use (see above).
 */

#define GPIO_LED1 (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | GPIO_CFG_PP | \
                   GPIO_CFG_SPEED_MAX | GPIO_CFG_OUTPUT_RESET | \
                   GPIO_CFG_PORT_B | GPIO_CFG_PIN_0)
#define GPIO_LED2 (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | GPIO_CFG_PP | \
                   GPIO_CFG_SPEED_MAX | GPIO_CFG_OUTPUT_RESET | \
                   GPIO_CFG_PORT_A | GPIO_CFG_PIN_12)
#define GPIO_LED3 (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | GPIO_CFG_PP | \
                   GPIO_CFG_SPEED_MAX | GPIO_CFG_OUTPUT_RESET | \
                   GPIO_CFG_PORT_B | GPIO_CFG_PIN_4)

/* LED index values for use with board_userled() */

#define BOARD_LED1        0
#define BOARD_LED2        1
#define BOARD_LED3        2
#define BOARD_NLEDS       3

/* LED bits for use with board_userled_all() */

#define BOARD_LED1_BIT    (1 << BOARD_LED1)
#define BOARD_LED2_BIT    (1 << BOARD_LED2)
#define BOARD_LED3_BIT    (1 << BOARD_LED3)

/* Buttons ******************************************************************/

/* The only button of the board is the reset.  For an application, connect a
 * button, or a wire, between PA5 (J1) and GND.  No other function of the
 * board uses this pin.  The internal pull-up keeps it high.
 */

#define GPIO_BUTTON (GPIO_CFG_MODE_INPUT | GPIO_CFG_PUPD_PULLUP | \
                     GPIO_CFG_EXTI | GPIO_CFG_PORT_A | GPIO_CFG_PIN_5)

#define BUTTON_USER       0
#define NUM_BUTTONS       1

#define BUTTON_USER_BIT   (1 << BUTTON_USER)

/* If CONFIG_ARCH_LEDS is defined, the LEDs are used by the OS to signal
 * its state, and are not available to the application.  Otherwise they are
 * fully under application control.
 *
 *   SYMBOL              MEANING                   LED1  LED2  LED3
 *   ------------------  ------------------------  ----  ----  ----
 */

#define LED_STARTED       0  /* NuttX has been started  ON   OFF   OFF */
#define LED_HEAPALLOCATE  1  /* Heap has been allocated ON   OFF   OFF */
#define LED_IRQSENABLED   2  /* Interrupts enabled      ON   OFF   OFF */
#define LED_STACKCREATED  3  /* Idle stack created      ON   ON    OFF */
#define LED_INIRQ         4  /* In an interrupt         N/C  N/C   N/C */
#define LED_SIGNAL        5  /* In a signal handler     N/C  N/C   N/C */
#define LED_ASSERTION     6  /* An assertion failed     N/C  N/C   ON  */
#define LED_PANIC         7  /* The system has crashed  N/C  N/C   BLINK */

#endif /* __BOARDS_RISCV_GD32VW55X_GD32VW553K_START_INCLUDE_BOARD_H */
