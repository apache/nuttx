/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/include/board.h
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

#ifndef __BOARDS_ARM_GD32H7_GD32H759I_START_INCLUDE_BOARD_H
#define __BOARDS_ARM_GD32H7_GD32H759I_START_INCLUDE_BOARD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <stdint.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Clocking *****************************************************************/

/* The GD32H759I-START has a 25 MHz crystal on HXTAL and a 32.768 kHz
 * crystal on LXTAL (schematic V1.5, page 4).
 */

#define BOARD_HXTAL_FREQUENCY    25000000ul
#define BOARD_LXTAL_FREQUENCY    32768
#define BOARD_IRC32K_FREQUENCY   32000    /* 32 kHz RC (FWDGT, RTC) */

/* PLL0: 25 MHz / 5 = 5 MHz VCO input, x 120 = 600 MHz VCO.
 *
 *   PLL0P = 600 MHz  CK_SYS (CPU core and SysTick)
 *   PLL0Q = 300 MHz
 *   PLL0R = 300 MHz
 *
 * These are the values of the 600 MHz HXTAL configuration of the GigaDevice
 * firmware library (system_gd32h73x_75x.c).
 */

#define BOARD_PLL0_PSC           5
#define BOARD_PLL0_N             120
#define BOARD_PLL0_P             1
#define BOARD_PLL0_Q             2
#define BOARD_PLL0_R             2

#define BOARD_SYSCLK_FREQUENCY   600000000ul

/* PLL1: 25 MHz / 5 = 5 MHz VCO input, x 80 = 400 MHz VCO.
 *
 *   PLL1P = PLL1Q = PLL1R = 200 MHz
 *
 * PLL1R is the kernel clock of the SDIOs (CK_SDIO), at the 200 MHz of the
 * GigaDevice SDIO examples.  PLL1Q is the kernel clock of I2S5.
 */

#define BOARD_PLL1_PSC           5
#define BOARD_PLL1_N             80
#define BOARD_PLL1_P             2
#define BOARD_PLL1_Q             2
#define BOARD_PLL1_R             2

/* AHB = CK_SYS / 2 = 300 MHz, APB2 = AHB = 300 MHz,
 * APB1 = APB3 = APB4 = AHB / 2 = 150 MHz
 */

#define BOARD_AHB_PSC            RCU_CFG0_AHBPSC_DIV2
#define BOARD_APB1_PSC           RCU_APBPSC_DIV2
#define BOARD_APB2_PSC           RCU_APBPSC_DIV1
#define BOARD_APB3_PSC           RCU_APBPSC_DIV2
#define BOARD_APB4_PSC           RCU_APBPSC_DIV2

#define BOARD_HCLK_FREQUENCY     (BOARD_SYSCLK_FREQUENCY / 2)
#define BOARD_PCLK1_FREQUENCY    (BOARD_HCLK_FREQUENCY / 2)
#define BOARD_PCLK2_FREQUENCY    (BOARD_HCLK_FREQUENCY / 1)
#define BOARD_PCLK3_FREQUENCY    (BOARD_HCLK_FREQUENCY / 2)
#define BOARD_PCLK4_FREQUENCY    (BOARD_HCLK_FREQUENCY / 2)

/* Timer kernel clocks (CK_TIMERx).  RCU_CFG1.TIMERSEL is left at its reset
 * value 0: a timer runs at CK_AHB when the prescaler of its APB is 1 or 2,
 * and at twice the APB clock otherwise (GD32H73x_75x User Manual Rev1.8,
 * RCU_CFG1, page 307).  APB1 = AHB / 2 and APB2 = AHB / 1 here, so the
 * APB1 timers (TIMER1..6, 22, 23, 30, 31, 50, 51) and the APB2 timers
 * (TIMER0, 7, 14..16, 40..44) all run at CK_AHB = 300 MHz.
 */

#define BOARD_TIMER_APB1_FREQUENCY BOARD_HCLK_FREQUENCY
#define BOARD_TIMER_APB2_FREQUENCY BOARD_HCLK_FREQUENCY

#define BOARD_TIMER0_FREQUENCY   BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER1_FREQUENCY   BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER2_FREQUENCY   BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER3_FREQUENCY   BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER4_FREQUENCY   BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER5_FREQUENCY   BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER6_FREQUENCY   BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER7_FREQUENCY   BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER14_FREQUENCY  BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER15_FREQUENCY  BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER16_FREQUENCY  BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER22_FREQUENCY  BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER23_FREQUENCY  BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER30_FREQUENCY  BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER31_FREQUENCY  BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER40_FREQUENCY  BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER41_FREQUENCY  BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER42_FREQUENCY  BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER43_FREQUENCY  BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER44_FREQUENCY  BOARD_TIMER_APB2_FREQUENCY
#define BOARD_TIMER50_FREQUENCY  BOARD_TIMER_APB1_FREQUENCY
#define BOARD_TIMER51_FREQUENCY  BOARD_TIMER_APB1_FREQUENCY

/* PLLUSBHS0 (USBHS0 PHY clock): 25 MHz / 5 = 5 MHz, x 96 = 480 MHz.
 * USBHS0 48 MHz clock = 480 MHz / 10.  These are the values of the
 * GigaDevice USBHS examples for this board.
 */

#define BOARD_PLLUSBHS0_PREDV    5
#define BOARD_PLLUSBHS0_MF       96
#define BOARD_USBHS0_DV          10

/* LED definitions **********************************************************/

/* LED1 to LED4 are on PC9, PC10, PC11 and PC12, lit when the pin is high.
 *
 * If CONFIG_ARCH_LEDS is not defined, the user can control the LEDs in any
 * way.  The following definitions are used to access individual LEDs.
 */

/* LED index values for use with board_userled() */

#define BOARD_LED1               0
#define BOARD_LED2               1
#define BOARD_LED3               2
#define BOARD_LED4               3
#define BOARD_NLEDS              4

/* LED bits for use with board_userled_all() */

#define BOARD_LED1_BIT           (1 << BOARD_LED1)
#define BOARD_LED2_BIT           (1 << BOARD_LED2)
#define BOARD_LED3_BIT           (1 << BOARD_LED3)
#define BOARD_LED4_BIT           (1 << BOARD_LED4)

/* If CONFIG_ARCH_LEDS is defined, the LEDs show the state of NuttX:
 *
 *   SYMBOL              Meaning                  LED1 LED2 LED3 LED4
 *   ------------------- ------------------------ ---- ---- ---- -----
 *   LED_STARTED         NuttX has been started   OFF  OFF  OFF  OFF
 *   LED_HEAPALLOCATE    Heap has been allocated  ON   OFF  OFF  OFF
 *   LED_IRQSENABLED     Interrupts enabled       ON   ON   OFF  OFF
 *   LED_STACKCREATED    Idle stack created       ON   ON   ON   OFF
 *   LED_INIRQ           In an interrupt          (no change)
 *   LED_SIGNAL          In a signal handler      (no change)
 *   LED_ASSERTION       An assertion failed      (no change)  ON
 *   LED_PANIC           The system has crashed   (no change)  FLASH
 *   LED_IDLE            MCU is idle              (no change)
 */

#define LED_STARTED              0
#define LED_HEAPALLOCATE         1
#define LED_IRQSENABLED          2
#define LED_STACKCREATED         3
#define LED_INIRQ                4
#define LED_SIGNAL               5
#define LED_ASSERTION            6
#define LED_PANIC                7
#define LED_IDLE                 8

/* Button definitions *******************************************************/

/* Key K2 is on PD15, low when pressed, with an external 10 kohm pull-up
 * (EXTI line 15).
 */

#define BUTTON_K2                0
#define NUM_BUTTONS              1

#define BUTTON_K2_BIT            (1 << BUTTON_K2)

/* Alternate function pin selections ****************************************/

/* USART0 (console): PF4 (TX) and PF5 (RX), alternate function 4, wired to
 * the CH340E USB to serial bridge on the CN1 mini-USB connector.
 */

#define GPIO_USART0_TX           GPIO_USART0_TX_PF4
#define GPIO_USART0_RX           GPIO_USART0_RX_PF5

/* USART1 (/dev/ttyS1, RS485 in the rs485 and modbus configurations): TX on
 * PA2 (Arduino D1), RX on PA3 (Arduino D0) and DE on PA1 (JP8), alternate
 * function 7.  DE is the RTS pin of USART1; the driver holds it low as a
 * GPIO while the port is closed.
 */

#define GPIO_USART1_TX           GPIO_USART1_TX_PA2
#define GPIO_USART1_RX           GPIO_USART1_RX_PA3
#define GPIO_USART1_DE \
  ((GPIO_USART1_RTS_PA1 & ~GPIO_CFG_PUPD_MASK) | GPIO_CFG_PUPD_PULLDOWN)

/* PWM (/dev/pwm0, TIMER2): CH1 on PA7 and CH2 on PB0, alternate function
 * 2, on the Arduino header JP6 (pins D5 and D6).  They are PWM channels 2
 * and 3 of /dev/pwm0.
 */

#define GPIO_TIMER2_CH1OUT       GPIO_TIMER2_CH1_PA7
#define GPIO_TIMER2_CH2OUT       GPIO_TIMER2_CH2_PB0

/* Quadrature encoder (/dev/qe0, TIMER2, when TIMER2 is not used for PWM):
 * A on CH0, PA6 (JP6 D4), and B on CH1, PA7 (JP6 D5), alternate function
 * 2, with the internal pull-ups for open collector encoders and so that
 * unconnected inputs do not count.
 */

#define GPIO_TIMER2_QE_CH0IN \
  ((GPIO_TIMER2_CH0_PA6 & ~GPIO_CFG_PUPD_MASK) | GPIO_CFG_PUPD_PULLUP)
#define GPIO_TIMER2_QE_CH1IN \
  ((GPIO_TIMER2_CH1_PA7 & ~GPIO_CFG_PUPD_MASK) | GPIO_CFG_PUPD_PULLUP)

/* ADC0 inputs on the extension header JP9 (/dev/adc0): IN2 on PF11
 * (JP9-9) and IN6 on PF12 (JP9-10).  The Arduino analog pins A2..A6 are
 * taken by the OSPI flash.  The input range is 0..VREFP.
 */

#define GPIO_ADC0_IN2            (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_F | \
                                  GPIO_CFG_PIN_11)
#define GPIO_ADC0_IN6            (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_F | \
                                  GPIO_CFG_PIN_12)

/* DAC0 (/dev/dac0): OUT0 on PA4 (JP6 D2) and OUT1 on PA5 (JP6 D3); the
 * pins are fixed (GPIO_DAC0_OUT0/1 in the chip pinmap).
 */

/* I2C3 (/dev/i2c3) on the Arduino header JP4: SCL on PD12 (D15) and SDA on
 * PD13 (D14), alternate function 4.  The pins are open drain with the
 * internal pull-up; a module with its own pull-ups is still needed at the
 * higher bus speeds.
 */

#define GPIO_I2C3_SCL            GPIO_I2C3_SCL_PD12
#define GPIO_I2C3_SDA            GPIO_I2C3_SDA_PD13

/* CAN0 (can0) on header JP11: RX on PB8 and TX on PB9, alternate function
 * 9.  CAN1 (can1) on header JP11: RX on PB5 and TX on PB6, alternate
 * function 9.  The board has no CAN transceiver: wire an external 3.3 V
 * transceiver to these pins, or use CONFIG_GD32H7_CAN_LOOPBACK.
 */

#define GPIO_CAN0_RX             GPIO_CAN0_RX_PB8
#define GPIO_CAN0_TX             GPIO_CAN0_TX_PB9
#define GPIO_CAN1_RX             GPIO_CAN1_RX_PB5
#define GPIO_CAN1_TX             GPIO_CAN1_TX_PB6

/* SPI3 on the Arduino header JP4: SCK on PE12 (D13), MISO on PE13 (D12) and
 * MOSI on PE14 (D11), alternate function 5.  The chip select of the device
 * on D10 (PE11) is a GPIO, see gd32h759i-start.h.
 *
 * The kernel clock is CK_IRC64MDIV (64 MHz, RCU_CFG5.SPI3SEL = 3) rather
 * than CK_APB2 (300 MHz): its divider (2 to 256) then covers 250 kHz, for
 * the initialization of an SD card, up to 32 MHz.
 */

#define GPIO_SPI3_SCK            GPIO_SPI3_SCK_PE12
#define GPIO_SPI3_MISO           GPIO_SPI3_MISO_PE13
#define GPIO_SPI3_MOSI           GPIO_SPI3_MOSI_PE14

#define BOARD_SPI3_CLKSEL        3          /* CK_IRC64MDIV */
#define BOARD_SPI3_FREQUENCY     64000000

/* SDIO1 on header JP11: CK on PD6 (JP11-12), CMD on PD7 (JP11-13), D0 on
 * PG9 (JP11-14) and D1 on PG10 (JP11-15), alternate function 11; D2 on PG11
 * (JP11-16) and D3 on PG12 (JP11-17), alternate function 10.  SDIO0 is not
 * usable on this board: PC9..PC12 are the LEDs.
 *
 * CK_SDIO is PLL1R (200 MHz, BOARD_SDIO_CLKSEL = 1) and
 * SDIO_CLK = CK_SDIO / (2 * DIV):
 *
 *   DIV 250  400 kHz  card identification
 *   DIV 5     20 MHz  MMC transfers
 *   DIV 4     25 MHz  SD default speed
 *   DIV 2     50 MHz  SD high speed
 */

#define GPIO_SDIO1_CK            GPIO_SDIO1_CK_PD6
#define GPIO_SDIO1_CMD           GPIO_SDIO1_CMD_PD7
#define GPIO_SDIO1_D0            GPIO_SDIO1_D0_PG9
#define GPIO_SDIO1_D1            GPIO_SDIO1_D1_PG10
#define GPIO_SDIO1_D2            GPIO_SDIO1_D2_PG11
#define GPIO_SDIO1_D3            GPIO_SDIO1_D3_PG12

#define BOARD_SDIO_CLKSEL        1          /* CK_PLL1R */
#define BOARD_SDIO_FREQUENCY     (BOARD_HXTAL_FREQUENCY / BOARD_PLL1_PSC * \
                                  BOARD_PLL1_N / BOARD_PLL1_R)

#define BOARD_SDIO_INIT_CLKDIV     SDIO_CLKCTL_DIV(250)
#define BOARD_SDIO_MMCXFR_CLKDIV   SDIO_CLKCTL_DIV(5)
#define BOARD_SDIO_SDXFR_CLKDIV    SDIO_CLKCTL_DIV(4)
#define BOARD_SDIO_SDXFR_HS_CLKDIV SDIO_CLKCTL_DIV(2)

/* I2S5 (SPI5 in I2S mode) on the headers, alternate function 5: CK on
 * PG13 (JP11-18), SD on PG14 (JP11-19) and WS on PG8 (JP10-22).  None of
 * them is shared with SDIO1.
 *
 * The kernel clock is PLL1Q (200 MHz, BOARD_SPI5_CLKSEL = 1), divided by
 * DIV * 2 + OF to give CK = 32 x Fs for 16-bit samples (64 x Fs, on 32-bit
 * channels, below 16 kHz where the divider would pass 511):
 *
 *   Fs (Hz)  divider  Fs made (Hz)
 *    8000      391      7992.3   (32-bit channels)
 *   16000      391     15984.7
 *   44100      142     44014.1
 *   48000      130     48076.9
 */

#define GPIO_I2S5_CK             GPIO_I2S5_CK_PG13
#define GPIO_I2S5_SD             GPIO_I2S5_SD_PG14
#define GPIO_I2S5_WS             GPIO_I2S5_WS_PG8

#define BOARD_SPI5_CLKSEL        1          /* CK_PLL1Q */
#define BOARD_SPI5_FREQUENCY     (BOARD_HXTAL_FREQUENCY / BOARD_PLL1_PSC * \
                                  BOARD_PLL1_N / BOARD_PLL1_Q)

/* OSPI0 on OSPIM port 0, for an external quad SPI NOR flash wired to the
 * headers: SCK on PF10 (AF9), CSN on PG6 (AF10) and IO0..IO3 on PF8, PF9,
 * PF7 and PF6 (AF10).
 */

#define GPIO_OSPI0_SCK           GPIO_OSPIM_P0_SCK_PF10
#define GPIO_OSPI0_CSN           GPIO_OSPIM_P0_CSN_PG6
#define GPIO_OSPI0_IO0           GPIO_OSPIM_P0_IO0_PF8
#define GPIO_OSPI0_IO1           GPIO_OSPIM_P0_IO1_PF9
#define GPIO_OSPI0_IO2           GPIO_OSPIM_P0_IO2_PF7
#define GPIO_OSPI0_IO3           GPIO_OSPIM_P0_IO3_PF6

#endif /* __BOARDS_ARM_GD32H7_GD32H759I_START_INCLUDE_BOARD_H */
