/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/include/board.h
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

#ifndef __BOARDS_ARM_GD32H7_GD32H779I_EVAL_INCLUDE_BOARD_H
#define __BOARDS_ARM_GD32H7_GD32H779I_EVAL_INCLUDE_BOARD_H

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

/* The GD32H779I-EVAL has a 25 MHz crystal on HXTAL and a 32.768 kHz
 * crystal on LXTAL (schematic V1.0).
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
 * firmware library (system_gd32h77x_78x.c).
 */

#define BOARD_PLL0_PSC           5
#define BOARD_PLL0_N             120
#define BOARD_PLL0_P             1
#define BOARD_PLL0_Q             2
#define BOARD_PLL0_R             2

#define BOARD_SYSCLK_FREQUENCY   600000000ul

/* PLL1, only for the USBHS1: 25 MHz / 5 = 5 MHz VCO input, x 96 = 480 MHz
 * VCO, PLL1P = PLL1R = 240 MHz, PLL1Q = 48 MHz.
 */

#ifdef CONFIG_GD32H7_USBHS1
#  define BOARD_PLL1_PSC         5
#  define BOARD_PLL1_N           96
#  define BOARD_PLL1_P           2
#  define BOARD_PLL1_Q           10
#  define BOARD_PLL1_R           2
#endif

/* PLL2, for the pixel clock of the LCD: 25 MHz / 5 = 5 MHz VCO input,
 * x 72 = 360 MHz VCO, PLL2P = PLL2Q = PLL2R = 72 MHz.
 *
 * Without the LCD, PLL2P is the kernel clock of I2S1 (CS4344 on J2) and of
 * SAI1 (CS4344 on J3) and, through CK_SAI0, the source of the HPDF clock
 * output (microphones U11 and U12): 25 MHz / 11 = 2.27 MHz VCO input,
 * x 119 = 270.45 MHz VCO, PLL2P = 135.23 MHz.  The I2S divides it by
 * 256 * (DIV * 2 + OF) and the SAI by 256 * MDIV (512 * MDIV below
 * 8.4 kHz), which gives 48 kHz, 16 kHz and 8 kHz within 0.05 % and
 * 44.1 kHz and 22.05 kHz within 0.2 %.  CK_PLL0Q (300 MHz) would be 1.7 %
 * off at 48 kHz.
 */

#if defined(CONFIG_GD32H7_TLI)
#  define BOARD_PLL2_PSC         5
#  define BOARD_PLL2_N           72
#  define BOARD_PLL2_P           5
#  define BOARD_PLL2_Q           5
#  define BOARD_PLL2_R           5
#elif defined(CONFIG_GD32H7_I2S1) || defined(CONFIG_GD32H7_SAI1) || \
      defined(CONFIG_GD32H7_HPDF)
#  define BOARD_PLL2_PSC         11
#  define BOARD_PLL2_N           119
#  define BOARD_PLL2_P           2
#  define BOARD_PLL2_Q           2
#  define BOARD_PLL2_R           2

#  define BOARD_SPI1_CLKSEL      2          /* CK_PLL2P */
#  define BOARD_SPI1_FREQUENCY   (BOARD_HXTAL_FREQUENCY / BOARD_PLL2_PSC * \
                                  BOARD_PLL2_N / BOARD_PLL2_P)

#  define BOARD_SAI0_CLKSEL      2          /* CK_PLL2P */
#  define BOARD_SAI0_FREQUENCY   BOARD_SPI1_FREQUENCY

#  define BOARD_SAI1_CLKSEL      2          /* CK_PLL2P */
#  define BOARD_SAI1_FREQUENCY   BOARD_SPI1_FREQUENCY
#endif

/* PLLUSBHS0 (USBHS0 PHY clock): 25 MHz / 5 = 5 MHz, x 96 = 480 MHz.
 * USBHS0 48 MHz clock = 480 MHz / 10.  The USB0 connector (CN2) is wired to
 * PA11 (DM) and PA12 (DP), without jumpers.
 */

#define BOARD_PLLUSBHS0_PREDV    5
#define BOARD_PLLUSBHS0_MF       96
#define BOARD_USBHS0_DV          10

/* USBHS1 48 MHz clock = PLL1Q.  The USB1 connector (CN3) is wired to PB14
 * (DM) and, with JP56 in the position 2-3, to PB15 (DP).
 */

#define BOARD_USBHS1_PSC         1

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
 * and at twice the APB clock otherwise.  APB1 = AHB / 2 and APB2 = AHB / 1
 * here, so the timers of both run at CK_AHB = 300 MHz.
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

/* LED definitions **********************************************************/

/* LED1 is on PE2 and LED2 on PH7, lit when the pin is high.  LED2 needs
 * JP19 in the position 1-2: the pin is also the I2C2 SCL line, so LED2 is
 * not available when CONFIG_GD32H7_I2C2 is selected.
 *
 * If CONFIG_ARCH_LEDS is not defined, the user can control the LEDs in any
 * way.  The following definitions are used to access individual LEDs.
 */

/* LED index values for use with board_userled() */

#define BOARD_LED1               0
#ifdef CONFIG_GD32H7_I2C2
#  define BOARD_NLEDS            1
#else
#  define BOARD_LED2             1
#  define BOARD_NLEDS            2
#endif

/* LED bits for use with board_userled_all() */

#define BOARD_LED1_BIT           (1 << BOARD_LED1)
#ifndef CONFIG_GD32H7_I2C2
#  define BOARD_LED2_BIT         (1 << BOARD_LED2)
#endif

/* If CONFIG_ARCH_LEDS is defined, the LEDs show the state of NuttX:
 *
 *   SYMBOL              Meaning                  LED1 LED2
 *   ------------------- ------------------------ ---- -----
 *   LED_STARTED         NuttX has been started   OFF  OFF
 *   LED_HEAPALLOCATE    Heap has been allocated  OFF  OFF
 *   LED_IRQSENABLED     Interrupts enabled       OFF  OFF
 *   LED_STACKCREATED    Idle stack created       ON   OFF
 *   LED_INIRQ           In an interrupt          (no change)
 *   LED_SIGNAL          In a signal handler      (no change)
 *   LED_ASSERTION       An assertion failed      (nc) ON
 *   LED_PANIC           The system has crashed   (nc) FLASH
 *   LED_IDLE            MCU is idle              (no change)
 *
 * With CONFIG_GD32H7_I2C2 only LED1 is used.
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

/* Three keys, each with an external resistor and one EXTI line:
 *
 *   K2 Wakeup  PA0   high when pressed, EXTI line 0 (JP26 2-3)
 *   K3 Tamper  PC13  low when pressed, EXTI line 13
 *   K4 User    PF8   low when pressed, EXTI line 8 (JP61 2-3)
 *
 * PA0 is also the chip select of the SPI flash, so K2 is not available when
 * CONFIG_GD32H7_SPI5 is selected.  PF8 is also the SDRAM data line D26: the
 * User key is not available when CONFIG_GD32H7_EXMC_SDRAM is selected.
 */

#ifdef CONFIG_GD32H7_SPI5
#  define BUTTON_TAMPER          0
#  ifndef CONFIG_GD32H7_EXMC_SDRAM
#    define BUTTON_USER          1
#    define NUM_BUTTONS          2
#  else
#    define NUM_BUTTONS          1
#  endif
#else
#  define BUTTON_WAKEUP          0
#  define BUTTON_TAMPER          1
#  ifndef CONFIG_GD32H7_EXMC_SDRAM
#    define BUTTON_USER          2
#    define NUM_BUTTONS          3
#  else
#    define NUM_BUTTONS          2
#  endif

#  define BUTTON_WAKEUP_BIT      (1 << BUTTON_WAKEUP)
#endif

#define BUTTON_TAMPER_BIT        (1 << BUTTON_TAMPER)
#ifndef CONFIG_GD32H7_EXMC_SDRAM
#  define BUTTON_USER_BIT        (1 << BUTTON_USER)
#endif

/* Alternate function pin selections ****************************************/

/* USART0 (console): PA9 (TX) and PA10 (RX), alternate function 7, wired to
 * the CH340E USB to serial bridge on the CN4 connector through JP36 (pin 2
 * to JP37) and JP22 (2-3).
 *
 * PA9 is also the LCD data line R5: with the LCD the console is on the USB
 * device port (CN2).
 */

#define GPIO_USART0_TX           GPIO_USART0_TX_PA9
#define GPIO_USART0_RX           GPIO_USART0_RX_PA10

/* UART6 (/dev/ttyS1): PA15 (TX, alternate function 11) and PB3 (RX,
 * alternate function 11), on the extension header JP10 (pins 7 and 27).
 * The esphosted-uart configuration wires the Wi-Fi co-processor here.
 * Both are JTAG pins (JTDI and JTDO, unused with SWD), and PA15 is also the
 * LCD data line R3: this UART cannot be used together with the LCD.
 */

#define GPIO_UART6_TX            GPIO_UART6_TX_PA15
#define GPIO_UART6_RX            GPIO_UART6_RX_PB3

/* I2C2 (/dev/i2c2): PH7 (SCL) and PH8 (SDA), alternate function 4, with
 * 4.7 kOhm pull-ups on the board.  JP19 and JP65 must be in the position
 * 2-3: the pins are shared with LED2 and with the SDRAM data line D16.  The
 * bus has an AT24C02C EEPROM at 0x50.
 */

#define GPIO_I2C2_SCL            GPIO_I2C2_SCL_PH7
#define GPIO_I2C2_SDA            GPIO_I2C2_SDA_PH8

/* SDIO0 (/dev/mmcsd0): micro SD socket JP15 on a 4-bit bus, alternate
 * function 12, with 10 kOhm pull-ups on CMD and D0-D3 on the board.  The
 * card detect contact of the socket is not connected.  The pins are shared
 * with the LCD, the camera, the SDRAM and the Ethernet:
 *
 *   CK   PC12  JP38 pin 2 to JP44
 *   CMD  PD2   JP43 pin 2 to JP45
 *   D0   PC8   JP21 2-3
 *   D1   PC9   JP20 2-3
 *   D2   PC10  JP40 2-3
 *   D3   PC11  JP64 2-3
 *
 * CK_SDIO is PLL0Q (300 MHz, BOARD_SDIO_CLKSEL = 0) and
 * SDIO_CLK = CK_SDIO / (2 * DIV).  Each DIV is the smallest one that keeps
 * SDIO_CLK at or below its limit, so the dividers follow PLL0Q:
 *
 *   DIV 375  400 kHz   card identification (limit 400 kHz)
 *   DIV 8    18.75 MHz MMC transfers (20 MHz)
 *   DIV 6    25 MHz    SD default speed (25 MHz)
 *   DIV 3    50 MHz    SD high speed (50 MHz)
 */

#define GPIO_SDIO0_CK            GPIO_SDIO0_CK_PC12
#define GPIO_SDIO0_CMD           GPIO_SDIO0_CMD_PD2
#define GPIO_SDIO0_D0            GPIO_SDIO0_D0_PC8
#define GPIO_SDIO0_D1            GPIO_SDIO0_D1_PC9
#define GPIO_SDIO0_D2            GPIO_SDIO0_D2_PC10
#define GPIO_SDIO0_D3            GPIO_SDIO0_D3_PC11

#define BOARD_SDIO_CLKSEL        0          /* CK_PLL0Q */
#define BOARD_SDIO_FREQUENCY     (BOARD_HXTAL_FREQUENCY / BOARD_PLL0_PSC * \
                                  BOARD_PLL0_N / BOARD_PLL0_Q)

#define BOARD_SDIO_DIV(f)        ((BOARD_SDIO_FREQUENCY + 2 * (f) - 1) / \
                                  (2 * (f)))

#define BOARD_SDIO_INIT_CLKDIV     SDIO_CLKCTL_DIV(BOARD_SDIO_DIV(400000))
#define BOARD_SDIO_MMCXFR_CLKDIV   SDIO_CLKCTL_DIV(BOARD_SDIO_DIV(20000000))
#define BOARD_SDIO_SDXFR_CLKDIV    SDIO_CLKCTL_DIV(BOARD_SDIO_DIV(25000000))
#define BOARD_SDIO_SDXFR_HS_CLKDIV SDIO_CLKCTL_DIV(BOARD_SDIO_DIV(50000000))

/* OSPI0 on OSPIM port 0: GD25X512ME octal NOR flash, 64 MB.  The pins are
 * shared with the LCD, the camera and the Ethernet:
 *
 *   CSN     PB6   JP69 2-3
 *   SCK     PA3
 *   IO0-IO3 PD11, PD12, PB13, PD13
 *   IO4     PD4   JP73 2-3
 *   IO5     PD5   JP75 2-3
 *   IO6     PD6   JP41 2-3
 *   IO7     PD7
 *   RESET#  PC5   JP72 2-3
 *
 * DQS (PB2) is not used: the driver has no double transfer rate.
 */

#define GPIO_OSPI0_SCK           GPIO_OSPIM_P0_SCK_PA3
#define GPIO_OSPI0_CSN           GPIO_OSPIM_P0_CSN_PB6
#define GPIO_OSPI0_IO0           GPIO_OSPIM_P0_IO0_PD11
#define GPIO_OSPI0_IO1           GPIO_OSPIM_P0_IO1_PD12
#define GPIO_OSPI0_IO2           GPIO_OSPIM_P0_IO2_PB13
#define GPIO_OSPI0_IO3           GPIO_OSPIM_P0_IO3_PD13
#define GPIO_OSPI0_IO4           GPIO_OSPIM_P0_IO4_PD4
#define GPIO_OSPI0_IO5           GPIO_OSPIM_P0_IO5_PD5
#define GPIO_OSPI0_IO6           GPIO_OSPIM_P0_IO6_PD6
#define GPIO_OSPI0_IO7           GPIO_OSPIM_P0_IO7_PD7

/* Camera on JP27: 8-bit bus on the DCI, with the control bus on I2C2.  The
 * input clock of the module is on PH6 (TIMER0 CH0, JP18 1-2), 300 MHz / 13 =
 * 23.08 MHz.  Pins and jumpers:
 *
 *   D0      PC6   JP77 2-3      D6      PE5
 *   D1      PA10  JP22 1-2      D7      PE6
 *   D2      PC8   JP21 1-2      PIXCLK  PE3
 *   D3      PC9   JP20 1-2      VSYNC   PB7
 *   D4      PH14  JP58 pin 2 to JP70    HSYNC   PA4
 *   D5      PB6   JP69 1-2
 *
 * PH14 and the I2C2 SDA line (PH8) are also data lines of the SDRAM: with
 * the camera the SDRAM bus is 16 bits wide.
 */

#define GPIO_TIMER0_CH0OUT       GPIO_TIMER0_CH0_PH6

#define BOARD_CAMERA_XCLK        23000000   /* Requested frequency in Hz */

/* Data on the rising edge of PIXCLK, HSYNC and VSYNC low in the blanking */

#define BOARD_DCI_POLARITY       DCI_CTL_CKS

#define BOARD_DCI_GPIOS \
  GPIO_DCI_PIXCLK_PE3, GPIO_DCI_VSYNC_PB7, GPIO_DCI_HSYNC_PA4, \
  GPIO_DCI_D0_PC6, GPIO_DCI_D1_PA10, GPIO_DCI_D2_PC8, GPIO_DCI_D3_PC9, \
  GPIO_DCI_D4_PH14, GPIO_DCI_D5_PB6, GPIO_DCI_D6_PE5, GPIO_DCI_D7_PE6

/* CAN0 to CAN2 (can0 to can2), each one with a MCP2562FD transceiver and a
 * 120 ohm termination (schematic V1.0, page 11):
 *
 *   CAN0  TX PH13 (JP57 1-2), RX PH14 (JP58 1-2), on JP13
 *   CAN1  TX PB4 (JP3 2-3),   RX PB5 (JP46 2-3),  on JP12
 *   CAN2  TX PF7 (JP60 2-3),  RX PF6 (JP59 2-3),  on JP14
 */

#define GPIO_CAN0_TX             GPIO_CAN0_TX_PH13
#define GPIO_CAN0_RX             GPIO_CAN0_RX_PH14
#define GPIO_CAN1_TX             GPIO_CAN1_TX_PB4
#define GPIO_CAN1_RX             GPIO_CAN1_RX_PB5
#define GPIO_CAN2_TX             GPIO_CAN2_TX_PF7
#define GPIO_CAN2_RX             GPIO_CAN2_RX_PF6

/* ENET0 and ENET1 (eth0 and eth1), each one with a DP83848 PHY in RMII mode
 * (schematic V1.0, page 6), PHY address 1 and 2.  The 50 MHz reference
 * clock of each PHY comes from its own oscillator (Y4, Y5: JP67, JP68 in
 * 2-3), or from CKOUT0 on PA8 (JP67, JP68 in 1-2 and JP42 in 2-3).
 *
 *   ENET0  REF_CLK PA1 (JP33 2-3), MDIO PA2 (JP29 2-3),
 *          CRS_DV PA7 (JP55 2-3), TX_EN PB11, TXD0 PB12,
 *          TXD1 PG12 (JP24 2-3), MDC PC1 (JP52 2-3),
 *          RXD0 PC4 (JP28 2-3), RXD1 PC5 (JP72 1-2)
 *   ENET1  REF_CLK PC12 (JP38 2-3), MDIO PC6 (JP77 1-2),
 *          CRS_DV PD2 (JP43 2-3), TX_EN PC7 (JP53 2-3),
 *          TXD0 PG13 (JP25 2-3), TXD1 PG14 (JP23 2-3),
 *          MDC PG6 (JP39 2-3), RXD0 PD4 (JP73 1-2), RXD1 PD5 (JP75 1-2)
 */

#define GPIO_ENET0_RMII_REF_CLK  GPIO_ENET0_RMII_REF_CLK_PA1
#define GPIO_ENET0_MDIO          GPIO_ENET0_MDIO_PA2
#define GPIO_ENET0_RMII_CRS_DV   GPIO_ENET0_RMII_CRS_DV_PA7
#define GPIO_ENET0_RMII_TX_EN    GPIO_ENET0_RMII_TX_EN_PB11
#define GPIO_ENET0_RMII_TXD0     GPIO_ENET0_RMII_TXD0_PB12
#define GPIO_ENET0_RMII_TXD1     GPIO_ENET0_RMII_TXD1_PG12
#define GPIO_ENET0_MDC           GPIO_ENET0_MDC_PC1
#define GPIO_ENET0_RMII_RXD0     GPIO_ENET0_RMII_RXD0_PC4
#define GPIO_ENET0_RMII_RXD1     GPIO_ENET0_RMII_RXD1_PC5

#define GPIO_ENET1_RMII_REF_CLK  GPIO_ENET1_RMII_REF_CLK_PC12
#define GPIO_ENET1_MDIO          GPIO_ENET1_MDIO_PC6
#define GPIO_ENET1_RMII_CRS_DV   GPIO_ENET1_RMII_CRS_DV_PD2
#define GPIO_ENET1_RMII_TX_EN    GPIO_ENET1_RMII_TX_EN_PC7
#define GPIO_ENET1_RMII_TXD0     GPIO_ENET1_RMII_TXD0_PG13
#define GPIO_ENET1_RMII_TXD1     GPIO_ENET1_RMII_TXD1_PG14
#define GPIO_ENET1_MDC           GPIO_ENET1_MDC_PG6
#define GPIO_ENET1_RMII_RXD0     GPIO_ENET1_RMII_RXD0_PD4
#define GPIO_ENET1_RMII_RXD1     GPIO_ENET1_RMII_RXD1_PD5

/* CKOUT0 = PLL0P (600 MHz) / 12 = 50 MHz, with
 * CONFIG_GD32H7_ENET_CKOUT0 (RCU_CFG2: CKOUT0SEL 3 = CK_PLL0P).  The
 * divider follows PLL0P; it has 4 bits.
 */

#define GPIO_CKOUT0              GPIO_CKOUT0_PA8
#define BOARD_CKOUT0_SEL         3
#define BOARD_CKOUT0_DIV         (BOARD_HXTAL_FREQUENCY / BOARD_PLL0_PSC * \
                                  BOARD_PLL0_N / BOARD_PLL0_P / 50000000)

#if defined(CONFIG_GD32H7_ENET_CKOUT0) && \
    (BOARD_CKOUT0_DIV > 15 || \
     BOARD_CKOUT0_DIV * 50000000 != BOARD_HXTAL_FREQUENCY / BOARD_PLL0_PSC * \
                                    BOARD_PLL0_N / BOARD_PLL0_P)
#  error "PLL0P is not a multiple of 50 MHz that CKOUT0 can divide"
#endif

/* SDRAM: IS42S32800G, 32 MB (4 banks x 4096 rows x 512 columns x 32 bits)
 * on the EXMC device 0, speed grade -6 (166 MHz).  JP56 and JP59 to JP66
 * must be in the position 1-2, and JP57 and JP58 in 2-3: the pins are shared
 * with the CAN, the USBHS1, the SAI1, the I2S1, the I2C2 SDA line (PH8), the
 * SDIO0 D3 line (PC11) and the User key (PF8).
 *
 * With the camera only the low half of the data bus is used: 16 MB.
 *
 * SDCLK = CK_EXMC / 2 = CK_AHB / 2 = 150 MHz (6.67 ns).  The write recovery
 * is RASD - RCD, so that a row closed right after a single write was open
 * for tRAS.
 *
 * The burst read (EXMC_SDCTL_BRSTRD) stays off.  With it, a DMA master
 * that reads the SDRAM while another master reads it with bursts (the TLI,
 * the MDMA) gets words of a neighbouring address.  With it off, 8-bit
 * reads of a row may still leave data that the next 64-bit burst read of
 * that row (a D-cache line fill) returns as its first word: see the EXMC
 * SDRAM section of the GD32H7 documentation.
 */

#define BOARD_EXMC_CLKSEL        0          /* CK_AHB */
#define BOARD_EXMC_FREQUENCY     BOARD_HCLK_FREQUENCY

#define BOARD_SDRAM_FREQUENCY    (BOARD_EXMC_FREQUENCY / 2)

/* The speed grade -6 runs up to 166 MHz: a faster AHB (a GD32H789 at
 * 700 MHz, for example) needs another EXMC clock.
 */

#if defined(CONFIG_GD32H7_EXMC_SDRAM) && BOARD_SDRAM_FREQUENCY > 166000000
#  error "SDCLK above the 166 MHz of the IS42S32800G-6"
#endif

#ifdef CONFIG_GD32H7_DCI
#  define BOARD_SDRAM_SIZE       (16 * 1024 * 1024)
#  define BOARD_SDRAM_SDW        EXMC_SDCTL_SDW_16BIT
#else
#  define BOARD_SDRAM_SIZE       (32 * 1024 * 1024)
#  define BOARD_SDRAM_SDW        EXMC_SDCTL_SDW_32BIT
#endif

#define BOARD_SDRAM_SDCTL \
  (EXMC_SDCTL_CAW(9) | EXMC_SDCTL_RAW(12) | BOARD_SDRAM_SDW | \
   EXMC_SDCTL_NBK_4 | EXMC_SDCTL_CL(3) | EXMC_SDCTL_SDCLK_DIV2 | \
   EXMC_SDCTL_PIPED(2))

#define BOARD_SDRAM_SDTCFG \
  (EXMC_SDTCFG_LMRD(2) |            /* tMRD 2 cycles */ \
   EXMC_SDTCFG_XSRD(11) |           /* tXSR 67 ns */ \
   EXMC_SDTCFG_RASD(7) |            /* tRAS 42 ns */ \
   EXMC_SDTCFG_ARFD(9) |            /* tRC 60 ns */ \
   EXMC_SDTCFG_WRD(4) |             /* tWR 2 cycles */ \
   EXMC_SDTCFG_RPD(3) |             /* tRP 18 ns */ \
   EXMC_SDTCFG_RCD(3))              /* tRCD 18 ns */

#define BOARD_SDRAM_MODEREG \
  (SDRAM_MODEREG_BL1 | SDRAM_MODEREG_SEQUENTIAL | SDRAM_MODEREG_CL(3) | \
   SDRAM_MODEREG_WRITE_SINGLE)

#define BOARD_SDRAM_REFRESH_MS   64
#define BOARD_SDRAM_REFRESH_ROWS 4096

#define BOARD_SDRAM_GPIOS_16BIT \
  GPIO_EXMC_A0_PF0, GPIO_EXMC_A1_PF1, GPIO_EXMC_A2_PF2, GPIO_EXMC_A3_PF3, \
  GPIO_EXMC_A4_PF4, GPIO_EXMC_A5_PF5, GPIO_EXMC_A6_PF12, \
  GPIO_EXMC_A7_PF13, GPIO_EXMC_A8_PF14, GPIO_EXMC_A9_PF15, \
  GPIO_EXMC_A10_PG0, GPIO_EXMC_A11_PG1, GPIO_EXMC_BA0_PG4, \
  GPIO_EXMC_BA1_PG5, GPIO_EXMC_D0_PD14, GPIO_EXMC_D1_PD15, \
  GPIO_EXMC_D2_PD0, GPIO_EXMC_D3_PD1, GPIO_EXMC_D4_PE7, GPIO_EXMC_D5_PE8, \
  GPIO_EXMC_D6_PE9, GPIO_EXMC_D7_PE10, GPIO_EXMC_D8_PE11, \
  GPIO_EXMC_D9_PE12, GPIO_EXMC_D10_PE13, GPIO_EXMC_D11_PB15, \
  GPIO_EXMC_D12_PC0, GPIO_EXMC_D13_PD8, GPIO_EXMC_D14_PD9, \
  GPIO_EXMC_D15_PD10, GPIO_EXMC_NBL0_PE0, GPIO_EXMC_NBL1_PE1, \
  GPIO_EXMC_SDCLK_PG8, GPIO_EXMC_SDCKE0_PC3, GPIO_EXMC_SDNE0_PC2, \
  GPIO_EXMC_SDNRAS_PF11, GPIO_EXMC_SDNCAS_PG15, GPIO_EXMC_SDNWE_PH5

#define BOARD_SDRAM_GPIOS_HIGH \
  GPIO_EXMC_D16_PH8, GPIO_EXMC_D17_PH9, GPIO_EXMC_D18_PH10, \
  GPIO_EXMC_D19_PH11, GPIO_EXMC_D20_PH12, GPIO_EXMC_D21_PH13, \
  GPIO_EXMC_D22_PH14, GPIO_EXMC_D23_PH15, GPIO_EXMC_D24_PF6, \
  GPIO_EXMC_D25_PF7, GPIO_EXMC_D26_PF8, GPIO_EXMC_D27_PF9, \
  GPIO_EXMC_D28_PG7, GPIO_EXMC_D29_PG11, GPIO_EXMC_D30_PG9, \
  GPIO_EXMC_D31_PG10, GPIO_EXMC_NBL2_PC11, GPIO_EXMC_NBL3_PH4

#ifdef CONFIG_GD32H7_DCI
#  define BOARD_SDRAM_GPIOS      BOARD_SDRAM_GPIOS_16BIT
#else
#  define BOARD_SDRAM_GPIOS      BOARD_SDRAM_GPIOS_16BIT, \
                                 BOARD_SDRAM_GPIOS_HIGH
#endif

/* LCD on JP30: 480 x 272 panel with a 24-bit RGB interface on the TLI.
 * JP28, JP31 to JP36, JP38 to JP43 and JP46 to JP55 must be in the position
 * 1-2.  The pins do not collide with the 32-bit SDRAM.
 *
 * Pixel clock = CK_PLL2R / 8 = 9 MHz: 60 frames per second with the
 * 525 x 286 total size.  HSYNC, VSYNC and DE are active low in the TLI.
 */

#define BOARD_TLI_PLL2RDIV       2          /* CK_PLL2R / 8 */

#define BOARD_TLI_WIDTH          480
#define BOARD_TLI_HEIGHT         272
#define BOARD_TLI_HSYNC          41
#define BOARD_TLI_HBP            2
#define BOARD_TLI_HFP            2
#define BOARD_TLI_VSYNC          10
#define BOARD_TLI_VBP            2
#define BOARD_TLI_VFP            2
#define BOARD_TLI_POLARITY       0

#define BOARD_TLI_GPIOS \
  GPIO_TLI_PIXCLK_PE14, GPIO_TLI_HSYNC_PE15, GPIO_TLI_VSYNC_PA7, \
  GPIO_TLI_DE_PF10, GPIO_TLI_R0_PH2, GPIO_TLI_R1_PH3, GPIO_TLI_R2_PA1, \
  GPIO_TLI_R3_PA15, GPIO_TLI_R4_PA5, GPIO_TLI_R5_PA9, GPIO_TLI_R6_PC12, \
  GPIO_TLI_R7_PG6, GPIO_TLI_G0_PB1, GPIO_TLI_G1_PB0, GPIO_TLI_G2_PA6, \
  GPIO_TLI_G3_PG2, GPIO_TLI_G4_PB10, GPIO_TLI_G5_PC1, GPIO_TLI_G6_PC7, \
  GPIO_TLI_G7_PD3, GPIO_TLI_B0_PE4, GPIO_TLI_B1_PC10, GPIO_TLI_B2_PD6, \
  GPIO_TLI_B3_PA8, GPIO_TLI_B4_PD2, GPIO_TLI_B5_PB5, GPIO_TLI_B6_PB8, \
  GPIO_TLI_B7_PB9

/* ADC1 input IN19 on PA5 (/dev/adc1), on the extension header JP8 (pin
 * 11).  PA5 is also DAC0 OUT1 and TLI R4.  The ADC2 inputs PC2_C and
 * PC3_C are dedicated analog pads with no GPIO setting.
 */

#define GPIO_ADC1_IN19           (GPIO_CFG_MODE_ANALOG | GPIO_CFG_PORT_A | \
                                  GPIO_CFG_PIN_5)

/* SPI5: SCK on PG13, MISO on PG12 and MOSI on PG14, alternate function 5,
 * wired to a GD25Q16 flash (2 MiB).  JP23, JP24, JP25 and JP26 must be in
 * the position 1-2: the pins are shared with the Ethernet PHYs and with the
 * Wakeup key.  The chip select is the GPIO PA0, see gd32h779i-eval.h.
 *
 * The kernel clock is CK_APB2 (300 MHz), the default of the driver.
 */

#define GPIO_SPI5_SCK            GPIO_SPI5_SCK_PG13
#define GPIO_SPI5_MISO           GPIO_SPI5_MISO_PG12
#define GPIO_SPI5_MOSI           GPIO_SPI5_MOSI_PG14

/* I2S1 (SPI1 in I2S mode), alternate function 5, to the CS4344 DAC (U13)
 * of the headphone jack J2: CK on PD3 (JP54 in 2-3), WS on PB9 (JP47 in
 * 2-3), SD on PC3 (JP66 in 2-3) and MCK on PC6 (the jumper of JP77
 * removed and a wire from the pin 2 of JP77 to JP78).  The CS4344 takes
 * the MSB-justified standard (CONFIG_GD32H7_I2S1_MSB).
 */

#define GPIO_I2S1_CK             GPIO_I2S1_CK_PD3
#define GPIO_I2S1_WS             GPIO_I2S1_WS_PB9
#define GPIO_I2S1_SD             GPIO_I2S1_SD_PC3
#define GPIO_I2S1_MCK            GPIO_I2S1_MCK_PC6

/* HPDF, alternate function 6, to the PDM microphones U11 and U12 (JP48
 * and JP49 in 2-3): CKOUT on PB0 and their shared data line on PB1, the
 * input of channel 1 (CONFIG_GD32H7_HPDF_CHANNEL).
 */

#define GPIO_HPDF_CKOUT          GPIO_HPDF_CKOUT_PB0
#define GPIO_HPDF_DATAIN         GPIO_HPDF_DATAIN1_PB1

/* SAI1 audio block 1, alternate function 10, to the CS4344 DAC (U14) of
 * the headphone jack J3: SCK on PH2 (JP31 in 2-3), MCLK on PH3 (JP32 in
 * 2-3), FS on PG9 (JP62 in 2-3) and SD on PG10 (JP63 in 2-3).  The pins
 * are shared with the LCD (R0 and R1) and the SDRAM (D30 and D31).  The
 * CS4344 takes the MSB-justified standard (CONFIG_GD32H7_SAI1_MSB).
 */

#define BOARD_SAI1_BLOCK         1
#define GPIO_SAI1_SCK            GPIO_SAI1_SCK1_PH2
#define GPIO_SAI1_FS             GPIO_SAI1_FS1_PG9
#define GPIO_SAI1_SD             GPIO_SAI1_SD1_PG10
#define GPIO_SAI1_MCLK           GPIO_SAI1_MCLK1_PH3

/* Pins of the drivers that the board does not wire (configuration
 * drivers).  Each one takes pins of a block that the configuration leaves
 * off, with the same jumpers as that block:
 *
 *   GPSI    PIXCLK PE3, D0 PC6, D1 PC7, D2 PC8, D3 PC9, D4 PH14, D5 PD3,
 *           D6 PE5 and D7 PE6, without the GPSI_DE and GPSI_RDY handshake
 *           pins.  Not D1 on PA10 and D5 on PB6 as the camera: they are
 *           the console RX and the OSPI0 CSN.
 *   MDIO    slave on the management pins of ENET0: MDC PC1, MDIO PA2.  The
 *           DP83848 PHY of ENET0 stays on the bus at address 1.
 *   RSPDIF  input RSPDIF_CH1 on PG12, the ENET0 TXD1 pin
 *   EDOUT   A on PH7 and B on PH8: the I2C2 pins, also LED2 (the
 *           configuration has no user LEDs) and the SDRAM data line D16
 */

#ifdef CONFIG_GD32H7_GPSI
#  define BOARD_GPSI_GPIOS \
  GPIO_DCI_PIXCLK_PE3, GPIO_DCI_D0_PC6, GPIO_DCI_D1_PC7, GPIO_DCI_D2_PC8, \
  GPIO_DCI_D3_PC9, GPIO_DCI_D4_PH14, GPIO_DCI_D5_PD3, GPIO_DCI_D6_PE5, \
  GPIO_DCI_D7_PE6
#endif

#ifdef CONFIG_GD32H7_MDIO
#  define GPIO_MDIO_MDC          GPIO_MDIO_MDC_PC1
#  define GPIO_MDIO_MDIO         GPIO_MDIO_MDIO_PA2
#endif

#ifdef CONFIG_GD32H7_RSPDIF
#  define GPIO_RSPDIF_IN         GPIO_RSPDIF_CH1_PG12
#endif

#ifdef CONFIG_GD32H7_EDOUT
#  define GPIO_EDOUT_A           GPIO_EDOUT_A_PH7
#  define GPIO_EDOUT_B           GPIO_EDOUT_B_PH8
#endif

#endif /* __BOARDS_ARM_GD32H7_GD32H779I_EVAL_INCLUDE_BOARD_H */
