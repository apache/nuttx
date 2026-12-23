/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-gui/include/board.h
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

#ifndef __BOARDS_ARM_GD32H7_GD32H759I_GUI_INCLUDE_BOARD_H
#define __BOARDS_ARM_GD32H7_GD32H759I_GUI_INCLUDE_BOARD_H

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

/* The GD32GUI-WSVGA-H759 has a 25 MHz oscillator, not a crystal, on HXTAL
 * and a 32.768 kHz crystal on LXTAL.
 */

#define BOARD_HXTAL_FREQUENCY    25000000ul
#define BOARD_HXTAL_BYPASS       1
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

/* PLL1: 25 MHz / 5 = 5 MHz VCO input, x 66 = 330 MHz VCO.
 *
 *   PLL1R = 330 MHz  CK_EXMC (SDRAM)
 *   PLL1P = PLL1Q = 165 MHz
 */

#define BOARD_PLL1_PSC           5
#define BOARD_PLL1_N             66
#define BOARD_PLL1_P             2
#define BOARD_PLL1_Q             2
#define BOARD_PLL1_R             1

/* PLL2: 25 MHz / 5 = 5 MHz VCO input, x 82 = 410 MHz VCO.
 *
 *   PLL2R = 205 MHz  divided by 4 for the pixel clock of the TLI
 *   PLL2P = PLL2Q = 205 MHz
 */

#define BOARD_PLL2_PSC           5
#define BOARD_PLL2_N             82
#define BOARD_PLL2_P             2
#define BOARD_PLL2_Q             2
#define BOARD_PLL2_R             2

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
 * GigaDevice USBHS examples.
 */

#define BOARD_PLLUSBHS0_PREDV    5
#define BOARD_PLLUSBHS0_MF       96
#define BOARD_USBHS0_DV          10

/* SDRAM: 32 MB (4 banks x 8192 rows x 512 columns x 16 bits) on the EXMC
 * device 0, speed grade -6 (166 MHz).
 *
 * SDCLK = CK_EXMC / 2 = 165 MHz (6.06 ns).  The write recovery is
 * RASD - RCD, so that a row closed right after a single write was open for
 * tRAS.
 *
 * The burst read (EXMC_SDCTL_BRSTRD) stays off.  With it, while the TLI
 * reads the frame buffer, another DMA master (seen with the IDMA of the
 * SDIO) gets old data for part of the words that it reads from the SDRAM,
 * and no error is flagged.
 */

#define BOARD_EXMC_CLKSEL        2          /* CK_PLL1R */
#define BOARD_EXMC_FREQUENCY     (BOARD_HXTAL_FREQUENCY / BOARD_PLL1_PSC * \
                                  BOARD_PLL1_N / BOARD_PLL1_R)

#define BOARD_SDRAM_FREQUENCY    (BOARD_EXMC_FREQUENCY / 2)
#define BOARD_SDRAM_SIZE         (32 * 1024 * 1024)

#define BOARD_SDRAM_SDCTL \
  (EXMC_SDCTL_CAW(9) | EXMC_SDCTL_RAW(13) | EXMC_SDCTL_SDW_16BIT | \
   EXMC_SDCTL_NBK_4 | EXMC_SDCTL_CL(3) | EXMC_SDCTL_SDCLK_DIV2 | \
   EXMC_SDCTL_PIPED(2))

#define BOARD_SDRAM_SDTCFG \
  (EXMC_SDTCFG_LMRD(2) |            /* tMRD 2 cycles */ \
   EXMC_SDTCFG_XSRD(12) |           /* tXSR 72 ns */ \
   EXMC_SDTCFG_RASD(8) |            /* tRAS 42 ns */ \
   EXMC_SDTCFG_ARFD(11) |           /* tRC 60 ns */ \
   EXMC_SDTCFG_WRD(4) |             /* tWR 2 cycles */ \
   EXMC_SDTCFG_RPD(4) |             /* tRP 18 ns */ \
   EXMC_SDTCFG_RCD(4))              /* tRCD 18 ns */

#define BOARD_SDRAM_MODEREG \
  (SDRAM_MODEREG_BL1 | SDRAM_MODEREG_SEQUENTIAL | SDRAM_MODEREG_CL(3) | \
   SDRAM_MODEREG_WRITE_SINGLE)

#define BOARD_SDRAM_REFRESH_MS   64
#define BOARD_SDRAM_REFRESH_ROWS 8192

#define BOARD_SDRAM_GPIOS \
  GPIO_EXMC_A0_PF0, GPIO_EXMC_A1_PF1, GPIO_EXMC_A2_PF2, \
  GPIO_EXMC_A3_PF3, GPIO_EXMC_A4_PF4, GPIO_EXMC_A5_PF5, \
  GPIO_EXMC_A6_PF12, GPIO_EXMC_A7_PF13, GPIO_EXMC_A8_PF14, \
  GPIO_EXMC_A9_PF15, GPIO_EXMC_A10_PG0, GPIO_EXMC_A11_PG1, \
  GPIO_EXMC_A12_PG2, GPIO_EXMC_BA0_PG4, GPIO_EXMC_BA1_PG5, \
  GPIO_EXMC_D0_PD14, GPIO_EXMC_D1_PD15, GPIO_EXMC_D2_PD0, \
  GPIO_EXMC_D3_PD1, GPIO_EXMC_D4_PE7, GPIO_EXMC_D5_PE8, \
  GPIO_EXMC_D6_PE9, GPIO_EXMC_D7_PE10, GPIO_EXMC_D8_PE11, \
  GPIO_EXMC_D9_PE12, GPIO_EXMC_D10_PE13, GPIO_EXMC_D11_PE14, \
  GPIO_EXMC_D12_PE15, GPIO_EXMC_D13_PD8, GPIO_EXMC_D14_PD9, \
  GPIO_EXMC_D15_PD10, GPIO_EXMC_NBL0_PE0, GPIO_EXMC_NBL1_PE1, \
  GPIO_EXMC_SDCLK_PG8, GPIO_EXMC_SDCKE0_PC5, GPIO_EXMC_SDNE0_PC2, \
  GPIO_EXMC_SDNRAS_PF11, GPIO_EXMC_SDNCAS_PG15, GPIO_EXMC_SDNWE_PH5

/* I2C0: GT911 touch controller */

#define GPIO_I2C0_SCL            GPIO_I2C0_SCL_PB6
#define GPIO_I2C0_SDA            GPIO_I2C0_SDA_PB7

/* SDIO0: TF card socket on a 4-bit bus.  D0-D3 have pull-up resistors on
 * the board but CMD does not: CONFIG_GD32H7_SDIO0_PULLUP is needed.
 *
 * CK_SDIO is PLL0Q (300 MHz, BOARD_SDIO_CLKSEL = 0) and
 * SDIO_CLK = CK_SDIO / (2 * DIV):
 *
 *   DIV 375  400 kHz   card identification
 *   DIV 8    18.75 MHz MMC transfers
 *   DIV 6    25 MHz    SD default speed
 *   DIV 3    50 MHz    SD high speed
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

#define BOARD_SDIO_INIT_CLKDIV     SDIO_CLKCTL_DIV(375)
#define BOARD_SDIO_MMCXFR_CLKDIV   SDIO_CLKCTL_DIV(8)
#define BOARD_SDIO_SDXFR_CLKDIV    SDIO_CLKCTL_DIV(6)
#define BOARD_SDIO_SDXFR_HS_CLKDIV SDIO_CLKCTL_DIV(3)

/* OSPI0 on OSPIM port 0: GD25X512ME octal NOR flash, 64 MB.  Its DQS pin is
 * not connected, so there is no double transfer rate.
 */

#define GPIO_OSPI0_SCK           GPIO_OSPIM_P0_SCK_PB2
#define GPIO_OSPI0_CSN           GPIO_OSPIM_P0_CSN_PB10
#define GPIO_OSPI0_IO0           GPIO_OSPIM_P0_IO0_PF8
#define GPIO_OSPI0_IO1           GPIO_OSPIM_P0_IO1_PF9
#define GPIO_OSPI0_IO2           GPIO_OSPIM_P0_IO2_PF7
#define GPIO_OSPI0_IO3           GPIO_OSPIM_P0_IO3_PF6
#define GPIO_OSPI0_IO4           GPIO_OSPIM_P0_IO4_PD4
#define GPIO_OSPI0_IO5           GPIO_OSPIM_P0_IO5_PD5
#define GPIO_OSPI0_IO6           GPIO_OSPIM_P0_IO6_PD6
#define GPIO_OSPI0_IO7           GPIO_OSPIM_P0_IO7_PD7

/* LCD: 1024 x 600 panel with a 24-bit RGB interface on the TLI.
 *
 * Pixel clock = CK_PLL2R / 4 = 51.25 MHz: 60 frames per second with the
 * 1344 x 635 total size.  HSYNC, VSYNC and DE are active low in the TLI.
 */

#define BOARD_TLI_PLL2RDIV       1          /* CK_PLL2R / 4 */

#define BOARD_TLI_WIDTH          1024
#define BOARD_TLI_HEIGHT         600
#define BOARD_TLI_HSYNC          20
#define BOARD_TLI_HBP            140
#define BOARD_TLI_HFP            160
#define BOARD_TLI_VSYNC          3
#define BOARD_TLI_VBP            20
#define BOARD_TLI_VFP            12
#define BOARD_TLI_POLARITY       TLI_CTL_CLKPS

#define BOARD_TLI_GPIOS \
  GPIO_TLI_PIXCLK_PG7, GPIO_TLI_HSYNC_PC6, GPIO_TLI_VSYNC_PA4, \
  GPIO_TLI_DE_PF10, GPIO_TLI_R0_PH2, GPIO_TLI_R1_PH3, \
  GPIO_TLI_R2_PH8, GPIO_TLI_R3_PH9, GPIO_TLI_R4_PH10, \
  GPIO_TLI_R5_PH11, GPIO_TLI_R6_PH12, GPIO_TLI_R7_PG6, \
  GPIO_TLI_G0_PE5, GPIO_TLI_G1_PE6, GPIO_TLI_G2_PH13, \
  GPIO_TLI_G3_PH14, GPIO_TLI_G4_PH15, GPIO_TLI_G5_PC1, \
  GPIO_TLI_G6_PC7, GPIO_TLI_G7_PD3, GPIO_TLI_B0_PE4, \
  GPIO_TLI_B1_PG12, GPIO_TLI_B2_PG10, GPIO_TLI_B3_PG11, \
  GPIO_TLI_B4_PA10, GPIO_TLI_B5_PA3, GPIO_TLI_B6_PA15, \
  GPIO_TLI_B7_PB9

#endif /* __BOARDS_ARM_GD32H7_GD32H759I_GUI_INCLUDE_BOARD_H */
