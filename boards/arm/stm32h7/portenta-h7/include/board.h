/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/include/board.h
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

#ifndef __BOARDS_ARM_STM32H7_PORTENTA_H7_INCLUDE_BOARD_H
#define __BOARDS_ARM_STM32H7_PORTENTA_H7_INCLUDE_BOARD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
# include <stdint.h>
#endif

/* Do not include STM32 H7 header files here */

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Clocking *****************************************************************/

/* The Portenta-H7 board provides the following clock sources:
 *
 *   U18: 25MHz HSE MEMS Oscillator
 *   Y1:  32768Hz LSE crystal oscillator
 *
 * So we have these clock sources available within the STM32
 *
 *   HSI: 64 MHz RC factory-trimmed
 *   LSI: 32 KHz RC
 *   HSE: 27 MHz oscillator
 *   LSE: 32.768 kHz
 */

#define STM32_HSI_FREQUENCY     16000000ul
#define STM32_LSI_FREQUENCY     32000
#define STM32_HSE_FREQUENCY     25000000ul
#define STM32_LSE_FREQUENCY     32768

#define STM32_BOARD_USEHSE
#define STM32_HSEBYP_ENABLE

/* Main PLL Configuration.
 *
 * PLL source is HSE = 25,000,000
 *
 * When STM32_HSE_FREQUENCY / PLLM <= 2MHz VCOL must be selected.
 * VCOH otherwise.
 *
 * PLL_VCOx = (STM32_HSE_FREQUENCY / PLLM) * PLLN
 * Subject to:
 *
 *     1 <= PLLM <= 63
 *     4 <= PLLN <= 512
 *   150 MHz <= PLL_VCOL <= 420MHz
 *   192 MHz <= PLL_VCOH <= 836MHz
 *
 * SYSCLK  = PLL_VCO / PLLP
 * CPUCLK  = SYSCLK / D1CPRE
 * Subject to
 *
 *   PLLP1   = {2, 4, 6, 8, ..., 128}
 *   PLLP2,3 = {2, 3, 4, ..., 128}
 *   CPUCLK <= 480 MHz
 */

#define STM32_PLLCFG_PLLSRC   RCC_PLLCKSELR_PLLSRC_HSE

/* PLL1, wide 2 - 4 MHz input, enable DIVP, DIVQ, DIVR
 *
 *   PLL1_VCO = (25,000,000 / 5) * 160 = 800 MHz
 *
 *   PLL1P = PLL1_VCO/2  = 960 MHz / 2   = 400 MHz
 *   PLL1Q = PLL1_VCO/4  = 960 MHz / 4   = 200 MHz
 *   PLL1R = PLL1_VCO/8  = 960 MHz / 8   = 100 MHz
 */

#define STM32_PLLCFG_PLL1CFG  (RCC_PLLCFGR_PLL1VCOSEL_WIDE | \
                               RCC_PLLCFGR_PLL1RGE_2_4_MHZ | \
                               RCC_PLLCFGR_DIVP1EN |         \
                               RCC_PLLCFGR_DIVQ1EN |         \
                               RCC_PLLCFGR_DIVR1EN)
#define STM32_PLLCFG_PLL1M    RCC_PLLCKSELR_DIVM1(5)
#define STM32_PLLCFG_PLL1N    RCC_PLL1DIVR_N1(160)
#define STM32_PLLCFG_PLL1P    RCC_PLL1DIVR_P1(2)
#define STM32_PLLCFG_PLL1Q    RCC_PLL1DIVR_Q1(4)
#define STM32_PLLCFG_PLL1R    RCC_PLL1DIVR_R1(8)

#define STM32_VCO1_FREQUENCY  ((STM32_HSE_FREQUENCY / 5) * 160)
#define STM32_PLL1P_FREQUENCY (STM32_VCO1_FREQUENCY / 2)
#define STM32_PLL1Q_FREQUENCY (STM32_VCO1_FREQUENCY / 4)
#define STM32_PLL1R_FREQUENCY (STM32_VCO1_FREQUENCY / 8)

/* PLL2 */

#define STM32_PLLCFG_PLL2CFG  (RCC_PLLCFGR_PLL2VCOSEL_WIDE | \
                               RCC_PLLCFGR_PLL2RGE_2_4_MHZ | \
                               RCC_PLLCFGR_DIVP2EN | \
                               RCC_PLLCFGR_DIVR2EN)
#define STM32_PLLCFG_PLL2M       RCC_PLLCKSELR_DIVM2(5)
#define STM32_PLLCFG_PLL2N       RCC_PLL2DIVR_N2(160)
#define STM32_PLLCFG_PLL2P       RCC_PLL2DIVR_P2(2)
#define STM32_PLLCFG_PLL2Q       RCC_PLL2DIVR_Q2(4)
#define STM32_PLLCFG_PLL2R       RCC_PLL2DIVR_R2(8)

#define STM32_VCO2_FREQUENCY  ((STM32_HSE_FREQUENCY / 5) * 160)
#define STM32_PLL2P_FREQUENCY (STM32_VCO2_FREQUENCY / 2)
#define STM32_PLL2Q_FREQUENCY (STM32_VCO2_FREQUENCY / 4)
#define STM32_PLL2R_FREQUENCY (STM32_VCO2_FREQUENCY / 8)

/* PLL3 */

#define STM32_PLLCFG_PLL3CFG  0
#define STM32_PLLCFG_PLL3M    0
#define STM32_PLLCFG_PLL3N    0
#define STM32_PLLCFG_PLL3P    0
#define STM32_PLLCFG_PLL3Q    0
#define STM32_PLLCFG_PLL3R    0

#define STM32_VCO3_FREQUENCY
#define STM32_PLL3P_FREQUENCY
#define STM32_PLL3Q_FREQUENCY
#define STM32_PLL3R_FREQUENCY

/* SYSCLK = PLL1P = 400 MHz
 * M7 CPUCLK = SYSCLK / 1 = 400 MHz
 * M4 CPUCLK = HCLK / 1 = 200 MHz
 */

#define STM32_RCC_D1CFGR_D1CPRE  (RCC_D1CFGR_D1CPRE_SYSCLK)
#define STM32_SYSCLK_FREQUENCY   (STM32_PLL1P_FREQUENCY)
#ifdef CONFIG_ARCH_CHIP_STM32H7_CORTEXM7
#  define STM32_CPUCLK_FREQUENCY (STM32_SYSCLK_FREQUENCY / 1)
#else
#  define STM32_CPUCLK_FREQUENCY (STM32_HCLK_FREQUENCY / 1)
#endif

/* Configure Clock Assignments */

/* AHB clock (HCLK) is SYSCLK/2 (240 MHz max)
 * HCLK1 = HCLK2 = HCLK3 = HCLK4
 */

#define STM32_RCC_D1CFGR_HPRE   RCC_D1CFGR_HPRE_SYSCLKd2        /* HCLK  = SYSCLK / 2 */
#define STM32_ACLK_FREQUENCY    (STM32_SYSCLK_FREQUENCY / 2)    /* ACLK in D1, HCLK3 in D1 */
#define STM32_HCLK_FREQUENCY    (STM32_SYSCLK_FREQUENCY / 2)    /* HCLK in D2, HCLK4 in D3 */

/* APB1 clock (PCLK1) is HCLK/4 */

#define STM32_RCC_D2CFGR_D2PPRE1  RCC_D2CFGR_D2PPRE1_HCLKd4       /* PCLK1 = HCLK / 4 */
#define STM32_PCLK1_FREQUENCY     (STM32_HCLK_FREQUENCY/4)

/* APB2 clock (PCLK2) is HCLK/4 */

#define STM32_RCC_D2CFGR_D2PPRE2  RCC_D2CFGR_D2PPRE2_HCLKd4       /* PCLK2 = HCLK / 4 */
#define STM32_PCLK2_FREQUENCY     (STM32_HCLK_FREQUENCY/4)

/* APB3 clock (PCLK3) is HCLK/4 */

#define STM32_RCC_D1CFGR_D1PPRE   RCC_D1CFGR_D1PPRE_HCLKd4        /* PCLK3 = HCLK / 4 */
#define STM32_PCLK3_FREQUENCY     (STM32_HCLK_FREQUENCY/4)

/* APB4 clock (PCLK4) is HCLK/4 */

#define STM32_RCC_D3CFGR_D3PPRE   RCC_D3CFGR_D3PPRE_HCLKd4       /* PCLK4 = HCLK / 4 */
#define STM32_PCLK4_FREQUENCY     (STM32_HCLK_FREQUENCY/4)

/* Timer clock frequencies */

/* Timers driven from APB1 will be twice PCLK1 */

#define STM32_TIM2_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_TIM3_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_TIM4_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_TIM5_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_TIM6_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_TIM7_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_TIM12_CLKIN  (2*STM32_PCLK1_FREQUENCY)
#define STM32_TIM13_CLKIN  (2*STM32_PCLK1_FREQUENCY)
#define STM32_TIM14_CLKIN  (2*STM32_PCLK1_FREQUENCY)

/* Timers driven from APB2 will be twice PCLK2 */

#define STM32_TIM1_CLKIN   (2*STM32_PCLK2_FREQUENCY)
#define STM32_TIM8_CLKIN   (2*STM32_PCLK2_FREQUENCY)
#define STM32_TIM15_CLKIN  (2*STM32_PCLK2_FREQUENCY)
#define STM32_TIM16_CLKIN  (2*STM32_PCLK2_FREQUENCY)
#define STM32_TIM17_CLKIN  (2*STM32_PCLK2_FREQUENCY)

/* Kernel Clock Configuration
 *
 * Note: look at Table 54 in ST Manual
 */

/* I2C123 clock source - HSI */

#define STM32_RCC_D2CCIP2R_I2C123SRC RCC_D2CCIP2R_I2C123SEL_HSI

/* I2C4 clock source - HSI */

#define STM32_RCC_D3CCIPR_I2C4SRC    RCC_D3CCIPR_I2C4SEL_HSI

/* SPI123 clock source - PLL1Q */

#define STM32_RCC_D2CCIP1R_SPI123SRC RCC_D2CCIP1R_SPI123SEL_PLL1

/* SPI45 clock source - APB (PCLK2?) */

#define STM32_RCC_D2CCIP1R_SPI45SRC  RCC_D2CCIP1R_SPI45SEL_APB

/* SPI6 clock source - APB (PCLK4) */

#define STM32_RCC_D3CCIPR_SPI6SRC    RCC_D3CCIPR_SPI6SEL_PCLK4

/* USB 1 and 2 clock source - HSI48 */

#define STM32_RCC_D2CCIP2R_USBSRC    RCC_D2CCIP2R_USBSEL_HSI48

/* ADC 1 2 3 clock source - pll2_pclk */

#define STM32_RCC_D3CCIPR_ADCSRC     RCC_D3CCIPR_ADCSEL_PLL2

/* FLASH wait states
 *
 *  ------------ ---------- -----------
 *  Vcore        MAX ACLK   WAIT STATES
 *  ------------ ---------- -----------
 *  1.15-1.26 V     70 MHz    0
 *  (VOS1 level)   140 MHz    1
 *                 210 MHz    2
 *  1.05-1.15 V     55 MHz    0
 *  (VOS2 level)   110 MHz    1
 *                 165 MHz    2
 *                 220 MHz    3
 *  0.95-1.05 V     45 MHz    0
 *  (VOS3 level)    90 MHz    1
 *                 135 MHz    2
 *                 180 MHz    3
 *                 225 MHz    4
 *  ------------ ---------- -----------
 */

#define BOARD_FLASH_WAITSTATES 4

/* SDRAM FMC definitions ****************************************************/

/* 8 MB 16-bit SDRAM on SDRAM bank 1 (0xc0000000).  FMC kernel clock is
 * PLL2R (100 MHz), SDCLK = 50 MHz.
 */

#define BOARD_FMC_CLK                   RCC_D1CCIPR_FMCSEL_PLL2
#define BOARD_SDRAM1_SIZE               (8 * 1024 * 1024)

#define BOARD_FMC_SDCR1 \
      (FMC_SDCR_COLBITS_8 | FMC_SDCR_ROWBITS_12 | FMC_SDCR_WIDTH_16 | \
       FMC_SDCR_BANKS_4 | FMC_SDCR_CASLAT_2 | FMC_SDCR_SDCLK_2X | \
       FMC_SDCR_BURST_READ | FMC_SDCR_RPIPE_0)

#define BOARD_FMC_SDTR1 \
      (FMC_SDTR_TMRD(2) | FMC_SDTR_TXSR(7) | FMC_SDTR_TRAS(5) | \
       FMC_SDTR_TRC(7) | FMC_SDTR_TWR(2) | FMC_SDTR_TRP(3) | \
       FMC_SDTR_TRCD(3))

#define BOARD_FMC_SDRAM_REFR_CYCLES     4096
#define BOARD_FMC_SDRAM_REFR_PERIOD     64
#define BOARD_FMC_SDRAM_AUTOREFRESH     8
#define BOARD_FMC_SDRAM_MODE \
      (FMC_SDCMR_MRD_BURST_LENGTH_1 | \
       FMC_SDCMR_MRD_BURST_TYPE_SEQUENTIAL | \
       FMC_SDCMR_MRD_CAS_LATENCY_2 | \
       FMC_SDCMR_MRD_WRITEBURST_MODE_SINGLE)

#define BOARD_FMC_GPIO_CONFIGS \
    (GPIO_FMC_A0_0 | GPIO_SPEED_100MHz),     /* PF0 */  \
    (GPIO_FMC_A1_0 | GPIO_SPEED_100MHz),     /* PF1 */  \
    (GPIO_FMC_A2_0 | GPIO_SPEED_100MHz),     /* PF2 */  \
    (GPIO_FMC_A3_0 | GPIO_SPEED_100MHz),     /* PF3 */  \
    (GPIO_FMC_A4_0 | GPIO_SPEED_100MHz),     /* PF4 */  \
    (GPIO_FMC_A5_0 | GPIO_SPEED_100MHz),     /* PF5 */  \
    (GPIO_FMC_A6_0 | GPIO_SPEED_100MHz),     /* PF12 */ \
    (GPIO_FMC_A7_0 | GPIO_SPEED_100MHz),     /* PF13 */ \
    (GPIO_FMC_A8_0 | GPIO_SPEED_100MHz),     /* PF14 */ \
    (GPIO_FMC_A9_0 | GPIO_SPEED_100MHz),     /* PF15 */ \
    (GPIO_FMC_A10_0 | GPIO_SPEED_100MHz),    /* PG0 */  \
    (GPIO_FMC_A11_0 | GPIO_SPEED_100MHz),    /* PG1 */  \
    (GPIO_FMC_A12_0 | GPIO_SPEED_100MHz),    /* PG2 */  \
    (GPIO_FMC_BA0_0 | GPIO_SPEED_100MHz),    /* PG4 */  \
    (GPIO_FMC_BA1_0 | GPIO_SPEED_100MHz),    /* PG5 */  \
    (GPIO_FMC_D0_0 | GPIO_SPEED_100MHz),     /* PD14 */ \
    (GPIO_FMC_D1_0 | GPIO_SPEED_100MHz),     /* PD15 */ \
    (GPIO_FMC_D2_0 | GPIO_SPEED_100MHz),     /* PD0 */  \
    (GPIO_FMC_D3_0 | GPIO_SPEED_100MHz),     /* PD1 */  \
    (GPIO_FMC_D4_0 | GPIO_SPEED_100MHz),     /* PE7 */  \
    (GPIO_FMC_D5_0 | GPIO_SPEED_100MHz),     /* PE8 */  \
    (GPIO_FMC_D6_0 | GPIO_SPEED_100MHz),     /* PE9 */  \
    (GPIO_FMC_D7_0 | GPIO_SPEED_100MHz),     /* PE10 */ \
    (GPIO_FMC_D8_0 | GPIO_SPEED_100MHz),     /* PE11 */ \
    (GPIO_FMC_D9_0 | GPIO_SPEED_100MHz),     /* PE12 */ \
    (GPIO_FMC_D10_0 | GPIO_SPEED_100MHz),    /* PE13 */ \
    (GPIO_FMC_D11_0 | GPIO_SPEED_100MHz),    /* PE14 */ \
    (GPIO_FMC_D12_0 | GPIO_SPEED_100MHz),    /* PE15 */ \
    (GPIO_FMC_D13_0 | GPIO_SPEED_100MHz),    /* PD8 */  \
    (GPIO_FMC_D14_0 | GPIO_SPEED_100MHz),    /* PD9 */  \
    (GPIO_FMC_D15_0 | GPIO_SPEED_100MHz),    /* PD10 */ \
    (GPIO_FMC_NBL0_0 | GPIO_SPEED_100MHz),   /* PE0 */  \
    (GPIO_FMC_NBL1_0 | GPIO_SPEED_100MHz),   /* PE1 */  \
    (GPIO_FMC_SDCKE0_3 | GPIO_SPEED_100MHz), /* PH2 */  \
    (GPIO_FMC_SDNE0_3 | GPIO_SPEED_100MHz),  /* PH3 */  \
    (GPIO_FMC_SDNWE_3 | GPIO_SPEED_100MHz),  /* PH5 */  \
    (GPIO_FMC_SDNRAS_0 | GPIO_SPEED_100MHz), /* PF11 */ \
    (GPIO_FMC_SDNCAS_0 | GPIO_SPEED_100MHz), /* PG15 */ \
    (GPIO_FMC_SDCLK_0 | GPIO_SPEED_100MHz)   /* PG8 */

/* SDMMC definitions ********************************************************/

/* Init 400kHz, PLL1Q/(2*250) */

#define STM32_SDMMC_INIT_CLKDIV     (250 << STM32_SDMMC_CLKCR_CLKDIV_SHIFT)

/* 25 MHz, PLL1Q/(2*4) */

#define STM32_SDMMC_MMCXFR_CLKDIV   (4 << STM32_SDMMC_CLKCR_CLKDIV_SHIFT)
#define STM32_SDMMC_SDXFR_CLKDIV    (4 << STM32_SDMMC_CLKCR_CLKDIV_SHIFT)

#define STM32_SDMMC_CLKCR_EDGE      STM32_SDMMC_CLKCR_NEGEDGE

/* LED definitions **********************************************************/

/* LED index values for use with board_userled() */

#define BOARD_LED1        0
#define BOARD_LED2        1
#define BOARD_LED3        2
#define BOARD_NLEDS       3

#define BOARD_LED_GREEN   BOARD_LED1
#define BOARD_LED_BLUE    BOARD_LED2
#define BOARD_LED_RED     BOARD_LED3

/* LED bits for use with board_userled_all() */

#define BOARD_LED1_BIT    (1 << BOARD_LED1)
#define BOARD_LED2_BIT    (1 << BOARD_LED2)
#define BOARD_LED3_BIT    (1 << BOARD_LED3)

/* If CONFIG_ARCH_LEDS is defined, the usage by the board port is defined in
 * include/board.h and src/stm32_leds.c.
 * The LEDs are used to encode OS-related events as follows:
 *
 *
 *   SYMBOL                     Meaning                      LED state
 *                                                        Red   Green Blue
 *   ----------------------  --------------------------  ------ ------ ---
 */

#define LED_STARTED        0 /* NuttX has been started   OFF    OFF   OFF  */
#define LED_HEAPALLOCATE   1 /* Heap has been allocated  OFF    OFF   ON   */
#define LED_IRQSENABLED    2 /* Interrupts enabled       OFF    ON    OFF  */
#define LED_STACKCREATED   3 /* Idle stack created       OFF    ON    ON   */
#define LED_INIRQ          4 /* In an interrupt          N/C    N/C   GLOW */
#define LED_SIGNAL         5 /* In a signal handler      N/C    GLOW  N/C  */
#define LED_ASSERTION      6 /* An assertion failed      GLOW   N/C   GLOW */
#define LED_PANIC          7 /* The system has crashed   Blink  OFF   N/C  */
#define LED_IDLE           8 /* MCU is in sleep mode     ON     OFF   OFF  */

/* Thus if the Green LED is statically on, NuttX has successfully booted and
 * is, apparently, running normally.  If the Red LED is flashing at
 * approximately 2Hz, then a fatal error has been detected and the system
 * has halted.
 */

/* Alternate function pin selections ****************************************/

/* UART4 (Portenta UART0) */

#define GPIO_UART4_TX  (GPIO_UART4_TX_2)  /* PA0 */
#define GPIO_UART4_RX  (GPIO_UART4_RX_7)  /* PI9 */

/* Machine Control SP335 driver enable (DE), high = transmit */

#define GPIO_UART4_RS485_DIR (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_2MHz | \
                              GPIO_OUTPUT_CLEAR | GPIO_PORTI | GPIO_PIN13)

/* UART7 - Murata 1DX (CYW4343W) Bluetooth HCI */

#define GPIO_UART7_TX  (GPIO_UART7_TX_1)  /* PA15 */
#define GPIO_UART7_RX  (GPIO_UART7_RX_4)  /* PF6 */
#define GPIO_UART7_RTS (GPIO_UART7_RTS_2) /* PF8 */
#define GPIO_UART7_CTS (GPIO_UART7_CTS_2) /* PF9 */

/* USART1 (Portenta UART1, Arduino connector) */

#define GPIO_USART1_RX (GPIO_USART1_RX_2) /* PA10 */
#define GPIO_USART1_TX (GPIO_USART1_TX_2) /* PA9 */

/* I2C1 */

#define GPIO_I2C1_SDA  (GPIO_I2C1_SDA_1)  /* PB7 (J1-43) */
#define GPIO_I2C1_SCL  (GPIO_I2C1_SCL_1)  /* PB6 (J1-45) */

/* I2C3 */

#define GPIO_I2C3_SDA  (GPIO_I2C3_SDA_2)  /* PH8 (J1-44) */
#define GPIO_I2C3_SCL  (GPIO_I2C3_SCL_2)  /* PH7 (J1-46) */

/* SPI2 (Machine Control temperature probes) */

#define GPIO_SPI2_SCK  (GPIO_SPI2_SCK_6)  /* PI1 */
#define GPIO_SPI2_MISO (GPIO_SPI2_MISO_2) /* PC2 */
#define GPIO_SPI2_MOSI (GPIO_SPI2_MOSI_3) /* PC3 */

/* Machine Control analog outputs (PWM into a low-pass filter).
 * AO2 (PG7) has only HRTIM and is not supported.
 */

#define GPIO_TIM1_CH1OUT  (GPIO_TIM1_CH1OUT_3 | GPIO_SPEED_50MHz) /* PK1, AO1 */
#define GPIO_TIM1_CH2OUT  (GPIO_TIM1_CH2OUT_3 | GPIO_SPEED_50MHz) /* PJ11, AO0 */
#define GPIO_TIM3_CH2OUT  (GPIO_TIM3_CH2OUT_3 | GPIO_SPEED_50MHz) /* PC7, AO3 */

/* CAN1 */

#define GPIO_CAN1_TX   (GPIO_CAN1_TX_4 | GPIO_SPEED_50MHz) /* PH13 (J1-49) */
#define GPIO_CAN1_RX   (GPIO_CAN1_RX_2 | GPIO_SPEED_50MHz) /* PB8 (J1-51) */

/* QUADSPI bank 1 - MX25L12833F NOR flash */

#define GPIO_QSPI_CS   (GPIO_QUADSPI_BK1_NCS_2 | GPIO_SPEED_100MHz) /* PG6 */
#define GPIO_QSPI_IO0  (GPIO_QUADSPI_BK1_IO0_3 | GPIO_SPEED_100MHz) /* PD11 */
#define GPIO_QSPI_IO1  (GPIO_QUADSPI_BK1_IO1_3 | GPIO_SPEED_100MHz) /* PD12 */
#define GPIO_QSPI_IO2  (GPIO_QUADSPI_BK1_IO2_2 | GPIO_SPEED_100MHz) /* PF7 */
#define GPIO_QSPI_IO3  (GPIO_QUADSPI_BK1_IO3_2 | GPIO_SPEED_100MHz) /* PD13 */
#define GPIO_QSPI_SCK  (GPIO_QUADSPI_CLK_2 | GPIO_SPEED_100MHz)     /* PF10 */

/* SDMMC1 - Murata 1DX (CYW4343W) WLAN */

#define GPIO_SDMMC1_CK   (GPIO_SDMMC1_CK_0 | GPIO_SPEED_100MHz)  /* PC12 */
#define GPIO_SDMMC1_CMD  (GPIO_SDMMC1_CMD_0 | GPIO_SPEED_100MHz) /* PD2 */
#define GPIO_SDMMC1_D0   (GPIO_SDMMC1_D0_0 | GPIO_SPEED_100MHz)  /* PC8 */
#define GPIO_SDMMC1_D1   (GPIO_SDMMC1_D1_0 | GPIO_SPEED_100MHz)  /* PC9 */
#define GPIO_SDMMC1_D2   (GPIO_SDMMC1_D2_0 | GPIO_SPEED_100MHz)  /* PC10 */
#define GPIO_SDMMC1_D3   (GPIO_SDMMC1_D3_0 | GPIO_SPEED_100MHz)  /* PC11 */

/* Ethernet (LAN8742A, RMII, 50 MHz REF_CLK from the PHY) */

#define GPIO_ETH_RMII_TXD0    (GPIO_ETH_RMII_TXD0_2 | GPIO_SPEED_100MHz)    /* PG13 */
#define GPIO_ETH_RMII_TXD1    (GPIO_ETH_RMII_TXD1_2 | GPIO_SPEED_100MHz)    /* PG12 */
#define GPIO_ETH_RMII_TX_EN   (GPIO_ETH_RMII_TX_EN_2 | GPIO_SPEED_100MHz)   /* PG11 */
#define GPIO_ETH_MDC          (GPIO_ETH_MDC_0 | GPIO_SPEED_100MHz)          /* PC1 */
#define GPIO_ETH_MDIO         (GPIO_ETH_MDIO_0 | GPIO_SPEED_100MHz)         /* PA2 */
#define GPIO_ETH_RMII_RXD0    (GPIO_ETH_RMII_RXD0_0 | GPIO_SPEED_100MHz)    /* PC4 */
#define GPIO_ETH_RMII_RXD1    (GPIO_ETH_RMII_RXD1_0 | GPIO_SPEED_100MHz)    /* PC5 */
#define GPIO_ETH_RMII_CRS_DV  (GPIO_ETH_RMII_CRS_DV_0 | GPIO_SPEED_100MHz)  /* PA7 */
#define GPIO_ETH_RMII_REF_CLK (GPIO_ETH_RMII_REF_CLK_0 | GPIO_SPEED_100MHz) /* PA1 */

/* OTG HS, external ULPI PHY (USB-C):
 *   CK=PA5 D0=PA3 D1=PB0 D2=PB1 D3=PB10 D4=PB11 D5=PB12 D6=PB13 D7=PB5
 *   DIR=PI11 NXT=PH4 STP=PC0
 */

#define GPIO_OTG_HS_ULPI_CK  (GPIO_OTG_HS_ULPI_CK_0|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_D0  (GPIO_OTG_HS_ULPI_D0_0|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_D1  (GPIO_OTG_HS_ULPI_D1_0|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_D2  (GPIO_OTG_HS_ULPI_D2_0|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_D3  (GPIO_OTG_HS_ULPI_D3_0|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_D4  (GPIO_OTG_HS_ULPI_D4_0|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_D5  (GPIO_OTG_HS_ULPI_D5_0|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_D6  (GPIO_OTG_HS_ULPI_D6_0|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_D7  (GPIO_OTG_HS_ULPI_D7_0|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_DIR (GPIO_OTG_HS_ULPI_DIR_2|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_NXT (GPIO_OTG_HS_ULPI_NXT_2|GPIO_SPEED_100MHz)
#define GPIO_OTG_HS_ULPI_STP (GPIO_OTG_HS_ULPI_STP_0|GPIO_SPEED_100MHz)

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_ARM_STM32H7_PORTENTA_H7_INCLUDE_BOARD_H */
