/****************************************************************************
 * arch/arm/src/um324xf/hardware/um324xf_rcm.h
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

#ifndef __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_RCM_H
#define __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_RCM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/um324xf_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RCM Register Offsets *****************************************************/

#define UM324XF_RCM_CR0_OFFSET        0x0000
#define UM324XF_RCM_PLL0CFGR0_OFFSET  0x0008
#define UM324XF_RCM_PLL0CFGR1_OFFSET  0x000c
#define UM324XF_RCM_PLL0CFGR2_OFFSET  0x0010
#define UM324XF_RCM_PLL1CFGR0_OFFSET  0x0014
#define UM324XF_RCM_PLL1CFGR1_OFFSET  0x0018
#define UM324XF_RCM_PLL1CFGR2_OFFSET  0x001c
#define UM324XF_RCM_PLLTSR_OFFSET     0x0020
#define UM324XF_RCM_CFGR0_OFFSET      0x0030
#define UM324XF_RCM_CFGR1_OFFSET      0x0034
#define UM324XF_RCM_CIFR_OFFSET       0x0040
#define UM324XF_RCM_CIER_OFFSET       0x0044
#define UM324XF_RCM_AHBCKENR_OFFSET   0x0060
#define UM324XF_RCM_AHB0CKENR_OFFSET  0x0064
#define UM324XF_RCM_AHB1CKENR_OFFSET  0x0068
#define UM324XF_RCM_APB0CKENR_OFFSET  0x006c
#define UM324XF_RCM_APB1CKENR_OFFSET  0x0070
#define UM324XF_RCM_APB2CKENR_OFFSET  0x0074
#define UM324XF_RCM_APB3CKENR_OFFSET  0x0078
#define UM324XF_RCM_AHBRSTR_OFFSET    0x007c
#define UM324XF_RCM_AHB0RSTR_OFFSET   0x0080
#define UM324XF_RCM_AHB1RSTR_OFFSET   0x0084
#define UM324XF_RCM_APB0RSTR_OFFSET   0x0088
#define UM324XF_RCM_APB1RSTR_OFFSET   0x008c
#define UM324XF_RCM_APB2RSTR_OFFSET   0x0090
#define UM324XF_RCM_APB3RSTR_OFFSET   0x0094
#define UM324XF_RCM_SOFTRSTR_OFFSET   0x0098
#define UM324XF_RCM_RFR_OFFSET        0x00e0
#define UM324XF_RCM_EXRSTFER_OFFSET   0x00e4
#define UM324XF_RCM_RCMPR_OFFSET      0x00f0

/* RCM Register Addresses ***************************************************/

#define UM324XF_RCM_CR0        (UM324XF_RCM_BASE + UM324XF_RCM_CR0_OFFSET)
#define UM324XF_RCM_PLL0CFGR0  (UM324XF_RCM_BASE + UM324XF_RCM_PLL0CFGR0_OFFSET)
#define UM324XF_RCM_PLL0CFGR1  (UM324XF_RCM_BASE + UM324XF_RCM_PLL0CFGR1_OFFSET)
#define UM324XF_RCM_PLL0CFGR2  (UM324XF_RCM_BASE + UM324XF_RCM_PLL0CFGR2_OFFSET)
#define UM324XF_RCM_PLL1CFGR0  (UM324XF_RCM_BASE + UM324XF_RCM_PLL1CFGR0_OFFSET)
#define UM324XF_RCM_PLL1CFGR1  (UM324XF_RCM_BASE + UM324XF_RCM_PLL1CFGR1_OFFSET)
#define UM324XF_RCM_PLL1CFGR2  (UM324XF_RCM_BASE + UM324XF_RCM_PLL1CFGR2_OFFSET)
#define UM324XF_RCM_PLLTSR     (UM324XF_RCM_BASE + UM324XF_RCM_PLLTSR_OFFSET)
#define UM324XF_RCM_CFGR0      (UM324XF_RCM_BASE + UM324XF_RCM_CFGR0_OFFSET)
#define UM324XF_RCM_CFGR1      (UM324XF_RCM_BASE + UM324XF_RCM_CFGR1_OFFSET)
#define UM324XF_RCM_CIFR       (UM324XF_RCM_BASE + UM324XF_RCM_CIFR_OFFSET)
#define UM324XF_RCM_CIER       (UM324XF_RCM_BASE + UM324XF_RCM_CIER_OFFSET)
#define UM324XF_RCM_AHBCKENR   (UM324XF_RCM_BASE + UM324XF_RCM_AHBCKENR_OFFSET)
#define UM324XF_RCM_AHB0CKENR  (UM324XF_RCM_BASE + UM324XF_RCM_AHB0CKENR_OFFSET)
#define UM324XF_RCM_AHB1CKENR  (UM324XF_RCM_BASE + UM324XF_RCM_AHB1CKENR_OFFSET)
#define UM324XF_RCM_APB0CKENR  (UM324XF_RCM_BASE + UM324XF_RCM_APB0CKENR_OFFSET)
#define UM324XF_RCM_APB1CKENR  (UM324XF_RCM_BASE + UM324XF_RCM_APB1CKENR_OFFSET)
#define UM324XF_RCM_APB2CKENR  (UM324XF_RCM_BASE + UM324XF_RCM_APB2CKENR_OFFSET)
#define UM324XF_RCM_APB3CKENR  (UM324XF_RCM_BASE + UM324XF_RCM_APB3CKENR_OFFSET)
#define UM324XF_RCM_AHBRSTR    (UM324XF_RCM_BASE + UM324XF_RCM_AHBRSTR_OFFSET)
#define UM324XF_RCM_AHB0RSTR   (UM324XF_RCM_BASE + UM324XF_RCM_AHB0RSTR_OFFSET)
#define UM324XF_RCM_AHB1RSTR   (UM324XF_RCM_BASE + UM324XF_RCM_AHB1RSTR_OFFSET)
#define UM324XF_RCM_APB0RSTR   (UM324XF_RCM_BASE + UM324XF_RCM_APB0RSTR_OFFSET)
#define UM324XF_RCM_APB1RSTR   (UM324XF_RCM_BASE + UM324XF_RCM_APB1RSTR_OFFSET)
#define UM324XF_RCM_APB2RSTR   (UM324XF_RCM_BASE + UM324XF_RCM_APB2RSTR_OFFSET)
#define UM324XF_RCM_APB3RSTR   (UM324XF_RCM_BASE + UM324XF_RCM_APB3RSTR_OFFSET)
#define UM324XF_RCM_SOFTRSTR   (UM324XF_RCM_BASE + UM324XF_RCM_SOFTRSTR_OFFSET)
#define UM324XF_RCM_RFR        (UM324XF_RCM_BASE + UM324XF_RCM_RFR_OFFSET)
#define UM324XF_RCM_EXRSTFER   (UM324XF_RCM_BASE + UM324XF_RCM_EXRSTFER_OFFSET)
#define UM324XF_RCM_RCMPR      (UM324XF_RCM_BASE + UM324XF_RCM_RCMPR_OFFSET)

/* RCM Keys & Bit Definitions ***********************************************/

#define RCM_RCMPR_UNLOCK_KEY       0xa5a55a5aul
#define RCM_SOFTRSTR_KEY           0xa5a54321ul

#define RCM_CR0_RCH_EN             (1ul << 0)
#define RCM_CR0_XTH_MEN            (1ul << 1)
#define RCM_CR0_XTH_STOP_SEL       (1ul << 2)
#define RCM_CR0_XTH_RST_INT_EN     (1ul << 3)
#define RCM_CR0_RCH_STB            (1ul << 10)
#define RCM_CR0_XTH_SFRB_SHIFT     (14)
#define RCM_CR0_XTH_SFRB_MASK      (3ul << RCM_CR0_XTH_SFRB_SHIFT)
#define RCM_CR0_XTH_EN             (1ul << 16)
#define RCM_CR0_XTH_STB            (1ul << 17)
#define RCM_CR0_XTH_BYP            (1ul << 18)
#define RCM_CR0_XTHSS_SHIFT        (20)
#define RCM_CR0_XTHSS_MASK         (3ul << RCM_CR0_XTHSS_SHIFT)
#  define RCM_CR0_XTHSS_4096       (0ul << RCM_CR0_XTHSS_SHIFT)
#  define RCM_CR0_XTHSS_16384      (1ul << RCM_CR0_XTHSS_SHIFT)
#  define RCM_CR0_XTHSS_32768      (2ul << RCM_CR0_XTHSS_SHIFT)
#define RCM_CR0_XTH_SF_SHIFT       (22)
#define RCM_CR0_XTH_SF_MASK        (3ul << RCM_CR0_XTH_SF_SHIFT)
#  define RCM_CR0_XTH_SF_1M_4M     (0ul << RCM_CR0_XTH_SF_SHIFT)
#  define RCM_CR0_XTH_SF_4M_12M    (1ul << RCM_CR0_XTH_SF_SHIFT)
#  define RCM_CR0_XTH_SF_12M_24M   (2ul << RCM_CR0_XTH_SF_SHIFT)
#  define RCM_CR0_XTH_SF_24M_48M   (3ul << RCM_CR0_XTH_SF_SHIFT)
#define RCM_CR0_PLL0EN             (1ul << 24)
#define RCM_CR0_PLL0STB            (1ul << 25)
#define RCM_CR0_PLL1EN             (1ul << 26)
#define RCM_CR0_PLL1STB            (1ul << 27)
#define RCM_CR0_PLLSRC_XTH         (1ul << 28)

#define RCM_PLL0CFGR0_CFGEN        (1ul << 0)
#define RCM_PLL0CFGR0_BYP          (1ul << 1)
#define RCM_PLL0CFGR0_DP_SHIFT     (2)
#define RCM_PLL0CFGR0_DP_MASK      (0x7ul << RCM_PLL0CFGR0_DP_SHIFT)
#define RCM_PLL0CFGR0_DN_SHIFT     (5)
#define RCM_PLL0CFGR0_DN_MASK      (0x3fful << RCM_PLL0CFGR0_DN_SHIFT)
#define RCM_PLL0CFGR0_DM_SHIFT     (15)
#define RCM_PLL0CFGR0_DM_MASK      (0x3ful << RCM_PLL0CFGR0_DM_SHIFT)

#define RCM_PLL0CFGR2_FRAC_SHIFT   (0)
#define RCM_PLL0CFGR2_FRAC_MASK    (0xfffffful << RCM_PLL0CFGR2_FRAC_SHIFT)
#define RCM_PLL0CFGR2_MODE_SHIFT   (24)
#define RCM_PLL0CFGR2_MODE_MASK    (3ul << RCM_PLL0CFGR2_MODE_SHIFT)

#define RCM_PLLTSR_LT_SHIFT        (0)
#define RCM_PLLTSR_LT_MASK         (0xfffful << RCM_PLLTSR_LT_SHIFT)
#define RCM_PLLTSR_LT_EN           (1ul << 16)

#define RCM_CFGR0_SYS_SW_SHIFT     (0)
#define RCM_CFGR0_SYS_SW_MASK      (3ul << RCM_CFGR0_SYS_SW_SHIFT)
#  define RCM_CFGR0_SYS_SW_RCH     (0ul << RCM_CFGR0_SYS_SW_SHIFT)
#  define RCM_CFGR0_SYS_SW_XTH     (1ul << RCM_CFGR0_SYS_SW_SHIFT)
#  define RCM_CFGR0_SYS_SW_PLL0    (2ul << RCM_CFGR0_SYS_SW_SHIFT)
#  define RCM_CFGR0_SYS_SW_LSCLK   (3ul << RCM_CFGR0_SYS_SW_SHIFT)
#define RCM_CFGR0_SYS_SWS_SHIFT    (2)
#define RCM_CFGR0_SYS_SWS_MASK     (3ul << RCM_CFGR0_SYS_SWS_SHIFT)
#  define RCM_CFGR0_SYS_SWS_RCH    (0ul << RCM_CFGR0_SYS_SWS_SHIFT)
#  define RCM_CFGR0_SYS_SWS_XTH    (1ul << RCM_CFGR0_SYS_SWS_SHIFT)
#  define RCM_CFGR0_SYS_SWS_PLL0   (2ul << RCM_CFGR0_SYS_SWS_SHIFT)
#define RCM_CFGR0_RCH_DIV_SHIFT    (6)
#define RCM_CFGR0_RCH_DIV_MASK     (3ul << RCM_CFGR0_RCH_DIV_SHIFT)
#  define RCM_CFGR0_RCH_DIV1       (0ul << RCM_CFGR0_RCH_DIV_SHIFT)
#  define RCM_CFGR0_RCH_DIV2       (1ul << RCM_CFGR0_RCH_DIV_SHIFT)
#define RCM_CFGR0_AHB_DIV_SHIFT    (8)
#define RCM_CFGR0_AHB_DIV_MASK     (0xful << RCM_CFGR0_AHB_DIV_SHIFT)
#define RCM_CFGR0_APB0_DIV_SHIFT   (12)
#define RCM_CFGR0_APB0_DIV_MASK    (0xful << RCM_CFGR0_APB0_DIV_SHIFT)
#define RCM_CFGR0_APB1_DIV_SHIFT   (16)
#define RCM_CFGR0_APB1_DIV_MASK    (0xful << RCM_CFGR0_APB1_DIV_SHIFT)
#define RCM_CFGR0_APB2_DIV_SHIFT   (20)
#define RCM_CFGR0_APB2_DIV_MASK    (0xful << RCM_CFGR0_APB2_DIV_SHIFT)
#define RCM_CFGR0_APB3_DIV_SHIFT   (24)
#define RCM_CFGR0_APB3_DIV_MASK    (0xful << RCM_CFGR0_APB3_DIV_SHIFT)

/* Shared 4-bit bus divider codes: 0=DIV1, 8=DIV2, 9=DIV4, 10=DIV8 */

#define RCM_BUS_DIV1               (0x0ul)
#define RCM_BUS_DIV2               (0x8ul)
#define RCM_BUS_DIV4               (0x9ul)
#define RCM_BUS_DIV8               (0xaul)
#define RCM_BUS_DIV16              (0xbul)

#define RCM_CFGR1_USB_SDIO_DIV_SHIFT (16)
#define RCM_CFGR1_USB_SDIO_DIV_MASK  (0x7ul << RCM_CFGR1_USB_SDIO_DIV_SHIFT)
#  define RCM_CFGR1_USB_SDIO_DIV6    (0x5ul << RCM_CFGR1_USB_SDIO_DIV_SHIFT)
#  define RCM_CFGR1_USB_SDIO_DIV7    (0x6ul << RCM_CFGR1_USB_SDIO_DIV_SHIFT)
#define RCM_CFGR1_TIM_CLK_SEL1     (1ul << 20)
#define RCM_CFGR1_TIM_CLK_SEL2     (1ul << 21)

/* Bus Clock Enable / Reset Bits (identical positions in CKENR and RSTR) ****/

#define RCM_AHB_SRAM0              (1ul << 8)
#define RCM_AHB_SRAM1              (1ul << 9)
#define RCM_AHB_SRAM2              (1ul << 10)
#define RCM_AHB_QSPI               (1ul << 16)
#define RCM_AHB_EMC                (1ul << 17)

#define RCM_AHB0_USB               (1ul << 0)
#define RCM_AHB0_CRC               (1ul << 4)
#define RCM_AHB0_DMA0              (1ul << 5)
#define RCM_AHB0_DMA1              (1ul << 6)
#define RCM_AHB0_SDIO              (1ul << 8)
#define RCM_AHB0_EMAC              (1ul << 10)
#define RCM_AHB0_DCMI              (1ul << 12)

#define RCM_AHB1_GPIOA             (1ul << 0)
#define RCM_AHB1_GPIOB             (1ul << 1)
#define RCM_AHB1_GPIOC             (1ul << 2)
#define RCM_AHB1_GPIOD             (1ul << 3)
#define RCM_AHB1_GPIOE             (1ul << 4)
#define RCM_AHB1_GPIOH             (1ul << 7)
#define RCM_AHB1_AES               (1ul << 12)
#define RCM_AHB1_SHA               (1ul << 13)
#define RCM_AHB1_CORDIC            (1ul << 15)

#define RCM_APB0_WWDT              (1ul << 10)
#define RCM_APB0_UART1             (1ul << 11)
#define RCM_APB0_USART6            (1ul << 12)

#define RCM_APB1_UART2             (1ul << 0)
#define RCM_APB1_UART3             (1ul << 1)
#define RCM_APB1_UART4             (1ul << 2)
#define RCM_APB1_UART5             (1ul << 3)
#define RCM_APB1_TIM1              (1ul << 4)
#define RCM_APB1_TIM2              (1ul << 5)
#define RCM_APB1_TIM3              (1ul << 6)
#define RCM_APB1_TIM4              (1ul << 7)
#define RCM_APB1_TIM5              (1ul << 8)
#define RCM_APB1_TIM6              (1ul << 9)
#define RCM_APB1_TIM11             (1ul << 10)
#define RCM_APB1_TIM12             (1ul << 11)
#define RCM_APB1_TIM13             (1ul << 12)
#define RCM_APB1_DAC               (1ul << 13)
#define RCM_APB1_I2C0              (1ul << 16)
#define RCM_APB1_I2C1              (1ul << 17)
#define RCM_APB1_I2C2              (1ul << 18)
#define RCM_APB1_SPI0              (1ul << 20)

#define RCM_APB2_I2S0              (1ul << 0)
#define RCM_APB2_I2S1              (1ul << 1)
#define RCM_APB2_ADC0              (1ul << 4)
#define RCM_APB2_ADC1              (1ul << 5)
#define RCM_APB2_SPI1              (1ul << 6)
#define RCM_APB2_SPI2              (1ul << 7)
#define RCM_APB2_SPI3              (1ul << 8)
#define RCM_APB2_TIM0              (1ul << 9)
#define RCM_APB2_TIM7              (1ul << 10)
#define RCM_APB2_TIM8              (1ul << 11)
#define RCM_APB2_TIM9              (1ul << 12)
#define RCM_APB2_TIM10             (1ul << 13)
#define RCM_APB2_USART7            (1ul << 14)
#define RCM_APB2_UART0             (1ul << 15)

#define RCM_APB3_CAN0              (1ul << 0)
#define RCM_APB3_CAN1              (1ul << 1)

/* Reset Flag Register (RCM_RFR) ********************************************/

#define RCM_RFR_PORRSTF            (1ul << 1)
#define RCM_RFR_PINRSTF            (1ul << 2)
#define RCM_RFR_SOFTRSTF           (1ul << 3)
#define RCM_RFR_IWDTRSTF           (1ul << 4)
#define RCM_RFR_WWDTRSTF           (1ul << 5)
#define RCM_RFR_XTHRSTF            (1ul << 6)
#define RCM_RFR_BORRSTF            (1ul << 7)
#define RCM_RFR_SYSSOFTRSTF        (1ul << 8)
#define RCM_RFR_LVDRSTF            (1ul << 9)
#define RCM_RFR_LOCKUPRSTF         (1ul << 10)
#define RCM_RFR_RSTM               (1ul << 16) /* Write 1 to clear flags */

#define RCM_EXRSTFER_EXT_FILTER_EN (1ul << 0)

/* PMU Registers ************************************************************/

#define UM324XF_PMU_MR             (UM324XF_PMU_BASE + 0x0000)
#define UM324XF_PMU_PDWKCR         (UM324XF_PMU_BASE + 0x0004)
#define UM324XF_PMU_PUSTCR         (UM324XF_PMU_BASE + 0x0008)
#define UM324XF_PMU_VDCR           (UM324XF_PMU_BASE + 0x000c)
#define UM324XF_PMU_LPLDOCR        (UM324XF_PMU_BASE + 0x0010)
#define UM324XF_PMU_SASR           (UM324XF_PMU_BASE + 0x0014)
#define UM324XF_PMU_XTLCR          (UM324XF_PMU_BASE + 0x001c)
#define UM324XF_PMU_RCLCR          (UM324XF_PMU_BASE + 0x0020)
#define UM324XF_PMU_FCCR           (UM324XF_PMU_BASE + 0x0024)
#define UM324XF_PMU_FRCR           (UM324XF_PMU_BASE + 0x0028)
#define UM324XF_PMU_CPR            (UM324XF_PMU_BASE + 0x0050)

#define PMU_CPR_UNLOCK_KEY         0x0000abcdul
#define PMU_XTLCR_LSCLK_SEL        (1ul << 0)
#define PMU_FCCR_LPUARTEN          (1ul << 0)
#define PMU_FCCR_IWDTEN            (1ul << 1)
#define PMU_FCCR_LPTIM0EN          (1ul << 2)
#define PMU_FCCR_LPTIM1EN          (1ul << 3)
#define PMU_FCCR_RTCEN             (1ul << 6)
#define PMU_FRCR_LPUARTRST         (1ul << 0)
#define PMU_FRCR_IWDTRST           (1ul << 1)
#define PMU_FRCR_RTCRST            (1ul << 6)

/* RTC Backup Registers (20 x 32-bit at RTC_BASE + 0x60..0xac) **************/

#define UM324XF_RTC_BKREG(n)       (UM324XF_RTC_BASE + 0x0060 + ((n) * 4))

/* ICACHE / DCACHE / QSPICACHE Registers ************************************/

#define UM324XF_CACHE_CTRL_OFFSET   0x0000
#define UM324XF_CACHE_STATUS_OFFSET 0x0004

#define CACHE_CTRL_EN               (1ul << 0)
#define CACHE_CTRL_PREFETCH         (1ul << 5)
#define CACHE_CTRL_STATIS_EN        (1ul << 6)

#define CACHE_STATUS_MASK           (3ul << 0)
#define CACHE_STATUS_OFF            (0ul << 0)
#define CACHE_STATUS_ON             (2ul << 0)

#define UM324XF_QSPICACHE_CR        (UM324XF_QSPICACHE_BASE + 0x0000)
#define QSPICACHE_CR_EN             (1ul << 0)
#define QSPICACHE_CR_CLR            (1ul << 1)

/* Hardware CRC Registers ***************************************************/

#define UM324XF_CRC_DATA            (UM324XF_CRC_BASE + 0x0000)
#define UM324XF_CRC_CFG             (UM324XF_CRC_BASE + 0x0004)
#define UM324XF_CRC_INIT            (UM324XF_CRC_BASE + 0x0008)

#define CRC_CFG_RESET               (1ul << 0)
#define CRC_CFG_DIN_REV             (1ul << 5)
#define CRC_CFG_DOUT_REV            (1ul << 7)

#endif /* __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_RCM_H */
