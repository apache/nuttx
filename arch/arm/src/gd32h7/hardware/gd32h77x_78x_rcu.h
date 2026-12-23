/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h77x_78x_rcu.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_RCU_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_RCU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RCU of the GD32H77x/78x line, from gd32h77x_78x_rcu.h of the GigaDevice
 * firmware library V0.6.0.  Differences from the GD32H73x/75x: CFG5 moves
 * from 0xf0 to 0xec, CFG6 and the clock frequency monitors CKFMCFG0..2 are
 * new, and there is no PLLUSBHS1.  The sleep mode enable registers
 * (xxxSPEN) use the bit positions of the matching xxxEN registers.
 */

/* Register addresses */

#define GD32H7_RCU_CTL            (GD32H7_RCU_BASE + 0x0000)
#define GD32H7_RCU_PLL0           (GD32H7_RCU_BASE + 0x0004)
#define GD32H7_RCU_CFG0           (GD32H7_RCU_BASE + 0x0008)
#define GD32H7_RCU_INT            (GD32H7_RCU_BASE + 0x000c)
#define GD32H7_RCU_AHB1RST        (GD32H7_RCU_BASE + 0x0010)
#define GD32H7_RCU_AHB2RST        (GD32H7_RCU_BASE + 0x0014)
#define GD32H7_RCU_AHB3RST        (GD32H7_RCU_BASE + 0x0018)
#define GD32H7_RCU_AHB4RST        (GD32H7_RCU_BASE + 0x001c)
#define GD32H7_RCU_APB1RST        (GD32H7_RCU_BASE + 0x0020)
#define GD32H7_RCU_APB2RST        (GD32H7_RCU_BASE + 0x0024)
#define GD32H7_RCU_APB3RST        (GD32H7_RCU_BASE + 0x0028)
#define GD32H7_RCU_APB4RST        (GD32H7_RCU_BASE + 0x002c)
#define GD32H7_RCU_AHB1EN         (GD32H7_RCU_BASE + 0x0030)
#define GD32H7_RCU_AHB2EN         (GD32H7_RCU_BASE + 0x0034)
#define GD32H7_RCU_AHB3EN         (GD32H7_RCU_BASE + 0x0038)
#define GD32H7_RCU_AHB4EN         (GD32H7_RCU_BASE + 0x003c)
#define GD32H7_RCU_APB1EN         (GD32H7_RCU_BASE + 0x0040)
#define GD32H7_RCU_APB2EN         (GD32H7_RCU_BASE + 0x0044)
#define GD32H7_RCU_APB3EN         (GD32H7_RCU_BASE + 0x0048)
#define GD32H7_RCU_APB4EN         (GD32H7_RCU_BASE + 0x004c)
#define GD32H7_RCU_AHB1SPEN       (GD32H7_RCU_BASE + 0x0050)
#define GD32H7_RCU_AHB2SPEN       (GD32H7_RCU_BASE + 0x0054)
#define GD32H7_RCU_AHB3SPEN       (GD32H7_RCU_BASE + 0x0058)
#define GD32H7_RCU_AHB4SPEN       (GD32H7_RCU_BASE + 0x005c)
#define GD32H7_RCU_APB1SPEN       (GD32H7_RCU_BASE + 0x0060)
#define GD32H7_RCU_APB2SPEN       (GD32H7_RCU_BASE + 0x0064)
#define GD32H7_RCU_APB3SPEN       (GD32H7_RCU_BASE + 0x0068)
#define GD32H7_RCU_APB4SPEN       (GD32H7_RCU_BASE + 0x006c)
#define GD32H7_RCU_BDCTL          (GD32H7_RCU_BASE + 0x0070)
#define GD32H7_RCU_RSTSCK         (GD32H7_RCU_BASE + 0x0074)
#define GD32H7_RCU_PLLADDCTL      (GD32H7_RCU_BASE + 0x0080)
#define GD32H7_RCU_PLL1           (GD32H7_RCU_BASE + 0x0084)
#define GD32H7_RCU_PLL2           (GD32H7_RCU_BASE + 0x0088)
#define GD32H7_RCU_CFG1           (GD32H7_RCU_BASE + 0x008c)
#define GD32H7_RCU_CFG2           (GD32H7_RCU_BASE + 0x0090)
#define GD32H7_RCU_CFG3           (GD32H7_RCU_BASE + 0x0094)
#define GD32H7_RCU_PLLALL         (GD32H7_RCU_BASE + 0x0098)
#define GD32H7_RCU_PLL0FRA        (GD32H7_RCU_BASE + 0x009c)
#define GD32H7_RCU_PLL1FRA        (GD32H7_RCU_BASE + 0x00a0)
#define GD32H7_RCU_PLL2FRA        (GD32H7_RCU_BASE + 0x00a4)
#define GD32H7_RCU_ADDCTL0        (GD32H7_RCU_BASE + 0x00c0)
#define GD32H7_RCU_ADDCTL1        (GD32H7_RCU_BASE + 0x00c4)
#define GD32H7_RCU_ADDINT         (GD32H7_RCU_BASE + 0x00cc)
#define GD32H7_RCU_CFG4           (GD32H7_RCU_BASE + 0x00d0)
#define GD32H7_RCU_USBCLKCTL      (GD32H7_RCU_BASE + 0x00d4)
#define GD32H7_RCU_PLLUSBCFG      (GD32H7_RCU_BASE + 0x00d8)
#define GD32H7_RCU_ADDAPB2RST     (GD32H7_RCU_BASE + 0x00e0)
#define GD32H7_RCU_ADDAPB2EN      (GD32H7_RCU_BASE + 0x00e4)
#define GD32H7_RCU_ADDAPB2SPEN    (GD32H7_RCU_BASE + 0x00e8)
#define GD32H7_RCU_CFG5           (GD32H7_RCU_BASE + 0x00ec)
#define GD32H7_RCU_CFG6           (GD32H7_RCU_BASE + 0x00f0)
#define GD32H7_RCU_CKFMCFG0       (GD32H7_RCU_BASE + 0x00f4)
#define GD32H7_RCU_CKFMCFG1       (GD32H7_RCU_BASE + 0x00f8)
#define GD32H7_RCU_CKFMCFG2       (GD32H7_RCU_BASE + 0x00fc)

/* CTL register */

#define RCU_CTL_IRC64MADJ_SHIFT         (0)
#define RCU_CTL_IRC64MADJ_MASK          (0x7f << RCU_CTL_IRC64MADJ_SHIFT)
#define RCU_CTL_IRC64MCALIB_SHIFT       (7)
#define RCU_CTL_IRC64MCALIB_MASK        (0x1ff << RCU_CTL_IRC64MCALIB_SHIFT)
#define RCU_CTL_HXTALEN                 (1 << 16)
#define RCU_CTL_HXTALSTB                (1 << 17)
#define RCU_CTL_HXTALBPS                (1 << 18)
#define RCU_CTL_CKMEN                   (1 << 19)
#define RCU_CTL_HXTALRDYRST             (1 << 20)   /* HXTAL ready reset */
#define RCU_CTL_PLL0EN                  (1 << 24)   /* PLL0 enable */
#define RCU_CTL_PLL0STB                 (1 << 25)
#define RCU_CTL_PLL1EN                  (1 << 26)   /* PLL1 enable */
#define RCU_CTL_PLL1STB                 (1 << 27)
#define RCU_CTL_PLL2EN                  (1 << 28)   /* PLL2 enable */
#define RCU_CTL_PLL2STB                 (1 << 29)
#define RCU_CTL_IRC64MEN                (1 << 30)
#define RCU_CTL_IRC64MSTB               (1 << 31)

/* PLL0 register */

#define RCU_PLL0_PLL0PSC_SHIFT          (0)
#define RCU_PLL0_PLL0PSC_MASK           (0x3f << RCU_PLL0_PLL0PSC_SHIFT)
#define RCU_PLL0_PLL0N_SHIFT            (6)
#define RCU_PLL0_PLL0N_MASK             (0x1ff << RCU_PLL0_PLL0N_SHIFT)
#define RCU_PLL0_PLL0P_SHIFT            (16)
#define RCU_PLL0_PLL0P_MASK             (0x7f << RCU_PLL0_PLL0P_SHIFT)
#define RCU_PLL0_PLL0R_SHIFT            (24)
#define RCU_PLL0_PLL0R_MASK             (0x7f << RCU_PLL0_PLL0R_SHIFT)
#define RCU_PLL0_PLLSTBSRC              (1 << 31)

/* CFG0 register */

#define RCU_CFG0_SCS_SHIFT              (0)         /* System clock switch */
#define RCU_CFG0_SCS_MASK               (0x3 << RCU_CFG0_SCS_SHIFT)
#define RCU_CFG0_SCSS_SHIFT             (2)
#define RCU_CFG0_SCSS_MASK              (0x3 << RCU_CFG0_SCSS_SHIFT)
#define RCU_CFG0_AHBPSC_SHIFT           (4)
#define RCU_CFG0_AHBPSC_MASK            (0xf << RCU_CFG0_AHBPSC_SHIFT)
#define RCU_CFG0_APB1PSC_SHIFT          (10)
#define RCU_CFG0_APB1PSC_MASK           (0x7 << RCU_CFG0_APB1PSC_SHIFT)
#define RCU_CFG0_APB2PSC_SHIFT          (13)
#define RCU_CFG0_APB2PSC_MASK           (0x7 << RCU_CFG0_APB2PSC_SHIFT)
#define RCU_CFG0_RTCDIV_SHIFT           (16)
#define RCU_CFG0_RTCDIV_MASK            (0x3f << RCU_CFG0_RTCDIV_SHIFT)
#define RCU_CFG0_APB4PSC_SHIFT          (24)
#define RCU_CFG0_APB4PSC_MASK           (0x7 << RCU_CFG0_APB4PSC_SHIFT)
#define RCU_CFG0_APB3PSC_SHIFT          (27)
#define RCU_CFG0_APB3PSC_MASK           (0x7 << RCU_CFG0_APB3PSC_SHIFT)
#define RCU_CFG0_I2C0SEL_SHIFT          (30)
#define RCU_CFG0_I2C0SEL_MASK           (0x3 << RCU_CFG0_I2C0SEL_SHIFT)

/* INT register */

#define RCU_INT_IRC32KSTBIF             (1 << 0)
#define RCU_INT_LXTALSTBIF              (1 << 1)
#define RCU_INT_IRC64MSTBIF             (1 << 2)
#define RCU_INT_HXTALSTBIF              (1 << 3)
#define RCU_INT_PLL0STBIF               (1 << 4)
#define RCU_INT_PLL1STBIF               (1 << 5)
#define RCU_INT_PLL2STBIF               (1 << 6)
#define RCU_INT_CKMIF                   (1 << 7)
#define RCU_INT_IRC32KSTBIE             (1 << 8)
#define RCU_INT_LXTALSTBIE              (1 << 9)
#define RCU_INT_IRC64MSTBIE             (1 << 10)
#define RCU_INT_HXTALSTBIE              (1 << 11)
#define RCU_INT_PLL0STBIE               (1 << 12)
#define RCU_INT_PLL1STBIE               (1 << 13)
#define RCU_INT_PLL2STBIE               (1 << 14)
#define RCU_INT_IRC32KSTBIC             (1 << 16)
#define RCU_INT_LXTALSTBIC              (1 << 17)
#define RCU_INT_IRC64MSTBIC             (1 << 18)
#define RCU_INT_HXTALSTBIC              (1 << 19)
#define RCU_INT_PLL0STBIC               (1 << 20)
#define RCU_INT_PLL1STBIC               (1 << 21)
#define RCU_INT_PLL2STBIC               (1 << 22)
#define RCU_INT_CKMIC                   (1 << 23)
#define RCU_INT_LPIRC4MSTBIF            (1 << 24)
#define RCU_INT_LPIRC4MSTBIE            (1 << 25)
#define RCU_INT_LPIRC4MSTBIC            (1 << 26)
#define RCU_INT_LCKMIF                  (1 << 27)
#define RCU_INT_LCKMIC                  (1 << 28)

/* AHB1RST register */

#define RCU_AHB1RST_ENET1RST            (1 << 0)    /* ENET1 reset */
#define RCU_AHB1RST_USBHS0RST           (1 << 14)   /* USBHS0 reset */
#define RCU_AHB1RST_DMA0RST             (1 << 21)   /* DMA0 reset */
#define RCU_AHB1RST_DMA1RST             (1 << 22)   /* DMA1 reset */
#define RCU_AHB1RST_DMAMUXRST           (1 << 23)   /* DMAMUX reset */
#define RCU_AHB1RST_ENET0RST            (1 << 25)   /* ENET0 reset */
#define RCU_AHB1RST_USBHS1RST           (1 << 29)   /* USBHS1 reset */

/* AHB2RST register */

#define RCU_AHB2RST_DCIRST              (1 << 0)    /* DCI and GPSI reset */
#define RCU_AHB2RST_FACRST              (1 << 1)    /* FAC reset */
#define RCU_AHB2RST_SDIO1RST            (1 << 2)    /* SDIO1 reset */
#define RCU_AHB2RST_CAURST              (1 << 3)    /* CAU reset */
#define RCU_AHB2RST_HAURST              (1 << 4)    /* HAU reset */
#define RCU_AHB2RST_TRNGRST             (1 << 6)    /* TRNG reset */
#define RCU_AHB2RST_TMURST              (1 << 7)    /* TMU reset */
#define RCU_AHB2RST_PKCAURST            (1 << 9)    /* PKCAU reset */
#define RCU_AHB2RST_FFTRST              (1 << 10)   /* FFT reset */
#define RCU_AHB2RST_ESCRST              (1 << 12)   /* ESC reset */

/* AHB3RST register */

#define RCU_AHB3RST_EXMCRST             (1 << 0)    /* EXMC reset */
#define RCU_AHB3RST_IPARST              (1 << 1)    /* IPA reset */
#define RCU_AHB3RST_SDIO0RST            (1 << 2)    /* SDIO0 reset */
#define RCU_AHB3RST_MDMARST             (1 << 3)    /* MDMA reset */
#define RCU_AHB3RST_OSPIMRST            (1 << 4)    /* OSPIM reset */
#define RCU_AHB3RST_OSPI0RST            (1 << 5)    /* OSPI0 reset */
#define RCU_AHB3RST_OSPI1RST            (1 << 6)    /* OSPI1 reset */
#define RCU_AHB3RST_DSIRST              (1 << 7)    /* DSI reset */
#define RCU_AHB3RST_RTDEC0RST           (1 << 8)    /* RTDEC0 reset */
#define RCU_AHB3RST_RTDEC1RST           (1 << 9)    /* RTDEC1 reset */

/* AHB4RST register */

#define RCU_AHB4RST_PARST               (1 << 0)    /* GPIO port A reset */
#define RCU_AHB4RST_PBRST               (1 << 1)    /* GPIO port B reset */
#define RCU_AHB4RST_PCRST               (1 << 2)    /* GPIO port C reset */
#define RCU_AHB4RST_PDRST               (1 << 3)    /* GPIO port D reset */
#define RCU_AHB4RST_PERST               (1 << 4)    /* GPIO port E reset */
#define RCU_AHB4RST_PFRST               (1 << 5)    /* GPIO port F reset */
#define RCU_AHB4RST_PGRST               (1 << 6)    /* GPIO port G reset */
#define RCU_AHB4RST_PHRST               (1 << 7)    /* GPIO port H reset */
#define RCU_AHB4RST_PJRST               (1 << 8)    /* GPIO port J reset */
#define RCU_AHB4RST_PKRST               (1 << 9)    /* GPIO port K reset */
#define RCU_AHB4RST_CRCRST              (1 << 14)   /* CRC reset */
#define RCU_AHB4RST_HWSEMRST            (1 << 15)   /* HWSEM reset */

/* APB1RST register */

#define RCU_APB1RST_TIMER1RST           (1 << 0)    /* TIMER1 reset */
#define RCU_APB1RST_TIMER2RST           (1 << 1)    /* TIMER2 reset */
#define RCU_APB1RST_TIMER3RST           (1 << 2)    /* TIMER3 reset */
#define RCU_APB1RST_TIMER4RST           (1 << 3)    /* TIMER4 reset */
#define RCU_APB1RST_TIMER5RST           (1 << 4)    /* TIMER5 reset */
#define RCU_APB1RST_TIMER6RST           (1 << 5)    /* TIMER6 reset */
#define RCU_APB1RST_TIMER22RST          (1 << 6)    /* TIMER22 reset */
#define RCU_APB1RST_TIMER23RST          (1 << 7)    /* TIMER23 reset */
#define RCU_APB1RST_TIMER30RST          (1 << 8)    /* TIMER30 reset */
#define RCU_APB1RST_TIMER31RST          (1 << 9)    /* TIMER31 reset */
#define RCU_APB1RST_TIMER50RST          (1 << 10)   /* TIMER50 reset */
#define RCU_APB1RST_TIMER51RST          (1 << 11)   /* TIMER51 reset */
#define RCU_APB1RST_RSPDIFRST           (1 << 13)   /* RSPDIF reset */
#define RCU_APB1RST_SPI1RST             (1 << 14)   /* SPI1 reset */
#define RCU_APB1RST_SPI2RST             (1 << 15)   /* SPI2 reset */
#define RCU_APB1RST_MDIORST             (1 << 16)   /* MDIO reset */
#define RCU_APB1RST_USART1RST           (1 << 17)   /* USART1 reset */
#define RCU_APB1RST_USART2RST           (1 << 18)   /* USART2 reset */
#define RCU_APB1RST_UART3RST            (1 << 19)   /* UART3 reset */
#define RCU_APB1RST_UART4RST            (1 << 20)   /* UART4 reset */
#define RCU_APB1RST_I2C0RST             (1 << 21)   /* I2C0 reset */
#define RCU_APB1RST_I2C1RST             (1 << 22)   /* I2C1 reset */
#define RCU_APB1RST_I2C2RST             (1 << 23)   /* I2C2 reset */
#define RCU_APB1RST_I2C3RST             (1 << 24)   /* I2C3 reset */
#define RCU_APB1RST_CTCRST              (1 << 27)   /* CTC reset */
#define RCU_APB1RST_DACRST              (1 << 29)   /* DAC reset */
#define RCU_APB1RST_UART6RST            (1 << 30)   /* UART6 reset */
#define RCU_APB1RST_UART7RST            (1 << 31)   /* UART7 reset */

/* APB2RST register */

#define RCU_APB2RST_TIMER0RST           (1 << 0)    /* TIMER0 reset */
#define RCU_APB2RST_TIMER7RST           (1 << 1)    /* TIMER7 reset */
#define RCU_APB2RST_USART0RST           (1 << 4)    /* USART0 reset */
#define RCU_APB2RST_USART5RST           (1 << 5)    /* USART5 reset */
#define RCU_APB2RST_ADC0RST             (1 << 8)    /* ADC0 reset */
#define RCU_APB2RST_ADC1RST             (1 << 9)    /* ADC1 reset */
#define RCU_APB2RST_ADC2RST             (1 << 10)   /* ADC2 reset */
#define RCU_APB2RST_SPI0RST             (1 << 12)   /* SPI0 reset */
#define RCU_APB2RST_SPI3RST             (1 << 13)   /* SPI3 reset */
#define RCU_APB2RST_SAI3RST             (1 << 15)   /* SAI3 reset */
#define RCU_APB2RST_TIMER14RST          (1 << 16)   /* TIMER14 reset */
#define RCU_APB2RST_TIMER15RST          (1 << 17)   /* TIMER15 reset */
#define RCU_APB2RST_TIMER16RST          (1 << 18)   /* TIMER16 reset */
#define RCU_APB2RST_HPDFRST             (1 << 19)   /* HPDF reset */
#define RCU_APB2RST_SPI4RST             (1 << 20)   /* SPI4 reset */
#define RCU_APB2RST_SPI5RST             (1 << 21)   /* SPI5 reset */
#define RCU_APB2RST_SAI0RST             (1 << 22)   /* SAI0 reset */
#define RCU_APB2RST_SAI1RST             (1 << 23)   /* SAI1 reset */
#define RCU_APB2RST_SAI2RST             (1 << 24)   /* SAI2 reset */
#define RCU_APB2RST_TIMER40RST          (1 << 25)   /* TIMER40 reset */
#define RCU_APB2RST_TIMER41RST          (1 << 26)   /* TIMER41 reset */
#define RCU_APB2RST_TIMER42RST          (1 << 27)   /* TIMER42 reset */
#define RCU_APB2RST_TIMER43RST          (1 << 28)   /* TIMER43 reset */
#define RCU_APB2RST_TIMER44RST          (1 << 29)   /* TIMER44 reset */
#define RCU_APB2RST_EDOUTRST            (1 << 30)   /* EDOUT reset */
#define RCU_APB2RST_TRIGSELRST          (1 << 31)   /* TRIGSEL reset */

/* APB3RST register */

#define RCU_APB3RST_TLIRST              (1 << 0)    /* TLI reset */
#define RCU_APB3RST_WWDGTRST            (1 << 1)    /* WWDGT reset */

/* APB4RST register */

#define RCU_APB4RST_SYSCFGRST           (1 << 0)    /* SYSCFG reset */
#define RCU_APB4RST_CMPRST              (1 << 1)    /* CMP reset */
#define RCU_APB4RST_VREFRST             (1 << 2)    /* VREF reset */
#define RCU_APB4RST_LPDTSRST            (1 << 3)    /* LPDTS reset */
#define RCU_APB4RST_PMURST              (1 << 4)    /* PMU reset */

/* AHB1EN register */

#define RCU_AHB1EN_ENET1EN              (1 << 0)    /* ENET1 clock enable */
#define RCU_AHB1EN_ENET1TXEN            (1 << 1)
#define RCU_AHB1EN_ENET1RXEN            (1 << 2)
#define RCU_AHB1EN_ENET1PTPEN           (1 << 3)
#define RCU_AHB1EN_USBHS0EN             (1 << 14)   /* USBHS0 clock enable */
#define RCU_AHB1EN_USBHS0ULPIEN         (1 << 15)
#define RCU_AHB1EN_DMA0EN               (1 << 21)   /* DMA0 clock enable */
#define RCU_AHB1EN_DMA1EN               (1 << 22)   /* DMA1 clock enable */
#define RCU_AHB1EN_DMAMUXEN             (1 << 23)   /* DMAMUX clock enable */
#define RCU_AHB1EN_ENET0EN              (1 << 25)   /* ENET0 clock enable */
#define RCU_AHB1EN_ENET0TXEN            (1 << 26)
#define RCU_AHB1EN_ENET0RXEN            (1 << 27)
#define RCU_AHB1EN_ENET0PTPEN           (1 << 28)
#define RCU_AHB1EN_USBHS1EN             (1 << 29)   /* USBHS1 clock enable */
#define RCU_AHB1EN_USBHS1ULPIEN         (1 << 30)

/* AHB2EN register */

#define RCU_AHB2EN_DCIEN                (1 << 0)    /* DCI clock enable */
#define RCU_AHB2EN_FACEN                (1 << 1)    /* FAC clock enable */
#define RCU_AHB2EN_SDIO1EN              (1 << 2)    /* SDIO1 clock enable */
#define RCU_AHB2EN_CAUEN                (1 << 3)    /* CAU clock enable */
#define RCU_AHB2EN_HAUEN                (1 << 4)    /* HAU clock enable */
#define RCU_AHB2EN_GPSIEN               (1 << 5)    /* GPSI clock enable */
#define RCU_AHB2EN_TRNGEN               (1 << 6)    /* TRNG clock enable */
#define RCU_AHB2EN_TMUEN                (1 << 7)    /* TMU clock enable */
#define RCU_AHB2EN_RAMECCMU1EN          (1 << 8)
#define RCU_AHB2EN_PKCAUEN              (1 << 9)    /* PKCAU clock enable */
#define RCU_AHB2EN_FFTEN                (1 << 10)   /* FFT clock enable */
#define RCU_AHB2EN_ESCEN                (1 << 12)   /* ESC clock enable */

/* AHB3EN register */

#define RCU_AHB3EN_EXMCEN               (1 << 0)    /* EXMC clock enable */
#define RCU_AHB3EN_IPAEN                (1 << 1)    /* IPA clock enable */
#define RCU_AHB3EN_SDIO0EN              (1 << 2)    /* SDIO0 clock enable */
#define RCU_AHB3EN_MDMAEN               (1 << 3)    /* MDMA clock enable */
#define RCU_AHB3EN_OSPIMEN              (1 << 4)    /* OSPIM clock enable */
#define RCU_AHB3EN_OSPI0EN              (1 << 5)    /* OSPI0 clock enable */
#define RCU_AHB3EN_OSPI1EN              (1 << 6)    /* OSPI1 clock enable */
#define RCU_AHB3EN_DSIEN                (1 << 7)    /* DSI clock enable */
#define RCU_AHB3EN_RTDEC0EN             (1 << 8)    /* RTDEC0 clock enable */
#define RCU_AHB3EN_RTDEC1EN             (1 << 9)    /* RTDEC1 clock enable */
#define RCU_AHB3EN_RAMECCMU0EN          (1 << 10)
#define RCU_AHB3EN_CPUEN                (1 << 15)   /* CPU clock enable */

/* AHB4EN register */

#define RCU_AHB4EN_PAEN                 (1 << 0)    /* GPIO port A enable */
#define RCU_AHB4EN_PBEN                 (1 << 1)    /* GPIO port B enable */
#define RCU_AHB4EN_PCEN                 (1 << 2)    /* GPIO port C enable */
#define RCU_AHB4EN_PDEN                 (1 << 3)    /* GPIO port D enable */
#define RCU_AHB4EN_PEEN                 (1 << 4)    /* GPIO port E enable */
#define RCU_AHB4EN_PFEN                 (1 << 5)    /* GPIO port F enable */
#define RCU_AHB4EN_PGEN                 (1 << 6)    /* GPIO port G enable */
#define RCU_AHB4EN_PHEN                 (1 << 7)    /* GPIO port H enable */
#define RCU_AHB4EN_PJEN                 (1 << 8)    /* GPIO port J enable */
#define RCU_AHB4EN_PKEN                 (1 << 9)    /* GPIO port K enable */
#define RCU_AHB4EN_BKPSRAMEN            (1 << 13)   /* Backup SRAM enable */
#define RCU_AHB4EN_CRCEN                (1 << 14)   /* CRC enable */
#define RCU_AHB4EN_HWSEMEN              (1 << 15)   /* HWSEM enable */

/* APB1EN register */

#define RCU_APB1EN_TIMER1EN             (1 << 0)    /* TIMER1 enable */
#define RCU_APB1EN_TIMER2EN             (1 << 1)    /* TIMER2 enable */
#define RCU_APB1EN_TIMER3EN             (1 << 2)    /* TIMER3 enable */
#define RCU_APB1EN_TIMER4EN             (1 << 3)    /* TIMER4 enable */
#define RCU_APB1EN_TIMER5EN             (1 << 4)    /* TIMER5 enable */
#define RCU_APB1EN_TIMER6EN             (1 << 5)    /* TIMER6 enable */
#define RCU_APB1EN_TIMER22EN            (1 << 6)    /* TIMER22 enable */
#define RCU_APB1EN_TIMER23EN            (1 << 7)    /* TIMER23 enable */
#define RCU_APB1EN_TIMER30EN            (1 << 8)    /* TIMER30 enable */
#define RCU_APB1EN_TIMER31EN            (1 << 9)    /* TIMER31 enable */
#define RCU_APB1EN_TIMER50EN            (1 << 10)   /* TIMER50 enable */
#define RCU_APB1EN_TIMER51EN            (1 << 11)   /* TIMER51 enable */
#define RCU_APB1EN_RSPDIFEN             (1 << 13)   /* RSPDIF enable */
#define RCU_APB1EN_SPI1EN               (1 << 14)   /* SPI1 enable */
#define RCU_APB1EN_SPI2EN               (1 << 15)   /* SPI2 enable */
#define RCU_APB1EN_MDIOEN               (1 << 16)   /* MDIO enable */
#define RCU_APB1EN_USART1EN             (1 << 17)   /* USART1 enable */
#define RCU_APB1EN_USART2EN             (1 << 18)   /* USART2 enable */
#define RCU_APB1EN_UART3EN              (1 << 19)   /* UART3 enable */
#define RCU_APB1EN_UART4EN              (1 << 20)   /* UART4 enable */
#define RCU_APB1EN_I2C0EN               (1 << 21)   /* I2C0 enable */
#define RCU_APB1EN_I2C1EN               (1 << 22)   /* I2C1 enable */
#define RCU_APB1EN_I2C2EN               (1 << 23)   /* I2C2 enable */
#define RCU_APB1EN_I2C3EN               (1 << 24)   /* I2C3 enable */
#define RCU_APB1EN_CTCEN                (1 << 27)   /* CTC enable */
#define RCU_APB1EN_DACHOLDEN            (1 << 28)
#define RCU_APB1EN_DACEN                (1 << 29)   /* DAC enable */
#define RCU_APB1EN_UART6EN              (1 << 30)   /* UART6 enable */
#define RCU_APB1EN_UART7EN              (1 << 31)   /* UART7 enable */

/* APB2EN register */

#define RCU_APB2EN_TIMER0EN             (1 << 0)    /* TIMER0 enable */
#define RCU_APB2EN_TIMER7EN             (1 << 1)    /* TIMER7 enable */
#define RCU_APB2EN_USART0EN             (1 << 4)    /* USART0 enable */
#define RCU_APB2EN_USART5EN             (1 << 5)    /* USART5 enable */
#define RCU_APB2EN_ADC0EN               (1 << 8)    /* ADC0 enable */
#define RCU_APB2EN_ADC1EN               (1 << 9)    /* ADC1 enable */
#define RCU_APB2EN_ADC2EN               (1 << 10)   /* ADC2 enable */
#define RCU_APB2EN_SPI0EN               (1 << 12)   /* SPI0 enable */
#define RCU_APB2EN_SPI3EN               (1 << 13)   /* SPI3 enable */
#define RCU_APB2EN_SAI3EN               (1 << 15)   /* SAI3 enable */
#define RCU_APB2EN_TIMER14EN            (1 << 16)   /* TIMER14 enable */
#define RCU_APB2EN_TIMER15EN            (1 << 17)   /* TIMER15 enable */
#define RCU_APB2EN_TIMER16EN            (1 << 18)   /* TIMER16 enable */
#define RCU_APB2EN_HPDFEN               (1 << 19)   /* HPDF enable */
#define RCU_APB2EN_SPI4EN               (1 << 20)   /* SPI4 enable */
#define RCU_APB2EN_SPI5EN               (1 << 21)   /* SPI5 enable */
#define RCU_APB2EN_SAI0EN               (1 << 22)   /* SAI0 enable */
#define RCU_APB2EN_SAI1EN               (1 << 23)   /* SAI1 enable */
#define RCU_APB2EN_SAI2EN               (1 << 24)   /* SAI2 enable */
#define RCU_APB2EN_TIMER40EN            (1 << 25)   /* TIMER40 enable */
#define RCU_APB2EN_TIMER41EN            (1 << 26)   /* TIMER41 enable */
#define RCU_APB2EN_TIMER42EN            (1 << 27)   /* TIMER42 enable */
#define RCU_APB2EN_TIMER43EN            (1 << 28)   /* TIMER43 enable */
#define RCU_APB2EN_TIMER44EN            (1 << 29)   /* TIMER44 enable */
#define RCU_APB2EN_EDOUTEN              (1 << 30)   /* EDOUT enable */
#define RCU_APB2EN_TRGSELEN             (1 << 31)   /* TRGSEL enable */

/* APB3EN register */

#define RCU_APB3EN_TLIEN                (1 << 0)    /* TLI enable */
#define RCU_APB3EN_WWDGTEN              (1 << 1)    /* WWDGT enable */

/* APB4EN register */

#define RCU_APB4EN_SYSCFGEN             (1 << 0)    /* SYSCFG enable */
#define RCU_APB4EN_CMPEN                (1 << 1)    /* CMP enable */
#define RCU_APB4EN_VREFEN               (1 << 2)    /* VREF enable */
#define RCU_APB4EN_LPDTSEN              (1 << 3)    /* LPDTS enable */
#define RCU_APB4EN_PMUEN                (1 << 4)    /* PMU enable */

/* BDCTL register */

#define RCU_BDCTL_LXTALEN               (1 << 0)    /* LXTAL enable */
#define RCU_BDCTL_LXTALSTB              (1 << 1)
#define RCU_BDCTL_LXTALBPS              (1 << 2)
#define RCU_BDCTL_LXTALDRI_SHIFT        (3)
#define RCU_BDCTL_LXTALDRI_MASK         (0x3 << RCU_BDCTL_LXTALDRI_SHIFT)
#define RCU_BDCTL_LCKMEN                (1 << 5)
#define RCU_BDCTL_LCKMD                 (1 << 6)
#define RCU_BDCTL_LXTALRDYRST           (1 << 7)    /* LXTAL ready reset */
#define RCU_BDCTL_RTCSRC_SHIFT          (8)
#define RCU_BDCTL_RTCSRC_MASK           (0x3 << RCU_BDCTL_RTCSRC_SHIFT)
#  define RCU_BDCTL_RTCSRC_NONE         (0x0 << RCU_BDCTL_RTCSRC_SHIFT)
#  define RCU_BDCTL_RTCSRC_LXTAL        (0x1 << RCU_BDCTL_RTCSRC_SHIFT)
#  define RCU_BDCTL_RTCSRC_IRC32K       (0x2 << RCU_BDCTL_RTCSRC_SHIFT)
#  define RCU_BDCTL_RTCSRC_HXTAL        (0x3 << RCU_BDCTL_RTCSRC_SHIFT)
#define RCU_BDCTL_LXTALSTARTON          (1 << 10)
#define RCU_BDCTL_RTCEN                 (1 << 15)   /* RTC clock enable */
#define RCU_BDCTL_BKPRST                (1 << 16)   /* Backup domain reset */

/* RSTSCK register */

#define RCU_RSTSCK_IRC32KEN             (1 << 0)    /* IRC32K enable */
#define RCU_RSTSCK_IRC32KSTB            (1 << 1)
#define RCU_RSTSCK_RSTFC                (1 << 24)   /* Reset flag clear */
#define RCU_RSTSCK_BORRSTF              (1 << 25)   /* BOR reset flag */
#define RCU_RSTSCK_EPRSTF               (1 << 26)
#define RCU_RSTSCK_PORRSTF              (1 << 27)   /* Power reset flag */
#define RCU_RSTSCK_SWRSTF               (1 << 28)   /* Software reset flag */
#define RCU_RSTSCK_FWDGTRSTF            (1 << 29)
#define RCU_RSTSCK_WWDGTRSTF            (1 << 30)
#define RCU_RSTSCK_LPRSTF               (1 << 31)   /* Low-power reset flag */

/* PLLADDCTL register */

#define RCU_PLLADDCTL_PLL0Q_SHIFT       (0)
#define RCU_PLLADDCTL_PLL0Q_MASK        (0x7f << RCU_PLLADDCTL_PLL0Q_SHIFT)
#define RCU_PLLADDCTL_PLL1Q_SHIFT       (8)
#define RCU_PLLADDCTL_PLL1Q_MASK        (0x7f << RCU_PLLADDCTL_PLL1Q_SHIFT)
#define RCU_PLLADDCTL_PLL2Q_SHIFT       (16)
#define RCU_PLLADDCTL_PLL2Q_MASK        (0x7f << RCU_PLLADDCTL_PLL2Q_SHIFT)
#define RCU_PLLADDCTL_PLL0QEN           (1 << 23)
#define RCU_PLLADDCTL_PLL0REN           (1 << 24)
#define RCU_PLLADDCTL_PLL0PEN           (1 << 25)
#define RCU_PLLADDCTL_PLL1QEN           (1 << 26)
#define RCU_PLLADDCTL_PLL1REN           (1 << 27)
#define RCU_PLLADDCTL_PLL1PEN           (1 << 28)
#define RCU_PLLADDCTL_PLL2QEN           (1 << 29)
#define RCU_PLLADDCTL_PLL2REN           (1 << 30)
#define RCU_PLLADDCTL_PLL2PEN           (1 << 31)

/* PLL1 register */

#define RCU_PLL1_PLL1PSC_SHIFT          (0)
#define RCU_PLL1_PLL1PSC_MASK           (0x3f << RCU_PLL1_PLL1PSC_SHIFT)
#define RCU_PLL1_PLL1N_SHIFT            (6)
#define RCU_PLL1_PLL1N_MASK             (0x1ff << RCU_PLL1_PLL1N_SHIFT)
#define RCU_PLL1_PLL1P_SHIFT            (16)
#define RCU_PLL1_PLL1P_MASK             (0x7f << RCU_PLL1_PLL1P_SHIFT)
#define RCU_PLL1_PLL1R_SHIFT            (24)
#define RCU_PLL1_PLL1R_MASK             (0x7f << RCU_PLL1_PLL1R_SHIFT)

/* PLL2 register */

#define RCU_PLL2_PLL2PSC_SHIFT          (0)
#define RCU_PLL2_PLL2PSC_MASK           (0x3f << RCU_PLL2_PLL2PSC_SHIFT)
#define RCU_PLL2_PLL2N_SHIFT            (6)
#define RCU_PLL2_PLL2N_MASK             (0x1ff << RCU_PLL2_PLL2N_SHIFT)
#define RCU_PLL2_PLL2P_SHIFT            (16)
#define RCU_PLL2_PLL2P_MASK             (0x7f << RCU_PLL2_PLL2P_SHIFT)
#define RCU_PLL2_PLL2R_SHIFT            (24)
#define RCU_PLL2_PLL2R_MASK             (0x7f << RCU_PLL2_PLL2R_SHIFT)

/* CFG1 register */

#define RCU_CFG1_USART0SEL_SHIFT        (0)
#define RCU_CFG1_USART0SEL_MASK         (0x3 << RCU_CFG1_USART0SEL_SHIFT)
#define RCU_CFG1_DSIPRESEL              (1 << 3)
#define RCU_CFG1_RSPDIFSEL_SHIFT        (4)
#define RCU_CFG1_RSPDIFSEL_MASK         (0x3 << RCU_CFG1_RSPDIFSEL_SHIFT)
#define RCU_CFG1_NVMC_ECNVMSEL_SHIFT    (6)
#define RCU_CFG1_NVMC_ECNVMSEL_MASK     (0x3 << RCU_CFG1_NVMC_ECNVMSEL_SHIFT)
#define RCU_CFG1_CAN0SEL_SHIFT          (8)
#define RCU_CFG1_CAN0SEL_MASK           (0x3 << RCU_CFG1_CAN0SEL_SHIFT)
#define RCU_CFG1_CAN1SEL_SHIFT          (10)
#define RCU_CFG1_CAN1SEL_MASK           (0x3 << RCU_CFG1_CAN1SEL_SHIFT)
#define RCU_CFG1_CAN2SEL_SHIFT          (12)
#define RCU_CFG1_CAN2SEL_MASK           (0x3 << RCU_CFG1_CAN2SEL_SHIFT)
#define RCU_CFG1_PERSEL_SHIFT           (14)
#define RCU_CFG1_PERSEL_MASK            (0x3 << RCU_CFG1_PERSEL_SHIFT)
#define RCU_CFG1_PLL2RDIV_SHIFT         (16)
#define RCU_CFG1_PLL2RDIV_MASK          (0x3 << RCU_CFG1_PLL2RDIV_SHIFT)
#define RCU_CFG1_USART1SEL_SHIFT        (18)
#define RCU_CFG1_USART1SEL_MASK         (0x3 << RCU_CFG1_USART1SEL_SHIFT)
#define RCU_CFG1_USART2SEL_SHIFT        (20)
#define RCU_CFG1_USART2SEL_MASK         (0x3 << RCU_CFG1_USART2SEL_SHIFT)
#define RCU_CFG1_USART5SEL_SHIFT        (22)
#define RCU_CFG1_USART5SEL_MASK         (0x3 << RCU_CFG1_USART5SEL_SHIFT)
#define RCU_CFG1_TIMERSEL               (1 << 24)
#define RCU_CFG1_ESCDIV_SHIFT           (26)
#define RCU_CFG1_ESCDIV_MASK            (0x7 << RCU_CFG1_ESCDIV_SHIFT)
#define RCU_CFG1_ESCSEL_SHIFT           (29)
#define RCU_CFG1_ESCSEL_MASK            (0x3 << RCU_CFG1_ESCSEL_SHIFT)
#define RCU_CFG1_HPDFSEL                (1 << 31)

/* CFG2 register */

#define RCU_CFG2_CKOUT0DIV_SHIFT        (0)
#define RCU_CFG2_CKOUT0DIV_MASK         (0xf << RCU_CFG2_CKOUT0DIV_SHIFT)
#define RCU_CFG2_CKOUT0SEL_SHIFT        (4)
#define RCU_CFG2_CKOUT0SEL_MASK         (0x7 << RCU_CFG2_CKOUT0SEL_SHIFT)
#define RCU_CFG2_CKOUT1DIV_SHIFT        (8)
#define RCU_CFG2_CKOUT1DIV_MASK         (0xf << RCU_CFG2_CKOUT1DIV_SHIFT)
#define RCU_CFG2_CKOUT1SEL_SHIFT        (12)
#define RCU_CFG2_CKOUT1SEL_MASK         (0x7 << RCU_CFG2_CKOUT1SEL_SHIFT)
#define RCU_CFG2_SAI0SEL_SHIFT          (16)
#define RCU_CFG2_SAI0SEL_MASK           (0x7 << RCU_CFG2_SAI0SEL_SHIFT)
#define RCU_CFG2_SAI1_3SEL_SHIFT        (20)
#define RCU_CFG2_SAI1_3SEL_MASK         (0x7 << RCU_CFG2_SAI1_3SEL_SHIFT)
#define RCU_CFG2_SAI2B0SEL_SHIFT        (24)
#define RCU_CFG2_SAI2B0SEL_MASK         (0x7 << RCU_CFG2_SAI2B0SEL_SHIFT)
#define RCU_CFG2_SAI2B1SEL_SHIFT        (28)
#define RCU_CFG2_SAI2B1SEL_MASK         (0x7 << RCU_CFG2_SAI2B1SEL_SHIFT)

/* CFG3 register */

#define RCU_CFG3_I2C1SEL_SHIFT          (0)
#define RCU_CFG3_I2C1SEL_MASK           (0x3 << RCU_CFG3_I2C1SEL_SHIFT)
#define RCU_CFG3_I2C2SEL_SHIFT          (2)
#define RCU_CFG3_I2C2SEL_MASK           (0x3 << RCU_CFG3_I2C2SEL_SHIFT)
#define RCU_CFG3_I2C3SEL_SHIFT          (4)
#define RCU_CFG3_I2C3SEL_MASK           (0x3 << RCU_CFG3_I2C3SEL_SHIFT)
#define RCU_CFG3_DSIDIV_SHIFT           (6)
#define RCU_CFG3_DSIDIV_MASK            (0xf << RCU_CFG3_DSIDIV_SHIFT)
#define RCU_CFG3_SDIO1SEL               (1 << 12)
#define RCU_CFG3_DSPWUSSEL              (1 << 24)
#define RCU_CFG3_ADC01SEL_SHIFT         (26)
#define RCU_CFG3_ADC01SEL_MASK          (0x3 << RCU_CFG3_ADC01SEL_SHIFT)
#define RCU_CFG3_ADC2SEL_SHIFT          (28)
#define RCU_CFG3_ADC2SEL_MASK           (0x3 << RCU_CFG3_ADC2SEL_SHIFT)

/* PLLALL register */

#define RCU_PLLALL_PLL0RNG_SHIFT        (0)
#define RCU_PLLALL_PLL0RNG_MASK         (0x3 << RCU_PLLALL_PLL0RNG_SHIFT)
#define RCU_PLLALL_PLL0VCOSEL           (1 << 2)    /* PLL0 VCO selection */
#define RCU_PLLALL_PLL1RNG_SHIFT        (4)
#define RCU_PLLALL_PLL1RNG_MASK         (0x3 << RCU_PLLALL_PLL1RNG_SHIFT)
#define RCU_PLLALL_PLL1VCOSEL           (1 << 6)    /* PLL1 VCO selection */
#define RCU_PLLALL_PLL2RNG_SHIFT        (8)
#define RCU_PLLALL_PLL2RNG_MASK         (0x3 << RCU_PLLALL_PLL2RNG_SHIFT)
#define RCU_PLLALL_PLL2VCOSEL           (1 << 10)   /* PLL2 VCO selection */
#define RCU_PLLALL_PLLSEL_SHIFT         (16)
#define RCU_PLLALL_PLLSEL_MASK          (0x3 << RCU_PLLALL_PLLSEL_SHIFT)

/* PLL0FRA register */

#define RCU_PLL0FRA_PLL0FRAN_SHIFT      (0)
#define RCU_PLL0FRA_PLL0FRAN_MASK       (0x1fff << RCU_PLL0FRA_PLL0FRAN_SHIFT)
#define RCU_PLL0FRA_PLL0FRAEN           (1 << 15)

/* PLL1FRA register */

#define RCU_PLL1FRA_PLL1FRAN_SHIFT      (0)
#define RCU_PLL1FRA_PLL1FRAN_MASK       (0x1fff << RCU_PLL1FRA_PLL1FRAN_SHIFT)
#define RCU_PLL1FRA_PLL1FRAEN           (1 << 15)

/* PLL2FRA register */

#define RCU_PLL2FRA_PLL2FRAN_SHIFT      (0)
#define RCU_PLL2FRA_PLL2FRAN_MASK       (0x1fff << RCU_PLL2FRA_PLL2FRAN_SHIFT)
#define RCU_PLL2FRA_PLL2FRAEN           (1 << 15)

/* ADDCTL0 register */

#define RCU_ADDCTL0_CK48MSEL            (1 << 0)
#define RCU_ADDCTL0_PLL48MSEL           (1 << 1)
#define RCU_ADDCTL0_IRC48MEN            (1 << 16)
#define RCU_ADDCTL0_IRC48MSTB           (1 << 17)
#define RCU_ADDCTL0_IRC48MCALB_SHIFT    (24)
#define RCU_ADDCTL0_IRC48MCALB_MASK     (0xff << RCU_ADDCTL0_IRC48MCALB_SHIFT)

/* ADDCTL1 register */

#define RCU_ADDCTL1_LPIRC4MEN           (1 << 0)    /* LPIRC4M clock enable */
#define RCU_ADDCTL1_LPIRC4MSTB          (1 << 1)
#define RCU_ADDCTL1_LPIRC4MADJ_SHIFT    (2)
#define RCU_ADDCTL1_LPIRC4MADJ_MASK     (0x3f << RCU_ADDCTL1_LPIRC4MADJ_SHIFT)
#define RCU_ADDCTL1_LPIRC4MCAL_SHIFT    (8)
#define RCU_ADDCTL1_LPIRC4MCAL_MASK     (0xff << RCU_ADDCTL1_LPIRC4MCAL_SHIFT)
#define RCU_ADDCTL1_IRC64MDIV_SHIFT     (16)        /* IRC64M clock divider */
#define RCU_ADDCTL1_IRC64MDIV_MASK      (0x3 << RCU_ADDCTL1_IRC64MDIV_SHIFT)
#define RCU_ADDCTL1_LPIRC4MDSPEN        (1 << 20)
#define RCU_ADDCTL1_PLLUSBHS0EN         (1 << 28)
#define RCU_ADDCTL1_PLLUSBHS0STB        (1 << 29)

/* ADDINT register */

#define RCU_ADDINT_PLLUSBHS0STBIF       (1 << 4)
#define RCU_ADDINT_IRC48MSTBIF          (1 << 6)
#define RCU_ADDINT_PLLUSBHS0STBIE       (1 << 12)
#define RCU_ADDINT_IRC48MSTBIE          (1 << 14)
#define RCU_ADDINT_PLLUSBHS0STBIC       (1 << 20)
#define RCU_ADDINT_IRC48MSTBIC          (1 << 22)

/* CFG4 register */

#define RCU_CFG4_SDIO0SEL               (1 << 0)
#define RCU_CFG4_OSPISEL_SHIFT          (1)
#define RCU_CFG4_OSPISEL_MASK           (0x3 << RCU_CFG4_OSPISEL_SHIFT)
#define RCU_CFG4_EXMCSEL_SHIFT          (8)
#define RCU_CFG4_EXMCSEL_MASK           (0x3 << RCU_CFG4_EXMCSEL_SHIFT)

/* USBCLKCTL register */

#define RCU_USBCLKCTL_USBHS0SEL         (1 << 1)
#define RCU_USBCLKCTL_PLLUSBHS0PRESEL   (1 << 3)
#define RCU_USBCLKCTL_USBHS0SWEN        (1 << 4)
#define RCU_USBCLKCTL_USBHS048MSEL_SHIFT (5)
#define RCU_USBCLKCTL_USBHS048MSEL_MASK \
          (0x3 << RCU_USBCLKCTL_USBHS048MSEL_SHIFT)
#define RCU_USBCLKCTL_USBHS148MSEL_SHIFT (13)
#define RCU_USBCLKCTL_USBHS148MSEL_MASK \
          (0x3 << RCU_USBCLKCTL_USBHS148MSEL_SHIFT)
#define RCU_USBCLKCTL_USBHS0PSC_SHIFT   (16)
#define RCU_USBCLKCTL_USBHS0PSC_MASK    (0x7 << RCU_USBCLKCTL_USBHS0PSC_SHIFT)
#define RCU_USBCLKCTL_USBHS1PSC_SHIFT   (19)
#define RCU_USBCLKCTL_USBHS1PSC_MASK    (0x7 << RCU_USBCLKCTL_USBHS1PSC_SHIFT)

/* PLLUSBCFG register */

#define RCU_PLLUSBCFG_PLLUSBHS0PREDV_SHIFT (0)
#define RCU_PLLUSBCFG_PLLUSBHS0PREDV_MASK \
          (0xf << RCU_PLLUSBCFG_PLLUSBHS0PREDV_SHIFT)
#define RCU_PLLUSBCFG_USBHS0DV_SHIFT    (4)         /* USBHS0 clock divider */
#define RCU_PLLUSBCFG_USBHS0DV_MASK     (0x7 << RCU_PLLUSBCFG_USBHS0DV_SHIFT)
#define RCU_PLLUSBCFG_PLLUSBHS0MF_SHIFT (8)
#define RCU_PLLUSBCFG_PLLUSBHS0MF_MASK \
          (0x7f << RCU_PLLUSBCFG_PLLUSBHS0MF_SHIFT)

/* ADDAPB2RST register */

#define RCU_ADDAPB2RST_CAN0RST          (1 << 0)    /* CAN0 reset */
#define RCU_ADDAPB2RST_CAN1RST          (1 << 1)    /* CAN1 reset */
#define RCU_ADDAPB2RST_CAN2RST          (1 << 2)    /* CAN2 reset */
#define RCU_ADDAPB2RST_AFMTRST          (1 << 16)   /* AFMT reset */
#define RCU_ADDAPB2RST_TFMTRST          (1 << 17)   /* TFMT reset */
#define RCU_ADDAPB2RST_ENDATRST         (1 << 18)   /* ENDAT reset */
#define RCU_ADDAPB2RST_BISSRST          (1 << 19)   /* BISS reset */
#define RCU_ADDAPB2RST_HDSLRST          (1 << 20)   /* HDSL reset */
#define RCU_ADDAPB2RST_RDCMRST          (1 << 21)   /* RDCM reset */

/* ADDAPB2EN register */

#define RCU_ADDAPB2EN_CAN0EN            (1 << 0)    /* CAN0 clock enable */
#define RCU_ADDAPB2EN_CAN1EN            (1 << 1)    /* CAN1 clock enable */
#define RCU_ADDAPB2EN_CAN2EN            (1 << 2)    /* CAN2 clock enable */
#define RCU_ADDAPB2EN_AFMTEN            (1 << 16)   /* AFMT clock enable */
#define RCU_ADDAPB2EN_TFMTEN            (1 << 17)   /* TFMT clock enable */
#define RCU_ADDAPB2EN_ENDATEN           (1 << 18)   /* ENDAT clock enable */
#define RCU_ADDAPB2EN_BISSEN            (1 << 19)   /* BISS clock enable */
#define RCU_ADDAPB2EN_HDSLEN            (1 << 20)   /* HDSL clock enable */
#define RCU_ADDAPB2EN_RDCMEN            (1 << 21)   /* RDCM clock enable */

/* CFG5 register */

#define RCU_CFG5_SPI0SEL_SHIFT          (0)
#define RCU_CFG5_SPI0SEL_MASK           (0x7 << RCU_CFG5_SPI0SEL_SHIFT)
#define RCU_CFG5_SPI1SEL_SHIFT          (4)
#define RCU_CFG5_SPI1SEL_MASK           (0x7 << RCU_CFG5_SPI1SEL_SHIFT)
#define RCU_CFG5_SPI2SEL_SHIFT          (8)
#define RCU_CFG5_SPI2SEL_MASK           (0x7 << RCU_CFG5_SPI2SEL_SHIFT)
#define RCU_CFG5_SPI3SEL_SHIFT          (12)
#define RCU_CFG5_SPI3SEL_MASK           (0x7 << RCU_CFG5_SPI3SEL_SHIFT)
#define RCU_CFG5_SPI4SEL_SHIFT          (16)
#define RCU_CFG5_SPI4SEL_MASK           (0x7 << RCU_CFG5_SPI4SEL_SHIFT)
#define RCU_CFG5_SPI5SEL_SHIFT          (20)
#define RCU_CFG5_SPI5SEL_MASK           (0x7 << RCU_CFG5_SPI5SEL_SHIFT)

/* CFG6 register */

#define RCU_CFG6_ENCODERSEL_SHIFT       (0)
#define RCU_CFG6_ENCODERSEL_MASK        (0x3 << RCU_CFG6_ENCODERSEL_SHIFT)
#  define RCU_CFG6_ENCODERSEL_CKSYS     (0 << RCU_CFG6_ENCODERSEL_SHIFT)
#  define RCU_CFG6_ENCODERSEL_PLL0Q     (1 << RCU_CFG6_ENCODERSEL_SHIFT)
#  define RCU_CFG6_ENCODERSEL_PLL1R     (2 << RCU_CFG6_ENCODERSEL_SHIFT)
#  define RCU_CFG6_ENCODERSEL_PLL2R     (3 << RCU_CFG6_ENCODERSEL_SHIFT)
#define RCU_CFG6_HDSLSEL_SHIFT          (2)
#define RCU_CFG6_HDSLSEL_MASK           (0x3 << RCU_CFG6_HDSLSEL_SHIFT)
#define RCU_CFG6_AFMTDIV_SHIFT          (4)         /* AFMT divider */
#define RCU_CFG6_AFMTDIV_MASK           (0xf << RCU_CFG6_AFMTDIV_SHIFT)
#define RCU_CFG6_TFMTDIV_SHIFT          (8)         /* TFMT divider */
#define RCU_CFG6_TFMTDIV_MASK           (0xf << RCU_CFG6_TFMTDIV_SHIFT)
#define RCU_CFG6_ENDATDIV_SHIFT         (12)        /* ENDAT divider */
#define RCU_CFG6_ENDATDIV_MASK          (0xf << RCU_CFG6_ENDATDIV_SHIFT)
#define RCU_CFG6_HDSLDIV_SHIFT          (24)        /* HDSL divider */
#define RCU_CFG6_HDSLDIV_MASK           (0x7 << RCU_CFG6_HDSLDIV_SHIFT)

/* CKFMCFG0 register */

#define RCU_CKFMCFG0_IRC64MCKFMEN       (1 << 0)
#define RCU_CKFMCFG0_IRC64MCKFMC_SHIFT  (1)
#define RCU_CKFMCFG0_IRC64MCKFMC_MASK \
          (0x3 << RCU_CKFMCFG0_IRC64MCKFMC_SHIFT)
#define RCU_CKFMCFG0_IRC64MCKFFF        (1 << 3)
#define RCU_CKFMCFG0_IRC64MCKFFC        (1 << 4)
#define RCU_CKFMCFG0_IRC64MCKFFIE       (1 << 5)
#define RCU_CKFMCFG0_LPIRC4MCKFMEN      (1 << 16)
#define RCU_CKFMCFG0_LPIRC4MCKFMC_SHIFT (17)
#define RCU_CKFMCFG0_LPIRC4MCKFMC_MASK \
          (0x3 << RCU_CKFMCFG0_LPIRC4MCKFMC_SHIFT)
#define RCU_CKFMCFG0_LPIRC4MCKFFF       (1 << 19)
#define RCU_CKFMCFG0_LPIRC4MCKFFC       (1 << 20)
#define RCU_CKFMCFG0_LPIRC4MCKFFIE      (1 << 21)

/* CKFMCFG1 register */

#define RCU_CKFMCFG1_HXTALCKFMEN        (1 << 0)
#define RCU_CKFMCFG1_HXTALCKFMAX_SHIFT  (1)
#define RCU_CKFMCFG1_HXTALCKFMAX_MASK \
          (0x7ff << RCU_CKFMCFG1_HXTALCKFMAX_SHIFT)
#define RCU_CKFMCFG1_HXTALCKFMIN_SHIFT  (12)
#define RCU_CKFMCFG1_HXTALCKFMIN_MASK \
          (0x7ff << RCU_CKFMCFG1_HXTALCKFMIN_SHIFT)
#define RCU_CKFMCFG1_HXTALCKFFIE        (1 << 23)
#define RCU_CKFMCFG1_HXTALCKFFF         (1 << 30)
#define RCU_CKFMCFG1_HXTALCKFFC         (1 << 31)

/* CKFMCFG2 register */

#define RCU_CKFMCFG2_PLL0PCKFMEN        (1 << 0)
#define RCU_CKFMCFG2_PLL0PCKFMAX_SHIFT  (1)
#define RCU_CKFMCFG2_PLL0PCKFMAX_MASK \
          (0x7ff << RCU_CKFMCFG2_PLL0PCKFMAX_SHIFT)
#define RCU_CKFMCFG2_PLL0PCKFMIN_SHIFT  (12)
#define RCU_CKFMCFG2_PLL0PCKFMIN_MASK \
          (0x7ff << RCU_CKFMCFG2_PLL0PCKFMIN_SHIFT)
#define RCU_CKFMCFG2_PLL0PCKFFIE        (1 << 23)
#define RCU_CKFMCFG2_PLL0PCKFFF         (1 << 30)
#define RCU_CKFMCFG2_PLL0PCKFFC         (1 << 31)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_RCU_H */
