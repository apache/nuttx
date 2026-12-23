/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_timer.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TIMER_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TIMER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Timers with output channels (GD32H73x_75x User Manual, chapter 24):
 *
 *   TIMER0, TIMER7  Advanced timers, 16-bit counter, channels CH0..CH3
 *                   plus the multi mode channels MCH0..MCH3, dead time,
 *                   break inputs, repetition counter.  APB2 domain.
 *   TIMER1, TIMER4  General level0 timers, 32-bit counter, CH0..CH3.
 *                   APB1 domain.
 *   TIMER2, TIMER3  General level0 timers, 16-bit counter, CH0..CH3.
 *                   APB1 domain.
 *
 * TIMER14, TIMER40..44 (CH0, CH1) and TIMER15, TIMER16 (CH0) have the
 * complementary output MCH0, dead time and the break input BRKIN0.
 *
 * The basic timers TIMER5 and TIMER6 (32-bit counter) and TIMER50 and
 * TIMER51 (64-bit counter, CNTH and CARH hold the upper word) only count
 * up.
 *
 * Unlike the older GD32 parts, the channel mode (CHxMS) and the output
 * compare mode (CHxCOMCTL) fields of CHCTL0/CHCTL1 are split: their top
 * bit lies in the upper half of the register.
 */

/* Register offsets *********************************************************/

#define GD32H7_TIMER_CTL0_OFFSET      0x0000  /* Control register 0 */
#define GD32H7_TIMER_CTL1_OFFSET      0x0004  /* Control register 1 */
#define GD32H7_TIMER_SMCFG_OFFSET     0x0008  /* Slave mode config */
#define GD32H7_TIMER_DMAINTEN_OFFSET  0x000c  /* DMA and interrupt en. */
#define GD32H7_TIMER_INTF_OFFSET      0x0010  /* Interrupt flag */
#define GD32H7_TIMER_SWEVG_OFFSET     0x0014  /* Software event gen. */
#define GD32H7_TIMER_CHCTL0_OFFSET    0x0018  /* Channel control 0 */
#define GD32H7_TIMER_CHCTL1_OFFSET    0x001c  /* Channel control 1 */
#define GD32H7_TIMER_CHCTL2_OFFSET    0x0020  /* Channel control 2 */
#define GD32H7_TIMER_CNT_OFFSET       0x0024  /* Counter */
#define GD32H7_TIMER_PSC_OFFSET       0x0028  /* Prescaler */
#define GD32H7_TIMER_CAR_OFFSET       0x002c  /* Counter auto reload */
#define GD32H7_TIMER_CREP0_OFFSET     0x0030  /* Counter repetition 0 */
#define GD32H7_TIMER_CH0CV_OFFSET     0x0034  /* Ch0 capture/compare */
#define GD32H7_TIMER_CH1CV_OFFSET     0x0038  /* Ch1 capture/compare */
#define GD32H7_TIMER_CH2CV_OFFSET     0x003c  /* Ch2 capture/compare */
#define GD32H7_TIMER_CH3CV_OFFSET     0x0040  /* Ch3 capture/compare */
#define GD32H7_TIMER_CCHP_OFFSET      0x0044  /* Complementary protect */
#define GD32H7_TIMER_MCHCTL0_OFFSET   0x0048  /* Multi mode ch. ctl 0 */
#define GD32H7_TIMER_MCHCTL1_OFFSET   0x004c  /* Multi mode ch. ctl 1 */
#define GD32H7_TIMER_MCHCTL2_OFFSET   0x0050  /* Multi mode ch. ctl 2 */
#define GD32H7_TIMER_CTL2_OFFSET      0x0074  /* Control register 2 */
#define GD32H7_TIMER_AFCTL0_OFFSET    0x008c  /* Alt. function control 0 */
#define GD32H7_TIMER_AFCTL1_OFFSET    0x0090  /* Alt. function control 1 */
#define GD32H7_TIMER_CREP1_OFFSET     0x0098  /* Counter repetition 1 */
#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define GD32H7_TIMER_CHBRKCTL_OFFSET 0x00ac /* Channel break control */
#endif
#define GD32H7_TIMER_CNTH_OFFSET      0x00d0  /* Counter high, 64-bit */
#define GD32H7_TIMER_CARH_OFFSET      0x00d4  /* Auto reload high, 64-bit */
#define GD32H7_TIMER_CFG_OFFSET       0x00fc  /* Configuration */

/* Channel n (n=0..3) capture/compare value register offset */

#define GD32H7_TIMER_CHCV_OFFSET(n) \
  (GD32H7_TIMER_CH0CV_OFFSET + ((n) << 2))

/* Register bit definitions *************************************************/

/* Control register 0 (CTL0) */

#define TIMER_CTL0_CEN               (1 << 0)  /* Counter enable */
#define TIMER_CTL0_UPDIS             (1 << 1)  /* Update disable */
#define TIMER_CTL0_UPS               (1 << 2)  /* Update source */
#define TIMER_CTL0_SPM               (1 << 3)  /* Single pulse mode */
#define TIMER_CTL0_DIR               (1 << 4)  /* Counter direction: down */
#define TIMER_CTL0_CAM_SHIFT         (5)       /* Counter align mode */
#define TIMER_CTL0_CAM_MASK          (3 << TIMER_CTL0_CAM_SHIFT)
#  define TIMER_CTL0_CAM_EDGE        (0 << TIMER_CTL0_CAM_SHIFT)
#  define TIMER_CTL0_CAM_CENTER_DOWN (1 << TIMER_CTL0_CAM_SHIFT)
#  define TIMER_CTL0_CAM_CENTER_UP   (2 << TIMER_CTL0_CAM_SHIFT)
#  define TIMER_CTL0_CAM_CENTER_BOTH (3 << TIMER_CTL0_CAM_SHIFT)
#define TIMER_CTL0_ARSE              (1 << 7)  /* Auto-reload shadow en. */
#define TIMER_CTL0_CKDIV_SHIFT       (8)       /* Clock division (fDTS) */
#define TIMER_CTL0_CKDIV_MASK        (3 << TIMER_CTL0_CKDIV_SHIFT)
#  define TIMER_CTL0_CKDIV_DIV1      (0 << TIMER_CTL0_CKDIV_SHIFT)
#  define TIMER_CTL0_CKDIV_DIV2      (1 << TIMER_CTL0_CKDIV_SHIFT)
#  define TIMER_CTL0_CKDIV_DIV4      (2 << TIMER_CTL0_CKDIV_SHIFT)
#define TIMER_CTL0_UPIFBUEN          (1 << 11) /* UPIF backup in CNT[31] */

/* Counter register (CNT) of a 16-bit timer */

#define TIMER_CNT16_MASK             0xffff
#define TIMER_CNT_UPIFBU             (1u << 31) /* UPIF copy (UPIFBUEN) */

/* Control register 1 (CTL1) */

#define TIMER_CTL1_MMC0_SHIFT        (4)       /* Master mode control 0 */
#define TIMER_CTL1_MMC0_MASK         (7 << TIMER_CTL1_MMC0_SHIFT)
#  define TIMER_CTL1_MMC0_RESET      (0 << TIMER_CTL1_MMC0_SHIFT)
#  define TIMER_CTL1_MMC0_ENABLE     (1 << TIMER_CTL1_MMC0_SHIFT)
#  define TIMER_CTL1_MMC0_UPDATE     (2 << TIMER_CTL1_MMC0_SHIFT)
#define TIMER_CTL1_ISO(n)            (1 << (8 + ((n) << 1))) /* CHx idle */
#define TIMER_CTL1_ISON(n)           (1 << (9 + ((n) << 1))) /* MCHx idle */

/* DMA and interrupt enable register (DMAINTEN) */

#define TIMER_DMAINTEN_UPIE          (1 << 0)  /* Update interrupt */
#define TIMER_DMAINTEN_CH0IE         (1 << 1)  /* Ch0 capture/compare int */
#define TIMER_DMAINTEN_CH1IE         (1 << 2)  /* Ch1 capture/compare int */
#define TIMER_DMAINTEN_CH2IE         (1 << 3)  /* Ch2 capture/compare int */
#define TIMER_DMAINTEN_CH3IE         (1 << 4)  /* Ch3 capture/compare int */
#define TIMER_DMAINTEN_UPDEN         (1 << 8)  /* Update DMA request */

/* Interrupt flag register (INTF) */

#define TIMER_INTF_UPIF              (1 << 0)  /* Update interrupt flag */
#define TIMER_INTF_CH0IF             (1 << 1)  /* Ch0 cap/cmp int flag */
#define TIMER_INTF_CH1IF             (1 << 2)  /* Ch1 cap/cmp int flag */
#define TIMER_INTF_CH2IF             (1 << 3)  /* Ch2 cap/cmp int flag */
#define TIMER_INTF_CH3IF             (1 << 4)  /* Ch3 cap/cmp int flag */

/* Software event generation register (SWEVG) */

#define TIMER_SWEVG_UPG              (1 << 0)  /* Update event generation */
#define TIMER_SWEVG_CH0G             (1 << 1)  /* Ch0 cap/cmp event gen. */
#define TIMER_SWEVG_CH1G             (1 << 2)  /* Ch1 cap/cmp event gen. */
#define TIMER_SWEVG_CH2G             (1 << 3)  /* Ch2 cap/cmp event gen. */
#define TIMER_SWEVG_CH3G             (1 << 4)  /* Ch3 cap/cmp event gen. */

/* Channel control register 0 (CHCTL0) and channel control register 1
 * (CHCTL1).  CHCTL0 holds channels 0 and 1, CHCTL1 holds channels 2 and 3.
 * The low byte of each half-word belongs to the even channel of the pair,
 * the high byte to the odd one.  The two-bit CHxMS and three-bit
 * CHxCOMCTL fields are extended by one bit each in the upper half-word:
 *
 *   even channel: CHxMS[2] = bit 30, CHxCOMCTL[3] = bit 16
 *   odd channel:  CHxMS[2] = bit 31, CHxCOMCTL[3] = bit 24
 *
 * The shift of the low fields of channel n within its register is
 * ((n & 1) << 3).
 */

#define TIMER_CHCTL_SHIFT(n)         (((n) & 1) << 3)

/* Output compare mode (low fields of channel n, before shifting) */

#define TIMER_CHCTL_CHMS_SHIFT       (0)       /* Channel mode [1:0] */
#define TIMER_CHCTL_CHMS_MASK        (3 << TIMER_CHCTL_CHMS_SHIFT)
#  define TIMER_CHCTL_CHMS_OUTPUT    (0 << TIMER_CHCTL_CHMS_SHIFT)
#define TIMER_CHCTL_CHCOMSEN         (1 << 3)  /* Output compare shadow */
#define TIMER_CHCTL_CHCOMCTL_SHIFT   (4)       /* Output compare [2:0] */
#define TIMER_CHCTL_CHCOMCTL_MASK    (7 << TIMER_CHCTL_CHCOMCTL_SHIFT)
#  define TIMER_CHCTL_CHCOMCTL_TIMING   (0 << TIMER_CHCTL_CHCOMCTL_SHIFT)
#  define TIMER_CHCTL_CHCOMCTL_ACTIVE   (1 << TIMER_CHCTL_CHCOMCTL_SHIFT)
#  define TIMER_CHCTL_CHCOMCTL_INACTIVE (2 << TIMER_CHCTL_CHCOMCTL_SHIFT)
#  define TIMER_CHCTL_CHCOMCTL_TOGGLE   (3 << TIMER_CHCTL_CHCOMCTL_SHIFT)
#  define TIMER_CHCTL_CHCOMCTL_LOW      (4 << TIMER_CHCTL_CHCOMCTL_SHIFT)
#  define TIMER_CHCTL_CHCOMCTL_HIGH     (5 << TIMER_CHCTL_CHCOMCTL_SHIFT)
#  define TIMER_CHCTL_CHCOMCTL_PWM0     (6 << TIMER_CHCTL_CHCOMCTL_SHIFT)
#  define TIMER_CHCTL_CHCOMCTL_PWM1     (7 << TIMER_CHCTL_CHCOMCTL_SHIFT)
#define TIMER_CHCTL_CHCOMCEN         (1 << 7)  /* Output compare clear en. */

/* Input capture mode (low fields of channel n, before shifting) */

#  define TIMER_CHCTL_CHMS_INPUT     (1 << TIMER_CHCTL_CHMS_SHIFT)
#define TIMER_CHCTL_CHCAPPSC_SHIFT   (2)       /* Capture prescaler */
#define TIMER_CHCTL_CHCAPPSC_MASK    (3 << TIMER_CHCTL_CHCAPPSC_SHIFT)
#define TIMER_CHCTL_CHCAPFLT_SHIFT   (4)       /* Capture filter */
#define TIMER_CHCTL_CHCAPFLT_MASK    (15 << TIMER_CHCTL_CHCAPFLT_SHIFT)

/* Upper bits of channel n (already in place, no shift needed) */

#define TIMER_CHCTL_CHCOMCTL3(n)     (1 << (16 + (((n) & 1) << 3)))
#define TIMER_CHCTL_COMADDSEN(n)     (1 << (28 + ((n) & 1)))
#define TIMER_CHCTL_CHMS2(n)         (1 << (30 + ((n) & 1)))

/* Every bit of channel n in its CHCTL0/CHCTL1 register */

#define TIMER_CHCTL_MASK(n)          ((0xff << TIMER_CHCTL_SHIFT(n)) | \
                                      TIMER_CHCTL_CHCOMCTL3(n) | \
                                      TIMER_CHCTL_COMADDSEN(n) | \
                                      TIMER_CHCTL_CHMS2(n))

/* Channel control register 2 (CHCTL2).  Each channel occupies 4 bits.
 * Bits 2 and 3 of each nibble are MCHxEN/MCHxP on the advanced timers and
 * CHxNP (input polarity only, bit 2 reserved) on the general timers.
 */

#define TIMER_CHCTL2_SHIFT(n)        ((n) << 2)
#define TIMER_CHCTL2_MASK(n)         (15 << TIMER_CHCTL2_SHIFT(n))

#define TIMER_CHCTL2_CHEN(n)         (1 << (((n) << 2) + 0)) /* Enable */
#define TIMER_CHCTL2_CHP(n)          (1 << (((n) << 2) + 1)) /* Polarity */
#define TIMER_CHCTL2_MCHEN(n)        (1 << (((n) << 2) + 2)) /* MCHx en. */
#define TIMER_CHCTL2_MCHP(n)         (1 << (((n) << 2) + 3)) /* MCHx pol */

/* Complementary channel protection register (CCHP), advanced timers */

#define TIMER_CCHP_DTCFG_SHIFT       (0)       /* Dead time configuration */
#define TIMER_CCHP_DTCFG_MASK        (0xff << TIMER_CCHP_DTCFG_SHIFT)
#define TIMER_CCHP_PROT_SHIFT        (8)       /* Register protection */
#define TIMER_CCHP_PROT_MASK         (3 << TIMER_CCHP_PROT_SHIFT)
#define TIMER_CCHP_IOS               (1 << 10) /* Idle mode off-state */
#define TIMER_CCHP_ROS               (1 << 11) /* Run mode off-state */
#define TIMER_CCHP_BRK0EN            (1 << 12) /* BREAK0 enable */
#define TIMER_CCHP_BRK0P             (1 << 13) /* BREAK0 polarity */
#define TIMER_CCHP_OAEN              (1 << 14) /* Output automatic enable */
#define TIMER_CCHP_POEN              (1 << 15) /* Primary output enable */
#define TIMER_CCHP_BRK0F_SHIFT       (16)      /* BREAK0 input filter */
#define TIMER_CCHP_BRK0F_MASK        (15 << TIMER_CCHP_BRK0F_SHIFT)

/* Dead time configuration (DTCFG).  tDTS is the CK_TIMER period divided by
 * CKDIV:
 *
 *   DTCFG[7:5] = 0xx: DTCFG[7:0] * tDTS             (0..127 tDTS)
 *   DTCFG[7:5] = 10x: (64 + DTCFG[5:0]) * 2 * tDTS  (128..254 tDTS)
 *   DTCFG[7:5] = 110: (32 + DTCFG[4:0]) * 8 * tDTS  (256..504 tDTS)
 *   DTCFG[7:5] = 111: (32 + DTCFG[4:0]) * 16 * tDTS (512..1008 tDTS)
 */

#define TIMER_CCHP_DTCFG_MUL2        (0x80)
#define TIMER_CCHP_DTCFG_MUL8        (0xc0)
#define TIMER_CCHP_DTCFG_MUL16       (0xe0)
#define TIMER_CCHP_DTCFG_MAXTDTS     (1008)

/* Control register 2 (CTL2), advanced timers (n = 0..3) and the general
 * level3 and level4 timers (MCH0MSEL only).  The reset value selects the
 * complementary mode, dead time and break for every channel: the outputs
 * MCHx stay off as long as MCHxEN is clear.
 */

#define TIMER_CTL2_DTIENCH(n)        (1 << (n))        /* Dead time en. */
#define TIMER_CTL2_BRKENCH(n)        (1 << (4 + (n)))  /* Break enable */
#define TIMER_CTL2_MCHMSEL_SHIFT(n)  (20 + ((n) << 1)) /* MCHx mode sel. */
#define TIMER_CTL2_MCHMSEL_MASK(n)   (3 << TIMER_CTL2_MCHMSEL_SHIFT(n))
#  define TIMER_CTL2_MCHMSEL_INDEP(n) (0 << TIMER_CTL2_MCHMSEL_SHIFT(n))
#  define TIMER_CTL2_MCHMSEL_COMPL(n) (3 << TIMER_CTL2_MCHMSEL_SHIFT(n))

/* Alternate function control register 0 (AFCTL0, sources of BREAK0) and 1
 * (AFCTL1, sources of BREAK1, advanced timers only).  The BRKINn bits exist
 * on every timer with a break function for n = 0, on the advanced timers
 * for n = 0..2.
 */

#define TIMER_AFCTL_BRKINEN(n)       (1 << (n))        /* BRKINn enable */
#define TIMER_AFCTL_BRKHPDFEN        (1 << 8)          /* HPDF enable */
#define TIMER_AFCTL_BRKCMP0EN        (1 << 9)          /* CMP0 enable */
#define TIMER_AFCTL_BRKCMP1EN        (1 << 10)         /* CMP1 enable */
#define TIMER_AFCTL_BRKINP(n)        (1 << (16 + (n))) /* BRKINn invert */

/* Channel break control register (CHBRKCTL), TIMER0 and TIMER7 of the
 * GD32H77x/78x.
 */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define TIMER_CHBRKCTL_CHPOEN(n)   (1 << (20 + (n))) /* Ch. output en. */
#  define TIMER_CHBRKCTL_CHPOEN_MASK (15 << 20)
#endif

/* Configuration register (CFG) */

#define TIMER_CFG_OUTSEL             (1 << 0)  /* Output value selection */
#define TIMER_CFG_CHVSEL             (1 << 1)  /* Write CHxVAL selection */
#define TIMER_CFG_CREPSEL            (1 << 2)  /* Use CREP1, not CREP0 */

/* Counter, prescaler and auto-reload limits */

#define TIMER_PSC_MAX                0xffff
#define TIMER_CAR_MAX16              0xffff
#define TIMER_CAR_MAX32              0xffffffff
#define TIMER_CAR_MAX64              0xffffffffffffffffull

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TIMER_H */
