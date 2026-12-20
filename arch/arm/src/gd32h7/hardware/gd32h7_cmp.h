/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_cmp.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CMP_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CMP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Analog comparators CMP0 and CMP1.  The register layout is the same on the
 * GD32H73x/75x and the GD32H77x/78x, except the digital filter (CMPxDFSCDIV
 * and CMPxDFSNUM), which only the GD32H77x/78x has (gd32h73x_75x_cmp.h,
 * gd32h77x_78x_cmp.h).
 */

/* Register offsets *********************************************************/

#define GD32H7_CMP_STAT_OFFSET    0x0000  /* Status */
#define GD32H7_CMP_IFC_OFFSET     0x0004  /* Interrupt flag clear */
#define GD32H7_CMP_SR_OFFSET      0x0008  /* Alternate output select */
#define GD32H7_CMP0_CS_OFFSET     0x000c  /* CMP0 control and status */
#define GD32H7_CMP1_CS_OFFSET     0x0010  /* CMP1 control and status */

#define GD32H7_CMP_CS_OFFSET(n)   (0x000c + ((n) << 2))

/* Register addresses *******************************************************/

#define GD32H7_CMP_STAT           (GD32H7_CMP_BASE + GD32H7_CMP_STAT_OFFSET)
#define GD32H7_CMP_IFC            (GD32H7_CMP_BASE + GD32H7_CMP_IFC_OFFSET)
#define GD32H7_CMP_SR             (GD32H7_CMP_BASE + GD32H7_CMP_SR_OFFSET)
#define GD32H7_CMP0_CS            (GD32H7_CMP_BASE + GD32H7_CMP0_CS_OFFSET)
#define GD32H7_CMP1_CS            (GD32H7_CMP_BASE + GD32H7_CMP1_CS_OFFSET)
#define GD32H7_CMP_CS(n)          (GD32H7_CMP_BASE + GD32H7_CMP_CS_OFFSET(n))

/* Register bitfield definitions ********************************************/

/* Status register */

#define CMP_STAT_CMPO(n)          (1 << (n))         /* CMPn output */
#define CMP_STAT_CMP0O            (1 << 0)
#define CMP_STAT_CMP1O            (1 << 1)
#define CMP_STAT_CMPIF(n)         (1 << (16 + (n)))  /* CMPn int. flag */
#define CMP_STAT_CMP0IF           (1 << 16)
#define CMP_STAT_CMP1IF           (1 << 17)

/* Interrupt flag clear register */

#define CMP_IFC_CMPIC(n)          (1 << (16 + (n)))  /* Clear CMPnIF */
#define CMP_IFC_CMP0IC            (1 << 16)
#define CMP_IFC_CMP1IC            (1 << 17)

/* Alternate output select register.  Each bit gives one of the shared
 * output pins (CMP_MUX_OUT) to CMP0 (0) or CMP1 (1).
 */

#define CMP_SR_AFSE_PA6           (1 << 0)
#define CMP_SR_AFSE_PA8           (1 << 1)
#define CMP_SR_AFSE_PB12          (1 << 2)
#define CMP_SR_AFSE_PE6           (1 << 3)
#define CMP_SR_AFSE_PE15          (1 << 4)
#define CMP_SR_AFSE_PG2           (1 << 5)
#define CMP_SR_AFSE_PG3           (1 << 6)
#define CMP_SR_AFSE_PG4           (1 << 7)
#define CMP_SR_AFSE_PK0           (1 << 8)
#define CMP_SR_AFSE_PK1           (1 << 9)
#define CMP_SR_AFSE_PK2           (1 << 10)
#define CMP_SR_AFSE_MASK          (0x7ff)

/* CMPx control and status registers.  The input pins of CMP0 and CMP1:
 *
 *   MSEL_PIN0  PB1 / PE10    PSEL_PIN0  PB0 / PE9
 *   MSEL_PIN1  PC4 / PE7     PSEL_PIN1  PB2 / PE11
 *
 * The digital filter samples the output at PCLK / 8, 16 or 32.
 */

#define CMP_CS_EN                 (1 << 0)   /* Enable */
#define CMP_CS_BEN                (1 << 1)   /* Scaler bridge enable */
#define CMP_CS_SEN                (1 << 2)   /* Voltage scaler enable */
#define CMP_CS_PL                 (1 << 3)   /* Output inverted */
#define CMP_CS_WNDEN              (1 << 4)   /* Window mode, CMP1_CS only */
#define CMP_CS_INTEN              (1 << 6)   /* Interrupt enable */
#define CMP_CS_HST_SHIFT          (8)        /* Hysteresis */
#define CMP_CS_HST_MASK           (3 << CMP_CS_HST_SHIFT)
#  define CMP_CS_HST_NONE         (0 << CMP_CS_HST_SHIFT)
#  define CMP_CS_HST_LOW          (1 << CMP_CS_HST_SHIFT)
#  define CMP_CS_HST_MEDIUM       (2 << CMP_CS_HST_SHIFT)
#  define CMP_CS_HST_HIGH         (3 << CMP_CS_HST_SHIFT)
#define CMP_CS_M_SHIFT            (12)       /* Speed / power mode */
#define CMP_CS_M_MASK             (3 << CMP_CS_M_SHIFT)
#  define CMP_CS_M_HIGHSPEED      (0 << CMP_CS_M_SHIFT)
#  define CMP_CS_M_MEDIUMSPEED    (1 << CMP_CS_M_SHIFT)
#  define CMP_CS_M_VERYLOWSPEED   (3 << CMP_CS_M_SHIFT)
#define CMP_CS_MSEL_SHIFT         (16)       /* Inverting input */
#define CMP_CS_MSEL_MASK          (7 << CMP_CS_MSEL_SHIFT)
#  define CMP_CS_MSEL_VREFINT_1_4 (0 << CMP_CS_MSEL_SHIFT)
#  define CMP_CS_MSEL_VREFINT_1_2 (1 << CMP_CS_MSEL_SHIFT)
#  define CMP_CS_MSEL_VREFINT_3_4 (2 << CMP_CS_MSEL_SHIFT)
#  define CMP_CS_MSEL_VREFINT     (3 << CMP_CS_MSEL_SHIFT)
#  define CMP_CS_MSEL_DAC0_OUT0   (4 << CMP_CS_MSEL_SHIFT)
#  define CMP_CS_MSEL_DAC0_OUT1   (5 << CMP_CS_MSEL_SHIFT)
#  define CMP_CS_MSEL_PIN0        (6 << CMP_CS_MSEL_SHIFT)
#  define CMP_CS_MSEL_PIN1        (7 << CMP_CS_MSEL_SHIFT)
#define CMP_CS_PSEL_SHIFT         (20)       /* Non-inverting input */
#define CMP_CS_PSEL_MASK          (1 << CMP_CS_PSEL_SHIFT)
#  define CMP_CS_PSEL_PIN0        (0 << CMP_CS_PSEL_SHIFT)
#  define CMP_CS_PSEL_PIN1        (1 << CMP_CS_PSEL_SHIFT)
#define CMP_CS_BLK_SHIFT          (24)       /* Output blanking source */
#define CMP_CS_BLK_MASK           (15 << CMP_CS_BLK_SHIFT)
#  define CMP_CS_BLK_NONE         (0 << CMP_CS_BLK_SHIFT)
#  define CMP_CS_BLK_TIMER0_CH0   (1 << CMP_CS_BLK_SHIFT)
#  define CMP_CS_BLK_TIMER1_CH2   (2 << CMP_CS_BLK_SHIFT)
#  define CMP_CS_BLK_TIMER2_CH2   (3 << CMP_CS_BLK_SHIFT)
#  define CMP_CS_BLK_TIMER2_CH3   (4 << CMP_CS_BLK_SHIFT)
#  define CMP_CS_BLK_TIMER7_CH0   (5 << CMP_CS_BLK_SHIFT)
#  define CMP_CS_BLK_TIMER14_CH0  (6 << CMP_CS_BLK_SHIFT)

/* Digital filter, GD32H77x/78x only (reserved on the GD32H73x/75x) */

#define CMP_CS_DFSCDIV_SHIFT      (28)       /* Sampling clock division */
#define CMP_CS_DFSCDIV_MASK       (3 << CMP_CS_DFSCDIV_SHIFT)
#  define CMP_CS_DFSCDIV_OFF      (0 << CMP_CS_DFSCDIV_SHIFT)
#  define CMP_CS_DFSCDIV_8        (1 << CMP_CS_DFSCDIV_SHIFT)
#  define CMP_CS_DFSCDIV_16       (2 << CMP_CS_DFSCDIV_SHIFT)
#  define CMP_CS_DFSCDIV_32       (3 << CMP_CS_DFSCDIV_SHIFT)
#define CMP_CS_DFSNUM             (1 << 30)  /* 0: 2 samples, 1: 3 */

#define CMP_CS_LK                 (1 << 31)  /* Lock until reset */

/* EXTI lines of the comparator outputs (not in hardware/gd32h7_exti.h) */

#define GD32H7_EXTI_LINE_CMP(n)   (20 + (n))
#define GD32H7_EXTI_LINE_CMP0     20
#define GD32H7_EXTI_LINE_CMP1     21

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CMP_H */
