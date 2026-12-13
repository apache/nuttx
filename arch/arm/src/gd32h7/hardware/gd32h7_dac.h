/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_dac.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_DAC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_DAC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* DAC0 is a 12-bit converter with two outputs: OUT0 on PA4 and OUT1 on
 * PA5.  The bits of OUT1 in CTL0, STAT0, CALR, MDCR, SKKTR and SKRTR are
 * the bits of OUT0 shifted left by 16.
 */

#define GD32H7_DAC_NCHANNELS          2
#define GD32H7_DAC_OUT1_SHIFT         16

/* Register offsets *********************************************************/

#define GD32H7_DAC_CTL0_OFFSET        0x0000  /* Control register 0 */
#define GD32H7_DAC_SWT_OFFSET         0x0004  /* Software trigger */
#define GD32H7_DAC_OUT0_R12DH_OFFSET  0x0008  /* OUT0 12-bit right data */
#define GD32H7_DAC_OUT0_L12DH_OFFSET  0x000c  /* OUT0 12-bit left data */
#define GD32H7_DAC_OUT0_R8DH_OFFSET   0x0010  /* OUT0 8-bit right data */
#define GD32H7_DAC_OUT1_R12DH_OFFSET  0x0014  /* OUT1 12-bit right data */
#define GD32H7_DAC_OUT1_L12DH_OFFSET  0x0018  /* OUT1 12-bit left data */
#define GD32H7_DAC_OUT1_R8DH_OFFSET   0x001c  /* OUT1 8-bit right data */
#define GD32H7_DACC_R12DH_OFFSET      0x0020  /* Concurrent 12-bit right */
#define GD32H7_DACC_L12DH_OFFSET      0x0024  /* Concurrent 12-bit left */
#define GD32H7_DACC_R8DH_OFFSET       0x0028  /* Concurrent 8-bit right */
#define GD32H7_DAC_OUT0_DO_OFFSET     0x002c  /* OUT0 output data */
#define GD32H7_DAC_OUT1_DO_OFFSET     0x0030  /* OUT1 output data */
#define GD32H7_DAC_STAT0_OFFSET       0x0034  /* Status register 0 */
#define GD32H7_DAC_CALR_OFFSET        0x0038  /* Calibration register */
#define GD32H7_DAC_MDCR_OFFSET        0x003c  /* Mode control register */
#define GD32H7_DAC_SKSTR0_OFFSET      0x0040  /* Sample&keep sample OUT0 */
#define GD32H7_DAC_SKSTR1_OFFSET      0x0044  /* Sample&keep sample OUT1 */
#define GD32H7_DAC_SKKTR_OFFSET       0x0048  /* Sample&keep keep time */
#define GD32H7_DAC_SKRTR_OFFSET       0x004c  /* Sample&keep refresh */

/* Register addresses *******************************************************/

#define GD32H7_DAC_CTL0               (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_CTL0_OFFSET)
#define GD32H7_DAC_SWT                (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_SWT_OFFSET)
#define GD32H7_DAC_OUT0_R12DH         (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_OUT0_R12DH_OFFSET)
#define GD32H7_DAC_OUT0_L12DH         (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_OUT0_L12DH_OFFSET)
#define GD32H7_DAC_OUT0_R8DH          (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_OUT0_R8DH_OFFSET)
#define GD32H7_DAC_OUT1_R12DH         (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_OUT1_R12DH_OFFSET)
#define GD32H7_DAC_OUT1_L12DH         (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_OUT1_L12DH_OFFSET)
#define GD32H7_DAC_OUT1_R8DH          (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_OUT1_R8DH_OFFSET)
#define GD32H7_DACC_R12DH             (GD32H7_DAC_BASE + \
                                       GD32H7_DACC_R12DH_OFFSET)
#define GD32H7_DACC_L12DH             (GD32H7_DAC_BASE + \
                                       GD32H7_DACC_L12DH_OFFSET)
#define GD32H7_DACC_R8DH              (GD32H7_DAC_BASE + \
                                       GD32H7_DACC_R8DH_OFFSET)
#define GD32H7_DAC_OUT0_DO            (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_OUT0_DO_OFFSET)
#define GD32H7_DAC_OUT1_DO            (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_OUT1_DO_OFFSET)
#define GD32H7_DAC_STAT0              (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_STAT0_OFFSET)
#define GD32H7_DAC_CALR               (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_CALR_OFFSET)
#define GD32H7_DAC_MDCR               (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_MDCR_OFFSET)
#define GD32H7_DAC_SKSTR0             (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_SKSTR0_OFFSET)
#define GD32H7_DAC_SKSTR1             (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_SKSTR1_OFFSET)
#define GD32H7_DAC_SKKTR              (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_SKKTR_OFFSET)
#define GD32H7_DAC_SKRTR              (GD32H7_DAC_BASE + \
                                       GD32H7_DAC_SKRTR_OFFSET)

/* Register bit definitions *************************************************/

/* Control register 0 */

#define DAC_CTL0_DEN0                 (1 << 0)   /* OUT0 enable */
#define DAC_CTL0_DTEN0                (1 << 1)   /* OUT0 trigger enable */
#define DAC_CTL0_DTSEL0_SHIFT         (2)        /* OUT0 trigger select */
#define DAC_CTL0_DTSEL0_MASK          (3 << DAC_CTL0_DTSEL0_SHIFT)
#define DAC_CTL0_DWM0_SHIFT           (6)        /* OUT0 noise wave mode */
#define DAC_CTL0_DWM0_MASK            (3 << DAC_CTL0_DWM0_SHIFT)
#define DAC_CTL0_DWBW0_SHIFT          (8)        /* OUT0 noise bit width */
#define DAC_CTL0_DWBW0_MASK           (0xf << DAC_CTL0_DWBW0_SHIFT)
#define DAC_CTL0_DDMAEN0              (1 << 12)  /* OUT0 DMA enable */
#define DAC_CTL0_DDUDRIE0             (1 << 13)  /* OUT0 DMA underrun int. */
#define DAC_CTL0_CALEN0               (1 << 14)  /* OUT0 calibration */
#define DAC_CTL0_DEN1                 (1 << 16)  /* OUT1 enable */
#define DAC_CTL0_DTEN1                (1 << 17)  /* OUT1 trigger enable */
#define DAC_CTL0_DTSEL1_SHIFT         (18)       /* OUT1 trigger select */
#define DAC_CTL0_DTSEL1_MASK          (3 << DAC_CTL0_DTSEL1_SHIFT)
#define DAC_CTL0_DWM1_SHIFT           (22)       /* OUT1 noise wave mode */
#define DAC_CTL0_DWM1_MASK            (3 << DAC_CTL0_DWM1_SHIFT)
#define DAC_CTL0_DWBW1_SHIFT          (24)       /* OUT1 noise bit width */
#define DAC_CTL0_DWBW1_MASK           (0xf << DAC_CTL0_DWBW1_SHIFT)
#define DAC_CTL0_DDMAEN1              (1 << 28)  /* OUT1 DMA enable */
#define DAC_CTL0_DDUDRIE1             (1 << 29)  /* OUT1 DMA underrun int. */
#define DAC_CTL0_CALEN1               (1 << 30)  /* OUT1 calibration */

/* Software trigger register */

#define DAC_SWT_SWTR0                 (1 << 0)   /* OUT0 software trigger */
#define DAC_SWT_SWTR1                 (1 << 1)   /* OUT1 software trigger */

/* Data holding registers */

#define DAC_OUT0_DH_R12_MASK          0x00000fff /* 12-bit right aligned */
#define DAC_OUT1_DH_R12_MASK          0x00000fff /* 12-bit right aligned */

/* Status register 0 */

#define DAC_STAT0_DDUDR0              (1 << 13)  /* OUT0 DMA underrun */
#define DAC_STAT0_CALF0               (1 << 14)  /* OUT0 calibration flag */
#define DAC_STAT0_BWT0                (1 << 15)  /* OUT0 SKSTR0 busy */
#define DAC_STAT0_DDUDR1              (1 << 29)  /* OUT1 DMA underrun */
#define DAC_STAT0_CALF1               (1 << 30)  /* OUT1 calibration flag */
#define DAC_STAT0_BWT1                (1u << 31) /* OUT1 SKSTR1 busy */

/* Calibration register */

#define DAC_CALR_OTV0_SHIFT           (0)        /* OUT0 offset trim */
#define DAC_CALR_OTV0_MASK            (0x1f << DAC_CALR_OTV0_SHIFT)
#define DAC_CALR_OTV1_SHIFT           (16)       /* OUT1 offset trim */
#define DAC_CALR_OTV1_MASK            (0x1f << DAC_CALR_OTV1_SHIFT)

/* Mode control register */

#define DAC_MDCR_MODE0_SHIFT          (0)        /* OUT0 mode */
#define DAC_MDCR_MODE0_MASK           (7 << DAC_MDCR_MODE0_SHIFT)
#define DAC_MDCR_MODE1_SHIFT          (16)       /* OUT1 mode */
#define DAC_MDCR_MODE1_MASK           (7 << DAC_MDCR_MODE1_SHIFT)

/* Mode values (shift by DAC_MDCR_MODEx_SHIFT):
 *   0: normal mode, external pin, buffer on
 *   1: normal mode, pin and on-chip peripherals, buffer on
 *   2: normal mode, external pin, buffer off
 */

#define DAC_MODE_NORMAL_PIN_BUFFON    0
#define DAC_MODE_NORMAL_PIN_PERIPH    1
#define DAC_MODE_NORMAL_PIN_BUFFOFF   2

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_DAC_H */
