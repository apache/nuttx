/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_dci.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_DCI_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_DCI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32H7_DCI_CTL_OFFSET        0x0000  /* Control */
#define GD32H7_DCI_STAT0_OFFSET      0x0004  /* Status 0 */
#define GD32H7_DCI_STAT1_OFFSET      0x0008  /* Status 1 */
#define GD32H7_DCI_INTEN_OFFSET      0x000c  /* Interrupt enable */
#define GD32H7_DCI_INTF_OFFSET       0x0010  /* Interrupt flags */
#define GD32H7_DCI_INTC_OFFSET       0x0014  /* Interrupt flag clear */
#define GD32H7_DCI_SC_OFFSET         0x0018  /* Synchronization codes */
#define GD32H7_DCI_SCUMSK_OFFSET     0x001c  /* Synchronization code unmask */
#define GD32H7_DCI_CWSPOS_OFFSET     0x0020  /* Cropping window position */
#define GD32H7_DCI_CWSZ_OFFSET       0x0024  /* Cropping window size */
#define GD32H7_DCI_DATA_OFFSET       0x0028  /* Data */

/* Register addresses *******************************************************/

#define GD32H7_DCI_CTL      (GD32H7_DCI_BASE + GD32H7_DCI_CTL_OFFSET)
#define GD32H7_DCI_STAT0    (GD32H7_DCI_BASE + GD32H7_DCI_STAT0_OFFSET)
#define GD32H7_DCI_STAT1    (GD32H7_DCI_BASE + GD32H7_DCI_STAT1_OFFSET)
#define GD32H7_DCI_INTEN    (GD32H7_DCI_BASE + GD32H7_DCI_INTEN_OFFSET)
#define GD32H7_DCI_INTF     (GD32H7_DCI_BASE + GD32H7_DCI_INTF_OFFSET)
#define GD32H7_DCI_INTC     (GD32H7_DCI_BASE + GD32H7_DCI_INTC_OFFSET)
#define GD32H7_DCI_SC       (GD32H7_DCI_BASE + GD32H7_DCI_SC_OFFSET)
#define GD32H7_DCI_SCUMSK   (GD32H7_DCI_BASE + GD32H7_DCI_SCUMSK_OFFSET)
#define GD32H7_DCI_CWSPOS   (GD32H7_DCI_BASE + GD32H7_DCI_CWSPOS_OFFSET)
#define GD32H7_DCI_CWSZ     (GD32H7_DCI_BASE + GD32H7_DCI_CWSZ_OFFSET)
#define GD32H7_DCI_DATA     (GD32H7_DCI_BASE + GD32H7_DCI_DATA_OFFSET)

/* Register bit definitions *************************************************/

/* Control register */

#define DCI_CTL_CAP                  (1 << 0)  /* Bit 0: Capture enable */
#define DCI_CTL_SNAP                 (1 << 1)  /* Bit 1: Snapshot mode */
#define DCI_CTL_WDEN                 (1 << 2)  /* Bit 2: Window enable */
#define DCI_CTL_JM                   (1 << 3)  /* Bit 3: JPEG mode */
#define DCI_CTL_ESM                  (1 << 4)  /* Bit 4: Embedded sync. */
#define DCI_CTL_CKS                  (1 << 5)  /* Bit 5: Sample on rising edge */
#define DCI_CTL_HPS                  (1 << 6)  /* Bit 6: HSYNC high in blanking */
#define DCI_CTL_VPS                  (1 << 7)  /* Bit 7: VSYNC high in blanking */
#define DCI_CTL_FR_SHIFT             (8)       /* Bits 8-9: Frame rate */
#define DCI_CTL_FR_MASK              (3 << DCI_CTL_FR_SHIFT)
#  define DCI_CTL_FR_ALL             (0 << DCI_CTL_FR_SHIFT)
#  define DCI_CTL_FR_1_2             (1 << DCI_CTL_FR_SHIFT)
#  define DCI_CTL_FR_1_4             (2 << DCI_CTL_FR_SHIFT)
#define DCI_CTL_DCIF_SHIFT           (10)      /* Bits 10-11: Bus width */
#define DCI_CTL_DCIF_MASK            (3 << DCI_CTL_DCIF_SHIFT)
#  define DCI_CTL_DCIF_8BIT          (0 << DCI_CTL_DCIF_SHIFT)
#  define DCI_CTL_DCIF_10BIT         (1 << DCI_CTL_DCIF_SHIFT)
#  define DCI_CTL_DCIF_12BIT         (2 << DCI_CTL_DCIF_SHIFT)
#  define DCI_CTL_DCIF_14BIT         (3 << DCI_CTL_DCIF_SHIFT)
#define DCI_CTL_DCIEN                (1 << 14) /* Bit 14: DCI enable */

/* Status register 0 */

#define DCI_STAT0_HS                 (1 << 0)  /* Bit 0: HSYNC level */
#define DCI_STAT0_VS                 (1 << 1)  /* Bit 1: VSYNC level */
#define DCI_STAT0_FV                 (1 << 2)  /* Bit 2: FIFO not empty */

/* Status register 1 and the interrupt registers */

#define DCI_INT_EF                   (1 << 0)  /* Bit 0: End of frame */
#define DCI_INT_OVR                  (1 << 1)  /* Bit 1: FIFO overrun */
#define DCI_INT_ESE                  (1 << 2)  /* Bit 2: Embedded sync. error */
#define DCI_INT_VS                   (1 << 3)  /* Bit 3: Vertical sync. */
#define DCI_INT_EL                   (1 << 4)  /* Bit 4: End of line */
#define DCI_INT_ALL                  (0x1f)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_DCI_H */
