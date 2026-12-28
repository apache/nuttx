/****************************************************************************
 * arch/arm/src/gd32w51x/hardware/gd32w51x_cau.h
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

#ifndef __ARCH_ARM_SRC_GD32W51X_HARDWARE_GD32W51X_CAU_H
#define __ARCH_ARM_SRC_GD32W51X_HARDWARE_GD32W51X_CAU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32w51x_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32W51X_CAU_CTL_OFFSET     0x0000  /* Control register */
#define GD32W51X_CAU_STAT0_OFFSET   0x0004  /* Status register 0 */
#define GD32W51X_CAU_DI_OFFSET      0x0008  /* Data input register */
#define GD32W51X_CAU_DO_OFFSET      0x000c  /* Data output register */
#define GD32W51X_CAU_DMAEN_OFFSET   0x0010  /* DMA enable register */
#define GD32W51X_CAU_INTEN_OFFSET   0x0014  /* Interrupt enable register */
#define GD32W51X_CAU_STAT1_OFFSET   0x0018  /* Status register 1 */
#define GD32W51X_CAU_INTF_OFFSET    0x001c  /* Interrupt flag register */
#define GD32W51X_CAU_KEY0H_OFFSET   0x0020  /* Key 0 high register */
#define GD32W51X_CAU_KEY0L_OFFSET   0x0024  /* Key 0 low register */
#define GD32W51X_CAU_KEY1H_OFFSET   0x0028  /* Key 1 high register */
#define GD32W51X_CAU_KEY1L_OFFSET   0x002c  /* Key 1 low register */
#define GD32W51X_CAU_KEY2H_OFFSET   0x0030  /* Key 2 high register */
#define GD32W51X_CAU_KEY2L_OFFSET   0x0034  /* Key 2 low register */
#define GD32W51X_CAU_KEY3H_OFFSET   0x0038  /* Key 3 high register */
#define GD32W51X_CAU_KEY3L_OFFSET   0x003c  /* Key 3 low register */
#define GD32W51X_CAU_IV0H_OFFSET    0x0040  /* Initial vector 0 high */
#define GD32W51X_CAU_IV0L_OFFSET    0x0044  /* Initial vector 0 low */
#define GD32W51X_CAU_IV1H_OFFSET    0x0048  /* Initial vector 1 high */
#define GD32W51X_CAU_IV1L_OFFSET    0x004c  /* Initial vector 1 low */

/* Register addresses *******************************************************/

#define GD32W51X_CAU_CTL    (GD32W51X_CAU_BASE + GD32W51X_CAU_CTL_OFFSET)
#define GD32W51X_CAU_STAT0  (GD32W51X_CAU_BASE + GD32W51X_CAU_STAT0_OFFSET)
#define GD32W51X_CAU_DI     (GD32W51X_CAU_BASE + GD32W51X_CAU_DI_OFFSET)
#define GD32W51X_CAU_DO     (GD32W51X_CAU_BASE + GD32W51X_CAU_DO_OFFSET)
#define GD32W51X_CAU_DMAEN  (GD32W51X_CAU_BASE + GD32W51X_CAU_DMAEN_OFFSET)
#define GD32W51X_CAU_INTEN  (GD32W51X_CAU_BASE + GD32W51X_CAU_INTEN_OFFSET)
#define GD32W51X_CAU_STAT1  (GD32W51X_CAU_BASE + GD32W51X_CAU_STAT1_OFFSET)
#define GD32W51X_CAU_INTF   (GD32W51X_CAU_BASE + GD32W51X_CAU_INTF_OFFSET)
#define GD32W51X_CAU_KEY0H  (GD32W51X_CAU_BASE + GD32W51X_CAU_KEY0H_OFFSET)
#define GD32W51X_CAU_KEY0L  (GD32W51X_CAU_BASE + GD32W51X_CAU_KEY0L_OFFSET)
#define GD32W51X_CAU_KEY1H  (GD32W51X_CAU_BASE + GD32W51X_CAU_KEY1H_OFFSET)
#define GD32W51X_CAU_KEY1L  (GD32W51X_CAU_BASE + GD32W51X_CAU_KEY1L_OFFSET)
#define GD32W51X_CAU_KEY2H  (GD32W51X_CAU_BASE + GD32W51X_CAU_KEY2H_OFFSET)
#define GD32W51X_CAU_KEY2L  (GD32W51X_CAU_BASE + GD32W51X_CAU_KEY2L_OFFSET)
#define GD32W51X_CAU_KEY3H  (GD32W51X_CAU_BASE + GD32W51X_CAU_KEY3H_OFFSET)
#define GD32W51X_CAU_KEY3L  (GD32W51X_CAU_BASE + GD32W51X_CAU_KEY3L_OFFSET)
#define GD32W51X_CAU_IV0H   (GD32W51X_CAU_BASE + GD32W51X_CAU_IV0H_OFFSET)
#define GD32W51X_CAU_IV0L   (GD32W51X_CAU_BASE + GD32W51X_CAU_IV0L_OFFSET)
#define GD32W51X_CAU_IV1H   (GD32W51X_CAU_BASE + GD32W51X_CAU_IV1H_OFFSET)
#define GD32W51X_CAU_IV1L   (GD32W51X_CAU_BASE + GD32W51X_CAU_IV1L_OFFSET)

/* Register bit definitions *************************************************/

/* Control register (CAU_CTL).  The algorithm mode is 4 bits wide but not
 * contiguous: ALGM[2:0] are bits 3-5 and ALGM[3] is bit 19.
 */

#define CAU_CTL_CAUDIR               (1 << 2)  /* 0: encrypt, 1: decrypt */
#define CAU_CTL_ALGM_SHIFT           (3)       /* Bits 3-5: ALGM[2:0] */
#define CAU_CTL_ALGM3                (1 << 19) /* Bit 19: ALGM[3] */
#define CAU_CTL_ALGM_MASK            ((7 << CAU_CTL_ALGM_SHIFT) | \
                                      CAU_CTL_ALGM3)
#define CAU_CTL_ALGM(n)              ((((n) & 7) << CAU_CTL_ALGM_SHIFT) | \
                                      (((n) & 8) << 16))
#  define CAU_CTL_ALGM_AES_ECB       CAU_CTL_ALGM(4)
#  define CAU_CTL_ALGM_AES_CBC       CAU_CTL_ALGM(5)
#  define CAU_CTL_ALGM_AES_CTR       CAU_CTL_ALGM(6)
#  define CAU_CTL_ALGM_AES_KEY       CAU_CTL_ALGM(7)  /* Key derivation */
#  define CAU_CTL_ALGM_AES_GCM       CAU_CTL_ALGM(8)
#  define CAU_CTL_ALGM_AES_CCM       CAU_CTL_ALGM(9)
#  define CAU_CTL_ALGM_AES_CFB       CAU_CTL_ALGM(10)
#  define CAU_CTL_ALGM_AES_OFB       CAU_CTL_ALGM(11)
#define CAU_CTL_DATAM_SHIFT          (6)       /* Bits 6-7: Data swapping */
#define CAU_CTL_DATAM_MASK           (3 << CAU_CTL_DATAM_SHIFT)
#  define CAU_CTL_DATAM_NONE         (0 << CAU_CTL_DATAM_SHIFT)
#  define CAU_CTL_DATAM_HALFWORD     (1 << CAU_CTL_DATAM_SHIFT)
#  define CAU_CTL_DATAM_BYTE         (2 << CAU_CTL_DATAM_SHIFT)
#  define CAU_CTL_DATAM_BIT          (3 << CAU_CTL_DATAM_SHIFT)
#define CAU_CTL_KEYM_SHIFT           (8)       /* Bits 8-9: AES key size */
#define CAU_CTL_KEYM_MASK            (3 << CAU_CTL_KEYM_SHIFT)
#  define CAU_CTL_KEYM_128           (0 << CAU_CTL_KEYM_SHIFT)
#  define CAU_CTL_KEYM_192           (1 << CAU_CTL_KEYM_SHIFT)
#  define CAU_CTL_KEYM_256           (2 << CAU_CTL_KEYM_SHIFT)
#define CAU_CTL_FFLUSH               (1 << 14) /* Flush the FIFOs */
#define CAU_CTL_CAUEN                (1 << 15) /* CAU enable */
#define CAU_CTL_GCM_CCMPH_SHIFT      (16)      /* Bits 16-17: GCM/CCM phase */
#define CAU_CTL_GCM_CCMPH_MASK       (3 << CAU_CTL_GCM_CCMPH_SHIFT)

/* Status register 0 (CAU_STAT0) */

#define CAU_STAT0_IEM                (1 << 0)  /* IN FIFO empty */
#define CAU_STAT0_INF                (1 << 1)  /* IN FIFO not full */
#define CAU_STAT0_ONE                (1 << 2)  /* OUT FIFO not empty */
#define CAU_STAT0_OFU                (1 << 3)  /* OUT FIFO full */
#define CAU_STAT0_BUSY               (1 << 4)  /* Processing */

/* DMA enable register (CAU_DMAEN) */

#define CAU_DMAEN_DMAIEN             (1 << 0)  /* IN FIFO DMA enable */
#define CAU_DMAEN_DMAOEN             (1 << 1)  /* OUT FIFO DMA enable */

/* Interrupt enable register (CAU_INTEN) */

#define CAU_INTEN_IINTEN             (1 << 0)  /* IN FIFO interrupt */
#define CAU_INTEN_OINTEN             (1 << 1)  /* OUT FIFO interrupt */

#endif /* __ARCH_ARM_SRC_GD32W51X_HARDWARE_GD32W51X_CAU_H */
