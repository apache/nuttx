/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_fft.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_FFT_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_FFT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The FFT accelerator exists on the GD32H77x/78x only.  It reads and writes
 * IEEE-754 single precision data in memory through its own bus master.
 */

/* Register offsets *********************************************************/

#define GD32H7_FFT_CSR_OFFSET      0x0000  /* Control and status */
#define GD32H7_FFT_RESADDR_OFFSET  0x0004  /* Real part start address */
#define GD32H7_FFT_IMSADDR_OFFSET  0x0008  /* Imaginary part start address */
#define GD32H7_FFT_WSADDR_OFFSET   0x000c  /* Window function start address */
#define GD32H7_FFT_OSADDR_OFFSET   0x0010  /* Output start address */
#define GD32H7_FFT_LOOPLEN_OFFSET  0x0014  /* Loop buffer length and index */

/* Register addresses *******************************************************/

#define GD32H7_FFT_CSR             (GD32H7_FFT_BASE + GD32H7_FFT_CSR_OFFSET)
#define GD32H7_FFT_RESADDR         (GD32H7_FFT_BASE + GD32H7_FFT_RESADDR_OFFSET)
#define GD32H7_FFT_IMSADDR         (GD32H7_FFT_BASE + GD32H7_FFT_IMSADDR_OFFSET)
#define GD32H7_FFT_WSADDR          (GD32H7_FFT_BASE + GD32H7_FFT_WSADDR_OFFSET)
#define GD32H7_FFT_OSADDR          (GD32H7_FFT_BASE + GD32H7_FFT_OSADDR_OFFSET)
#define GD32H7_FFT_LOOPLEN         (GD32H7_FFT_BASE + GD32H7_FFT_LOOPLEN_OFFSET)

/* Register bit definitions *************************************************/

/* Control and status register (reset value 0x00000000) */

#define FFT_CSR_FFTEN              (1 << 0)   /* Bit 0: Start the calculation */
#define FFT_CSR_NUMPT_SHIFT        (1)        /* Bits 1-3: Number of points */
#define FFT_CSR_NUMPT_MASK         (7 << FFT_CSR_NUMPT_SHIFT)
#  define FFT_CSR_NUMPT(n)         ((uint32_t)(n) << FFT_CSR_NUMPT_SHIFT)
#  define FFT_CSR_NUMPT_32         FFT_CSR_NUMPT(0)
#  define FFT_CSR_NUMPT_64         FFT_CSR_NUMPT(1)
#  define FFT_CSR_NUMPT_128        FFT_CSR_NUMPT(2)
#  define FFT_CSR_NUMPT_256        FFT_CSR_NUMPT(3)
#  define FFT_CSR_NUMPT_512        FFT_CSR_NUMPT(4)
#  define FFT_CSR_NUMPT_1024       FFT_CSR_NUMPT(5)
#define FFT_CSR_IFFTMODE           (1 << 4)   /* Bit 4: Inverse FFT */
#define FFT_CSR_WINEN              (1 << 8)   /* Bit 8: Window from WSADDR */
#define FFT_CSR_DOWNSAMP_SHIFT     (9)        /* Bits 9-12: Input down sample */
#define FFT_CSR_DOWNSAMP_MASK      (15 << FFT_CSR_DOWNSAMP_SHIFT)
#  define FFT_CSR_DOWNSAMP_1       (0 << FFT_CSR_DOWNSAMP_SHIFT)
#define FFT_CSR_IMSEL_SHIFT        (13)       /* Bits 13-14: Imaginary input */
#define FFT_CSR_IMSEL_MASK         (3 << FFT_CSR_IMSEL_SHIFT)
#  define FFT_CSR_IMSEL_MEMORY     (0 << FFT_CSR_IMSEL_SHIFT) /* From IMSADDR */
#  define FFT_CSR_IMSEL_ZERO       (1 << FFT_CSR_IMSEL_SHIFT) /* Zero */
#  define FFT_CSR_IMSEL_NEGATED    (2 << FFT_CSR_IMSEL_SHIFT) /* -IMSADDR */

#define FFT_CSR_TAEIE              (1 << 27)  /* Bit 27: Access error int enable */
#define FFT_CSR_TAEIF              (1 << 28)  /* Bit 28: Access error flag */
#define FFT_CSR_CCIE               (1 << 29)  /* Bit 29: Completion int enable */
#define FFT_CSR_CCF                (1 << 30)  /* Bit 30: Completion flag */
#define FFT_CSR_DMABSY             (1 << 31)  /* Bit 31: Bus master busy */

/* Loop buffer length register */

#define FFT_LOOPLEN_LENGTH_SHIFT   (0)        /* Bits 0-15: Loop buffer length */
#define FFT_LOOPLEN_LENGTH_MASK    (0xffff << FFT_LOOPLEN_LENGTH_SHIFT)
#define FFT_LOOPLEN_INDEX_SHIFT    (16)       /* Bits 16-31: Loop buffer index */
#define FFT_LOOPLEN_INDEX_MASK     (0xffff << FFT_LOOPLEN_INDEX_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_FFT_H */
