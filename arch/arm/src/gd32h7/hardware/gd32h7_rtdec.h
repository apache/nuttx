/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_rtdec.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RTDEC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RTDEC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32H7_RTDEC_ARE_OFFSET(a)       (0x30 * (a))
#define GD32H7_RTDEC_ARECFG_OFFSET(a)    (0x0020 + GD32H7_RTDEC_ARE_OFFSET(a))
#define GD32H7_RTDEC_ARESADDR_OFFSET(a)  (0x0024 + GD32H7_RTDEC_ARE_OFFSET(a))
#define GD32H7_RTDEC_AREEADDR_OFFSET(a)  (0x0028 + GD32H7_RTDEC_ARE_OFFSET(a))
#define GD32H7_RTDEC_ARENONCE0_OFFSET(a) (0x002c + GD32H7_RTDEC_ARE_OFFSET(a))
#define GD32H7_RTDEC_ARENONCE1_OFFSET(a) (0x0030 + GD32H7_RTDEC_ARE_OFFSET(a))
#define GD32H7_RTDEC_AREKEY_OFFSET(a, n) (0x0034 + 4 * (n) + \
                                          GD32H7_RTDEC_ARE_OFFSET(a))
#define GD32H7_RTDEC_INTF_OFFSET         0x0300  /* Interrupt flags */
#define GD32H7_RTDEC_INTC_OFFSET         0x0304  /* Interrupt flag clear */
#define GD32H7_RTDEC_INTEN_OFFSET        0x0308  /* Interrupt enable */

/* Register addresses *******************************************************/

#define GD32H7_RTDEC_ARECFG(b, a)        ((b) + GD32H7_RTDEC_ARECFG_OFFSET(a))
#define GD32H7_RTDEC_ARESADDR(b, a)      ((b) + GD32H7_RTDEC_ARESADDR_OFFSET(a))
#define GD32H7_RTDEC_AREEADDR(b, a)      ((b) + GD32H7_RTDEC_AREEADDR_OFFSET(a))
#define GD32H7_RTDEC_ARENONCE0(b, a)     ((b) + GD32H7_RTDEC_ARENONCE0_OFFSET(a))
#define GD32H7_RTDEC_ARENONCE1(b, a)     ((b) + GD32H7_RTDEC_ARENONCE1_OFFSET(a))
#define GD32H7_RTDEC_AREKEY(b, a, n)     ((b) + GD32H7_RTDEC_AREKEY_OFFSET(a, n))
#define GD32H7_RTDEC_INTF(b)             ((b) + GD32H7_RTDEC_INTF_OFFSET)
#define GD32H7_RTDEC_INTC(b)             ((b) + GD32H7_RTDEC_INTC_OFFSET)
#define GD32H7_RTDEC_INTEN(b)            ((b) + GD32H7_RTDEC_INTEN_OFFSET)

/* Register bit definitions *************************************************/

/* Area configuration register */

#define RTDEC_ARECFG_EN                  (1 << 0)  /* Decryption enable */
#define RTDEC_ARECFG_CFGLK               (1 << 1)  /* Configuration lock */
#define RTDEC_ARECFG_KLK                 (1 << 2)  /* Key lock */
#define RTDEC_ARECFG_MODE_SHIFT          (4)       /* Bits 4-5: Mode */
#define RTDEC_ARECFG_MODE_MASK           (3 << RTDEC_ARECFG_MODE_SHIFT)
#  define RTDEC_ARECFG_MODE_CODE         (0 << RTDEC_ARECFG_MODE_SHIFT)
#  define RTDEC_ARECFG_MODE_DATA         (1 << RTDEC_ARECFG_MODE_SHIFT)
#  define RTDEC_ARECFG_MODE_BOTH         (2 << RTDEC_ARECFG_MODE_SHIFT)
#define RTDEC_ARECFG_KCRC_SHIFT          (8)       /* Bits 8-15: Key CRC */
#define RTDEC_ARECFG_KCRC_MASK           (0xff << RTDEC_ARECFG_KCRC_SHIFT)
#define RTDEC_ARECFG_FMVER_SHIFT         (16)      /* Bits 16-31: Version */
#define RTDEC_ARECFG_FMVER_MASK          (0xffff << RTDEC_ARECFG_FMVER_SHIFT)

/* Interrupt flag, flag clear and enable registers */

#define RTDEC_INT_SEC                    (1 << 0)  /* Security error */
#define RTDEC_INT_ECON                   (1 << 1)  /* Execute-only/never */
#define RTDEC_INT_KE                     (1 << 2)  /* Key error */
#define RTDEC_INT_ALL                    (7)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RTDEC_H */
