/****************************************************************************
 * arch/arm/src/um324xf/hardware/um324xf_efc.h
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

#ifndef __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_EFC_H
#define __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_EFC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/um324xf_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* EFC Geometry *************************************************************/

#define UM324XF_EFC_PAGE_SIZE      0x00002000ul /* 8 KB per page */
#define UM324XF_EFC_NPAGES         64           /* 64 pages = 512 KB */

/* EFC Register Addresses ***************************************************/

#define UM324XF_EFC_CTRL           (UM324XF_EFC_BASE + 0x0000)
#define UM324XF_EFC_TIME           (UM324XF_EFC_BASE + 0x0004)
#define UM324XF_EFC_SEC            (UM324XF_EFC_BASE + 0x0008)
#define UM324XF_EFC_STATUS         (UM324XF_EFC_BASE + 0x000c)
#define UM324XF_EFC_INTSTATUS      (UM324XF_EFC_BASE + 0x0010)
#define UM324XF_EFC_INTEN          (UM324XF_EFC_BASE + 0x0014)
#define UM324XF_EFC_LPCR           (UM324XF_EFC_BASE + 0x0018)
#define UM324XF_EFC_ADDRREC        (UM324XF_EFC_BASE + 0x001c)

/* EFC Register Bits ********************************************************/

#define EFC_CTRL_PROGS             (1ul << 0) /* Single 32-bit word program */
#define EFC_CTRL_CONPROGS          (1ul << 1) /* Continuous program */
#define EFC_CTRL_PERASES           (1ul << 2) /* 8 KB Page erase */
#define EFC_CTRL_MERASES           (1ul << 3) /* Mass erase */
#define EFC_CTRL_PROGVE            (1ul << 4) /* Program verify enable */
#define EFC_CTRL_ERASEVE           (1ul << 5) /* Erase verify enable */

#define EFC_TIME_FREQ_SHIFT        (0)
#define EFC_TIME_FREQ_MASK         (0x1fful << EFC_TIME_FREQ_SHIFT)
#define EFC_TIME_RWAITCYC_SHIFT    (12)
#define EFC_TIME_RWAITCYC_MASK     (0xful << EFC_TIME_RWAITCYC_SHIFT)
#define EFC_TIME_RECYC_SHIFT       (16)
#define EFC_TIME_RECYC_MASK        (0x3ul << EFC_TIME_RECYC_SHIFT)
#define EFC_TIME_REGWE_KEY         (0xa5ul << 24)

#define EFC_SEC_UNLOCK_KEY         0x55aaaa55ul
#define EFC_SEC_LOCK_KEY           0x55aa0000ul

#define EFC_STATUS_RDYS            (1ul << 0)

#define EFC_INTSTATUS_OPDS         (1ul << 0) /* Operation done (W1C) */
#define EFC_INTSTATUS_VDDLS        (1ul << 1) /* Low voltage warning (W1C) */
#define EFC_INTSTATUS_PVFS         (1ul << 2) /* Program verify fail (W1C) */
#define EFC_INTSTATUS_EVFS         (1ul << 3) /* Erase verify fail (W1C) */
#define EFC_INTSTATUS_ALL          (0xful)

#endif /* __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_EFC_H */
