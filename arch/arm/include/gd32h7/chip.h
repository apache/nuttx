/****************************************************************************
 * arch/arm/include/gd32h7/chip.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_CHIP_H
#define __ARCH_ARM_INCLUDE_GD32H7_CHIP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* GD32H7 family: Cortex-M7 r1p2 with double precision FPU, 4 NVIC
 * priority bits, 64 KB instruction and data caches.
 *
 * GD32H73x/75x line (GD32H737, GD32H757, GD32H759, GD32H75E):
 *   600 MHz, flash 1024 (G), 2048 (I) or 3840 KB (M).  512 KB of AXI SRAM
 *   plus 512 KB shared by the ITCM, the DTCM and the AXI SRAM, split by
 *   option bytes (GD32H73x_75x User Manual, Table 1-4).
 *
 * GD32H77x/78x line (GD32H779, GD32H789 and their D/E variants):
 *   600 MHz (H77x), 700 or 750 MHz (H78x), flash 1664 (I), 5632 (P) or
 *   9728 KB (W) split in CNVM and ECNVM (AN310, section 2.2.1).  512 KB of
 *   AXI SRAM, 128 KB of dedicated ITCM, 256 KB shared by the ITCM and the
 *   DTCM and 256 KB shared by the ITCM and the AXI SRAM (GD32H789
 *   datasheet, section 3.4).
 */

/* Flash size */

#if defined(CONFIG_GD32H7_GD32H73X_75X)
#  if defined(CONFIG_GD32H7_FLASH_CONFIG_G)
#    define GD32H7_FLASH_SIZE          (1024 * 1024)
#  elif defined(CONFIG_GD32H7_FLASH_CONFIG_I)
#    define GD32H7_FLASH_SIZE          (2048 * 1024)
#  elif defined(CONFIG_GD32H7_FLASH_CONFIG_M)
#    define GD32H7_FLASH_SIZE          (3840 * 1024)
#  else
#    error "Unknown GD32H73x/75x flash size"
#  endif
#elif defined(CONFIG_GD32H7_GD32H77X_78X)
#  if defined(CONFIG_GD32H7_FLASH_CONFIG_I)
#    define GD32H7_FLASH_SIZE          (1664 * 1024)
#    define GD32H7_CNVM_SIZE           (1664 * 1024)
#  elif defined(CONFIG_GD32H7_FLASH_CONFIG_P)
#    define GD32H7_FLASH_SIZE          (5632 * 1024)
#    define GD32H7_CNVM_SIZE           (2048 * 1024)
#  elif defined(CONFIG_GD32H7_FLASH_CONFIG_W)
#    define GD32H7_FLASH_SIZE          (9728 * 1024)
#    define GD32H7_CNVM_SIZE           (2048 * 1024)
#  else
#    error "Unknown GD32H77x/78x flash size"
#  endif
#else
#  error "Unknown GD32H7 line"
#endif

/* Maximum clocks: CK_SYS, the AHB (and AXI) clock, the APB2 clock and the
 * APB1, APB3 and APB4 clocks.  The buses run at half of the maximum CK_SYS
 * and the APB1/3/4 at a quarter of it.  The GD32H789 runs at 700 MHz in
 * the general mode and at 750 MHz in the high-performance mode
 * (GD32H77x/78x firmware library, system_gd32h77x_78x.c).
 */

#if defined(CONFIG_GD32H7_HIGH_PERFORMANCE)
#  define GD32H7_SYSCLK_MAX            750000000
#elif defined(CONFIG_GD32H7_GD32H789)
#  define GD32H7_SYSCLK_MAX            700000000
#else
#  define GD32H7_SYSCLK_MAX            600000000
#endif

#define GD32H7_HCLK_MAX                (GD32H7_SYSCLK_MAX / 2)
#define GD32H7_PCLK2_MAX               (GD32H7_SYSCLK_MAX / 2)
#define GD32H7_PCLK_MAX                (GD32H7_SYSCLK_MAX / 4)

/* RAM.  The AXI SRAM is 512 KB at 0x24000000, followed by the part of the
 * shared RAM that is not given to the TCMs.
 */

#define GD32H7_AXISRAM_FIXED_SIZE      (512 * 1024)
#define GD32H7_SRAM0_SIZE              (16 * 1024)
#define GD32H7_SRAM1_SIZE              (16 * 1024)
#define GD32H7_BKPSRAM_SIZE            (4 * 1024)

#if defined(CONFIG_GD32H7_GD32H73X_75X)

#  define GD32H7_SHRRAM_SIZE           (512 * 1024)

#  if defined(CONFIG_GD32H7_ITCM_SHRRAM_0KB)
#    define GD32H7_ITCM_SIZE           0
#  elif defined(CONFIG_GD32H7_ITCM_SHRRAM_64KB)
#    define GD32H7_ITCM_SIZE           (64 * 1024)
#  elif defined(CONFIG_GD32H7_ITCM_SHRRAM_128KB)
#    define GD32H7_ITCM_SIZE           (128 * 1024)
#  elif defined(CONFIG_GD32H7_ITCM_SHRRAM_256KB)
#    define GD32H7_ITCM_SIZE           (256 * 1024)
#  else
#    define GD32H7_ITCM_SIZE           (512 * 1024)
#  endif

#  if defined(CONFIG_GD32H7_DTCM_SHRRAM_0KB)
#    define GD32H7_DTCM_SIZE           0
#  elif defined(CONFIG_GD32H7_DTCM_SHRRAM_64KB)
#    define GD32H7_DTCM_SIZE           (64 * 1024)
#  elif defined(CONFIG_GD32H7_DTCM_SHRRAM_128KB)
#    define GD32H7_DTCM_SIZE           (128 * 1024)
#  elif defined(CONFIG_GD32H7_DTCM_SHRRAM_256KB)
#    define GD32H7_DTCM_SIZE           (256 * 1024)
#  else
#    define GD32H7_DTCM_SIZE           (512 * 1024)
#  endif

#  if GD32H7_ITCM_SIZE + GD32H7_DTCM_SIZE > GD32H7_SHRRAM_SIZE
#    error "ITCM + DTCM cannot be more than 512 KB"
#  endif

#  define GD32H7_AXISRAM_SIZE \
     (GD32H7_AXISRAM_FIXED_SIZE + GD32H7_SHRRAM_SIZE - \
      GD32H7_ITCM_SIZE - GD32H7_DTCM_SIZE)

#else /* CONFIG_GD32H7_GD32H77X_78X */

/* Factory option bytes (AN310 Table 2-3): ITCM_DTCM_SHARED = 0 and
 * ITCM_AXI_SHARED = 0, which give 0 KB of each shared block to the ITCM.
 * That leaves the dedicated 128 KB of ITCM, 256 KB of DTCM and
 * 512 + 256 KB of AXI SRAM.  Other splits are not supported yet.
 */

#  define GD32H7_ITCM_SIZE             (128 * 1024)
#  define GD32H7_DTCM_SIZE             (256 * 1024)
#  define GD32H7_AXISRAM_SIZE          (768 * 1024)

#endif

/* NVIC priority levels.  The Cortex-M7 of the GD32H7 implements 4 priority
 * bits (__NVIC_PRIO_BITS = 4 in the GigaDevice CMSIS headers).
 */

#define NVIC_SYSH_PRIORITY_MIN         0xf0 /* All bits set: lowest priority */
#define NVIC_SYSH_PRIORITY_DEFAULT     0x80 /* Midpoint is the default */
#define NVIC_SYSH_PRIORITY_MAX         0x00 /* Zero is maximum priority */
#define NVIC_SYSH_PRIORITY_STEP        0x10 /* Four priority bits used */

#endif /* __ARCH_ARM_INCLUDE_GD32H7_CHIP_H */
