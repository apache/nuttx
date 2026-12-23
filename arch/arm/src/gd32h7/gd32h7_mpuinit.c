/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_mpuinit.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <stdint.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "mpu.h"
#include "hardware/gd32h7_memorymap.h"
#include "gd32h7_exmc.h"
#include "gd32h7_mpuinit.h"

#ifdef CONFIG_ARM_MPU

#ifdef CONFIG_BUILD_PROTECTED
#  error "The protected build is not supported on the GD32H7 yet"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Background region: the whole 4 GB, eight 512 MB sub-regions.  Only
 * sub-regions 3 to 6 (0x60000000-0xdfffffff: EXMC, OSPI windows and SDRAM)
 * are active; the others fall through to the default memory map
 * (PRIVDEFENA).  The active part is strongly ordered, shareable, without
 * access and without execution.
 *
 * Without it the Cortex-M7 may read that space speculatively.  With
 * nothing mapped there the read stalls the AXI bus and the D-cache
 * write-back hangs the system (seen on the GD32H759I-START while reading
 * a USB pen drive with the D-cache enabled).  A driver that maps SDRAM or
 * OSPI memory must add a region with a higher number.
 */

#define MPU_BG_SRD   (MPU_RASR_SRD_0 | MPU_RASR_SRD_1 | MPU_RASR_SRD_2 | \
                      MPU_RASR_SRD_7)
#define MPU_BG_RASR  (MPU_RASR_ENABLE | MPU_RASR_SIZE_LOG2(32) | MPU_BG_SRD | \
                      MPU_RASR_TEX_SO | MPU_RASR_S | MPU_RASR_AP_NONO | \
                      MPU_RASR_XN)

/* SRAM0 and SRAM1 (32 KB at 0x30000000) are normal, non-cacheable memory,
 * so that DMA buffers placed there need no cache maintenance.
 */

#define GD32H7_SRAM01_SIZE (32 * 1024)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_mpuinitialize
 ****************************************************************************/

void gd32h7_mpuinitialize(void)
{
  unsigned int region;

  /* Show MPU information */

  mpu_showtype();

  /* Reset MPU if enabled */

  mpu_reset();

  /* The background region must have the lowest number: a region with a
   * higher number wins where both match.
   */

  region = mpu_allocregion();
  DEBUGASSERT(region == 0);

  putreg32(region, MPU_RNR);
  putreg32(0, MPU_RBAR);
  putreg32(MPU_BG_RASR, MPU_RASR);

  /* SRAM0/1: normal memory, non-cacheable, privileged and user RW */

  mpu_configure_region(GD32H7_SRAM0_BASE, GD32H7_SRAM01_SIZE,
                       MPU_RASR_TEX_NOR | MPU_RASR_S | MPU_RASR_AP_RWRW);

#ifdef CONFIG_GD32H7_EXMC_SDRAM
  /* SDRAM: normal memory, write-through, no execution.  With write-through
   * the TLI reads what the CPU wrote without cache maintenance.
   */

  if (gd32h7_sdram_ready())
    {
      mpu_configure_region(GD32H7_SDRAM0_BASE, BOARD_SDRAM_SIZE,
                           MPU_RASR_TEX_SO | MPU_RASR_C |
                           MPU_RASR_AP_RWRW | MPU_RASR_XN);
    }
#endif

#ifdef CONFIG_GD32H7_EXMC_SDRAM1
  if (gd32h7_sdram1_ready())
    {
      mpu_configure_region(GD32H7_SDRAM1_BASE, BOARD_SDRAM1_SIZE,
                           MPU_RASR_TEX_SO | MPU_RASR_C |
                           MPU_RASR_AP_RWRW | MPU_RASR_XN);
    }
#endif

  /* Then enable the MPU, with the default memory map as the background
   * for privileged accesses.
   */

  mpu_control(true, false, true);
}

#endif /* CONFIG_ARM_MPU */
