/****************************************************************************
 * arch/arm/src/stm32n6/stm32_mpuinit.c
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
#include <sys/param.h>

#include <nuttx/userspace.h>

#include "mpu.h"
#include "hardware/stm32n6xxx_memorymap.h"
#include "stm32_mpuinit.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_mpu_user_sram
 *
 * Description:
 *   Give user mode access to user SRAM.  It stays write-back cacheable and
 *   non-shareable, as without the MPU, so that LDREX/STREX use the local
 *   exclusive monitor.
 *
 ****************************************************************************/

static void stm32_mpu_user_sram(uintptr_t start, size_t size)
{
  mpu_configure_region(start, size,
                       MPU_RBAR_XN | MPU_RBAR_AP_RWRW,
                       MPU_RLAR_WRITE_BACK | MPU_RLAR_PXN);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_mpuinitialize
 *
 * Description:
 *   Configure the MPU to permit user-space access to only its code and
 *   data.
 *
 ****************************************************************************/

void stm32_mpuinitialize(void)
{
  uintptr_t datastart = MIN(USERSPACE->us_datastart, USERSPACE->us_bssstart);
  uintptr_t dataend   = MAX(USERSPACE->us_dataend,   USERSPACE->us_bssend);

  DEBUGASSERT(USERSPACE->us_textend >= USERSPACE->us_textstart &&
              dataend >= datastart);

  /* Show MPU information */

  mpu_showtype();

  /* Reset the MPU in case a boot loader left it configured */

  mpu_reset();

  /* Configure user code and SRAM space */

  mpu_user_flash(USERSPACE->us_textstart,
                 USERSPACE->us_textend - USERSPACE->us_textstart);
  stm32_mpu_user_sram(datastart, dataend - datastart);

  /* Then enable the MPU */

  mpu_control(true, false, true);
}

/****************************************************************************
 * Name: stm32_mpu_uheap
 *
 * Description:
 *  Map the user heap region.
 *
 ****************************************************************************/

void stm32_mpu_uheap(uintptr_t start, size_t size)
{
  /* A cacheable XSPI memory window (write-allocate line fills) hangs the
   * XSPI; keep external memories non-cacheable.
   */

  if (start >= STM32_XSPI2_BANK)
    {
      mpu_configure_region(start, size,
                           MPU_RBAR_XN | MPU_RBAR_AP_RWRW,
                           MPU_RLAR_NONCACHEABLE | MPU_RLAR_PXN);
    }
  else
    {
      stm32_mpu_user_sram(start, size);
    }
}
