/****************************************************************************
 * arch/arm64/src/fvp-v8r/fvp_boot.c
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

#include <nuttx/userspace.h>

#include <arch/barriers.h>
#include <arch/chip/chip.h>

#include "arm64_internal.h"
#include "arm64_mpu.h"
#include "chip.h"
#include "fvp_boot.h"
#include "fvp_userspace.h"

#include <arch/board/board_memorymap.h>

/****************************************************************************
 * Private Data
 ****************************************************************************/

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm64_el_init
 *
 * Description:
 *   The function called from arm64_head.S at very early stage for these
 * platform, it's use to:
 *   - Handling special hardware initialize routine which is need to
 *     run at high ELs
 *   - Initialize system software such as hypervisor or security firmware
 *     which is need to run at high ELs
 *
 ****************************************************************************/

void arm64_el_init(void)
{
  write_sysreg(CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC, cntfrq_el0);

  UP_ISB();
}

#ifdef CONFIG_ARCH_HAVE_MULTICPU

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm64_get_mpid
 *
 * Description:
 *   The function from cpu index to get cpu mpid which is reading
 * from mpidr_el1 register. Different ARM64 Core will use different
 * Affn define, the mpidr_el1 value is not CPU number, So we need
 * to change CPU number to mpid and vice versa
 *
 ****************************************************************************/

uint64_t arm64_get_mpid(int cpu)
{
  return CORE_TO_MPID(cpu, 0);
}

/****************************************************************************
 * Name: arm64_get_cpuid
 *
 * Description:
 *   The function from mpid to get cpu id
 *
 ****************************************************************************/

int arm64_get_cpuid(uint64_t mpid)
{
  return MPID_TO_CORE(mpid);
}

#endif /* CONFIG_ARCH_HAVE_MULTICPU */

/****************************************************************************
 * Name: arm64_chip_boot
 *
 * Description:
 *   Complete boot operations started in arm64_head.S
 *
 ****************************************************************************/

void arm64_chip_boot(void)
{
#ifdef CONFIG_PERCPU_SECTION
  /* Copy the percpu data segment of cpu0 to the other CPUs. */

  for (int cpu = 1; cpu < CONFIG_NCPUS; cpu++)
    {
      memcpy((void *)((uintptr_t)_sdata_percpu + PERCPU_OFFSET * cpu),
             _ldata_percpu,
             (uintptr_t)_edata_percpu - (uintptr_t)_sdata_percpu);
    }
#endif

#ifdef CONFIG_BUILD_PROTECTED
  fvp_userspace();
#endif

  /* Perform board-specific device initialization. This would include
   * configuration of board specific resources such as GPIOs, LEDs, etc.
   */

  fvp_board_initialize();

#ifdef CONFIG_ARCH_PERF_EVENTS
  up_perf_init((void *)CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC);
#endif
}

/****************************************************************************
 * Name: arm64_mpu_init_regions
 *
 ****************************************************************************/

void arm64_mpu_init_regions(void)
{
#ifdef CONFIG_BUILD_PROTECTED
  uintptr_t ubase;
  size_t    usize;
#endif

  /* Kernel text region */

  mpu_configure_region((uintptr_t)_stext, _etext -  _stext,
                       P_RO_U_NA_MSK | SHAREABLE_MSK,
                       MPU_MAIR_INDEX_SRAM);

  /* Per-CPU data region */
#ifdef CONFIG_PERCPU_SECTION
  mpu_configure_region((uintptr_t)_sdata_percpu,
                       PERCPU_OFFSET * CONFIG_NCPUS,
                       NOT_EXEC | P_RW_U_NA_MSK | SHAREABLE_MSK,
                       MPU_MAIR_INDEX_SRAM);
#endif

  /* Kernel data base and size */

  mpu_configure_region((uintptr_t)_sbss, g_idle_topstack - _sbss,
                       NOT_EXEC | P_RW_U_NA_MSK | SHAREABLE_MSK,
                       MPU_MAIR_INDEX_SRAM);

#ifdef CONFIG_BUILD_PROTECTED
  ubase = (uintptr_t)USERSPACE->us_bssend +
                    CONFIG_MM_KERNEL_HEAPSIZE;
  usize = CONFIG_RAM_END - ubase;

  /* User heap base and size */

#ifdef CONFIG_MM_TASK_HEAP
  g_addrenv_heap_region[0] =
#endif

  mpu_configure_region(ubase, usize,
                       NOT_EXEC | P_RW_U_RW_MSK | SHAREABLE_MSK,
                       MPU_MAIR_INDEX_SRAM);

  /* User CONFIG_NUTTX_USERSPACE */

  mpu_configure_region(CONFIG_NUTTX_USERSPACE,
                       USERSPACE->us_textstart - CONFIG_NUTTX_USERSPACE,
                       NOT_EXEC | P_RO_U_RO_MSK | SHAREABLE_MSK,
                       MPU_MAIR_INDEX_SRAM);

  /* User text region */

  mpu_configure_region(USERSPACE->us_textstart,
                       USERSPACE->us_textend - USERSPACE->us_textstart,
                       P_RO_U_RO_MSK | SHAREABLE_MSK,
                       MPU_MAIR_INDEX_SRAM);

  /* User data base and size */

  mpu_configure_region(USERSPACE->us_datastart,
                       USERSPACE->us_bssend - USERSPACE->us_datastart,
                       NOT_EXEC | P_RW_U_RW_MSK | SHAREABLE_MSK,
                       MPU_MAIR_INDEX_SRAM);

  /* Kernel heap base and size */

  mpu_configure_region((uintptr_t)USERSPACE->us_bssend,
                       CONFIG_MM_KERNEL_HEAPSIZE,
                       NOT_EXEC | P_RW_U_NA_MSK | SHAREABLE_MSK,
                       MPU_MAIR_INDEX_SRAM);
#else
  /* Kernel heap base and size */

  mpu_configure_region((uintptr_t)g_idle_topstack,
                       CONFIG_RAM_END - (uintptr_t)g_idle_topstack,
                       NOT_EXEC | P_RW_U_RW_MSK | SHAREABLE_MSK,
                       MPU_MAIR_INDEX_SRAM);
#endif

  /* Device region */

  mpu_configure_region(CONFIG_DEVICEIO1_BASEADDR, CONFIG_DEVICEIO1_SIZE,
                       NOT_EXEC | P_RW_U_NA_MSK | NON_SHAREABLE_MSK,
                       MPU_MAIR_INDEX_DEVICE);

  /* Device region */

  mpu_configure_region(CONFIG_DEVICEIO2_BASEADDR, CONFIG_DEVICEIO2_SIZE,
                       NOT_EXEC | P_RW_U_NA_MSK | NON_SHAREABLE_MSK,
                       MPU_MAIR_INDEX_DEVICE);
}
