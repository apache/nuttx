/****************************************************************************
 * arch/risc-v/src/common/riscv_cpuidmap.c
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

#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "riscv_internal.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Optional .rodata map: cpuid -> hartid. Override in board/chip code for
 * non-contiguous or permuted hartid<->cpuid mappings. Sentinel -1 in
 * element 0 falls back to CONFIG_ARCH_RV_HARTID_BASE offset.
 */

const int weak_data g_riscv_hartid_map[CPU_SETSIZE] =
{
  -1
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_this_cpu
 *
 * Description:
 *   Return the logical core number. Default implementation is 1:1 mapping,
 *   i.e. physical=logical.
 *
 ****************************************************************************/

int up_this_cpu(void)
{
  return riscv_hartid_to_cpuid(up_cpu_index());
}

/****************************************************************************
 * Name: riscv_hartid_to_cpuid
 *
 * Description:
 *   Convert physical core number to logical core number. Default
 *   implementation is 1:1 mapping, i.e. physical=logical.
 *
 ****************************************************************************/

int weak_function riscv_hartid_to_cpuid(int hart)
{
#ifdef CONFIG_SMP
  if (g_riscv_hartid_map[0] >= 0)
    {
      int i;

      for (i = 0; i < CPU_SETSIZE; i++)
        {
          if (g_riscv_hartid_map[i] == hart)
            {
              return i;
            }
        }

      return -1;
    }

  return hart - CONFIG_ARCH_RV_HARTID_BASE;
#else
  return 0;
#endif
}

/****************************************************************************
 * Name: riscv_cpuid_to_hartid
 *
 * Description:
 *   Convert logical core number to physical core number. Default
 *   implementation is 1:1 mapping, i.e. physical=logical.
 *
 ****************************************************************************/

int weak_function riscv_cpuid_to_hartid(int cpu)
{
#ifdef CONFIG_SMP
  if (g_riscv_hartid_map[0] >= 0)
    {
      DEBUGASSERT(cpu >= 0 && cpu < CPU_SETSIZE);
      return g_riscv_hartid_map[cpu];
    }

  return cpu + CONFIG_ARCH_RV_HARTID_BASE;
#else
  return up_cpu_index();
#endif
}
