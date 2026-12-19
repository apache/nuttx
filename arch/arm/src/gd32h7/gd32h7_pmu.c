/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_pmu.c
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

#include <stdint.h>

#include "arm_internal.h"
#include "hardware/gd32h7_memorymap.h"
#include "hardware/gd32h7_pmu.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_pmu.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Supply control bits: PMU_CTL2 on the GD32H73x/75x (with the LDO), PMU_CTL3
 * on the GD32H77x/78x (no LDO).  Valid combinations are listed in table
 * 5-1 of the GD32H73x/75x user manual.
 */

#ifdef CONFIG_GD32H7_GD32H73X_75X
#  define PMU_SUPPLY_REG    GD32H7_PMU_CTL2
#  define PMU_SUPPLY_MASK   (PMU_CTL2_BYPASS | PMU_CTL2_LDOEN | \
                             PMU_CTL2_DVSEN)
#  define PMU_SUPPLY_LDO    PMU_CTL2_LDOEN
#  define PMU_SUPPLY_SMPS   PMU_CTL2_DVSEN
#  define PMU_SUPPLY_BYPASS PMU_CTL2_BYPASS
#else
#  define PMU_SUPPLY_REG    GD32H7_PMU_CTL3
#  define PMU_SUPPLY_MASK   (PMU_CTL3_BYPASS | PMU_CTL3_DVSEN)
#  define PMU_SUPPLY_SMPS   PMU_CTL3_DVSEN
#  define PMU_SUPPLY_BYPASS PMU_CTL3_BYPASS
#endif

#if defined(CONFIG_GD32H7_PMU_LDO)
#  define PMU_SUPPLY_MODE   PMU_SUPPLY_LDO
#elif defined(CONFIG_GD32H7_PMU_SMPS)
#  define PMU_SUPPLY_MODE   PMU_SUPPLY_SMPS
#elif defined(CONFIG_GD32H7_PMU_BYPASS)
#  define PMU_SUPPLY_MODE   PMU_SUPPLY_BYPASS
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_pmu_supply_config
 ****************************************************************************/

void gd32h7_pmu_supply_config(void)
{
#ifdef PMU_SUPPLY_MODE
  modifyreg32(GD32H7_RCU_APB4EN, 0, RCU_APB4EN_PMUEN);
  modifyreg32(PMU_SUPPLY_REG, PMU_SUPPLY_MASK, PMU_SUPPLY_MODE);

#  ifdef CONFIG_GD32H7_GD32H73X_75X
  while ((getreg32(GD32H7_PMU_CTL3) & PMU_CTL3_VOVRF) == 0)
    {
    }
#  endif
#endif
}

/****************************************************************************
 * Name: gd32h7_pmu_vcore_protect
 ****************************************************************************/

#ifdef CONFIG_GD32H7_VCORE_UVD
void gd32h7_pmu_vcore_protect(void)
{
  /* Same order as the firmware library: detector off, 0.8 V threshold
   * (VUVDVC = 0), core power-down reset on, detector on.
   */

  modifyreg32(GD32H7_RCU_APB4EN, 0, RCU_APB4EN_PMUEN);
  modifyreg32(GD32H7_PMU_CTL0, PMU_CTL0_VUVDEN, 0);
  modifyreg32(GD32H7_PMU_CTL0, PMU_CTL0_VUVDVC_MASK, 0);
  modifyreg32(GD32H7_PMU_CTL0, 0, PMU_CTL0_COREPDREN);
  modifyreg32(GD32H7_PMU_CTL0, 0, PMU_CTL0_VUVDEN);
}
#endif
