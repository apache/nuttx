/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_pmu.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_PMU_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_PMU_H

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_pmu_supply_config
 *
 * Description:
 *   Select how the VCORE domain is supplied (CONFIG_GD32H7_PMU_*).  This
 *   must run right after reset, before the system clock is raised
 *   (GigaDevice AN225).  On the GD32H73x/75x it waits until the VCORE
 *   supply is ready (PMU_CTL3 VOVRF).
 *
 ****************************************************************************/

void gd32h7_pmu_supply_config(void);

/****************************************************************************
 * Name: gd32h7_pmu_vcore_protect
 *
 * Description:
 *   Enable the VCORE undervoltage detector at 0.8 V and the core
 *   power-down reset (CONFIG_GD32H7_VCORE_UVD), after the system clock is
 *   set.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_VCORE_UVD
void gd32h7_pmu_vcore_protect(void);
#endif

#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_PMU_H */
