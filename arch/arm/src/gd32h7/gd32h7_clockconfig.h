/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_clockconfig.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_CLOCKCONFIG_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_CLOCKCONFIG_H

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_clockconfig
 *
 * Description:
 *   Called early in the boot sequence, after the core supply is configured
 *   (gd32h7_pmu_supply_config).  Brings up HXTAL and PLL0 with the values
 *   of the board.h file and switches the system clock to PLL0P.
 *
 ****************************************************************************/

void gd32h7_clockconfig(void);

#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_CLOCKCONFIG_H */
