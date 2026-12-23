/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_exmc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_EXMC_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_EXMC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>

#include "hardware/gd32h7_exmc.h"

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(CONFIG_GD32H7_EXMC_SDRAM) || defined(CONFIG_GD32H7_EXMC_SDRAM1)

/****************************************************************************
 * Name: gd32h7_sdraminitialize
 *
 * Description:
 *   Initialize the EXMC and the SDRAM devices: the device 0 at
 *   GD32H7_SDRAM0_BASE (CONFIG_GD32H7_EXMC_SDRAM) and the device 1 at
 *   GD32H7_SDRAM1_BASE (CONFIG_GD32H7_EXMC_SDRAM1).  It runs once, early
 *   in the boot: after the clocks and before the MPU opens the SDRAM
 *   regions and the caches are enabled.
 *
 * Returned Value:
 *   Zero (OK) on success; -ETIMEDOUT if the controller does not accept the
 *   commands; -ENODEV if a memory does not keep what is written to it.
 *
 ****************************************************************************/

int gd32h7_sdraminitialize(void);

#endif

#ifdef CONFIG_GD32H7_EXMC_SDRAM

/****************************************************************************
 * Name: gd32h7_sdram_ready
 *
 * Description:
 *   Return true if gd32h7_sdraminitialize() found a working SDRAM on the
 *   device 0.
 *
 ****************************************************************************/

bool gd32h7_sdram_ready(void);

#endif /* CONFIG_GD32H7_EXMC_SDRAM */

#ifdef CONFIG_GD32H7_EXMC_SDRAM1

/****************************************************************************
 * Name: gd32h7_sdram1_ready
 *
 * Description:
 *   Return true if gd32h7_sdraminitialize() found a working SDRAM on the
 *   device 1.
 *
 ****************************************************************************/

bool gd32h7_sdram1_ready(void);

#endif /* CONFIG_GD32H7_EXMC_SDRAM1 */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_EXMC_H */
