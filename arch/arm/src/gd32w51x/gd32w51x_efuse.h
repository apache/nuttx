/****************************************************************************
 * arch/arm/src/gd32w51x/gd32w51x_efuse.h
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

#ifndef __ARCH_ARM_SRC_GD32W51X_GD32W51X_EFUSE_H
#define __ARCH_ARM_SRC_GD32W51X_GD32W51X_EFUSE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/gd32w51x_efuse.h"

#ifdef CONFIG_GD32W51X_EFUSE

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_efuse_lock / gd32_efuse_unlock
 *
 * Description:
 *   Take and release the efuse controller, for code that runs its own
 *   operations on it (the vendor library of the Wi-Fi).
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   gd32_efuse_lock(): zero (OK) on success; a negated errno value on
 *   failure.
 *
 ****************************************************************************/

int gd32_efuse_lock(void);
void gd32_efuse_unlock(void);

/****************************************************************************
 * Name: gd32_efuse_initialize
 *
 * Description:
 *   Register the efuse as an efuse character device.
 *
 * Input Parameters:
 *   devpath - The path of the device, normally "/dev/efuse"
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_efuse_initialize(const char *devpath);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* CONFIG_GD32W51X_EFUSE */
#endif /* __ARCH_ARM_SRC_GD32W51X_GD32W51X_EFUSE_H */
