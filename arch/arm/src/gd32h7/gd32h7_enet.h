/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_enet.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_ENET_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_ENET_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/gd32h7_enet.h"

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_enetinitialize
 *
 * Description:
 *   Initialize one Ethernet interface.  arm_netinitialize() initializes
 *   all enabled MACs, unless CONFIG_NETDEV_LATEINIT is selected: then the
 *   board calls this function.
 *
 * Input Parameters:
 *   intf - 0 for the first enabled MAC (ENET0 if enabled), 1 for the
 *          second.
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_ENET0) || defined(CONFIG_GD32H7_ENET1)
int gd32_enetinitialize(int intf);
#endif

/****************************************************************************
 * Name: gd32_phy_boardinitialize
 *
 * Description:
 *   Some boards require specialized initialization of the PHY before it
 *   can be used.  With CONFIG_GD32H7_ENET_PHYINIT the board provides this
 *   function, called after the reset of the PHY.
 *
 * Input Parameters:
 *   intf - The interface number, as for gd32_enetinitialize()
 *
 * Returned Value:
 *   OK on success; Negated errno on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_ENET_PHYINIT
int gd32_phy_boardinitialize(int intf);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_ENET_H */
