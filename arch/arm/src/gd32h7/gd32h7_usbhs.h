/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_usbhs.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_USBHS_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_USBHS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_GD32H7_USBHS

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_usbhs_clockconfig
 *
 * Description:
 *   Power the USB PHYs and clock one of the USBHS controllers.  Called by
 *   the USB device and the USB host drivers.
 *
 * Input Parameters:
 *   port - 0: USBHS0; 1: USBHS1
 *
 * Returned Value:
 *   Zero on success; -ETIMEDOUT if the regulator or the PLL does not get
 *   ready; -ENODEV if the controller is not enabled.
 *
 ****************************************************************************/

int gd32_usbhs_clockconfig(int port);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* CONFIG_GD32H7_USBHS */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_USBHS_H */
