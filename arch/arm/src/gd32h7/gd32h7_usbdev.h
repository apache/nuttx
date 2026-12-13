/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_usbdev.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_USBDEV_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_USBDEV_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/usb/usbdev.h>
#include <stdbool.h>

#if defined(CONFIG_GD32H7_USBHS0) && defined(CONFIG_USBDEV)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_usbsuspend
 *
 * Description:
 *   Board logic must provide the gd32_usbsuspend() logic if the USBHS0
 *   device driver is used.  This function is called whenever the USB
 *   enters or leaves suspend mode.  This is an opportunity for the board
 *   logic to shutdown clocks, power, etc. while the USB is suspended.
 *
 * Input Parameters:
 *   dev    -- The USB device.
 *   resume -- true: leaving suspend mode; false: entering it.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void gd32_usbsuspend(struct usbdev_s *dev, bool resume);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* CONFIG_GD32H7_USBHS0 && CONFIG_USBDEV */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_USBDEV_H */
