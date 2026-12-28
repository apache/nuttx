/****************************************************************************
 * arch/arm/src/gd32w51x/gd32w51x_usbfs.h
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

#ifndef __ARCH_ARM_SRC_GD32W51X_GD32W51X_USBFS_H
#define __ARCH_ARM_SRC_GD32W51X_GD32W51X_USBFS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>

#include <nuttx/usb/usbdev.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32w51x_clockconfig.h"
#include "hardware/gd32w51x_rcu.h"
#include "hardware/gd32w51x_usbfs.h"

#ifdef CONFIG_GD32W51X_USBFS

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The USBFS has 4 IN and 4 OUT endpoints in device mode, EP0 included */

#define GD32_NENDPOINTS          (4)

/* One driver owns the core: the device and the host drivers both attach
 * the USBFS interrupt
 */

#if defined(CONFIG_USBDEV) && defined(CONFIG_USBHOST)
#  error "The USBFS works either as a USB device or as a USB host"
#endif

/* The USBFS clock is the PLL VCO divided down to 48 MHz */

#if (GD32W51X_PLLVCO_FREQ % 48000000) != 0
#  error "The USBFS needs a 336 MHz PLL VCO: CONFIG_GD32W51X_SYSCLK_168MHZ"
#endif

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************
 * Name:  gd32_usbfs_enable
 *
 * Description:
 *   Clock and reset the USBFS: 48 MHz from the PLL VCO (336 MHz / 7, with
 *   the 168 MHz system clock).  The same clock feeds the TRNG.
 *
 ****************************************************************************/

static inline void gd32_usbfs_enable(void)
{
  modifyreg32(GD32W51X_RCU_ADDCTL,
              RCU_ADDCTL_USBFSSEL | RCU_ADDCTL_USBFSDIV_MASK,
              RCU_ADDCTL_USBFSDIV(GD32W51X_PLLVCO_FREQ / 48000000));

  modifyreg32(GD32W51X_RCU_AHB1EN, 0, RCU_AHB1EN_USBFSEN);
  modifyreg32(GD32W51X_RCU_AHB1RST, 0, RCU_AHB1RST_USBFSRST);
  modifyreg32(GD32W51X_RCU_AHB1RST, RCU_AHB1RST_USBFSRST, 0);
}

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name:  gd32_usbsuspend
 *
 * Description:
 *   Board logic must provide the gd32_usbsuspend logic if the USBFS device
 *   driver is used.  This function is called whenever the USB enters or
 *   leaves suspend mode.  This is an opportunity for the board logic to
 *   shutdown clocks, power, etc. while the USB is suspended.
 *
 ****************************************************************************/

#ifdef CONFIG_USBDEV
void gd32_usbsuspend(struct usbdev_s *dev, bool resume);
#endif

/****************************************************************************
 * Name: gd32_otgfshost_initialize
 *
 * Description:
 *   Initialize the USBFS in host mode.  'controller' must be zero.  It
 *   returns the USB host connection interface: the controlling task waits
 *   for a device with its wait() method and binds it to a class driver
 *   with its enumerate() method.  Register the class drivers before.
 *
 ****************************************************************************/

#ifdef CONFIG_USBHOST
struct usbhost_connection_s;
struct usbhost_connection_s *gd32_otgfshost_initialize(int controller);

/****************************************************************************
 * Name: gd32_usbhost_vbusdrive
 *
 * Description:
 *   Board logic that switches the 5 V VBUS supply of the USB connector
 *   (CONFIG_GD32W51X_USBFS_VBUS_CONTROL).
 *
 * Input Parameters:
 *   iface  - Must be zero
 *   enable - true: supply VBUS, false: cut it
 *
 ****************************************************************************/

#ifdef CONFIG_GD32W51X_USBFS_VBUS_CONTROL
void gd32_usbhost_vbusdrive(int iface, bool enable);
#endif
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* CONFIG_GD32W51X_USBFS */
#endif /* __ARCH_ARM_SRC_GD32W51X_GD32W51X_USBFS_H */
