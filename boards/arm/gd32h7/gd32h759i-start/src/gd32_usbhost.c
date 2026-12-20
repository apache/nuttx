/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_usbhost.c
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

#include <stdbool.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbhost.h>

/* nuttx/board.h declares board_usbhost_select_configuration() with the USB
 * host types, so it must come after nuttx/usb/usbhost.h.
 */

#include <nuttx/board.h>

#include "gd32h7_gpio.h"
#include "gd32h7_usbhost.h"
#include "gd32h759i-start.h"

#if defined(CONFIG_GD32H7_USBHS0) && defined(CONFIG_USBHOST)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_USBHOST_WAITER
#  error "USB host support needs CONFIG_USBHOST_WAITER"
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_usbhost_setup
 *
 * Description:
 *   Register the USB host class drivers, initialize the USBHS0 host
 *   controller on the Mini-AB connector CN3 and start the thread that
 *   waits for connections.
 *
 ****************************************************************************/

int gd32_usbhost_setup(void)
{
  struct usbhost_connection_s *conn;
  int ret;

  /* VBUS off until the host controller switches it on */

  gd32_gpio_config(GPIO_USBHS0_VBUS);

  /* Register the class drivers before the controller, so that a device
   * that is already plugged in finds them.
   */

  usbhost_drivers_initialize();

#ifdef CONFIG_USBHOST_CDCECM
  /* usbhost_drivers_initialize() does not cover CDC/ECM */

  ret = usbhost_cdcecm_initialize();
  if (ret < 0)
    {
      uerr("ERROR: usbhost_cdcecm_initialize() failed: %d\n", ret);
    }
#endif

  conn = gd32_usbhost_initialize(0);
  if (conn == NULL)
    {
      return -ENODEV;
    }

  ret = usbhost_waiter_initialize(conn);
  return ret < 0 ? ret : OK;
}

/****************************************************************************
 * Name: gd32_usbhost_vbusdrive
 *
 * Description:
 *   Switch the 5 V supply of the USB host port.  PB13 high enables the
 *   SP2526A power switch U5.
 *
 ****************************************************************************/

void gd32_usbhost_vbusdrive(int iface, bool enable)
{
  DEBUGASSERT(iface == 0);
  gd32_gpio_write(GPIO_USBHS0_VBUS, enable);
}

/****************************************************************************
 * Name: board_usbhost_select_configuration
 *
 * Description:
 *   Choose the USB configuration of a device with more than one.  The
 *   Realtek RTL8153 Ethernet adapters offer CDC/ECM only in their second
 *   configuration, the ASIX AX88179A in their third one (the first is the
 *   vendor protocol, the second CDC/NCM).  The older AX88179 has the same
 *   IDs and only the vendor configuration.
 *
 ****************************************************************************/

#ifdef CONFIG_USBHOST_CONFIGURATION_SELECTION
int board_usbhost_select_configuration(struct usbhost_hubport_s *hport,
                                       const struct usb_devdesc_s *devdesc,
                                       const struct usbhost_id_s *id)
{
  if (id->vid == 0x0bda && id->pid == 0x8153)
    {
      return 1;
    }

  if (id->vid == 0x0b95 && id->pid == 0x1790 && devdesc->nconfigs >= 3)
    {
      return 2;
    }

  return 0;
}
#endif

#endif /* CONFIG_GD32H7_USBHS0 && CONFIG_USBHOST */
