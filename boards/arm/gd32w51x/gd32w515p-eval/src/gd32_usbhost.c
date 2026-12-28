/****************************************************************************
 * boards/arm/gd32w51x/gd32w515p-eval/src/gd32_usbhost.c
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
#include <debug.h>

#include <nuttx/kthread.h>
#include <nuttx/usb/usbhost.h>

#include <arch/board/board.h>

#include "gd32w51x_gpio.h"
#include "gd32w51x_usbfs.h"
#include "gd32w515p-eval.h"

#ifdef CONFIG_USBHOST

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define USBHOST_WAITER_PRIORITY   100
#define USBHOST_WAITER_STACKSIZE  2048

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct usbhost_connection_s *g_usbconn;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_usbhost_waiter
 *
 * Description:
 *   Wait for USB devices to be connected and enumerate them.
 *
 ****************************************************************************/

static int gd32_usbhost_waiter(int argc, char *argv[])
{
  struct usbhost_hubport_s *hport;

  for (; ; )
    {
      /* Wait for the device to change state */

      DEBUGVERIFY(CONN_WAIT(g_usbconn, &hport));
      uinfo("%s\n", hport->connected ? "connected" : "disconnected");

      /* Enumerate a newly connected device */

      if (hport->connected)
        {
          CONN_ENUMERATE(g_usbconn, hport);
        }
    }

  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_usbhost_vbusdrive
 *
 * Description:
 *   Switch the 5 V VBUS supply of the CN1 connector: PC4 drives the base of
 *   the Q1 PNP transistor, low to supply VBUS.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32W51X_USBFS_VBUS_CONTROL
void gd32_usbhost_vbusdrive(int iface, bool enable)
{
  DEBUGASSERT(iface == 0);
  gd32_gpio_write(GPIO_USBFS_PWRON, !enable);
}
#endif

/****************************************************************************
 * Name: gd32_usbhost_initialize
 *
 * Description:
 *   Register the USB host class drivers, initialize the USBFS in host mode
 *   and start the thread that waits for devices.
 *
 ****************************************************************************/

int gd32_usbhost_initialize(void)
{
  int ret;

  /* VBUS off until the host driver drives it */

  gd32_gpio_config(GPIO_USBFS_PWRON);

#ifdef CONFIG_USBHOST_MSC
  ret = usbhost_msc_initialize();
  if (ret < 0)
    {
      uerr("ERROR: Failed to register the mass storage class: %d\n", ret);
    }
#endif

#ifdef CONFIG_USBHOST_HIDKBD
  ret = usbhost_kbdinit();
  if (ret < 0)
    {
      uerr("ERROR: Failed to register the HID keyboard class: %d\n", ret);
    }
#endif

  g_usbconn = gd32_otgfshost_initialize(0);
  if (g_usbconn == NULL)
    {
      return -ENODEV;
    }

  ret = kthread_create("usbhost", USBHOST_WAITER_PRIORITY,
                       USBHOST_WAITER_STACKSIZE, gd32_usbhost_waiter,
                       NULL);
  return ret < 0 ? ret : OK;
}

#endif /* CONFIG_USBHOST */
