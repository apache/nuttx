/****************************************************************************
 * boards/tricore/tc4x/a3g-tc4d7-lite/src/tc4d7_bringup.c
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

#include <sys/types.h>
#include <syslog.h>

#include <nuttx/fs/fs.h>
#include <nuttx/ioexpander/gpio.h>

#include "aurix/tricore_gpio_port.h"
#include "tricore_internal.h"
#include "tc4d7.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_ARCH_USE_MPU
void tricore_mpuinit(void)
{
  /* TODO: Initialize the MPU. */
}
#endif

/****************************************************************************
 * Name: tc4d7_bringup
 *
 * Description:
 *   Bring up board features
 *
 ****************************************************************************/

int tc4d7_bringup(void)
{
#ifdef CONFIG_GPIO_LOWER_HALF
  FAR struct ioexpander_dev_s *port;
#endif
  int ret;

#ifdef CONFIG_FS_PROCFS
  /* Mount the procfs file system */

  ret = nx_mount(NULL, "/proc", "procfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to mount procfs at /proc: %d\n", ret);
    }
#endif

#ifdef CONFIG_FS_TMPFS
  /* Mount the tmpfs file system */

  ret = nx_mount(NULL, CONFIG_LIBC_TMPDIR, "tmpfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to mount tmpfs at %s: %d\n",
             CONFIG_LIBC_TMPDIR, ret);
    }
#endif

#ifdef CONFIG_TC4X_GETH
  ret = tc4d7_ethernet_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to initialize the Ethernet: %d\n",
             ret);
    }
#endif

#ifdef CONFIG_GPIO_LOWER_HALF
  /* The user LEDs as /dev/gpio0 and /dev/gpio1, off (high) at boot */

  port = tricore_gpio_port_initialize(LED_PORT);
  if (port == NULL)
    {
      syslog(LOG_ERR, "ERROR: Failed to create the LED port\n");
    }
  else
    {
      IOEXP_WRITEPIN(port, LED1_PIN, true);
      IOEXP_WRITEPIN(port, LED2_PIN, true);

      ret = gpio_lower_half(port, LED1_PIN, GPIO_OUTPUT_PIN, 0);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register LED1: %d\n", ret);
        }

      ret = gpio_lower_half(port, LED2_PIN, GPIO_OUTPUT_PIN, 1);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register LED2: %d\n", ret);
        }
    }
#endif

  UNUSED(ret);
  return OK;
}
