/****************************************************************************
 * boards/tricore/tc3x/a2g-tc397xa-3v3-tft/src/tc397_bringup.c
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

#include <sys/param.h>
#include <sys/types.h>
#include <syslog.h>

#include <nuttx/fs/fs.h>
#include <nuttx/ioexpander/gpio.h>

#include "aurix/tricore_gpio_port.h"
#include "tricore_internal.h"
#include "tc397.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_GPIO_LOWER_HALF
static const uint8_t g_led_pins[] =
{
  LED1_PIN, LED2_PIN, LED3_PIN, LED4_PIN
};
#endif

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
 * Name: tc397_bringup
 *
 * Description:
 *   Bring up board features
 *
 ****************************************************************************/

int tc397_bringup(void)
{
#ifdef CONFIG_GPIO_LOWER_HALF
  FAR struct ioexpander_dev_s *port;
  int i;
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

#ifdef CONFIG_GPIO_LOWER_HALF
  /* The user LEDs as /dev/gpio0 to /dev/gpio3, off (high) at boot */

  port = tricore_gpio_port_initialize(LED_PORT);
  if (port == NULL)
    {
      syslog(LOG_ERR, "ERROR: Failed to create the LED port\n");
    }
  else
    {
      for (i = 0; i < nitems(g_led_pins); i++)
        {
          IOEXP_WRITEPIN(port, g_led_pins[i], true);

          ret = gpio_lower_half(port, g_led_pins[i], GPIO_OUTPUT_PIN, i);
          if (ret < 0)
            {
              syslog(LOG_ERR, "ERROR: Failed to register LED%d: %d\n",
                     i + 1, ret);
            }
        }
    }
#endif

  UNUSED(ret);
  return OK;
}
