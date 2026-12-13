/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-gui/src/gd32_bringup.c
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

#ifdef CONFIG_VIDEO_FB
#  include <nuttx/video/fb.h>
#endif

#ifdef CONFIG_GD32H7_I2C0
#  include <nuttx/i2c/i2c_master.h>
#  include "gd32h7_i2c.h"
#endif

#include "gd32h759i-gui.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization.
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=n && CONFIG_BOARDCTL=y :
 *     Called from the NSH library through board_app_initialize().
 *
 ****************************************************************************/

int gd32_bringup(void)
{
#ifdef CONFIG_GD32H7_I2C0
  struct i2c_master_s *i2c;
#endif
  int ret = OK;

#ifdef CONFIG_FS_PROCFS
  /* Mount the procfs file system */

  ret = nx_mount(NULL, "/proc", "procfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to mount procfs: %d\n", ret);
    }
#endif

#ifdef CONFIG_VIDEO_FB
  /* LCD on the TLI: /dev/fb0 */

  ret = fb_register(0, 0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: fb_register() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_I2C0
  /* I2C0: /dev/i2c0 and the GT911 touch controller as /dev/input0 */

  i2c = gd32_i2cbus_initialize(0);
  if (i2c == NULL)
    {
      syslog(LOG_ERR, "ERROR: Failed to initialize I2C0\n");
    }
  else
    {
#ifdef CONFIG_I2C_DRIVER
      ret = i2c_register(i2c, 0);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register /dev/i2c0: %d\n", ret);
        }
#endif

#ifdef CONFIG_INPUT_GT9XX
      ret = gd32_touchscreen_initialize(i2c);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register the GT911: %d\n", ret);
        }
#endif
    }
#endif

#if defined(CONFIG_GD32H7_SDIO0) && defined(CONFIG_MMCSD_SDIO)
  /* TF card on SDIO0: /dev/mmcsd0 */

  ret = gd32_sdio_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_sdio_setup() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_OSPI0) && defined(CONFIG_MTD_GD25X512ME)
  /* Octal NOR flash on OSPI0: /dev/ospiflash and /flash */

  ret = gd32_ospi_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_ospi_setup() failed: %d\n", ret);
    }
#endif

  UNUSED(ret);
  return OK;
}
