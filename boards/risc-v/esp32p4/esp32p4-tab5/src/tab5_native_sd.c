/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/tab5_native_sd.c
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

/* Boot-only board adapter for the native SDMMC host.
 * Keep this separate from the register engine and the standard SPI path.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/fs/fs.h>
#include <nuttx/sched.h>
#include <sys/mount.h>
#include <errno.h>
#include <stdbool.h>
#include <syslog.h>

#include "esp32p4-tab5.h"
#include "tab5_native_sd.h"

#if !defined(CONFIG_ESP32P4_SELECTS_REV_LESS_V3) || \
    defined(CONFIG_MMCSD_SPI) || defined(CONFIG_SMP)
#  error Native FIX10 requires pre-v3 silicon, no SPI SD, and no SMP
#endif

int pxsd_p4_nuttx_register_isolated(void);
int pxsd_p4_nuttx_shutdown_isolated(void);
int pxsd_p4_nuttx_tristate_pins(void);

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tab5_native_sd_initialize
 *
 * Description:
 *   Power the card, register the device and mount the volume.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL.
 ****************************************************************************/

int tab5_native_sd_initialize(void)
{
  int ret;
  int cleanup;

  /* Boot-only, before another task can own the SD host. Preserve the
   * FIX10 high-impedance / LDO sequencing. Never fall back to SPI.
   */

  ret = pxsd_p4_nuttx_tristate_pins();
  if (ret < 0)
    {
      return ret;
    }

  ret = tab5_sd_card_power(false);
  if (ret == -EINVAL)
    {
      ret = tab5_sd_card_power(true);
      if (ret == 0)
        {
          nxsched_msleep(30);
          ret = tab5_sd_card_power(false);
        }
    }

  if (ret < 0)
    {
      return ret;
    }

  nxsched_msleep(40);
  ret = tab5_sd_card_power(true);
  if (ret < 0)
    {
      return ret;
    }

  nxsched_msleep(30);
  ret = pxsd_p4_nuttx_register_isolated();
  if (ret == 0)
    {
      unsigned long flags = MS_RDONLY;

#ifdef CONFIG_PXSD_P4_WRITE
      if (tab5_sdio_writable())
        {
          flags = 0;
        }
#endif

      ret = nx_mount("/dev/mmcsd0", "/mnt", "vfat", flags, NULL);
    }

  if (ret == 0)
    {
      return 0;
    }

  /* Never remove power or release pins while the controller may still
   * own DMA or a registered block inode. No retry after a failed cleanup.
   */

  cleanup = pxsd_p4_nuttx_shutdown_isolated();
  if (cleanup == 0)
    {
      cleanup = pxsd_p4_nuttx_tristate_pins();
    }

  if (cleanup == 0)
    {
      cleanup = tab5_sd_card_power(false);
    }

  if (cleanup < 0)
    {
      syslog(LOG_ERR, "SDMMC cleanup failed: %d\n", cleanup);
    }

  return ret;
}
