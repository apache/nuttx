/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_ospi.c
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

#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/signal.h>
#include <nuttx/mtd/mtd.h>
#include <nuttx/spi/qspi.h>

#include "gd32h7_gpio.h"
#include "gd32h7_ospi.h"
#include "gd32h779i-eval.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Reset pulse of the flash and the wait after it, in microseconds */

#define OSPI_RESET_PULSE_US   10
#define OSPI_RESET_WAIT_US    20000

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_ospi_setup
 *
 * Description:
 *   Register the GD25X512ME octal NOR flash on OSPI0 as /dev/ospiflash, and
 *   mount it on /flash if it holds a LittleFS file system.  It is never
 *   formatted here.
 *
 ****************************************************************************/

int gd32_ospi_setup(void)
{
  struct qspi_dev_s *qspi;
  struct mtd_dev_s *mtd;
  int ret;

  /* Another firmware may have left the flash in an octal command mode, which
   * a reset of the MCU alone does not change: reset the flash as well.  The
   * wait covers an erase that was interrupted by the reset.
   */

  gd32_gpio_config(GPIO_OSPI_RESET);
  up_udelay(OSPI_RESET_PULSE_US);
  gd32_gpio_write(GPIO_OSPI_RESET, true);
  nxsig_usleep(OSPI_RESET_WAIT_US);

  qspi = gd32_ospi_initialize(0);
  if (qspi == NULL)
    {
      ferr("ERROR: gd32_ospi_initialize(0) failed\n");
      return -ENODEV;
    }

  mtd = gd25x512me_initialize(qspi);
  if (mtd == NULL)
    {
      ferr("ERROR: gd25x512me_initialize() failed\n");
      return -ENODEV;
    }

  ret = register_mtddriver("/dev/ospiflash", mtd, 0755, NULL);
  if (ret < 0)
    {
      ferr("ERROR: Failed to register /dev/ospiflash: %d\n", ret);
      return ret;
    }

#ifdef CONFIG_FS_LITTLEFS
  ret = nx_mount("/dev/ospiflash", "/flash", "littlefs", 0, NULL);
  if (ret < 0)
    {
      fwarn("WARNING: No LittleFS in /dev/ospiflash: %d\n", ret);
    }
#endif

  return OK;
}
