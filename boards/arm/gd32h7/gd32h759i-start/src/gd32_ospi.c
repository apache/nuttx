/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_ospi.c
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

#include <nuttx/fs/fs.h>
#include <nuttx/mtd/mtd.h>
#include <nuttx/spi/qspi.h>

#include "gd32h7_ospi.h"
#include "gd32h759i-start.h"

#if defined(CONFIG_GD32H7_OSPI0) && defined(CONFIG_MTD_GD25)

#ifndef CONFIG_GD25_QSPI
#  error "The flash on OSPI0 needs CONFIG_GD25_QSPI"
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_ospi_setup
 *
 * Description:
 *   Initialize the quad SPI NOR flash wired to OSPI0 (OSPIM port 0, see
 *   board.h).  It is registered as /dev/qspiflash and mounted as LittleFS
 *   on /flash, formatted on the first boot, or mapped read-only at
 *   0x90000000 with CONFIG_GD32H759I_START_OSPI_MEMMAP.
 *
 ****************************************************************************/

int gd32_ospi_setup(void)
{
  struct qspi_dev_s *qspi;
  struct mtd_dev_s *mtd;
  int ret;

  qspi = gd32_ospi_initialize(0);
  if (qspi == NULL)
    {
      ferr("ERROR: gd32_ospi_initialize(0) failed\n");
      return -ENODEV;
    }

  mtd = gd25_initialize(qspi, true);
  if (mtd == NULL)
    {
      ferr("ERROR: gd25_initialize() failed\n");
      return -ENODEV;
    }

#ifdef CONFIG_GD32H759I_START_OSPI_MEMMAP
  /* Read the flash in place at 0x90000000 with the quad I/O fast read of
   * the GD25 driver (QE was set by gd25_initialize()).
   */

  struct qspi_meminfo_s meminfo =
  {
    .flags   = QSPIMEM_READ | QSPIMEM_QUADIO,
    .addrlen = 3,
    .dummies = 6,
    .cmd     = 0xeb,
  };

  ret = gd32_ospi_enter_memorymapped(qspi, &meminfo);
  if (ret < 0)
    {
      ferr("ERROR: gd32_ospi_enter_memorymapped() failed: %d\n", ret);
      return ret;
    }

  finfo("OSPI flash mapped at 0x90000000\n");

#ifdef CONFIG_GD32H759I_START_OSPI_LOGO
  ret = gd32_ospimmap_initialize();
  if (ret < 0)
    {
      return ret;
    }
#endif
#else
  ret = register_mtddriver("/dev/qspiflash", mtd, 0755, NULL);
  if (ret < 0)
    {
      ferr("ERROR: failed to register /dev/qspiflash: %d\n", ret);
      return ret;
    }

#ifdef CONFIG_FS_LITTLEFS
  ret = nx_mount("/dev/qspiflash", "/flash", "littlefs", 0, "autoformat");
  if (ret < 0)
    {
      ferr("ERROR: failed to mount /flash: %d\n", ret);
      return ret;
    }
#endif
#endif /* CONFIG_GD32H759I_START_OSPI_MEMMAP */

  return OK;
}

#endif /* CONFIG_GD32H7_OSPI0 && CONFIG_MTD_GD25 */
