/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_sdio.c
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

#include <nuttx/mmcsd.h>
#include <nuttx/sdio.h>

#include "gd32h7_sdio.h"
#include "gd32h759i-start.h"

#ifdef CONFIG_MMCSD_SDIO

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The SD card on SPI3 takes /dev/mmcsd0 when both are enabled */

#if defined(CONFIG_GD32H7_SPI3) && defined(CONFIG_MMCSD_SPI)
#  define SDIO_MINOR 1
#else
#  define SDIO_MINOR 0
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_sdio_setup
 *
 * Description:
 *   Initialize SDIO1 and register the SD card slot on it.  The slot has no
 *   card detect line, so the card is reported as present.
 *
 ****************************************************************************/

int gd32_sdio_setup(void)
{
  struct sdio_dev_s *sdio;
  int ret;

  sdio = sdio_initialize(0);
  if (sdio == NULL)
    {
      ferr("ERROR: Failed to initialize SDIO1\n");
      return -ENODEV;
    }

  ret = mmcsd_slotinitialize(SDIO_MINOR, sdio);
  if (ret < 0)
    {
      ferr("ERROR: Failed to bind SDIO1 to the MMC/SD driver: %d\n", ret);
      return ret;
    }

  sdio_mediachange(sdio, true);
  return OK;
}

#endif /* CONFIG_MMCSD_SDIO */
