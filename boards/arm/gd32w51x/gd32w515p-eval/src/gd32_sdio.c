/****************************************************************************
 * boards/arm/gd32w51x/gd32w515p-eval/src/gd32_sdio.c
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

#include <debug.h>
#include <errno.h>

#include <nuttx/sdio.h>
#include <nuttx/mmcsd.h>

#include "gd32w51x_sdio.h"
#include "gd32w515p-eval.h"

#ifdef CONFIG_MMCSD

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define SDIO_SLOTNO 0  /* Only one slot */
#define SDIO_MINOR  0  /* /dev/mmcsd0 */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_sdio_initialize
 *
 * Description:
 *   Bind the SDIO controller to the MMC/SD block driver (/dev/mmcsd0).
 *
 ****************************************************************************/

int gd32_sdio_initialize(void)
{
  struct sdio_dev_s *sdio;
  int ret;

  sdio = sdio_initialize(SDIO_SLOTNO);
  if (sdio == NULL)
    {
      ferr("ERROR: Failed to initialize SDIO slot %d\n", SDIO_SLOTNO);
      return -ENODEV;
    }

  ret = mmcsd_slotinitialize(SDIO_MINOR, sdio);
  if (ret < 0)
    {
      ferr("ERROR: Failed to bind SDIO to the MMC/SD driver: %d\n", ret);
      return ret;
    }

  /* The card detect switch of the socket is not wired to the MCU: report
   * a card, the MMC/SD driver then probes it.
   */

  sdio_mediachange(sdio, true);
  return OK;
}

#endif /* CONFIG_MMCSD */
