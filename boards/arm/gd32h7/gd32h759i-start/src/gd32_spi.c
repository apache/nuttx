/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_spi.c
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

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/mmcsd.h>
#include <nuttx/spi/spi.h>

#include "gd32h7_gpio.h"
#include "gd32h7_spi.h"
#include "gd32h759i-start.h"

#ifdef CONFIG_GD32H7_SPI3

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_spi3select
 *
 * Description:
 *   Drive the chip select of the device on SPI3: only the SD card, on
 *   PE11.
 *
 ****************************************************************************/

void gd32_spi3select(struct spi_dev_s *dev, uint32_t devid, bool selected)
{
  spiinfo("devid: %08" PRIx32 " CS: %s\n",
          devid, selected ? "assert" : "de-assert");

  if (devid == SPIDEV_MMCSD(0))
    {
      gd32_gpio_write(GPIO_SPI3_CS_SD, !selected);
    }
}

/****************************************************************************
 * Name: gd32_spi3status
 *
 * Description:
 *   The slot has no card detect nor write protect switch: report a card.
 *
 ****************************************************************************/

uint8_t gd32_spi3status(struct spi_dev_s *dev, uint32_t devid)
{
  return devid == SPIDEV_MMCSD(0) ? SPI_STATUS_PRESENT : 0;
}

#ifdef CONFIG_SPI_CMDDATA
/****************************************************************************
 * Name: gd32_spi3cmddata
 ****************************************************************************/

int gd32_spi3cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd)
{
  return -ENODEV;
}
#endif

/****************************************************************************
 * Name: gd32_spi_setup
 *
 * Description:
 *   Initialize SPI3 and register the SD card slot on it as /dev/mmcsd0.
 *
 ****************************************************************************/

int gd32_spi_setup(void)
{
  struct spi_dev_s *spi;
  int ret = OK;

  gd32_gpio_config(GPIO_SPI3_CS_SD);

  spi = gd32_spibus_initialize(3);
  if (spi == NULL)
    {
      return -ENODEV;
    }

#ifdef CONFIG_MMCSD_SPI
  ret = mmcsd_spislotinitialize(0, 0, spi);
#endif

  return ret;
}

#endif /* CONFIG_GD32H7_SPI3 */
