/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_spi.c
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
#include <stdint.h>
#include <errno.h>
#include <nuttx/arch.h>
#include <nuttx/debug.h>

#include <nuttx/fs/fs.h>
#include <nuttx/mtd/mtd.h>
#include <nuttx/spi/spi.h>

#include "gd32h7_gpio.h"
#include "gd32h7_spi.h"
#include "gd32h779i-eval.h"

#ifdef CONFIG_GD32H7_SPI5

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_spi5select
 *
 * Description:
 *   Drive the chip select of the device on SPI5: only the flash, on PA0.
 *
 ****************************************************************************/

void gd32_spi5select(struct spi_dev_s *dev, uint32_t devid, bool selected)
{
  if (devid == SPIDEV_FLASH(0))
    {
      gd32_gpio_write(GPIO_SPI5_CS_FLASH, !selected);

      /* The flash ends a command only if CS stays high for its deselect
       * time.  At 600 MHz the next select follows within a few cycles,
       * and the flash then took every later command as part of the first
       * one (reads returned the JEDEC ID over and over).
       */

      if (!selected)
        {
          up_udelay(1);
        }
    }
}

/****************************************************************************
 * Name: gd32_spi5status
 ****************************************************************************/

uint8_t gd32_spi5status(struct spi_dev_s *dev, uint32_t devid)
{
  return devid == SPIDEV_FLASH(0) ? SPI_STATUS_PRESENT : 0;
}

#ifdef CONFIG_SPI_CMDDATA
/****************************************************************************
 * Name: gd32_spi5cmddata
 ****************************************************************************/

int gd32_spi5cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd)
{
  return -ENODEV;
}
#endif

/****************************************************************************
 * Name: gd32_spi_setup
 *
 * Description:
 *   Initialize SPI5 and register the GD25Q16 flash on it as /dev/spiflash.
 *   With CONFIG_FS_LITTLEFS the flash is also mounted on /flash, and
 *   formatted if it has no LittleFS file system.
 *
 ****************************************************************************/

int gd32_spi_setup(void)
{
  struct spi_dev_s *spi;
#ifdef CONFIG_MTD_GD25
  struct mtd_dev_s *mtd;
  int ret;
#endif

  gd32_gpio_config(GPIO_SPI5_CS_FLASH);

  spi = gd32_spibus_initialize(5);
  if (spi == NULL)
    {
      ferr("ERROR: gd32_spibus_initialize(5) failed\n");
      return -ENODEV;
    }

#ifdef CONFIG_MTD_GD25
  mtd = gd25_initialize(spi, 0);
  if (mtd == NULL)
    {
      ferr("ERROR: gd25_initialize() failed\n");
      return -ENODEV;
    }

  ret = register_mtddriver("/dev/spiflash", mtd, 0755, NULL);
  if (ret < 0)
    {
      ferr("ERROR: failed to register /dev/spiflash: %d\n", ret);
      return ret;
    }

#ifdef CONFIG_FS_LITTLEFS
  ret = nx_mount("/dev/spiflash", "/flash", "littlefs", 0, "autoformat");
  if (ret < 0)
    {
      ferr("ERROR: failed to mount /flash: %d\n", ret);
      return ret;
    }
#endif
#endif

  return OK;
}

#endif /* CONFIG_GD32H7_SPI5 */
