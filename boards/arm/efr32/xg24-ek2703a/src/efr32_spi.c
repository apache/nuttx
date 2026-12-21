/****************************************************************************
 * boards/arm/efr32/xg24-ek2703a/src/efr32_spi.c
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
#include <inttypes.h>

#include <nuttx/debug.h>
#include <nuttx/spi/spi.h>

#include "efr32_gpio.h"
#include "efr32_spi.h"
#include "xg24-ek2703a.h"

#ifdef CONFIG_EFR32_EUSART1_ISSPI

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_spidev_initialize
 *
 * Description:
 *   Configure the chip select of the mikroBUS socket as an output, high
 *   (inactive).
 *
 ****************************************************************************/

void efr32_spidev_initialize(void)
{
  efr32_configgpio(GPIO_MIKROE_CS);
}

/****************************************************************************
 * Name: efr32_spi1_select / efr32_spi1_status / efr32_spi1_cmddata
 *
 * Description:
 *   select, status and cmddata methods of EUSART1 (struct spi_ops_s).  The
 *   mikroBUS socket has one chip select, used by the device with index 0
 *   of any type.
 *
 ****************************************************************************/

void efr32_spi1_select(FAR struct spi_dev_s *dev, uint32_t devid,
                       bool selected)
{
  spiinfo("devid: %08" PRIx32 " CS: %s\n",
          devid, selected ? "assert" : "de-assert");

  if (SPIDEVID_INDEX(devid) == 0)
    {
      efr32_gpiowrite(GPIO_MIKROE_CS, !selected);
    }
}

uint8_t efr32_spi1_status(FAR struct spi_dev_s *dev, uint32_t devid)
{
  return 0;
}

#ifdef CONFIG_SPI_CMDDATA
int efr32_spi1_cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                       bool cmd)
{
  /* The socket has no command/data line */

  return -ENODEV;
}
#endif

#endif /* CONFIG_EFR32_EUSART1_ISSPI */
