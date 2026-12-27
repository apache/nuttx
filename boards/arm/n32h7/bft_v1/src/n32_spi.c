/****************************************************************************
 * boards/arm/n32h7/bft_v1/src/n32_spi.c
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

#include <stdint.h>
#include <debug.h>

#include <nuttx/compiler.h>
#include <nuttx/spi/spi.h>

#include <arch/board/board.h>

#include "chip.h"
#include "n32_gpio.h"
#include "n32_spi.h"
#include "bft_v1.h"

#ifdef CONFIG_SPI_DRIVER
#  include <nuttx/spi/spi_transfer.h>
#endif

#ifdef CONFIG_N32H7_SPI

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: n32_spi_cs_initialize
 *
 * Description:
 *   Make a chip select pin an output that rests high.  The output latch is
 *   set before the pin becomes an output, so that the device is never
 *   selected on the way.
 *
 ****************************************************************************/

static void n32_spi_cs_initialize(uint32_t cs)
{
  n32_gpiowrite(cs, true);
  n32_configgpio(cs);
}

/****************************************************************************
 * Name: n32_spi_register
 *
 * Description:
 *   Initialize one SPI bus and register it as the next /dev/spiN.
 *
 * Input Parameters:
 *   port - SPI port number, 1 based.
 *
 ****************************************************************************/

#ifdef CONFIG_SPI_DRIVER
static void n32_spi_register(int port)
{
  FAR struct spi_dev_s *spi;
  static int minor = 0;
  int ret;

  spi = n32_spibus_initialize(port);
  if (spi == NULL)
    {
      ferr("ERROR: Failed to get SPI%d interface\n", port);
      return;
    }

  ret = spi_register(spi, minor);
  if (ret < 0)
    {
      ferr("ERROR: Failed to register SPI%d as /dev/spi%d: %d\n",
           port, minor, ret);
      n32_spibus_uninitialize(spi);
    }
  else
    {
      minor++;
    }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* Chip select methods of the buses.  Each bus carries a single device: the
 * auxiliary IMU on SPI1, the main IMU on SPI2 and the 5 V port on SPI3.
 * The device ID is therefore not examined.
 */

#ifdef CONFIG_N32H7_SPI1
void n32_spi1select(FAR struct spi_dev_s *dev, uint32_t devid, bool selected)
{
  UNUSED(dev);
  UNUSED(devid);

  n32_gpiowrite(GPIO_SPI1_CS, !selected);
}
#endif

#ifdef CONFIG_N32H7_SPI2
void n32_spi2select(FAR struct spi_dev_s *dev, uint32_t devid, bool selected)
{
  UNUSED(dev);
  UNUSED(devid);

  n32_gpiowrite(GPIO_SPI2_CS, !selected);
}
#endif

#ifdef CONFIG_N32H7_SPI3
void n32_spi3select(FAR struct spi_dev_s *dev, uint32_t devid, bool selected)
{
  UNUSED(dev);
  UNUSED(devid);

  n32_gpiowrite(GPIO_SPI3_CS, !selected);
}
#endif

/****************************************************************************
 * Name: n32_spidev_initialize
 *
 * Description:
 *   Deselect the SPI devices and register the buses as /dev/spi0 onwards,
 *   in port number order.
 *
 * Called from:
 *   n32_bringup()
 *
 ****************************************************************************/

void n32_spidev_initialize(void)
{
#ifdef CONFIG_N32H7_SPI1
  n32_spi_cs_initialize(GPIO_SPI1_CS);
#endif

#ifdef CONFIG_N32H7_SPI2
  n32_spi_cs_initialize(GPIO_SPI2_CS);
#endif

#ifdef CONFIG_N32H7_SPI3
  n32_spi_cs_initialize(GPIO_SPI3_CS);
#endif

#ifdef CONFIG_SPI_DRIVER
#  ifdef CONFIG_N32H7_SPI1
  n32_spi_register(1);
#  endif

#  ifdef CONFIG_N32H7_SPI2
  n32_spi_register(2);
#  endif

#  ifdef CONFIG_N32H7_SPI3
  n32_spi_register(3);
#  endif
#endif
}

#endif /* CONFIG_N32H7_SPI */
