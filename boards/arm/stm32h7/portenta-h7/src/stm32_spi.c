/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_spi.c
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
#include <stdbool.h>

#include <nuttx/spi/spi.h>

#include "stm32_gpio.h"
#include "stm32_spi.h"
#include "portenta-h7.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_spidev_initialize
 *
 * Description:
 *   Configure the SPI chip select pins.
 *
 ****************************************************************************/

void stm32_spidev_initialize(void)
{
#if defined(CONFIG_STM32_SPI2) && defined(CONFIG_PORTENTAH7_MACHINE_CONTROL)
  stm32_configgpio(GPIO_PMC_TC_CS);
  stm32_configgpio(GPIO_PMC_RTD_CS);
#endif
}

/****************************************************************************
 * Name:  stm32_spi2select and stm32_spi2status
 *
 * Description:
 *   Select or deselect the SPI2 devices.
 *
 ****************************************************************************/

#ifdef CONFIG_STM32_SPI2
void stm32_spi2select(struct spi_dev_s *dev, uint32_t devid, bool selected)
{
#ifdef CONFIG_PORTENTAH7_PMC_TEMP_RTD
  if (devid >= SPIDEV_TEMPERATURE(0) &&
      devid < SPIDEV_TEMPERATURE(PMC_TEMP_NCHANNELS))
    {
      stm32_temp_select(devid - SPIDEV_TEMPERATURE(0), selected);
    }
#endif
}

uint8_t stm32_spi2status(struct spi_dev_s *dev, uint32_t devid)
{
  return 0;
}
#endif
