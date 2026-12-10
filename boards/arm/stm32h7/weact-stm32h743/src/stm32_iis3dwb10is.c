/****************************************************************************
 * boards/arm/stm32h7/weact-stm32h743/src/stm32_iis3dwb10is.c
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
#include <stdbool.h>

#include <nuttx/spi/spi.h>
#include <nuttx/sensors/iis3dwb10is.h>

#include "stm32_gpio.h"
#include "stm32_spi.h"
#include "weact-stm32h743.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_STM32_SPI1
#  error "The IIS3DWB10IS needs CONFIG_STM32_SPI1"
#endif

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int iis3dwb10is_attach(xcpt_t handler, void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct iis3dwb10is_config_s g_iis3dwb10is_config =
{
  .attach  = iis3dwb10is_attach,
  .int_pin = IIS3DWB10IS_INT1,
  .fs      = IIS3DWB10IS_FS_50G,
  .lpf1    = IIS3DWB10IS_LPF1_AUTO,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iis3dwb10is_attach
 *
 * Description:
 *   Call the driver on the rising edges of INT1, the FIFO watermark.
 *
 ****************************************************************************/

static int iis3dwb10is_attach(xcpt_t handler, void *arg)
{
  return stm32_gpiosetevent(GPIO_IIS3DWB10IS_INT1, true, false, false,
                            handler, arg);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_iis3dwb10is_initialize
 *
 * Description:
 *   Register the IIS3DWB10IS vibration sensor as /dev/uorb/sensor_accel0.
 *
 ****************************************************************************/

int stm32_iis3dwb10is_initialize(void)
{
  struct spi_dev_s *spi;

  spi = stm32_spibus_initialize(IIS3DWB10IS_SPI_BUS);
  if (spi == NULL)
    {
      return -ENODEV;
    }

  stm32_configgpio(GPIO_IIS3DWB10IS_INT1);

  return iis3dwb10is_register(0, spi, &g_iis3dwb10is_config);
}
