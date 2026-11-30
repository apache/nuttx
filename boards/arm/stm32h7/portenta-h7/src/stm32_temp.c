/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_temp.c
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

#include <nuttx/sensors/max31865.h>
#include <nuttx/spi/spi.h>

#include "stm32_gpio.h"
#include "stm32_spi.h"
#include "portenta-h7.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Probe channel switches */

static const uint32_t g_temp_ch[PMC_TEMP_NCHANNELS] =
{
  GPIO_PMC_TEMP_CH0,
  GPIO_PMC_TEMP_CH1,
  GPIO_PMC_TEMP_CH2,
};

static const struct max31865_config_s g_rtd_config =
{
  .wires      = CONFIG_PORTENTAH7_PMC_TEMP_RTD_WIRES,
  .filter50hz = true,
  .rref       = 400,
  .r0         = 100,
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_temp_select
 *
 * Description:
 *   Called from the SPI2 chip select.  Selecting a channel also connects
 *   its probe to the converter, and the probe stays connected after the
 *   deselect, while the converter is measuring.
 *
 ****************************************************************************/

void stm32_temp_select(int channel, bool selected)
{
  int i;

  if (selected)
    {
      for (i = 0; i < PMC_TEMP_NCHANNELS; i++)
        {
          stm32_gpiowrite(g_temp_ch[i], i == channel);
        }
    }

  stm32_gpiowrite(GPIO_PMC_RTD_CS, !selected);
}

/****************************************************************************
 * Name: stm32_temp_initialize
 *
 * Description:
 *   Register the probe channels as the uORB sensors sensor_temp<n>.
 *
 ****************************************************************************/

int stm32_temp_initialize(void)
{
  FAR struct spi_dev_s *spi;
  int ret;
  int i;

  for (i = 0; i < PMC_TEMP_NCHANNELS; i++)
    {
      stm32_configgpio(g_temp_ch[i]);
    }

  /* Connect the probes to the RTD converter */

  stm32_configgpio(GPIO_PMC_TEMP_RTD);
  stm32_gpiowrite(GPIO_PMC_TEMP_RTD, true);

  spi = stm32_spibus_initialize(2);
  if (spi == NULL)
    {
      return -ENODEV;
    }

  for (i = 0; i < PMC_TEMP_NCHANNELS; i++)
    {
      ret = max31865_register_uorb(i, spi, &g_rtd_config);
      if (ret < 0)
        {
          return ret;
        }
    }

  return OK;
}
