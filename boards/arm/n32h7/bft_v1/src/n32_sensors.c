/****************************************************************************
 * boards/arm/n32h7/bft_v1/src/n32_sensors.c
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

#include <arch/board/board.h>

#include <nuttx/i2c/i2c_master.h>
#include <nuttx/spi/spi.h>
#include <nuttx/sensors/qmc6309.h>
#include <nuttx/sensors/qmi8658b.h>
#include <nuttx/sensors/sc7u22.h>
#include <nuttx/sensors/spa06.h>

#include "chip.h"
#include "n32_gpio.h"
#include "n32_i2c.h"
#include "n32_spi.h"
#include "bft_v1.h"

#ifdef HAVE_N32_SENSORS

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: n32_sc7u22_attach
 *
 * Description:
 *   Connect a handler to the data ready line of the SC7U22.
 *
 ****************************************************************************/

#ifdef CONFIG_SENSORS_SC7U22
static int n32_sc7u22_attach(xcpt_t handler, FAR void *arg)
{
  return n32_gpiosetevent(GPIO_SC7U22_INT1, true, false, false,
                          handler, arg);
}

/****************************************************************************
 * Name: n32_sc7u22_setup
 *
 * Description:
 *   Register the main IMU, on SPI2 as device number 0.
 *
 ****************************************************************************/

static void n32_sc7u22_setup(void)
{
  static const struct sc7u22_config_s config =
  {
    n32_sc7u22_attach,
  };

  FAR struct spi_dev_s *spi = n32_spibus_initialize(2);
  int ret;

  if (spi == NULL)
    {
      ferr("ERROR: SPI2 is not available for the SC7U22\n");
      return;
    }

  ret = sc7u22_register(spi, 0, &config);
  if (ret < 0)
    {
      ferr("ERROR: SC7U22 registration failed: %d\n", ret);
    }
}
#endif

/****************************************************************************
 * Name: n32_qmi8658b_attach
 *
 * Description:
 *   Connect a handler to the data ready line of the QMI8658B.
 *
 ****************************************************************************/

#ifdef CONFIG_SENSORS_QMI8658B
static int n32_qmi8658b_attach(xcpt_t handler, FAR void *arg)
{
  /* The line gives a pulse for every sample */

  return n32_gpiosetevent(GPIO_QMI8658B_INT2, true, false, false,
                          handler, arg);
}

/****************************************************************************
 * Name: n32_qmi8658b_setup
 *
 * Description:
 *   Register the auxiliary IMU, on SPI1 as device number 1.
 *
 ****************************************************************************/

static void n32_qmi8658b_setup(void)
{
  static const struct qmi8658b_config_s config =
  {
    n32_qmi8658b_attach,
  };

  FAR struct spi_dev_s *spi = n32_spibus_initialize(1);
  int ret;

  if (spi == NULL)
    {
      ferr("ERROR: SPI1 is not available for the QMI8658B\n");
      return;
    }

  ret = qmi8658b_register(spi, 1, &config);
  if (ret < 0)
    {
      ferr("ERROR: QMI8658B registration failed: %d\n", ret);
    }
}
#endif

/****************************************************************************
 * Name: n32_spa06_setup
 *
 * Description:
 *   Register the barometer, on I2C2 as sensor_baro0.
 *
 ****************************************************************************/

#ifdef CONFIG_SENSORS_SPA06
static int n32_spa06_attach(xcpt_t handler, FAR void *arg)
{
  /* The interrupt of the chip is active low on a line that is pulled high */

  return n32_gpiosetevent(GPIO_SPA06_INT, false, true, false, handler, arg);
}

static void n32_spa06_setup(void)
{
  static const struct spa06_config_s config =
  {
    n32_spa06_attach,
  };

  FAR struct i2c_master_s *i2c = n32_i2cbus_initialize(2);
  int ret;

  if (i2c == NULL)
    {
      ferr("ERROR: I2C2 is not available for the SPA06-003\n");
      return;
    }

  ret = spa06_register(i2c, 0, &config);
  if (ret < 0)
    {
      ferr("ERROR: SPA06-003 registration failed: %d\n", ret);
    }
}
#endif

/****************************************************************************
 * Name: n32_qmc6309_setup
 *
 * Description:
 *   Register the magnetometer, on I2C2 as sensor_mag0.
 *
 ****************************************************************************/

#ifdef CONFIG_SENSORS_QMC6309
static void n32_qmc6309_setup(void)
{
  FAR struct i2c_master_s *i2c = n32_i2cbus_initialize(2);
  int ret;

  if (i2c == NULL)
    {
      ferr("ERROR: I2C2 is not available for the QMC6309\n");
      return;
    }

  ret = qmc6309_register_uorb(0, i2c);
  if (ret < 0)
    {
      ferr("ERROR: QMC6309 registration failed: %d\n", ret);
    }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: n32_sensors_initialize
 *
 * Description:
 *   Register the sensors on the board.  Called from n32_bringup() once the
 *   buses exist.  Device number 0 belongs to the main IMU, the auxiliary
 *   IMU is device number 1.
 *
 ****************************************************************************/

void n32_sensors_initialize(void)
{
#ifdef CONFIG_SENSORS_SC7U22
  n32_sc7u22_setup();
#endif

#ifdef CONFIG_SENSORS_QMI8658B
  n32_qmi8658b_setup();
#endif

#ifdef CONFIG_SENSORS_SPA06
  n32_spa06_setup();
#endif

#ifdef CONFIG_SENSORS_QMC6309
  n32_qmc6309_setup();
#endif
}

#endif /* HAVE_N32_SENSORS */
