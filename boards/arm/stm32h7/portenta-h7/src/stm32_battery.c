/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_battery.c
 *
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

#include <nuttx/power/battery_gauge.h>
#include <nuttx/power/max1726x.h>

#include "stm32_i2c.h"
#include "portenta-h7.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define MAX17262_I2CBUS     1
#define MAX17262_FREQUENCY  400000
#define MAX17262_RSENSE     10   /* Internal sense resistor, mOhm */

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct max1726x_config_s g_max17262_config =
{
  .frequency = MAX17262_FREQUENCY,
  .rsense    = MAX17262_RSENSE,
  .capacity  = CONFIG_PORTENTAH7_BATTERY_CAPACITY,
  .ichgterm  = CONFIG_PORTENTAH7_BATTERY_ICHGTERM,
  .vempty    = CONFIG_PORTENTAH7_BATTERY_VEMPTY,
  .vchg_4v35 = false,
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_battery_initialize
 *
 * Description:
 *   Register the MAX17262 fuel gauge as /dev/batt0.
 *
 ****************************************************************************/

int stm32_battery_initialize(void)
{
  FAR struct battery_gauge_dev_s *gauge;
  FAR struct i2c_master_s *i2c;

  i2c = stm32_i2cbus_initialize(MAX17262_I2CBUS);
  if (i2c == NULL)
    {
      return -ENODEV;
    }

  gauge = max1726x_initialize(i2c, &g_max17262_config);
  if (gauge == NULL)
    {
      return -ENODEV;
    }

  return battery_gauge_register("/dev/batt0", gauge);
}
