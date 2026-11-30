/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_pcf8563.c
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
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/timers/pcf8563.h>

#include "stm32_i2c.h"
#include "portenta-h7.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_rtc_initialize
 *
 * Description:
 *   clock_initialize() calls up_rtc_initialize() before the I2C bus is up,
 *   so there is nothing to do here for the external RTC.  The PCF8563 is
 *   bound by stm32_pcf8563_initialize() from stm32_bringup().
 *
 ****************************************************************************/

int up_rtc_initialize(void)
{
  return OK;
}

/****************************************************************************
 * Name: stm32_pcf8563_initialize
 *
 * Description:
 *   Bind the Machine Control PCF8563 as the system RTC and synchronize the
 *   system time to it.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int stm32_pcf8563_initialize(void)
{
  struct i2c_master_s *i2c;
  int ret;

  i2c = stm32_i2cbus_initialize(PMC_PCF8563_I2CBUS);
  if (i2c == NULL)
    {
      return -ENODEV;
    }

  ret = pcf8563_rtc_initialize(i2c);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: pcf8563_rtc_initialize() failed: %d\n", ret);
      return ret;
    }

  /* Synchronize the system time to the RTC time */

  clock_synchronize(NULL);
  return OK;
}
