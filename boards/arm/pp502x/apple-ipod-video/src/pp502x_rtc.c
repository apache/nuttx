/****************************************************************************
 * boards/arm/pp502x/apple-ipod-video/src/pp502x_rtc.c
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
#include <time.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/timers/pcf50605_rtc.h>

#include "apple_ipod_video.h"
#include "pp502x_i2c.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_rtc_initialize
 *
 * Description:
 *   Called by clock_initialize() before the I2C bus exists.  The chip has
 *   no RTC of its own; the RTC of the power management unit is bound by
 *   pp502x_rtc_initialize().
 *
 ****************************************************************************/

int up_rtc_initialize(void)
{
  return OK;
}

/****************************************************************************
 * Name: pp502x_rtc_initialize
 ****************************************************************************/

#ifdef CONFIG_PP502X_I2C
int pp502x_rtc_initialize(void)
{
  struct i2c_master_s *i2c;
  struct timespec ts;
  struct tm tm;
  int ret;

  i2c = pp502x_i2cbus_initialize(0);
  if (i2c == NULL)
    {
      return -ENODEV;
    }

  ret = pcf50605_rtc_initialize(i2c);
  if (ret < 0)
    {
      pp502x_i2cbus_uninitialize(i2c);
      return ret;
    }

  /* Read here: clock_synchronize(NULL) reads the RTC with interrupts off,
   * where the I2C timeout cannot run.
   */

  ret = up_rtc_getdatetime(&tm);
  if (ret < 0)
    {
      syslog(LOG_WARNING, "RTC holds no valid time (%d); set it with "
             "date -s\n", ret);
      return OK;
    }

  ts.tv_sec  = timegm(&tm);
  ts.tv_nsec = 0;
  clock_synchronize(&ts);
  return OK;
}
#endif
