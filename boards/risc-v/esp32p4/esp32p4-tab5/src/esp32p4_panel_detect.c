/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/esp32p4_panel_detect.c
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
#include <stdint.h>
#include <syslog.h>

#include <nuttx/i2c/i2c_master.h>
#include <nuttx/sched.h>

#include "espressif/esp_i2c.h"
#include "esp32p4-tab5.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define TAB5_ST712X_ADDR        0x55
#define TAB5_ST712X_FREQUENCY   100000
#define TAB5_ST712X_RETRIES     10

/****************************************************************************
 * Private Data
 ****************************************************************************/

static bool g_st7123;

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tab5_panel_detect
 *
 * Description:
 *   Identify the Sitronix TDDI panel before DSI host setup. Use the same
 *   two-byte register address as the existing ST7123 input driver.
 *
 ****************************************************************************/

int tab5_panel_detect(void)
{
  FAR struct i2c_master_s *i2c;
  struct i2c_config_s config =
  {
    .frequency = TAB5_ST712X_FREQUENCY,
    .address = TAB5_ST712X_ADDR,
    .addrlen = 7,
  };

  uint8_t reg[2];
  uint8_t id = 0;
  int ret = -ENODEV;
  int i;

  reg[0] = 0;
  reg[1] = 0;

  i2c = esp_i2cbus_initialize(ESPRESSIF_I2C0);
  if (i2c == NULL)
    {
      return -ENODEV;
    }

  for (i = 0; i < TAB5_ST712X_RETRIES; i++)
    {
      ret = i2c_writeread(i2c, &config, reg, sizeof(reg), &id, 1);
      if (ret == OK && (id == 1 || id == 3))
        {
          g_st7123 = id == 3;
          break;
        }

      if (ret >= 0)
        {
          ret = -ENODEV;
        }

      nxsched_msleep(20);
    }

  esp_i2cbus_uninitialize(i2c);

  if (ret == OK)
    {
      syslog(LOG_INFO, "Tab5 LCD: %s (FW ID 0x%02x)\n",
             g_st7123 ? "ST7123" : "ST7121", id);
    }
  else
    {
      syslog(LOG_ERR, "ERROR: Tab5 LCD detection failed: %d, ID 0x%02x\n",
             ret, id);
    }

  return ret;
}

bool tab5_panel_is_st7123(void)
{
  return g_st7123;
}
