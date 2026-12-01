/****************************************************************************
 * include/nuttx/power/max1726x.h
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

#ifndef __INCLUDE_NUTTX_POWER_MAX1726X_H
#define __INCLUDE_NUTTX_POWER_MAX1726X_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Battery parameters for the ModelGauge m5 EZ configuration */

struct max1726x_config_s
{
  uint32_t frequency;   /* I2C frequency */
  uint16_t rsense;      /* Sense resistor in mOhm (10 for the MAX17262) */
  uint16_t capacity;    /* Design capacity in mAh */
  uint16_t ichgterm;    /* Charge termination current in mA */
  uint16_t vempty;      /* Empty voltage in mV */
  bool     vchg_4v35;   /* Charge voltage above 4.275 V */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

struct i2c_master_s;
struct battery_gauge_dev_s;

/****************************************************************************
 * Name: max1726x_initialize
 *
 * Description:
 *   Initialize the MAX1726x fuel gauge lower half.  If the gauge was reset
 *   (POR set), the battery parameters are loaded with the EZ configuration.
 *
 * Input Parameters:
 *   i2c    - The I2C bus of the MAX1726x
 *   config - The I2C frequency and the battery parameters
 *
 * Returned Value:
 *   An instance to register with battery_gauge_register(), or NULL on
 *   failure.
 *
 ****************************************************************************/

FAR struct battery_gauge_dev_s *
max1726x_initialize(FAR struct i2c_master_s *i2c,
                    FAR const struct max1726x_config_s *config);

#ifdef __cplusplus
}
#endif
#endif /* __INCLUDE_NUTTX_POWER_MAX1726X_H */
