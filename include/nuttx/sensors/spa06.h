/****************************************************************************
 * include/nuttx/sensors/spa06.h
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

#ifndef __INCLUDE_NUTTX_SENSORS_SPA06_H
#define __INCLUDE_NUTTX_SENSORS_SPA06_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/i2c/i2c_master.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* I2C address of the chip with SDO high */

#define SPA06_I2C_ADDR 0x77

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Connects the handler to the interrupt line of the chip and returns zero
 * or a negated errno value.
 */

typedef int (*spa06_attach_t)(xcpt_t handler, FAR void *arg);

/* Board support for the interrupt line of the chip, which is its SDO pin:
 * the pin is pulled high for the address above, and the interrupt is
 * active low there.
 */

struct spa06_config_s
{
  spa06_attach_t attach;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: spa06_register
 *
 * Description:
 *   Register the SPA06-003 as uORB barometer topic sensor_baro<devno>.
 *   Pressure is in hPa, temperature is the one of the internal sensor of
 *   the chip.  Every measurement is taken from the interrupt of the chip,
 *   so the board has to provide config->attach().
 *
 * Input Parameters:
 *   i2c    - An instance of the I2C interface to use to communicate with
 *            the chip
 *   devno  - The device number of the topic
 *   config - Board support for the interrupt line.  Must not be NULL.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int spa06_register(FAR struct i2c_master_s *i2c, uint8_t devno,
                   FAR const struct spa06_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_SENSORS_SPA06_H */
