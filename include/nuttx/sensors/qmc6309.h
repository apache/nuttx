/****************************************************************************
 * include/nuttx/sensors/qmc6309.h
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

#ifndef __INCLUDE_NUTTX_SENSORS_QMC6309_H
#define __INCLUDE_NUTTX_SENSORS_QMC6309_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/i2c/i2c_master.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The only I2C address of the chip */

#define QMC6309_I2C_ADDR 0x7c

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: qmc6309_register_uorb
 *
 * Description:
 *   Register the QMC6309 as uORB magnetometer topic sensor_mag<devno>.
 *   The field is in Gauss.
 *
 *   The chip stops answering on the bus until its next power cycle after
 *   an address scan of the bus, such as the i2c dev command of nsh.
 *
 * Input Parameters:
 *   devno - The device number of the topic
 *   i2c   - An instance of the I2C interface to use to communicate with
 *           the chip
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int qmc6309_register_uorb(int devno, FAR struct i2c_master_s *i2c);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_SENSORS_QMC6309_H */
