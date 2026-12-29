/****************************************************************************
 * include/nuttx/sensors/sc7u22.h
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

#ifndef __INCLUDE_NUTTX_SENSORS_SC7U22_H
#define __INCLUDE_NUTTX_SENSORS_SC7U22_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/spi/spi.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Connects the handler to the data ready line of the chip and returns zero
 * or a negated errno value.
 */

typedef int (*sc7u22_attach_t)(xcpt_t handler, FAR void *arg);

/* Board support for the data ready line (INT1) of the chip. */

struct sc7u22_config_s
{
  sc7u22_attach_t attach;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: sc7u22_register
 *
 * Description:
 *   Register the SC7U22 as uORB accelerometer and gyroscope topics.  The
 *   chip stops converting when a ready sample is not read in time, so the
 *   driver takes every sample from its data ready interrupt, and the board
 *   has to provide config->attach().
 *
 * Input Parameters:
 *   spi     - An instance of the SPI interface to use to communicate with
 *             the SC7U22.  The driver selects the device with ID 0.
 *   devno   - The device number of the topics, i.e. sensor_accel<n> and
 *             sensor_gyro<n>
 *   config  - Board support for the data ready line.  Must not be NULL.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int sc7u22_register(FAR struct spi_dev_s *spi, uint8_t devno,
                    FAR const struct sc7u22_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_SENSORS_SC7U22_H */
