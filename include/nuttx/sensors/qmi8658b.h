/****************************************************************************
 * include/nuttx/sensors/qmi8658b.h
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

#ifndef __INCLUDE_NUTTX_SENSORS_QMI8658B_H
#define __INCLUDE_NUTTX_SENSORS_QMI8658B_H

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

typedef int (*qmi8658b_attach_t)(xcpt_t handler, FAR void *arg);

/* Board support for the data ready line (INT2) of the chip. */

struct qmi8658b_config_s
{
  qmi8658b_attach_t attach;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: qmi8658b_register
 *
 * Description:
 *   Register the QMI8658B as uORB accelerometer and gyroscope topics.
 *   Acceleration is in m/s^2, the angular rate in rad/s.
 *
 *   The chip is run in its SyncSample mode, which locks every sample in
 *   the registers of the chip until the driver has read it: a sample is
 *   never torn, one that comes before the previous one was read is
 *   dropped.  The data ready line (INT2) of the chip interrupts for
 *   every sample, at a rising edge; the board has to provide
 *   config->attach() for it.
 *
 *   Both topics share the output data rate of the chip, the fastest rate
 *   any of them asks for, and the upper half leaves out the samples a
 *   topic does not need.  A new rate, or a topic joining a running chip,
 *   starts the sensors of the chip again: the first samples after that are
 *   not measurements and are left out, for 150 ms with the gyroscope on
 *   the chip, 3 ms without it, and three samples more.  A topic that
 *   closes leaves the chip as it is, so the other one runs on without a
 *   gap; the sensors of the chip are switched off once both are closed.
 *
 * Input Parameters:
 *   spi     - An instance of the SPI interface to use to communicate with
 *             the QMI8658B.  The driver selects the device with ID 0.
 *   devno   - The device number of the topics, i.e. sensor_accel<n> and
 *             sensor_gyro<n>
 *   config  - Board support for the data ready line.  Must not be NULL.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int qmi8658b_register(FAR struct spi_dev_s *spi, uint8_t devno,
                      FAR const struct qmi8658b_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_SENSORS_QMI8658B_H */
