/****************************************************************************
 * include/nuttx/sensors/mmc5983ma.h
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

#ifndef __INCLUDE_NUTTX_SENSORS_MMC5983MA_H
#define __INCLUDE_NUTTX_SENSORS_MMC5983MA_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/irq.h>
#include <nuttx/spi/spi.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Attach the interrupt handler to the rising edge of the GPIO wired to the
 * INT pin.  The pin is active high, and high impedance until the driver
 * starts sampling: the board must pull it down.
 */

typedef CODE int (*mmc5983ma_attach_t)(xcpt_t handler, FAR void *arg);

/* Platform data.  Pass NULL to mmc5983ma_register() to poll the sensor. */

struct mmc5983ma_config_s
{
  mmc5983ma_attach_t attach;      /* Attach INT handler, NULL to poll */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: mmc5983ma_register
 *
 * Description:
 *   Register the MEMSIC MMC5983MA magnetometer as the uORB topic
 *   sensor_mag<devno>.  The chip select used is
 *   SPIDEV_MAGNETOMETER(devno).
 *
 * Input Parameters:
 *   devno  - Instance number of the uORB topic and of the chip select.
 *   spi    - An instance of the SPI interface to use to communicate with
 *            the MMC5983MA.
 *   config - Platform data, copied by the driver.  NULL selects polling,
 *            which is limited to one sample every two system ticks.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int mmc5983ma_register(int devno, FAR struct spi_dev_s *spi,
                       FAR const struct mmc5983ma_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_SENSORS_MMC5983MA_H */
