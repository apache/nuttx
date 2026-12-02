/****************************************************************************
 * include/nuttx/sensors/max31865.h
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

#ifndef __INCLUDE_NUTTX_SENSORS_MAX31865_H
#define __INCLUDE_NUTTX_SENSORS_MAX31865_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/irq.h>

#include <stdbool.h>
#include <stdint.h>

#if defined(CONFIG_SENSORS_MAX31865)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Public Types
 ****************************************************************************/

#define MAX31865_SPI_MAXFREQ 4000000

struct spi_dev_s;

/* RTD configuration */

struct max31865_config_s
{
  uint8_t  wires;       /* RTD wires: 2, 3 or 4 */
  bool     filter50hz;  /* 50 Hz mains filter, else 60 Hz */
  uint16_t rref;        /* Reference resistor, ohm */
  uint16_t r0;          /* RTD resistance at 0 C, ohm (100 = PT100) */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: max31865_register
 *
 * Description:
 *   This function will register the max31865 driver as /dev/tempN
 *   where N is the minor device number.
 *
 * Input Parameters:
 *   devpath - The full path to the driver to register.  E.g., "/dev/temp0"
 *   spi     - An instance of the SPI interface to use to communicate with
 *             MAX31865
 *   devid   - Minor device number.  E.g., 0, 1, 2, etc.
 *
 * Returned Value:
 *   Zero is returned on success.  Otherwise, a negated errno value is
 *   returned to indicate the nature of the failure.
 *
 ****************************************************************************/

int max31865_register(FAR const char *devpath,
                      FAR struct spi_dev_s *spi,
                      uint16_t devid);

/****************************************************************************
 * Name: max31865_register_uorb
 *
 * Description:
 *   Register the RTD as the uORB topic /dev/uorb/sensor_temp<devno>.
 *
 * Input Parameters:
 *   devno  - The topic number and the SPIDEV_TEMPERATURE() chip select
 *   spi    - The SPI bus
 *   config - The RTD configuration
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int max31865_register_uorb(int devno, FAR struct spi_dev_s *spi,
                           FAR const struct max31865_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_SENSORS_MAX31865 */
#endif /* __INCLUDE_NUTTX_SENSORS_MAX31865_H */
