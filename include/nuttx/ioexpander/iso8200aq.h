/****************************************************************************
 * include/nuttx/ioexpander/iso8200aq.h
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

#ifndef __INCLUDE_NUTTX_IOEXPANDER_ISO8200AQ_H
#define __INCLUDE_NUTTX_IOEXPANDER_ISO8200AQ_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Board configuration of an ISO8200AQ.  Pins 0-7 are the outputs
 * OUT1-OUT8.  The memory must persist while the driver is used.
 */

struct iso8200aq_config_s
{
  uint8_t id;          /* SPIDEV_EXPANDER() index for the chip select */
  uint32_t frequency;  /* SPI frequency, up to 20 MHz */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

struct spi_dev_s;

/****************************************************************************
 * Name: iso8200aq_initialize
 *
 * Description:
 *   Create an ISO8200AQ I/O expander on a SPI bus and switch all outputs
 *   off.  The board must drive OUT_EN high first, the chip ignores SPI
 *   frames while OUT_EN is low.  Reading a pin returns the level the
 *   output drives: off while the chip reports a thermal fault for it.
 *
 * Input Parameters:
 *   spi    - The SPI bus
 *   config - Board configuration, must persist while the driver is used
 *
 * Returned Value:
 *   The I/O expander on success, NULL on failure.
 *
 ****************************************************************************/

FAR struct ioexpander_dev_s *
iso8200aq_initialize(FAR struct spi_dev_s *spi,
                     FAR struct iso8200aq_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_IOEXPANDER_ISO8200AQ_H */
