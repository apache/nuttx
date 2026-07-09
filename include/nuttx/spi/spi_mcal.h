/****************************************************************************
 * nuttx/include/nuttx/spi/spi_mcal.h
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

#ifndef __INCLUDE_NUTTX_SPI_SPI_MCAL_H
#define __INCLUDE_NUTTX_SPI_SPI_MCAL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <stddef.h>
#include <stdint.h>

#include <nuttx/spi/spi.h>

#include "Spi.h"

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* The EB channel fixes the frame width and transfer parameters.  The
 * setfrequency(), setmode(), setdelay(), and setbits() requests are not
 * applied by this adapter.  exchange() counts data elements.  The EB
 * channel configuration defines the data width and buffer interpretation.
 *
 * CS is controlled by MCAL.  In interrupt context exchange() uses a
 * non-blocking bus lock and may return -EBUSY.  The send operation
 * returns errors as uint32_t because the NuttX SPI send interface has
 * no separate error result.
 */

/* Per-device NuttX-to-MCAL binding. */

struct mcal_spi_device_s
{
  uint32_t devid;               /* Device index on the bus */
  Spi_SequenceType sync_seq_id; /* MCAL synchronous sequence ID */
  Spi_ChannelType sync_ch_id;   /* MCAL channel for sync transfer */
};

/* Per-bus configuration provided by the board layer. */

struct mcal_spi_config_s
{
  uint8_t hwunit;           /* MCAL HWUnit; also /dev/spi<hwunit> */
  size_t num_devices;       /* devices[] length */
  FAR const struct mcal_spi_device_s *devices;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C" {
#endif

/****************************************************************************
 * Name: mcal_spi_initialize
 *
 * Description:
 *   Initialize the AUTOSAR MCAL Spi module for the CURRENT core, then
 *   register every /dev/spi<hwunit> described in 'devinfos[]'.
 *
 *   config    - MCAL configuration for the current core.
 *   devinfos  - Array of bus descriptors for the current core.
 *   ndevinfos - Number of entries in 'devinfos[]'.
 *
 * Returned Value:
 *   OK on success; a negated errno on failure.
 *
 ****************************************************************************/

int mcal_spi_initialize(FAR const Spi_ConfigType *config,
                        FAR const struct mcal_spi_config_s *devinfos,
                        size_t ndevinfos);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_SPI_SPI_MCAL_H */
