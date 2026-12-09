/****************************************************************************
 * arch/arm/src/efr32/efr32_spi.h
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

#ifndef __ARCH_ARM_SRC_EFR32_EFR32_SPI_H
#define __ARCH_ARM_SRC_EFR32_EFR32_SPI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/spi/spi.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: efr32_spibus_initialize
 *
 * Description:
 *   Initialize one EUSART as an SPI master and return its spi_dev_s
 *   interface.  The EUSART must be enabled in SPI mode with
 *   CONFIG_EFR32_EUSARTn_ISSPI, and the board must define its pins as
 *   GPIO_EUSARTn_SCLK, GPIO_EUSARTn_TX (MOSI) and GPIO_EUSARTn_RX (MISO)
 *   in board.h.  Repeated calls return the same interface.
 *
 * Input Parameters:
 *   port - The EUSART instance (only 1 is supported)
 *
 * Returned Value:
 *   The SPI interface on success; NULL if the instance is not enabled as
 *   SPI.
 *
 ****************************************************************************/

FAR struct spi_dev_s *efr32_spibus_initialize(int port);

/****************************************************************************
 * Name: efr32_spi[n]_select, efr32_spi[n]_status and efr32_spi[n]_cmddata
 *
 * Description:
 *   Provided by the board: the select, status and cmddata methods of
 *   struct spi_ops_s for EUSARTn.  The EUSART does not drive a chip
 *   select; the board drives one GPIO per device in efr32_spi[n]_select().
 *   efr32_spi[n]_cmddata() is needed only with CONFIG_SPI_CMDDATA.
 *
 ****************************************************************************/

#ifdef CONFIG_EFR32_EUSART1_ISSPI
void efr32_spi1_select(FAR struct spi_dev_s *dev, uint32_t devid,
                       bool selected);
uint8_t efr32_spi1_status(FAR struct spi_dev_s *dev, uint32_t devid);
#ifdef CONFIG_SPI_CMDDATA
int efr32_spi1_cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                       bool cmd);
#endif
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_EFR32_EFR32_SPI_H */
