/****************************************************************************
 * arch/arm/src/n32h7/n32_spi.h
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

#ifndef __ARCH_ARM_SRC_N32H7_N32_SPI_H
#define __ARCH_ARM_SRC_N32H7_N32_SPI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <stdint.h>
#endif

#include <nuttx/spi/spi.h>

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Chip select and command/data methods of the buses.  The board provides
 * them; see the board.h of the board for the devices on each bus.
 *
 * Input Parameters:
 *   dev      - Device-specific state data
 *   devid    - Identifies the device to select, see SPIDEV_*
 *   selected - true: slave selected, false: slave de-selected
 *   cmd      - true: The following word is a command; false: data
 *
 * Returned Value:
 *   n32_spiNcmddata(): OK unless an error occurs.  Then a negated errno
 *   value is returned.
 *
 ****************************************************************************/

#ifdef CONFIG_N32H7_SPI1
void n32_spi1select(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool selected);
#ifdef CONFIG_SPI_CMDDATA
int n32_spi1cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                    bool cmd);
#endif
#endif

#ifdef CONFIG_N32H7_SPI2
void n32_spi2select(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool selected);
#ifdef CONFIG_SPI_CMDDATA
int n32_spi2cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                    bool cmd);
#endif
#endif

#ifdef CONFIG_N32H7_SPI3
void n32_spi3select(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool selected);
#ifdef CONFIG_SPI_CMDDATA
int n32_spi3cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                    bool cmd);
#endif
#endif

#ifdef CONFIG_N32H7_SPI4
void n32_spi4select(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool selected);
#ifdef CONFIG_SPI_CMDDATA
int n32_spi4cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                    bool cmd);
#endif
#endif

#ifdef CONFIG_N32H7_SPI5
void n32_spi5select(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool selected);
#ifdef CONFIG_SPI_CMDDATA
int n32_spi5cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                    bool cmd);
#endif
#endif

#ifdef CONFIG_N32H7_SPI6
void n32_spi6select(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool selected);
#ifdef CONFIG_SPI_CMDDATA
int n32_spi6cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                    bool cmd);
#endif
#endif

#ifdef CONFIG_N32H7_SPI7
void n32_spi7select(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool selected);
#ifdef CONFIG_SPI_CMDDATA
int n32_spi7cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                    bool cmd);
#endif
#endif

/****************************************************************************
 * Name: n32_spibus_initialize
 *
 * Description:
 *   Initialize one SPI bus.  The bus can be shared: every call returns a
 *   new instance that refers to the same hardware.
 *
 * Input Parameters:
 *   bus - SPI port number, 1 based.
 *
 * Returned Value:
 *   A reference to the SPI interface structure, NULL on failure.
 *
 ****************************************************************************/

FAR struct spi_dev_s *n32_spibus_initialize(int bus);

/****************************************************************************
 * Name: n32_spibus_uninitialize
 *
 * Description:
 *   Uninitialize an SPI bus instance.  The hardware is shut down when the
 *   last instance is released.
 *
 * Input Parameters:
 *   dev - An instance previously returned by n32_spibus_initialize().
 *
 * Returned Value:
 *   OK on success, a negated errno value on failure.
 *
 ****************************************************************************/

int n32_spibus_uninitialize(FAR struct spi_dev_s *dev);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_N32H7_N32_SPI_H */
