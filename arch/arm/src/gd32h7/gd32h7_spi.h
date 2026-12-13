/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_spi.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_SPI_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_SPI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/spi/spi.h>

#include "chip.h"
#include "hardware/gd32h7_spi.h"

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_spibus_initialize
 *
 * Description:
 *   Initialize the selected SPI bus in master mode, mode 0, 8 bits and
 *   about 400 kHz, and return its instance of struct spi_dev_s.  The chip
 *   select lines are GPIOs driven by the board.
 *
 * Input Parameters:
 *   bus - The SPI bus number: 0 (SPI0) to 5 (SPI5)
 *
 * Returned Value:
 *   Valid SPI device structure reference on success; NULL on failure
 *
 ****************************************************************************/

struct spi_dev_s *gd32_spibus_initialize(int bus);

/****************************************************************************
 * Name: gd32_spiNselect, gd32_spiNstatus and gd32_spiNcmddata
 *
 * Description:
 *   These functions are provided by the board logic.  The select function
 *   drives the chip select of the device, the status function reports
 *   SPI_STATUS_PRESENT and SPI_STATUS_WRPROTECTED, and the cmddata function
 *   (CONFIG_SPI_CMDDATA) drives a command/data line.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_SPI0
void gd32_spi0select(struct spi_dev_s *dev, uint32_t devid, bool selected);
uint8_t gd32_spi0status(struct spi_dev_s *dev, uint32_t devid);
int gd32_spi0cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd);
#endif

#ifdef CONFIG_GD32H7_SPI1
void gd32_spi1select(struct spi_dev_s *dev, uint32_t devid, bool selected);
uint8_t gd32_spi1status(struct spi_dev_s *dev, uint32_t devid);
int gd32_spi1cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd);
#endif

#ifdef CONFIG_GD32H7_SPI2
void gd32_spi2select(struct spi_dev_s *dev, uint32_t devid, bool selected);
uint8_t gd32_spi2status(struct spi_dev_s *dev, uint32_t devid);
int gd32_spi2cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd);
#endif

#ifdef CONFIG_GD32H7_SPI3
void gd32_spi3select(struct spi_dev_s *dev, uint32_t devid, bool selected);
uint8_t gd32_spi3status(struct spi_dev_s *dev, uint32_t devid);
int gd32_spi3cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd);
#endif

#ifdef CONFIG_GD32H7_SPI4
void gd32_spi4select(struct spi_dev_s *dev, uint32_t devid, bool selected);
uint8_t gd32_spi4status(struct spi_dev_s *dev, uint32_t devid);
int gd32_spi4cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd);
#endif

#ifdef CONFIG_GD32H7_SPI5
void gd32_spi5select(struct spi_dev_s *dev, uint32_t devid, bool selected);
uint8_t gd32_spi5status(struct spi_dev_s *dev, uint32_t devid);
int gd32_spi5cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_SPI_H */
