/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_i2s.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_I2S_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_I2S_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/audio/i2s.h>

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
 * Name: gd32_i2sbus_initialize
 *
 * Description:
 *   Initialize an I2S, the I2S mode of SPI0, SPI1, SPI2 or SPI5, as a
 *   master transmitter.  The pins come from GPIO_I2Sn_CK, GPIO_I2Sn_WS and
 *   GPIO_I2Sn_SD in board.h.
 *
 * Input Parameters:
 *   port - 0, 1, 2 or 5
 *
 * Returned Value:
 *   The I2S device on success; NULL if the port is not enabled or no DMA
 *   channel is free.
 *
 ****************************************************************************/

struct i2s_dev_s *gd32_i2sbus_initialize(int port);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_I2S_H */
