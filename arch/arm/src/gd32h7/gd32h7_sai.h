/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_sai.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_SAI_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_SAI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/audio/i2s.h>

#include "chip.h"
#include "hardware/gd32h7_sai.h"

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_saibus_initialize
 *
 * Description:
 *   Initialize one audio block of SAI0, SAI1, SAI2 or SAI3 (SAI3 on the
 *   GD32H77x/78x only) as a master transmitter of I2S or MSB-justified
 *   frames.  The block comes from BOARD_SAIn_BLOCK (default 0) and the
 *   pins from GPIO_SAIn_SCK, GPIO_SAIn_FS, GPIO_SAIn_SD and, if defined,
 *   GPIO_SAIn_MCLK in board.h.
 *
 * Input Parameters:
 *   port - 0, 1, 2 or 3
 *
 * Returned Value:
 *   The I2S device on success; NULL if the SAI is not enabled or no DMA
 *   channel is free.
 *
 ****************************************************************************/

struct i2s_dev_s *gd32_saibus_initialize(int port);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_SAI_H */
