/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_rspdif.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_RSPDIF_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_RSPDIF_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/audio/i2s.h>

#include "chip.h"
#include "hardware/gd32h7_rspdif.h"

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_rspdif_initialize
 *
 * Description:
 *   Initialize the RSPDIF as a receive-only I2S device that decodes the
 *   S/PDIF stream on the input selected by CONFIG_GD32H7_RSPDIF_INPUT.  The
 *   pin comes from GPIO_RSPDIF_IN in board.h.  The result is meant for
 *   audio_i2s_initialize(), with playback false.
 *
 * Returned Value:
 *   The I2S device on success; NULL if no DMA channel is free or the
 *   buffers are not reachable by the DMA.
 *
 ****************************************************************************/

struct i2s_dev_s *gd32_rspdif_initialize(void);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_RSPDIF_H */
