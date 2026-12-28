/****************************************************************************
 * boards/arm/gd32w51x/gd32w515p-eval/src/gd32w515p-eval.h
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

#ifndef __BOARDS_ARM_GD32W51X_GD32W515P_EVAL_SRC_GD32W515P_EVAL_H
#define __BOARDS_ARM_GD32W51X_GD32W515P_EVAL_SRC_GD32W515P_EVAL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************
 * Name: gd32_bringup
 *
 * Description:
 *   Bring up board features.
 *
 ****************************************************************************/

int gd32_bringup(void);

/****************************************************************************
 * Name: gd32_spidev_initialize
 *
 * Description:
 *   Configure the chip select and control GPIO pins of the SPI devices.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32W51X_SPI
void gd32_spidev_initialize(void);
#endif

/****************************************************************************
 * Name: gd32_usbhost_initialize
 *
 * Description:
 *   Start the USB host support (CONFIG_USBHOST).
 *
 ****************************************************************************/

#if defined(CONFIG_GD32W51X_USBFS) && defined(CONFIG_USBHOST)
int gd32_usbhost_initialize(void);
#endif

/****************************************************************************
 * Name: gd32_sdio_initialize
 *
 * Description:
 *   Bind the SDIO controller to the MMC/SD block driver (/dev/mmcsd0).
 *
 ****************************************************************************/

#if defined(CONFIG_GD32W51X_SDIO) && defined(CONFIG_MMCSD)
int gd32_sdio_initialize(void);
#endif

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_ARM_GD32W51X_GD32W515P_EVAL_SRC_GD32W515P_EVAL_H */
