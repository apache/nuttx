/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_edout.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_EDOUT_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_EDOUT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_EDOUT

/****************************************************************************
 * Name: gd32_edout_register
 *
 * Description:
 *   Register the encoder divided output as a character device at path,
 *   for example "/dev/edout".  The ioctl commands and their argument
 *   structures are in arch/chip/edout.h.  The board defines the pins
 *   GPIO_EDOUT_A, GPIO_EDOUT_B and optionally GPIO_EDOUT_Z in board.h.
 *
 * Input Parameters:
 *   path - The path of the device
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_edout_register(FAR const char *path);

#endif /* CONFIG_GD32H7_EDOUT */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_EDOUT_H */
