/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_qencoder.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_QENCODER_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_QENCODER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_GD32H7_QENCODER

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_qeinitialize
 *
 * Description:
 *   Initialize a quadrature encoder on a timer and register it.
 *
 * Input Parameters:
 *   devpath - The full path to the driver to register, e.g. "/dev/qe0"
 *   timer   - The timer number: 0..4, 7, 22, 23, 30 or 31
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_qeinitialize(FAR const char *devpath, int timer);

#endif /* CONFIG_GD32H7_QENCODER */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_QENCODER_H */
