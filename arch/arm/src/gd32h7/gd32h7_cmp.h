/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_cmp.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_CMP_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_CMP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/analog/comp.h>

#include "hardware/gd32h7_cmp.h"

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_CMP

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_cmp_initialize
 *
 * Description:
 *   Return the comparator device of CMP0 or CMP1, to be registered with
 *   comp_register(), for example as "/dev/comp0".  The inputs, the
 *   hysteresis, the polarity, the speed, the blanking, the digital filter
 *   and the edges that wake up poll() come from the Kconfig options of the
 *   comparator.  The comparator is configured and enabled by the first
 *   open() of the device.
 *
 * Input Parameters:
 *   cmp - The comparator: 0 or 1
 *
 * Returned Value:
 *   The comparator device on success; NULL if the comparator is not
 *   enabled in the configuration.
 *
 ****************************************************************************/

FAR struct comp_dev_s *gd32_cmp_initialize(int cmp);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_GD32H7_CMP */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_CMP_H */
