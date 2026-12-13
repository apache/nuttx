/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_mpuinit.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_MPUINIT_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_MPUINIT_H

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_mpuinitialize
 *
 * Description:
 *   Configure the MPU regions and enable the MPU.  It must run before the
 *   D-cache is enabled.
 *
 ****************************************************************************/

#ifdef CONFIG_ARM_MPU
void gd32h7_mpuinitialize(void);
#else
#  define gd32h7_mpuinitialize()
#endif

#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_MPUINIT_H */
