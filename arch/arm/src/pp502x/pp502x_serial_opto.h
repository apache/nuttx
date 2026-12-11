/****************************************************************************
 * arch/arm/src/pp502x/pp502x_serial_opto.h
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

#ifndef __ARCH_ARM_SRC_PP502X_PP502X_SERIAL_OPTO_H
#define __ARCH_ARM_SRC_PP502X_PP502X_SERIAL_OPTO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/input/ipod_clickwheel.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: pp502x_serial_opto_initialize
 *
 * Description:
 *   Initialize the serial opto port as the receiver of a click wheel
 *   module.  The port stays off until the upper half starts it.
 *
 * Returned Value:
 *   The lower half for ipod_clickwheel_register(), or NULL on failure.
 *
 ****************************************************************************/

struct ipod_clickwheel_lowerhalf_s *pp502x_serial_opto_initialize(void);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_PP502X_PP502X_SERIAL_OPTO_H */
