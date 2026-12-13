/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_can.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_CAN_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_CAN_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/gd32h7_can.h"

#ifdef CONFIG_GD32H7_CAN

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_caninitialize
 *
 * Description:
 *   Initialize a CAN controller and register it as the SocketCAN network
 *   interface "can<intf>" (can0 for CAN0 and so on).  The interface stays
 *   down until it is brought up, for example with "ifup can0".
 *
 * Input Parameters:
 *   intf - The CAN controller: 0 (CAN0) to 2 (CAN2)
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_caninitialize(int intf);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* CONFIG_GD32H7_CAN */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_CAN_H */
