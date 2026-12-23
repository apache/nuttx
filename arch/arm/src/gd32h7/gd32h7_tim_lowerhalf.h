/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_tim_lowerhalf.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_TIM_LOWERHALF_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_TIM_LOWERHALF_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_timer_initialize
 *
 * Description:
 *   Register a basic timer (TIMER5, TIMER6, TIMER50 or TIMER51) as a timer
 *   device.  The timer counts microseconds: timeouts go up to 2^32 - 1 us.
 *   The timer must be set to "Timer (/dev/timer)" in the Timer
 *   Configuration menu.
 *
 * Input Parameters:
 *   devpath - The device path, for example "/dev/timer0"
 *   timer   - The timer number: 5, 6, 50 or 51
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_TIM_LOWERHALF
int gd32_timer_initialize(const char *devpath, int timer);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_TIM_LOWERHALF_H */
