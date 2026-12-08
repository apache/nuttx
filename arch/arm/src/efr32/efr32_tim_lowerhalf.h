/****************************************************************************
 * arch/arm/src/efr32/efr32_tim_lowerhalf.h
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

#ifndef __ARCH_ARM_SRC_EFR32_EFR32_TIM_LOWERHALF_H
#define __ARCH_ARM_SRC_EFR32_EFR32_TIM_LOWERHALF_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: efr32_timer_initialize
 *
 * Description:
 *   Register one TIMER as a timer device (for example /dev/timer0).  The
 *   TIMER must be enabled with CONFIG_EFR32_TIMERn_TIMER.  It counts
 *   microseconds, up to 65536 us on TIMER2-4 (16-bit) and UINT32_MAX us on
 *   TIMER0/1 (32-bit), and stays stopped until the application starts it.
 *
 * Input Parameters:
 *   devpath - The full path of the timer device
 *   timer   - The TIMER instance, 0-4
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int efr32_timer_initialize(FAR const char *devpath, int timer);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_EFR32_EFR32_TIM_LOWERHALF_H */
