/****************************************************************************
 * arch/arm/src/efr32/efr32_pwm.h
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

#ifndef __ARCH_ARM_SRC_EFR32_EFR32_PWM_H
#define __ARCH_ARM_SRC_EFR32_EFR32_PWM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/timers/pwm.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: efr32_pwminitialize
 *
 * Description:
 *   Return the PWM lower half of one TIMER, to be registered with
 *   pwm_register().  The TIMER must be enabled with CONFIG_EFR32_TIMERn_PWM
 *   and the board must define the pin of each channel it uses as
 *   GPIO_TIMERn_CCc in board.h.  PWM channels 1-3 are the compare/capture
 *   channels CC0-CC2.
 *
 * Input Parameters:
 *   timer - The TIMER instance, 0-4
 *
 * Returned Value:
 *   The lower half on success; NULL if the TIMER is not enabled for PWM
 *   or the board defines no output pin for it.
 *
 ****************************************************************************/

FAR struct pwm_lowerhalf_s *efr32_pwminitialize(int timer);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_EFR32_EFR32_PWM_H */
