/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_pwm.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_PWM_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_PWM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/timers/pwm.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board provides, in board.h:
 *
 *   BOARD_TIMERn_FREQUENCY  The kernel clock CK_TIMER of each timer used
 *                           for PWM, in Hz.
 *   GPIO_TIMERn_CHmOUT      The pin of each channel enabled with
 *                           CONFIG_GD32H7_TIMERn_CHm (n = 0, 1, 2, 3, 4, 7
 *                           and m = 0..3), chosen among the
 *                           GPIO_TIMERn_CHm_Pxy definitions of the pinmap.
 *   GPIO_TIMERn_MCHmOUT     The pin of each complementary output enabled
 *                           with CONFIG_GD32H7_TIMERn_MCHm (TIMER0, TIMER7:
 *                           m = 0..3; TIMER14..16, TIMER40..44: m = 0).
 *   GPIO_TIMERn_BRKIN0      The break input pin, with
 *                           CONFIG_GD32H7_TIMERn_BREAK.
 *
 * Hardware channel CHm is PWM channel m + 1 of the upper half driver.  An
 * enabled MCHm output is the complement of CHm, with the dead time of the
 * timer (CONFIG_GD32H7_TIMERn_DEADTIME); it follows CHm and has no PWM
 * channel of its own.
 */

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_pwminitialize
 *
 * Description:
 *   Initialize one timer for use with the upper level PWM driver.
 *
 * Input Parameters:
 *   timer - The timer number: 0..4, 7, 14..16, 22, 23, 30, 31 or
 *           40..44
 *
 * Returned Value:
 *   On success, a pointer to the lower half PWM driver is returned.  NULL
 *   is returned on any failure.
 *
 ****************************************************************************/

struct pwm_lowerhalf_s *gd32_pwminitialize(int timer);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_PWM_H */
