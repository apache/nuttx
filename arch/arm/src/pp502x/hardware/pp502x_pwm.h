/****************************************************************************
 * arch/arm/src/pp502x/hardware/pp502x_pwm.h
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

#ifndef __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_PWM_H
#define __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_PWM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/pp502x_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register Offsets *********************************************************/

#define PP502X_PWM0_CTRL_OFFSET     0x0000  /* PWM channel 0 control */

/* Register Addresses *******************************************************/

#define PP502X_PWM0_CTRL    (PP502X_PWM_BASE + PP502X_PWM0_CTRL_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* PWM0_CTRL.  Writing 0 stops the output.  The output frequency is the
 * crystal frequency / PP502X_PWM_STEPS / (PERIOD + 1), and DUTY is the duty
 * in steps of 1 / PP502X_PWM_STEPS.
 */

#define PP502X_PWM_CTRL_ENABLE          (1 << 31)  /* Start the output */
#define PP502X_PWM_CTRL_DUTY_SHIFT      16         /* Duty */
#define PP502X_PWM_CTRL_DUTY_MASK       (0xff << PP502X_PWM_CTRL_DUTY_SHIFT)
#define PP502X_PWM_CTRL_PERIOD_MASK     0xffff     /* Period */

#define PP502X_PWM_STEPS                256

#endif /* __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_PWM_H */
