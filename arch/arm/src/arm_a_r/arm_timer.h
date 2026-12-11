/****************************************************************************
 * arch/arm/src/arm_a_r/arm_timer.h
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

#ifndef __ARCH_ARM_SRC_ARM_A_R_ARM_TIMER_H
#define __ARCH_ARM_SRC_ARM_A_R_ARM_TIMER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/timers/oneshot.h>

#include <arch/arm_a_r/cp15.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define arm_timer_get_freq() CP15_GET(CNTFRQ)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: arm_timer_initialize
 *
 * Description:
 *   This function initialize generic timer hardware module
 *   and return an instance of a "lower half" timer interface.
 *
 * Input parameters:
 *   freq - The clock frequency in Hz. If freq is zero, get the value
 *     from CNTFRQ register.
 *
 * Returned Value:
 *   On success, a non-NULL oneshot_lowerhalf_s is returned to the caller.
 *   In the event of any failure, a NULL value is returned.
 *
 ****************************************************************************/

#ifdef CONFIG_ARM_HAVE_PTM
struct oneshot_lowerhalf_s *arm_timer_initialize(unsigned int freq);
uint32_t arm_timer_get_relative(void);
bool arm_timer_irq_masked(void);
void arm_timer_phy_set_irq_mask(bool mask);
#else
#  define arm_timer_initialize(freq) NULL
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ARCH_ARM_SRC_ARM_A_R_ARM_TIMER_H */
