/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_trigsel.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_TRIGSEL_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_TRIGSEL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include "chip.h"
#include "hardware/gd32h7_trigsel.h"

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_trigsel_connect
 *
 * Description:
 *   Route a trigger source to a trigger target.
 *
 * Input Parameters:
 *   target - The target, one of TRIGSEL_OUTPUT_*
 *   source - The source, one of TRIGSEL_INPUT_*
 *
 * Returned Value:
 *   OK on success; -EPERM if the register of the target is locked.
 *
 ****************************************************************************/

int gd32_trigsel_connect(uint8_t target, uint8_t source);

/****************************************************************************
 * Name: gd32_trgtimer_setup
 *
 * Description:
 *   Reset a basic timer (TIMER5 or TIMER6) and program it to pulse its
 *   TRGO0 output on every update event, freq times per second.  The timer
 *   is left stopped.
 *
 * Input Parameters:
 *   timer - 5 or 6
 *   freq  - Update events per second
 *
 * Returned Value:
 *   OK on success; -EINVAL if the timer or the frequency is not supported.
 *
 ****************************************************************************/

int gd32_trgtimer_setup(int timer, uint32_t freq);

/****************************************************************************
 * Name: gd32_trgtimer_start / gd32_trgtimer_stop
 *
 * Description:
 *   Start or stop the counter of a basic timer set up by
 *   gd32_trgtimer_setup().
 *
 ****************************************************************************/

void gd32_trgtimer_start(int timer);
void gd32_trgtimer_stop(int timer);

/****************************************************************************
 * Name: gd32_trgtimer_base / gd32_trgtimer_irq
 *
 * Description:
 *   The register base address and the update interrupt number of a basic
 *   timer, for the drivers that use its update interrupt.
 *
 ****************************************************************************/

uint32_t gd32_trgtimer_base(int timer);
int gd32_trgtimer_irq(int timer);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_TRIGSEL_H */
