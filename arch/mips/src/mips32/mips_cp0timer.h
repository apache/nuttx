/****************************************************************************
 * arch/mips/src/mips32/mips_cp0timer.h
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

#ifndef __ARCH_MIPS_SRC_MIPS32_MIPS_CP0TIMER_H
#define __ARCH_MIPS_SRC_MIPS32_MIPS_CP0TIMER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>

#include <nuttx/timers/oneshot.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: mips_cp0timer_initialize
 *
 * Description:
 *   Initialize the CP0 Count/Compare timer as a oneshot lower half, to be
 *   handed to up_alarm_set_lowerhalf().
 *
 * Input Parameters:
 *   irq  - The NuttX IRQ number of the CP0 timer interrupt.
 *   freq - The rate of the CP0 Count register in Hz.
 *
 * Returned Value:
 *   The oneshot lower half of the CP0 timer.
 *
 ****************************************************************************/

struct oneshot_lowerhalf_s *mips_cp0timer_initialize(int irq, uint32_t freq);

#endif /* __ARCH_MIPS_SRC_MIPS32_MIPS_CP0TIMER_H */
