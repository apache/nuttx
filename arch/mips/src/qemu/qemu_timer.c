/****************************************************************************
 * arch/mips/src/qemu/qemu_timer.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/timers/arch_alarm.h>

#include <arch/irq.h>

#include "mips_cp0timer.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* QEMU clocks the Malta CPU from a 320 MHz reference (cpu-refclk in
 * hw/mips/malta.c), and CP0 Count advances once every CCRes cycles, which
 * is 2 for the default 24Kf CPU model (target/mips/cpu-defs.c.inc).
 */

#define QEMU_COUNT_FREQ  160000000

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_timer_initialize
 *
 * Description:
 *   Drive the system timer, periodic or tickless, from the CP0
 *   Count/Compare timer.
 *
 ****************************************************************************/

void up_timer_initialize(void)
{
  struct oneshot_lowerhalf_s *lower;

  lower = mips_cp0timer_initialize(QEMU_IRQ_TIMER, QEMU_COUNT_FREQ);
  DEBUGASSERT(lower != NULL);

  up_alarm_set_lowerhalf(lower);
}
