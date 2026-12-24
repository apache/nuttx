/****************************************************************************
 * arch/arm/src/qemu/qemu_cpuboot.c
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

#include "arm_internal.h"
#include "gic.h"
#include "smp.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm_cpu_boot
 *
 * Description:
 *   Chip-specific secondary CPU initialization for QEMU.
 *
 ****************************************************************************/

#ifndef CONFIG_UP
void arm_cpu_boot(int cpu)
{
  /* Initialize the Generic Interrupt Controller (GIC) for CPUn (n != 0) */

  up_irqinitialize();

#if defined(CONFIG_SMP) && defined(CONFIG_ARM_HAVE_PTM)
  arm_timer_secondary_init(0);
#endif
}
#endif /* !CONFIG_UP */
