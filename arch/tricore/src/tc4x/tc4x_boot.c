/****************************************************************************
 * arch/tricore/src/tc4x/tc4x_boot.c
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

#include "tricore_internal.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tricore_chip_early_init
 ****************************************************************************/

void tricore_chip_early_init(void)
{
  tricore_wdt_disable();
  tricore_ram_init();
}

/****************************************************************************
 * Name: tricore_chip_late_init
 ****************************************************************************/

void tricore_chip_late_init(void)
{
}

/****************************************************************************
 * Name: tricore_boot
 *
 * Description:
 *   Chip-level boot initialization on the primary core.  Called from
 *   tricore_boot_primary after the C environment is set up.
 *
 ****************************************************************************/

void tricore_boot(void)
{
  tricore_clockconfig();
}

/****************************************************************************
 * Name: tricore_cpu_boot
 *
 * Description:
 *   Per-core boot initialization on secondary cores.  Called from
 *   tricore_boot_secondary after the C environment is set up.
 *
 ****************************************************************************/

void tricore_cpu_boot(int cpu)
{
  /* Nothing needed on TC4x */
}
