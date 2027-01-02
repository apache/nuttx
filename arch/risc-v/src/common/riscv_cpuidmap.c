/****************************************************************************
 * arch/risc-v/src/common/riscv_cpuidmap.c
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

#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "riscv_internal.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_phys_to_cpu
 *
 * Description:
 *   Convert a hart id to the logical CPU number.  The default subtracts
 *   ARCH_RV_HARTID_BASE; a chip may override it.
 *
 ****************************************************************************/

int weak_function up_phys_to_cpu(int hart)
{
  return hart - CONFIG_ARCH_RV_HARTID_BASE;
}

/****************************************************************************
 * Name: up_cpu_to_phys
 *
 * Description:
 *   Convert a logical CPU number to the hart id.  The default adds
 *   ARCH_RV_HARTID_BASE; a chip may override it.
 *
 ****************************************************************************/

int weak_function up_cpu_to_phys(int cpu)
{
  return cpu + CONFIG_ARCH_RV_HARTID_BASE;
}
