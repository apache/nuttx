/****************************************************************************
 * arch/risc-v/src/qemu-rv/qemu_rv_systemreset.c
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

#include "riscv_internal.h"
#include "riscv_sbi.h"
#include "hardware/qemu_rv_memorymap.h"
#include "qemu_rv_memorymap.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_systemreset
 *
 * Description:
 *   Reboot the QEMU virt machine through the SiFive test finisher device,
 *   or through SBI when the kernel runs in S-mode on top of an external
 *   SBI implementation.
 *
 ****************************************************************************/

void up_systemreset(void)
{
#if defined(CONFIG_BUILD_KERNEL) && !defined(CONFIG_NUTTSBI)
  riscv_sbi_system_reset(SBI_SRST_TYPE_REBOOT_COLD, SBI_SRST_REASON_NONE);
#else
  putreg32(QEMU_RV_RESET_REBOOT, QEMU_RV_RESET_BASE);
#endif

  /* Wait for the reset */

  for (; ; );
}
