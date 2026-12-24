/****************************************************************************
 * arch/risc-v/src/common/espressif/esp_head.S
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

#include <arch/irq.h>

#include "riscv_internal.h"
#include "chip.h"

/****************************************************************************
 * Public Symbols
 ****************************************************************************/

  .global  __start
  .type    __start, function

/****************************************************************************
 * Section: .text
 ****************************************************************************/

  .section .text

/****************************************************************************
 * Name: __start
 ****************************************************************************/

__start:

  .option push
  .option norelax

  /* Set stack pointer to the idle thread stack */

  la   sp, _ebss
  li   t0, SMP_STACK_SIZE
  add  sp, sp, t0

  /* Set gp pointer */

  la   gp, __global_pointer$

  /* Disable all interrupts (i.e. timer, external) in mstatus */

  csrc CSR_STATUS, STATUS_IE

  .option pop

#ifdef CONFIG_ARCH_FPU
  /* Enable the FPU (mstatus.FS = initial) */

  li   t0, MSTATUS_FS_INIT
  csrs CSR_STATUS, t0
  fscsr zero
#endif

  /* Jump to __esp_start */

  jal  x1, __esp_start

  /* We shouldn't return from __esp_start */

  ret
