/****************************************************************************
 * arch/mips/src/qemu/qemu_exception.c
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

#include <inttypes.h>
#include <stdint.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>

#include <arch/mips32/cp0.h>

#include "mips_internal.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: qemu_exception
 *
 * Description:
 *   Called from the assembly vector logic for every non-interrupt
 *   exception.  Passes a system call on to mips_doirq(); for any other
 *   exception, reports the cause and panics with the register context so
 *   that an otherwise silent fault is observable.
 *
 ****************************************************************************/

uint32_t *qemu_exception(uint32_t *regs)
{
  struct tcb_s **running_task = &g_running_task;
  uint32_t cause;
  uint32_t epc;
  uint32_t badvaddr;

  asm volatile("\tmfc0 %0,$13,0\n" : "=r"(cause));

  /* A system call is dispatched as an interrupt, see
   * CONFIG_MIPS32_USE_SYSCALL_INSTRUCTION.
   */

  if ((cause & CP0_CAUSE_EXCCODE_MASK) == CP0_CAUSE_EXCCODE_SYS)
    {
      return mips_doirq(regs);
    }

  if (*running_task != NULL)
    {
      mips_copystate((*running_task)->xcp.regs, regs);
    }

  /* Report and crash with current_regs set, so that the register contents
   * can be dumped, and so that an assertion while reporting is handled as
   * one raised in an exception handler.
   */

  up_set_current_regs(regs);

  asm volatile("\tmfc0 %0,$14,0\n" : "=r"(epc));
  asm volatile("\tmfc0 %0,$8,0\n" : "=r"(badvaddr));

  _alert("EXCEPTION: CAUSE: %08" PRIx32 " EPC: %08" PRIx32
         " BADVADDR: %08" PRIx32 "\n", cause, epc, badvaddr);

  PANIC_WITH_REGS("panic", regs);
  return regs;
}
