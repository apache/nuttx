/****************************************************************************
 * arch/mips/src/jz4780/jz4780_exception.c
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

#include <stdint.h>
#include <assert.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/board.h>

#include <arch/board/board.h>
#include <arch/jz4780/cp0.h>

#include "mips_internal.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: jz4780_exception
 *
 * Description:
 *   Called from assembly language logic on all other exceptions.
 *
 ****************************************************************************/

uint32_t *jz4780_exception(uint32_t *regs)
{
  uint32_t cause;
  uint32_t epc;

  /* Get the cause of the exception from the CAUSE register */

  asm volatile("\tmfc0 %0,$13,0\n" : "=r"(cause));
  asm volatile("\tmfc0 %0,$14,0\n" : "=r"(epc));

  /* A system call is dispatched as an interrupt, see
   * CONFIG_MIPS32_USE_SYSCALL_INSTRUCTION.
   */

  if ((cause & CP0_CAUSE_EXCCODE_MASK) == CP0_CAUSE_EXCCODE_SYS)
    {
      return mips_doirq(regs);
    }

  /* If the board supports LEDs, turn on an LED now to indicate that we are
   * processing an interrupt.
   */

  board_autoled_on(LED_INIRQ);

  /* Report and crash with current_regs set, so that the register contents
   * can be dumped, and so that an assertion while reporting is handled as
   * one raised in an exception handler.
   */

  up_set_current_regs(regs);

#ifdef CONFIG_DEBUG_INFO
  switch (cause & CP0_CAUSE_EXCCODE_MASK)
    {
      case CP0_CAUSE_EXCCODE_INT:      /* Interrupt */
        _alert("EXCEPTION: Interrupt"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_TLBL:     /* TLB exception (load or instruction fetch) */
        _alert("EXCEPTION: TLB exception (load or instruction fetch)"
               " CAUSE: %x EPC:%x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_TLBS:     /* TLB exception (store) */
        _alert("EXCEPTION: TLB exception (store)"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_ADEL:     /* Address error exception (load or instruction fetch) */
        _alert("EXCEPTION: Address error exception "
               "(load or instruction fetch)"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_ADES:     /* Address error exception (store) */
        _alert("EXCEPTION: Address error exception (store)"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_IBE:      /* Bus error exception (instruction fetch) */
        _alert("EXCEPTION: Bus error exception (instruction fetch)"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_DBE:      /* Bus error exception (data reference: load or store) */
        _alert("EXCEPTION: Bus error exception "
               "(data reference: load or store)"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_SYS:      /* Syscall exception */
        _alert("EXCEPTION: Syscall exception"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_BP:       /* Breakpoint exception */
        _alert("EXCEPTION: Breakpoint exception"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_RI:       /* Reserved instruction exception */
        _alert("EXCEPTION: Reserved instruction exception"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_CPU:      /* Coprocessor Unusable exception */
        _alert("EXCEPTION: Coprocessor Unusable exception"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_OV:       /* Arithmetic Overflow exception */
        _alert("EXCEPTION: Arithmetic Overflow exception"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_TR:       /* Trap exception */
        _alert("EXCEPTION: Trap exception"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_FPE:      /* Floating point exception */
        _alert("EXCEPTION: Floating point exception"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_C2E:      /* Precise Coprocessor 2 exceptions */
        _alert("EXCEPTION: Precise Coprocessor 2 exceptions"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_MDMX:     /* MDMX Unusable (MIPS64) */
        _alert("EXCEPTION: MDMX Unusable (MIPS64)"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_WATCH:    /* WatchHi/WatchLo address */
        _alert("EXCEPTION: WatchHi/WatchLo address"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_MCHECK:   /* Machine check */
        _alert("EXCEPTION: Machine check"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      case CP0_CAUSE_EXCCODE_CACHEERR: /* Cache error */
        _alert("EXCEPTION: Cache error"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
      default:
        _alert("EXCEPTION: Unknown"
               " CAUSE: %x EPC: %x\n", cause, epc);
        break;
    }
#else
  _alert("EXCEPTION: CAUSE: %x EPC: %x\n", cause, epc);
#endif
  up_dump_register(regs);
  PANIC_WITH_REGS("panic", regs);
  return regs; /* Won't get here */
}
