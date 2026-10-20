/****************************************************************************
 * arch/mips/src/qemu/qemu_excptmacros.h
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

#ifndef __ARCH_MIPS_SRC_QEMU_QEMU_EXCPTMACROS_H
#define __ARCH_MIPS_SRC_QEMU_QEMU_EXCPTMACROS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <arch/irq.h>
#include <arch/mips32/cp0.h>

#ifdef __ASSEMBLY__

/****************************************************************************
 * Assembly Language Macros
 ****************************************************************************/

/****************************************************************************
 * General Usage Example:
 *
 * my_exception:
 *  EXCPT_PROLOGUE t0           - Save registers on stack, a0 = saved regs
 *  USE_INTSTACK t0, t1         - Switch to the interrupt stack
 *  jal handler                 - Handle the exception IN=old regs OUT=new
 *  EXCPT_EPILOGUE v0           - Return to the context returned by handler()
 *
 ****************************************************************************/

/****************************************************************************
 * Name: EXCPT_PROLOGUE
 *
 * Description:
 *   Provides the "prologue" logic that should appear at the beginning of
 *   every exception handler.
 *
 * On Entry:
 *   sp - Points to the top of the stack
 *   tmp - A register that may be modified for scratch usage (after it has
 *         been saved)
 *   k0 and k1 - Since we are in an exception handler, these are available
 *               for use
 *
 * At completion:
 *   Register state is saved on the stack; all registers are available for
 *   usage except sp:
 *
 *   - sp points to the o32 argument save area of the C handler, right
 *     below the register save area
 *   - a0 points to the register save area
 *
 *   The following registers are modified: k0, k1, sp, a0, \tmp
 *
 ****************************************************************************/

  .macro EXCPT_PROLOGUE, tmp
  .set noat

  /* Get the EPC and STATUS registers.  Nested interrupts are not supported,
   * so the CAUSE register is not needed here.
   */

  mfc0 k0, MIPS32_CP0_EPC
  mfc0 k1, MIPS32_CP0_STATUS

  /* Create the register context stack frame large enough to hold the entire
   * register save array, with the o32 argument save area of the C handler
   * below it.
   */

  addiu sp, sp, -(XCPTCONTEXT_ARGSIZE + XCPTCONTEXT_SIZE)

  /* Save the EPC and STATUS in the register context array */

  sw k0, (XCPTCONTEXT_ARGSIZE + REG_EPC)(sp)
  sw k1, (XCPTCONTEXT_ARGSIZE + REG_STATUS)(sp)

  /* Save the HI/LO multiply/divide result registers */

  mfhi k0
  sw k0, (XCPTCONTEXT_ARGSIZE + REG_MFHI)(sp)
  mflo k0
  sw k0, (XCPTCONTEXT_ARGSIZE + REG_MFLO)(sp)

  /* $1: at_reg, assembler temporary */

  sw $1, (XCPTCONTEXT_ARGSIZE + REG_AT)(sp)

  /* $2-$3 = v0-v1: Return value registers */

  sw v0, (XCPTCONTEXT_ARGSIZE + REG_V0)(sp)
  sw v1, (XCPTCONTEXT_ARGSIZE + REG_V1)(sp)

  /* $4-$7 = a0-a3: Argument registers */

  sw a0, (XCPTCONTEXT_ARGSIZE + REG_A0)(sp)
  sw a1, (XCPTCONTEXT_ARGSIZE + REG_A1)(sp)
  sw a2, (XCPTCONTEXT_ARGSIZE + REG_A2)(sp)
  sw a3, (XCPTCONTEXT_ARGSIZE + REG_A3)(sp)

  /* $8-$15 = t0-t7: Volatile registers */

  sw t0, (XCPTCONTEXT_ARGSIZE + REG_T0)(sp)
  sw t1, (XCPTCONTEXT_ARGSIZE + REG_T1)(sp)
  sw t2, (XCPTCONTEXT_ARGSIZE + REG_T2)(sp)
  sw t3, (XCPTCONTEXT_ARGSIZE + REG_T3)(sp)
  sw t4, (XCPTCONTEXT_ARGSIZE + REG_T4)(sp)
  sw t5, (XCPTCONTEXT_ARGSIZE + REG_T5)(sp)
  sw t6, (XCPTCONTEXT_ARGSIZE + REG_T6)(sp)
  sw t7, (XCPTCONTEXT_ARGSIZE + REG_T7)(sp)

  /* $16-$23 = s0-s7: Static registers */

  sw s0, (XCPTCONTEXT_ARGSIZE + REG_S0)(sp)
  sw s1, (XCPTCONTEXT_ARGSIZE + REG_S1)(sp)
  sw s2, (XCPTCONTEXT_ARGSIZE + REG_S2)(sp)
  sw s3, (XCPTCONTEXT_ARGSIZE + REG_S3)(sp)
  sw s4, (XCPTCONTEXT_ARGSIZE + REG_S4)(sp)
  sw s5, (XCPTCONTEXT_ARGSIZE + REG_S5)(sp)
  sw s6, (XCPTCONTEXT_ARGSIZE + REG_S6)(sp)
  sw s7, (XCPTCONTEXT_ARGSIZE + REG_S7)(sp)

  /* $24-25 = t8-t9: More volatile registers */

  sw t8, (XCPTCONTEXT_ARGSIZE + REG_T8)(sp)
  sw t9, (XCPTCONTEXT_ARGSIZE + REG_T9)(sp)

  /* $26-$27 = k0-k1: Reserved for exception handlers, not saved.
   *
   * $28 = gp: Only needs to be saved when there are multiple per-thread GP
   * values.
   */

#ifdef MIPS32_SAVE_GP
  sw gp, (XCPTCONTEXT_ARGSIZE + REG_GP)(sp)
#endif

  /* $30 = either s8 or fp: Depends on whether a frame pointer is used */

  sw s8, (XCPTCONTEXT_ARGSIZE + REG_S8)(sp)

  /* $31 = ra: Return address */

  sw ra, (XCPTCONTEXT_ARGSIZE + REG_RA)(sp)

  /* $29 = sp: The value of the stack pointer on entry.  \tmp is used as a
   * temporary.
   */

  addiu \tmp, sp, XCPTCONTEXT_ARGSIZE + XCPTCONTEXT_SIZE
  sw \tmp, (XCPTCONTEXT_ARGSIZE + REG_SP)(sp)

  /* Pass the register save area to the C handler */

  addiu a0, sp, XCPTCONTEXT_ARGSIZE
  .endm

/****************************************************************************
 * Name: EXCPT_EPILOGUE
 *
 * Description:
 *   Provides the "epilogue" logic that should appear at the end of every
 *   exception handler.
 *
 * On input:
 *   regs - Points to the register save structure.
 *          NOTE:  This *may not* be an address lying in a stack!  It might
 *          be an address in a TCB!
 *   Interrupts are disabled.
 *
 * On completion:
 *   All registers restored, eret executed to return from the exception.
 *
 ****************************************************************************/

  .macro EXCPT_EPILOGUE, regs
  .set noat

  /* Interrupts are disabled, so k0 and k1 are available again.  Use k1 as
   * the pointer to the register save array.
   */

  move k1, \regs

  /* Restore the HI/LO multiply/divide result registers */

  lw k0, REG_MFLO(k1)
  mtlo k0
  lw k0, REG_MFHI(k1)
  mthi k0

  /* $1: at_reg, assembler temporary */

  lw $1, REG_AT(k1)

  /* $2-$3 = v0-v1: Return value registers */

  lw v0, REG_V0(k1)
  lw v1, REG_V1(k1)

  /* $4-$7 = a0-a3: Argument registers */

  lw a0, REG_A0(k1)
  lw a1, REG_A1(k1)
  lw a2, REG_A2(k1)
  lw a3, REG_A3(k1)

  /* $8-$15 = t0-t7: Volatile registers */

  lw t0, REG_T0(k1)
  lw t1, REG_T1(k1)
  lw t2, REG_T2(k1)
  lw t3, REG_T3(k1)
  lw t4, REG_T4(k1)
  lw t5, REG_T5(k1)
  lw t6, REG_T6(k1)
  lw t7, REG_T7(k1)

  /* $16-$23 = s0-s7: Static registers */

  lw s0, REG_S0(k1)
  lw s1, REG_S1(k1)
  lw s2, REG_S2(k1)
  lw s3, REG_S3(k1)
  lw s4, REG_S4(k1)
  lw s5, REG_S5(k1)
  lw s6, REG_S6(k1)
  lw s7, REG_S7(k1)

  /* $24-25 = t8-t9: More volatile registers */

  lw t8, REG_T8(k1)
  lw t9, REG_T9(k1)

  /* $26-$27 = k0-k1: Reserved for exception handlers, not restored.
   *
   * $28 = gp: Only restored when there are multiple per-thread GP values.
   */

#ifdef MIPS32_SAVE_GP
  lw gp, REG_GP(k1)
#endif

  /* $29 = sp: Stack pointer */

  lw sp, REG_SP(k1)

  /* $30 = either s8 or fp: Depends on whether a frame pointer is used */

  lw s8, REG_S8(k1)

  /* $31 = ra: Return address */

  lw ra, REG_RA(k1)

  /* Finally, restore the STATUS and EPC and return from the exception */

  lw k0, REG_STATUS(k1)
  lw k1, REG_EPC(k1)
  mtc0 k0, MIPS32_CP0_STATUS
  ehb
  mtc0 k1, MIPS32_CP0_EPC
  eret
  nop
  .endm

/****************************************************************************
 * Name: USE_INTSTACK
 *
 * Description:
 *   Switch to the interrupt stack, unless sp is already on it: an
 *   exception raised while an interrupt is being handled keeps the stack it
 *   was raised on.  The interrupted sp is in the register save area, where
 *   EXCPT_EPILOGUE restores it from, so there is nothing to undo.
 *
 * On Entry:
 *   sp - The current stack pointer
 *   tmp1, tmp2 - Registers that may be modified for scratch usage
 *
 * On Exit:
 *   sp is within the interrupt stack; after a switch it points to the o32
 *   argument save area at the top of the stack
 *   The following registers are modified: sp, \tmp1, \tmp2
 *
 ****************************************************************************/

  .macro USE_INTSTACK, tmp1, tmp2
#if CONFIG_ARCH_INTERRUPTSTACK > 3
  la \tmp1, g_intstackalloc
  sltu \tmp1, sp, \tmp1
  bnez \tmp1, 1f
  nop
  la \tmp2, g_intstacktop
  sltu \tmp1, \tmp2, sp
  beqz \tmp1, 2f
  nop
1:
  la sp, g_intstacktop - XCPTCONTEXT_ARGSIZE
2:
#endif
  .endm

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_MIPS_SRC_QEMU_QEMU_EXCPTMACROS_H */
