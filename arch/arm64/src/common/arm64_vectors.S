/****************************************************************************
 * arch/arm64/src/common/arm64_vectors.S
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

#include <arch/chip/chip.h>
#include "arch/syscall.h"
#include "arm64_macro.inc"
#include "arch/irq.h"
#include "arm64_fatal.h"
#include "arm64_internal.h"

/****************************************************************************
 * Public Symbols
 ****************************************************************************/

    .file    "arm64_vectors.S"

/* Emit CFI to .debug_frame for exception unwinding */

    .cfi_sections .debug_frame

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Function: up_saveusercontext
 *
 * Description:
 *   Take a snapshot of the thread GP registers context
 *   x0 --- pointer to stack context
 *
 ****************************************************************************/
GTEXT(up_saveusercontext)
SECTION_FUNC(text, up_saveusercontext)

    stp    x0,  x1,  [x0, #8 * REG_X0]
    stp    x2,  x3,  [x0, #8 * REG_X2]
    stp    x4,  x5,  [x0, #8 * REG_X4]
    stp    x6,  x7,  [x0, #8 * REG_X6]
    stp    x8,  x9,  [x0, #8 * REG_X8]
    stp    x10, x11, [x0, #8 * REG_X10]
    stp    x12, x13, [x0, #8 * REG_X12]
    stp    x14, x15, [x0, #8 * REG_X14]
    stp    x16, x17, [x0, #8 * REG_X16]
    stp    x18, x19, [x0, #8 * REG_X18]
    stp    x20, x21, [x0, #8 * REG_X20]
    stp    x22, x23, [x0, #8 * REG_X22]
    stp    x24, x25, [x0, #8 * REG_X24]
    stp    x26, x27, [x0, #8 * REG_X26]
    stp    x28, x29, [x0, #8 * REG_X28]

    /* Save the current task's SP_ELx and x30 */
    mov    x4,  sp
    stp    x30, x4,  [x0, #8 * REG_X30]

    /* ELR and SPSR */
#if CONFIG_ARCH_ARM64_EXCEPTION_LEVEL == 3
    mrs    x4,  elr_el3
    mrs    x5,  spsr_el3
#else
    mrs    x4,  elr_el1
    mrs    x5,  spsr_el1
#endif
    stp    x4,  x5,  [x0, #8 * REG_ELR]

#ifdef CONFIG_ARM64_MTE
    mrs    x4,  sctlr_el1
    str    x4,  [x0, #8 * REG_SCTLR_EL1]
#endif

    mrs    x4,  tpidr_el0
    str    x4,  [x0, #8 * REG_TPIDR_EL0]

    ret

/****************************************************************************
 * Function: arm64_jump_to_user
 *
 * Description:
 *  Routine to jump to user space, called when a user process is started and
 *  the kernel is ready to give control to the user task in user space.
 *
 * arm64_jump_to_user(entry, x0, x1, regs)
 *     entry:  process entry point
 *     x0:     parameter 0 for process
 *     x1:     parameter 1 for process
 *     sp_el0: user stack pointer
 *     regs:   integer register save area to use
 *
 ****************************************************************************/

#if defined(CONFIG_BUILD_KERNEL) || defined(CONFIG_BUILD_PROTECTED)
GTEXT(arm64_jump_to_user)
SECTION_FUNC(text, arm64_jump_to_user)
    msr daifset, #IRQ_DAIF_MASK
    mov sp,  x5
    str x0,  [sp, #8 * REG_ELR]
    str x1,  [sp, #8 * REG_X0]
    str x2,  [sp, #8 * REG_X1]
    str x3,  [sp, #8 * REG_X2]
    str x4,  [sp, #8 * REG_SP_EL0]

    /* EL0 with IRQs enabled.  Do not copy SPSR_EL1: it holds the state of
     * the last exception on this CPU, which can have IRQs masked.
     */

#ifdef CONFIG_ARCH_HIPRI_INTERRUPT
    mov x0,  #SPSR_MODE_EL0T
#else
    mov x0,  #(SPSR_MODE_EL0T | (1 << SPSR_DAIF_SHIFT)) /* FIQ masked */
#endif
    str x0,  [sp, #8 * REG_SPSR]

#ifdef CONFIG_ARM64_MTE
    mrs x0,  sctlr_el1
    str x0,  [sp, #8 * REG_SCTLR_EL1]
#endif

    /* The thread has used this area as stack since its initial context
     * was set: keep its TLS info address.
     */

    mrs x0,  tpidr_el0
    str x0,  [sp, #8 * REG_TPIDR_EL0]

    b arm64_exit_exception
#endif

/****************************************************************************
 * Function: arm64_sync_exc
 *
 * Description:
 *   handle synchronous exception for AArch64
 *
 ****************************************************************************/

GTEXT(arm64_sync_exc)
SECTION_FUNC(text, arm64_sync_exc)
    .cfi_startproc simple
    .cfi_signal_frame
    .cfi_def_cfa sp, 8 * XCPTCONTEXT_REGS
    .cfi_offset x0, 8 * REG_X0 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x1, 8 * REG_X1 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x2, 8 * REG_X2 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x3, 8 * REG_X3 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x4, 8 * REG_X4 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x5, 8 * REG_X5 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x6, 8 * REG_X6 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x7, 8 * REG_X7 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x8, 8 * REG_X8 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x9, 8 * REG_X9 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x10, 8 * REG_X10 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x11, 8 * REG_X11 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x12, 8 * REG_X12 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x13, 8 * REG_X13 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x14, 8 * REG_X14 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x15, 8 * REG_X15 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x16, 8 * REG_X16 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x17, 8 * REG_X17 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x18, 8 * REG_X18 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x19, 8 * REG_X19 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x20, 8 * REG_X20 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x21, 8 * REG_X21 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x22, 8 * REG_X22 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x23, 8 * REG_X23 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x24, 8 * REG_X24 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x25, 8 * REG_X25 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x26, 8 * REG_X26 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x27, 8 * REG_X27 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x28, 8 * REG_X28 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x29, 8 * REG_X29 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x30, 8 * REG_X30 - 8 * XCPTCONTEXT_REGS
    .cfi_return_column 32
    .cfi_offset 32, 8 * REG_ELR - 8 * XCPTCONTEXT_REGS

    /* Save TPIDR_EL0 here: the vector table entries have no room left */

    mrs    x9,  tpidr_el0
    str    x9,  [sp, #8 * REG_TPIDR_EL0]

    /* checking the EC value to see which exception need to be handle */

#if CONFIG_ARCH_ARM64_EXCEPTION_LEVEL == 3
    mrs    x9, esr_el3
#else
    mrs    x9, esr_el1
#endif
    lsr    x10, x9, #26

    /* 0x15 = SVC system call */

    cmp    x10, #0x15

    /* if this is a svc call ?*/

    bne    2f

#ifdef CONFIG_LIB_SYSCALL
    /* Handle user system calls separately */

    cmp    x0, #CONFIG_SYS_RESERVED
    blt    reserved_syscall

    /* Call dispatch_syscall() on the kernel stack with interrupts enabled */

    mrs    x10, spsr_el1
    and    x10, x10, #IRQ_SPSR_MASK
    cmp    x10, xzr
    bne    1f
    msr    daifclr, #IRQ_DAIF_MASK /* Re-enable interrupts */

1:
    /* Pass the caller's exception frame as the last argument.  x0-x6 hold
     * the system call number and its six parameters, so x7 is free.  The
     * cloning primitives need this frame to build the child's context; see
     * dispatch_syscall() and arm64_fork().
     */

    mov    x7, sp
    bl     dispatch_syscall
    msr    daifset, #IRQ_DAIF_MASK /* Disable interrupts */

    /* Save the return value into the user context */

    str    x0, [sp, #8 * REG_X0]

    /* Return from exception */

    b      arm64_exit_exception

reserved_syscall:
#endif

    /* Switch to IRQ stack and save current sp on it. */
#ifndef CONFIG_UP
    get_cpu_id x0
    ldr    x1, =(g_cpu_int_stacktop)
    lsl    x0, x0, #3
    ldr    x1, [x1, x0]
#else
    ldr    x1, =(g_interrupt_stack + CONFIG_ARCH_INTERRUPTSTACK)
#endif

#ifdef CONFIG_ARCH_SHADOW_STACK
    sub    x1, x1, #(INTERRUPTSTACK_SHADOW)
    mov    x18, x1              /* Software shadow grows up */
#endif

    mov    x19, sp              /* Save sp for unwind */
    .cfi_def_cfa_register x19
    mov    sp, x1

    mov    x0, x19
    bl     arm64_syscall        /* Call the handler */

    mov    sp, x0
    .cfi_def_cfa_register sp
    b      arm64_exit_exception
2:
    mov    x19, sp               /* Save sp for unwind */
    .cfi_def_cfa_register x19
    adrp   x5, arm64_fatal_handler
    add    x5, x5, #:lo12:arm64_fatal_handler
    mov    x0, x19
    blr    x5
    mov    sp, x0
    .cfi_def_cfa_register sp
    b      arm64_exit_exception
    .cfi_endproc

/****************************************************************************
 * Name: arm64_irq_handler
 *
 * Description:
 *   Interrupt exception handler
 *
 ****************************************************************************/

GTEXT(arm64_irq_handler)
SECTION_FUNC(text, arm64_irq_handler)
    .cfi_startproc simple
    .cfi_signal_frame
    .cfi_def_cfa sp, 8 * XCPTCONTEXT_REGS
    .cfi_offset x0, 8 * REG_X0 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x1, 8 * REG_X1 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x2, 8 * REG_X2 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x3, 8 * REG_X3 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x4, 8 * REG_X4 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x5, 8 * REG_X5 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x6, 8 * REG_X6 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x7, 8 * REG_X7 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x8, 8 * REG_X8 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x9, 8 * REG_X9 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x10, 8 * REG_X10 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x11, 8 * REG_X11 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x12, 8 * REG_X12 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x13, 8 * REG_X13 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x14, 8 * REG_X14 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x15, 8 * REG_X15 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x16, 8 * REG_X16 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x17, 8 * REG_X17 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x18, 8 * REG_X18 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x19, 8 * REG_X19 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x20, 8 * REG_X20 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x21, 8 * REG_X21 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x22, 8 * REG_X22 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x23, 8 * REG_X23 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x24, 8 * REG_X24 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x25, 8 * REG_X25 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x26, 8 * REG_X26 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x27, 8 * REG_X27 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x28, 8 * REG_X28 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x29, 8 * REG_X29 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x30, 8 * REG_X30 - 8 * XCPTCONTEXT_REGS
    .cfi_return_column 32
    .cfi_offset 32, 8 * REG_ELR - 8 * XCPTCONTEXT_REGS

    /* Save TPIDR_EL0 here: the vector table entries have no room left */

    mrs    x9,  tpidr_el0
    str    x9,  [sp, #8 * REG_TPIDR_EL0]

    /* Switch to IRQ stack and save current sp on it. */
#ifndef CONFIG_UP
    get_cpu_id x0
    ldr    x1, =(g_cpu_int_stacktop)
    lsl    x0, x0, #3
    ldr    x1, [x1, x0]
#else
    ldr    x1, =(g_interrupt_stack + CONFIG_ARCH_INTERRUPTSTACK)
#endif

#ifdef CONFIG_ARCH_SHADOW_STACK
    sub    x1, x1, #(INTERRUPTSTACK_SHADOW)
    mov    x18, x1              /* Software shadow grows up */
#endif

    mov    x19, sp
    .cfi_def_cfa_register x19
    mov    sp, x1

    /* Call arm64_decodeirq() on the interrupt stack
     * with interrupts disabled
     */

    mov    x0, x19
    bl     arm64_decodeirq

    mov    sp, x0
    .cfi_def_cfa_register sp
    b      arm64_exit_exception
    .cfi_endproc

/****************************************************************************
 * Name: arm64_serror_handler
 *
 * Description:
 *   SError exception handler
 *
 ****************************************************************************/

GTEXT(arm64_serror_handler)
SECTION_FUNC(text, arm64_serror_handler)
    .cfi_startproc simple
    .cfi_signal_frame
    .cfi_def_cfa sp, 8 * XCPTCONTEXT_REGS
    .cfi_offset x0, 8 * REG_X0 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x1, 8 * REG_X1 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x2, 8 * REG_X2 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x3, 8 * REG_X3 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x4, 8 * REG_X4 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x5, 8 * REG_X5 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x6, 8 * REG_X6 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x7, 8 * REG_X7 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x8, 8 * REG_X8 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x9, 8 * REG_X9 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x10, 8 * REG_X10 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x11, 8 * REG_X11 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x12, 8 * REG_X12 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x13, 8 * REG_X13 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x14, 8 * REG_X14 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x15, 8 * REG_X15 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x16, 8 * REG_X16 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x17, 8 * REG_X17 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x18, 8 * REG_X18 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x19, 8 * REG_X19 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x20, 8 * REG_X20 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x21, 8 * REG_X21 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x22, 8 * REG_X22 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x23, 8 * REG_X23 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x24, 8 * REG_X24 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x25, 8 * REG_X25 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x26, 8 * REG_X26 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x27, 8 * REG_X27 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x28, 8 * REG_X28 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x29, 8 * REG_X29 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x30, 8 * REG_X30 - 8 * XCPTCONTEXT_REGS
    .cfi_return_column 32
    .cfi_offset 32, 8 * REG_ELR - 8 * XCPTCONTEXT_REGS

    mov    x0, sp
    adrp   x5, arm64_fatal_handler
    add    x5, x5, #:lo12:arm64_fatal_handler
    br     x5
    /* Return here only in case of recoverable error */

    b      arm64_exit_exception
    .cfi_endproc

/****************************************************************************
 * Name: arm64_mode32_handler
 *
 * Description:
 *   Mode32 exception handler
 *
 ****************************************************************************/

GTEXT(arm64_mode32_handler)
SECTION_FUNC(text, arm64_mode32_handler)
    .cfi_startproc simple
    .cfi_signal_frame
    .cfi_def_cfa sp, 8 * XCPTCONTEXT_REGS
    .cfi_offset x0, 8 * REG_X0 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x1, 8 * REG_X1 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x2, 8 * REG_X2 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x3, 8 * REG_X3 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x4, 8 * REG_X4 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x5, 8 * REG_X5 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x6, 8 * REG_X6 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x7, 8 * REG_X7 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x8, 8 * REG_X8 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x9, 8 * REG_X9 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x10, 8 * REG_X10 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x11, 8 * REG_X11 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x12, 8 * REG_X12 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x13, 8 * REG_X13 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x14, 8 * REG_X14 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x15, 8 * REG_X15 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x16, 8 * REG_X16 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x17, 8 * REG_X17 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x18, 8 * REG_X18 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x19, 8 * REG_X19 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x20, 8 * REG_X20 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x21, 8 * REG_X21 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x22, 8 * REG_X22 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x23, 8 * REG_X23 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x24, 8 * REG_X24 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x25, 8 * REG_X25 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x26, 8 * REG_X26 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x27, 8 * REG_X27 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x28, 8 * REG_X28 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x29, 8 * REG_X29 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x30, 8 * REG_X30 - 8 * XCPTCONTEXT_REGS
    .cfi_return_column 32
    .cfi_offset 32, 8 * REG_ELR - 8 * XCPTCONTEXT_REGS

    mov    x0, sp
    adrp   x5, arm64_fatal_handler
    add    x5, x5, #:lo12:arm64_fatal_handler
    br     x5
    /* Return here only in case of recoverable error */

    b      arm64_exit_exception
    .cfi_endproc

/****************************************************************************
 * Name: arm64_fiq_handler
 *
 * Description:
 *   Interrupt exception handler
 *
 ****************************************************************************/

GTEXT(arm64_fiq_handler)
SECTION_FUNC(text, arm64_fiq_handler)
    .cfi_startproc simple
    .cfi_signal_frame
    .cfi_def_cfa sp, 8 * XCPTCONTEXT_REGS
    .cfi_offset x0, 8 * REG_X0 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x1, 8 * REG_X1 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x2, 8 * REG_X2 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x3, 8 * REG_X3 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x4, 8 * REG_X4 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x5, 8 * REG_X5 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x6, 8 * REG_X6 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x7, 8 * REG_X7 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x8, 8 * REG_X8 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x9, 8 * REG_X9 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x10, 8 * REG_X10 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x11, 8 * REG_X11 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x12, 8 * REG_X12 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x13, 8 * REG_X13 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x14, 8 * REG_X14 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x15, 8 * REG_X15 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x16, 8 * REG_X16 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x17, 8 * REG_X17 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x18, 8 * REG_X18 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x19, 8 * REG_X19 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x20, 8 * REG_X20 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x21, 8 * REG_X21 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x22, 8 * REG_X22 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x23, 8 * REG_X23 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x24, 8 * REG_X24 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x25, 8 * REG_X25 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x26, 8 * REG_X26 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x27, 8 * REG_X27 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x28, 8 * REG_X28 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x29, 8 * REG_X29 - 8 * XCPTCONTEXT_REGS
    .cfi_offset x30, 8 * REG_X30 - 8 * XCPTCONTEXT_REGS
    .cfi_return_column 32
    .cfi_offset 32, 8 * REG_ELR - 8 * XCPTCONTEXT_REGS

#ifndef CONFIG_ARCH_HIPRI_INTERRUPT

    mov    x0, sp
    adrp   x5, arm64_fatal_handler
    add    x5, x5, #:lo12:arm64_fatal_handler
    br     x5

    /* Return here only in case of recoverable error */

    b      arm64_exit_exception
    .cfi_endproc
#else
    /* Save TPIDR_EL0 here: the vector table entries have no room left */

    mrs    x9,  tpidr_el0
    str    x9,  [sp, #8 * REG_TPIDR_EL0]

   /* Switch to FIQ stack and save current sp on it. */
#ifdef CONFIG_SMP
    get_cpu_id x0
    ldr    x1, =(g_cpu_int_fiq_stacktop)
    lsl    x0, x0, #3
    ldr    x1, [x1, x0]
#else
    ldr    x1, =(g_interrupt_fiq_stack + CONFIG_ARCH_INTERRUPTSTACK)
#endif

#ifdef CONFIG_ARCH_SHADOW_STACK
    sub    x1, x1, #(INTERRUPTSTACK_SHADOW)
    mov    x18, x1              /* Software shadow grows up */
#endif

    mov    x19, sp
    .cfi_def_cfa_register x19
    mov    sp, x1

    /* Call arm64_decodeirq() on the interrupt stack
     * with interrupts disabled
     */

    mov    x0, x19
    bl     arm64_decodefiq

    mov    sp, x0
    .cfi_def_cfa_register sp
    b      arm64_exit_exception
    .cfi_endproc
#endif
