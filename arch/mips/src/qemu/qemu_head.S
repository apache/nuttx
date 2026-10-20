/****************************************************************************
 * arch/mips/src/qemu/qemu_head.S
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

#include <arch/mips32/registers.h>
#include <arch/mips32/cp0.h>

#include "qemu_excptmacros.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The idle thread stack grows down from the top of the region reserved
 * immediately after .bss.  g_idle_topstack points at the first address past
 * the idle stack, which is also where the heap begins.
 */

#define QEMU_STACK_TOP  _ebss + CONFIG_IDLETHREAD_STACKSIZE
#define QEMU_HEAP_BASE  QEMU_STACK_TOP

/****************************************************************************
 * Public Symbols
 ****************************************************************************/

	.file	"qemu_head.S"

	/* Exported symbols */

	.global	__start
	.global	halt
	.global	g_idle_topstack
#if CONFIG_ARCH_INTERRUPTSTACK > 3
	.global	g_intstackalloc
	.global	g_intstacktop
#endif

	/* Imported symbols */

	.global	nx_start
	.global	qemu_start
	.global	qemu_exception
	.global	mips_doirq

/****************************************************************************
 * Name: __start
 *
 * Description:
 *   Reset entry point.  QEMU's "-kernel" loader jumps directly to the ELF
 *   entry point, which the linker script places at the base of RAM
 *   (CONFIG_RAM_START, KSEG0 0x80000000).  This is a tiny trampoline into
 *   the real startup code in .text so that the fixed CP0 exception vector
 *   slot at EBASE+0x180 is left free for _gen_exception.
 *
 ****************************************************************************/

	.section .reset, "ax", @progbits
	.set	noreorder
	.ent	__start
__start:
	la		k0, __start_mips
	jr		k0
	nop
	.end	__start

/****************************************************************************
 * Name: _gen_exception
 *
 * Description:
 *   General exception vector.  With Status.BEV=0 and Cause.IV=0 every
 *   exception (interrupts included) enters here at EBASE+0x180.  The linker
 *   script pins this section to that offset.
 *
 ****************************************************************************/

	.section .gen_excpt, "ax", @progbits
	.set	noreorder
	.ent	_gen_exception
_gen_exception:
	la		k0, _exception_handler
	jr		k0
	nop
	.end	_gen_exception

/****************************************************************************
 * Name: __start_mips
 *
 * Description:
 *   Low-level startup logic running from KSEG0 RAM.  Prepares the stack,
 *   global pointer and CP0 state, then hands control to qemu_start()
 *   which clears .bss and calls nx_start().
 *
 ****************************************************************************/

	.section .text, "ax", @progbits
	.set	noreorder
	.ent	__start_mips
__start_mips:

	/* Set up the idle thread stack */

	la		sp, QEMU_STACK_TOP

	/* Initialize the global pointer.  _gp is placed by the linker script at
	 * the middle of the small-data region.
	 */

	la		gp, _gp

	/* Initialize the CP0 Status register:
	 * - Kernel mode (KSU = 0), no 64-bit address spaces
	 * - Normal exception vectors (BEV = 0)
	 * - Exception/Error level normal (EXL = 0, ERL = 0)
	 * - All interrupts masked and globally disabled (IM = 0, IE = 0)
	 */

	mtc0	zero, MIPS32_CP0_STATUS

	/* Point EBASE at the base of RAM so exceptions vector to RAM (the
	 * reset default on QEMU Malta is boot ROM).  EBASE is CP0 register 15,
	 * select 1 and requires 4KiB alignment (the low 12 bits are ignored).
	 */

	la		t0, CONFIG_RAM_START
	mtc0	t0, MIPS32_CP0_EBASE
	ehb

	/* Clear Cause: keep interrupts on the general vector (IV = 0) and clear
	 * any pending software interrupts.
	 */

	mtc0	zero, MIPS32_CP0_CAUSE
	ehb

	/* Transfer control to the C startup code (does not return) */

	la		t0, qemu_start
	jr		t0
	nop
	.end	__start_mips

/****************************************************************************
 * Name: _exception_handler
 *
 * Description:
 *   Common entry reached from the EBASE+0x180 vector.  Saves the full
 *   register context and calls mips_doirq() for an interrupt or
 *   qemu_exception() for any other exception.
 *
 ****************************************************************************/

	.set	noreorder
	.ent	_exception_handler
_exception_handler:
	EXCPT_PROLOGUE t0			/* Save the register context, a0 = its address */
	USE_INTSTACK t0, t1			/* Switch to the interrupt stack */

	/* Decide between an interrupt and a general exception by reading the
	 * ExcCode field of the Cause register (0 == interrupt).
	 */

	mfc0	t1, MIPS32_CP0_CAUSE
	andi	t1, t1, CP0_CAUSE_EXCCODE_MASK
	bne		t1, zero, 1f
	nop

	la		t0, mips_doirq
	b		2f
	nop
1:
	la		t0, qemu_exception
2:
	jalr	ra, t0
	nop

	EXCPT_EPILOGUE v0			/* Return to the context handler returned */
	.end	_exception_handler

/****************************************************************************
 * Name: halt
 ****************************************************************************/

	.text
	.set	noreorder
	.ent	halt
halt:
1:
	b		1b
	nop
	.end	halt

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if CONFIG_ARCH_INTERRUPTSTACK > 3
/* The interrupt stack.  Every exception runs on it, so that interrupt
 * handling does not use the stack of the task it interrupts.
 */

	.bss
	.balign	8
	.type	g_intstackalloc, object
g_intstackalloc:
	.skip	(CONFIG_ARCH_INTERRUPTSTACK & ~7)
	.size	g_intstackalloc, .-g_intstackalloc
g_intstacktop:
#endif

/* g_idle_topstack is the first address past the idle stack and the start of
 * the heap; it is coupled to the idle thread stack set up above.
 */

	.sdata
	.type	g_idle_topstack, object
g_idle_topstack:
	.long	QEMU_HEAP_BASE
	.size	g_idle_topstack, .-g_idle_topstack
