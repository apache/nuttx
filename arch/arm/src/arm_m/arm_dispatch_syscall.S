/****************************************************************************
 * arch/arm/src/arm_m/arm_dispatch_syscall.S
 *
# SPDX-License-Identifier: Apache-2.0
#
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

#include <syscall.h>

#include "arm_internal.h"

/****************************************************************************
 * Public Symbols
 ****************************************************************************/

	.globl		arm_dispatch_syscall

	.syntax		unified
	.thumb
	.file		"arm_dispatch_syscall.S"

/****************************************************************************
 * .text
 ****************************************************************************/

/****************************************************************************
 * Name: dispatch_syscall
 *
 * Description:
 *   Call the stub function corresponding to the system call.  NOTE the non-
 *   standard parameter passing:
 *
 *     R0 = SYS_ call number
 *     R1 = parm0
 *     R2 = parm1
 *     R3 = parm2
 *     R4 = parm3
 *     R5 = parm4
 *     R6 = parm5
 *
 *   The values of R4-R5 may be preserved in the proxy called by the user
 *   code if they are used (but otherwise will not be).
 *
 *   Register usage:
 *
 *     R0 - Need not be preserved.
 *     R1-R3 - Need to be preserved until the stub is called.  The values of
 *       R0 and R1 returned by the stub must be preserved.
 *     R4-R11 must be preserved to support the expectations of the user-space
 *       callee.  R4-R6 may have been preserved by the proxy, but don't know
 *       for sure.
 *     R12 - Need not be preserved
 *     R13 - (stack pointer)
 *     R14 - Need not be preserved
 *     R15 - (PC)
 *
 *   Stub dispatch strategy:
 *
 *     On ARMv7-M/ARMv8-M, we use IP (R12) to load g_stublookup and call
 *     the stub. Since IP is caller-saved (scratch) per AAPCS, it does not
 *     need to be restored. R4-R6 are not modified before blx, so AAPCS
 *     guarantees they are preserved across the stub call — no explicit
 *     restore is needed.
 *
 *     On ARMv6-M (Thumb-1), IP cannot be used for indexed addressing
 *     (ldr ip, [ip, r0, lsl #2] is not encodable), so R4 is used instead.
 *     Since R4 is clobbered before blx, it must be explicitly restored
 *     from the stack frame before SYS_syscall_return. R5-R6 remain
 *     untouched before blx and are preserved by AAPCS.
 *
 ****************************************************************************/

	.text
	.thumb_func
	.type	arm_dispatch_syscall, function
arm_dispatch_syscall:
	.fnstart
	.cfi_sections	.debug_frame
	.cfi_startproc
	sub sp, sp, #32                            /* Create a stack frame to hold params */
	.cfi_def_cfa_offset 32
	str r4, [sp, #0]                           /* Move parameter 4 (if any) into position */
	.cfi_offset r4, -32
	str r5, [sp, #4]                           /* Move parameter 5 (if any) into position */
	.cfi_offset r5, -28
	str r6, [sp, #8]                           /* Move parameter 6 (if any) into position */
	.cfi_offset r6, -24
	str lr, [sp, #12]                          /* Save lr and make able to find by CFI */
	.cfi_offset lr, -20
	str ip, [sp, #16]                          /* Save ip is pc backup */
	.cfi_offset pc, -16
	.save {r4, r5, r6, lr}                     /* Declare in Unwind table */
	.pad #32
#ifdef CONFIG_ARCH_ARMV6M
	ldr r4, =g_stublookup                      /* R4=The base of the stub lookup table */
	lsl r0, r0, #2                             /* R0=Offset of the stub for this syscall */
	ldr r4, [r4, r0]                           /* R4=Address of the stub for this syscall */
	blx r4                                     /* Call the stub (modifies lr) */
	ldr r4, [sp, #0]                           /* Restore r4 */
#else
	ldr ip, =g_stublookup                      /* IP=The base of the stub lookup table */
	ldr ip, [ip, r0, lsl #2]                   /* IP=Address of the stub for this syscall */
	blx ip                                     /* Call the stub (modifies lr) */
#endif
	ldr lr, [sp, #12]
	add sp, sp, #32                            /* Destroy the stack frame */
	mov r2, r0                                 /* R2=Save return value in R2 */
	mov r0, SYS_syscall_return                 /* R0=SYS_syscall_return */
	svc SYS_syscall                            /* Return from the SYSCALL */
	.cfi_endproc
	.fnend
	.size	arm_dispatch_syscall, .-arm_dispatch_syscall
	.end
