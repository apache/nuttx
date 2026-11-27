/****************************************************************************
 * arch/tricore/src/common/tasking/tricore_head.asm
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
#include <arch/csfr.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define TRICORE_PSW_RESET  0x980   /* Supervisor, call depth counting on */

#ifdef CONFIG_ARCH_CHIP_TC3X
#  define TC3X_WDTCPU0_CON0 0xf003624c   /* CPU0 watchdog CON0, 0xc apart per CPU */
#endif
#ifdef CONFIG_ARCH_CHIP_TC4X
#  define TC4X_PSW_VIRT    0xb00       /* PSW for disabling the virtualization */
#endif

/* Make the CSA link word of the CSA address in addr: the segment in bits
 * 19:16 and the offset in bits 15:0.
 */

tricore_csa_link .macro addr, tmp1, tmp2
	extr.u	tmp1, addr, #6, #16
	extr.u	tmp2, addr, #12, #20
	insert	addr, tmp2, tmp1, #0, #16
	.endm

	.extern	tricore_wdt_disable
	.extern	_lc_ub_table
	.extern	tricore_clockconfig
	.extern	tricore_start
	.extern	__ustack
	.extern	__istack
	.extern	__csa_begin
	.extern	__csa_end
	.extern	__a0_mem
	.extern	__a1_mem
	.extern	__a8_mem
	.extern	__a9_mem
	.extern	__TRAPTAB_CPU0
	.extern	__INTTAB_CPU0
	.extern	__psram_ustack
#ifdef CONFIG_ARCH_CHIP_TC4X
	.extern	__psram_boot_csa
	.extern	__psram_boot_csa_end
	.extern	tricore_ram_init
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tricore_head
 *
 * Description:
 *   Set up the core registers and the CSA list, which the code has to do
 *   before it can call anything: the small data base registers, the trap
 *   and interrupt vectors, the interrupt stack, the caches and the free
 *   CSA list with LCX at the third last entry.  Then set the stack and the
 *   PSW, disable the watchdogs, copy .data and clear .bss, set up the
 *   clocks (see tricore_internal.h) and jump to tricore_start.
 *
 *   On TC3xx BTV, BIV, ISP, PCON0 and DCON0 are CPU ENDINIT protected,
 *   so the ENDINIT of the CPU watchdog is cleared around them.
 *
 *   TC4xx first disables the virtualization with a call to
 *   tricore_virt_off, on the boot stack and the single boot CSA in the
 *   PSPR that the linker script gives, as the iLLD startup code does.
 *   Then it links the boot CSAs in the PSPR and, before the DSPR that
 *   holds the CSA list and the DLMU that holds .data and .bss are
 *   initialized, disables the watchdogs and initializes the RAMs in C
 *   (tricore_wdt_disable, tricore_ram_init).
 *
 ****************************************************************************/

	.sdecl	".text.tricore_head",code
	.sect	".text.tricore_head"
tricore_head:
	movh.a	a1, #@HIS(__a1_mem)
	lea	a1, [a1]@LOS(__a1_mem)
	movh.a	a0, #@HIS(__a0_mem)
	lea	a0, [a0]@LOS(__a0_mem)
	movh.a	a8, #@HIS(__a8_mem)
	lea	a8, [a8]@LOS(__a8_mem)
	movh.a	a9, #@HIS(__a9_mem)
	lea	a9, [a9]@LOS(__a9_mem)

#ifdef CONFIG_ARCH_CHIP_TC3X
	jl	tc3x_endinit_clear

#endif
	movh.a	a15, #@HIS(__TRAPTAB_CPU0)
	lea	a15, [a15]@LOS(__TRAPTAB_CPU0)
	mov.d	d15, a15
	mtcr	#TRICORE_CPU_BTV, d15
	isync

#ifdef CONFIG_ARCH_CHIP_TC4X
	movh.a	a15, #@HIS(__psram_boot_csa)
	lea	a15, [a15]@LOS(__psram_boot_csa)
	mov.d	d15, a15
	tricore_csa_link d15, d14, d13
	mtcr	#TRICORE_CPU_FCX, d15
	isync

	call	tricore_virt_off

	movh.a	a15, #@HIS(__TRAPTAB_CPU0)
	lea	a15, [a15]@LOS(__TRAPTAB_CPU0)
	mov.d	d15, a15
	mtcr	#TRICORE_CPU_BTV, d15
	isync

	; Free CSA list in the PSPR from __psram_boot_csa to
	; __psram_boot_csa_end, LCX at the third last, for the C steps that
	; run before the DSPR and the DLMU are initialized

	movh.a	a15, #@HIS(__psram_boot_csa)
	lea	a15, [a15]@LOS(__psram_boot_csa)
	movh.a	a14, #@HIS(__psram_boot_csa_end)
	lea	a14, [a14]@LOS(__psram_boot_csa_end)
	mov.d	d15, a15
	tricore_csa_link d15, d14, d13
	mtcr	#TRICORE_CPU_FCX, d15
	isync
1:
	addi	d15, d15, #1
	st.w	[a15], d15
	lea	a15, [a15]64
	jne.a	a15, a14, 1p

	mov	d14, #0
	st.w	[a15]-64, d14
	addi	d15, d15, #-3
	mtcr	#TRICORE_CPU_LCX, d15
	isync

	call	tricore_wdt_disable
	call	tricore_ram_init

#endif
	; Caches on, interrupt vector, interrupt stack

	mov	d15, #0
	mtcr	#TRICORE_CPU_PCON0, d15
	isync
	mtcr	#TRICORE_CPU_DCON0, d15
	isync

	movh.a	a15, #@HIS(__INTTAB_CPU0)
	lea	a15, [a15]@LOS(__INTTAB_CPU0)
	mov.d	d15, a15
	mtcr	#TRICORE_CPU_BIV, d15
	isync

	movh.a	a15, #@HIS(__istack)
	lea	a15, [a15]@LOS(__istack)
	mov.d	d15, a15
	mtcr	#TRICORE_CPU_ISP, d15
	isync

	; Free CSA list from __csa_begin to __csa_end, LCX at the third last

	movh.a	a15, #@HIS(__csa_begin)
	lea	a15, [a15]@LOS(__csa_begin)
	movh.a	a14, #@HIS(__csa_end)
	lea	a14, [a14]@LOS(__csa_end)
	mov.d	d15, a15
	tricore_csa_link d15, d14, d13
	mtcr	#TRICORE_CPU_FCX, d15
	isync
1:
	addi	d15, d15, #1
	st.w	[a15], d15
	lea	a15, [a15]64
	jne.a	a15, a14, 1p

	mov	d14, #0
	st.w	[a15]-64, d14
	addi	d15, d15, #-3
	mtcr	#TRICORE_CPU_LCX, d15
	isync

#ifdef CONFIG_ARCH_CHIP_TC3X
	jl	tc3x_endinit_set

#endif
	movh.a	a10, #@HIS(__ustack)
	lea	a10, [a10]@LOS(__ustack)
	dsync

	mov	d0, #TRICORE_PSW_RESET
	mtcr	#TRICORE_CPU_PSW, d0
	isync

#ifdef CONFIG_ARCH_CHIP_TC3X
	call	tricore_wdt_disable

#endif
	; Clear bss section and copy data section

	call	tricore_cinit

	call	tricore_clockconfig
	jz	d2, 5n
	debug
5:
	movh.a	a15, #@HIS(tricore_start)
	lea	a15, [a15]@LOS(tricore_start)
	ji	a15

/****************************************************************************
 * Name: tricore_cinit
 *
 * Description:
 *   Clear the bss sections and copy the data sections.  TASKING encodes
 *   both operations in _lc_ub_table instead of the GNU clear/copy tables.
 *
 ****************************************************************************/

tricore_cinit:	.type	func
	movh.a	a12, #@HIS(_lc_ub_table)
	lea	a12, [a12]@LOS(_lc_ub_table)
	mov	e12, #0
.Lcinit_entry:
	ld.w	d15, [a12+]4			; action | write_unit << 16
	ld.a	a13, [a12+]4			; dst
	ld.a	a14, [a12+]4			; src
	ld.w	d8, [a12+]4			; size
	jz	d15, .Lcinit_done
	mov.d	d9, a13
	add	d9, d9, d8			; d9 = dst end
	jeq	d15, #1, .Lcpy_dw		; copy
	jeq	d15, #2, .Lclr_dw		; clear
.Lcinit_bad:
	j	.Lcinit_bad			; write_unit != 0 or unknown action

.Lclr_dw:					; double-word blocks
	mov.d	d10, a13
	add	d11, d10, #8
	jlt.u	d9, d11, .Lclr_b
	st.d	[a13+]8, e12
	j	.Lclr_dw
.Lclr_b:					; byte tail
	mov.d	d10, a13
	jge.u	d10, d9, .Lcinit_entry
	st.b	[a13+]1, d12
	j	.Lclr_b

.Lcpy_dw:					; double-word blocks
	mov.d	d10, a13
	add	d11, d10, #8
	jlt.u	d9, d11, .Lcpy_b
	ld.d	e10, [a14+]8
	st.d	[a13+]8, e10
	j	.Lcpy_dw
.Lcpy_b:					; byte tail
	mov.d	d10, a13
	jge.u	d10, d9, .Lcinit_entry
	ld.bu	d11, [a14+]1
	st.b	[a13+]1, d11
	j	.Lcpy_b
.Lcinit_done:
	ret
	.size	tricore_cinit, *-tricore_cinit

#ifdef CONFIG_ARCH_CHIP_TC3X
/****************************************************************************
 * Name: tc3x_endinit_clear, tc3x_endinit_set
 *
 * Description:
 *   Clear (tc3x_endinit_clear) or set (tc3x_endinit_set) the ENDINIT
 *   of the watchdog of the calling CPU with the password and the lock
 *   sequence, and wait until it has changed.  Called with jl, before
 *   any CSA exists.  CPU5 has the core ID 6 on TC39x.
 *
 ****************************************************************************/

tc3x_endinit_clear:
	mov	d5, #0
	j	2n

tc3x_endinit_set:
	mov	d5, #1
2:
	mfcr	d4, #TRICORE_CPU_CORE_ID
	extr.u	d4, d4, #0, #3
	jne	d4, #6, 3n
	mov	d4, #5
3:
	sh	d15, d4, #1
	add	d4, d15, d4
	movh.a	a15, #@HIS(TC3X_WDTCPU0_CON0)
	lea	a15, [a15]@LOS(TC3X_WDTCPU0_CON0)
	addsc.a	a15, a15, d4, #2

	; Password access with the inverted password bits 7:2, then the
	; modify access with LCK set and the new ENDINIT

	ld.w	d15, [a15]
	xor	d15, d15, #0xfc
	insert	d15, d15, #1, #0, #2
	st.w	[a15], d15
	or	d4, d5, #2
	insert	d15, d15, d4, #0, #2
	st.w	[a15], d15
4:
	ld.w	d15, [a15]
	extr.u	d15, d15, #0, #1
	jne	d15, d5, 4p
	ji	a11
#endif

#ifdef CONFIG_ARCH_CHIP_TC4X
/****************************************************************************
 * Name: tricore_virt_off
 *
 * Description:
 *   Disable the virtualization and return with rfh.
 *
 ****************************************************************************/

tricore_virt_off:
	mov	d0, #0
	mtcr	#TRICORE_CPU_VCON0, d0
	isync
	mov	d0, #TC4X_PSW_VIRT
	mtcr	#TRICORE_CPU_PSW, d0
	isync
	rfh
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: __start
 *
 * Description:
 *   Reset entry of CPU0.  It only sets the boot stack in the PSPR and
 *   jumps to tricore_head, as the linker script keeps .start to 0x20
 *   bytes ahead of the interface constants.
 *
 *   This is the TASKING syntax of gnu/tricore_head.S.
 *
 ****************************************************************************/

	.sdecl	".text.start",code,protect
	.sect	".text.start"
	.global	__start
__start:
	movh.a	a10, #@HIS(__psram_ustack)
	lea	a10, [a10]@LOS(__psram_ustack)
	dsync
	movh.a	a15, #@HIS(tricore_head)
	lea	a15, [a15]@LOS(tricore_head)
	ji	a15

	.end
