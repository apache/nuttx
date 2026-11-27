;****************************************************************************
; arch/tricore/src/common/tasking/tricore_head.asm
;
; SPDX-License-Identifier: Apache-2.0
;
; Licensed to the Apache Software Foundation (ASF) under one or more
; contributor license agreements.  See the NOTICE file distributed with
; this work for additional information regarding copyright ownership.  The
; ASF licenses this file to you under the Apache License, Version 2.0 (the
; "License"); you may not use this file except in compliance with the
; License.  You may obtain a copy of the License at
;
;   http://www.apache.org/licenses/LICENSE-2.0
;
; Unless required by applicable law or agreed to in writing, software
; distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
; WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
; License for the specific language governing permissions and limitations
; under the License.
;
;****************************************************************************

;****************************************************************************
; Included Files
;****************************************************************************

#include <nuttx/config.h>

#include <arch/irq.h>
#include <chip.h>

;****************************************************************************
; Pre-processor Definitions
;****************************************************************************

; 32-bit address to address register

mov32a	.macro	areg, val
	movh.a	areg, #@his(val)
	lea	areg, [areg]@los(val)
.endm

; 32-bit address to data register

mov32d	.macro	dreg, val
	movh	dreg, #@his(val)
	addi	dreg, dreg, #@los(val)
.endm

; address to pcxi word

addr2csa	.macro	addr, tmp
	extr.u	tmp, addr, #6, #16
	extr.u	addr, addr, #12, #20
	insert	addr, addr, tmp, #0, #16
.endm

; chain the free csa list [begin, end), the last link is null

tricore_csainit	.macro	begin, end, tmp1, tmp2
	mov.d	tmp1, begin
	addr2csa	tmp1, tmp2
1:
	add	tmp1, tmp1, #1
	st.w	[begin], tmp1
	lea	begin, [begin]TC_CONTEXT_SIZE
	jne.a	begin, end, 1p
	mov	tmp1, #0
	st.w	[begin]-TC_CONTEXT_SIZE, tmp1
.endm

;****************************************************************************
; Private Data
;****************************************************************************

; Per-core istack and ustack.

	.sdecl	'.rodata',data
	.sect	'.rodata'
	.align	4
	.global	__ustack_table
	.global	__istack_table

__ustack_table:
#if defined(CONFIG_UP)
	.word	__ustack
#else
	.word	__ustack0
#if CONFIG_NCPUS > 1
	.word	__ustack1
#if CONFIG_NCPUS > 2
	.word	__ustack2
#if CONFIG_NCPUS > 3
	.word	__ustack3
#if CONFIG_NCPUS > 4
	.word	__ustack4
#if CONFIG_NCPUS > 5
	.word	__ustack5
#endif
#endif
#endif
#endif
#endif
#endif

__istack_table:
#if defined(CONFIG_UP)
	.word	__istack
#else
	.word	__istack0
#if CONFIG_NCPUS > 1
	.word	__istack1
#if CONFIG_NCPUS > 2
	.word	__istack2
#if CONFIG_NCPUS > 3
	.word	__istack3
#if CONFIG_NCPUS > 4
	.word	__istack4
#if CONFIG_NCPUS > 5
	.word	__istack5
#endif
#endif
#endif
#endif
#endif
#endif

	.sdecl	'.text',code
	.sect	'.text'

;****************************************************************************
; Private Functions
;****************************************************************************

#ifdef CONFIG_ARCH_CHIP_TC4X
;****************************************************************************
; Name: tricore_virt_off
;****************************************************************************

tricore_virt_off:	.type	func
	mfcr	d0, #TRICORE_CPU_CORE_ID
	extr.u	d0, d0, #8, #3
	jeq	d0, #1, 1n
	mov	d0, #0
	mtcr	#TRICORE_CPU_VCON0, d0
	mov	d0, #TRICORE_PSW_IS
	mtcr	#TRICORE_CPU_PSW, d0
	isync
	rfh
1:
	ret
	.size	tricore_virt_off, *-tricore_virt_off
#endif

#ifdef CONFIG_ARCH_CHIP_TC3X
;****************************************************************************
; Name: tricore_endinit_clear / tricore_endinit_set
;
; Description:
;   Clear or set this CPU ENDINIT, BTV/BIV/ISP are ENDINIT protected.
;
;****************************************************************************

tricore_endinit_clear:	.type	func
	mov	d0, #0
	j	1n
	.size	tricore_endinit_clear, *-tricore_endinit_clear

tricore_endinit_set:	.type	func
	mov	d0, #1
1:
	mfcr	d1, #TRICORE_CPU_CORE_ID
	extr.u	d1, d1, #0, #3
	jne	d1, #6, 2n
	mov	d1, #5				; cpu5 has core id 6
2:
	mov32a	a2, TRICORE_WDTCPU_CON0(0)
	addsc.a	a2, a2, d1, #2
	addsc.a	a2, a2, d1, #3		; a2 += 12 * cpu
	ld.w	d1, [a2]
	xor	d1, d1, #0xfc			; password access
	insert	d1, d1, #1, #0, #2
	st.w	[a2], d1
	insert	d1, d1, d0, #0, #1		; modify access
	or	d1, d1, #2
	st.w	[a2], d1
3:
	ld.w	d1, [a2]
	extr.u	d1, d1, #0, #1
	jne	d1, d0, 3p
	ji	a11
	.size	tricore_endinit_set, *-tricore_endinit_set
#endif

;****************************************************************************
; Name: tricore_cinit
;
; Description:
;   Clear the bss sections and copy the data sections.  TASKING encodes
;   both operations in _lc_ub_table instead of the GNU clear/copy tables.
;
;****************************************************************************

tricore_cinit:	.type	func
	mov32a	a12, _lc_ub_table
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

;****************************************************************************
; Name: tricore_boot_cpu
;
; Description:
;   Bring up percpu registers and chain the csas.
;
;****************************************************************************

tricore_boot_cpu:	.type	func
	mov32a	a2, __ustack_table
	mov32a	a3, __istack_table

	; Ustack/istack by coreid

#if !defined(CONFIG_UP) && CONFIG_NCPUS > 1
	mfcr	d15, #TRICORE_CPU_CORE_ID
	extr.u	d15, d15, #0, #3
#ifdef CONFIG_ARCH_CHIP_TC3X
	min.u	d15, d15, #5
#endif
	addsc.a	a2, a2, d15, #2
	addsc.a	a3, a3, d15, #2
#endif
	ld.a	a2, [a2]			; a2 = __ustack_table[CORE_ID]
	ld.a	a3, [a3]			; a3 = __istack_table[CORE_ID]

	; Set up the per-CPU system registers.

	mov.aa	a10, a2				; sp = ustack

	mov.d	d0, a3
	mtcr	#TRICORE_CPU_ISP, d0			; isp = istack

	mov32d	d0, __traptab_cpu
	mtcr	#TRICORE_CPU_BTV, d0			; btv = traptab_cpu

	mov32d	d0, __inttab_cpu
	mtcr	#TRICORE_CPU_BIV, d0			; biv = inttab_cpu

	mov	d0, #TRICORE_PSW_IS
	mtcr	#TRICORE_CPU_PSW, d0			; psw
	isync

	mov32d	d1, __csa_begin
	mov32d	d2, __csa_end
	mov	d0, d1
	addr2csa	d0, d4
	mtcr	#TRICORE_CPU_FCX, d0			; fcx
	isync

	addi	d3, d2, #-FCD_RESERVE_SIZE
	addr2csa	d3, d4
	mtcr	#TRICORE_CPU_LCX, d3			; lcx
	isync

	mov.a	a2, d1
	mov.a	a3, d2
	tricore_csainit	a2, a3, d5, d4

	ji	a11
	.size	tricore_boot_cpu, *-tricore_boot_cpu

;****************************************************************************
; Name: __start_cpu
;
; Description:
;   Common entry of all cores
;
;****************************************************************************

__start_cpu:	.type	func

	; Reset sets GW; a bootloader hands off with GW clear.

	mov	d0, #TRICORE_PSW_IS
	mtcr	#TRICORE_CPU_PSW, d0
	isync

	; Unlock the ENDINIT-protected CPU registers

#ifdef CONFIG_ARCH_CHIP_TC3X
	jl	tricore_endinit_clear
#endif

	; Small data base registers

	mov32a	a1, __a1_mem
	mov32a	a0, __a0_mem

	; Setup minimal boot environment.

	mov32d	d0, __traptab_cpu			; btv = __traptab_cpu
	mtcr	#TRICORE_CPU_BTV, d0
	isync

	mov32a	a10, _pspr_ustack			; sp = _pspr_ustack
	mov32d	d2, _pspr_boot_csa
	addr2csa	d2, d4
	mtcr	#TRICORE_CPU_FCX, d2			; fcx = _pspr_boot_csa
	isync

#ifdef CONFIG_ARCH_CHIP_TC4X
	call	tricore_virt_off			; virtualization exit

	; Resetup BTV after virtualization exit.

	mov32d	d0, __traptab_cpu			; btv = __traptab_cpu
	mtcr	#TRICORE_CPU_BTV, d0
	isync
#endif

	; Setup temporary pspr boot environment.

	mov32d	d1, _pspr_boot_csa
	mov32d	d2, _pspr_boot_csa_end

	mov	d3, d1
	addr2csa	d3, d4
	mtcr	#TRICORE_CPU_FCX, d3			; fcx
	isync

	addi	d3, d2, #-FCD_RESERVE_SIZE
	addr2csa	d3, d4
	mtcr	#TRICORE_CPU_LCX, d3			; lcx
	isync

	mov.a	a2, d1
	mov.a	a3, d2
	tricore_csainit	a2, a3, d5, d4		; pspr csa list init

#ifdef CONFIG_ARCH_BIST
	call	tricore_bist_k1			; bist_k1
#endif

#ifdef CONFIG_ARCH_CHIP_TC4X
	call	tricore_wdt_disable
	call	tricore_ram_init
#endif

	; Bring up percpu registers and chain the csas

	jl	tricore_boot_cpu

#ifdef CONFIG_ARCH_BIST
	call	tricore_bist_k2			; bist_k2
#endif

	; Icache and Dcache enable

#ifdef CONFIG_ARCH_ICACHE
	call	up_invalidate_icache_all
	call	up_enable_icache
#endif
#ifdef CONFIG_ARCH_DCACHE
	call	up_invalidate_dcache_all
	call	up_enable_dcache
#endif

	; Lock the ENDINIT-protected CPU registers

#ifdef CONFIG_ARCH_CHIP_TC3X
	jl	tricore_endinit_set
	call	tricore_wdt_disable
#endif

#if !defined(CONFIG_UP) && CONFIG_NCPUS > 1
	jnz	d15, 1n
#endif

	; Clear bss section and copy data section

	call	tricore_cinit

	call	tricore_boot_primary
	j	2n

#if !defined(CONFIG_UP) && CONFIG_NCPUS > 1
1:
	call	tricore_boot_secondary
#endif
2:
	j	2p				; should never get here
	.size	__start_cpu, *-__start_cpu

;****************************************************************************
; Public Functions
;****************************************************************************

;****************************************************************************
; Name: __start
;****************************************************************************

	.sdecl	'.text.start',code
	.sect	'.text.start'
	.global	__start
__start:	.type	func
	mov32a	a2, __start_cpu
	ji	a2
	.size	__start, *-__start

	.end
