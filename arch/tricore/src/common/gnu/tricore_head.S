/****************************************************************************
 * arch/tricore/src/common/gnu/tricore_head.S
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
#include <chip.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* 32-bit address to address register */

.macro mov32a areg, val
	movh.a	\areg, hi:\val
	lea	\areg, [\areg]lo:\val
.endm

/* 32-bit address to data register */

.macro mov32d dreg, val
	movh	\dreg, hi:\val
	addi	\dreg, \dreg, lo:\val
.endm

/* address to pcxi word */

.macro addr2csa addr, tmp
	extr.u	\tmp, \addr, 6, 16
	extr.u	\addr, \addr, 12, 20
	insert	\addr, \addr, \tmp, 0, 16
.endm

/* chain the free csa list [begin, end), the last link is null */

.macro tricore_csainit begin, end, tmp1, tmp2
	mov.d	\tmp1, \begin
	addr2csa	\tmp1, \tmp2
.Lcsainit\@:
	add	\tmp1, \tmp1, 1
	st.w	[\begin], \tmp1
	lea	\begin, [\begin]TC_CONTEXT_SIZE
	jne.a	\begin, \end, .Lcsainit\@
	mov	\tmp1, 0
	st.w	[\begin]-TC_CONTEXT_SIZE, \tmp1
.endm

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Per-core istack and ustack. */

	.section .rodata, "a"
	.align 4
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

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_ARCH_CHIP_TC4X
/****************************************************************************
 * Name: tricore_virt_off
 ****************************************************************************/

	.text
	.type	tricore_virt_off, %function
tricore_virt_off:
	mfcr	%d0, TRICORE_CPU_CORE_ID
	extr.u	%d0, %d0, 8, 3
	jeq	%d0, 1, 1f
	mov	%d0, 0
	mtcr	TRICORE_CPU_VCON0, %d0
	mov	%d0, TRICORE_PSW_IS
	mtcr	TRICORE_CPU_PSW, %d0
	isync
	rfh
1:
	ret
	.size	tricore_virt_off, . - tricore_virt_off
#endif

#ifdef CONFIG_ARCH_CHIP_TC3X
/****************************************************************************
 * Name: tricore_endinit_clear / tricore_endinit_set
 *
 * Description:
 *   Clear or set this cpu's ENDINIT, BTV/BIV/ISP are ENDINIT protected.
 *
 ****************************************************************************/

	.type	tricore_endinit_clear, %function
tricore_endinit_clear:
	mov	%d0, 0
	j	1f
	.size	tricore_endinit_clear, . - tricore_endinit_clear

	.type	tricore_endinit_set, %function
tricore_endinit_set:
	mov	%d0, 1
1:
	mfcr	%d1, TRICORE_CPU_CORE_ID
	extr.u	%d1, %d1, 0, 3
	jne	%d1, 6, 2f
	mov	%d1, 5				/* cpu5 has core id 6 */
2:
	mov32a	%a2, TRICORE_WDTCPU_CON0(0)
	addsc.a	%a2, %a2, %d1, 2
	addsc.a	%a2, %a2, %d1, 3		/* a2 += 12 * cpu */
	ld.w	%d1, [%a2]
	xor	%d1, %d1, 0xfc			/* password access */
	insert	%d1, %d1, 1, 0, 2
	st.w	[%a2], %d1
	insert	%d1, %d1, %d0, 0, 1		/* modify access */
	or	%d1, %d1, 2
	st.w	[%a2], %d1
3:
	ld.w	%d1, [%a2]
	extr.u	%d1, %d1, 0, 1
	jne	%d1, %d0, 3b
	ji	%a11
	.size	tricore_endinit_set, . - tricore_endinit_set
#endif

/****************************************************************************
 * Name: tricore_cinit
 *
 * Description:
 *   Clear the bss sections and copy the data sections
 *
 ****************************************************************************/

	.type	tricore_cinit, %function
tricore_cinit:
	mov32a	%a2, __clear_table
	mov	%e4, 0
.Lclr_entry:
	ld.a	%a3, [%a2+]4
	ld.w	%d0, [%a2+]4
	jeq	%d0, -1, .Lclr_done
	mov.d	%d1, %a3
	add	%d1, %d1, %d0
.Lclr_align:					/* align destination to 8 bytes */
	mov.d	%d2, %a3
	jge.u	%d2, %d1, .Lclr_entry
	and	%d3, %d2, 7
	jz	%d3, .Lclr_dw
	st.b	[%a3+]1, %d4
	j	.Lclr_align
.Lclr_dw:					/* double-word blocks */
	mov.d	%d2, %a3
	add	%d3, %d2, 8
	jlt.u	%d1, %d3, .Lclr_b
	st.d	[%a3+]8, %e4
	j	.Lclr_dw
.Lclr_b:					/* byte tail */
	mov.d	%d2, %a3
	jge.u	%d2, %d1, .Lclr_entry
	st.b	[%a3+]1, %d4
	j	.Lclr_b
.Lclr_done:

	mov32a	%a2, __copy_table
.Lcpy_entry:
	ld.a	%a4, [%a2+]4
	ld.a	%a3, [%a2+]4
	ld.w	%d0, [%a2+]4
	jeq	%d0, -1, .Lcpy_done
	mov.d	%d1, %a3
	add	%d1, %d1, %d0
	mov.d	%d2, %a4
	mov.d	%d3, %a3
	xor	%d2, %d2, %d3
	and	%d2, %d2, 7
	jnz	%d2, .Lcpy_misaligned
.Lcpy_align:					/* align source and destination to 8 bytes */
	mov.d	%d2, %a3
	jge.u	%d2, %d1, .Lcpy_entry
	and	%d3, %d2, 7
	jz	%d3, .Lcpy_dw
	ld.bu	%d4, [%a4+]1
	st.b	[%a3+]1, %d4
	j	.Lcpy_align
.Lcpy_dw:					/* double-word blocks */
	mov.d	%d2, %a3
	add	%d3, %d2, 8
	jlt.u	%d1, %d3, .Lcpy_b
	ld.d	%e4, [%a4+]8
	st.d	[%a3+]8, %e4
	j	.Lcpy_dw
.Lcpy_misaligned:
	mov.d	%d2, %a4
	mov.d	%d3, %a3
	xor	%d2, %d2, %d3
	and	%d2, %d2, 3
	jnz	%d2, .Lcpy_b
.Lcpy_align4:					/* align source and destination to 4 bytes */
	mov.d	%d2, %a3
	jge.u	%d2, %d1, .Lcpy_entry
	and	%d3, %d2, 3
	jz	%d3, .Lcpy_w
	ld.bu	%d4, [%a4+]1
	st.b	[%a3+]1, %d4
	j	.Lcpy_align4
.Lcpy_w:					/* word blocks */
	mov.d	%d2, %a3
	add	%d3, %d2, 4
	jlt.u	%d1, %d3, .Lcpy_b
	ld.w	%d4, [%a4+]4
	st.w	[%a3+]4, %d4
	j	.Lcpy_w
.Lcpy_b:					/* byte tail or unaligned copy */
	mov.d	%d2, %a3
	jge.u	%d2, %d1, .Lcpy_entry
	ld.bu	%d4, [%a4+]1
	st.b	[%a3+]1, %d4
	j	.Lcpy_b
.Lcpy_done:
	ret
	.size	tricore_cinit, . - tricore_cinit

/****************************************************************************
 * Name: tricore_boot_cpu
 *
 * Description:
 *   Bring up percpu registers and chain the csas.
 *
 ****************************************************************************/

	.type	tricore_boot_cpu, %function
tricore_boot_cpu:
	mov32a	%a2, __ustack_table
	mov32a	%a3, __istack_table

	/* Ustack/istack by coreid */

#if !defined(CONFIG_UP) && CONFIG_NCPUS > 1
	mfcr	%d15, TRICORE_CPU_CORE_ID
	extr.u	%d15, %d15, 0, 3
#ifdef CONFIG_ARCH_CHIP_TC3X
	min.u	%d15, %d15, 5
#endif
	addsc.a	%a2, %a2, %d15, 2
	addsc.a	%a3, %a3, %d15, 2
#endif
	ld.a	%a2, [%a2]			/*  a2 = __ustack_table[CORE_ID] */
	ld.a	%a3, [%a3]			/*  a3 = __istack_table[CORE_ID] */

	/* Set up the per-CPU system registers. */

	mov.aa	%a10, %a2			/* sp = ustack */

	mov.d	%d0, %a3
	mtcr	TRICORE_CPU_ISP, %d0			/* isp = istack */

	mov32d	%d0, __traptab_cpu
	mtcr	TRICORE_CPU_BTV, %d0			/* btv = traptab_cpu */

	mov32d	%d0, __inttab_cpu
	mtcr	TRICORE_CPU_BIV, %d0			/* biv = inttab_cpu */

	mov	%d0, TRICORE_PSW_IS
	mtcr	TRICORE_CPU_PSW, %d0			/* psw */
	isync

	mov32d	%d1, __csa_begin
	mov32d	%d2, __csa_end
	mov	%d0, %d1
	addr2csa	%d0, %d4
	mtcr	TRICORE_CPU_FCX, %d0			/* fcx */
	isync

	addi	%d3, %d2, -FCD_RESERVE_SIZE
	addr2csa	%d3, %d4
	mtcr	TRICORE_CPU_LCX, %d3			/* lcx */
	isync

	mov.a	%a2, %d1
	mov.a	%a3, %d2
	tricore_csainit	%a2, %a3, %d5, %d4

	ji	%a11
	.size	tricore_boot_cpu, . - tricore_boot_cpu

/****************************************************************************
 * Name: __start_cpu
 *
 * Description:
 *   Common entry of all cores
 *
 ****************************************************************************/

	.type	__start_cpu, %function
__start_cpu:

	/* Reset sets GW; a bootloader hands off with GW clear. */

	mov	%d0, TRICORE_PSW_IS
	mtcr	TRICORE_CPU_PSW, %d0
	isync

	/* Unlock the ENDINIT-protected CPU registers */

#ifdef CONFIG_ARCH_CHIP_TC3X
	jl	tricore_endinit_clear
#endif

	/* Small data base registers */

	mov32a	%a1, __a1_mem
	mov32a	%a0, __a0_mem

	/* Setup minimal boot environment. */

	mov32d	%d0, __traptab_cpu			/* btv = __traptab_cpu */
	mtcr	TRICORE_CPU_BTV, %d0
	isync

	mov32a	%a10, _pspr_ustack			/* sp = _pspr_ustack */
	mov32d	%d2, _pspr_boot_csa
	addr2csa	%d2, %d4
	mtcr	TRICORE_CPU_FCX, %d2			/* fcx = _pspr_boot_csa */
	isync

#ifdef CONFIG_ARCH_CHIP_TC4X
	call	tricore_virt_off			/* virtualization exit */

	/* Resetup BTV after virtualization exit. */

	mov32d	%d0, __traptab_cpu			/* btv = __traptab_cpu */
	mtcr	TRICORE_CPU_BTV, %d0
	isync
#endif

	/* Setup temporary pspr boot environment. */

	mov32d	%d1, _pspr_boot_csa
	mov32d	%d2, _pspr_boot_csa_end

	mov	%d3, %d1
	addr2csa	%d3, %d4
	mtcr	TRICORE_CPU_FCX, %d3			/* fcx */
	isync

	addi	%d3, %d2, -FCD_RESERVE_SIZE
	addr2csa	%d3, %d4
	mtcr	TRICORE_CPU_LCX, %d3			/* lcx */
	isync

	mov.a	%a2, %d1
	mov.a	%a3, %d2
	tricore_csainit	%a2, %a3, %d5, %d4			/* pspr csa list init */

#ifdef CONFIG_ARCH_BIST
	call	tricore_bist_k1			/* bist_k1 */
#endif

#ifdef CONFIG_ARCH_CHIP_TC4X
	call	tricore_wdt_disable
	call	tricore_ram_init
#endif

	/* Bring up percpu registers and chain the csas */

	jl	tricore_boot_cpu

#ifdef CONFIG_ARCH_BIST
	call	tricore_bist_k2			/* bist_k2 */
#endif

	/* Icache and Dcache enable */

#ifdef CONFIG_ARCH_ICACHE
	call	up_invalidate_icache_all
	call	up_enable_icache
#endif
#ifdef CONFIG_ARCH_DCACHE
	call	up_invalidate_dcache_all
	call	up_enable_dcache
#endif

	/* Lock the ENDINIT-protected CPU registers */

#ifdef CONFIG_ARCH_CHIP_TC3X
	jl	tricore_endinit_set
	call	tricore_wdt_disable
#endif

#if !defined(CONFIG_UP) && CONFIG_NCPUS > 1
	jnz	%d15, 1f
#endif

	/* Clear bss section and copy data section */

	call	tricore_cinit

	call	tricore_boot_primary
	j	2f

#if !defined(CONFIG_UP) && CONFIG_NCPUS > 1
1:
	call	tricore_boot_secondary
#endif
2:
	j	2b				/* should never get here */
	.size	__start_cpu, . - __start_cpu

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: __start
 ****************************************************************************/

	.section .start, "ax"
	.global	__start
	.type	__start, %function
__start:
	mov32a	%a2, __start_cpu
	ji	%a2
	.size	__start, . - __start
