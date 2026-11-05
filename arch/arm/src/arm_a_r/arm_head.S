/****************************************************************************
 * arch/arm/src/arm_a_r/arm_head.S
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

#include "arm.h"
#include "sctlr.h"
#include "arm_internal.h"

#ifdef CONFIG_ARCH_HAVE_MMU
#  include "mmu.h"
#  include "chip.h"
#else
#  include "cp15_cacheops.h"
#  include "chip.h"
#endif

#ifdef CONFIG_ARM_BUSY_WAIT
#  include "mpcore.h"
#  include "gic.h"
#endif

#if __ARM_ARCH < 7
/* ARMv5 does not have the isb instruction, define as empty */

#  define isb
#endif

#ifndef IDLE_STACK_BASE
  #ifdef CONFIG_BOOT_SDRAM_DATA
    #define IDLE_STACK_BASE IDLE_STACK_VBASE
  #else
    #define IDLE_STACK_BASE _ebss
  #endif
#endif

#define IDLE_STACK_TOP  (IDLE_STACK_BASE + CONFIG_IDLETHREAD_STACKSIZE)

#if !defined(CONFIG_LEGACY_PAGING) || !defined(CONFIG_ARCH_HAVE_MMU)

	.file	"arm_head.S"

/****************************************************************************
 * Configuration
 ****************************************************************************/

/* There are three operational memory configurations:
 *
 * 1. We execute in place in FLASH (CONFIG_BOOT_RUNFROMFLASH=y).  In this case
 *    the boot logic must:
 *
 *    - Configure SDRAM (if present),
 *    - Initialize the .data section in RAM, and
 *    - Clear .bss section
 */

#ifdef CONFIG_ARCH_HAVE_MMU

#ifdef CONFIG_BOOT_RUNFROMFLASH
  /* Check for the identity mapping:  For this configuration, this would be
   * the case where the virtual beginning of FLASH is the same as the physical
   * beginning of FLASH.
   */

#  if !defined(CONFIG_FLASH_START) || !defined(CONFIG_FLASH_VSTART)
#    error "CONFIG_FLASH_START or CONFIG_FLASH_VSTART is not defined"
#  endif

#  if CONFIG_FLASH_START == CONFIG_FLASH_VSTART
#    define CONFIG_IDENTITY_TEXTMAP 1
#  endif

/* 2. We boot in FLASH but copy ourselves to SDRAM from better performance.
 *    (CONFIG_BOOT_RUNFROMFLASH=n && CONFIG_BOOT_COPYTORAM=y).  In this case
 *    the boot logic must:
 *
 *    - Configure SDRAM (if present),
 *    - Copy ourself to DRAM (after mapping it), and
 *    - Clear .bss section (data should be fully initialized)
 *
 *   In this case, we assume that the logic within this file executes from FLASH.
 */

#elif defined(CONFIG_BOOT_COPYTORAM)
#  error "configuration not implemented"

  /* Check for the identity mapping:  For this configuration, this would be
   * the case where the virtual beginning of FLASH is the same as the physical
   * beginning of FLASH.
   */

#  if !defined(CONFIG_FLASH_START) || !defined(CONFIG_FLASH_VSTART)
#    error "CONFIG_FLASH_START or CONFIG_FLASH_VSTART is not defined"
#  endif

#  if CONFIG_FLASH_START == CONFIG_FLASH_VSTART
#    define CONFIG_IDENTITY_TEXTMAP 1
#  endif

/* 3. There is bootloader that copies us to SDRAM (but probably not to the beginning)
 *    (CONFIG_BOOT_RUNFROMFLASH=n && CONFIG_BOOT_COPYTORAM=n). In this case SDRAM
 *    was initialized by the boot loader, and this boot logic must:
 *
 *    - Clear .bss section (data should be fully initialized)
 */

#else

  /* Check for the identity mapping:  For this configuration, this would be
   * the case where the virtual beginning of RAM is the same as the physical
   * beginning of RAM.
   */

#  if !defined(CONFIG_RAM_START) || !defined(CONFIG_RAM_VSTART)
#    error "CONFIG_RAM_START or CONFIG_RAM_VSTART is not defined"
#  endif

#  if CONFIG_RAM_START == CONFIG_RAM_VSTART
#    define CONFIG_IDENTITY_TEXTMAP 1
#  endif

#endif /* CONFIG_BOOT_RUNFROMFLASH */
#endif /* CONFIG_ARCH_HAVE_MMU */

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Assembly Macros
 ****************************************************************************/

/* The ARMv7-A L1 page table can be placed at the beginning or at the end of
 * the RAM space.  This decision is based on the placement of the vector
 * area: If the vectors are place in low memory at address 0x0000 0000, then
 * the page table is placed in high memory; if the vectors are placed in
 * high memory at address 0xfff0 0000, then the page table is locating at
 * the beginning of RAM.
 *
 * For the special case where (1) the program executes out of RAM, and (2)
 * the page is located at the beginning of RAM (i.e., the high vector case),
 * then the following macro can easily find the physical address of the
 * section that includes the first part of the text region:  Since the page
 * table is closely related to the NuttX base address in this case, we can
 * convert the page table base address to the base address of the section
 * containing both.
 */

/* This macro will modify r0, r1, r2 and r14 */

#ifdef CONFIG_DEBUG_FEATURES
	.macro	showprogress, code
	mov		r0, #\code
	bl		arm_lowputc
	.endm
#else
	.macro	showprogress, code
	.endm
#endif

/****************************************************************************
 * Global Symbols
 ****************************************************************************/

/* Imported symbols */

#ifdef CONFIG_ARCH_HAVE_MMU
	.global	nx_start
#endif
	.global	arm_boot

	.global	_sbss
	.global	_ebss

#ifdef CONFIG_ARM_HAVE_EL2
	.global	_hyp_vector_start
	.global	_vector_start
#endif
#ifdef CONFIG_BOOT_RUNFROMFLASH
	.global	_eronly
	.global	_sdata
	.global	_edata
#endif
#ifdef CONFIG_ARCH_RAMFUNCS
	.global	_framfuncs
	.global	_sramfuncs
	.global	_eramfuncs
#endif

/* Exported symbols */

	.global	__start
	.global	g_idle_topstack

/****************************************************************************
 * Name: __start
 ****************************************************************************/

/* We assume the bootloader has already initialized most of the h/w for
 * us and that only leaves us having to do some os specific things
 * below.
 */

	.text
	.syntax	unified
	.arm
	.global	__start
	.type	__start, #function

__start:

#if __ARM_ARCH >= 7 && CONFIG_NCPUS > 1
	/* Get cpuindex, cpu0 continue boot, others wait event from cpu0.
	 * lr is undefined at reset, so the bl below destroys nothing.
	 */

#ifdef CONFIG_ARCH_ARM_CPUID_MAP
	/* Returns the dense logical number already, so do not mask it */

	bl		up_this_cpu
#else
	mrc		CP15_MPIDR(r0)
	mov		r0, r0, lsr #MPIDR_CPUID_SHIFT
	and		r0, r0, #0x7
#endif

	cmp		r0, #0
	beq		__cpu0_start

#ifdef CONFIG_ARM_BUSY_WAIT

	/* Wait until the boot SGI is pending on this CPU; the pending state is
	 * kept per CPU, so a release signalled earlier is still observed here.
	 */

	cpsid		if
	ldr		r2, =(CHIP_MPCORE_VBASE + MPCORE_ICD_OFFSET)
1:
	yield				/* Let single-threaded TCG run other vCPUs */
	ldr		r1, [r2, #0x200]
	tst		r1, #(1 << GIC_CPU_CALL)
	beq		1b

	mov		r1, #0xff
	strb		r1, [r2, #(0xf10 + GIC_CPU_CALL)]
#endif

	mov		fp, #0			/* Clear frame pointer */
	ldr		r1, =cpu1_start
	ldr		r1, [r1]
	cmp		r0, #1
	bxeq		r1
#  if CONFIG_NCPUS > 2
	ldr		r1, =cpu2_start
	ldr		r1, [r1]
	cmp		r0, #2
	bxeq		r1
#  endif
#  if CONFIG_NCPUS > 3
	ldr		r1, =cpu3_start
	ldr		r1, [r1]
	cmp		r0, #3
	bxeq		r1
#  endif
#  if CONFIG_NCPUS > 4
	ldr		r1, =cpu4_start
	ldr		r1, [r1]
	cmp		r0, #4
	bxeq		r1
#  endif
#  if CONFIG_NCPUS > 5
	ldr		r1, =cpu5_start
	ldr		r1, [r1]
	cmp		r0, #5
	bxeq		r1
#  endif
#  if CONFIG_NCPUS > 6
	ldr		r1, =cpu6_start
	ldr		r1, [r1]
	cmp		r0, #6
	bxeq		r1
#  endif
#  if CONFIG_NCPUS > 7
	ldr		r1, =cpu7_start
	ldr		r1, [r1]
	cmp		r0, #7
	bxeq		r1
#  endif
#  if CONFIG_NCPUS > 8
#    error This logic needs to extended for CONFIG_NCPUS > 8
#  endif

__cpu0_start:

#endif /* CONFIG_NCPUS > 1 */

	/* Make sure that IRQs and FIQs are disabled */

#ifdef CONFIG_ARM_HAVE_EL2
	cpsid		if
#else
	mov		r0, #(PSR_MODE_SYS | PSR_I_BIT | PSR_F_BIT)
	msr		cpsr_c, r0
#endif /* CONFIG_ARM_HAVE_EL2 */

	/* Set up the stack pointer and clear the frame pointer. */

	ldr		sp, .Lstackpointer
	bic		sp, sp, #7		/* Get the stack pointer with 8-byte alignment */
	mov		fp, #0

#ifdef CONFIG_ARCH_HAVE_MMU
	/* The MMU and caches should be disabled */

	mrc		CP15_SCTLR(r0)
	bic		r0, r0, #(SCTLR_M | SCTLR_C)
	bic		r0, r0, #(SCTLR_I)
	mcr		CP15_SCTLR(r0)
	isb

	/* Clear the 16K level 1 page table */

	ldr		r5, .LCppgtable			/* r5=phys. page table */
#ifndef CONFIG_ARCH_ROMPGTABLE
	mov		r0, r5
	mov		r1, #0
	add		r2, r0, #PGTABLE_SIZE
.Lpgtableclear:
	str		r1, [r0], #4
	str		r1, [r0], #4
	str		r1, [r0], #4
	str		r1, [r0], #4
	teq		r0, r2
	bne		.Lpgtableclear

#ifdef ARMV7A_PGTABLE_MAPPING
	/* If the page table does not lie in the same address space as does the
	 * mapped RAM in either case.  So we will need to create a special
	 * mapping for the page table.
	 *
	 * Load information needed to map the page table.  After the ldmia, we
	 * will have
	 *
	 *   R1 = The aligned, physical base address of the page table
	 *   R2 = The aligned, virtual base address of the page table
	 *   R3 = The MMU flags to use with the .text space mapping
	 *   R5 = The physical address of the L1 page table (from above)
	 *
	 * The value in R1 could have been obtained by simply masking R5.
	 */

	adr		r0, .LCptinfo			/* Address of page table description */
	ldmia		r0, {r1, r2, r3}		/* Load the page table description */

	/* A single page is sufficient to map the page table */

	orr		r0, r1, r3			/* OR MMU flags into physical address */
	str		r0, [r5, r2, lsr #18]		/* Map using the virtual address as an index */
#endif

	/* Load information needed to map the .text region.  After the ldmia, we
	 * will have:
	 *
	 *   R1 = Aligned, physical address of the start of the .text region
	 *   R2 = Aligned, virtual address of the start of the .text region
	 *   R3 = MMU flags associated with the .txt region
	 *   R4 = The number of 1MB sections in the mapping
	 *   R5 = The physical address of the L1 page table (from above)
	 */

	adr		r0, .LCtextinfo			/* Address of text info */
	ldmia		r0, {r1, r2, r3, r4}		/* Load the text description */

#ifndef CONFIG_IDENTITY_TEXTMAP
	/* Create identity mapping for first MB of the .text section to support
	 * this start-up logic executing out of the physical address space.  This
	 * identity mapping will be removed by .Lvstart (see below).  Of course,
	 * we would only do this if the physical-virtual mapping is not already
	 * the identity mapping.
	 */

	orr		r0, r1, r3			/* OR MMU flags into physical address */
	str		r0, [r5, r1, lsr #18]		/* Identity mapping */
#endif

	/* Map the entire .text region.  We do this before enabling caches so
	 * we know that the data will be in place in the data cache.  We map the
	 * entire text region because we don't know which parts are needed for
	 * start-up.
	 *
	 * The page table base address is in R5.  Each 32-bit page table entry
	 * maps 1 MB of address space and is indexed by the lower 20 bits of
	 * the virtual address in R2
	 */

	add		r2, r5, r2, lsr #18		/* R2=Offset page table address */

	/* Now loop until each page table entry has been written for the .text
	 * region.
	 */

.Lpgtextloop:
	orr		r0, r1, r3			/* R0: OR MMU flags into physical address */
	subs		r4, r4, #1			/* R4: Decrement the section count */
	str		r0, [r2], #4			/* Save page table entry, increment page table address */
	add		r1, r1, #(1024*1024)		/* R1: Increment the physical address */
	bne		.Lpgtextloop			/* Loop while R4 is non-zero */

#if defined(CONFIG_BOOT_RUNFROMFLASH) && !defined(CONFIG_BOOT_SDRAM_DATA)
	/* If we are executing from FLASH, then we will need additional mappings for
	 * the primary RAM region that holds the .data, .bss, stack, and heap memory.
	 *
	 *   Here we expect to have:
	 *   r5 = Address of the base of the L1 table
	 *
	 * Load information needed to map the .text region.  After the ldmia, we
	 * will have:
	 *
	 *   R1 = Aligned, physical address of the start of the .text region
	 *   R2 = Aligned, virtual address of the start of the .text region
	 *   R3 = MMU flags associated with the .txt region
	 *   R4 = The number of 1MB sections in the mapping
	 *   R5 = The physical address of the L1 page table (from above)
	 */

	adr		r0, .LCraminfo			/* Address of primary RAM info */
	ldmia		r0, {r1, r2, r3, r4}		/* Load the primary RAM description */
	add		r2, r5, r2, lsr #18		/* R2=Offset page table address */

	/* Loop until each page table entry has been written for the primary RAM
	 * region.
	 */

.Lpgramloop:
	orr		r0, r1, r3			/* R0: OR MMU flags into physical address */
	subs		r4, r4, #1			/* R4: Decrement the section count */
	str		r0, [r2], #4			/* Save page table entry, increment page table address */
	add		r1, r1, #(1024*1024)		/* R1: Increment the physical address */
	bne		.Lpgramloop			/* Loop while R4 is non-zero */

#endif /* CONFIG_BOOT_RUNFROMFLASH && !CONFIG_BOOT_SDRAM_DATA */
#endif /* CONFIG_ARCH_ROMPGTABLE */
#endif /* CONFIG_ARCH_HAVE_MMU */

	/* The following logic will set up the ARMv7-A for normal operation.
	 *
	 * Here we expect to have:
	 *   r5 = Address of the base of the L1 table
	 */

	/* Invalidate caches and TLBs.
	 *
	 *   NOTE: "The ARMv7 Virtual Memory System Architecture (VMSA) does not
	 *   support a CP15 operation to invalidate the entire data cache. ...
	 *   In normal usage the only time the entire data cache has to be
	 *   invalidated is on reset."
	 *
	 * The instruction cache is virtually indexed and physically tagged but
	 * the data cache is physically indexed and physically tagged.  So it
	 * should not be an issue if the system comes up with a dirty Dcache;
	 * the ICache, however, must be invalidated.
	 */

	mov		r0, #0

#if __ARM_ARCH >= 7
	mcr		CP15_TPIDRPRW(r0)	/* Initialize percpu reg TPIDRPRW */
	mcr		CP15_TPIDRURW(r0)	/* Initialize percpu reg TPIDRURW */
	mcr		CP15_TPIDRURO(r0)	/* Initialize percpu reg TPIDRURO */
#endif
#ifdef CONFIG_ARM_HAVE_MPCORE
	mcr		CP15_TLBIALLIS(r0)	/* Invalidate the entire unified TLB */
	mcr		CP15_BPIALLIS(r0)	/* Invalidate entire branch prediction array */
	mcr		CP15_ICIALLUIS(r0)	/* Invalidate I-cache */
#else
#  ifdef CONFIG_ARCH_HAVE_MMU
	mcr		CP15_TLBIALL(r0,c7)	/* Invalidate the entire unified TLB */
	mcr		CP15_TLBIALL(r0,c6)
	mcr		CP15_TLBIALL(r0,c5)
#  endif
	mcr		CP15_BPIALL(r0)		/* Invalidate entire branch prediction array */
	mcr		CP15_ICIALLU(r0)	/* Invalidate I-cache */
#endif

#ifndef CONFIG_ARCH_HAVE_MMU
	mov		r1, CP15_CACHE_INVALIDATE
	bl		cp15_dcache_op_level
#endif

	isb

#ifdef CONFIG_ARCH_HAVE_MMU

	/* Load the page table address.
	 *
	 * NOTES:
	 * - Here we assume that the page table address is aligned to at least
	 *   least a 16KB boundary (bits 0-13 are zero).  No masking is provided
	 *   to protect against an unaligned page table address.
	 * - The ARMv7-A has two page table address registers, TTBR0 and 1.
	 *   Only TTBR0 is used in this implementation but both are initialized.
	 *
	 * Here we expect to have:
	 *   r0 = Zero
	 *   r5 = Address of the base of the L1 table
	 */

	orr		r1, r5, #(TTBR0_RGN_WBWA | TTBR0_IRGN0)	/* Select cache properties */
	mcr		CP15_TTBR0(r1)
	mcr		CP15_TTBR1(r1)

	/* Set the TTB control register (TTBCR) to indicate that we are using
	 * TTBR0.  r0 still holds the value of zero.
	 *
	 *   N   : 0=Selects TTBR0 and 16KB page table size indexed by VA[31:20]
	 *   PD0 : 0=Perform translation table walks using TTBR0
	 *   PD1 : 0=Perform translation table walks using TTBR1 (but it is disabled)
	 *   EAE : 0=Use 32-bit translation system
	 */

	mcr		CP15_TTBCR(r0)

	/* Enable the MMU and caches
	 * lr = Resume at .Lvstart with the MMU enabled
	 */

	ldr		lr, .LCvstart			/* Abs. virtual address */

	/* Configure the domain access register (see mmu.h).  Only domain 0 is
	 * supported and it uses the permissions in the TLB.
	 */

	mov		r0, #DACR_CLIENT(0)
	mcr		CP15_DACR(r0)			/* Set domain access register */

	/* Configure the system control register (see sctrl.h) */

	mrc		CP15_SCTLR(r0)			/* Get control register */

	/* Clear bits to reset values.  This is only necessary in situations like, for
	 * example, we get here via a bootloader and the control register is in some
	 * unknown state.
	 *
	 *   SCTLR_M    Bit 0:  Enable the MMU
	 *   SCTLR_A    Bit 1:  Strict alignment disabled (reset value)
	 *   SCTLR_C    Bit 2:  DCache disabled (reset value)
	 *
	 *   SCTLR_SW   Bit 10: SWP/SWPB not enabled (reset value)
	 *   SCTLR_I    Bit 12: ICache disabled (reset value)
	 *   SCTLR_V    Bit 13: Assume low vectors (reset value)
	 *   SCTLR_RR   Bit 14: The Cortex-A5 processor only supports a fixed random
	 *                      replacement strategy.
	 *   SCTLR_HA   Bit 17: Not supported by A5
	 *
	 *   SCTLR_EE   Bit 25: 0=Little endian (reset value).
	 *   SCTLR_TRE  Bit 28: No memory region remapping (reset value)
	 *   SCTLR_AFE  Bit 29: Full, legacy access permissions behavior (reset value).
	 *   SCTLR_TE   Bit 30: All exceptions handled in ARM state (reset value).
	 */

	bic		r0, r0, #(SCTLR_A  | SCTLR_C)
	bic		r0, r0, #(SCTLR_SW | SCTLR_I   | SCTLR_V   | SCTLR_RR | SCTLR_HA)
	bic		r0, r0, #(SCTLR_EE | SCTLR_TRE | SCTLR_AFE | SCTLR_TE)

#ifndef CONFIG_SMP
	/* Set bits to enable the MMU
	 *
	 *   SCTLR_M     Bit 0:  Enable the MMU
	 *   SCTLR_Z     Bit 11: Program flow prediction control always enabled on A5
	 */

	orr		r0, r0, #(SCTLR_M)
#endif

#ifndef CONFIG_ARCH_CORTEXA5
	orr		r0, r0, #(SCTLR_Z)
#endif

#ifndef CONFIG_ARCH_LOWVECTORS
	/* Position vectors to 0xffff0000 if so configured.
	 *
	 *   SCTLR_V    Bit 13: High vectors
	 */

	orr		r0, r0, #(SCTLR_V)
#endif

#if defined(CONFIG_ARM_CACHE_ROUND_ROBIN) && !defined(CONFIG_ARCH_CORTEXA5)
	/* Round Robin cache replacement
	 *
	 *   SCTLR_RR   Bit 14: The Cortex-A5 processor only supports a fixed random
	 *                      replacement strategy.
	 */

	orr		r0, r0, #(SCTLR_RR)
#endif

	/* In SMP configurations, the data cache will not be enabled until later
	 * after SMP cache coherency has been setup.
	 */

#if !defined(CONFIG_ARM_DCACHE_DISABLE) && !defined(CONFIG_SMP)
	/* Dcache enable
	 *
	 *   SCTLR_C    Bit 2:  DCache enable
	 */

	orr		r0, r0, #(SCTLR_C)
#endif

#if !defined(CONFIG_ARM_ICACHE_DISABLE) && !defined(CONFIG_SMP)
	/* Icache enable
	 *
	 *   SCTLR_I    Bit 12: ICache enable
	 */

	orr		r0, r0, #(SCTLR_I)
#endif

#ifdef CONFIG_ARM_ALIGNMENT_TRAP
	/* Alignment abort enable
	 *
	 *   SCTLR_A    Bit 1:  Strict alignment enabled
	 */

	orr		r0, r0, #(SCTLR_A)
#endif

#ifdef CONFIG_ENDIAN_BIG
	/* Big endian mode
	 *
	 *   SCTLR_EE       Bit 25: 1=Big endian.
	 */

	orr		r0, r0, #(SCTLR_EE)
#endif

#ifdef CONFIG_ARM_AFE_ENABLE
	/* AP[0:2] Permissions model
	 *
	 *   SCTLR_AFE  Bit 29: Full, legacy access permissions behavior (reset value).
	 *
	 * When AFE=1, the page table AP[0] is used as an access flag and AP[2:1]
	 * control.  When AFE=0, AP[2:0] control access permissions.
	 */

	orr		r0, r0, #(SCTLR_AFE)
#endif

	/* Then write the configured control register */

	mcr		CP15_SCTLR(r0)			/* Write control reg */
	isb
	.rept		12				/* Cortex A8 wants lots of NOPs here */
	nop
	.endr

#if !defined(CONFIG_ARCH_ROMPGTABLE) && !defined(CONFIG_IDENTITY_TEXTMAP)
	/* Remove the temporary mapping (if one was made). */

	ldr		r5, .LCvpgtable			/* r5=Virtual page table base address */
	ldr		r3, .LCptextbase		/* r0=Physical base address of .text section */
	mov		r0, #0				/* flags + base = 0 */
	str		r3, [r5, r3, lsr #18]		/* identity mapping */
#endif /* !CONFIG_ARCH_ROMPGTABLE && !CONFIG_IDENTITY_TEXTMAP */

	/* Set up the stack pointer and clear the frame pointer */

	ldr		sp, .Lstackpointer
	bic		sp, sp, #7			/* Get the stack pointer with 8-byte alignment */
	mov		fp, #0

#ifndef CONFIG_BOOT_SDRAM_DATA
	mov		r4, lr
	bl		arm_data_initialize
	mov		lr, r4
#endif

	/* And "jump" to .Lvstart in the newly mapped virtual address space */

	mov		pc, lr
#endif /* CONFIG_ARCH_HAVE_MMU */

/****************************************************************************
 * PC_Relative Data
 ****************************************************************************/

#ifdef CONFIG_ARCH_HAVE_MMU
	/* The physical base address of the page table */

	.type	.LCppgtable, %object
.LCppgtable:
	.long	PGTABLE_BASE_PADDR			/* Physical start of page table */
	.size	.LCppgtable, . -.LCppgtable

#ifdef ARMV7A_PGTABLE_MAPPING
	/* Page table region description.  The order of these fields must not
	 * change because the values are loaded using ldmia:
	 *
	 * 1) The aligned, physical base address of the page table
	 * 2) The aligned, virtual base address of the page table
	 * 3) The MMU flags to use with the .text space mapping
	 */

	.type	.LCptinfo, %object
.LCptinfo:
	.long	(PGTABLE_BASE_PADDR & 0xfff00000)	/* Physical base address */
	.long	(PGTABLE_BASE_VADDR & 0xfff00000)	/* Virtual base address */
	.long	MMU_MEMFLAGS				/* MMU flags for text section in RAM */
	.size	.LCptinfo, . -.LCptinfo
#endif

#ifndef CONFIG_ARCH_ROMPGTABLE
	/* Text region description.  The order of these fields must not change
	 * because the values are loaded using ldmia:
	 *
	 * 1) The aligned, physical base address of the .text section
	 * 2) The aligned, virtual base address of the .text section
	 * 3) The MMU flags to use with the .text space mapping
	 * 4) The number of 1MB sections in the .text region
	 *
	 * Values provided for NUTTX_TEXT_* must all be properly aligned to 1MB
	 * address boundaries
	 */

	.type	.LCtextinfo, %object
.LCtextinfo:
.LCptextbase:
	.long	NUTTX_TEXT_PADDR			/* Physical base address */
	.long	NUTTX_TEXT_VADDR			/* Virtual base address */
.LCtextflags:
#ifdef CONFIG_BOOT_RUNFROMFLASH
	.long	MMU_ROMFLAGS				/* MMU flags text section in FLASH/ROM */
#else
	.long	MMU_MEMFLAGS				/* MMU flags for text section in RAM */
#endif
	.long	(NUTTX_TEXT_SIZE >> 20)			/* Number of 1MB read-execute sections */
	.size	.LCtextinfo, . -.LCtextinfo

#ifdef CONFIG_BOOT_RUNFROMFLASH
	/* Primary RAM region description.  The order of these fields must not change
	 * because the values are loaded using ldmia:
	 *
	 * 1) The aligned, physical base address of the primary RAM section
	 * 2) The aligned, virtual base address of the primary RAM section
	 * 3) The MMU flags to use with the primary RAM space mapping
	 * 4) The number of 1MB sections in the primary RAM region
	 *
	 * Values provided for NUTTX_RAM_* must all be properly aligned to 1MB
	 * address boundaries
	 */

	.type	.LCraminfo, %object
.LCraminfo:
	.long	NUTTX_RAM_PADDR				/* Physical base address */
	.long	NUTTX_RAM_VADDR				/* Virtual base address */
	.long	MMU_MEMFLAGS				/* MMU flags for primary RAM section */
	.long	(NUTTX_RAM_SIZE >> 20)			/* Number of 1MB read-execute sections */
	.size	.LCraminfo, . -.LCraminfo

#endif /* CONFIG_BOOT_RUNFROMFLASH */
#endif /* CONFIG_ARCH_ROMPGTABLE */

	/* The virtual start address of the second phase boot logic */

	.type	.LCvstart, %object
.LCvstart:
	.long	.Lvstart
	.size	.LCvstart, . -.LCvstart
#endif /* CONFIG_ARCH_HAVE_MMU */

#ifndef CONFIG_ARCH_HAVE_MMU
#ifndef CONFIG_BOOT_SDRAM_DATA
	/* Initialize .bss and .data assume that RAM is ready to use. */
	bl		arm_data_initialize
#endif

#ifdef CONFIG_ARM_HAVE_EL2
	/* Check if we are in HYP mode, if so do EL2 boot */
	mrs		r0, CPSR
	and		r0, r0, #PSR_MODE_MASK
	cmp		r0, #PSR_MODE_HYP
	bne		.Lel1_boot

	adr		lr, .Lel1_boot
	b		__el2_boot
.Lel1_boot:
	/* Set up the stack pointer and clear the frame pointer. */
	ldr		sp, .Lstackpointer
	mov		fp, #0

	/* Set PL1 Vector table base register */
	ldr		r0, .Lsysvectorstart
	mcr		CP15_VBAR(r0)
#endif /* CONFIG_ARM_HAVE_EL2 */

	/* Flash ways are configured before enabling the caches. */

#ifdef CONFIG_BOOT_RUNFROMFLASH
	ldr		r0, =IMP_CSCTLR_INIT
	mcr		CP15_CSCTLR(r0)
#endif

	/* Configure the system control register (see sctrl.h) */

	mrc		CP15_SCTLR(r0)			/* Get control register */

	/* Clear bits to reset values.
	 *
	 *   SCTLR_M        Bit 0:  MPU enable bit
	 *   SCTLR_A        Bit 1:  Strict alignment disabled
	 *   SCTLR_C        Bit 2:  DCache disabled
	 *   SCTLR_CCP15BEN Bit 5:  CP15 barrier enable
	 *   SCTLR_B        Bit 7:  Should be zero on ARMv7R
	 *
	 *   SCTLR_SW       Bit 10: SWP/SWPB not enabled
	 *   SCTLR_I        Bit 12: ICache disabled
	 *   SCTLR_V        Bit 13: Assume low vectors
	 *   SCTLR_RR       Bit 14: Round-robin replacement strategy.
	 *
	 *   SCTLR_BR       Bit 17: Background Region bit
	 *   SCTLR_DZ       Bit 19: Divide by Zero fault enable bit
	 *   SCTLR_FI       Bit 21: Fast interrupts configuration enable bit
	 *
	 *   SCTLR_VE       Bit 24: Interrupt Vectors Enable bit
	 *   SCTLR_EE       Bit 25: 0=Little endian.
	 *   SCTLR_NMFI     Bit 27: Non-maskable FIQ (NMFI) support
	 *   SCTLR_TE       Bit 30: All exceptions handled in ARM state.
	 */

	bic		r0, r0, #(SCTLR_A  | SCTLR_C  | SCTLR_CCP15BEN | SCTLR_B)
	bic		r0, r0, #(SCTLR_SW | SCTLR_I  | SCTLR_V        | SCTLR_RR)
	bic		r0, r0, #(SCTLR_BR | SCTLR_DZ | SCTLR_FI)
	bic		r0, r0, #(SCTLR_VE | SCTLR_EE | SCTLR_NMFI     | SCTLR_TE)

	/* Set bits to enable the MPU */

#ifndef CONFIG_SMP
	orr		r0, r0, #(SCTLR_M)
#endif
#ifdef CONFIG_ARM_ALIGNMENT_TRAP
	orr		r0, r0, #(SCTLR_A)
#endif
#if !defined(CONFIG_ARM_DCACHE_DISABLE) && !defined(CONFIG_SMP)
	orr		r0, r0, #(SCTLR_C)
#endif
#if !defined(CONFIG_ARM_ICACHE_DISABLE) && !defined(CONFIG_SMP)
	orr		r0, r0, #(SCTLR_I)
#endif
#ifdef CONFIG_ARM_SCTLR_CCP15BEN
	orr		r0, r0, #(SCTLR_CCP15BEN)
#endif
#ifndef CONFIG_ARCH_LOWVECTORS
	orr		r0, r0, #(SCTLR_V)
#endif
#ifdef CONFIG_ARM_CACHE_ROUND_ROBIN
	orr		r0, r0, #(SCTLR_RR)
#endif
#ifdef CONFIG_ARM_BACKGROUND_REGION
	orr		r0, r0, #(SCTLR_BR)
#endif
#ifdef CONFIG_ARM_DIV0_FAULT
	orr		r0, r0, #(SCTLR_DZ)
#endif
#ifdef CONFIG_ARM_FAST_INTERRUPT
	orr		r0, r0, #(SCTLR_FI)
#endif
#ifdef CONFIG_ARM_IMPL_VECTORS
	orr		r0, r0, #(SCTLR_VE)
#endif
#ifdef CONFIG_ENDIAN_BIG
	orr		r0, r0, #(SCTLR_EE)
#endif
#ifdef CONFIG_ARM_NONMASKABLE_FIQ
	orr		r0, r0, #(SCTLR_NMFI)
#endif

	/* Then write the configured control register */

	mcr		CP15_SCTLR(r0)			/* Write control reg */
	isb
	.rept		12				/* Some CPUs want want lots of NOPs here */
	nop
	.endr

	/* Branch to .Lvstart for common boot finalization */

	b		.Lvstart

#endif /* !CONFIG_ARCH_HAVE_MMU */

	/* PC-relative literal holding the initial value of sp.
	 *
	 * Placed after every code path so that it is never fetched as an
	 * instruction:  the MMU path ends with "mov pc, lr" and the MPU path
	 * with "b .Lvstart", so neither can fall through here.  It must also
	 * stay close enough to the "ldr sp, .Lstackpointer" instructions above
	 * for the +-4KB PC-relative offset, and is kept before the .size
	 * directive so that __start's extent covers it, as GCC does for its
	 * own literal pools.
	 */

	.type	.Lstackpointer, %object
.Lstackpointer:
	.long	IDLE_STACK_TOP
	.size	.Lstackpointer, . -.Lstackpointer

	.size	__start, .-__start

/****************************************************************************
 * Name: .Lvstart
 ****************************************************************************/

/* The following is executed after the MMU has been enabled. This uses
 * absolute addresses; this is not position independent.
 */
	.align	5
	.local	.Lvstart
	.type	.Lvstart, %function

.Lvstart:
#if defined(CONFIG_ARCH_TRUSTZONE_SECURE) && !defined(CONFIG_ARM_HAVE_EL3_MONITOR)
	/* Perform init the secure monitor runtime. As the following arm_boot may
	 * using smc to perform psci related func, so the secure monitor init
	 * procedure should be placed before arm_boot
	 */

	bl		arm_sm_init
#endif

	/* Initialize FIQ mode stack pointer (sp_fiq) so that the FIQ handler
	 * does not need to reload it on every entry.  sp_fiq is banked and
	 * will not be modified by code running in other modes.
	 *
	 * UP: use g_fiqstackalloc + stack size (single shared FIQ stack).
	 * SMP: use the per-CPU setfiqstack macro from chip.h.
	 */

#if defined(CONFIG_ARCH_HIPRI_INTERRUPT) && CONFIG_ARCH_INTERRUPTSTACK > 7
	cps		#PSR_MODE_FIQ
#  ifdef CONFIG_UP
	ldr		sp, =(g_fiqstackalloc + (CONFIG_ARCH_INTERRUPTSTACK & ~7))
#  else
	setfiqstack	r0, r1
#  endif
	cps		#PSR_MODE_SYS
#endif

	/* Complete boot sequence: early init, platform init, nx_start.
	 * arm_boot_primary() does not return.
	 */

	bl		arm_boot_primary
	.size	.Lvstart, .-.Lvstart

/***************************************************************************
 * Name: arm_data_initialize
 ***************************************************************************/

	.weak	arm_data_initialize
	.type	arm_data_initialize, #function

arm_data_initialize:

	/* Zero BSS */

#ifndef CONFIG_ARCH_SKIP_ZERO_BSS
	adr		r0, .Linitparms
	ldmia		r0, {r0, r1}

	mov		r2, #0
1:
	cmp		r0, r1				/* Clear up to _bss_end_ */
	strcc		r2, [r0], #4
	bcc		1b
#endif

#ifdef CONFIG_BOOT_RUNFROMFLASH
	/* If the .data section is in a separate, uninitialized address space,
	 * then we will also need to copy the initial values of the .data
	 * section from the .text region into that .data region.  This would
	 * be the case if we are executing from FLASH and the .data section
	 * lies in a different physical address region OR if we are support
	 * on-demand paging and the .data section lies in a different virtual
	 * address region.
	 */

	adr		r3, .Ldatainit
	ldmia		r3, {r0, r1, r2}

2:
	ldr		r3, [r0], #4
	str		r3, [r1], #4
	cmp		r1, r2
	blt		2b
#endif

#ifdef CONFIG_ARCH_RAMFUNCS
	/* Copy any necessary code sections from FLASH to RAM.  The correct
	 * destination in SRAM is given by _sramfuncs and _eramfuncs.  The
	 * temporary location is in flash after the data initialization code
	 * at _framfuncs
	 */

	adr		r3, .Lfuncinit
	ldmia		r3, {r0, r1, r2}

3:
	ldr		r3, [r0], #4
	str		r3, [r1], #4
	cmp		r1, r2
	blt		3b

#ifndef CONFIG_ARM_DCACHE_DISABLE
	/* Flush the copied RAM functions into physical RAM so that will
	 * be available when fetched into the I-Cache.
	 *
	 * Note that this is a branch, not a call and so will return
	 * directly to the caller without returning here.
	 */

	adr		r3, .Lramfuncs
	ldmia		r3, {r0, r1}
	ldr		r3, =up_clean_dcache
	bx		r3
#endif /* CONFIG_ARM_DCACHE_DISABLE */
#endif /* CONFIG_ARCH_RAMFUNCS */

	/* Return to the caller */

	bx		lr

	.size	arm_data_initialize, . - arm_data_initialize

/***************************************************************************
 * Name: __el2_boot
 * Desc: Setup EL2 and switch to EL1 via eret
 *        Caller must set lr to the EL1 entry point before branching here.
 ***************************************************************************/

#ifdef CONFIG_ARM_HAVE_EL2
	.global	__el2_boot
	.type	__el2_boot, #function

__el2_boot:
	/* Save the EL1 entry point (passed in lr by caller) */
	mov		r4, lr

	/* Set Hyp/PL2 Vector table base register */
	ldr		r0, .Lhypvectorstart
	mcr		CP15_HVBAR(r0)

	/* Initialize Hyp system control register */
	bl		hsctlr_initialize

	ldr		r0, =HACTLR_INIT
	mcr		CP15_HACTLR(r0)	/* Enable EL1 access all IMP DEFINED registers */

	/* Platform hook for highest EL */
	bl		arm_el_init

	/* Switch to PL1 SYS with all exceptions masked */
	mov		r0, #(PSR_MODE_SYS | PSR_I_BIT | PSR_F_BIT | PSR_A_BIT)
	msr		spsr_hyp, r0

	mov		r0, r4
	msr		elr_hyp, r0
	dsb
	isb
	eret
	.size	__el2_boot, . - __el2_boot
#endif /* CONFIG_ARM_HAVE_EL2 */

/***************************************************************************
 * Name: hsctlr_initialize
 ***************************************************************************/

#ifdef CONFIG_ARM_HAVE_EL2
	.global	hsctlr_initialize
	.type	hsctlr_initialize, #function

hsctlr_initialize:

#if !defined(CONFIG_ARCH_HAVE_MMU) && defined(CONFIG_BOOT_RUNFROMFLASH)
	/* Configure cache way allocation before enabling the caches. */

	ldr   r0, =IMP_CSCTLR_INIT
	mcr   CP15_CSCTLR(r0)
#endif

	mrc		CP15_HSCTLR(r0)		/* Get Hyp System Control Register */

#if !defined(CONFIG_ARM_DCACHE_DISABLE)
	orr		r0, r0, #(SCTLR_C)
#endif

#if !defined(CONFIG_ARM_ICACHE_DISABLE)
	orr		r0, r0, #(SCTLR_I)
#endif

	mcr		CP15_HSCTLR(r0)		/* Write Hyp System Control Register */

	bx		lr
#endif /* CONFIG_ARM_HAVE_EL2 */

/***************************************************************************
 * Text-section constants
 ***************************************************************************/

	/* Text-section constants:
	 *
	 *   _sbss is the start of the BSS region (see linker script)
	 *   _ebss is the end of the BSS region (see linker script)
	 *
	 * Typical Configuration:
	 * The idle task stack usually starts at the end of BSS and is of size
	 * CONFIG_IDLETHREAD_STACKSIZE.  The heap continues from there until the
	 * end of memory.  See g_idle_topstack below.
	 *
	 * In the case where CONFIG_BOOT_SDRAM_DATA is defined, the IDLE stack is
	 * in ISRAM, but the heap is in SDRAM beginning at _ebss and extending
	 * to the end of SDRAM.
	 */

#if defined(CONFIG_ARCH_HAVE_MMU) && !defined(CONFIG_ARCH_ROMPGTABLE)
	/* The virtual base address of the page table */

	.type	.LCvpgtable, %object
.LCvpgtable:
	.long	PGTABLE_BASE_VADDR			/* Virtual start of page table */
	.size	.LCvpgtable, . -.LCvpgtable

#endif /* CONFIG_ARCH_HAVE_MMU && !CONFIG_ARCH_ROMPGTABLE*/

#ifndef CONFIG_ARCH_SKIP_ZERO_BSS
	.type	.Linitparms, %object
.Linitparms:
	.long	_sbss
	.long	_ebss
	.size	.Linitparms, . -.Linitparms
#endif

#ifdef CONFIG_ARM_HAVE_EL2
	.type	.Lhypvectorstart, %object
.Lhypvectorstart:
	.long	_hyp_vector_start
	.size	.Lhypvectorstart, . -.Lhypvectorstart

	.type	.Lsysvectorstart, %object
.Lsysvectorstart:
	.long	_vector_start
	.size	.Lsysvectorstart, . -.Lsysvectorstart
#endif

#ifdef CONFIG_BOOT_RUNFROMFLASH
	.type	.Ldatainit, %object
.Ldatainit:
	.long	_eronly					/* Where .data defaults are stored in FLASH */
	.long	_sdata					/* Where .data needs to reside in SDRAM */
	.long	_edata
	.size	.Ldatainit, . -.Ldatainit
#endif

#ifdef CONFIG_ARCH_RAMFUNCS
	.type	.Lfuncinit, %object
.Lfuncinit:
	.long	_framfuncs				/* Where RAM functions are stored in FLASH */
.Lramfuncs:
	.long	_sramfuncs				/* Where RAM functions needs to reside in RAM */
	.long	_eramfuncs
	.size	.Lfuncinit, . -.Lfuncinit
#endif

/***************************************************************************
 * Data section variables
 ***************************************************************************/

	/* This global variable is unsigned long g_idle_topstack and is
	 * exported from here only because of its coupling to .Lstackpointer
	 * above.
	 */

	.section	.rodata, "a"
	.align	4
	.globl	g_idle_topstack
	.type	g_idle_topstack, object

g_idle_topstack:

	.long	IDLE_STACK_TOP
	.size	g_idle_topstack, .-g_idle_topstack
	.end

#endif /* !CONFIG_LEGACY_PAGING || !CONFIG_ARCH_HAVE_MMU */
