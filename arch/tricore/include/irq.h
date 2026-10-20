/****************************************************************************
 * arch/tricore/include/irq.h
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

/* This file should never be included directly but, rather, only indirectly
 * through nuttx/irq.h
 */

#ifndef __ARCH_TRICORE_INCLUDE_IRQ_H
#define __ARCH_TRICORE_INCLUDE_IRQ_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <sys/types.h>
#ifndef __ASSEMBLY__
#  include <stdbool.h>
#  include <syscall.h>
#endif

/* arch/arch.h must precede percpu.h so that up_this_cpu_var is defined
 * before this_cpu_var() references it (needed for asm goto constraints).
 */

#include <arch/arch.h>

/* Include chip-specific IRQ definitions (including IRQ numbers) */

#include <arch/chip/irq.h>

/****************************************************************************
 * Pre-processor Prototypes
 ****************************************************************************/

#ifndef CONFIG_SYS_NNEST
#  define CONFIG_SYS_NNEST 2
#endif

/* Upper CSA */

#define REG_UPCXI           0
#define REG_PSW             1
#define REG_A10             2
#define REG_UA11            3
#define REG_D8              4
#define REG_D9              5
#define REG_D10             6
#define REG_D11             7
#define REG_A12             8
#define REG_A13             9
#define REG_A14             10
#define REG_A15             11
#define REG_D12             12
#define REG_D13             13
#define REG_D14             14
#define REG_D15             15

/* Lower CSA */

#define REG_LPCXI           0
#define REG_LA11            1
#define REG_A2              2
#define REG_A3              3
#define REG_D0              4
#define REG_D1              5
#define REG_D2              6
#define REG_D3              7
#define REG_A4              8
#define REG_A5              9
#define REG_A6              10
#define REG_A7              11
#define REG_D4              12
#define REG_D5              13
#define REG_D6              14
#define REG_D7              15

#define REG_RA              REG_UA11
#define REG_SP              REG_A10
#define REG_UPC             REG_UA11
#define REG_LPC             REG_LA11

#define TC_CONTEXT_REGS     (16)
#define TC_CONTEXT_SIZE     (4 * TC_CONTEXT_REGS)
#define TC_CONTEXT_ALIGNED(addr) \
  (((uintptr_t)(addr) & (TC_CONTEXT_SIZE - 1)) == 0)

#define XCPTCONTEXT_REGS    (TC_CONTEXT_REGS * 2)
#define XCPTCONTEXT_SIZE    (sizeof(void *) * XCPTCONTEXT_REGS)

#define FCD_RESERVE_SIZE    (TC_CONTEXT_SIZE * 4)

/* PSW: Program Status Word Register */

#define PSW_CDE             (1 << 7) /* Bits 7: Call Depth Count Enable */
#define PSW_GW              (1 << 8) /* Bits 8: Global address register write permission */
#define PSW_IS              (1 << 9) /* Bits 9: Interrupt Stack Control */
#define PSW_IO              (10)     /* Bits 10-11: Access Privilege Level Control (I/O Privilege) */
#  define PSW_MODE_MASK     (3 << PSW_IO)
#  define PSW_IO_USER0      (0 << PSW_IO)
#  define PSW_IO_USER1      (1 << PSW_IO)
#  define PSW_IO_SUPERVISOR (2 << PSW_IO)
#define PSW_STATUS_BITS     (31 << 27) /* Bits 27-31: Execution Effect Status Bits */

#define PSW_PRS_KERNEL_SET  (0)
#define PSW_PRS_USER_SET    (1)

#ifdef CONFIG_LIB_SYSCALL
#  define up_addrenv_is_kernel() \
     ((tricore_mfcr(CPU_PSW) & PSW_MODE_MASK) == PSW_IO_SUPERVISOR)
#endif

#ifdef CONFIG_ARCH_HAVE_PPRS
  #define PSW_PRS_MASK                           (0)
  #define PSW_PRS_USER                           (0)
  #define tricore_change_pprs(tcb, val)          (tcb)->xcp.pprs = (val)
  #define tricore_load_pprs(tcb)                 (tcb)->xcp.pprs
  #define tricore_restore_pprs(tcb)              tricore_mtcr(CPU_PPRS, (tcb)->xcp.pprs)
  #define tricore_store_pprs(tcb)                (tcb)->xcp.pprs = tricore_mfcr(CPU_PPRS)
  #define tricore_syscall_load_pprs(tcb ,index)  (tcb)->xcp.syscall_pprs[index]
  #define tricore_syscall_store_pprs(tcb ,index) (tcb)->xcp.syscall_pprs[index] = tricore_mfcr(CPU_PPRS)
  #define tricore_sig_change_pprs(tcb ,val)      (tcb)->xcp.saved_pprs = (val)
  #define tricore_sig_load_pprs(tcb)             (tcb)->xcp.saved_pprs
  #define tricore_pprs_to_prs(pprs)              (((pprs & 3) << 12) | ((pprs & 4) << 13))
  #define tricore_prs_to_pprs(prs)               (((prs >> 12) & 3) | ((prs >> 13) & 4))
#else
  #define PSW_PRS_MASK                           (3 << 12) | (1 << 15)
  #define PSW_PRS_USER                           (((PSW_PRS_USER_SET & 3) << 12) | ((PSW_PRS_USER_SET & 4) << 13))
  #define tricore_change_pprs(tcb, val)          do { } while (0)
  #define tricore_load_pprs(tcb)                 (0)
  #define tricore_restore_pprs(tcb)              do { } while (0)
  #define tricore_store_pprs(tcb)                do { } while (0)
  #define tricore_syscall_load_pprs(tcb ,index)  (0)
  #define tricore_syscall_store_pprs(tcb ,index) do { } while (0)
  #define tricore_sig_change_pprs(tcb ,val)      do { } while (0)
  #define tricore_sig_load_pprs(tcb)             (0)
  #define tricore_pprs_to_prs(pprs)              (0)
  #define tricore_prs_to_pprs(prs)               (0)
#endif

/* PCXI: Previous Context Information and Pointer Register */

#define PCXI_UL             (1 << 20) /* Bits 20: Upper or Lower Context Tag */
#define PCXI_PIE            (1 << 21) /* Bits 21: Previous Interrupt Enable */

/* FCX: Free CSA List Head Pointer Register */

#define FCX_FCXO            (0)       /* Bits 0-15: FCX Offset Address */
#define FCX_FCXS            (16)      /* Bits 16-19: FCX Segment Address */
#define FCX_FCXO_MASK       (0xffff << FCX_FCXO)
#define FCX_FCXS_MASK       (0xf    << FCX_FCXS)
#define FCX_FREE            (FCX_FCXS_MASK | FCX_FCXO_MASK) /* Free CSA manipulation */

#define TRICORE_SRCNUM_PER_GPSR 8
#define TRICORE_SRC_SPACING     4

#define TRICORE_SRC2IRQ(src) \
  (((uintptr_t)(src) - TRICORE_SRC_BASEADDR) / TRICORE_SRC_SPACING)
#define TRICORE_IRQ2SRC(irq) \
  (TRICORE_SRC_BASEADDR + (irq) * TRICORE_SRC_SPACING)
#define TRICORE_GPSR2IRQ(src_cpu, dest_cpu) \
  TRICORE_SRC2IRQ(TRICORE_SRC_GPSR0_SR0 + \
                  (src_cpu) * TRICORE_SRCNUM_PER_GPSR * TRICORE_SRC_SPACING + \
                  (dest_cpu) * TRICORE_SRC_SPACING)

#ifdef CONFIG_ARCH_IRQPRIO
#  define TRICORE_SCHEDIRQ TRICORE_GPSR2IRQ(up_this_cpu(), up_this_cpu())
#endif

/* CPUCALL uses GPSR{cpu}_SR7 instead of GPSR7_SR{cpu} so that it works
 * on all TC4XX variants (TC48X/TC4ZX do not have GPSR7).
 */

#define TRICORE_CPUCALL_SRC(cpu) \
  (TRICORE_SRC_GPSR0_SR0 + (cpu) * TRICORE_SRCNUM_PER_GPSR * \
   TRICORE_SRC_SPACING + 7 * TRICORE_SRC_SPACING)
#define TRICORE_CPUCALL_IRQNUM(cpu) \
  TRICORE_SRC2IRQ(TRICORE_CPUCALL_SRC(cpu))

/* TriCore interrupt priority range, higher value means higher priority. */

#ifdef CONFIG_ARCH_HIPRI_INTERRUPT
  #define TRICORE_IRQ_DISABLE_PRIORITY CONFIG_ARCH_IRQ_DISABLE_PRIORITY
#endif

#define TRICORE_IRQ_MIN_PRIORITY 1
#define TRICORE_IRQ_MAX_PRIORITY CONFIG_ARCH_IRQ_MAX_PRIORITY

/* ICR (Interrupt Control Register) bit definitions.
 *   [7:0]   CCPN  - Current CPU Priority Number
 *   [15]    IE    - Interrupt Enable (global)
 *   [23:16] PIPN  - Previous Interrupt Priority Number
 */

#define ICR_CCPN_SHIFT  0
#define ICR_CCPN_MASK   (0xffu << ICR_CCPN_SHIFT)
#define ICR_IE          (1u << 15)
#define ICR_PIPN_SHIFT  16
#define ICR_PIPN_MASK   (0xffu << ICR_PIPN_SHIFT)

/* For use with EABI and floating point, the stack must be aligned to 8-byte
 * addresses.
 */

#define STACKFRAME_ALIGN  TC_CONTEXT_SIZE

/* FPU registers */

#ifdef CONFIG_ARCH_TC1V6
#  define FPU_SYNC_TRAP_REG  0xA000
#  define FPU_ASYNC_TRAP_REG 0xA000
#else
#  define FPU_SYNC_TRAP_REG  0xA030
#  define FPU_ASYNC_TRAP_REG 0xA000
#endif
#define FPU_TRAP_FZE_SHIFT   20
#define FPU_TRAP_TCL_SHIFT   1

/* tls_info */

#define up_tls_info()  ((struct tls_info_s *)read_sysreg(a8) - 1)

#ifndef __ASSEMBLY__

#ifdef __cplusplus
#define EXTERN extern "C"
extern "C"
{
#else
#define EXTERN extern
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct xcptcontext
{
#ifndef CONFIG_DISABLE_SIGNALS
  /* These are saved copies of the context used during
   * signal processing.
   */

  uintptr_t *saved_regs;
#endif

  /* Register save area with XCPTCONTEXT_SIZE, only valid when:
   * 1.The task isn't running or
   * 2.The task is interrupted
   * otherwise task is running, and regs contain the stale value.
   */

  uintptr_t *regs;

#if defined(CONFIG_LIB_SYSCALL) || defined(CONFIG_LIB_PPCCALL)
  /* The following array holds information needed to return from each nested
   * system call.
   */

  int nsyscalls;
  uintptr_t *syscall_regs[CONFIG_SYS_NNEST];
#ifdef CONFIG_ARCH_HAVE_PPRS
  uint32_t syscall_pprs[CONFIG_SYS_NNEST];
#endif
#endif

#ifdef CONFIG_BUILD_PROTECTED
  /* This is the saved address to use when returning from a user-space
   * signal handler.
   */

  uint32_t sigreturn;

#endif

#ifdef CONFIG_ARCH_HAVE_PPRS
  uint32_t pprs;
  uint32_t saved_pprs;
#endif
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: up_cpu_index
 *
 * Description:
 *   Return the real core number regardless CONFIG_SMP setting
 *
 ****************************************************************************/

#ifdef CONFIG_ARCH_HAVE_MULTICPU
noinstrument_function
static inline_function int up_cpu_index(void)
{
  /* Register CPU_CORE_ID[2:0] holds cpu number. */

  return tricore_mfcr(CPU_CORE_ID) & 0x7;
}
#endif /* CONFIG_ARCH_HAVE_MULTICPU */

/****************************************************************************
 * Name: up_irq_enable
 *
 * Description:
 *   Enable interrupts globally.
 *
 ****************************************************************************/

void up_irq_enable(void);

/****************************************************************************
 * Inline functions
 ****************************************************************************/

/* Return program counter */

noinstrument_function static inline_function uintptr_t up_getpc(void)
{
  return (uintptr_t)tricore_mfcr(CPU_PC);
}

noinstrument_function static inline_function uintptr_t up_getsp(void)
{
#ifdef CONFIG_TRICORE_TOOLCHAIN_TASKING
  return (uintptr_t)__get_sp();
#else
  return (uintptr_t)__builtin_frame_address(0);
#endif
}

/****************************************************************************
 * Name: up_irq_save
 *
 * Description:
 *   Disable interrupts and return the previous interrupt state.
 *
 *   When CONFIG_ARCH_HIPRI_INTERRUPT is enabled, this raises ICR.CCPN
 *   to TRICORE_IRQ_DISABLE_PRIORITY so that high-priority interrupts
 *   (SRPN > TRICORE_IRQ_DISABLE_PRIORITY) remain unmasked. up_irq_save
 *   only raises CCPN, up_irq_restore only lowers it. This prevents the
 *   masking level from being accidentally lowered.
 *
 *   Otherwise, uses the hardware disable instruction (ICR.IE = 0)
 *   for minimal overhead.
 *
 ****************************************************************************/

noinstrument_function static inline_function irqstate_t up_irq_save(void)
{
  irqstate_t flags;

#ifdef CONFIG_ARCH_HIPRI_INTERRUPT
  uint32_t icr = tricore_mfcr(CPU_ICR);

  flags = icr & ICR_CCPN_MASK;

  if (TRICORE_IRQ_DISABLE_PRIORITY > flags)
    {
      icr = (icr & ~ICR_CCPN_MASK) |
            (TRICORE_IRQ_DISABLE_PRIORITY << ICR_CCPN_SHIFT);
      tricore_mtcr(CPU_ICR, icr);
      UP_ISB();
    }
#elif defined(CONFIG_TRICORE_TOOLCHAIN_TASKING)
  flags = __disable_and_save();
#else
  __asm__ __volatile__ ("disable %0" : "=d"(flags) :: "memory");
#endif

  return flags;
}

/****************************************************************************
 * Name: up_irq_restore
 *
 * Description:
 *   Restore the previous interrupt state saved by up_irq_save().
 *
 *   When CONFIG_ARCH_HIPRI_INTERRUPT is enabled, restores ICR.CCPN.
 *   Otherwise, restores ICR.IE via the hardware restore instruction.
 *
 ****************************************************************************/

noinstrument_function static inline_function
void up_irq_restore(irqstate_t flags)
{
#ifdef CONFIG_ARCH_HIPRI_INTERRUPT
  uint32_t icr = tricore_mfcr(CPU_ICR);

  if (flags < (icr & ICR_CCPN_MASK))
    {
      icr = (icr & ~ICR_CCPN_MASK) |
            ((flags & ICR_CCPN_MASK) << ICR_CCPN_SHIFT);
      tricore_mtcr(CPU_ICR, icr);
      UP_ISB();
    }
#elif defined(CONFIG_TRICORE_TOOLCHAIN_TASKING)
  __restore(flags);
#else
  __asm__ __volatile__ ("restore %0" :: "d"(flags) : "memory");
#endif
}

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_interrupt_context
 *
 * Description:
 *   Return true is we are currently executing in the interrupt
 *   handler context.  Uses the hardware PSW.IS bit which is
 *   automatically set to 1 on interrupt entry and restored via RFE.
 *
 ****************************************************************************/

noinstrument_function
static inline_function bool up_interrupt_context(void)
{
  return (tricore_mfcr(CPU_PSW) & PSW_IS) != 0;
}

/****************************************************************************
 * Name: up_switch_context
 ****************************************************************************/

#define up_switch_context(tcb, rtcb)                              \
  do {                                                            \
    if (!up_interrupt_context())                                  \
      {                                                           \
        if ((rtcb) == NULL)                                       \
          {                                                       \
            sys_call0(SYS_restore_context);                       \
          }                                                       \
        else                                                      \
          {                                                       \
            sys_call0(SYS_switch_context);                        \
          }                                                       \
      }                                                           \
  } while (0)

/****************************************************************************
 * Name: up_getusrsp
 ****************************************************************************/

static inline_function uintptr_t up_getusrsp(void *regs)
{
  return regs ? ((uintptr_t *)regs)[REG_SP] : 0;
}

/****************************************************************************
 * Name: up_getusrpc
 ****************************************************************************/

#define up_getusrpc(regs) \
    (((uint32_t *)((regs) ? (regs) : running_regs()))[REG_UPC])

#undef EXTERN
#ifdef __cplusplus
}
#endif
#endif /* __ASSEMBLY__ */

/* Undefines the iLLD aliases for C++ standard library or other C++ apps
 * which use the aliases as function names, global variable names, typedef
 * or using names etc.
 *
 * This comes last of this file because the aliases are used above, so
 * DO NOT move this part above!
 *
 * The list is the union over the IfxCpu_Intrinsics*.h, a new alias which
 * doesn't hit this issue doesn't need to be added here.
 */

#ifdef __cplusplus
#  undef __abs
#  undef __absb
#  undef __absdif
#  undef __absf
#  undef __absh
#  undef __abss
#  undef __abssh
#  undef __abs_stdreal
#  undef __adds
#  undef __addsu
#  undef __bisr
#  undef __cacheai
#  undef __cacheawi
#  undef __cacheawi_bo_post_inc
#  undef __cacheiwi
#  undef __checkrange
#  undef __checkrangef
#  undef __checkrangeX
#  undef __clo
#  undef __cls
#  undef __clssf
#  undef __clz
#  undef __cmpAndSwap
#  undef __crc32
#  undef __debug
#  undef __disable
#  undef __disable_and_save
#  undef __dsync
#  undef __enable
#  undef __extr
#  undef __extractbyte1
#  undef __extractbyte2
#  undef __extractbyte3
#  undef __extractbyte4
#  undef __extracthw1
#  undef __extracthw2
#  undef __extractubyte1
#  undef __extractubyte2
#  undef __extractubyte3
#  undef __extractubyte4
#  undef __extractuhw1
#  undef __extractuhw2
#  undef __extru
#  undef __fabs
#  undef __fabsf
#  undef __fixpoint_to_float32
#  undef __float_to_fract
#  undef __float_to_sfract
#  undef __fract_to_float
#  undef __fract_to_sfract
#  undef __geqf
#  undef __getA11
#  undef __getbit
#  undef __getbyte1
#  undef __getbyte2
#  undef __getbyte3
#  undef __getbyte4
#  undef __getDataParamRet
#  undef __getfract
#  undef __gethw1
#  undef __gethw2
#  undef __getubyte1
#  undef __getubyte2
#  undef __getubyte3
#  undef __getubyte4
#  undef __getuhw1
#  undef __getuhw2
#  undef __imaskldmst
#  undef __initpackb
#  undef __initpackbl
#  undef __initpackhw
#  undef __initpackhwl
#  undef __initupackb
#  undef __initupackhw
#  undef __ins
#  undef __insert
#  undef __insertbyte1
#  undef __insertbyte2
#  undef __insertbyte3
#  undef __insertbyte4
#  undef __inserthw1
#  undef __inserthw2
#  undef __insertubyte1
#  undef __insertubyte2
#  undef __insertubyte3
#  undef __insertubyte4
#  undef __insertuhw1
#  undef __insertuhw2
#  undef __insn
#  undef __isync
#  undef __jump_and_link
#  undef __jumpBackToLink
#  undef __jumpToFunction
#  undef __jumpToFunctionWithLink
#  undef __ldmst
#  undef __ldmstAsm
#  undef __ldmstC
#  undef __leqf
#  undef __mac_r_sf
#  undef __mac_sf
#  undef __max
#  undef __maxf
#  undef __maxs
#  undef __max_stdreal
#  undef __maxu
#  undef __maxX
#  undef __mem_barrier
#  undef __mfcr
#  undef __min
#  undef __minb
#  undef __minbu
#  undef __minf
#  undef __minh
#  undef __minhu
#  undef __mins
#  undef __min_stdreal
#  undef __minu
#  undef __minX
#  undef __moveToAddrParam0
#  undef __moveToDataParam0
#  undef __moveToDataParamRet
#  undef __mtcr
#  undef __mtcr_no_isync
#  undef __mulfractfract
#  undef __mulfractlong
#  undef __mulsc
#  undef __neqf
#  undef __non_return_call
#  undef __nop
#  undef __nops
#  undef __nops1000
#  undef __parity
#  undef __popcnt
#  undef __putbit
#  undef __restore
#  undef __rol
#  undef __ror
#  undef __round16
#  undef __roundf
#  undef __rslcx
#  undef __s16_to_sfract
#  undef __satb
#  undef __satbu
#  undef __sath
#  undef __sathu
#  undef __saturate
#  undef __saturatef
#  undef __saturate_stdreal
#  undef __saturateu
#  undef __saturateX
#  undef __setA11
#  undef ___setareg
#  undef __setareg
#  undef __setbyte1
#  undef __setbyte2
#  undef __setbyte3
#  undef __setbyte4
#  undef __sethw1
#  undef __sethw2
#  undef __setStackPointer
#  undef __setubyte1
#  undef __setubyte2
#  undef __setubyte3
#  undef __setubyte4
#  undef __setuhw1
#  undef __setuhw2
#  undef __sfract_to_s16
#  undef __sfract_to_u16
#  undef __shaaccum
#  undef __shafracts
#  undef __shasfracts
#  undef __sqrf
#  undef __sqrtf
#  undef __stopPerfCounters
#  undef __subs
#  undef __subsu
#  undef __svlcx
#  undef __swap
#  undef __syscall
#  undef __tric_syscall
#  undef __u16_to_sfract
#endif

#endif /* __ARCH_TRICORE_INCLUDE_IRQ_H */
