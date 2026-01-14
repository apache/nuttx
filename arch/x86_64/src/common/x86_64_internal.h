/****************************************************************************
 * arch/x86_64/src/common/x86_64_internal.h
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

#ifndef __ARCH_X86_64_SRC_COMMON_UP_INTERNAL_H
#define __ARCH_X86_64_SRC_COMMON_UP_INTERNAL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/irq.h>

#ifndef __ASSEMBLY__
#  include <nuttx/compiler.h>
#  include <nuttx/sched.h>
#  include <stdint.h>
#  include <arch/io.h>
#  include <arch/irq.h>
#  include <arch/multiboot2.h>
#  include <tls/tls.h>
#  include <threads.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Bring-up debug configurations.  These are here (vs defconfig) because
 * these should only be controlled during low level board bring-up and not
 * part of normal platform configuration.
 */

#undef  CONFIG_SUPPRESS_INTERRUPTS    /* DEFINED: Do not enable interrupts */
#undef  CONFIG_SUPPRESS_TIMER_INTS    /* DEFINED: No timer */
#undef  CONFIG_SUPPRESS_SERIAL_INTS   /* DEFINED: Console will poll */
#undef  CONFIG_SUPPRESS_UART_CONFIG   /* DEFINED: Do not reconfig UART */

/* Determine which (if any) console driver to use.  If a console is enabled
 * and no other console device is specified, then a serial console is
 * assumed.
 */

#if !defined(CONFIG_DEV_CONSOLE)
#  undef  USE_SERIALDRIVER
#  undef  USE_EARLYSERIALINIT
#  undef  CONFIG_DEV_LOWCONSOLE
#  undef  CONFIG_RAMLOG_CONSOLE
#else
#  if defined(CONFIG_RAMLOG_CONSOLE)
#    undef  USE_SERIALDRIVER
#    undef  USE_EARLYSERIALINIT
#    undef  CONFIG_DEV_LOWCONSOLE
#  elif defined(CONFIG_16550_UART) && \
        !defined(CONFIG_16550_NO_SERIAL_CONSOLE)
#    define USE_SERIALDRIVER 1
#    define USE_EARLYSERIALINIT 1
#  elif defined(CONFIG_16550_PCI_UART) && \
        !defined(CONFIG_16550_PCI_NO_SERIAL_CONSOLE)
#    define USE_SERIALDRIVER 1
#    undef  USE_EARLYSERIALINIT
#  endif
#endif

/* If some other device is used as the console, then the serial driver may
 * still be needed.  Let's assume that if the upper half serial driver is
 * built, then the lower half will also be needed.  There is no need for
 * the early serial initialization in this case.
 */

#if !defined(USE_SERIALDRIVER) && defined(CONFIG_STANDARD_SERIAL)
#  define USE_SERIALDRIVER 1
#endif

/* Check if an interrupt stack size is configured */

#ifndef CONFIG_ARCH_INTERRUPTSTACK
#  define CONFIG_ARCH_INTERRUPTSTACK 0
#endif

/* This is the value used to mark the stack for subsequent stack monitoring
 * logic.
 */

#define STACK_COLOR         0xdeadbeef
#define INTSTACK_COLOR      0xdeadbeef
#define HEAP_COLOR          'h'

#define getreg8(p)          inb(p)
#define putreg8(v,p)        outb(v,p)
#define getreg16(p)         inw(p)
#define putreg16(v,p)       outw(v,p)
#define getreg32(p)         inl(p)
#define putreg32(v,p)       outl(v,p)

/* ISR/IRQ stack size */

#if CONFIG_ARCH_INTERRUPTSTACK == 0
#  define IRQ_STACK_SIZE 0x2000
#else
#  define IRQ_STACK_SIZE CONFIG_ARCH_INTERRUPTSTACK
#endif

/* The top of the stack of the exceptions, kept for the GS base of the CPU
 * (irq_common_anygs).  The value must keep the stack aligned to 16 bytes.
 */

#ifdef CONFIG_BUILD_KERNEL
#  define X86_64_IST_RESERVE 16
#else
#  define X86_64_IST_RESERVE 0
#endif

#ifdef CONFIG_ARCH_SAFE_STACK
#  define UNSAFE_SIZE(s)          STACKFRAME_ALIGN_DOWN(((s) >> 7) * \
                                            CONFIG_ARCH_STACK_SPLIT_RATIO)
#  define IDLETHREAD_UNSAFE_SIZE  UNSAFE_SIZE(CONFIG_IDLETHREAD_STACKSIZE)
#endif

/* Linker defined section addresses */

#define _START_TEXT  _stext
#define _END_TEXT    _etext
#define _START_BSS   _sbss
#define _END_BSS     _ebss
#define _DATA_INIT   _eronly
#define _START_DATA  _sdata
#define _END_DATA    _edata
#define _START_TDATA _stdata
#define _END_TDATA   _etdata
#define _START_TBSS  _stbss
#define _END_TBSS    _etbss

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__
typedef void (*up_vector_t)(void);
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef __ASSEMBLY__

/* Top of the CPU0 idle stack.  The remaining CPU idle stacks are
 * contiguous.
 */

extern const uintptr_t g_idle_topstack;

/* Address of the saved user stack pointer */

extern uint8_t g_intstackalloc[];
extern uint8_t g_isrstackalloc[];

/* These symbols are setup by the linker script. */

extern uint8_t _stext[];           /* Start of .text */
extern uint8_t _etext[];           /* End_1 of .text + .rodata */
extern const uint8_t _eronly[];    /* End+1 of read only section (.text + .rodata) */
extern const uint8_t _ertonly[];   /* End+1 of read only section + data section */
extern uint8_t _sdata[];           /* Start of .data */
extern uint8_t _edata[];           /* End+1 of .data */
extern uint8_t _sbss[];            /* Start of .bss */
extern uint8_t _ebss[];            /* End+1 of .bss */
extern uint8_t _stdata[];          /* Start of .tdata */
extern uint8_t _etdata[];          /* End+1 of .tdata */
extern uint8_t _stbss[];           /* Start of .tbss */
extern uint8_t _etbss[];           /* End+1 of .tbss */
#endif

#ifndef __ASSEMBLY__

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

static inline_function uint64_t rdtscp(void)
{
  uint32_t lo;
  uint32_t hi;

  __asm__ volatile("rdtscp" : "=a" (lo), "=d" (hi)::"ecx", "memory");
  return (uint64_t)lo | (((uint64_t)hi) << 32);
}

static inline_function uint64_t rdtsc(void)
{
  uint32_t lo;
  uint32_t hi;

  __asm__ volatile("rdtsc" : "=a" (lo), "=d" (hi)::"memory");
  return (uint64_t)lo | (((uint64_t)hi) << 32);
}

static inline_function void set_pcid(uint64_t pcid)
{
  if (pcid < 4095)
    {
      __asm__ volatile("mov %%cr3, %%rbx; andq $-4096, %%rbx; or %0, "
                       "%%rbx; mov %%rbx, %%cr3;"
                       ::"g"(pcid):"memory", "rbx", "rax");
    }
}

static inline_function unsigned long read_msr(unsigned int msr)
{
  uint32_t low;
  uint32_t high;

  __asm__ volatile("rdmsr" : "=a" (low), "=d" (high) : "c" (msr));
  return low | ((unsigned long)high << 32);
}

static inline_function noinstrument_function
void write_msr(unsigned int msr, unsigned long val)
{
  __asm__ volatile("wrmsr"
                   : /* no output */
                   : "c" (msr), "a" (val), "d" (val >> 32)
                   : "memory");
}

static inline_function void apic_write(unsigned int offset,
                                       unsigned long val)
{
#ifdef CONFIG_ARCH_X86_64_X2APIC
  write_msr((offset >> 4) + MSR_X2APIC_BASE, val);
#else
  uintptr_t addr = APIC_BASE + offset;

  /* xAPIC access must be 32-bit aligned */

  *((FAR volatile uint32_t *)addr) = val;
#endif
}

static inline_function unsigned long apic_read(unsigned int offset)
{
#ifdef CONFIG_ARCH_X86_64_X2APIC
  return read_msr((offset >> 4) + MSR_X2APIC_BASE);
#else
  uintptr_t addr = APIC_BASE + offset;

  /* xAPIC access must be 32-bit aligned */

  return *((FAR volatile uint32_t *)addr);
#endif
}

static inline_function unsigned int up_apic_cpu_id(void)
{
  return apic_read(APIC_ID);
}

static inline uintptr_t x86_64_idle_topstack(int cpu)
{
  return g_idle_topstack +
         (uintptr_t)cpu * CONFIG_IDLETHREAD_STACKSIZE;
}

static inline void x86_64_cpuid(uint32_t leaf, uint32_t subleaf,
                                uint32_t *eax, uint32_t *ebx,
                                uint32_t *ecx, uint32_t *edx)
{
  __asm__ volatile("cpuid"
                   : "=a"(*eax), "=b"(*ebx), "=c"(*ecx), "=d"(*edx)
                   : "a" (leaf), "c" (subleaf)
                   : "memory");
}

/* Check if HardWare-controlled Performance-state(HWP) is available via
 * CPUID.06H:EAX[7]
 */

static inline bool x86_64_hwp_is_available(void)
{
  uint32_t eax;
  uint32_t ebx;
  uint32_t ecx;
  uint32_t edx;

  x86_64_cpuid(0x6, 0, &eax, &ebx, &ecx, &edx);

  UNUSED(ebx);
  UNUSED(ecx);
  UNUSED(edx);

  return (eax & (1u << 7)) != 0;
}

#ifdef CONFIG_ARCH_KERNEL_STACK
static inline_function uint64_t *x86_64_get_ktopstk(void)
{
  uint64_t *ktopstk;
  __asm__ volatile("movq %%gs:(%c1), %0"
                   : "=r" (ktopstk)
                   : "i" (offsetof(struct intel64_cpu_s, ktopstk)));
  return ktopstk;
}

static inline_function void x86_64_set_ktopstk(uint64_t *ktopstk)
{
  __asm__ volatile("movq %0, %%gs:(%c1)"
                   :: "r" (ktopstk), "i" (offsetof(struct intel64_cpu_s,
                                                   ktopstk)));
}
#endif

#ifdef CONFIG_SCHED_THREAD_LOCAL

/* X86_64 thread pointer is a self-pointing pointer in TLS frame of
 * thread stack. Here we define some helpers for it.
 *
 * See tls_size() for general layout of thread local storage
 */

/* TCB thread pointer address offset */

static inline_function uintptr_t x86_64_tp_offset(void)
{
  return tls_size() - ARCH_TP_PADDING;
}

/* The thread pointer address for a TCB */

static inline_function uintptr_t x86_64_tp_addr(struct tcb_s *tcb)
{
  DEBUGASSERT(tcb && tcb->stack_alloc_ptr && tcb->stack_base_ptr);
  return (uintptr_t)(tcb->stack_alloc_ptr + x86_64_tp_offset());
}

#ifdef CONFIG_STACK_CANARIES
extern FAR const void *const __stack_chk_guard;

nostackprotect_function
static inline_function void x86_64_tp_guard_init(uintptr_t tp)
{
  *(uintptr_t *)(tp + ARCH_TP_GUARD) = (uintptr_t)__stack_chk_guard;
}
#else
#  define x86_64_tp_guard_init(tp)
#endif

/* Write the words at the thread pointer of a TCB: the self pointer, and the
 * address of the TLS info for up_tls_info().
 */

static inline_function void x86_64_tp_set(struct tcb_s *tcb)
{
  uintptr_t *tp = (uintptr_t *)x86_64_tp_addr(tcb);

  tp[0] = (uintptr_t)tp;
  tp[ARCH_TP_INFO / sizeof(uintptr_t)] = (uintptr_t)tcb->stack_alloc_ptr;
}

/* TCB specific thread local zone initialization */

static inline_function void x86_64_tp_init(struct tcb_s *tcb)
{
  uintptr_t *tp = (uintptr_t *)x86_64_tp_addr(tcb);

  if (!*tp)  /* Do only once */
    {
      x86_64_tp_set(tcb);
      x86_64_tp_guard_init((uintptr_t)tp);
    }
}

/* Boot time thread pointer init with fsbase */

nostackprotect_function
static inline_function void x86_64_tp_boot(int cpu)
{
  uintptr_t fsbase  = x86_64_idle_topstack(cpu) -
                      CONFIG_IDLETHREAD_STACKSIZE;

  fsbase += x86_64_tp_offset();
  *(uintptr_t *)fsbase = fsbase;
  x86_64_tp_guard_init(fsbase);
  write_fsbase(fsbase);
}
#endif

#ifdef CONFIG_ARCH_SAFE_STACK
/****************************************************************************
 * Name: x86_64_unsafe_addr
 *
 * Description:
 *   Return address of unsafe stack ptr of given thread.
 *   Caller should have valid thread pointer already.
 *
 ****************************************************************************/

static inline_function uintptr_t *x86_64_unsafe_addr(struct tcb_s *tcb)
{
  uintptr_t ptr = x86_64_tp_addr(tcb);
  intptr_t  off = (uintptr_t)__builtin_thread_pointer() -
                  (uintptr_t)&__safestack_unsafe_stack_ptr;
  DEBUGASSERT(off > 0);
  DEBUGASSERT(*(uintptr_t *)ptr == ptr);

  return (uintptr_t *)(ptr - off);
}

static inline_function void x86_64_unsafe_init(struct tcb_s *tcb)
{
  uintptr_t *ptr = x86_64_unsafe_addr(tcb);
  DEBUGASSERT(tcb->shadow_top_ptr > tcb->shadow_base_ptr);
  DEBUGASSERT(tcb->shadow_base_ptr >= (uintptr_t)tcb->stack_base_ptr +
                                      tcb->adj_stack_size);
  *ptr = tcb->shadow_top_ptr;
}
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* Atomic modification of registers */

void modifyreg8(unsigned int addr, uint8_t clearbits, uint8_t setbits);
void modifyreg16(unsigned int addr, uint16_t clearbits, uint16_t setbits);
void modifyreg32(unsigned int addr, uint32_t clearbits, uint32_t setbits);

/****************************************************************************
 * Name: x86_64_boardinitialize
 *
 * Description:
 *   This function must be provided by the board-specific logic in the
 *   directory configs/<board-name>/src/.
 *
 ****************************************************************************/

void x86_64_boardinitialize(void);

/* Defined in files with the same name as the function */

void x86_64_copystate(uint64_t *dest, uint64_t *src);

#ifdef CONFIG_BUILD_KERNEL
void x86_64_switch_ugsbase(struct tcb_s *rtcb, struct tcb_s *tcb);
#else
#  define x86_64_switch_ugsbase(rtcb, tcb)
#endif
void x86_64_decodeirq(uint64_t *regs);
#ifdef CONFIG_ARCH_DMA
void weak_function x86_64_dmainitialize(void);
#endif
void x86_64_fullcontextrestore(uint64_t *restoreregs) noreturn_function;
void x86_64_restore_unlocked(struct tcb_s *tcb) noreturn_function;
void x86_64_switchcontext(uint64_t *saveregs, uint64_t *restoreregs);
void x86_64_sigdeliver(void);
void x86_64_lowputc(char ch);
void x86_64_lowputs(const char *str);
void x86_64_restore_auxstate(struct tcb_s *rtcb);
void x86_64_checktasks(void);

uint64_t *x86_64_syscall(uint64_t *regs);

#ifdef CONFIG_ARCH_MULTIBOOT2
void x86_64_mb2_fbinitialize(struct multiboot_tag_framebuffer *tag);
void fb_putc(int ch);
#endif

/* Defined in up_allocateheap.c */

#if CONFIG_MM_REGIONS > 1
void x86_64_addregion(void);
#else
#  define x86_64_addregion()
#endif

/* Defined in xyz_serial.c */

void x86_64_earlyserialinit(void);
void x86_64_serialinit(void);

/* Defined in xyz_timerisr.c */

void x86_64_timer_calibrate_freq(void);
void x86_64_timer_initialize(void);

/* Defined in board/x86_64_network.c */

#if defined(CONFIG_NET) && !defined(CONFIG_NETDEV_LATEINIT)
void x86_64_netinitialize(void);
#else
#  define x86_64_netinitialize()
#endif

#ifdef CONFIG_USBDEV
void x86_64_usbinitialize(void);
void x86_64_usbuninitialize(void);
#else
#  define x86_64_usbinitialize()
#  define x86_64_usbuninitialize()
#endif

/* Defined in x86_64_pci.c */

#ifdef CONFIG_PCI
void x86_64_pci_init(void);
#endif

/* Defined in intel64_checkstack.c */

#ifdef CONFIG_STACK_COLORATION
size_t x86_64_stack_check(void *stackbase, size_t nbytes);
void x86_64_stack_color(void *stackbase, size_t nbytes);
#endif

/* TLB shootdown */

int x86_64_tlb_handler(int irq, void *c, void *arg);
void x86_64_tlb_shootdown(void);

/* Defined in intel64_irq.c */

void x86_64_icr_write(uint8_t cpu, uint32_t delivery);

/* Defined in x86_64_getintstack.c */

#if CONFIG_ARCH_INTERRUPTSTACK > 3
uintptr_t x86_64_get_isrstackbase(int cpu);
#endif

#endif /* __ASSEMBLY__ */

#endif  /* __ARCH_X86_64_SRC_COMMON_UP_INTERNAL_H */
