/****************************************************************************
 * arch/x86_64/src/intel64/intel64_irq.c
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
#include <nuttx/compiler.h>

#include <inttypes.h>
#include <signal.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/pci/pci.h>
#include <arch/arch.h>
#include <arch/irq.h>
#include <arch/io.h>
#include <arch/board/board.h>

#include <nuttx/spinlock.h>
#include <nuttx/signal.h>

#include "sched/sched.h"
#include "x86_64_internal.h"
#include "intel64_cpu.h"
#include "intel64.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define X86_64_MAR_DEST      0xfee00000
#define X86_64_MDR_TYPE      0x4000

/* The error code of a page fault */

#define X86_64_PF_FETCH      (1 << 4) /* An instruction fetch */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct intel64_irq_priv_s
{
  bool busy;
  bool msi;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void up_apic_init(void);
static void up_idtentry(unsigned int index, uint64_t base, uint16_t sel,
                        uint8_t flags, uint8_t ist);
static inline void up_idtinit(void);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct idt_entry_s        g_idt_entries[NR_IRQS];
static struct intel64_irq_priv_s g_irq_priv[NR_IRQS];
static int                       g_msi_now = IRQ_MSI_START;
static spinlock_t                g_irq_spinlock;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_ioapic_read
 *
 * Description:
 *  Read a IOAPIC register
 *
 ****************************************************************************/

uint32_t up_ioapic_read(uint32_t reg)
{
  mmio_write32((void *)IOAPIC_BASE + IOAPIC_REG_INDEX, reg);
  return mmio_read32((void *)IOAPIC_BASE + IOAPIC_REG_DATA);
}

/****************************************************************************
 * Name: up_ioapic_write
 *
 * Description:
 *  Write a IOAPIC register
 *
 ****************************************************************************/

void up_ioapic_write(uint32_t reg, uint32_t data)
{
  mmio_write32((void *)IOAPIC_BASE + IOAPIC_REG_INDEX, reg);
  mmio_write32((void *)IOAPIC_BASE + IOAPIC_REG_DATA, data);
}

/****************************************************************************
 * Name: up_ioapic_pin_set_vector
 *
 * Description:
 *  Bind a hardware IRQ number to APIC IRQ number
 *
 ****************************************************************************/

void up_ioapic_pin_set_vector(unsigned int pin,
                              enum ioapic_trigger_mode trigger_mode,
                              unsigned int vector)
{
  up_ioapic_write(IOAPIC_REG_TABLE + pin * 2 + 1,
      up_apic_cpu_id() << (56 - 32));
  up_ioapic_write(IOAPIC_REG_TABLE + pin * 2,
      trigger_mode | vector);
}

/****************************************************************************
 * Name: up_ioapic_mask_pin
 *
 * Description:
 *  Mask an IO-APIC interrupt
 *
 ****************************************************************************/

void up_ioapic_mask_pin(unsigned int pin)
{
  uint32_t cur;

  cur = up_ioapic_read(IOAPIC_REG_TABLE + pin * 2);
  up_ioapic_write(IOAPIC_REG_TABLE + pin * 2,
      cur | IOAPIC_PIN_DISABLE);
}

/****************************************************************************
 * Name: up_ioapic_unmask_pin
 *
 * Description:
 *  Unmask an IO-APIC interrupt
 *
 ****************************************************************************/

void up_ioapic_unmask_pin(unsigned int pin)
{
  uint32_t cur;

  cur = up_ioapic_read(IOAPIC_REG_TABLE + pin * 2);
  up_ioapic_write(IOAPIC_REG_TABLE + pin * 2,
      cur & ~(IOAPIC_PIN_DISABLE));
}

/****************************************************************************
 * Name: up_deinit_8259
 *
 * Description:
 *  Initialize the Legacy 8259 PIC
 *
 ****************************************************************************/

#ifndef CONFIG_ARCH_INTEL64_DISABLE_INT_INIT
static void up_deinit_8259(void)
{
  /* First do an initialization to for any pending interrupt to vanish */

  /* Starts the initialization sequence (in cascade mode) */

  outb(X86_PIC_INIT, X86_IO_PORT_PIC1_CMD);
  outb(X86_PIC_INIT, X86_IO_PORT_PIC2_CMD);

  /* Remap the IRQ to 32~ in case of a spurious interrupt */

  outb(IRQ0,     X86_IO_PORT_PIC1_DATA);  /* ICW2: Master PIC vector offset */
  outb(IRQ0 + 8, X86_IO_PORT_PIC2_DATA);  /* ICW2: Slave PIC vector offset */

  /* Tell the PICs they are in cascade */

  /* ICW3: tell Master PIC that there is a slave PIC at IRQ2 (0000 0100) */

  outb(X86_PIC1_CASCADE, X86_IO_PORT_PIC1_DATA);

  /* ICW3: tell Slave PIC its cascade identity (0000 0010) */

  outb(X86_PIC2_CASCADE, X86_IO_PORT_PIC2_DATA);

  /* Put the PICs into 8086 mode */

  outb(X86_PIC_8086, X86_IO_PORT_PIC1_DATA);
  outb(X86_PIC_8086, X86_IO_PORT_PIC2_DATA);

  /* Disable the 8259 PIC by masking all the interrupt and acking them */

  outb(0xff, X86_IO_PORT_PIC1_DATA);
  outb(0xff, X86_IO_PORT_PIC2_DATA);
  outb(X86_PIC_EOI, X86_IO_PORT_PIC1_CMD);
  outb(X86_PIC_EOI, X86_IO_PORT_PIC2_CMD);
}

/****************************************************************************
 * Name: up_apic_enable
 *
 * Description:
 *  Enable xAPIC/x2APCI.
 *
 ****************************************************************************/

static void up_apic_enable(void)
{
  uint32_t apic_base;

  apic_base = read_msr(MSR_IA32_APIC_BASE) & 0xfffff000;

#ifdef CONFIG_ARCH_X86_64_X2APIC
  /* Enable the APIC in X2APIC MODE */

  write_msr(MSR_IA32_APIC_BASE, apic_base | MSR_IA32_APIC_EN |
            MSR_IA32_APIC_X2APIC | MSR_IA32_APIC_BSP);
#else
  /* Check xAPIC base - for now it must be 0xfee00000 */

  ASSERT(apic_base == APIC_BASE);

  /* Map xAPIC memory region */

  up_map_region((void *)APIC_BASE, 0x1000,
                X86_PAGE_WR | X86_PAGE_PRESENT |
                X86_PAGE_NOCACHE | X86_PAGE_GLOBAL);
#endif
}
#endif    /* CONFIG_ARCH_INTEL64_DISABLE_INT_INIT */

/****************************************************************************
 * Name: up_init_apic
 *
 * Description:
 *  Initialize the APIC
 *
 ****************************************************************************/

static void up_apic_init(void)
{
  uint32_t ver;
  uint32_t icrl;

#if !defined(CONFIG_ARCH_INTEL64_DISABLE_INT_INIT)
  /* Enable xAPIC or x2APIC */

  up_apic_enable();
#endif

  /* Enable the APIC and setup an spurious interrupt vector */

  apic_write(APIC_SPIV, APIC_SPIV_EN | IRQ_SPURIOUS);

#ifndef CONFIG_ARCH_INTEL64_DISABLE_INT_INIT
  /* Disable the LINT interrupt lines */

  apic_write(APIC_LINT0, APIC_MASKED);
  apic_write(APIC_LINT1, APIC_MASKED);

  /* Disable performance counter overflow interrupts on machines which
   * provide that interrupt entry.
   */

  ver = apic_read(APIC_VER);
  if (((ver >> 16) & 0xff) >= 4)
    {
      apic_write(APIC_LVTPMR, APIC_MASKED);
    }

  /* Map error interrupt to IRQ_ERROR. */

  apic_write(APIC_LERR, APIC_MASKED);

  /* Clear error status register (requires back-to-back writes). */

  apic_write(APIC_ESR, 0);
  apic_write(APIC_ESR, 0);

  /* Ack any outstanding interrupts. */

  apic_write(APIC_EOI, 0);

  /* Send an Init Level De-Assert to synchronize arbitration ID's. */

  apic_write(APIC_ICR, APIC_ICR_BCAST | APIC_ICR_INIT |
             APIC_ICR_LEVEL);
  do
    {
      icrl = apic_read(APIC_ICR);
    }
  while (icrl & APIC_ICR_DELIVS);

  /* Enable interrupts on the APIC (but not on the processor). */

  apic_write(APIC_TPR, 0);
#endif
}

/****************************************************************************
 * Name: legacy_pic_irq_handler
 *
 * Description:
 *  This function will capture will legacy 8259 PIC IRQ using virtual wire
 *  mode
 *
 ****************************************************************************/

static int unused_code
legacy_pic_irq_handler(int irq, uint32_t *regs, void *arg)
{
  return 0;
}

/****************************************************************************
 * Name: up_init_ioapic
 *
 * Description:
 *  Initialize the IOAPIC
 *
 ****************************************************************************/

#ifndef CONFIG_ARCH_INTEL64_DISABLE_INT_INIT
static void up_ioapic_init(void)
{
  uint32_t maxintr;
  int i;

  up_map_region((void *)IOAPIC_BASE, HUGE_PAGE_SIZE,
                X86_PAGE_PRESENT | X86_PAGE_WR | X86_PAGE_NOCACHE);

  /* Setup the IO-APIC, remap the interrupt to 32~ */

  maxintr = (up_ioapic_read(IOAPIC_REG_VER) >> 16) & 0xff;

  for (i = 0; i < maxintr; i++)
    {
      up_ioapic_pin_set_vector(i, TRIGGER_RISING_EDGE |
                               IOAPIC_PIN_DISABLE, IRQ0 + i);
    }
}
#endif

/****************************************************************************
 * Name: up_idtentry
 *
 * Description:
 *   Initialize one IDT entry.
 *
 ****************************************************************************/

static void up_idtentry(unsigned int index, uint64_t base, uint16_t sel,
                        uint8_t flags, uint8_t ist)
{
  struct idt_entry_s *entry = &g_idt_entries[index];

  entry->lobase  = base & 0xffff;
  entry->hibase  = (base >> 16) & 0xffff;
  entry->xhibase = (base >> 32) & 0xffffffff;
  entry->ist     = ist & 0x7;
  entry->sel     = sel;
  entry->zero    = 0;

  /* We don't use software interrupts from user-space (INT) so DPL level
   * can be set to privilege level 0. DPL bits have no effect on hardware
   * interrupts.
   */

  entry->flags   = flags;
}

/****************************************************************************
 * Name: up_idtinit
 *
 * Description:
 *   Initialize the IDT. The Interrupt Descriptor Table (IDT) is a data
 *   structure used by the x86 architecture to implement an interrupt vector
 *   table. The IDT is used by the processor to determine the correct
 *   response to interrupts and exceptions.
 *
 ****************************************************************************/

static inline void up_idtinit(void)
{
  size_t   offset = 0;
  uint64_t vector = 0;
  int      irq    = 0;
  uint16_t sel    = X86_GDT_CODE_SEL;
  uint8_t  ist    = X86_GDT_IST_ISR;

  memset(&g_idt_entries, 0, sizeof(g_idt_entries));

  /* Set each ISR/IRQ to the appropriate vector with selector=8 and with
   * 32-bit interrupt gate.  Interrupt gate (vs. trap gate) will leave
   * interrupts enabled when the IRS/IRQ handler is entered.
   */

  up_idtentry(ISR0,  (uint64_t)vector_isr0 , sel, 0x8e, ist);
  up_idtentry(ISR1,  (uint64_t)vector_isr1 , sel, 0x8e, ist);
  up_idtentry(ISR2,  (uint64_t)vector_isr2 , sel, 0x8e, ist);
  up_idtentry(ISR3,  (uint64_t)vector_isr3 , sel, 0x8e, ist);
  up_idtentry(ISR4,  (uint64_t)vector_isr4 , sel, 0x8e, ist);
  up_idtentry(ISR5,  (uint64_t)vector_isr5 , sel, 0x8e, ist);
  up_idtentry(ISR6,  (uint64_t)vector_isr6 , sel, 0x8e, ist);
  up_idtentry(ISR7,  (uint64_t)vector_isr7 , sel, 0x8e, ist);
  up_idtentry(ISR8,  (uint64_t)vector_isr8 , sel, 0x8e, ist);
  up_idtentry(ISR9,  (uint64_t)vector_isr9 , sel, 0x8e, ist);
  up_idtentry(ISR10, (uint64_t)vector_isr10, sel, 0x8e, ist);
  up_idtentry(ISR11, (uint64_t)vector_isr11, sel, 0x8e, ist);
  up_idtentry(ISR12, (uint64_t)vector_isr12, sel, 0x8e, ist);
  up_idtentry(ISR13, (uint64_t)vector_isr13, sel, 0x8e, ist);
  up_idtentry(ISR14, (uint64_t)vector_isr14, sel, 0x8e, ist);
  up_idtentry(ISR15, (uint64_t)vector_isr15, sel, 0x8e, ist);
  up_idtentry(ISR16, (uint64_t)vector_isr16, sel, 0x8e, ist);
  up_idtentry(ISR17, (uint64_t)vector_isr17, sel, 0x8e, ist);
  up_idtentry(ISR18, (uint64_t)vector_isr18, sel, 0x8e, ist);
  up_idtentry(ISR19, (uint64_t)vector_isr19, sel, 0x8e, ist);
  up_idtentry(ISR20, (uint64_t)vector_isr20, sel, 0x8e, ist);
  up_idtentry(ISR21, (uint64_t)vector_isr21, sel, 0x8e, ist);
  up_idtentry(ISR22, (uint64_t)vector_isr22, sel, 0x8e, ist);
  up_idtentry(ISR23, (uint64_t)vector_isr23, sel, 0x8e, ist);
  up_idtentry(ISR24, (uint64_t)vector_isr24, sel, 0x8e, ist);
  up_idtentry(ISR25, (uint64_t)vector_isr25, sel, 0x8e, ist);
  up_idtentry(ISR26, (uint64_t)vector_isr26, sel, 0x8e, ist);
  up_idtentry(ISR27, (uint64_t)vector_isr27, sel, 0x8e, ist);
  up_idtentry(ISR28, (uint64_t)vector_isr28, sel, 0x8e, ist);
  up_idtentry(ISR29, (uint64_t)vector_isr29, sel, 0x8e, ist);
  up_idtentry(ISR30, (uint64_t)vector_isr30, sel, 0x8e, ist);
  up_idtentry(ISR31, (uint64_t)vector_isr31, sel, 0x8e, ist);

  /* Set all IRQ vectors and use separate stack from ISR */

  ist = X86_GDT_IST_IRQ;
  offset = (uint64_t)vector_irq1 - (uint64_t)vector_irq0;

  for (irq = IRQ0, vector = (uint64_t)vector_irq0;
       irq <= IRQ255;
       irq += 1, vector += offset)
    {
      up_idtentry(irq,  (uint64_t)vector,  sel, 0x8e, ist);
    }

  /* Then program the IDT */

  setidt(&g_idt_entries, sizeof(struct idt_entry_s) * NR_IRQS - 1);
}

/****************************************************************************
 * Name: x86_64_color_intstack
 *
 * Description:
 *   Set the interrupt stack to a value so that later we can determine how
 *   much stack space was used by interrupt handling logic
 *
 ****************************************************************************/

#if defined(CONFIG_STACK_COLORATION) && CONFIG_ARCH_INTERRUPTSTACK > 3
static inline void x86_64_color_intstack(void)
{
  x86_64_stack_color((void *)up_get_intstackbase(this_cpu()),
                     IRQ_STACK_SIZE);
  x86_64_stack_color((void *)x86_64_get_isrstackbase(this_cpu()),
                     IRQ_STACK_SIZE - X86_64_IST_RESERVE);
}
#else
#  define x86_64_color_intstack()
#endif

/****************************************************************************
 * Name: x86_64_fault_panic_isr
 ****************************************************************************/

static int x86_64_fault_panic_isr(int irq, void *c, void *arg)
{
  uint64_t *regs = (uint64_t *)running_regs();

  /* Let's say, all ISR are asserted when REALLY BAD things happened.
   * Don't even brother to recover, just dump the regs and PANIC.
   */

  _alert("PANIC:\n");
  _alert("Exception %" PRId32 " occurred "
         "with error code %" PRId64 ":\n",
         irq, regs[REG_ERRCODE]);

  PANIC_WITH_REGS("panic", regs);

  up_trash_cpu();

  return 0;
}

/****************************************************************************
 * Name: x86_64_fault_exit
 *
 * Description:
 *   Change the frame of a fault of a task so that the return from the
 *   exception runs _exit(signo) in ring 0, not the instruction that faulted.
 *
 ****************************************************************************/

static void x86_64_fault_exit(uint64_t *regs, struct tcb_s *tcb, int signo)
{
  atomic_or(&tcb->shared_flags, TCB_FLAG_FORCED_CANCEL);

  /* Return to _exit(signo) in ring 0 instead of to the instruction that
   * faulted, which would only fault again.  The frame this rewrites is the
   * one x86_64_fullcontextrestore() is about to iretq from, so CS and SS
   * have to move to the kernel selectors together with RIP:  iretq takes
   * the target privilege level from the CS it pops and, in long mode, pops
   * SS with it even when the level does not change.
   */

  regs[REG_RIP] = (uint64_t)_exit;
  regs[REG_RDI] = signo;
  regs[REG_CS]  = X86_GDT_CODE_SEL;
  regs[REG_SS]  = X86_GDT_DATA_SEL;
  regs[REG_DS]  = X86_GDT_DATA_SEL;
  regs[REG_ES]  = X86_GDT_DATA_SEL;

  /* RFLAGS is reset rather than carried over.  The faulting task's flags are
   * its own to set, and DF in particular must be clear on entry to any C
   * function.  This is the value up_initial_state() gives a new thread.
   */

  regs[REG_RFLAGS] = X86_64_RFLAGS_IF;

#ifdef CONFIG_ARCH_KERNEL_STACK
  /* _exit() must not run on the user stack the fault came from:  the address
   * environment it belongs to is torn down while _exit() is still running on
   * it.  The task's kernel stack is unused -- the fault was taken in user
   * mode, so no system call of this task is in flight -- so start from its
   * top.  The -8 reproduces the offset a call instruction would have left,
   * which is what the SysV ABI's 16-byte alignment rule is stated against
   * and what up_initial_state() sets up for the same reason.
   */

  regs[REG_RSP] = (uint64_t)tcb->xcp.ktopstk - 8;
#else
  /* _exit() runs on the stack of the fault.  Align it as for a call. */

  regs[REG_RSP] = STACKFRAME_ALIGN_DOWN(regs[REG_RSP]) - 8;
#endif
}

/****************************************************************************
 * Name: x86_64_fault_user_isr
 *
 * Description:
 *   A fault that an unprivileged task raised is that task's own doing -- a
 *   bad pointer, a jump into nothing, or a deliberate reach across the
 *   kernel/user boundary.  Killing just that task is the whole point of a
 *   kernel build, so the system carries on and only the offender dies.
 *   Taken from ring 0 the same fault is the kernel's own and still panics.
 *
 *   The CPL in the saved CS is the whole test.  Everything that runs on
 *   behalf of a user task inside the kernel -- a system call body, an
 *   interrupt handler, a kernel thread -- runs in ring 0, so a fault there
 *   is correctly refused recovery.  That is the same discriminator RISC-V
 *   uses in STATUS_PPP and arm64 in SPSR_MODE_EL0T; x86_64 cannot use
 *   TCB_FLAG_SYSCALL, which it has never set (see x86_64_syscall()).
 *
 ****************************************************************************/

static int x86_64_fault_user_isr(int irq, void *c, void *arg)
{
  /* The frame irq_common() saved for this exception, which is also what
   * x86_64_fullcontextrestore() is going to iretq from.  It arrives as the
   * dispatch context rather than through running_regs() so that the frame
   * being tested is certainly the one being rewritten.
   */

  uint64_t     *regs = (uint64_t *)c;
  struct tcb_s *tcb  = this_task();
  struct tcb_s *ptcb;
  uint64_t      cr2;

  /* The CPL check is the one that decides this.  The task type is checked
   * as well, as RISC-V does, so that a frame that cannot be trusted -- an
   * early-boot fault, before any user task exists -- cannot talk its way
   * into the recovery path with a stale selector.
   */

  if (((tcb->flags & TCB_FLAG_TTYPE_MASK) == TCB_FLAG_TTYPE_KERNEL) ||
      ((regs[REG_CS] & X86_GDT_PL_MASK) != X86_GDT_RPL_USER))
    {
#ifdef CONFIG_BUILD_KERNEL
      /* Kernel code that runs user code (CR4.SMEP), for example a jump
       * through a bad function pointer: a page fault with the fetch bit
       */

      if (irq == ISR14 && (regs[REG_ERRCODE] & X86_64_PF_FETCH) != 0)
        {
          __asm__ volatile ("mov %%cr2, %%rax; mov %%rax, %0"
                            : "=m"(cr2) :: "memory", "rax");

          if (up_addrenv_user_vaddr(cr2))
            {
              _alert("Kernel fetch from a user page at %016" PRIx64 "\n",
                     cr2);
            }
        }
#endif

      return x86_64_fault_panic_isr(irq, c, arg);
    }

  ptcb = nxsched_get_tcb(tcb->group->tg_pid);

  _alert("Segmentation fault in %s (PID %d: %s)\n",
         ptcb != NULL ? get_task_name(ptcb) : "<gone>",
         tcb->pid, get_task_name(tcb));
  nxsched_put_tcb(ptcb);

  /* Only a page fault sets CR2; for the others it is stale */

  if (irq == ISR14)
    {
      __asm__ volatile ("mov %%cr2, %%rax; mov %%rax, %0"
                        : "=m"(cr2) :: "memory", "rax");

      _alert("Exception %d at RIP=%016" PRIx64 " accessing %016" PRIx64
             ", error code %" PRId64 "\n",
             irq, regs[REG_RIP], cr2, regs[REG_ERRCODE]);
    }
  else
    {
      _alert("Exception %d at RIP=%016" PRIx64 ", error code %" PRId64 "\n",
             irq, regs[REG_RIP], regs[REG_ERRCODE]);
    }

#ifdef CONFIG_SCHED_BACKTRACE
  sched_dumpstack(tcb->pid);
#endif

  x86_64_fault_exit(regs, tcb, SIGSEGV);
  return 0;
}

/****************************************************************************
 * Name: x86_64_fault_kill_isr
 *
 * Description:
 *   Send SIGFPE to the task that raised a divide error or an x87 FPU
 *   error.  The handler returns to the instruction that faulted, so a fault
 *   of the kernel itself (a kernel thread, the idle task, or ring 0 code in
 *   a build with a user mode) panics instead of looping on that instruction.
 *   If no signal action runs for SIGFPE, the task ends with _exit(SIGFPE).
 *
 ****************************************************************************/

static int x86_64_fault_kill_isr(int irq, void *c, void *arg)
{
  uint64_t     *regs = c;
  struct tcb_s *tcb  = this_task();
  bool          busy;

  if ((tcb->flags & TCB_FLAG_TTYPE_MASK) == TCB_FLAG_TTYPE_KERNEL
#ifndef CONFIG_BUILD_FLAT
      || (tcb->xcp.regs[REG_CS] & X86_GDT_PL_MASK) != X86_GDT_RPL_USER
#endif
     )
    {
      return x86_64_fault_panic_isr(irq, c, arg);
    }

  __asm__ volatile("fnclex":::"memory");

  /* A blocked or ignored SIGFPE, or one without a default action, runs
   * nothing, and the instruction faults again at once.  A signal sent
   * while a handler of the task runs waits for the end of that handler.
   * End the task in both cases.
   */

  busy = tcb->sigdeliver != NULL;
  nxsig_kill(tcb->pid, SIGFPE);

  if (busy || tcb->sigdeliver == NULL)
    {
      x86_64_fault_exit(regs, tcb, SIGFPE);
    }

  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_irqinitialize
 ****************************************************************************/

void up_irqinitialize(void)
{
  int cpu = this_cpu();

  /* Initialize the TSS */

  x86_64_cpu_tss_init(cpu);

  /* Initialize the APIC */

  up_apic_init();

  if (cpu == 0)
    {
#ifndef CONFIG_ARCH_INTEL64_DISABLE_INT_INIT
      /* Disable 8259 PIC */

      up_deinit_8259();

      /* Initialize the IOAPIC */

      up_ioapic_init();
#endif

      /* Initialize the IDT */

      up_idtinit();
    }

  /* Program the IDT - one per all cores */

  setidt(&g_idt_entries, sizeof(struct idt_entry_s) * NR_IRQS - 1);

  /* And finally, enable interrupts */

#ifndef CONFIG_SUPPRESS_INTERRUPTS
  x86_64_color_intstack();
  up_irq_restore(X86_64_RFLAGS_IF);
#endif

  /* The vector table is shared by all CPUs, so attach the common handlers
   * only once.  Attaching them again on every CPU would add duplicate
   * entries to the IRQ chains when CONFIG_IRQCHAIN is enabled.
   */

  if (cpu == 0)
    {
      /* Attach default handlers for faults.
       *
       * ISR6, ISR12, ISR13, ISR14 and ISR19 are attributable to the
       * instruction that raised them, so an unprivileged task that raises
       * one is killed on its own and the system runs on.  The double fault
       * is not:  it says an exception could not be delivered at all, and
       * there is nothing left to trust.
       */

      irq_attach(ISR0, x86_64_fault_kill_isr, NULL);
      irq_attach(ISR6, x86_64_fault_user_isr, NULL);
      irq_attach(ISR8, x86_64_fault_panic_isr, NULL);
      irq_attach(ISR12, x86_64_fault_user_isr, NULL);
      irq_attach(ISR13, x86_64_fault_user_isr, NULL);
      irq_attach(ISR14, x86_64_fault_user_isr, NULL);
      irq_attach(ISR16, x86_64_fault_kill_isr, NULL);
      irq_attach(ISR19, x86_64_fault_user_isr, NULL);

#ifdef CONFIG_SMP
      /* Attach TLB shootdown and SMP call handlers.  IPIs don't use the
       * IOAPIC but are sent directly to the CPU, so up_enable_irq() is not
       * needed for them.
       */

      irq_attach(SMP_IPI_TLBSHOOTDOWN_IRQ, x86_64_tlb_handler, NULL);
      irq_attach(SMP_IPI_CALL_IRQ, x86_64_cpu_call_handler, NULL);
      irq_attach(SMP_IPI_SCHED_IRQ, x86_64_smp_sched_handler, NULL);
#endif
    }
}

/****************************************************************************
 * Name: up_disable_irq
 *
 * Description:
 *   Disable the IRQ line specified by 'irq'
 *
 ****************************************************************************/

void up_disable_irq(int irq)
{
#ifndef CONFIG_ARCH_INTEL64_DISABLE_INT_INIT
  irqstate_t flags = spin_lock_irqsave(&g_irq_spinlock);

  DEBUGASSERT(irq <= IRQ255);

  /* Do nothing if this is MSI/MSI-X */

  if (g_irq_priv[irq].msi)
    {
      spin_unlock_irqrestore(&g_irq_spinlock, flags);
      return;
    }

  if (g_irq_priv[irq].busy)
    {
      /* One time disable */

      if (irq >= IRQ0)
        {
          up_ioapic_mask_pin(irq - IRQ0);
        }

      g_irq_priv[irq].busy = false;
    }

  spin_unlock_irqrestore(&g_irq_spinlock, flags);
#endif
}

/****************************************************************************
 * Name: up_enable_irq
 *
 * Description:
 *   Enable the IRQ line specified by 'irq'
 *
 ****************************************************************************/

void up_enable_irq(int irq)
{
#ifndef CONFIG_ARCH_INTEL64_DISABLE_INT_INIT
  irqstate_t flags = spin_lock_irqsave(&g_irq_spinlock);

  DEBUGASSERT(irq <= IRQ255);

  /* Do nothing if this is MSI/MSI-X */

  if (g_irq_priv[irq].msi)
    {
      spin_unlock_irqrestore(&g_irq_spinlock, flags);
      return;
    }

#  ifndef CONFIG_IRQCHAIN
  /* Check if IRQ is free if we don't support IRQ chains */

  if (g_irq_priv[irq].busy)
    {
      ASSERT(0);
    }
#  endif

  if (!g_irq_priv[irq].busy)
    {
      /* One time enable */

      if (irq >= IRQ0)
        {
          up_ioapic_unmask_pin(irq - IRQ0);
        }

      g_irq_priv[irq].busy = true;
    }

  spin_unlock_irqrestore(&g_irq_spinlock, flags);
#endif
}

/****************************************************************************
 * Name: up_prioritize_irq
 *
 * Description:
 *   Set the priority of an IRQ.
 *
 *   Since this API is not supported on all architectures, it should be
 *   avoided in common implementations where possible.
 *
 ****************************************************************************/

#ifdef CONFIG_ARCH_IRQPRIO
int up_prioritize_irq(int irq, int priority)
{
#warning "Missing Logic"
  return OK;
}
#endif

/****************************************************************************
 * Name: up_trigger_irq
 *
 * Description:
 *   Trigger IRQ interrupt.
 *
 ****************************************************************************/

void up_trigger_irq(int irq, cpu_set_t cpuset)
{
  uint32_t cpu;

  for (cpu = 0; cpu < CPU_SETSIZE; cpu++)
    {
      if (CPU_ISSET(cpu, &cpuset))
        {
          x86_64_icr_write(cpu, APIC_ICR_FIXED | APIC_ICR_ASSERT | irq);
        }
    }
}

/****************************************************************************
 * Name: up_get_legacy_irq
 *
 * Description:
 *   Reserve vector for legacy
 *
 ****************************************************************************/

int up_get_legacy_irq(uint32_t devfn, uint8_t line, uint8_t pin)
{
  UNUSED(devfn);
  UNUSED(pin);
  return IRQ0 + line;
}

/****************************************************************************
 * Name: up_alloc_irq_msi
 *
 * Description:
 *   Reserve vector for MSI/MSI-X
 *
 ****************************************************************************/

int up_alloc_irq_msi(uint8_t busno, uint32_t devfn, int *pirq, int num)
{
  irqstate_t flags = spin_lock_irqsave(&g_irq_spinlock);
  int        irq   = 0;
  int        i     = 0;

  /* Limit requested number of vectors */

  if (g_msi_now + num > IRQ255)
    {
      num = IRQ255 - g_msi_now;
    }

  if (num <= 0)
    {
      spin_unlock_irqrestore(&g_irq_spinlock, flags);

      /* No IRQs available */

      return -ENODEV;
    }

  irq = g_msi_now;
  g_msi_now += num;

  /* Mark IRQs as MSI/MSI-X */

  for (i = 0; i < num; i++)
    {
      ASSERT(g_irq_priv[irq + i].busy == false);
      g_irq_priv[irq + i].busy = true;
      g_irq_priv[irq + i].msi  = true;
      pirq[i] = irq + i;
    }

  spin_unlock_irqrestore(&g_irq_spinlock, flags);

  return num;
}

/****************************************************************************
 * Name: up_release_irq_msi
 *
 * Description:
 *   Release MSI/MSI-X vector
 *
 ****************************************************************************/

void up_release_irq_msi(int *irq, int num)
{
  irqstate_t flags = spin_lock_irqsave(&g_irq_spinlock);
  int        i     = 0;

  /* Mark IRQ as MSI/MSI-X */

  for (i = 0; i < num; i++)
    {
      g_irq_priv[irq[i]].busy = false;
      g_irq_priv[irq[i]].msi  = false;
    }

  spin_unlock_irqrestore(&g_irq_spinlock, flags);
}

/****************************************************************************
 * Name: up_connect_irq
 *
 * Description:
 *   Connect MSI/MSI-X vector to irq
 *
 ****************************************************************************/

int up_connect_irq(const int *irq, int num, uintptr_t *mar, uint32_t *mdr)
{
  UNUSED(num);

  if (mar != NULL)
    {
      *mar = X86_64_MAR_DEST |
        (up_apic_cpu_id() << PCI_MSI_DATA_CPUID_SHIFT);
    }

  if (mdr != NULL)
    {
      *mdr = X86_64_MDR_TYPE | irq[0];
    }

  return OK;
}

/****************************************************************************
 * Name: up_set_irq_type
 *
 * Description:
 *   Config an IRQ trigger type.
 *
 ****************************************************************************/

int up_set_irq_type(int irq, int mode)
{
  enum ioapic_trigger_mode trigger_mode = 0;
  uint32_t maxintr;
  uint32_t data;

  /* Setup the IO-APIC, remap the interrupt to 32~ */

  maxintr = (up_ioapic_read(IOAPIC_REG_VER) >> 16) & 0xff;
  if (irq < 0 || irq - IRQ0 > maxintr)
    {
      return -EINVAL;
    }

  if (mode == IRQ_RISING_EDGE)
    {
      trigger_mode = TRIGGER_RISING_EDGE;
    }
  else if (mode == IRQ_FALLING_EDGE)
    {
      trigger_mode = TRIGGER_FALLING_EDGE;
    }
  else if (mode == IRQ_HIGH_LEVEL)
    {
      trigger_mode = TRIGGER_LEVEL_ACTIVE_HIGH;
    }
  else if (mode == IRQ_LOW_LEVEL)
    {
      trigger_mode = TRIGGER_LEVEL_ACTIVE_LOW;
    }

  data = up_ioapic_read(IOAPIC_REG_TABLE + (irq - IRQ0) * 2);

  data &= ~TRIGGER_MODE_MASK;
  data |= trigger_mode;

  up_ioapic_write(IOAPIC_REG_TABLE + (irq - IRQ0) * 2, data);

  return 0;
}

/****************************************************************************
 * Name: up_affinity_irq
 *
 * Description:
 *   Set an IRQ affinity by software.
 *
 ****************************************************************************/

void up_affinity_irq(int irq, cpu_set_t cpuset)
{
  irqstate_t flags = spin_lock_irqsave(&g_irq_spinlock);
  uint32_t data;
  int cpu;

  if (irq >= IRQ_MSI_START && irq <= g_msi_now)
    {
      /* Affinity for MSI is not supported now.
       * For x86 this must be done on PCI level as MSI/MSI-X interrupts
       * bypass IOAPIC.
       */

      spin_unlock_irqrestore(&g_irq_spinlock, flags);
      return;
    }

  for (cpu = 0; cpu < CONFIG_NCPUS; cpu++)
    {
      if (CPU_ISSET(cpu, &cpuset))
        {
          data = x86_64_cpu_to_loapic(cpu) << 24;
          up_ioapic_write(IOAPIC_REG_TABLE + (irq - IRQ0) * 2 + 1, data);
          break;
        }
    }

  spin_unlock_irqrestore(&g_irq_spinlock, flags);
}

/****************************************************************************
 * Name: x86_64_icr_write
 *
 * Description:
 *   Write ICR request
 *
 ****************************************************************************/

void x86_64_icr_write(uint8_t cpu, uint32_t delivery)
{
#ifdef CONFIG_ARCH_X86_64_X2APIC
  /* Get destination - must be LOAPIC id */

  apic_write(APIC_ICR, delivery |
             X2APIC_DESTINATION((uint64_t)x86_64_cpu_to_loapic(cpu)));
#else
  irqstate_t flags;

  /* The two writes are one request: an interrupt handler that sends an IPI
   * between them would change the destination.
   */

  flags = irq_save();

  /* The previous IPI must be sent before ICR is written again, otherwise
   * it can be lost.
   */

  while ((apic_read(APIC_ICR) & APIC_ICR_DELIVS) != 0)
    {
      __asm__ volatile("pause");
    }

  /* ICR high */

  apic_write(APIC_ICR_HIGH, APIC_DESTINATION(x86_64_cpu_to_loapic(cpu)));

  /* ICR low */

  apic_write(APIC_ICR, delivery);

  irq_restore(flags);
#endif
}
