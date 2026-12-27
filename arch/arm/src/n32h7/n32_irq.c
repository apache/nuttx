/****************************************************************************
 * arch/arm/src/n32h7/n32_irq.c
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

#include <stdint.h>
#include <assert.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>

#include <arch/irq.h>
#include <arch/arm_m/nvicpri.h>

#include "nvic.h"
#include "ram_vectors.h"
#include "arm_internal.h"

#ifdef CONFIG_N32H7_GPIO_IRQ
#  include "n32_gpio.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Get a 32-bit version of the default priority */

#define DEFPRIORITY32 \
  ( NVIC_SYSH_PRIORITY_DEFAULT << 24 | \
    NVIC_SYSH_PRIORITY_DEFAULT << 16 | \
    NVIC_SYSH_PRIORITY_DEFAULT << 8  | \
    NVIC_SYSH_PRIORITY_DEFAULT)

#define SYSPRIORITY32 \
    ( ((NVIC_SYSH_PRIORITY_MAX+NVIC_SYSH_PRIORITY_STEP) << 24) | \
      ((NVIC_SYSH_PRIORITY_MAX+NVIC_SYSH_PRIORITY_STEP) << 16) | \
      ((NVIC_SYSH_PRIORITY_MAX+NVIC_SYSH_PRIORITY_STEP) << 8)  | \
      ((NVIC_SYSH_PRIORITY_MAX+NVIC_SYSH_PRIORITY_STEP)))

/* Given the address of a NVIC ENABLE register, this is the offset to
 * the corresponding CLEAR ENABLE register.
 */

#define NVIC_ENA_OFFSET    (0)
#define NVIC_CLRENA_OFFSET (NVIC_IRQ0_31_CLEAR - NVIC_IRQ0_31_ENABLE)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: n32_dumpnvic
 *
 * Description:
 *   Dump some interesting NVIC registers
 *
 ****************************************************************************/

#if defined(CONFIG_DEBUG_IRQ_INFO)
static void n32_dumpnvic(const char *msg, int irq)
{
  irqstate_t flags;

  flags = enter_critical_section();

  irqinfo("NVIC (%s, irq=%d):\n", msg, irq);
  irqinfo("  INTCTRL:    %08x VECTAB:  %08x\n",
          getreg32(NVIC_INTCTRL), getreg32(NVIC_VECTAB));
#if 0
  irqinfo("  SYSH ENABLE MEMFAULT: %08x BUSFAULT: %08x USGFAULT: %08x "
          "SYSTICK: %08x\n",
          getreg32(NVIC_SYSHCON_MEMFAULTENA),
          getreg32(NVIC_SYSHCON_BUSFAULTENA),
          getreg32(NVIC_SYSHCON_USGFAULTENA),
          getreg32(NVIC_SYSTICK_CTRL_ENABLE));
#endif
  irqinfo("  IRQ ENABLE: %08x %08x %08x\n",
          getreg32(NVIC_IRQ0_31_ENABLE),
          getreg32(NVIC_IRQ32_63_ENABLE),
          getreg32(NVIC_IRQ64_95_ENABLE));
  irqinfo("  SYSH_PRIO:  %08x %08x %08x\n",
          getreg32(NVIC_SYSH4_7_PRIORITY),
          getreg32(NVIC_SYSH8_11_PRIORITY),
          getreg32(NVIC_SYSH12_15_PRIORITY));
  irqinfo("  IRQ PRIO:   %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ0_3_PRIORITY),
          getreg32(NVIC_IRQ4_7_PRIORITY),
          getreg32(NVIC_IRQ8_11_PRIORITY),
          getreg32(NVIC_IRQ12_15_PRIORITY));
#if N32H7_IRQ_NEXTINTS > 15
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ16_19_PRIORITY),
          getreg32(NVIC_IRQ20_23_PRIORITY),
          getreg32(NVIC_IRQ24_27_PRIORITY),
          getreg32(NVIC_IRQ28_31_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 31
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ32_35_PRIORITY),
          getreg32(NVIC_IRQ36_39_PRIORITY),
          getreg32(NVIC_IRQ40_43_PRIORITY),
          getreg32(NVIC_IRQ44_47_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 47
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ48_51_PRIORITY),
          getreg32(NVIC_IRQ52_55_PRIORITY),
          getreg32(NVIC_IRQ56_59_PRIORITY),
          getreg32(NVIC_IRQ60_63_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 63
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ64_67_PRIORITY),
          getreg32(NVIC_IRQ68_71_PRIORITY),
          getreg32(NVIC_IRQ72_75_PRIORITY),
          getreg32(NVIC_IRQ76_79_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 79
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ80_83_PRIORITY),
          getreg32(NVIC_IRQ84_87_PRIORITY),
          getreg32(NVIC_IRQ88_91_PRIORITY),
          getreg32(NVIC_IRQ92_95_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 95
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ96_99_PRIORITY),
          getreg32(NVIC_IRQ100_103_PRIORITY),
          getreg32(NVIC_IRQ104_107_PRIORITY),
          getreg32(NVIC_IRQ108_111_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 111
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ112_115_PRIORITY),
          getreg32(NVIC_IRQ116_119_PRIORITY),
          getreg32(NVIC_IRQ120_123_PRIORITY),
          getreg32(NVIC_IRQ124_127_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 127
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ128_131_PRIORITY),
          getreg32(NVIC_IRQ132_135_PRIORITY),
          getreg32(NVIC_IRQ136_139_PRIORITY),
          getreg32(NVIC_IRQ140_143_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 143
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ144_147_PRIORITY),
          getreg32(NVIC_IRQ148_151_PRIORITY),
          getreg32(NVIC_IRQ152_155_PRIORITY),
          getreg32(NVIC_IRQ156_159_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 159
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ160_163_PRIORITY),
          getreg32(NVIC_IRQ164_167_PRIORITY),
          getreg32(NVIC_IRQ168_171_PRIORITY),
          getreg32(NVIC_IRQ172_175_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 175
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ176_179_PRIORITY),
          getreg32(NVIC_IRQ180_183_PRIORITY),
          getreg32(NVIC_IRQ184_187_PRIORITY),
          getreg32(NVIC_IRQ188_191_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 191
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ192_195_PRIORITY),
          getreg32(NVIC_IRQ196_199_PRIORITY),
          getreg32(NVIC_IRQ200_203_PRIORITY),
          getreg32(NVIC_IRQ204_207_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 207
  irqinfo("              %08x %08x %08x %08x\n",
          getreg32(NVIC_IRQ208_211_PRIORITY),
          getreg32(NVIC_IRQ212_215_PRIORITY),
          getreg32(NVIC_IRQ216_219_PRIORITY),
          getreg32(NVIC_IRQ220_223_PRIORITY));
#endif
#if N32H7_IRQ_NEXTINTS > 223
  irqinfo("              %08x %08x %08x\n",
          getreg32(NVIC_IRQ224_227_PRIORITY),
          getreg32(NVIC_IRQ228_231_PRIORITY),
          getreg32(NVIC_IRQ232_235_PRIORITY));
#else
#  error "Missing logic"
#endif

  /* TODO: Make sure this covers all interrupts that are available. */

  leave_critical_section(flags);
}
#else
#  define n32_dumpnvic(msg, irq)
#endif

/****************************************************************************
 * Name: n32_nmi, n32_pendsv, n32_pendsv, n32_reserved
 *
 * Description:
 *   Handlers for various exceptions.  None are handled and all are fatal
 *   error conditions.  The only advantage these provided over the default
 *   unexpected interrupt handler is that they provide a diagnostic output.
 *
 ****************************************************************************/

#ifdef CONFIG_DEBUG_FEATURES
static int n32_nmi(int irq, void *context, void *arg)
{
  up_irq_save();
  _err("PANIC!!! NMI received\n");
  PANIC();
  return 0;
}

static int n32_pendsv(int irq, void *context, void *arg)
{
  up_irq_save();
  _err("PANIC!!! PendSV received\n");
  PANIC();
  return 0;
}

static int n32_reserved(int irq, void *context, void *arg)
{
  up_irq_save();
  _err("PANIC!!! Reserved interrupt\n");
  PANIC();
  return 0;
}
#endif

/****************************************************************************
 * Name: n32_prioritize_syscall
 *
 * Description:
 *   Set the priority of an exception.  This function may be needed
 *   internally even if support for prioritized interrupts is not enabled.
 *
 ****************************************************************************/

static inline void n32_prioritize_syscall(int priority)
{
  uint32_t regval;

  /* SVCALL is system handler 11 */

  regval  = getreg32(NVIC_SYSH8_11_PRIORITY);
  regval &= ~NVIC_SYSH_PRIORITY_PR11_MASK;
  regval |= (priority << NVIC_SYSH_PRIORITY_PR11_SHIFT);
  putreg32(regval, NVIC_SYSH8_11_PRIORITY);
}

/****************************************************************************
 * Name: n32_irqinfo
 *
 * Description:
 *   Given an IRQ number, provide the register and bit setting to enable or
 *   disable the irq.
 *
 ****************************************************************************/

static int n32_irqinfo(int irq, uintptr_t *regaddr, uint32_t *bit,
                       uintptr_t offset)
{
  unsigned int extint = irq - N32_IRQ_FIRST;

  DEBUGASSERT(irq >= N32_IRQ_NMI && irq < NR_IRQS);

  /* Check for external interrupt */

  if (irq >= N32_IRQ_FIRST)
    {
#if N32H7_IRQ_NEXTINTS <= 32
      if (extint < N32H7_IRQ_NEXTINTS)
        {
          *regaddr = (NVIC_IRQ0_31_ENABLE + offset);
          *bit     = 1 << extint;
        }
      else
#elif N32H7_IRQ_NEXTINTS <= 64
      if (extint < 32)
        {
          *regaddr = (NVIC_IRQ0_31_ENABLE + offset);
          *bit     = 1 << extint;
        }
      else if (extint < N32H7_IRQ_NEXTINTS)
        {
          *regaddr = (NVIC_IRQ32_63_ENABLE + offset);
          *bit     = 1 << (extint - 32);
        }
      else
#elif N32H7_IRQ_NEXTINTS <= 96
      if (extint < 32)
        {
          *regaddr = (NVIC_IRQ0_31_ENABLE + offset);
          *bit     = 1 << extint;
        }
      else if (extint < 64)
        {
          *regaddr = (NVIC_IRQ32_63_ENABLE + offset);
          *bit     = 1 << (extint - 32);
        }
      else if (extint < N32H7_IRQ_NEXTINTS)
        {
          *regaddr = (NVIC_IRQ64_95_ENABLE + offset);
          *bit     = 1 << (extint - 64);
        }
      else
#elif N32H7_IRQ_NEXTINTS <= 128
      if (extint < 32)
        {
          *regaddr = (NVIC_IRQ0_31_ENABLE + offset);
          *bit     = 1 << extint;
        }
      else if (extint < 64)
        {
          *regaddr = (NVIC_IRQ32_63_ENABLE + offset);
          *bit     = 1 << (extint - 32);
        }
      else if (extint < 96)
        {
          *regaddr = (NVIC_IRQ64_95_ENABLE + offset);
          *bit     = 1 << (extint - 64);
        }
      else if (extint < N32H7_IRQ_NEXTINTS)
        {
          *regaddr = (NVIC_IRQ96_127_ENABLE + offset);
          *bit     = 1 << (extint - 96);
        }
      else
#elif N32H7_IRQ_NEXTINTS <= 160
      if (extint < 32)
        {
          *regaddr = (NVIC_IRQ0_31_ENABLE + offset);
          *bit     = 1 << extint;
        }
      else if (extint < 64)
        {
          *regaddr = (NVIC_IRQ32_63_ENABLE + offset);
          *bit     = 1 << (extint - 32);
        }
      else if (extint < 96)
        {
          *regaddr = (NVIC_IRQ64_95_ENABLE + offset);
          *bit     = 1 << (extint - 64);
        }
      else if (extint < 128)
        {
          *regaddr = (NVIC_IRQ96_127_ENABLE + offset);
          *bit     = 1 << (extint - 96);
        }
      else if (extint < N32H7_IRQ_NEXTINTS)
        {
          *regaddr = (NVIC_IRQ128_159_ENABLE + offset);
          *bit     = 1 << (extint - 128);
        }
      else
#elif N32H7_IRQ_NEXTINTS <= 192
      if (extint < 32)
        {
          *regaddr = (NVIC_IRQ0_31_ENABLE + offset);
          *bit     = 1 << extint;
        }
      else if (extint < 64)
        {
          *regaddr = (NVIC_IRQ32_63_ENABLE + offset);
          *bit     = 1 << (extint - 32);
        }
      else if (extint < 96)
        {
          *regaddr = (NVIC_IRQ64_95_ENABLE + offset);
          *bit     = 1 << (extint - 64);
        }
      else if (extint < 128)
        {
          *regaddr = (NVIC_IRQ96_127_ENABLE + offset);
          *bit     = 1 << (extint - 96);
        }
      else if (extint < 160)
        {
          *regaddr = (NVIC_IRQ128_159_ENABLE + offset);
          *bit     = 1 << (extint - 128);
        }
      else if (extint < N32H7_IRQ_NEXTINTS)
        {
          *regaddr = (NVIC_IRQ160_191_ENABLE + offset);
          *bit     = 1 << (extint - 160);
        }
      else
#elif N32H7_IRQ_NEXTINTS <= 224
      if (extint < 32)
        {
          *regaddr = (NVIC_IRQ0_31_ENABLE + offset);
          *bit     = 1 << extint;
        }
      else if (extint < 64)
        {
          *regaddr = (NVIC_IRQ32_63_ENABLE + offset);
          *bit     = 1 << (extint - 32);
        }
      else if (extint < 96)
        {
          *regaddr = (NVIC_IRQ64_95_ENABLE + offset);
          *bit     = 1 << (extint - 64);
        }
      else if (extint < 128)
        {
          *regaddr = (NVIC_IRQ96_127_ENABLE + offset);
          *bit     = 1 << (extint - 96);
        }
      else if (extint < 160)
        {
          *regaddr = (NVIC_IRQ128_159_ENABLE + offset);
          *bit     = 1 << (extint - 128);
        }
      else if (extint < 192)
        {
          *regaddr = (NVIC_IRQ160_191_ENABLE + offset);
          *bit     = 1 << (extint - 160);
        }
      else if (extint < N32H7_IRQ_NEXTINTS)
        {
          *regaddr = (NVIC_IRQ192_223_ENABLE + offset);
          *bit     = 1 << (extint - 192);
        }
      else
#elif N32H7_IRQ_NEXTINTS <= 256
      if (extint < 32)
        {
          *regaddr = (NVIC_IRQ0_31_ENABLE + offset);
          *bit     = 1 << extint;
        }
      else if (extint < 64)
        {
          *regaddr = (NVIC_IRQ32_63_ENABLE + offset);
          *bit     = 1 << (extint - 32);
        }
      else if (extint < 96)
        {
          *regaddr = (NVIC_IRQ64_95_ENABLE + offset);
          *bit     = 1 << (extint - 64);
        }
      else if (extint < 128)
        {
          *regaddr = (NVIC_IRQ96_127_ENABLE + offset);
          *bit     = 1 << (extint - 96);
        }
      else if (extint < 160)
        {
          *regaddr = (NVIC_IRQ128_159_ENABLE + offset);
          *bit     = 1 << (extint - 128);
        }
      else if (extint < 192)
        {
          *regaddr = (NVIC_IRQ160_191_ENABLE + offset);
          *bit     = 1 << (extint - 160);
        }
      else if (extint < N32H7_IRQ_NEXTINTS)
        {
          *regaddr = (NVIC_IRQ192_223_ENABLE + offset);
          *bit     = 1 << (extint - 192);
        }
      else
#else
#  warning Missing logic
#endif
        {
          return ERROR; /* Invalid interrupt */
        }
    }

  /* Handle processor exceptions.  Only a few can be disabled */

  else
    {
      *regaddr = NVIC_SYSHCON;
      if (irq == N32_IRQ_MEMFAULT)
        {
          *bit = NVIC_SYSHCON_MEMFAULTENA;
        }
      else if (irq == N32_IRQ_BUSFAULT)
        {
          *bit = NVIC_SYSHCON_BUSFAULTENA;
        }
      else if (irq == N32_IRQ_USAGEFAULT)
        {
          *bit = NVIC_SYSHCON_USGFAULTENA;
        }
      else if (irq == N32_IRQ_SYSTICK)
        {
          *regaddr = NVIC_SYSTICK_CTRL;
          *bit = NVIC_SYSTICK_CTRL_ENABLE;
        }
      else
        {
          return ERROR; /* Invalid or unsupported exception */
        }
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_irqinitialize
 *
 * Description:
 *   Initialize the NVIC interrupt controller.
 *
 ****************************************************************************/

void up_irqinitialize(void)
{
  uintptr_t regaddr;
  int nintlines;
  int i;

  /* The NVIC ICTR register (bits 0-4) holds the number of interrupt
   * lines that the NVIC supports, defined in groups of 32. That is,
   * the total number of interrupt lines is up to (32*(INTLINESNUM+1)).
   *
   *  0 -> 32 interrupt lines, 1 enable register,   8 priority registers
   *  1 -> 64 "       " "   ", 2 enable registers, 16 priority registers
   *  2 -> 96 "       " "   ", 3 enable registers, 24 priority registers
   *  ...
   */

  nintlines = (getreg32(NVIC_ICTR) & NVIC_ICTR_INTLINESNUM_MASK) + 1;

  /* Disable all interrupts.  There are nintlines interrupt enable
   * registers.
   */

  for (i = nintlines, regaddr = NVIC_IRQ0_31_CLEAR;
       i > 0;
       i--, regaddr += 4)
    {
      putreg32(0xffffffff, regaddr);
    }

  /* Make sure that we are using the correct vector table.  The default
   * vector address is 0x0000:0000 but if we are executing code that is
   * positioned in SRAM or in external FLASH, then we may need to reset
   * the interrupt vector so that it refers to the table in SRAM or in
   * external FLASH.
   */

  putreg32((uint32_t)_vectors, NVIC_VECTAB);

#ifdef CONFIG_ARCH_RAMVECTORS
  /* If CONFIG_ARCH_RAMVECTORS is defined, then we are using a RAM-based
   * vector table that requires special initialization.
   */

  arm_ramvec_initialize();
#endif

  /* Set all interrupts (and exceptions) to the default priority */

  putreg32(SYSPRIORITY32, NVIC_SYSH4_7_PRIORITY);
  putreg32(DEFPRIORITY32, NVIC_SYSH8_11_PRIORITY);
  putreg32(DEFPRIORITY32, NVIC_SYSH12_15_PRIORITY);

  /* Now set all of the interrupt lines to the default priority.  There are
   * nintlines * 8 priority registers.
   */

  for (i = (nintlines << 3), regaddr = NVIC_IRQ0_3_PRIORITY;
       i > 0;
       i--, regaddr += 4)
    {
      putreg32(DEFPRIORITY32, regaddr);
    }

  /* Attach the SVCall and Hard Fault exception handlers.  The SVCall
   * exception is used for performing context switches; The Hard Fault
   * must also be caught because a SVCall may show up as a Hard Fault
   * under certain conditions.
   */

  irq_attach(N32_IRQ_SVCALL, arm_svcall, NULL);
  irq_attach(N32_IRQ_HARDFAULT, arm_hardfault, NULL);

  /* Set the priority of the SVCall interrupt */

#ifdef CONFIG_ARCH_IRQPRIO
  /* up_prioritize_irq(N32_IRQ_PENDSV, NVIC_SYSH_PRIORITY_MIN); */
#endif
  n32_prioritize_syscall(NVIC_SYSH_SVCALL_PRIORITY);

  /* If the MPU is enabled, then attach and enable the Memory Management
   * Fault handler.
   */

#ifdef CONFIG_ARM_MPU
  irq_attach(N32_IRQ_MEMFAULT, arm_memfault, NULL);
  up_enable_irq(N32_IRQ_MEMFAULT);
#endif

  /* Attach all other processor exceptions (except reset and sys tick) */

#ifdef CONFIG_DEBUG_FEATURES
  irq_attach(N32_IRQ_NMI, n32_nmi, NULL);
#ifndef CONFIG_ARM_MPU
  irq_attach(N32_IRQ_MEMFAULT, arm_memfault, NULL);
#endif
  irq_attach(N32_IRQ_BUSFAULT, arm_busfault, NULL);
  irq_attach(N32_IRQ_USAGEFAULT, arm_usagefault, NULL);
  irq_attach(N32_IRQ_PENDSV, n32_pendsv, NULL);
  arm_enable_dbgmonitor();
  irq_attach(N32_IRQ_DBGMONITOR, arm_dbgmonitor, NULL);
  irq_attach(N32_IRQ_RESERVED, n32_reserved, NULL);
#endif

  n32_dumpnvic("initial", NR_IRQS);

#ifndef CONFIG_SUPPRESS_INTERRUPTS
  /* Initialize logic to support a second level of interrupt decoding for
   * GPIO pins.
   */

#ifdef CONFIG_N32H7_GPIO_IRQ
  n32_gpioirqinitialize();
#endif

  /* And finally, enable interrupts */

  arm_color_intstack();
  up_irq_enable();
#endif
}

/****************************************************************************
 * Name: up_disable_irq
 *
 * Description:
 *   Disable the IRQ specified by 'irq'
 *
 ****************************************************************************/

void up_disable_irq(int irq)
{
  uintptr_t regaddr;
  uint32_t regval;
  uint32_t bit;

  if (n32_irqinfo(irq, &regaddr, &bit, NVIC_CLRENA_OFFSET) == 0)
    {
      /* Modify the appropriate bit in the register to disable the interrupt.
       * For normal interrupts, we need to set the bit in the associated
       * Interrupt Clear Enable register.  For other exceptions, we need to
       * clear the bit in the System Handler Control and State Register.
       */

      if (irq >= N32_IRQ_FIRST)
        {
          putreg32(bit, regaddr);
        }
      else
        {
          regval  = getreg32(regaddr);
          regval &= ~bit;
          putreg32(regval, regaddr);
        }
    }
#ifdef CONFIG_N32H7_GPIO_IRQ
  else
    {
      /* Maybe it is a (derived) GPIO IRQ */

      n32_gpioirqdisable(irq);
    }
#endif

#if 0 /* Might be useful in early bring-up */
  n32_dumpnvic("disable", irq);
#endif
}

/****************************************************************************
 * Name: up_enable_irq
 *
 * Description:
 *   Enable the IRQ specified by 'irq'
 *
 ****************************************************************************/

void up_enable_irq(int irq)
{
  uintptr_t regaddr;
  uint32_t regval;
  uint32_t bit;

  if (n32_irqinfo(irq, &regaddr, &bit, NVIC_ENA_OFFSET) == 0)
    {
      /* Modify the appropriate bit in the register to enable the interrupt.
       * For normal interrupts, we need to set the bit in the associated
       * Interrupt Set Enable register.  For other exceptions, we need to
       * set the bit in the System Handler Control and State Register.
       */

      if (irq >= N32_IRQ_FIRST)
        {
          putreg32(bit, regaddr);
        }
      else
        {
          regval  = getreg32(regaddr);
          regval |= bit;
          putreg32(regval, regaddr);
        }
    }
#ifdef CONFIG_N32H7_GPIO_IRQ
  else
    {
      /* Maybe it is a (derived) GPIO IRQ */

      n32_gpioirqenable(irq);
    }
#endif

#if 0 /* Might be useful in early bring-up */
  n32_dumpnvic("enable", irq);
#endif
}

/****************************************************************************
 * Name: arm_ack_irq
 *
 * Description:
 *   Acknowledge the IRQ
 *
 ****************************************************************************/

void arm_ack_irq(int irq)
{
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
  uint32_t regaddr;
  uint32_t regval;
  int shift;

  DEBUGASSERT(irq >= N32_IRQ_MEMFAULT && irq < NR_IRQS &&
              (unsigned)priority <= NVIC_SYSH_PRIORITY_MIN);

  if (irq < N32_IRQ_FIRST)
    {
      /* NVIC_SYSH_PRIORITY() maps {0..15} to one of three priority
       * registers (0-3 are invalid)
       */

      regaddr = NVIC_SYSH_PRIORITY(irq);
      irq    -= 4;
    }
  else
    {
      /* NVIC_IRQ_PRIORITY() maps {0..} to one of many priority registers */

      irq    -= N32_IRQ_FIRST;
      regaddr = NVIC_IRQ_PRIORITY(irq);
    }

  regval      = getreg32(regaddr);
  shift       = ((irq & 3) << 3);
  regval     &= ~(0xff << shift);
  regval     |= (priority << shift);
  putreg32(regval, regaddr);

  n32_dumpnvic("prioritize", irq);
  return OK;
}
#endif
