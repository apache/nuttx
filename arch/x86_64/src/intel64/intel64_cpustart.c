/****************************************************************************
 * arch/x86_64/src/intel64/intel64_cpustart.c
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

#include <assert.h>
#include <nuttx/debug.h>

#include <arch/arch.h>
#include <arch/irq.h>
#include <nuttx/arch.h>
#include <nuttx/spinlock.h>
#include <nuttx/tls.h>

#include "sched/sched.h"
#include "init/init.h"

#include "x86_64_internal.h"

#include "intel64_lowsetup.h"
#include "intel64_cpu.h"
#include "intel64_hwp.h"
#include "x86_64_hwdebug.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

/****************************************************************************
 * External functions
 ****************************************************************************/

extern void __ap_entry(void);
extern uint64_t get_tsc_adjust(void);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: x86_64_ap_startup
 *
 * Description:
 *   Startup AP CPU
 *
 ****************************************************************************/

static int x86_64_ap_startup(int cpu)
{
  uint64_t vect = 0;

  sinfo("cpu=%d\n", cpu);

  /* Get the AP trampoline from a fixed address */

  vect = (uint32_t)((uintptr_t)&__ap_entry) >> 12;

  /* Send an INIT IPI to the CPU */

  x86_64_icr_write(cpu, APIC_ICR_INIT | APIC_ICR_ASSERT | APIC_ICR_LEVEL);

  /* Wait for 10 ms */

  up_mdelay(10);
  UP_DMB();

  /* Send an STARTUP IPI to the CPU */

  x86_64_icr_write(cpu, APIC_ICR_STARTUP | vect);

  /* Wait for AP ready */

  do
    {
      up_udelay(300);
      UP_DMB();
      sinfo("wait for startup cpu=%d...\n", cpu);
    }
  while (x86_64_cpu_ready_get(cpu) == false);

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: x86_64_cpu_boot
 *
 * Description:
 *   Boot handler for AP core[cpu]
 *
 * Input Parameters:
 *   lapic_id - The local APIC ID index of the CPU being started.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

noinstrument_function
void x86_64_ap_boot(void)
{
  struct tcb_s *tcb;
  uint8_t cpu = 0;

  /* Get CPU ID */

  cpu = x86_64_cpu_count_get();

  /* Store CPU private data before anything else: up_cpu_index() reads it,
   * and every C function may reach it through syslog or an instrumentation
   * hook.
   */

  x86_64_cpu_priv_set(cpu);

  /* Do some checking on CPU compatibilities at the top of this function */

  x86_64_check_and_enable_capability();

  /* Reload the GDTR with mapped high memory address */

  setgdt((void *)g_gdt64, (uintptr_t)(&g_gdt64_low_end - &g_gdt64_low) - 1);

  tcb = current_task(cpu);
  UNUSED(tcb);
  up_update_task(tcb);

#ifdef CONFIG_SCHED_THREAD_LOCAL
  /* Make sure that FS_BASE is not null */

  x86_64_tp_boot(cpu);
#endif
#ifdef CONFIG_ARCH_SAFE_STACK
  __safestack_unsafe_stack_ptr = (void *)x86_64_idle_topstack(cpu);
#endif

  /* Configure interrupts */

  up_irqinitialize();

#ifdef CONFIG_SCHED_INSTRUMENTATION
  /* Notify that this CPU has started */

  sched_note_cpu_started(tcb);
#endif

  sinfo("cpu=%d\n", cpu);

#ifdef CONFIG_STACK_COLORATION
  /* If stack debug is enabled, then fill the stack with a
   * recognizable value that we can use later to test for high
   * water marks.
   */

  /* The TLS block at the stack bottom is already live (thread pointer
   * and canary guard), so colour only the part above it.
   */

  x86_64_stack_color((FAR uint8_t *)tcb->stack_alloc_ptr +
                     STACKFRAME_ALIGN_UP(tls_size()), 0);
#endif

  intel64_timer_secondary_init();

  /* CPU ready */

  x86_64_cpu_ready_set(cpu);

  /* Revoke the lower memory if all CPUs are up */

  if (x86_64_cpu_count_get() >= CPU_SETSIZE)
    {
      __revoke_low_memory();
    }

#ifdef CONFIG_ARCH_HAVE_DEBUG
  /* Initialize hardware debug interface */

  x86_64_hwdebug_init();
#endif

#ifdef CONFIG_ARCH_HAVE_HWP
  intel64_hwp_init();
#endif

  /* Then transfer control to the IDLE task */

  nx_idle_trampoline();
}

/****************************************************************************
 * Name: up_cpu_start
 *
 * Description:
 *   In an SMP configuration, only one CPU is initially active (CPU 0).
 *   System initialization occurs on that single thread. At the completion of
 *   the initialization of the OS, just before beginning normal multitasking,
 *   the additional CPUs would be started by calling this function.
 *
 *   Each CPU is provided the entry point to its IDLE task when started.  A
 *   TCB for each CPU's IDLE task has been initialized and placed in the
 *   CPU's g_assignedtasks[cpu] list.  No stack has been allocated or
 *   initialized.
 *
 *   The OS initialization logic calls this function repeatedly until each
 *   CPU has been started, 1 through (CPU_SETSIZE-1).
 *
 * Input Parameters:
 *   cpu - The index of the CPU being started.  This will be a numeric
 *         value in the range of one to (CPU_SETSIZE-1).
 *         (CPU 0 is already active)
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_cpu_start(int cpu)
{
  int ret = OK;

  if (cpu != 0)
    {
      /* Startup AP core */

      ret = x86_64_ap_startup(cpu);
    }

  return ret;
}
