/****************************************************************************
 * arch/arm/src/arm_a_r/arm_cpuidlestack.c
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

#include <sys/types.h>
#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/sched.h>

#include "smp.h"
#include "arm_internal.h"

#ifndef CONFIG_UP
/****************************************************************************
 * Private Data
 ****************************************************************************/

static const uint32_t *g_cpu_stackalloc[CONFIG_NCPUS] =
{
    0
#if CONFIG_NCPUS > 1
  , g_cpu1_idlestack
#if CONFIG_NCPUS > 2
  , g_cpu2_idlestack
#if CONFIG_NCPUS > 3
  , g_cpu3_idlestack
#if CONFIG_NCPUS > 4
  , g_cpu4_idlestack
#if CONFIG_NCPUS > 5
  , g_cpu5_idlestack
#if CONFIG_NCPUS > 6
  , g_cpu6_idlestack
#if CONFIG_NCPUS > 7
  , g_cpu7_idlestack
#endif /* CONFIG_NCPUS > 7 */
#endif /* CONFIG_NCPUS > 6 */
#endif /* CONFIG_NCPUS > 5 */
#endif /* CONFIG_NCPUS > 4 */
#endif /* CONFIG_NCPUS > 3 */
#endif /* CONFIG_NCPUS > 2 */
#endif /* CONFIG_NCPUS > 1 */
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_cpu_idlestack
 *
 * Description:
 *   Allocate a stack for the CPU[n] IDLE task (n > 0) if appropriate and
 *   setup up stack-related information in the IDLE task's TCB.  This
 *   function is always called before up_cpu_start().  This function is
 *   only called for the CPU's initial IDLE task; up_create_task is used for
 *   all normal tasks, pthreads, and kernel threads for all CPUs.
 *
 *   The initial IDLE task is a special case because the CPUs can be started
 *   in different wans in different environments:
 *
 *   1. The CPU may already have been started and waiting in a low power
 *      state for up_cpu_start().  In this case, the IDLE thread's stack
 *      has already been allocated and is already in use.  Here
 *      up_cpu_idlestack() only has to provide information about the
 *      already allocated stack.
 *
 *   2. The CPU may be disabled but started when up_cpu_start() is called.
 *      In this case, a new stack will need to be created for the IDLE
 *      thread and this function is then equivalent to:
 *
 *      return up_create_stack(tcb, stack_size, TCB_FLAG_TTYPE_KERNEL);
 *
 *   The following TCB fields must be initialized by this function:
 *
 *   - adj_stack_size: Stack size after adjustment for hardware, processor,
 *     etc.  This value is retained only for debug purposes.
 *   - stack_alloc_ptr: Pointer to allocated stack
 *   - stack_base_ptr: Adjusted stack base pointer after the TLS Data and
 *     Arguments has been removed from the stack allocation.
 *
 * Input Parameters:
 *   - cpu:         CPU index that indicates which CPU the IDLE task is
 *                  being created for.
 *   - tcb:         The TCB of new CPU IDLE task
 *   - stack_size:  The requested stack size for the IDLE task.  At least
 *                  this much must be allocated.  This should be
 *                  CONFIG_SMP_STACK_SIZE.
 *
 ****************************************************************************/

int up_cpu_idlestack(int cpu, struct tcb_s *tcb, size_t stack_size)
{
  uintptr_t stack_alloc;

  DEBUGASSERT(cpu >= 0 && cpu < CONFIG_NCPUS && tcb != NULL);

  /* Get the top of the stack */

  if (cpu == 0)
    {
      stack_alloc = (uintptr_t)g_idle_topstack - CONFIG_IDLETHREAD_STACKSIZE;
    }
  else
    {
      stack_alloc = (uintptr_t)g_cpu_stackalloc[cpu];
    }

  DEBUGASSERT(STACKFRAME_IS_ALIGNED(stack_alloc));

  tcb->adj_stack_size  = stack_size;
  tcb->stack_alloc_ptr = (void *)stack_alloc;
  tcb->stack_base_ptr  = tcb->stack_alloc_ptr;

  return OK;
}
#else
int up_cpu_idlestack(int cpu, struct tcb_s *tcb, size_t stack_size)
{
  uintptr_t stack_alloc;

  DEBUGASSERT(tcb != NULL);

  /* Get the top of the stack */

  stack_alloc = (uintptr_t)g_idle_topstack - CONFIG_IDLETHREAD_STACKSIZE;
  DEBUGASSERT(STACKFRAME_IS_ALIGNED(stack_alloc));

  tcb->adj_stack_size  = stack_size;
  tcb->stack_alloc_ptr = (void *)stack_alloc;
  tcb->stack_base_ptr  = tcb->stack_alloc_ptr;

  return OK;
}
#endif
