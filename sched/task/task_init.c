/****************************************************************************
 * sched/task/task_init.c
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
#include <stdint.h>
#include <sched.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/arch.h>
#include <nuttx/queue.h>
#include <nuttx/addrenv.h>
#include <nuttx/sched.h>
#include <nuttx/trace.h>
#include <nuttx/environ.h>

#include "sched/sched.h"
#include "group/group.h"
#include "task/task.h"
#include "tls/tls.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxtask_drop_child
 *
 * Description:
 *   Remove the child entry that nxtask_setup_scheduler() added to the
 *   group of the caller, for a new task that never ran.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_HAVE_PARENT
static void nxtask_drop_child(FAR struct tcb_s *tcb)
{
  FAR struct task_group_s *pgrp = this_task()->group;
#  ifndef CONFIG_SCHED_CHILD_STATUS
  irqstate_t flags;
#  endif

#  ifdef CONFIG_SCHED_CHILD_STATUS
  group_free_child(group_remove_child(pgrp, tcb->pid));
#  else
  flags = spin_lock_irqsave(&pgrp->tg_lock);
  if (pgrp->tg_nchildren > 0)
    {
      pgrp->tg_nchildren--;
    }

  spin_unlock_irqrestore(&pgrp->tg_lock, flags);
#  endif
}
#else
#  define nxtask_drop_child(tcb)
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxtask_init_with_heapsize
 *
 * Description:
 *   This function initializes a Task Control Block (TCB) in preparation for
 *   starting a new thread.  It performs a subset of the functionality of
 *   task_create()
 *
 *   Unlike task_create():
 *     1. Allocate the TCB.  The pre-allocated TCB is passed in argv.
 *     2. Allocate the stack.  The pre-allocated stack is passed in argv.
 *     3. Activate the task. This must be done by calling nxtask_activate().
 *
 *   Certain fields of the pre-allocated TCB may be set to change the
 *   nature of the created task.  For example:
 *
 *     - Task type may be set in the TCB flags to create kernel thread
 *
 * Input Parameters:
 *   tcb        - Address of the new task's TCB
 *   name       - Name of the new task (not used)
 *   priority   - Priority of the new task
 *   stack      - Start of the pre-allocated stack
 *   stack_size - Size (in bytes) of the stack allocated
 *   entry      - Application start point of the new task
 *   argv       - A pointer to an array of input parameters.  The array
 *                should be terminated with a NULL argv[] value. If no
 *                parameters are required, argv may be NULL.
 *   heapsize   - Size of the task's private heap, or 0 for the default
 *
 * Returned Value:
 *   OK on success; negative error value on failure appropriately.  (See
 *   nxtask_setup_scheduler() for possible failure conditions).  On failure,
 *   nxtask_init() undoes what it did (the PID, the inactive task list,
 *   the kernel stack, the group) and the caller frees the TCB with
 *   kmm_free(), and a pre-allocated stack.
 *
 ****************************************************************************/

int nxtask_init_with_heapsize(FAR struct tcb_s *tcb, const char *name,
                              int priority, FAR void *stack,
                              uint32_t stack_size, main_t entry,
                              FAR char * const argv[],
                              FAR char * const envp[],
                              FAR const posix_spawn_file_actions_t *actions,
                              size_t heapsize)
{
  uint8_t ttype = tcb->flags & TCB_FLAG_TTYPE_MASK;
  int ret;

  sched_trace_begin();

#ifndef CONFIG_DISABLE_PTHREAD
  /* Only tasks and kernel threads can be initialized in this way */

  DEBUGASSERT(tcb && ttype != TCB_FLAG_TTYPE_PTHREAD);
#endif

#ifdef CONFIG_TLS_ALIGNED
  /* The TLS alignment limits the size of the stack */

  if (stack_size > TLS_MAXSTACK)
    {
      sched_trace_end();
      return -EINVAL;
    }
#endif

  /* A pre-allocated stack must have the alignment that up_use_stack() and
   * the TLS need (with CONFIG_TLS_ALIGNED, the TLS alignment).
   */

  if (stack != NULL && !STACK_IS_ALIGNED(stack))
    {
      sched_trace_end();
      return -EINVAL;
    }

#ifdef CONFIG_ARCH_ADDRENV
  /* Kernel threads do not own any address environment */

  if (ttype == TCB_FLAG_TTYPE_TASK && tcb->addrenv_curr == NULL)
    {
      FAR struct addrenv_s *addrenv = addrenv_allocate();

      if (addrenv == NULL)
        {
          ret = -ENOMEM;
          goto errout;
        }

      addrenv_attach(tcb, addrenv);
    }
#endif

  /* Create a new task group */

  ret = group_allocate(tcb, tcb->flags, heapsize, NULL, NULL);
  if (ret < 0)
    {
      goto errout;
    }

#ifndef CONFIG_DISABLE_PTHREAD
  /* Initialize the task join */

  nxtask_joininit(tcb);
#endif

  nxsem_init(&tcb->exit_sem, 0, 0);

  /* Duplicate the parent tasks environment */

  ret = env_dup(tcb->group->tg_info, envp);
  if (ret < 0)
    {
      goto errout_with_group;
    }

  /* Associate file descriptors with the new task */

  ret = group_setuptaskfiles(tcb, actions, true);
  if (ret < 0)
    {
      goto errout_with_group;
    }

  /* Set the task name */

  nxtask_setup_name(tcb, name);

  if (stack)
    {
      /* Use pre-allocated stack */

      ret = up_use_stack(tcb, stack, stack_size);
    }
  else
    {
      /* Allocate the stack for the TCB */

      ret = up_create_stack(tcb, stack_size, ttype);
    }

  if (ret < OK)
    {
      goto errout_with_group;
    }

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_ARCH_KERNEL_STACK)
  /* Allocate the kernel stack */

  if (ttype != TCB_FLAG_TTYPE_KERNEL)
    {
      ret = up_addrenv_kstackalloc(tcb);
      if (ret < 0)
        {
          goto errout_with_group;
        }
    }
#endif

  /* Initialize the task control block */

  ret = nxtask_setup_scheduler(tcb, priority, nxtask_start,
                               entry, ttype);
  if (ret < OK)
    {
      goto errout_with_group;
    }

  /* Initialize thread local storage */

  ret = tls_init_info(tcb);
  if (ret < OK)
    {
      goto errout_with_group;
    }

  /* Setup to pass parameters to the new task */

  ret = nxtask_setup_stackargs(tcb, name, argv);
  if (ret < OK)
    {
      goto errout_with_group;
    }

  /* Now we have enough in place that we can join the group */

  group_initialize(tcb);
  sched_trace_end();
  return ret;

errout_with_group:
  if (tcb->pid != 0)
    {
      irqstate_t flags;

      /* nxtask_setup_scheduler() gave the TCB a PID and put it on the
       * inactive task list.  The caller frees the TCB: take it off both.
       */

      flags = enter_critical_section();
      dq_rem((FAR dq_entry_t *)tcb, list_inactivetasks());
      leave_critical_section(flags);

      nxtask_drop_child(tcb);
      nxsched_releasepid(tcb->pid);
      tcb->pid = 0;
    }

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_ARCH_KERNEL_STACK)
  up_addrenv_kstackfree(tcb);
#endif

  if (!stack && tcb->stack_alloc_ptr)
    {
#ifdef CONFIG_BUILD_KERNEL
      /* If the exiting thread is not a kernel thread, then it has an
       * address environment.  Don't bother to release the stack memory
       * in this case... There is no point since the memory lies in the
       * user memory region that will be destroyed anyway (and the
       * address environment has probably already been destroyed at
       * this point.. so we would crash if we even tried it).  But if
       * this is a privileged group, then we still have to release the
       * memory using the kernel allocator.
       */

      if (ttype == TCB_FLAG_TTYPE_KERNEL)
#endif
        {
          up_release_stack(tcb, ttype);
        }
    }

  nxtask_joindestroy(tcb);

  nxsem_destroy(&tcb->exit_sem);

  group_leave(tcb);

errout:
#ifdef CONFIG_ARCH_ADDRENV
  if (tcb->group != NULL)
    {
      addrenv_drop(tcb->group->tg_addrenv_own, false);
      tcb->group->tg_addrenv_own = NULL;
    }
  else
    {
      addrenv_drop(tcb->addrenv_curr, false);
    }

  tcb->addrenv_curr = NULL;
#endif

  sched_trace_end();
  return ret;
}

/****************************************************************************
 * Name: nxtask_init
 *
 * Description:
 *   This function is identical to nxtask_init_with_heapsize() except that
 *   no explicit heap size is provided; the task heap uses the default
 *   configuration.
 *
 ****************************************************************************/

int nxtask_init(FAR struct tcb_s *tcb, const char *name, int priority,
                FAR void *stack, uint32_t stack_size,
                main_t entry, FAR char * const argv[],
                FAR char * const envp[],
                FAR const posix_spawn_file_actions_t *actions)
{
  return nxtask_init_with_heapsize(tcb, name, priority, stack, stack_size,
                                   entry, argv, envp, actions, 0);
}

/****************************************************************************
 * Name: nxtask_uninit
 *
 * Description:
 *   Undo all operations on a TCB performed by task_init() and release the
 *   TCB by calling kmm_free().  This is intended primarily to support
 *   error recovery operations after a successful call to task_init()
 *   when a subsequent call to task_activate fails.
 *
 *   Caution:  Freeing of the TCB itself might be an unexpected side-effect.
 *
 * Input Parameters:
 *   tcb - Address of the TCB initialized by task_init()
 *
 * Returned Value:
 *   OK on success; negative error value on failure appropriately.
 *
 ****************************************************************************/

void nxtask_uninit(FAR struct tcb_s *tcb)
{
  /* The task never ran: the caller has no child to wait for */

  nxtask_drop_child(tcb);

  /* Release all resources associated with the TCB... Including the TCB
   * itself.
   */

  /* nxsched_release_tcb does not release group resources;
   * group_leave is needed to free env/files allocated by nxtask_init.
   */

  group_leave(tcb);
  nxsched_release_tcb(tcb, tcb->flags & TCB_FLAG_TTYPE_MASK);
}
