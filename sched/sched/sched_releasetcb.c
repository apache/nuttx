/****************************************************************************
 * sched/sched/sched_releasetcb.c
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
#include <sched.h>
#include <stdbool.h>
#include <errno.h>

#include <nuttx/arch.h>
#include <nuttx/addrenv.h>
#include <nuttx/kmalloc.h>
#include <nuttx/sched.h>

#include "task/task.h"
#include "sched/sched.h"
#include "group/group.h"
#include "timer/timer.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void release_tcb_resources(FAR struct tcb_s *tcb)
{
  FAR struct task_group_s *group = tcb->group;
  int ttype = tcb->flags & TCB_FLAG_TTYPE_MASK;
#if defined(CONFIG_ARCH_ADDRENV)
  FAR struct addrenv_s *oldenv = NULL;
  bool switched = false;
#endif

  /* Delete the thread's stack if one has been allocated.  This runs from
   * release_tcb_cb() on the mm delay list, in a normal task context, and
   * while the group reference above is still valid.  The stack of a user
   * thread lives in the group's heap, whose address is only mapped in the
   * group's address environment.  This callback can be flushed by any
   * task's kernel heap allocation, so temporarily select the group's
   * address environment before freeing the stack when it is not the
   * current one.
   */

  if (tcb->stack_alloc_ptr)
    {
#if defined(CONFIG_ARCH_ADDRENV)
      if (tcb->addrenv_own != NULL &&
          tcb->addrenv_own != this_task()->addrenv_curr)
        {
          addrenv_select(tcb->addrenv_own, &oldenv);
          switched = true;
        }

      up_release_stack(tcb, ttype);

      if (switched)
        {
          addrenv_restore(oldenv);
        }
#else
      up_release_stack(tcb, ttype);
#endif
    }

#ifdef CONFIG_PIC
  /* Delete the task's allocated DSpace region (external modules only) */

  if (tcb->dspace != NULL)
    {
      if (tcb->dspace->crefs <= 1)
        {
          kmm_free(tcb->dspace);
        }
      else
        {
          tcb->dspace->crefs--;
        }
    }
#endif

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_ARCH_KERNEL_STACK)
  /* Release the kernel stack */

  up_addrenv_kstackfree(tcb);
#endif

#ifdef CONFIG_ARCH_ADDRENV
  /* Release this thread's reference to the address environment */

  addrenv_leave(tcb);
#endif

  /* All accesses to tcb->group are done; null it out before dropping the
   * group reference so any subsequent stray access faults visibly rather
   * than silently reading stale data.
   */

  tcb->group = NULL;
  if (group != NULL)
    {
      group_drop(group);
    }
}

static void release_tcb_cb(FAR void *arg)
{
  FAR struct tcb_s *tcb = arg;

  release_tcb_resources(tcb);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  nxsched_releasepid
 *
 * Description:  When a task is destroyed, this function must
 * be called to make its process ID available for reuse.
 ****************************************************************************/

void nxsched_releasepid(pid_t pid)
{
  irqstate_t flags = enter_critical_section();
  int hash_ndx = PIDHASH(pid);

#ifndef CONFIG_SCHED_CPULOAD_NONE
  /* Decrement the total CPU load count held by this thread from the
   * total for all threads.
   */

  g_cpuload_total -= g_pidhash[hash_ndx]->ticks;
#endif

  /* Make any pid associated with this hash available.  Note:
   * no special precautions need be taken here because the
   * following action is atomic
   */

  g_pidhash[hash_ndx] = NULL;

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: nxsched_release_tcb
 *
 * Description:
 *   Free all resources contained in a TCB. The actual release is deferred
 *   to the next mm_malloc() call via delay callback mechanism.
 *
 * Input Parameters:
 *   tcb - The TCB to be released
 *   ttype - The type of the TCB to be released
 *
 *   This thread type is normally available in the flags field of the TCB,
 *   however, there are certain error recovery contexts where the TCB my
 *   not be fully initialized when nxsched_release_tcb is called.
 *
 * Returned Value:
 *   OK on success; ERROR on failure
 *
 * Assumptions:
 *   Interrupts are disabled.
 *
 ****************************************************************************/

int nxsched_release_tcb(FAR struct tcb_s *tcb, uint8_t ttype)
{
  if (tcb)
    {
      /* Released tcb shouldn't on any list */

      DEBUGASSERT(tcb->flink == NULL && tcb->blink == NULL);

#ifndef CONFIG_DISABLE_POSIX_TIMERS
      /* Release any timers that the task might hold.  We do this
       * before release the PID because it may still be trying to
       * deliver signals (although interrupts are should be
       * disabled here).
       */

      timer_deleteall(tcb->pid);
#endif

#ifdef CONFIG_PRIORITY_INHERITANCE
      /* No holder record stays after the TCB (nxsem_add_holder_tcb()) */

      DEBUGASSERT(tcb->holdsem == NULL);
#endif

      /* Release the task's process ID if one was assigned.  PID
       * zero is reserved for the IDLE task.  The TCB of the IDLE
       * task is never release so a value of zero simply means that
       * the process ID was never allocated to this TCB.
       */

      if (tcb->pid)
        {
          nxsched_releasepid(tcb->pid);
        }

#ifndef CONFIG_DISABLE_PTHREAD
      /* Destroy the pthread join mutex */

      nxtask_joindestroy(tcb);
#endif

#ifdef CONFIG_ARCH_HAVE_VFORK
      /* Release a suspended vfork() parent here, the last point in the
       * child's life:  exec_swap() has already handed its pid to any
       * program it loaded.
       */

      nxtask_resume_vfork(tcb);
#endif

      /* Schedule the release on the mm delay list: the callback runs on
       * the next allocation, outside of any spinlock, and releases the
       * stack together with the other resources.  The heap manager frees
       * the TCB block itself after the callback returns.
       */

      if (tcb->flags & TCB_FLAG_FREE_TCB)
        {
          kmm_delayfreecb(tcb, release_tcb_cb);
        }
      else
        {
          release_tcb_resources(tcb);
        }
    }

  return OK;
}
