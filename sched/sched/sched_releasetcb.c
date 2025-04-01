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
#include "semaphore/semaphore.h"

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
      if (tcb->group != NULL && tcb->group->tg_addrenv_own != NULL &&
          tcb->group->tg_addrenv_own != this_task()->addrenv_curr)
        {
          addrenv_select(tcb->group->tg_addrenv_own, &oldenv);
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

  /* The last reference holder has dropped its reference: the exit
   * semaphore is not waited on any more, destroy it with the TCB.
   */

  nxsem_destroy(&tcb->exit_sem);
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
  FAR struct tcb_s *tcb = g_pidhash[hash_ndx];

  DEBUGASSERT(tcb);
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
  DEBUGASSERT(atomic_read(&tcb->refs) > 0);
  atomic_sub(&tcb->refs, 1);

  leave_critical_section(flags);

  /* Wait tcb->refs to be 0 */

  while (atomic_read(&tcb->refs))
    {
      nxsem_wait(&tcb->exit_sem);
    }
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

#ifdef CONFIG_PRIORITY_INHERITANCE
      /* No holder record stays after the TCB (nxsem_add_holder_tcb()) */

      DEBUGASSERT(tcb->holdsem == NULL);
#endif

      /* Release the pid of a TCB that never ran: the exit paths release
       * it themselves, after nxtask_exithook(), and clear tcb->pid.
       */

      if (tcb->pid != 0 && g_pidhash[PIDHASH(tcb->pid)] == tcb)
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

      /* Wake the threads that wait for a mutex that it held: they take the
       * mutex over now.  Only if a thread blocked on a mutex of this thread
       * (TCB_FLAG_MUTEX_WAITED).  Before the release of the resources:
       * the scan uses the address environment of the thread.
       */

      if ((atomic_read(&tcb->shared_flags) & TCB_FLAG_MUTEX_WAITED) != 0)
        {
          nxsem_recover_mholder(tcb);
        }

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
