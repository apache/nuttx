/****************************************************************************
 * sched/addrenv/addrenv.c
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
#include <errno.h>
#include <nuttx/debug.h>
#include <signal.h>
#include <unistd.h>

#include <nuttx/addrenv.h>
#include <nuttx/atomic.h>
#include <nuttx/irq.h>
#include <nuttx/sched.h>
#include <nuttx/wqueue.h>

#include "sched/sched.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* This variable holds the current address environment. These contents are
 * _never_ NULL, besides when the system is started and there are only the
 * initial kernel mappings available.
 *
 * This must only be accessed with interrupts disabled.
 *
 * REVISIT: Try to get rid of this, global bookkeeping for this is dangerous.
 */

static FAR struct addrenv_s *g_addrenv[CPU_SETSIZE];
static spinlock_t g_addrenv_lock = SP_UNLOCKED;

#if defined(CONFIG_BUILD_KERNEL) && defined(CONFIG_SMP)
/* The SMP call of addrenv_wake(): no argument, so one call data serves
 * every CPU.
 */

static int addrenv_leave_cpu(FAR void *arg);
static struct cpu_call_data_s g_addrenv_leave_call =
{
  addrenv_leave_cpu
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: addrenv_destroy
 *
 * Description:
 *   Deferred service routine for destroying an address environment. This is
 *   so that the heavy lifting is not done when the context is switching, or
 *   from ISR.
 *
 * Input Parameters:
 *   arg - Contains pointer to the address environment that is freed.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

static void addrenv_destroy(FAR void *arg)
{
  FAR struct addrenv_s *addrenv = (FAR struct addrenv_s *)arg;

  /* Destroy the address environment */

  up_addrenv_destroy(&addrenv->addrenv);

  /* Then finally release the memory */

  kmm_free(addrenv);
}

/****************************************************************************
 * Name: addrenv_switch_kernel
 *
 * Description:
 *   A kernel thread runs next on this CPU.  When no task owns the address
 *   environment of the CPU any more, select the kernel page tables and drop
 *   the reference of the CPU, so that the memory of the process is freed.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef CONFIG_BUILD_KERNEL
static void addrenv_switch_kernel(void)
{
  FAR struct addrenv_s *drop = NULL;
  FAR struct addrenv_s *curr;
  irqstate_t flags;
  int users = 0;
  int cpu;
  int i;

  /* Interrupts stay off while the lock is held, so this CPU cannot switch.
   * Do not lock the scheduler: some architectures call addrenv_switch()
   * in up_switch_context() in task context, where sched_unlock() must not
   * run.
   */

  flags = spin_lock_irqsave(&g_addrenv_lock);

  cpu = this_cpu();
  curr = g_addrenv[cpu];
  if (curr != NULL)
    {
      /* Each CPU that has it holds a reference: when the CPUs hold all of
       * them, no task owns it.
       */

      for (i = 0; i < CPU_SETSIZE; i++)
        {
          if (g_addrenv[i] == curr)
            {
              users++;
            }
        }

      if (atomic_read(&curr->refs) == users)
        {
          up_addrenv_coherent(&curr->addrenv);
          if (up_addrenv_select_kernel() >= 0)
            {
              g_addrenv[cpu] = NULL;
              drop = curr;
            }
        }
    }

  spin_unlock_irqrestore(&g_addrenv_lock, flags);

  /* Drop it after the lock is released, as addrenv_switch() does */

  addrenv_drop(drop, true);
}
#endif

#if defined(CONFIG_BUILD_KERNEL) && defined(CONFIG_SMP)

/****************************************************************************
 * Name: addrenv_leave_cpu
 *
 * Description:
 *   The SMP call of addrenv_wake(): leave the address environment of this
 *   CPU at once if the CPU runs a kernel thread or the idle task.
 *
 * Input Parameters:
 *   arg - Not used
 *
 * Returned Value:
 *   Zero (OK)
 *
 ****************************************************************************/

static int addrenv_leave_cpu(FAR void *arg)
{
  if (this_task()->addrenv_curr == NULL)
    {
      addrenv_switch_kernel();
    }

  return OK;
}

/****************************************************************************
 * Name: addrenv_wake
 *
 * Description:
 *   When only CPUs have the address environment now, ask them to leave it:
 *   an idle CPU can wait long for its next context switch.
 *
 * Input Parameters:
 *   addrenv - The address environment.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void addrenv_wake(FAR struct addrenv_s *addrenv)
{
  irqstate_t flags;
  cpu_set_t cpuset;
  int users = 0;
  int cpu;

  CPU_ZERO(&cpuset);

  flags = spin_lock_irqsave(&g_addrenv_lock);
  for (cpu = 0; cpu < CPU_SETSIZE; cpu++)
    {
      if (g_addrenv[cpu] == addrenv)
        {
          CPU_SET(cpu, &cpuset);
          users++;
        }
    }

  /* Read refs only while a CPU has it: a CPU clears its entry under the
   * lock before it drops its reference.
   */

  if (users == 0 || atomic_read(&addrenv->refs) != users)
    {
      CPU_ZERO(&cpuset);
    }

  spin_unlock_irqrestore(&g_addrenv_lock, flags);

  if (CPU_COUNT(&cpuset) > 0)
    {
      nxsched_cpu_call_async(cpuset, &g_addrenv_leave_call);
    }
}

#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: addrenv_switch
 *
 * Description:
 *   Instantiate the group address environment for the current thread at the
 *   the head of the ready to run list.
 *
 *   This function is called from platform-specific code after any context
 *   switch (i.e., after any change in the thread at the head of the
 *   ready-to-run list).  This function will change the address environment
 *   if the new thread is part of a different task group.
 *
 * Input Parameters:
 *   tcb - The TCB of thread that needs an address environment.  This should
 *         be the TCB at the head of the ready-to-run list, but that is not
 *         enough.
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  A negated errno value is returned on
 *   any failure.
 *
 * Assumptions:
 *   This function should only be called within critical OS sections with
 *   interrupts disabled.  Interrupts are disabled internally just to be
 *   certain, however.
 *
 ****************************************************************************/

int addrenv_switch(FAR struct tcb_s *tcb)
{
  FAR struct addrenv_s *drop = NULL;
  FAR struct addrenv_s *curr;
  FAR struct addrenv_s *next;
  irqstate_t flags;
  int cpu;
  int ret;

  next = tcb->addrenv_curr;

  /* Does the group have an address environment? */

#ifdef CONFIG_ARCH_USE_MMU
  if (!next)
    {
      /* No... just return perhaps leaving a different address environment
       * intact.  Leave it only when its process has ended.
       */

#  ifdef CONFIG_BUILD_KERNEL
      addrenv_switch_kernel();
#  endif
      return OK;
    }
#endif

  /* Not the scheduler lock, see addrenv_switch_kernel() */

  flags = spin_lock_irqsave(&g_addrenv_lock);

  cpu = this_cpu();
  curr = g_addrenv[cpu];

  /* Are we going to change address environments? */

  if (curr != next)
    {
      /* Yes.. Is there a current address environment in place? */

      if (curr)
        {
          /* We need to flush the D-Cache and Invalidate the I-Cache for
           * the group whose environment is disappearing.
           */

          up_addrenv_coherent(&curr->addrenv);
        }

      if (next)
        {
          /* While the address environment is instantiated, it cannot
           * be freed.
           */

          addrenv_take(next);

          /* Instantiate the new address environment (removing the old
           * environment in the process).  For the case of kernel threads,
           * the old mappings will be removed and no new mappings will be
           * instantiated.
           */

          ret = up_addrenv_select(&next->addrenv);
          if (ret < 0)
            {
              berr("ERROR: up_addrenv_select failed: %d\n", ret);
            }
        }

      /* The current address environment is dropped below */

      drop = curr;

      /* Save the new, current address environment group */

      g_addrenv[cpu] = next;
    }

#ifdef CONFIG_ARCH_STACK_PROTECT
  if ((tcb->flags & TCB_FLAG_TTYPE_MASK) != TCB_FLAG_TTYPE_KERNEL)
    {
      up_addrenv_ustackswitch(tcb);
    }
#  ifdef CONFIG_ARCH_KSTACK_PROTECT
  else
    {
      up_addrenv_kstackswitch(tcb);
    }
#  endif
#endif

  spin_unlock_irqrestore(&g_addrenv_lock, flags);

  /* Drop the old address environment after the lock is released:
   * addrenv_drop() may queue work, which enters the critical section.
   * Another CPU can hold the critical section and wait for this lock.
   */

  addrenv_drop(drop, true);
  return OK;
}

/****************************************************************************
 * Name: addrenv_allocate
 *
 * Description:
 *   Allocate an address environment for a new process.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Pointer to the new address environment, or NULL if out of memory.
 *
 ****************************************************************************/

FAR struct addrenv_s *addrenv_allocate(void)
{
  FAR struct addrenv_s *addrenv;

  addrenv = kmm_zalloc(sizeof(struct addrenv_s));
  if (addrenv)
    {
      /* Take reference so this won't get freed */

      atomic_set(&addrenv->refs, 1);
    }

  return addrenv;
}

/****************************************************************************
 * Name: addrenv_attach
 *
 * Description:
 *   Attach address environment to a newly created group. Called by exec()
 *   right before injecting the new process into the system.
 *
 * Input Parameters:
 *   tcb     - The tcb of the newly loaded task.
 *   addrenv - The address environment that is attached.
 *
 * Returned Value:
 *   This is a NuttX internal function so it follows the convention that
 *   0 (OK) is returned on success and a negated errno is returned on
 *   failure.
 *
 ****************************************************************************/

int addrenv_attach(FAR struct tcb_s *tcb, FAR struct addrenv_s *addrenv)
{
  FAR struct task_group_s *group = tcb->group;

  /* Attach the address environment to the group if it already exists */

  if (group != NULL)
    {
      if (group->tg_addrenv_own != NULL && group->tg_addrenv_own != addrenv)
        {
          addrenv_drop(group->tg_addrenv_own, false);
        }

      group->tg_addrenv_own = addrenv;
    }

  tcb->addrenv_curr = addrenv;

  return OK;
}

/****************************************************************************
 * Name: addrenv_join
 *
 * Description:
 *   Join the parent process's address environment.
 *
 * Input Parameters:
 *   ptcb - The tcb of the parent process
 *   tcb  - The tcb of the child process
 *
 * Returned Value:
 *   This is a NuttX internal function so it follows the convention that
 *   0 (OK) is returned on success and a negated errno is returned on
 *   failure.
 *
 ****************************************************************************/

int addrenv_join(FAR struct tcb_s *ptcb, FAR struct tcb_s *tcb)
{
  FAR struct task_group_s *group = tcb->group;
  int ret;

  if (group == NULL)
    {
      berr("ERROR: group is NULL for tcb=%p\n", tcb);
      return -EINVAL;
    }

  ret = up_addrenv_attach(ptcb, tcb);
  if (ret < 0)
    {
      berr("ERROR: up_addrenv_attach failed: %d\n", ret);
    }
  else
    {
      /* A fork child group may hold a fresh addrenv pre-created by
       * group_allocate(); replace it with the parent's shared environment.
       * Pthreads join their parent's group (same group pointer).
       */

      if (group != ptcb->group && group->tg_addrenv_own != NULL &&
          group->tg_addrenv_own != ptcb->group->tg_addrenv_own)
        {
          addrenv_drop(group->tg_addrenv_own, false);
          group->tg_addrenv_own = NULL;
        }

      /* Take a reference to the address environment */

      addrenv_take(ptcb->group->tg_addrenv_own);

      /* Share the parent's address environment */

      group->tg_addrenv_own = ptcb->group->tg_addrenv_own;
      tcb->addrenv_curr = group->tg_addrenv_own;
    }

  return ret;
}

#ifdef CONFIG_ARCH_HAVE_FORK
/****************************************************************************
 * Name: addrenv_fork
 *
 * Description:
 *   Duplicate the parent process's address environment for a POSIX fork()
 *   child, and attach the duplicate to the child.
 *
 *   This is the counterpart of addrenv_join():  where join gives the child
 *   the parent's memory, fork gives it a copy -- its own pages, holding a
 *   snapshot of the parent's contents, mapped at the same virtual addresses.
 *   Mapping at the same addresses is what lets the copy be exact: every
 *   pointer the parent held into its own memory remains valid in the child,
 *   including the pointers inside the copied heap's own metadata.
 *
 *   The copy is eager -- there is no copy-on-write, because NuttX has no
 *   demand paging to build it on -- so forking a large process needs as much
 *   free memory as the process occupies, and fails with -ENOMEM if that is
 *   not available.  That is the nature of the primitive on this class of
 *   system, not a defect of this implementation; spawn-heavy code should
 *   prefer posix_spawn() or vfork().
 *
 * Input Parameters:
 *   ptcb - The tcb of the parent process
 *   tcb  - The tcb of the child process
 *
 * Returned Value:
 *   This is a NuttX internal function so it follows the convention that
 *   0 (OK) is returned on success and a negated errno is returned on
 *   failure.
 *
 ****************************************************************************/

int addrenv_fork(FAR struct tcb_s *ptcb, FAR struct tcb_s *tcb)
{
  FAR struct addrenv_s *addrenv;
  int ret;

  DEBUGASSERT(ptcb->group != NULL &&
              ptcb->group->tg_addrenv_own != NULL);

  addrenv = addrenv_allocate();
  if (addrenv == NULL)
    {
      return -ENOMEM;
    }

  /* Duplicate the parent's regions into freshly allocated pages, mapped at
   * the same virtual addresses.
   */

  ret = up_addrenv_fork(&ptcb->group->tg_addrenv_own->addrenv,
                        &addrenv->addrenv);
  if (ret < 0)
    {
      berr("ERROR: up_addrenv_fork failed: %d\n", ret);
      addrenv_drop(addrenv, false);
      return ret;
    }

  /* Hand the reference taken by addrenv_allocate() to the child */

  return addrenv_attach(tcb, addrenv);
}
#endif /* CONFIG_ARCH_HAVE_FORK */

/****************************************************************************
 * Name: addrenv_leave
 *
 * Description:
 *   Leave a process's address environment.
 *
 * Input Parameters:
 *   tcb  - The tcb of the process
 *
 * Returned Value:
 *   This is a NuttX internal function so it follows the convention that
 *   0 (OK) is returned on success and a negated errno is returned on
 *   failure.
 *
 ****************************************************************************/

int addrenv_leave(FAR struct tcb_s *tcb)
{
  int ret;

  /* Detach from the address environment */

  ret = up_addrenv_detach(tcb);

  /* Clear tg_addrenv_own only when the last reference is dropped so no
   * later TCB release callback observes a freed environment.
   */

  if (tcb->group != NULL &&
      addrenv_drop(tcb->group->tg_addrenv_own, false))
    {
      tcb->group->tg_addrenv_own = NULL;
    }

  return ret;
}

/****************************************************************************
 * Name: addrenv_select
 *
 * Description:
 *   Temporarily select a different address environment for the currently
 *   running process.
 *
 * Input Parameters:
 *   addrenv - The address environment to instantiate.
 *   oldenv  - The old active address environment is placed here.
 *
 * Returned Value:
 *   This is a NuttX internal function so it follows the convention that
 *   0 (OK) is returned on success and a negated errno is returned on
 *   failure.
 *
 * Note:
 *   This API is not safe to use from interrupt.
 *
 ****************************************************************************/

int addrenv_select(FAR struct addrenv_s *addrenv,
                   FAR struct addrenv_s **oldenv)
{
  FAR struct tcb_s *tcb = this_task();

  addrenv_take(addrenv);
  *oldenv = tcb->addrenv_curr;
  tcb->addrenv_curr = addrenv;
  return addrenv_switch(tcb);
}

/****************************************************************************
 * Name: addrenv_restore
 *
 * Description:
 *   Switch back to the procces's previous address environment.
 *
 * Input Parameters:
 *   addrenv - The address environment to restore.
 *
 * Returned Value:
 *   This is a NuttX internal function so it follows the convention that
 *   0 (OK) is returned on success and a negated errno is returned on
 *   failure.
 *
 ****************************************************************************/

int addrenv_restore(FAR struct addrenv_s *addrenv)
{
  FAR struct tcb_s *tcb = this_task();

  addrenv_give(tcb->addrenv_curr);
  tcb->addrenv_curr = addrenv;
  return addrenv_switch(tcb);
}

/****************************************************************************
 * Name: addrenv_take
 *
 * Description:
 *   Take a reference to an address environment.
 *
 * Input Parameters:
 *   addrenv - The address environment.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void addrenv_take(FAR struct addrenv_s *addrenv)
{
  /* A task can legitimately have no address environment -- addrenv_switch()
   * and addrenv_drop() both treat that as "nothing to do".  A kernel thread
   * never owns one, and in a protected build no task does:  there is a
   * single address space for the whole system and the architecture's
   * up_addrenv_*() are stubs.  There is then nothing to reference count.
   */

  if (addrenv != NULL)
    {
      atomic_add(&addrenv->refs, 1);
    }
}

/****************************************************************************
 * Name: addrenv_give
 *
 * Description:
 *   Give back a reference to an address environment, obtaining the resulting
 *   reference counter as returned value.
 *
 * Input Parameters:
 *   addrenv - The address environment.
 *
 * Returned Value:
 *   Remaining reference count.
 *
 ****************************************************************************/

int addrenv_give(FAR struct addrenv_s *addrenv)
{
  /* See addrenv_take():  nothing was counted, so nothing is given back.  A
   * non-zero count is returned so that callers never conclude the (absent)
   * address environment has become unreferenced and should be destroyed.
   */

  return addrenv ? atomic_sub(&addrenv->refs, 1) - 1 : 1;
}

/****************************************************************************
 * Name: addrenv_drop
 *
 * Description:
 *   Drop an address environment.
 *
 * Input Parameters:
 *   addrenv - The address environment.
 *   deferred - yes: The address environment should be dropped by the worker
 *              no:  The address environment can be dropped at once
 *
 * Returned Value:
 *   true if the address environment was actually destroyed, false otherwise.
 *
 ****************************************************************************/

bool addrenv_drop(FAR struct addrenv_s *addrenv, bool deferred)
{
  /* If no more users, the address environment can be dropped */

  if (addrenv != NULL && addrenv_give(addrenv) == 0)
    {
      /* Defer dropping if requested to do so, otherwise drop at once */

      if (deferred)
        {
          /* Let the DSR do the heavy lifting */

          work_queue(LPWORK, &addrenv->work, addrenv_destroy, addrenv, 0);
        }
      else
        {
          addrenv_destroy(addrenv);
        }

      return true;
    }
#if defined(CONFIG_BUILD_KERNEL) && defined(CONFIG_SMP)
  else if (addrenv != NULL)
    {
      /* Let the CPUs that still have it leave it, when no task owns it */

      addrenv_wake(addrenv);
    }
#endif

  return false;
}

/****************************************************************************
 * Name: up_addrenv_rss
 *
 * Description:
 *   The default for an architecture that does not count the pages in
 *   memory of an address environment (see include/nuttx/arch.h): 0.
 *
 ****************************************************************************/

size_t weak_function up_addrenv_rss(FAR arch_addrenv_t *addrenv)
{
  UNUSED(addrenv);
  return 0;
}

#ifdef CONFIG_BUILD_KERNEL
bool uaccess_ok(FAR const void *ptr, size_t len)
{
  uintptr_t start = (uintptr_t)ptr;
  uintptr_t end = start + len - 1;

  return up_addrenv_user_vaddr(start) &&
         (len == 0 || (end >= start && up_addrenv_user_vaddr(end)));
}

void uaccess_check(FAR const void *ptr, size_t len)
{
  if (!uaccess_ok(ptr, len))
    {
      uaccess_fault(ptr);
    }
}

void uaccess_fault(FAR const void *ptr)
{
  _alert("%s: %p is not user memory\n", get_task_name(this_task()), ptr);
  _exit(SIGSEGV);
}
#endif

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_FLAT)

#ifdef up_addrenv_enter_kernel
#  undef up_addrenv_enter_kernel
#endif

#ifdef up_addrenv_leave_kernel
#  undef up_addrenv_leave_kernel
#endif

void weak_function up_addrenv_enter_kernel(void)
{
  /* Default no-op when arch does not provide it */
}

void weak_function up_addrenv_leave_kernel(void)
{
  /* Default no-op when arch does not provide it */
}
#endif
