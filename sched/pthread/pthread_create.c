/****************************************************************************
 * sched/pthread/pthread_create.c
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
#include <stdbool.h>
#include <string.h>
#include <pthread.h>
#include <sched.h>
#include <nuttx/debug.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/queue.h>
#include <nuttx/sched.h>
#include <nuttx/addrenv.h>
#include <nuttx/arch.h>
#include <nuttx/semaphore.h>
#include <nuttx/kmalloc.h>
#include <nuttx/lib/lib.h>
#include <nuttx/pthread.h>

#include "task/task.h"
#include "sched/sched.h"
#include "group/group.h"
#include "clock/clock.h"
#include "pthread/pthread.h"
#include "tls/tls.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Default pthread attributes (see include/nuttx/pthread.h).  When configured
 * to build separate kernel- and user-address spaces, this global is
 * duplicated in each address spaced.  This copy can only be shared within
 * the kernel address space.
 */

const pthread_attr_t g_default_pthread_attr = PTHREAD_ATTR_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pthread_tcb_setup
 *
 * Description:
 *   This function sets up parameters in the Task Control Block (TCB) in
 *   preparation for starting a new thread.
 *
 *   pthread_tcb_setup() is called from nxtask_init() and nxtask_start() to
 *   create a new task (with arguments cloned via strdup) or pthread_create()
 *   which has one argument passed by value (distinguished by the pthread
 *   boolean argument).
 *
 * Input Parameters:
 *   tcb        - Address of the new task's TCB
 *   parent     - Thread whose name is inherited
 *   trampoline - User space pthread startup function
 *   arg        - The argument to provide to the pthread on startup.
 *
 * Returned Value:
 *  None
 *
 ****************************************************************************/

static inline void pthread_tcb_setup(FAR struct tcb_s *ptcb,
                                     FAR struct tcb_s *parent,
                                     pthread_trampoline_t trampoline,
                                     pthread_addr_t arg)
{
  FAR struct pthread_entry_s *entry;
#if CONFIG_TASK_NAME_SIZE > 0
  /* Copy the pthread name into the TCB */

  strlcpy(ptcb->name, parent->name, sizeof(ptcb->name));
#endif /* CONFIG_TASK_NAME_SIZE */

  /* For pthreads, args are strictly pass-by-value; that actual
   * type wrapped by pthread_addr_t is unknown.
   */

  entry             = (FAR struct pthread_entry_s *)(ptcb + 1);
  entry->trampoline = trampoline;
  entry->arg        = arg;
}

/****************************************************************************
 * Name:  pthread_start
 *
 * Description:
 *   This function is the low level entry point into the pthread
 *
 * Input Parameters:
 * None
 *
 ****************************************************************************/

static void pthread_start(void)
{
  FAR struct tcb_s *ptcb = this_task();
  FAR struct pthread_entry_s *entry =
    (FAR struct pthread_entry_s *)(ptcb + 1);

  /* The priority of this thread may have been boosted to avoid priority
   * inversion problems.  If that is the case, then drop to the correct
   * execution priority.
   */

  if (ptcb->sched_priority > ptcb->init_priority)
    {
      DEBUGVERIFY(nxsched_set_priority(ptcb, ptcb->init_priority));
    }

  /* Pass control to the thread entry point. In the kernel build this has to
   * be handled differently if we are starting a user-space pthread; we have
   * to switch to user-mode before calling into the pthread.
   */

  DEBUGASSERT(entry->trampoline != NULL && ptcb->entry.pthread != NULL);

#ifdef CONFIG_BUILD_FLAT
  entry->trampoline(ptcb->entry.pthread, entry->arg);
#else
  up_pthread_start(entry->trampoline, ptcb->entry.pthread, entry->arg);
#endif

  /* The thread has returned (should never happen) */

  DEBUGPANIC();
  pthread_exit(NULL);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pthread_create_for
 *
 * Description:
 *   This function creates and activates a new thread with specified
 *   attributes.
 *
 * Input Parameters:
 *    parent     - The task whose group the new thread joins
 *    trampoline - The user space startup function
 *    thread     - The pthread handle to be used
 *    attr       - It points to a pthread_attr_t structure whose contents are
 *                 used at thread creation time to determine attributes
 *                 for the new thread
 *    entry      - The new thread starts execution by invoking entry
 *    arg        - It is passed as the sole argument of entry
 *
 * Returned Value:
 *   OK (0) on success; a (non-negated) errno value on failure. The errno
 *   variable is not set.
 *
 ****************************************************************************/

int pthread_create_for(FAR struct tcb_s *parent,
                       pthread_trampoline_t trampoline,
                       FAR pthread_t *thread, FAR const pthread_attr_t *attr,
                       pthread_startroutine_t entry, pthread_addr_t arg)
{
  pthread_attr_t default_attr = g_default_pthread_attr;
  FAR struct tcb_s *ptcb;
  struct sched_param param;
  irqstate_t flags;
  int policy;
  int ret;

  /* The trampoline and the thread entry point must be non-NULL */

  if (trampoline == NULL || entry == NULL)
    {
      return EINVAL;
    }

  DEBUGASSERT(parent != NULL);

  /* If attributes were not supplied, use the default attributes */

  if (!attr)
    {
      /* Inherit parent priority by default. except idle */

      if (!is_idle_task(parent))
        {
          default_attr.priority = parent->sched_priority;
        }

      /* The RLIMIT_STACK soft limit gives the default stack size */

      default_attr.stacksize = lib_get_stacksize(default_attr.stacksize);
      attr = &default_attr;
    }

  /* The stack size must be at least PTHREAD_STACK_MIN */

  if (attr->stacksize < PTHREAD_STACK_MIN)
    {
      return EINVAL;
    }

#ifdef CONFIG_TLS_ALIGNED
  /* The TLS alignment limits the size of the stack */

  if (attr->stacksize + (attr->stackaddr ? 0 : attr->guardsize) >
      TLS_MAXSTACK)
    {
      return EINVAL;
    }
#endif

  /* A stack of the caller must have the alignment that up_use_stack() and
   * the TLS need (with CONFIG_TLS_ALIGNED, the TLS alignment).
   */

  if (attr->stackaddr != NULL && !STACK_IS_ALIGNED(attr->stackaddr))
    {
      return EINVAL;
    }

  /* Allocate a TCB for the new task. */

  ptcb = kmm_zalloc(sizeof(struct tcb_s) + sizeof(struct pthread_entry_s));
  if (!ptcb)
    {
      serr("ERROR: Failed to allocate TCB\n");
      return ENOMEM;
    }

  ptcb->flags |= TCB_FLAG_FREE_TCB;

  /* Initialize the task join */

  nxtask_joininit(ptcb);

  nxsem_init(&ptcb->exit_sem, 0, 0);

  /* Bind the parent's group to the new TCB (we have not yet joined the
   * group).
   */

  group_bind(ptcb, parent);

#ifdef CONFIG_ARCH_ADDRENV
  /* Share the address environment of the parent task group. */

  ret = addrenv_join(parent, ptcb);
  if (ret < 0)
    {
      goto errout_with_tcb;
    }
#endif

  if (attr->detachstate == PTHREAD_CREATE_DETACHED)
    {
      atomic_or(&ptcb->shared_flags, TCB_FLAG_DETACHED);
    }

  if (attr->stackaddr)
    {
      /* Use pre-allocated stack */

      ret = up_use_stack(ptcb, attr->stackaddr, attr->stacksize);
    }
  else
    {
      /* Allocate the stack for the TCB */

      ret = up_create_stack(ptcb,
                            attr->stacksize + attr->guardsize,
                            TCB_FLAG_TTYPE_PTHREAD);
    }

  if (ret != OK)
    {
      ret = -ENOMEM;
      goto errout_with_tcb;
    }

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_ARCH_KERNEL_STACK)
  /* Allocate the kernel stack */

  ret = up_addrenv_kstackalloc(ptcb);
  if (ret < 0)
    {
      ret = -ENOMEM;
      goto errout_with_tcb;
    }
#endif

  /* Should we use the priority and scheduler specified in the pthread
   * attributes?  Or should we use the current thread's priority and
   * scheduler?
   */

  if (attr->inheritsched == PTHREAD_INHERIT_SCHED)
    {
      /* Get the priority (and any other scheduling parameters) for this
       * thread.
       */

      ret = nxsched_get_param(parent->pid, &param);
      if (ret < 0)
        {
          goto errout_with_tcb;
        }

      /* Get the scheduler policy for this thread */

      policy = nxsched_get_scheduler(parent->pid);
      if (policy < 0)
        {
          ret = policy;
          goto errout_with_tcb;
        }
    }
  else
    {
      /* Use the scheduler policy and policy the attributes */

      policy                             = attr->policy;
      param.sched_priority               = attr->priority;

#ifdef CONFIG_SCHED_SPORADIC
      param.sched_ss_low_priority        = attr->low_priority;
      param.sched_ss_max_repl            = attr->max_repl;
      param.sched_ss_repl_period.tv_sec  = attr->repl_period.tv_sec;
      param.sched_ss_repl_period.tv_nsec = attr->repl_period.tv_nsec;
      param.sched_ss_init_budget.tv_sec  = attr->budget.tv_sec;
      param.sched_ss_init_budget.tv_nsec = attr->budget.tv_nsec;
#endif
    }

  /* Explicit attributes can hold a priority that no policy takes, for
   * example 0, the priority of the IDLE thread.
   */

  if (param.sched_priority < SCHED_PRIORITY_MIN ||
      param.sched_priority > SCHED_PRIORITY_MAX)
    {
      ret = -EINVAL;
      goto errout_with_tcb;
    }

#ifdef CONFIG_SCHED_SPORADIC
  if (policy == SCHED_SPORADIC)
    {
      FAR struct sporadic_s *sporadic;
      clock_t repl_ticks;
      clock_t budget_ticks;

      /* Validate the sporadic parameters */

      ret = nxsched_validate_sporadic(&param, &repl_ticks, &budget_ticks);

      /* Initialize the sporadic policy */

      if (ret >= 0)
        {
          ret = nxsched_initialize_sporadic(ptcb);
        }

      if (ret >= 0)
        {
          sporadic               = ptcb->sporadic;
          DEBUGASSERT(sporadic != NULL);

          /* Save the sporadic scheduling parameters */

          sporadic->hi_priority  = param.sched_priority;
          sporadic->low_priority = param.sched_ss_low_priority;
          sporadic->max_repl     = param.sched_ss_max_repl;
          sporadic->repl_period  = repl_ticks;
          sporadic->budget       = budget_ticks;

          /* And start the first replenishment interval */

          ret = nxsched_start_sporadic(ptcb);
        }

      /* Handle any failures */

      if (ret < 0)
        {
          goto errout_with_tcb;
        }
    }
#endif

  /* Initialize the task control block */

  ret = pthread_setup_scheduler(ptcb, parent, param.sched_priority,
                                pthread_start, entry);
  if (ret != OK)
    {
      ret = -EBUSY;
      goto errout_with_tcb;
    }

  /* Initialize thread local storage */

  ret = tls_init_info(ptcb);
  if (ret != OK)
    {
      goto errout_with_inactive;
    }

#ifdef CONFIG_SMP
  /* pthread_setup_scheduler() will set the affinity mask by inheriting the
   * setting from the parent task.  We need to override this setting
   * with the value from the pthread attributes unless that value is
   * zero:  Zero is the default value and simply means to inherit the
   * parent thread's affinity mask.
   */

  if (attr->affinity != 0)
    {
      ptcb->affinity = attr->affinity;
    }
#endif

  /* Configure the TCB for a pthread receiving on parameter
   * passed by value
   */

  pthread_tcb_setup(ptcb, parent, trampoline, arg);

  /* Set the appropriate scheduling policy in the TCB */

  switch (policy)
    {
      default:
      case SCHED_FIFO:
        nxsched_set_policy(ptcb, TCB_FLAG_SCHED_FIFO);
        break;

#if CONFIG_RR_INTERVAL > 0
      case SCHED_OTHER:
      case SCHED_RR:
        nxsched_set_policy(ptcb, TCB_FLAG_SCHED_RR);
        ptcb->timeslice = MSEC2TICK(CONFIG_RR_INTERVAL);
        break;
#endif

#ifdef CONFIG_SCHED_SPORADIC
      case SCHED_SPORADIC:
        nxsched_set_policy(ptcb, TCB_FLAG_SCHED_SPORADIC);
        break;
#endif
    }

  /* Return the thread information to the caller */

  if (thread != NULL)
    {
      *thread = (pthread_t)ptcb->pid;
    }

  /* Join the parent's task group and start the thread in one critical
   * section, after a check that the group does not exit.  When the group
   * exits, group_kill_children() ends the members that it finds in the
   * critical section; a thread that joined after that would run on, alone
   * in a process that ends, and the parent of the process would wait for
   * it for ever.
   */

  flags = enter_critical_section();
  if ((parent->group->tg_flags & GROUP_FLAG_EXITING) != 0 ||
      (atomic_read(&parent->shared_flags) & TCB_FLAG_GROUP_LEFT) != 0)
    {
      leave_critical_section(flags);

#ifdef CONFIG_BUILD_KERNEL
      /* The other threads of the process can end while they change the user
       * heap: do not free the stack into it, as in group_leave().
       */

      ptcb->flags &= ~TCB_FLAG_FREE_STACK;
#endif

      ret = -EAGAIN;
      goto errout_with_inactive;
    }

  group_join(ptcb);

  /* Then activate the task */

  nxtask_activate(ptcb);
  leave_critical_section(flags);

  return OK;

errout_with_inactive:

  /* pthread_setup_scheduler() added the TCB to the list of inactive tasks:
   * take it out before it is freed.
   */

  flags = enter_critical_section();
  dq_rem((FAR dq_entry_t *)ptcb, list_inactivetasks());
  leave_critical_section(flags);

errout_with_tcb:

#ifdef CONFIG_SCHED_SPORADIC
  /* Stop sporadic scheduling before releasing the TCB referenced by its
   * replenishment timers.
   */

  if (ptcb->sporadic != NULL)
    {
      flags = enter_critical_section();

      DEBUGVERIFY(nxsched_stop_sporadic(ptcb));

      leave_critical_section(flags);
    }
#endif

#ifdef CONFIG_ARCH_ADDRENV
  /* Drop the reference taken by addrenv_join() while group is still bound */

  if (ptcb->group != NULL && ptcb->addrenv_curr != NULL)
    {
      addrenv_drop(ptcb->group->tg_addrenv_own, false);
      ptcb->addrenv_curr = NULL;
    }
#endif

  /* Since we do not join the group, assign group to NULL to clear binding */

  ptcb->group = NULL;

  nxsched_release_tcb(ptcb, TCB_FLAG_TTYPE_PTHREAD);
  return -ret;
}

/****************************************************************************
 * Name: nx_pthread_create
 ****************************************************************************/

int nx_pthread_create(pthread_trampoline_t trampoline, FAR pthread_t *thread,
                      FAR const pthread_attr_t *attr,
                      pthread_startroutine_t entry, pthread_addr_t arg)
{
  return pthread_create_for(this_task(), trampoline, thread, attr,
                            entry, arg);
}
