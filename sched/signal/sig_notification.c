/****************************************************************************
 * sched/signal/sig_notification.c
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
#include <nuttx/sched.h>

#include <inttypes.h>
#include <string.h>
#include <signal.h>
#include <assert.h>
#include <unistd.h>
#include <nuttx/debug.h>

#include <nuttx/signal.h>
#ifdef HAVE_SIGEV_PTHREAD
#  include <nuttx/lib/lib.h>
#  include <nuttx/pthread.h>
#  include <nuttx/tls_task.h>
#  include "group/group.h"
#  include "pthread/pthread.h"
#endif

#ifdef CONFIG_FDPIC
#  include <nuttx/fdpic.h>
#endif

#include "sched/sched.h"
#include "signal/signal.h"

#ifdef HAVE_SIGEV_PTHREAD
/****************************************************************************
 * Private Types
 ****************************************************************************/

struct sigthread_s
{
  struct work_s work;
  FAR struct task_group_s *group;
  pthread_attr_t attr;
  pthread_trampoline_t trampoline;
  sigev_notify_function_t function;
  union sigval value;
  pid_t pid;
  bool oneshot;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsig_thread_worker
 ****************************************************************************/

static void nxsig_thread_worker(FAR void *arg)
{
  FAR struct sigthread_s *thread = arg;
  FAR struct task_group_s *group = thread->group;
  FAR struct tcb_s *parent;
  FAR struct tcb_s *member;
  pid_t pid = INVALID_PROCESS_ID;
  irqstate_t flags;
  int ret;

  /* Timers outlive their creator.  Prefer the registering thread, but
   * inherit from a live member of the same group if it has left.
   */

  flags = enter_critical_section();
  spin_lock(&group->tg_lock);
  sq_for_every_entry(&group->tg_members, member, struct tcb_s, member)
    {
      if ((atomic_read(&member->shared_flags) &
           (TCB_FLAG_EXIT_PROCESSING | TCB_FLAG_GROUP_LEFT)) == 0)
        {
          pid = member->pid;
          if (pid == thread->pid)
            {
              break;
            }
        }
    }

  spin_unlock(&group->tg_lock);
  parent = pid < 0 ? NULL : nxsched_get_tcb(pid);
  leave_critical_section(flags);

  if (parent != NULL && parent->group == thread->group &&
      (atomic_read(&parent->shared_flags) &
       (TCB_FLAG_EXIT_PROCESSING | TCB_FLAG_GROUP_LEFT)) == 0 &&
      (parent->group->tg_flags & GROUP_FLAG_EXITING) == 0)
    {
      ret = pthread_create_for(parent, thread->trampoline, NULL,
                               &thread->attr,
                               (pthread_startroutine_t)thread->function,
                               thread->value.sival_ptr);
      if (ret != OK)
        {
          serr("ERROR: SIGEV_THREAD creation failed: %d\n", ret);
        }
    }

  nxsched_put_tcb(parent);
  if (thread->oneshot)
    {
      nxsig_release_thread(thread);
    }
}

/****************************************************************************
 * Name: nxsig_thread_queue
 ****************************************************************************/

static int nxsig_thread_queue(FAR struct sigwork_s *work)
{
  FAR struct sigthread_s *thread = work->thread;
  int ret;

  /* mq_notify() detaches its registration before sending.  Transfer the
   * work item too, so a new registration cannot change a queued callback.
   */

  if (thread->oneshot)
    {
      work->thread = NULL;
      ret = work_queue(SIG_EVTHREAD_WORK, &thread->work,
                       nxsig_thread_worker, thread, 0);
      if (ret < 0)
        {
          nxsig_release_thread(thread);
        }
    }
  else
    {
      ret = work_queue(SIG_EVTHREAD_WORK, &work->work,
                       nxsig_thread_worker, thread, 0);
    }

  return ret;
}
#endif

#ifdef CONFIG_FDPIC
/****************************************************************************
 * Name: nxsig_notification_worker
 *
 * Description:
 *   Perform the callback from the context of the worker thread.
 *
 * Input Parameters:
 *   arg - Work argument.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

#ifdef CONFIG_SIG_EVTHREAD
static void nxsig_notification_worker(FAR void *arg)
{
  FAR struct sigwork_s *work = (FAR struct sigwork_s *)arg;

  DEBUGASSERT(work != NULL);

  /* Perform the callback */

  /* The worker does not carry the module's data base.  fdpic_invoke()
   * installs the one recorded at registration, or branches straight to a
   * callback that is not a module's.
   */

  fdpic_invoke((uintptr_t)work->value.sival_ptr, &work->func);
}

#endif /* CONFIG_SIG_EVTHREAD */
#endif /* CONFIG_FDPIC && CONFIG_SIG_EVTHREAD */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef HAVE_SIGEV_PTHREAD
/****************************************************************************
 * Name: nxsig_prepare_thread
 *
 * Description:
 *   Capture the registering task's attributes before the caller may
 *   destroy its pthread_attr_t.  A timer can start overlapping callbacks,
 *   so the stack must be allocated separately for each invocation.
 *
 ****************************************************************************/

int nxsig_prepare_thread(FAR const struct sigevent *event, bool oneshot,
                         FAR struct sigthread_s **result)
{
  FAR struct tcb_s *parent = this_task();
  FAR struct task_group_s *group = parent->group;
  FAR const pthread_attr_t *attr = event->sigev_notify_attributes;
  FAR struct sigthread_s *thread;

  *result = NULL;
  if (event->sigev_notify_function == NULL)
    {
      return -EINVAL;
    }

  if ((group->tg_flags & GROUP_FLAG_KERNEL) != 0)
    {
      return OK;
    }

  if (group->tg_info == NULL ||
      group->tg_info->ta_sigtramp == NULL ||
      (attr != NULL && (attr->stackaddr != NULL ||
                        attr->stacksize < PTHREAD_STACK_MIN)))
    {
      return -EINVAL;
    }

  thread = kmm_zalloc(sizeof(*thread));
  if (thread == NULL)
    {
      return -ENOMEM;
    }

  thread->attr = attr != NULL ? *attr : g_default_pthread_attr;
  if (attr == NULL)
    {
      thread->attr.priority = parent->sched_priority;
      thread->attr.stacksize = lib_get_stacksize(thread->attr.stacksize);
    }

  thread->attr.detachstate = PTHREAD_CREATE_DETACHED;
  thread->function = event->sigev_notify_function;
  thread->value = event->sigev_value;
  thread->trampoline = group->tg_info->ta_sigtramp;
  thread->pid = parent->pid;
  thread->group = group;
  thread->oneshot = oneshot;
  atomic_add(&group->tg_refs, 1);
  *result = thread;
  return OK;
}

/****************************************************************************
 * Name: nxsig_release_thread
 ****************************************************************************/

void nxsig_release_thread(FAR struct sigthread_s *thread)
{
  if (thread != NULL)
    {
      group_drop(thread->group);
      kmm_free(thread);
    }
}
#endif

/****************************************************************************
 * Name: nxsig_event_valid
 *
 * Description:
 *   Check a sigevent handed in by the calling task before it is stored:
 *   its signal must exist and a SIGEV_THREAD_ID target must be one of the
 *   caller's own threads.
 *
 * Input Parameters:
 *   event - The instance of struct sigevent to check.
 *
 * Returned Value:
 *   Zero (OK) if the event may be stored; -EINVAL if not.
 *
 ****************************************************************************/

int nxsig_event_valid(FAR const struct sigevent *event)
{
  FAR struct tcb_s *target;

#ifdef HAVE_SIGEV_PTHREAD
  if ((event->sigev_notify & SIGEV_THREAD) != 0 &&
      event->sigev_notify != SIGEV_THREAD)
    {
      return -EINVAL;
    }

#endif
  if ((event->sigev_notify & SIGEV_SIGNAL) == 0)
    {
      return OK;
    }

  if (!GOOD_SIGNO(event->sigev_signo))
    {
      return -EINVAL;
    }

  if ((event->sigev_notify & SIGEV_THREAD_ID) == 0)
    {
      return OK;
    }

  target = nxsched_get_tcb(event->sigev_notify_thread_id);
  if (target == NULL || target->group != nxsched_self()->group)
    {
      nxsched_put_tcb(target);
      return -EINVAL;
    }

  nxsched_put_tcb(target);

  return OK;
}

/****************************************************************************
 * Name: nxsig_notification_source
 *
 * Description:
 *   Notify a client an event via either a signal or function call
 *   base on the sigev_notify field.
 *
 * Input Parameters:
 *   pid   - The task/thread ID a the client thread to be signaled.
 *   event - The instance of struct sigevent that describes how to signal
 *           the client.
 *   code  - Source: SI_USER, SI_QUEUE, SI_TIMER, SI_ASYNCIO, or SI_MESGQ
 *   work  - The work structure to queue.  Must be non-NULL if
 *           event->sigev_notify == SIGEV_THREAD.  Ignored if
 *           CONFIG_SIG_EVTHREAD is not defined.
 *   source - The POSIX timer that sends the notification, or NULL
 *
 * Returned Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *
 ****************************************************************************/

int nxsig_notification_source(pid_t pid, FAR struct sigevent *event,
                              int code, FAR struct sigwork_s *work,
                              FAR const void *source)
{
  int ret = event->sigev_notify == SIGEV_NONE ? OK : -ENOSYS;

  sinfo("pid=%" PRIu16 " signo=%d code=%d sival_ptr=%p\n",
        pid, event->sigev_signo, code, event->sigev_value.sival_ptr);

  /* Notify client via a signal? */

  if (event->sigev_notify & SIGEV_SIGNAL)
    {
      siginfo_t info;
      bool      thread = false;

      /* Yes.. Create the siginfo structure.  The members that this
       * function does not set are 0: si_overrun of a timer signal is set
       * when the signal is delivered or accepted.
       */

      memset(&info, 0, sizeof(info));
      info.si_signo  = event->sigev_signo;
      info.si_code   = (uint8_t)code;
      info.si_errno  = OK;
#ifdef CONFIG_SCHED_HAVE_PARENT
      info.si_pid    = this_task()->pid;
      info.si_uid    = getuid();
      info.si_status = OK;
#endif
      info.si_user   = NULL;

      /* Some compilers (e.g., SDCC), do not permit assignment of aggregates.
       * Use of memcpy() is overkill;  We could just copy the larger of the
       * int and FAR void * members in the union.  memcpy(), however, does
       * not require that we know which is larger.
       */

      memcpy(&info.si_value, &event->sigev_value, sizeof(union sigval));

      /* SIGEV_THREAD_ID currently used only by POSIX timer. */

      if (event->sigev_notify & SIGEV_THREAD_ID)
        {
          thread = true;
          pid = event->sigev_notify_thread_id;
        }

      /* Send the signal */

      ret = nxsig_dispatch(pid, &info, thread, source, false);
    }

#ifdef CONFIG_SIG_EVTHREAD
  /* Notify the client via a function call */

  else if (event->sigev_notify & SIGEV_THREAD)
    {
#ifdef HAVE_SIGEV_PTHREAD
      if ((source != NULL || code == SI_MESGQ) && work != NULL &&
          work->thread != NULL)
        {
          return nxsig_thread_queue(work);
        }
#endif

#ifdef CONFIG_FDPIC
      /* The work item may sit in the queue beyond the life of the
       * caller's sigevent, so snapshot the value and the callback.
       * The base was captured at registration (fdpic_init()).
       */

      work->value = event->sigev_value;
      work->func.entry = (uintptr_t)event->sigev_notify_function;

      ret = work_queue(SIG_EVTHREAD_WORK, &work->work,
                       nxsig_notification_worker, work, 0);
#else
      /* Pass the notification function and value straight to the
       * work queue; the sigval fits the one-word work argument.
       */

      worker_t  worker = (worker_t)event->sigev_notify_function;
      FAR void *arg    = event->sigev_value.sival_ptr;

      ret = work_queue(SIG_EVTHREAD_WORK, &work->work, worker, arg, 0);
#endif
    }
#endif

  return ret;
}

/****************************************************************************
 * Name: nxsig_notification
 *
 * Description:
 *   nxsig_notification_source() for a notification that no POSIX timer
 *   sends.
 *
 ****************************************************************************/

int nxsig_notification(pid_t pid, FAR struct sigevent *event,
                       int code, FAR struct sigwork_s *work)
{
  return nxsig_notification_source(pid, event, code, work, NULL);
}
