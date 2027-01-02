/****************************************************************************
 * sched/group/group_killchildren.c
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
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/types.h>

#include <nuttx/nuttx.h>
#include <nuttx/sched.h>
#include <nuttx/signal.h>
#include <nuttx/spinlock.h>

#include "sched/sched.h"
#include "group/group.h"
#include "task/task.h"

#ifdef HAVE_GROUP_MEMBERS

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: group_kill_children_handler
 *
 * Description:
 *   Callback from group_foreachchild that handles one member of the group.
 *
 * Input Parameters:
 *   pid - The ID of the group member that may be signaled.
 *   arg - The PID of the thread to be retained.
 *
 * Returned Value:
 *   0 (OK) always
 *
 ****************************************************************************/

#if defined(CONFIG_GROUP_KILL_CHILDREN_TIMEOUT_MS) && \
            CONFIG_GROUP_KILL_CHILDREN_TIMEOUT_MS != 0
static int group_kill_children_handler(pid_t pid, FAR void *arg)
{
  /* Cancel all threads except for the one specified by the argument */

  if (pid != (pid_t)((uintptr_t)arg))
    {
      tkill(pid, SIGTERM);
    }

  return OK;
}

/****************************************************************************
 * Name: group_kill_children_joining
 *
 * Description:
 *   Check if each member of the group, except tcb, waits in pthread_join().
 *   Such a member waits for tcb or for another member that also waits in
 *   pthread_join().  Only tcb can end these waits, when it exits.  The
 *   SIGTERM does not end them: pthread_join() waits without interruption,
 *   and in a system call the default action runs only when the call
 *   returns.
 *
 * Input Parameters:
 *   tcb - TCB of the task to be retained.
 *
 * Returned Value:
 *   true if each other member of the group waits in pthread_join().
 *
 ****************************************************************************/

static bool group_kill_children_joining(FAR struct tcb_s *tcb)
{
  FAR struct task_group_s *group = tcb->group;
  FAR struct tcb_s *mtcb;
  FAR sq_entry_t *curr;
  irqstate_t flags;
  bool joining = true;

  flags = spin_lock_irqsave(&group->tg_lock);
  sq_for_every(&group->tg_members, curr)
    {
      mtcb = container_of(curr, struct tcb_s, member);
      if (mtcb != tcb && (mtcb->task_state != TSTATE_WAIT_SEM ||
                          mtcb->waitobj != &mtcb->join_sem))
        {
          joining = false;
          break;
        }
    }

  spin_unlock_irqrestore(&group->tg_lock, flags);
  return joining;
}
#endif

/****************************************************************************
 * Name: group_cancel_children_handler
 *
 * Description:
 *   Callback from group_foreachchild that handles one member of the group.
 *
 * Input Parameters:
 *   pid - The ID of the group member that may be signaled.
 *   arg - The PID of the thread to be retained.
 *
 * Returned Value:
 *   0 (OK) always
 *
 ****************************************************************************/

static int group_cancel_children_handler(pid_t pid, FAR void *arg)
{
  FAR struct tcb_s *rtcb;
  int ret;

  /* Cancel all threads except for the one specified by the argument */

  if (pid != (pid_t)((uintptr_t)arg))
    {
      rtcb = nxsched_get_tcb(pid);
      if (rtcb != NULL)
        {
          /* Cancel this thread.  This is a forced cancellation. */

          atomic_or(&rtcb->shared_flags, TCB_FLAG_FORCED_CANCEL);

          /* 'pid' could refer to the main task of the thread.  That pid
           * will appear in the group member list as well!
           */

          if ((rtcb->flags & TCB_FLAG_TTYPE_MASK) == TCB_FLAG_TTYPE_PTHREAD)
            {
              nxsched_put_tcb(rtcb);
              ret = pthread_cancel(pid);
            }
          else
            {
              nxsched_put_tcb(rtcb);
              ret = nxtask_delete(pid);
            }

          if (ret < 0)
            {
              serr("ERROR: Failed to kill %d: %d\n", ret, pid);
            }
        }
    }

  /* Always return zero.  We need to visit each member of the group. */

  return OK;
}

/****************************************************************************
 * Name: group_cancel_children
 *
 * Description:
 *   Cancel each member of the group except keep.  A member can leave the
 *   list while a cancellation blocks: start at the head again after each
 *   one, and skip the members that are canceled already.
 *
 * Input Parameters:
 *   group - The group.
 *   keep  - The thread to keep.
 *
 * Assumptions:
 *   Called in a critical section.
 *
 ****************************************************************************/

static void group_cancel_children(FAR struct task_group_s *group,
                                  pid_t keep)
{
  FAR struct tcb_s *mtcb;
  FAR sq_entry_t *curr;

again:
  sq_for_every(&group->tg_members, curr)
    {
      mtcb = container_of(curr, struct tcb_s, member);
      if (mtcb->pid != keep &&
          (atomic_read(&mtcb->shared_flags) &
           (TCB_FLAG_FORCED_CANCEL | TCB_FLAG_EXIT_PROCESSING)) == 0)
        {
          group_cancel_children_handler(mtcb->pid,
                                        (FAR void *)((uintptr_t)keep));
          goto again;
        }
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: group_kill_children
 *
 * Description:
 *   Delete all children of a task except for the specified task.  This is
 *   used by the task restart logic and by the default signal handling
 *   abnormal termination logic.  When the main task is restarted or killed,
 *   all of its child pthreads must be terminated.
 *
 * Input Parameters:
 *   tcb    - TCB of the task to be retained.
 *   status - The wait() status of the group.  The first thread that ends
 *            the group gives it (see nxtask_exithook()).
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

int group_kill_children(FAR struct tcb_s *tcb, int status)
{
  irqstate_t flags;

  DEBUGASSERT(tcb->group);

  flags = enter_critical_section();

  if (tcb->group->tg_flags & GROUP_FLAG_EXITING)
    {
      leave_critical_section(flags);
      return 0;
    }

  /* Tell the children that this group has started exiting */

  tcb->group->tg_flags |= GROUP_FLAG_EXITING;
  tcb->group->tg_endstatus = status;

#if defined(CONFIG_GROUP_KILL_CHILDREN_TIMEOUT_MS) && \
            CONFIG_GROUP_KILL_CHILDREN_TIMEOUT_MS != 0

  if ((atomic_read(&tcb->shared_flags) & TCB_FLAG_FORCED_CANCEL) == 0)
    {
#  if CONFIG_GROUP_KILL_CHILDREN_TIMEOUT_MS > 0
      int ret = CONFIG_GROUP_KILL_CHILDREN_TIMEOUT_MS;
#  endif

      /* Send SIGTERM for each first */

      group_foreachchild(tcb->group, group_kill_children_handler,
                         (FAR void *)((uintptr_t)tcb->pid));

      /* Wait a bit for child exit */

      while (1)
        {
          if (sq_empty(&tcb->group->tg_members) ||
              sq_is_singular(&tcb->group->tg_members) ||
              group_kill_children_joining(tcb))
            {
              break;
            }

          nxsched_usleep(USEC_PER_MSEC);

#  if CONFIG_GROUP_KILL_CHILDREN_TIMEOUT_MS > 0
          if (--ret < 0)
            {
              break;
            }
#  endif
        }
    }
#endif

  /* Force cancel/delete again.  A woken member ends when its system call
   * is over: keep it from running during the walk.
   */

  sched_lock();
  group_cancel_children(tcb->group, tcb->pid);
  sched_unlock();
  leave_critical_section(flags);

  return OK;
}

#endif /* HAVE_GROUP_MEMBERS */
