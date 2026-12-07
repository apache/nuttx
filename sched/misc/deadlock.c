/****************************************************************************
 * sched/misc/deadlock.c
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

#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <nuttx/spinlock.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

struct deadlock_info_s
{
  FAR pid_t *holders;
  size_t arraylen;
  size_t holdercnt;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: getholder
 ****************************************************************************/

static pid_t getholder(FAR struct tcb_s *tcb)
{
  if (tcb == NULL)
    {
      return INVALID_PROCESS_ID;
    }

  /* Spinlock deadlock only occurs in RUNNING threads,
   * while mutex deadlock only occurs in WAIT_SEM threads.
   */

  if (tcb->task_state == TSTATE_WAIT_SEM)
    {
      FAR sem_t *sem = tcb->waitobj;

      if (sem != NULL && (sem->flags & SEM_TYPE_MUTEX) != 0)
        {
          return nxmutex_get_holder((FAR mutex_t *)sem);
        }
    }
#ifdef CONFIG_SPINLOCK_DEBUG
  else
    {
      /* Read it once: the thread can stop waiting at any time */

      FAR spinlock_debug_t *info = tcb->wait_spinlock;

      if (info != NULL)
        {
          return spinlock_get_holder(info);
        }
    }
#endif

  return INVALID_PROCESS_ID;
}

/****************************************************************************
 * Name: deadlock_next
 *
 * Description:
 *   Return the pid of the thread that 'pid' is waiting for.  The chain is
 *   walked by pid, so a thread that exits while it is walked is simply not
 *   found again, instead of its TCB being used after it is freed.
 *
 ****************************************************************************/

static pid_t deadlock_next(pid_t pid)
{
  FAR struct tcb_s *tcb;
  pid_t holder;

  /* Look the pid up again at every step: the wait-for chain can change
   * while it is walked.  nxsched_get_tcb() keeps the TCB alive until the
   * holder has been read, even if the thread exits in the meantime.
   */

  tcb = nxsched_get_tcb(pid);
  if (tcb == NULL)
    {
      return INVALID_PROCESS_ID;
    }

  holder = getholder(tcb);
  nxsched_put_tcb(tcb);

  return holder;
}

/****************************************************************************
 * Name: find_deadlock_cycle
 ****************************************************************************/

static pid_t find_deadlock_cycle(pid_t pid)
{
  pid_t slow = pid;
  pid_t fast = pid;

  /* Each thread has at most one outgoing edge in the mutex wait-for graph.
   * Use Floyd's algorithm to determine whether the chain contains a cycle.
   * The chain may change while it is walked, so every step is checked.
   */

  do
    {
      slow = deadlock_next(slow);
      fast = deadlock_next(fast);
      if (fast != INVALID_PROCESS_ID)
        {
          fast = deadlock_next(fast);
        }

      if (slow == INVALID_PROCESS_ID || fast == INVALID_PROCESS_ID)
        {
          return INVALID_PROCESS_ID;
        }
    }
  while (slow != fast);

  /* Then locate the first thread in the cycle. */

  slow = pid;
  while (slow != fast)
    {
      slow = deadlock_next(slow);
      fast = deadlock_next(fast);
      if (slow == INVALID_PROCESS_ID || fast == INVALID_PROCESS_ID)
        {
          return INVALID_PROCESS_ID;
        }
    }

  return slow;
}

/****************************************************************************
 * Name: deadlock_contains
 ****************************************************************************/

static bool deadlock_contains(FAR const struct deadlock_info_s *info,
                              pid_t pid)
{
  size_t index;

  for (index = 0; index < info->holdercnt; index++)
    {
      if (info->holders[index] == pid)
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Name: collect_deadlock
 ****************************************************************************/

static void collect_deadlock(FAR struct tcb_s *tcb, FAR void *arg)
{
  FAR struct deadlock_info_s *info = arg;
  pid_t entry;
  pid_t current;

  if (info->holdercnt >= info->arraylen ||
      deadlock_contains(info, tcb->pid))
    {
      return;
    }

  entry = find_deadlock_cycle(tcb->pid);
  if (entry == INVALID_PROCESS_ID || deadlock_contains(info, entry))
    {
      return;
    }

  /* Only copy threads which are members of the cycle.  Threads which
   * merely wait on a deadlocked thread are not themselves part of the
   * deadlock.  Stop if the chain was broken in the meantime.
   */

  current = entry;
  do
    {
      if (info->holdercnt >= info->arraylen)
        {
          return;
        }

      info->holders[info->holdercnt++] = current;
      current = deadlock_next(current);
    }
  while (current != entry && current != INVALID_PROCESS_ID);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsched_collect_deadlock
 *
 * Description:
 *   Find mutex deadlocks and collect the IDs of participating threads.
 *
 * Input parameters:
 *   pid   - The array to store deadlocked thread IDs.
 *   count - The maximum number of thread IDs to store.
 *
 * Returned Value:
 *   The number of thread IDs stored in pid.  A return value equal to count
 *   may indicate that the result was truncated.
 *
 ****************************************************************************/

size_t nxsched_collect_deadlock(FAR pid_t *pid, size_t count)
{
  struct deadlock_info_s info;

  if (pid == NULL || count == 0)
    {
      return 0;
    }

  info.holders = pid;
  info.arraylen = count;
  info.holdercnt = 0;
  nxsched_foreach(collect_deadlock, &info);
  return info.holdercnt;
}
