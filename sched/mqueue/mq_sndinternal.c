/****************************************************************************
 * sched/mqueue/mq_sndinternal.c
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
#include <fcntl.h>
#include <mqueue.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <sched.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/sched.h>
#include <nuttx/cancelpt.h>
#include <nuttx/nuttx.h>

#include "sched/sched.h"
#include "mqueue/mqueue.h"
#include "task/task.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxmq_sndtimeout
 *
 * Description:
 *   This function is called if the timeout elapses before the message queue
 *   becomes non-full.
 *
 * Input Parameters:
 *   timer   - The hrtimer that expired.
 *   expired - The expiration time snapshot captured at dispatch time.
 *
 * Returned Value:
 *   0 (no periodic re-arm).
 *
 * Assumptions:
 *
 ****************************************************************************/

static uint64_t nxmq_sndtimeout(FAR const hrtimer_t *timer, uint64_t expired)
{
  FAR struct tcb_s *wtcb  = container_of(timer, struct tcb_s, waittimer);
  irqstate_t        flags = enter_critical_section();

  /* It is also possible that an interrupt/context switch beat us to the
   * punch and already changed the task's state.
   */

  if (expired == timer->expired && wtcb->task_state == TSTATE_WAIT_MQNOTFULL)
    {
      /* Restart with task with a timeout error */

      nxmq_wait_irq(wtcb, ETIMEDOUT);
    }

  leave_critical_section(flags);
  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxmq_wait_send
 *
 * Description:
 *   This is internal, common logic shared by both [nx]mq_send and
 *   [nx]mq_timesend.  This function waits until the message queue is not
 *   full.
 *
 * Input Parameters:
 *   msgq   - Message queue descriptor
 *   abstime - The absolute time to wait until
 *
 * Returned Value:
 *   On success, nxmq_wait_send() returns 0 (OK); a negated errno value is
 *   returned on any failure:
 *
 *   EAGAIN    The queue was full and the O_NONBLOCK flag was set for the
 *             message queue description referred to by msgq.
 *   EINTR     The call was interrupted by a signal handler.
 *   ETIMEDOUT A timeout expired before the message queue became non-full
 *             (mq_timedsend only).
 *
 * Assumptions/restrictions:
 * - The caller has verified the input parameters using nxmq_verify_send().
 * - Executes within a critical section established by the caller.
 *
 ****************************************************************************/

int nxmq_wait_send(FAR struct mqueue_inode_s *msgq,
                   FAR const struct timespec *abstime,
                   clock_t ticks)
{
  FAR struct tcb_s *rtcb = this_task();

#ifdef CONFIG_CANCELLATION_POINTS
  /* nxmq_wait_send() is not a cancellation point, but may be called via
   * mq_send() or mq_timedsend() which are cancellation points.
   */

  if (check_cancellation_point())
    {
      /* If there is a pending cancellation, then do not perform
       * the wait.  Exit now with ECANCELED.
       */

      return -ECANCELED;
    }
#endif

  /* A thread that the end of its process canceled in a system call does
   * not start the wait (nxnotify_kcancel()).
   */

  if (nxtask_kcanceled(rtcb))
    {
      return -ECANCELED;
    }

  if (abstime)
    {
      tcb_timer_start_abstime(rtcb, CLOCK_REALTIME, abstime,
                              nxmq_sndtimeout);
    }
  else if (ticks >= 0)
    {
      tcb_timer_start_ticks(rtcb, ticks, nxmq_sndtimeout);
    }

  /* Verify that the queue is indeed full as the caller thinks */

  /* Loop until there are fewer than max allowable messages in the
   * receiving message queue
   */

  while (msgq->nmsgs >= msgq->maxmsgs)
    {
      /* Block until the message queue is no longer full.
       * When we are unblocked, we will try again
       */

      rtcb          = this_task();
      rtcb->waitobj = msgq;
      msgq->cmn.nwaitnotfull++;

      /* Initialize the errcode used to communication wake-up error
       * conditions.
       */

      rtcb->errcode = OK;

      /* Make sure this is not the idle task, descheduling that
       * isn't going to end well.
       */

      DEBUGASSERT(!is_idle_task(rtcb));

      /* Remove the tcb task from the running list. */

      nxsched_remove_self(rtcb);

      /* Add the task to the specified blocked task list */

      rtcb->task_state = TSTATE_WAIT_MQNOTFULL;
      nxsched_add_prioritized(rtcb, MQ_WNFLIST(msgq->cmn));

      /* Now, perform the context switch */

      up_switch_context(this_task(), rtcb);

      /* When we resume at this point, either (1) the message queue
       * is no longer empty, or (2) the wait has been interrupted by
       * a signal.  We can detect the latter case be examining the
       * per-task errno value (should be EINTR or ETIMEDOUT).
       */

      if (rtcb->errcode != OK)
        {
          break;
        }
    }

  if (abstime || ticks >= 0)
    {
      tcb_timer_cancel(rtcb);
    }

  return -rtcb->errcode;
}

/****************************************************************************
 * Name: nxmq_notify_send
 *
 * Description:
 *   This function is called when a message is added to a message queue.
 *   It will notify the task that is attached to the message queue by
 *   mq_notify().
 *
 * Input Parameters:
 *   msgq   - Message queue descriptor
 *
 * Returned Value:
 *   None
 *
 * Assumptions/restrictions:
 * - Executes within a critical section established by the caller.
 *
 ****************************************************************************/

void nxmq_notify_send(FAR struct mqueue_inode_s *msgq)
{
  /* Check if we need to notify any tasks that are attached to the
   * message queue
   */

#ifndef CONFIG_DISABLE_MQUEUE_NOTIFICATION
  if (msgq->ntpid != INVALID_PROCESS_ID)
    {
      struct sigevent event;
      pid_t pid;

      /* Remove the message notification data from the message queue. */

      memcpy(&event, &msgq->ntevent, sizeof(struct sigevent));
      pid = msgq->ntpid;

      /* Detach the notification */

      memset(&msgq->ntevent, 0, sizeof(struct sigevent));
      msgq->ntpid = INVALID_PROCESS_ID;
      msgq->ntfile = NULL;

      /* Notification the client */

      DEBUGVERIFY(nxsig_notification(pid, &event,
                                     SI_MESGQ, &msgq->ntwork));
    }
#endif
}

/****************************************************************************
 * Name: nxmq_handoff_msg
 *
 * Description:
 *   This function is called when a message is sent to a message queue
 *   while a task is waiting for the message queue to be non-empty.  It
 *   gives the message directly to the highest priority waiting task and
 *   restarts that task.  The message is not added to the message queue,
 *   so no other task can receive it before the waiting task runs.
 *
 * Input Parameters:
 *   msgq   - Message queue descriptor
 *   mqmsg  - The message to give to the waiting task
 *
 * Returned Value:
 *   None
 *
 * Assumptions/restrictions:
 * - Executes within a critical section established by the caller.
 * - At least one task is waiting for the message queue to be non-empty.
 *
 ****************************************************************************/

void nxmq_handoff_msg(FAR struct mqueue_inode_s *msgq,
                      FAR struct mqueue_msg_s *mqmsg)
{
  FAR struct tcb_s *rtcb = this_task();
  FAR struct tcb_s *btcb;

  /* Find the highest priority task that is waiting for
   * this queue to be non-empty in waitfornotempty
   * list. leave_critical_section() should give us sufficient
   * protection since interrupts should never cause a change
   * in this list
   */

  btcb = (FAR struct tcb_s *)dq_remfirst(MQ_WNELIST(msgq->cmn));

  DEBUGASSERT(btcb != NULL && btcb->waitmsg == NULL);

  tcb_timer_cancel(btcb);

  msgq->cmn.nwaitnotempty--;

  /* Indicate that the wait is over. */

  btcb->waitobj = NULL;

  /* Give the message to the task.  nxmq_wait_receive() takes it from the
   * TCB when the task runs.
   */

  btcb->waitmsg = mqmsg;

  /* Add the task to ready-to-run task list and
   * perform the context switch if one is needed
   */

  if (nxsched_add_readytorun(btcb))
    {
      up_switch_context(this_task(), rtcb);
    }
}
