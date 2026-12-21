/****************************************************************************
 * sched/mqueue/mq_rcvinternal.c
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

#include <stdbool.h>
#include <sys/types.h>
#include <fcntl.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <mqueue.h>
#include <sched.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/cancelpt.h>
#include <nuttx/nuttx.h>

#include "sched/sched.h"
#include "mqueue/mqueue.h"
#include "task/task.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxmq_rcvtimeout
 *
 * Description:
 *   This function is called if the timeout elapses before the message queue
 *   becomes non-empty.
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

static uint64_t nxmq_rcvtimeout(FAR const hrtimer_t *timer, uint64_t expired)
{
  FAR struct tcb_s *wtcb  = container_of(timer, struct tcb_s, waittimer);
  irqstate_t        flags = enter_critical_section();

  /* It is also possible that an interrupt/context switch beat us to the
   * punch and already changed the task's state.
   */

  if (expired == timer->expired &&
      wtcb->task_state == TSTATE_WAIT_MQNOTEMPTY)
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
 * Name: nxmq_wait_receive
 *
 * Description:
 *   This is internal, common logic shared by both [nx]mq_receive and
 *   [nx]mq_timedreceive.  This function waits until a sender gives a
 *   message to the calling task (see nxmq_handoff_msg()), and returns that
 *   message.  The message is never added to the message queue.
 *
 * Input Parameters:
 *   msgq   - Message queue descriptor
 *   rcvmsg - The caller-provided location in which to return the newly
 *            received message.
 *   abstime - If non-NULL, this is the absolute time to wait until a
 *             message is received.
 *
 * Returned Value:
 *   On success, zero (OK) is returned.  A negated errno value is returned
 *   on any failure.
 *
 * Assumptions:
 * - The caller has provided all validity checking of the input parameters
 *   using nxmq_verify_receive.
 * - The caller has found the message queue empty.
 * - Interrupts should be disabled throughout this call.  This is necessary
 *   because messages can be sent from interrupt level processing.
 * - For mq_timedreceive, setting of the timer and this wait must be atomic.
 *
 ****************************************************************************/

int nxmq_wait_receive(FAR struct mqueue_inode_s *msgq,
                      FAR struct mqueue_msg_s **rcvmsg,
                      FAR const struct timespec *abstime,
                      clock_t ticks)
{
  FAR struct mqueue_msg_s *newmsg;
  FAR struct mqueue_msg_s *oldmsg;
  FAR struct tcb_s *rtcb = this_task();

#ifdef CONFIG_CANCELLATION_POINTS
  /* nxmq_wait_receive() is not a cancellation point, but it may be called
   * from mq_receive() or mq_timedreceive() which are cancellation point.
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
                              nxmq_rcvtimeout);
    }
  else if (ticks >= 0)
    {
      tcb_timer_start_ticks(rtcb, ticks, nxmq_rcvtimeout);
    }

  /* A sender gives its message to this task in 'waitmsg' of the TCB.  A
   * signal handler may run on this task after it was given a message and
   * before it takes the message below.  If the signal handler waits for
   * a message as well, the message of the interrupted wait must not be
   * lost.  So save 'waitmsg' here and restore it when the wait is over.
   */

  oldmsg        = rtcb->waitmsg;
  rtcb->waitmsg = NULL;

  msgq->cmn.nwaitnotempty++;

  /* Initialize the 'errcode" used to communication wake-up error
   * conditions.
   */

  rtcb->waitobj = msgq;
  rtcb->errcode = OK;

  /* Remove the tcb task from the running list. */

  nxsched_remove_self(rtcb);

  /* Add the task to the specified blocked task list */

  rtcb->task_state = TSTATE_WAIT_MQNOTEMPTY;
  nxsched_add_prioritized(rtcb, MQ_WNELIST(msgq->cmn));

  /* Now, perform the context switch */

  up_switch_context(this_task(), rtcb);

  /* When we resume at this point, either (1) a sender has given its
   * message to this task, or (2) the wait has been interrupted by
   * a signal.  We can detect the latter case be examining the
   * errno value (should be either EINTR or ETIMEDOUT).
   *
   * There is no need to wait again:  In case (1) the message belongs to
   * this task only, no other task can have received it.
   */

  newmsg        = rtcb->waitmsg;
  rtcb->waitmsg = oldmsg;

  DEBUGASSERT(newmsg != NULL || rtcb->errcode != OK);

  if (abstime || ticks >= 0)
    {
      tcb_timer_cancel(rtcb);
    }

  *rcvmsg = newmsg;
  return -rtcb->errcode;
}

/****************************************************************************
 * Name: nxmq_notify_receive
 *
 * Description:
 *   This is internal, common logic shared by both [nx]mq_receive and
 *   [nx]mq_timedreceive.
 *   This function notifies any tasks that are waiting for the message queue
 *   to become non-empty. This function is called after a message is
 *   received from the message queue.
 *
 * Input Parameters:
 *   msgq    - Message queue descriptor
 *
 * Returned Value:
 *   Returns the length of the received message.  This function does not
 *   fail.
 *
 * Assumptions:
 * - Pre-emption should be disabled throughout this call.
 *
 ****************************************************************************/

void nxmq_notify_receive(FAR struct mqueue_inode_s *msgq)
{
  FAR struct tcb_s *btcb;

  /* Check if any tasks are waiting for the MQ not full event. */

  if (msgq->cmn.nwaitnotfull > 0)
    {
      FAR struct tcb_s *rtcb = this_task();

      /* Find the highest priority task that is waiting for
       * this queue to be not-full in waitfornotfull list.
       * This must be performed in a critical section because
       * messages can be sent from interrupt handlers.
       */

      btcb = (FAR struct tcb_s *)dq_remfirst(MQ_WNFLIST(msgq->cmn));

      /* If one was found, unblock it.  NOTE:  There is a race
       * condition here:  the queue might be full again by the
       * time the task is unblocked
       */

      DEBUGASSERT(btcb != NULL);

      tcb_timer_cancel(btcb);

      msgq->cmn.nwaitnotfull--;

      /* Indicate that the wait is over. */

      btcb->waitobj = NULL;

      /* Add the task to ready-to-run task list and
       * perform the context switch if one is needed
       */

      if (nxsched_add_readytorun(btcb))
        {
          up_switch_context(this_task(), rtcb);
        }
    }
}
