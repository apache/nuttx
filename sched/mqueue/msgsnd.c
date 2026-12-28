/****************************************************************************
 * sched/mqueue/msgsnd.c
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

#include <assert.h>

#include <nuttx/cancelpt.h>

#include "sched/sched.h"
#include "mqueue/msg.h"
#include "task/task.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: msgsnd_wait
 ****************************************************************************/

static int msgsnd_wait(FAR struct msgq_s *msgq, size_t msgsz, int msgflg)
{
  FAR struct mqueue_cmn_s *cmn;
  FAR struct tcb_s *rtcb;
  int msqid = msgq->id;

#ifdef CONFIG_CANCELLATION_POINTS
  /* msgsnd_wait() is not a cancellation point, but may be called via
   * msgsnd() which are cancellation points.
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

  if (nxtask_kcanceled(this_task()))
    {
      return -ECANCELED;
    }

  /* Loop until the queue has room for msgsz more bytes and the pool has
   * a free message.  Wait in the list of the queue or in the list of the
   * pool.
   */

  for (; ; )
    {
      if (msgsz > msgq->qbytes || msgq->cbytes > msgq->qbytes - msgsz)
        {
          cmn = &msgq->cmn;
        }
      else if (list_is_empty(&g_msgfreelist))
        {
          cmn = &g_msgpoolwait;
        }
      else
        {
          return OK;
        }

      /* Should we block until there is sufficient space? */

      if ((msgflg & IPC_NOWAIT) != 0)
        {
          return -EAGAIN;
        }

      /* Block until the message queue is no longer full.
       * When we are unblocked, we will try again
       */

      rtcb          = this_task();
      rtcb->waitobj = cmn;
      cmn->nwaitnotfull++;

      /* Initialize the errcode used to communication wake-up error
       * conditions.
       */

      rtcb->errcode  = OK;

      /* Make sure this is not the idle task, descheduling that
       * isn't going to end well.
       */

      DEBUGASSERT(!is_idle_task(rtcb));

      /* Remove the tcb task from the running list. */

      nxsched_remove_self(rtcb);

      /* Add the task to the specified blocked task list */

      rtcb->task_state = TSTATE_WAIT_MQNOTFULL;
      nxsched_add_prioritized(rtcb, MQ_WNFLIST(*cmn));

      /* Now, perform the context switch */

      up_switch_context(this_task(), rtcb);

      /* When we resume at this point, either (1) the message queue
       * is no longer empty, or (2) the wait has been interrupted by
       * a signal.  We can detect the latter case be examining the
       * per-task errno value (should be EINTR or ETIMEOUT).
       */

      if (rtcb->errcode != OK)
        {
          return -rtcb->errcode;
        }

      /* msgctl(IPC_RMID) may have freed the queue before this task ran */

      if (nxmsg_lookup(msqid) != msgq)
        {
          return -EIDRM;
        }
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: msgsnd
 *
 * Description:
 *   The msgsnd() function is used to send a message to the queue
 *   associated with the message queue identifier specified by msqid.
 *   The msgp argument points to a user-defined buffer that must contain
 *   first a field of type long int that will specify the type of the
 *   message, and then a data portion that will hold the data bytes of
 *   the message.
 *
 * Input Parameters:
 *   msqid  - Message queue identifier
 *   msgp   - Pointer to a buffer with the message to be sent
 *   msgsz  - Length of the data part of the message to be sent
 *   msgflg - Operations flags
 *
 * Returned Value:
 *   On success, msgsnd() returns 0 (OK); on error, -1 (ERROR)
 *   is returned, with errno set to indicate the error:
 *
 *   EAGAIN   The queue is full or no free message is left, and
 *            IPC_NOWAIT is set or the caller is an interrupt handler.
 *   EINVAL   msqid is not a valid message queue identifier, mtype is
 *            less than 1, or msgsz is greater than the maximum message
 *            size of the queue.
 *   EINTR    The call was interrupted by a signal handler.
 *   EIDRM    The queue was removed while the caller waited.
 *
 ****************************************************************************/

int msgsnd(int msqid, FAR const void *msgp, size_t msgsz, int msgflg)
{
  FAR const struct mymsg *buf = msgp;
  FAR struct msgbuf_s *msg;
  FAR struct msgq_s *msgq;
  bool cancelpt = !up_interrupt_context();
  irqstate_t flags;
  int ret = OK;

  /* msgsnd() is a cancellation point when called from task context */

  if (cancelpt)
    {
      enter_cancellation_point();
    }

  if (msgp == NULL)
    {
      ret = -EFAULT;
      goto errout;
    }

  flags = enter_critical_section();

  msgq = nxmsg_lookup(msqid);
  if (msgq == NULL)
    {
      ret = -EINVAL;
      goto errout_with_critical;
    }

  if (buf->mtype < 1 || msgsz > msgq->maxmsgsize)
    {
      ret = -EINVAL;
      goto errout_with_critical;
    }

  /* Is the message queue FULL, or the pool of free messages empty? */

  if (msgsz > msgq->qbytes || msgq->cbytes > msgq->qbytes - msgsz ||
      list_is_empty(&g_msgfreelist))
    {
      if (cancelpt) /* Not in an interrupt handler? */
        {
          /* No.. the message queue is full.  Wait for space to become
           * available in the message queue.
           */

          ret = msgsnd_wait(msgq, msgsz, msgflg);
        }
      else
        {
          /* Yes.. an interrupt handler cannot wait */

          ret = -EAGAIN;
        }
    }

  if (ret == OK)
    {
      /* Now allocate the message. */

      msg = (FAR struct msgbuf_s *)list_remove_head(&g_msgfreelist);
      DEBUGASSERT(msg != NULL);

      /* Check if the message was successfully allocated */

      msg->msize = msgsz;
      msg->mtype = buf->mtype;
      memcpy(msg->mtext, buf->mtext, msgsz);

      /* Insert the new message in the message queue */

      list_add_tail(&msgq->msglist, &msg->node);

      msgq->cbytes += msgsz;
      msgq->lspid   = nxsched_getpid();
      msgq->stime   = time(NULL);

      /* A receiver waits for one type: the first one may not want this
       * message, and another one may.
       */

      nxmsg_wakeup_receivers(msgq);
    }

errout_with_critical:
  leave_critical_section(flags);
errout:
  if (cancelpt)
    {
      leave_cancellation_point();
    }

  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return OK;
}
