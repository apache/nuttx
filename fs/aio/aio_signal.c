/****************************************************************************
 * fs/aio/aio_signal.c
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
#include <signal.h>
#include <aio.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <nuttx/signal.h>

#include "aio/aio.h"

#ifdef CONFIG_FS_AIO

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: aio_signal
 *
 * Description:
 *   Publish the final result of an I/O and signal the client that it has
 *   completed.
 *
 * Input Parameters:
 *   pid    - ID of the task to signal
 *   aiocbp - Pointer to the asynchronous I/O state structure that includes
 *            information about how to signal the client
 *   result - The final result of the I/O, stored into aiocbp->aio_result
 *
 * Returned Value:
 *   Zero (OK) if the client was successfully signalled.  Otherwise, a
 *   negated errno value is returned.
 *
 * Assumptions:
 *   The aiocbp is owned by the submitter.  The submitter may decide that
 *   the I/O has completed just by polling aio_result (aio_error(),
 *   aio_suspend(), lio_listio() all do), and may then call aio_return()
 *   and free or reuse the aiocb without waiting for any notification.  So
 *   once aio_result leaves -EINPROGRESS this function must not dereference
 *   aiocbp again.  Callers must not store aio_result themselves; they pass
 *   the result here instead.
 *
 ****************************************************************************/

int aio_signal(pid_t pid, FAR struct aiocb *aiocbp, ssize_t result)
{
  FAR struct sigwork_s *lio_work;
  FAR struct sigwork_s *work;
  struct sigevent lio_event;
  struct sigevent event;
  union sigval value;
  int status;
  int ret;
  bool last = false; /* This completion emptied the lio_listio batch */

  DEBUGASSERT(aiocbp);

  ret = OK; /* Assume success */

  /* Finish every access to *aiocbp before the result is published.
   *
   * Unlink from the lio_listio batch first.  list_delete() also updates
   * the neighboring batch entries, which are other aiocbs of the same
   * batch: because an entry leaves the list before its result is
   * published, every entry still on the list is still in progress and
   * thus still valid.  Even the in-list check needs the lock: completing a
   * neighboring batch entry updates lio_link.prev under it.  The lock is
   * held until this entry has queued its own notification, so the batch
   * cannot look complete before that.
   */

  aio_lock();
  if (list_in_list(&aiocbp->lio_link))
    {
      last = list_is_empty(&aiocbp->lio_link);
      list_delete(&aiocbp->lio_link);
    }

  /* Copy what the notifications need.  nxsig_notification() reads the
   * sigevent only during the call, so local copies are enough.  The
   * sigwork addresses and the SIGPOLL value are computed here as plain
   * pointer values and are not dereferenced for SIGEV_NONE/SIGEV_SIGNAL.
   */

  event           = aiocbp->aio_sigevent;
  work            = &aiocbp->aio_sigwork;
  lio_event       = aiocbp->lio_sigevent;
  lio_work        = &aiocbp->lio_sigwork;
  value.sival_ptr = aiocbp;

  /* Publish the result.  The barrier keeps the accesses above from being
   * reordered after this store.  The result must be visible before any
   * notification below: a client woken by SIGPOLL rechecks aio_result and
   * would otherwise wait again for a signal it has already consumed.
   *
   * From here on, aiocbp must not be dereferenced.
   */

  SMP_MB();
  aiocbp->aio_result = result;

  /* Signal the client */

  status = nxsig_notification(pid, &event, SI_ASYNCIO, work);
  aio_unlock();

  if (status < 0)
    {
      ferr("ERROR: nxsig_notification failed: %d\n", status);
      if (ret >= OK)
        {
          ret = status;
        }
    }

  /* Send the poll signal in any event in case the caller is waiting
   * on sig_suspend();
   */

  status = nxsig_queue(pid, SIGPOLL, value);
  if (status < 0)
    {
      ferr("ERROR: nxsig_queue #2 failed: %d\n", status);
      if (ret >= OK)
        {
          ret = status;
        }
    }

  /* This I/O was queued by lio_listio and emptied the batch: signal the
   * client that all I/O of the batch has completed.
   */

  if (last)
    {
      status = nxsig_notification(pid, &lio_event, SI_ASYNCIO, lio_work);
      if (status < 0)
        {
          ferr("ERROR: nxsig_notification failed: %d\n", status);
          if (ret >= OK)
            {
              ret = status;
            }
        }
    }

  /* Make sure that errno is set correctly on return */

  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return OK;
}

#endif /* CONFIG_FS_AIO */
