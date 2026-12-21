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
#include <string.h>
#include <aio.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <nuttx/kmalloc.h>
#include <nuttx/sched.h>
#include <nuttx/signal.h>
#include <nuttx/fs/fs.h>

#include "aio/aio.h"

#ifdef CONFIG_FS_AIO

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: aio_notify
 *
 * Description:
 *   Send one notification.
 *
 * Input Parameters:
 *   pid   - ID of the task to notify
 *   event - How to notify the task
 *   work  - The work for a SIGEV_THREAD notification
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void aio_notify(pid_t pid, FAR struct sigevent *event,
                       FAR struct sigwork_s *work)
{
  int ret;

  ret = nxsig_notification(pid, event, SI_ASYNCIO, work);
  if (ret < 0)
    {
      ferr("ERROR: nxsig_notification failed: %d\n", ret);
    }
}

#ifdef CONFIG_SIG_EVTHREAD
/****************************************************************************
 * Name: aioc_free_worker and aio_lio_free_worker
 *
 * Description:
 *   Free an object after its SIGEV_THREAD notification.  The work queue
 *   takes the work in the order it was queued, so the notification has
 *   left the queue.  nxsig_cancel_notification() waits if it still runs.
 *
 ****************************************************************************/

static void aioc_free_worker(FAR void *arg)
{
  FAR struct aio_container_s *aioc = arg;

  nxsig_cancel_notification(&aioc->aioc_sigwork);
  aioc_free(aioc);
}

static void aio_lio_free_worker(FAR void *arg)
{
  FAR struct aio_lio_s *lio = arg;

  nxsig_cancel_notification(&lio->lio_sigwork);
  kmm_free(lio);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: aio_lio_put
 *
 * Description:
 *   Give back a reference to a lio_listio() notification.  The last
 *   reference sends the notification if 'notify' is true, and frees the
 *   object.
 *
 * Input Parameters:
 *   lio    - The lio_listio() notification
 *   notify - Send the notification with the last reference
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void aio_lio_put(FAR struct aio_lio_s *lio, bool notify)
{
  bool last;

  aio_lock();
  last = --lio->lio_refs == 0;
  aio_unlock();

  if (last)
    {
      if (notify)
        {
          aio_notify(lio->lio_pid, &lio->lio_sigevent, &lio->lio_sigwork);
        }

#ifdef CONFIG_SIG_EVTHREAD
      /* Keep the sigwork until the work queue has taken it */

      if (notify && AIO_THREAD_NOTIFY(&lio->lio_sigevent) &&
          work_queue(SIG_EVTHREAD_WORK, &lio->lio_free,
                     aio_lio_free_worker, lio, 0) >= 0)
        {
          return;
        }
#endif

      kmm_free(lio);
    }
}

/****************************************************************************
 * Name: aio_signal
 *
 * Description:
 *   Publish the final result of an I/O, signal the client that it has
 *   completed and release the container.  The caller must be in the
 *   address environment of the client.  The container must not be used
 *   by the caller after this call.
 *
 * Input Parameters:
 *   aioc   - The AIO container of the request
 *   result - The final result of the I/O, stored into aio_result
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The aiocb is owned by the submitter.  The submitter may decide that
 *   the I/O has completed just by polling aio_result (aio_error(),
 *   aio_suspend(), lio_listio() all do), and may then call aio_return()
 *   and free or reuse the aiocb without waiting for any notification.  So
 *   once aio_result leaves -EINPROGRESS this function must not dereference
 *   the aiocb again.  The notifications use the copies in the container.
 *
 ****************************************************************************/

void aio_signal(FAR struct aio_container_s *aioc, ssize_t result)
{
  FAR struct aiocb *aiocbp = aioc->aioc_aiocbp;
  FAR struct aio_lio_s *lio;
  union sigval value;
  pid_t pid;
  int ret;

  /* Take the lio_listio() reference of the request.  aio_cleanup() gives
   * it back if it is still in the container.
   */

  aio_lock();
  pid = aioc->aioc_pid;
  lio = aioc->aioc_lio;
  aioc->aioc_lio = NULL;
  aio_unlock();

  /* Publish the result.  The barrier keeps the accesses above from being
   * reordered after this store.  The result must be visible before any
   * notification below: a client woken by SIGPOLL rechecks aio_result and
   * would otherwise wait again for a signal it has already consumed.
   *
   * From here on, aiocbp must not be dereferenced.
   */

  SMP_MB();
  aiocbp->aio_result = result;

  /* Signal the client, unless aio_cleanup() owns the container: the task
   * exits.
   */

  if (pid != INVALID_PROCESS_ID)
    {
      aio_notify(pid, &aioc->aioc_sigevent, &aioc->aioc_sigwork);

      /* Send the poll signal in any event in case the caller is waiting
       * on sig_suspend();
       */

      value.sival_ptr = aiocbp;
      ret = nxsig_queue(pid, SIGPOLL, value);
      if (ret < 0)
        {
          ferr("ERROR: nxsig_queue #2 failed: %d\n", ret);
        }
    }

  /* This I/O was queued by lio_listio: signal the client when all I/O of
   * the list has completed.
   */

  if (lio != NULL)
    {
      aio_lio_put(lio, pid != INVALID_PROCESS_ID);
    }

  /* Release the container.  A container that aio_cleanup() owns is not in
   * the pending list: aio_cleanup() releases it.
   */

  aio_lock();
  if (aioc->aioc_pid != INVALID_PROCESS_ID)
    {
      list_delete(&aioc->aioc_link);
      if (aioc->aioc_filep != NULL)
        {
          file_put(aioc->aioc_filep);
        }

#ifdef CONFIG_SIG_EVTHREAD
      /* Keep the sigwork until the work queue has taken it */

      if (!AIO_THREAD_NOTIFY(&aioc->aioc_sigevent) ||
          work_queue(SIG_EVTHREAD_WORK, &aioc->aioc_work,
                     aioc_free_worker, aioc, 0) < 0)
#endif
        {
          aioc_free(aioc);
        }
    }

  aio_unlock();
}

/****************************************************************************
 * Name: aio_fail
 *
 * Description:
 *   Complete a request that failed before it was queued, as if it failed
 *   in the worker: publish the error and send the notification of the
 *   request.  A container that is not in the pending list holds the copy
 *   of the notification.
 *
 * Input Parameters:
 *   aiocbp - The AIO control block of the request
 *   result - The negated errno value, stored into aio_result
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void aio_fail(FAR struct aiocb *aiocbp, ssize_t result)
{
  FAR struct aio_container_s *aioc;
  struct sigevent event;

  /* Without a notification, only publish the error */

  event = aiocbp->aio_sigevent;
  if (event.sigev_notify == SIGEV_NONE || nxsig_event_valid(&event) < 0)
    {
      aiocbp->aio_result = result;
      return;
    }

  aioc = aioc_alloc();
  if (aioc == NULL)
    {
      aiocbp->aio_result = result;
      return;
    }

  memset(aioc, 0, sizeof(struct aio_container_s));
  list_initialize(&aioc->aioc_link);
  aioc->aioc_aiocbp   = aiocbp;
  aioc->aioc_sigevent = event;
  aioc->aioc_fildes   = aiocbp->aio_fildes;
  aioc->aioc_pid      = nxsched_getpid();

  aio_signal(aioc, result);
}

#endif /* CONFIG_FS_AIO */
