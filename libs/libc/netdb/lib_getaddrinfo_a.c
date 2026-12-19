/****************************************************************************
 * libs/libc/netdb/lib_getaddrinfo_a.c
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

#include <errno.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <netdb.h>

#include "libc.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Heap-allocated batch context, owned and freed by the worker thread.
 * Contains only the data the worker needs; the status of a request is
 * protected by its gaicb (ar_lock / ar_cond).
 */

struct gai_batch_arg
{
  struct sigevent   sevp;   /* Batch-completion sigevent copy   */
  pid_t             pid;    /* Caller PID for SIGEV_SIGNAL      */
  int               next;   /* Next entry to work on            */
  int               nitems; /* Number of entries in list        */
  FAR struct gaicb *list[]; /* Copy of the gaicb pointer array  */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Broadcast whenever any request completes, so that gai_suspend() can wait
 * for the first completion among several requests.
 */

static pthread_mutex_t g_gai_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_gai_cond = PTHREAD_COND_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gai_complete
 *
 * Description:
 *   Store the final status of a request and wake up its waiters.
 *
 ****************************************************************************/

static void gai_complete(FAR struct gaicb *req, int ret)
{
  bool updated = false;

  pthread_mutex_lock(&req->ar_lock);
  if (req->ar_return == EAI_INPROGRESS)
    {
      if (ret == EAI_CANCELED && req->ar_result != NULL)
        {
          freeaddrinfo(req->ar_result);
          req->ar_result = NULL;
        }

      req->ar_return = ret;
      pthread_cond_broadcast(&req->ar_cond);
      updated = true;
    }

  pthread_mutex_unlock(&req->ar_lock);

  if (updated)
    {
      pthread_mutex_lock(&g_gai_lock);
      pthread_cond_broadcast(&g_gai_cond);
      pthread_mutex_unlock(&g_gai_lock);
    }
}

/****************************************************************************
 * Name: gai_inprogress
 *
 * Description:
 *   Return the number of requests of the list that are still in progress.
 *
 ****************************************************************************/

static int gai_inprogress(FAR const struct gaicb * const list[], int n)
{
  int count = 0;
  int i;

  for (i = 0; i < n; i++)
    {
      FAR struct gaicb *req = (FAR struct gaicb *)list[i];

      if (req != NULL)
        {
          pthread_mutex_lock(&req->ar_lock);
          if (req->ar_return == EAI_INPROGRESS)
            {
              count++;
            }

          pthread_mutex_unlock(&req->ar_lock);
        }
    }

  return count;
}

/****************************************************************************
 * Name: gai_notify
 *
 * Description:
 *   Fire the batch-completion sigevent.
 *
 ****************************************************************************/

static void gai_notify(FAR const struct sigevent *sevp, pid_t pid)
{
  switch (sevp->sigev_notify)
    {
      case SIGEV_SIGNAL:
        sigqueue(pid, sevp->sigev_signo, sevp->sigev_value);
        break;

#ifdef CONFIG_SIG_EVTHREAD
      case SIGEV_THREAD:
        if (sevp->sigev_notify_function != NULL)
          {
            sevp->sigev_notify_function(sevp->sigev_value);
          }
        break;
#endif

      default:
        break;
    }
}

/****************************************************************************
 * Name: gai_worker_cleanup
 *
 * Description:
 *   Cleanup handler pushed via pthread_cleanup_push() inside gai_worker().
 *   Runs on cancellation (pthread_cancel) and the normal completion path.
 *   Marks remaining in-progress requests as EAI_CANCELED and signals
 *   their condvars, fires the batch sigevent, then frees the batch arg.
 *
 ****************************************************************************/

static void gai_worker_cleanup(FAR void *arg)
{
  FAR struct gai_batch_arg *barg = arg;

  for (; barg->next < barg->nitems; barg->next++)
    {
      FAR struct gaicb *req = barg->list[barg->next];

      if (req != NULL)
        {
          gai_complete(req, EAI_CANCELED);
        }
    }

  gai_notify(&barg->sevp, barg->pid);
  lib_free(barg);
}

/****************************************************************************
 * Name: gai_worker
 *
 * Description:
 *   Iterates over all gaicb entries, calls getaddrinfo() synchronously for
 *   each, writes results into the gaicb under req->ar_lock, then calls
 *   pthread_cleanup_pop(1) to fire the batch sigevent and free resources.
 *
 ****************************************************************************/

static FAR void *gai_worker(FAR void *arg)
{
  FAR struct gai_batch_arg *barg = arg;
  pthread_t self = pthread_self();
  int oldstate;
  int ret;
  int i;

  pthread_cleanup_push(gai_worker_cleanup, barg);

  for (i = 0; i < barg->nitems; i++)
    {
      FAR struct gaicb *req = barg->list[i];

      if (req != NULL)
        {
          pthread_mutex_lock(&req->ar_lock);
          req->ar_worker = self;
          pthread_mutex_unlock(&req->ar_lock);
        }
    }

  for (; barg->next < barg->nitems; barg->next++)
    {
      FAR struct gaicb *req = barg->list[barg->next];

      if (req != NULL)
        {
          FAR struct addrinfo *res = NULL;

          ret = getaddrinfo(req->ar_name, req->ar_service,
                            req->ar_request, &res);

          /* Store result and mark complete without a cancellation window
           * between assigning ar_result and transitioning ar_return.
           */

          pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, &oldstate);
          pthread_mutex_lock(&req->ar_lock);
          req->ar_result = res;
          pthread_mutex_unlock(&req->ar_lock);
          gai_complete(req, ret);
          pthread_setcancelstate(oldstate, NULL);
        }
    }

  /* Normal completion: pop with executing the cleanup handler */

  pthread_cleanup_pop(1);
  return NULL;
}

/****************************************************************************
 * Name: gai_cb_init
 *
 * Description:
 *   Initialize a gaicb's synchronization primitives (ar_lock, ar_cond)
 *   and reset its result fields (ar_result, ar_return, ar_worker) to
 *   their initial state prior to dispatch.
 *
 * Note:
 *   ar_lock/ar_cond don't need to be destroyed manually, since both
 *   functions are the trivial operation for the the simple mutex.
 *
 ****************************************************************************/

static int gai_cb_init(FAR struct gaicb *req)
{
  pthread_mutexattr_t attr;
  int ret;

  ret = pthread_mutexattr_init(&attr);
  if (ret != 0)
    {
      return ret;
    }

  pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_NONE);
  pthread_mutexattr_setrobust(&attr, PTHREAD_MUTEX_STALLED);

  req->ar_result = NULL;
  req->ar_return = EAI_INPROGRESS;
  req->ar_worker = 0;

  ret = pthread_mutex_init(&req->ar_lock, &attr);
  pthread_mutexattr_destroy(&attr);
  if (ret != 0)
    {
      return ret;
    }

  ret = pthread_cond_init(&req->ar_cond, NULL);
  if (ret != 0)
    {
      pthread_mutex_destroy(&req->ar_lock);
      return ret;
    }

  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: getaddrinfo_a
 *
 * Description:
 *   Asynchronous address resolution.
 *
 *   mode == GAI_WAIT:   resolve synchronously in the caller's thread.
 *   mode == GAI_NOWAIT: spawn a per-batch worker thread and return 0.
 *                       gai_cancel() waits for it on cancellation.
 *
 * Returned Value:
 *   0 on success; EAI_AGAIN, EAI_MEMORY, or EAI_SYSTEM on error.
 *
 ****************************************************************************/

int getaddrinfo_a(int mode, FAR struct gaicb *list[], int n,
                  FAR struct sigevent *sevp)
{
  FAR struct gai_batch_arg *barg;
  FAR struct gaicb *req;
  pthread_attr_t attr;
  pthread_t tid;
  int nvalid = 0;
  int ret;
  int i;

  if (list == NULL || n < 0 || (mode != GAI_WAIT && mode != GAI_NOWAIT))
    {
      return EAI_SYSTEM;
    }

  if (sevp != NULL &&
      sevp->sigev_notify != SIGEV_NONE &&
      sevp->sigev_notify != SIGEV_SIGNAL
#ifdef CONFIG_SIG_EVTHREAD
      && sevp->sigev_notify != SIGEV_THREAD
#endif
     )
    {
      return EAI_SYSTEM;
    }

  /* Initialize gaicb and call getaddrinfo in the wait mode */

  for (i = 0; i < n; i++)
    {
      req = list[i];
      if (req != NULL)
        {
          ret = gai_cb_init(req);
          if (ret != 0)
            {
              ret = EAI_SYSTEM;
              goto err;
            }

          nvalid++;
          if (mode == GAI_WAIT)
            {
              req->ar_return = getaddrinfo(req->ar_name,
                                           req->ar_service,
                                           req->ar_request,
                                           &req->ar_result);
            }
        }
    }

  if (mode == GAI_WAIT || nvalid == 0)
    {
      if (mode == GAI_NOWAIT && sevp != NULL)
        {
          gai_notify(sevp, getpid());
        }

      return 0;
    }

  /* Build batch arg and spawn detached worker thread for no wait mode */

  barg = lib_malloc(sizeof(struct gai_batch_arg) +
                    n * sizeof(FAR struct gaicb *));
  if (barg == NULL)
    {
      ret = EAI_MEMORY;
      goto err;
    }

  barg->next   = 0;
  barg->nitems = n;
  barg->pid    = getpid();

  memcpy(barg->list, list, n * sizeof(FAR struct gaicb *));

  if (sevp != NULL)
    {
      barg->sevp = *sevp;
    }
  else
    {
      memset(&barg->sevp, 0, sizeof(barg->sevp));
      barg->sevp.sigev_notify = SIGEV_NONE;
    }

  pthread_attr_init(&attr);
  pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
  pthread_attr_setstacksize(&attr, CONFIG_NETDB_GETADDRINFO_A_STACKSIZE);

  ret = pthread_create(&tid, &attr, gai_worker, barg);
  pthread_attr_destroy(&attr);

  if (ret != 0)
    {
      lib_free(barg);
      ret = EAI_MEMORY;
      goto err;
    }

  for (i = 0; i < n; i++)
    {
      req = list[i];
      if (req != NULL)
        {
          pthread_mutex_lock(&req->ar_lock);
          req->ar_worker = tid;
          pthread_mutex_unlock(&req->ar_lock);
        }
    }

  return 0;

err:
  for (i = 0; i < n; i++)
    {
      req = list[i];
      if (req != NULL)
        {
          req->ar_return = ret;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: gai_suspend
 *
 * Description:
 *   Block until at least one of the requests of list[] that are in progress
 *   completes, or the timeout expires.  Requests that have already
 *   completed and NULL entries are ignored, as glibc does.
 *
 * Returned Value:
 *   0           - a request of the list completed during the call.
 *   EAI_ALLDONE - no request of the list is in progress.
 *   EAI_AGAIN   - timeout expired before any request completed.
 *   EAI_INTR    - interrupted by a signal.
 *   EAI_SYSTEM  - system error or list is NULL.
 *
 ****************************************************************************/

int gai_suspend(FAR const struct gaicb * const list[], int n,
                FAR const struct timespec *timeout)
{
  struct timespec timeout_abs;
  int oldstate;
  int pending;
  int ret = 0;
  int rc;

  if (list == NULL || n < 0)
    {
      return EAI_SYSTEM;
    }

  if (n == 0)
    {
      return EAI_ALLDONE;
    }

  if (timeout != NULL)
    {
      if (timeout->tv_sec < 0 || timeout->tv_nsec < 0 ||
          timeout->tv_nsec >= NSEC_PER_SEC)
        {
          return EAI_SYSTEM;
        }

      if (clock_gettime(CLOCK_REALTIME, &timeout_abs) < 0)
        {
          return EAI_SYSTEM;
        }

      timeout_abs.tv_sec  += timeout->tv_sec;
      timeout_abs.tv_nsec += timeout->tv_nsec;
      if (timeout_abs.tv_nsec >= NSEC_PER_SEC)
        {
          timeout_abs.tv_sec++;
          timeout_abs.tv_nsec -= NSEC_PER_SEC;
        }
    }

  /* g_gai_lock is held from the first count to the wait, and every
   * completion takes it before broadcasting g_gai_cond, so a completion
   * cannot be missed.  Cancellation is disabled during the wait so that
   * g_gai_lock is never left locked by a cancelled caller.
   */

  pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, &oldstate);
  pthread_mutex_lock(&g_gai_lock);

  pending = gai_inprogress(list, n);
  if (pending == 0)
    {
      ret = EAI_ALLDONE;
    }
  else if (timeout != NULL && timeout->tv_sec == 0 && timeout->tv_nsec == 0)
    {
      ret = EAI_AGAIN;
    }
  else
    {
      while (gai_inprogress(list, n) >= pending)
        {
          rc = timeout != NULL
              ? pthread_cond_timedwait(&g_gai_cond, &g_gai_lock,
                                       &timeout_abs)
              : pthread_cond_wait(&g_gai_cond, &g_gai_lock);
          if (rc == ETIMEDOUT)
            {
              ret = EAI_AGAIN;
              break;
            }
          else if (rc == EINTR)
            {
              ret = EAI_INTR;
              break;
            }
          else if (rc != 0)
            {
              ret = EAI_SYSTEM;
              break;
            }
        }
    }

  pthread_mutex_unlock(&g_gai_lock);
  pthread_setcancelstate(oldstate, NULL);
  return ret;
}

/****************************************************************************
 * Name: gai_error
 *
 * Description:
 *   Return the status of an async request.
 *
 ****************************************************************************/

int gai_error(FAR struct gaicb *req)
{
  int ret = EAI_SYSTEM;

  if (req != NULL)
    {
      pthread_mutex_lock(&req->ar_lock);
      ret = req->ar_return;
      pthread_mutex_unlock(&req->ar_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: gai_cancel
 *
 * Description:
 *   Cancel an async lookup.  If the request is still in progress,
 *   send pthread_cancel to the worker thread.
 *
 *   This function cancels the entire worker thread, which affects
 *   ALL requests in the same batch, not just the single req passed in.
 *
 * Returned Value:
 *   EAI_CANCELED    - cancel was requested.
 *   EAI_ALLDONE     - request has already completed or been canceled.
 *   EAI_SYSTEM      - req is NULL.
 *
 ****************************************************************************/

int gai_cancel(FAR struct gaicb *req)
{
  int ret = EAI_ALLDONE;

  if (req == NULL)
    {
      return EAI_SYSTEM;
    }

  pthread_mutex_lock(&req->ar_lock);
  if (req->ar_return == EAI_INPROGRESS)
    {
      if (req->ar_worker != 0)
        {
          pthread_cancel(req->ar_worker);
        }

      while (req->ar_return == EAI_INPROGRESS)
        {
          pthread_cond_wait(&req->ar_cond, &req->ar_lock);
        }

      ret = req->ar_return == EAI_CANCELED ? EAI_CANCELED : EAI_ALLDONE;
    }

  pthread_mutex_unlock(&req->ar_lock);

  return ret;
}
