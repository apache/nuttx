/****************************************************************************
 * sched/wqueue/kwork_thread.c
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

#include <unistd.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/list.h>
#include <nuttx/nuttx.h>
#include <nuttx/wqueue.h>
#include <nuttx/kthread.h>
#include <nuttx/semaphore.h>
#include <nuttx/sched.h>

#include "sched/sched.h"
#include "wqueue/wqueue.h"

#if defined(CONFIG_SCHED_WORKQUEUE)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_SCHED_CRITMONITOR_MAXTIME_WQUEUE
#  define CONFIG_SCHED_CRITMONITOR_MAXTIME_WQUEUE 0
#endif

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_WQUEUE > 0
#  define CALL_WORKER(worker, arg) \
     do \
       { \
         clock_t start; \
         clock_t elapsed; \
         start = perf_gettime(); \
         worker(arg); \
         elapsed = perf_gettime() - start; \
         if (elapsed > CONFIG_SCHED_CRITMONITOR_MAXTIME_WQUEUE) \
           { \
             CRITMONITOR_PANIC("WORKER %p execute too long %ju\n", \
                               worker, (uintmax_t)elapsed); \
           } \
       } \
     while (0)
#else
#  define CALL_WORKER(worker, arg) worker(arg)
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if defined(CONFIG_SCHED_HPWORK)
/* The state of the kernel mode, high priority work queue(s). */

#undef g_hpwork
DEFINE_PER_CPU_BSS_BMP(struct hp_wqueue_s, g_hpwork);

#  define g_hpwork this_cpu_var_bmp(g_hpwork)
#endif /* CONFIG_SCHED_HPWORK */

#if defined(CONFIG_SCHED_LPWORK)
/* The state of the kernel mode, low priority work queue(s). */

#undef g_lpwork
DEFINE_PER_CPU_BSS_BMP(struct lp_wqueue_s, g_lpwork);

#  define g_lpwork this_cpu_var_bmp(g_lpwork)
#endif /* CONFIG_SCHED_LPWORK */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: work_post
 *
 * Description:
 *   Post a semaphore count times.  The caller must not hold wqueue->lock:
 *   nxsem_post() can enter the critical section.
 *
 ****************************************************************************/

static inline_function void work_post(FAR sem_t *sem, unsigned int count)
{
  while (count-- > 0)
    {
      nxsem_post(sem);
    }
}

/****************************************************************************
 * Name: work_dispatch
 *
 * Description:
 *   Move the expired work to the expired queue and run all of it on the
 *   given worker thread.
 *
 * Input Parameters:
 *   wqueue  - The work queue.
 *   kworker - The worker thread.
 *
 * Returned Value:
 *   true if the work queue is being freed and the thread should exit.
 *
 ****************************************************************************/

static inline_function bool work_dispatch(FAR struct kwork_wqueue_s *wqueue,
                                          FAR struct kworker_s *kworker)
{
  FAR struct work_s *running = kworker->work;
  FAR struct work_s *work;
  FAR struct work_s *next;
  unsigned int count = 0;
  unsigned int nwake = 0;
  unsigned int nwait = 0;
  clock_t      ticks = clock_systime_ticks();
  irqstate_t   flags;
  worker_t     worker;
  FAR void    *arg;
  bool         exit = false;

  /* And check first entry in the work queue. Since we have disabled
   * interrupts we know:  (1) we will not be suspended unless we do
   * so ourselves, and (2) there will be no changes to the work queue
   */

  flags = spin_lock_irqsave_nopreempt(&wqueue->lock);

  if (wqueue->exit)
    {
      spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);
      return true;
    }

  /* If the wqueue timer is expired and non-active, it indicates that
   * there might be expired work in the pending queue.
   */

  if (!work_timer_isactive(wqueue))
    {
      /* Wake up the worker thread once there is expired work.
       * If some worker threads are busy, here the callback will
       * wake up another waiting work thread.
       *
       * Becareful of the special case that the pending work
       * has been canceled but the timer is expired.
       * In this case we should not wake up any worker thread.
       */

      list_for_every_entry_safe(&wqueue->pending, work, next,
                                struct work_s, node)
        {
          /* Check whether the work has expired. */

          if (!clock_compare(work->qtime, ticks))
            {
              work_timer_start(wqueue, work->qtime);
              break;
            }

          /* Expired work will be moved to tail of the expired queue. */

          list_delete(&work->node);
          list_add_tail(&wqueue->expired, &work->node);

          /* Note that the thread execution this function is also
           * a worker thread, which has already been woken up by the timer.
           * So only `count - 1` semaphore will be posted, after the unlock.
           */

          if (count++ > 0)
            {
              nwake++;
            }
        }
    }

  while (!list_is_empty(&wqueue->expired))
    {
      work = list_first_entry(&wqueue->expired, struct work_s, node);

      list_delete(&work->node);

      /* Extract the work description from the entry (in case the
       * work instance will be reused after it has been de-queued).
       */

      worker = work->worker;

      /* Extract the work argument (before re-enabling interrupts) */

      arg = work->arg;

      /* Return the work structure ownership to the work owner. */

      work->worker = NULL;

      /* Mark the thread busy */

      kworker->work = work;

      spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);

      /* Wake up the other workers and the waiters of the previous work
       * without the queue lock.  This worker keeps the queue alive.
       */

      work_post(&wqueue->sem, nwake);
      work_post(&kworker->wait, nwait);
      nwake = 0;

      /* Do the work.  Re-enable interrupts while the work is being
       * performed... we don't have any idea how long this will take!
       */

      CALL_WORKER(worker, arg);
      flags = spin_lock_irqsave_nopreempt(&wqueue->lock);

      /* Back to the callback that called work_queue_dispatch(), if any,
       * so work_cancel_sync() still finds it running.
       */

      kworker->work = running;

      /* Check if someone is waiting, if so, wake them up later */

      nwait = kworker->wait_count;
      kworker->wait_count = 0;

      if (wqueue->exit)
        {
          exit = true;
          break;
        }
    }

  spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);

  work_post(&wqueue->sem, nwake);
  work_post(&kworker->wait, nwait);
  return exit;
}

/****************************************************************************
 * Name: work_loop
 *
 * Description:
 *   Run the work of a queue on one of its workers until the queue is
 *   stopped, then release the worker slot.
 *
 ****************************************************************************/

static void work_loop(FAR struct kwork_wqueue_s *wqueue,
                      FAR struct kworker_s *kworker)
{
  irqstate_t flags;

  while (!work_dispatch(wqueue, kworker))
    {
      /* Wait for the semaphore to be posted by the wqueue timer. */

      nxsem_wait_uninterruptible(&wqueue->sem);
    }

  flags = spin_lock_irqsave_nopreempt(&wqueue->lock);
  kworker->pid = INVALID_PROCESS_ID;
  spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);

  /* Last access: work_queue_stop() returns once exsem is posted */

  nxsem_post(&wqueue->exsem);
}

/****************************************************************************
 * Name: work_thread
 *
 * Description:
 *   These are the worker threads that perform the actions placed on the
 *   high priority work queue.
 *
 *   These, along with the lower priority worker thread(s) are the kernel
 *   mode work queues (also built in the flat build).
 *
 *   All kernel mode worker threads are started by the OS during normal
 *   bring up.  This entry point is referenced by OS internally and should
 *   not be accessed by application logic.
 *
 * Input Parameters:
 *   argc, argv
 *
 * Returned Value:
 *   Does not return
 *
 ****************************************************************************/

static int work_thread(int argc, FAR char *argv[])
{
  FAR struct kwork_wqueue_s *wqueue;
  FAR struct kworker_s      *kworker;

  /* Get the handle from argv */

  wqueue  = (FAR struct kwork_wqueue_s *)
            ((uintptr_t)strtoul(argv[1], NULL, 16));
  kworker = (FAR struct kworker_s *)
            ((uintptr_t)strtoul(argv[2], NULL, 16));

  work_loop(wqueue, kworker);
  return OK;
}

/****************************************************************************
 * Name: work_thread_create
 *
 * Description:
 *   This function creates and activates a work thread task with kernel-
 *   mode privileges.
 *
 * Input Parameters:
 *   name       - Name of the new task
 *   priority   - Priority of the new task
 *   stack_addr - Stack buffer of the new task
 *   stack_size - size (in bytes) of the stack needed
 *   wqueue     - Work queue instance
 *
 * Returned Value:
 *   A negated errno value is returned on failure.
 *
 ****************************************************************************/

static int work_thread_create(FAR const char *name, int priority,
                              FAR void *stack_addr, int stack_size,
                              FAR struct kwork_wqueue_s *wqueue)
{
  FAR struct kworker_s *worker = wq_get_worker(wqueue);
  FAR char *argv[3];
  char arg0[32];
  char arg1[32];
  irqstate_t flags;
  int created = 0;
  int wndx;
  int pid;
  FAR void *stack = NULL;

  /* Don't permit any of the threads to run until we have fully initialized
   * all of them.
   */

  sched_lock();

  for (wndx = 0; wndx < wqueue->nthreads; wndx++)
    {
      snprintf(arg0, sizeof(arg0), "%p", wqueue);
      snprintf(arg1, sizeof(arg1), "%p", &worker[wndx]);
      argv[0] = arg0;
      argv[1] = arg1;
      argv[2] = NULL;

      /* In case of the stack_addr is NULL */

      if (stack_addr)
        {
          stack = (FAR void *)((uintptr_t)stack_addr + wndx * stack_size);
        }

      pid = kthread_create_with_stack(name, priority, stack,
                                      stack_size, work_thread, argv);

      if (pid <= 0)
        {
          if (pid == 0)
            {
              pid = -EIO;
            }

          serr("ERROR: work_thread_create %d failed: %d\n", wndx, pid);
          goto errout_with_threads;
        }

      worker[wndx].pid = pid;
      created++;
    }

  sched_unlock();
  return OK;

errout_with_threads:
  flags = spin_lock_irqsave_nopreempt(&wqueue->lock);
  wqueue->exit = true;
  spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);

  sched_unlock();

  for (wndx = 0; wndx < created; wndx++)
    {
      nxsem_post(&wqueue->sem);
    }

  for (wndx = 0; wndx < created; wndx++)
    {
      nxsem_wait_uninterruptible(&wqueue->exsem);
    }

  for (wndx = 0; wndx < created; wndx++)
    {
      worker[wndx].pid = INVALID_PROCESS_ID;
    }

  nxsem_reset(&wqueue->sem, 0);
  nxsem_reset(&wqueue->exsem, 0);

  return pid;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: work_queue_dispatch
 *
 * Description:
 *   Run the expired work of a queue on the calling thread. The caller
 *   must be one of the queue's workers, typically a callback that waits
 *   for something another work item of the same queue provides;
 *   otherwise nothing is done.
 *
 * Input Parameters:
 *   wqueue - Work queue instance.
 *
 ****************************************************************************/

void work_queue_dispatch(FAR struct kwork_wqueue_s *wqueue)
{
  FAR struct kworker_s *kworker = wq_get_worker(wqueue);
  pid_t pid = nxsched_gettid();
  uint8_t wndx;

  for (wndx = 0; wndx < wqueue->nthreads; wndx++)
    {
      if (pid == kworker[wndx].pid)
        {
          work_dispatch(wqueue, &kworker[wndx]);
          break;
        }
    }
}

/****************************************************************************
 * Name: work_timer_expired
 *
 * Description:
 *   The wqueue timer callback.  It runs without wqueue->lock.
 *
 * Input Parameters:
 *   arg/timer - The timer of the work queue.
 *
 ****************************************************************************/

#ifdef CONFIG_HRTIMER
uint64_t work_timer_expired(FAR const hrtimer_t *timer, uint64_t expired)
{
  FAR struct kwork_wqueue_s *wq =
    container_of(timer, struct kwork_wqueue_s, timer);

  UNUSED(expired);

  /* Wake up at least one worker thread to dispatch the expired work. */

  nxsem_post(&wq->sem);
  return 0;
}
#else
void work_timer_expired(wdparm_t arg)
{
  /* The work time expired callback will wake up at least one worker thread
   * to dispatch the expired work.
   */

  FAR struct kwork_wqueue_s *wq = (FAR struct kwork_wqueue_s *)arg;

  nxsem_post(&wq->sem);
}
#endif

/****************************************************************************
 * Name: work_queue_alloc
 *
 * Description:
 *   Allocate a custom work queue with nthreads worker slots and no worker.
 *
 ****************************************************************************/

static FAR struct kwork_wqueue_s *work_queue_alloc(int nthreads)
{
  FAR struct kwork_wqueue_s *wqueue;
  FAR struct kworker_s *worker;
  int wndx;

  if (nthreads < 1 ||
      nthreads > (SIZE_MAX - sizeof(*wqueue)) / sizeof(struct kworker_s))
    {
      return NULL;
    }

  /* Allocate a new work queue */

  wqueue = kmm_zalloc(sizeof(struct kwork_wqueue_s) +
                      nthreads * sizeof(struct kworker_s));
  if (wqueue == NULL)
    {
      return NULL;
    }

  /* Initialize the work queue structure */

  list_initialize(&wqueue->expired);
  list_initialize(&wqueue->pending);
  wqueue->timer.func = NULL;
  nxsem_init(&wqueue->sem, 0, 0);
  nxsem_init(&wqueue->exsem, 0, 0);
  wqueue->nthreads = nthreads;
  wqueue->dynamic = true;
  spin_lock_init(&wqueue->lock);

  worker = wq_get_worker(wqueue);
  for (wndx = 0; wndx < nthreads; wndx++)
    {
      worker[wndx].pid = INVALID_PROCESS_ID;
      nxsem_init(&worker[wndx].wait, 0, 0);
    }

  return wqueue;
}

/****************************************************************************
 * Name: work_queue_release
 *
 * Description:
 *   Release a custom work queue that no worker uses any more.
 *
 ****************************************************************************/

static void work_queue_release(FAR struct kwork_wqueue_s *wqueue)
{
  FAR struct kworker_s *worker = wq_get_worker(wqueue);
  int wndx;

  for (wndx = 0; wndx < wqueue->nthreads; wndx++)
    {
      nxsem_destroy(&worker[wndx].wait);
    }

  nxsem_destroy(&wqueue->sem);
  nxsem_destroy(&wqueue->exsem);
  kmm_free(wqueue);
}

/****************************************************************************
 * Name: work_queue_check
 *
 * Description:
 *   Check that a custom work queue may be stopped by the calling thread.
 *
 ****************************************************************************/

static int work_queue_check(FAR struct kwork_wqueue_s *wqueue)
{
  FAR struct kworker_s *worker;
  pid_t self;
  int wndx;

  if (wqueue == NULL || !wqueue->dynamic)
    {
      return -EINVAL;
    }

  worker = wq_get_worker(wqueue);
  self = nxsched_gettid();

  for (wndx = 0; wndx < wqueue->nthreads; wndx++)
    {
      if (worker[wndx].pid == self)
        {
          return -EDEADLK;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: work_queue_halt
 *
 * Description:
 *   Discard the queued work and wait until the workers have left the work
 *   loop.  Return -EALREADY if the queue was already stopped.
 *
 ****************************************************************************/

static int work_queue_halt(FAR struct kwork_wqueue_s *wqueue)
{
  FAR struct kworker_s *worker = wq_get_worker(wqueue);
  FAR struct work_s *work;
  FAR struct work_s *next;
  irqstate_t flags;
  int nworkers = 0;
  int wndx;

  /* Mark the work queue as exiting and return all queued work structures
   * to their owners.
   */

  flags = spin_lock_irqsave_nopreempt(&wqueue->lock);

  if (wqueue->exit)
    {
      spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);
      return -EALREADY;
    }

  wqueue->exit = true;

  list_for_every_entry_safe(&wqueue->expired, work, next,
                            struct work_s, node)
    {
      list_delete(&work->node);
      work->worker = NULL;
    }

  list_for_every_entry_safe(&wqueue->pending, work, next,
                            struct work_s, node)
    {
      list_delete(&work->node);
      work->worker = NULL;
    }

  /* Only the workers that are in the loop now will post exsem */

  for (wndx = 0; wndx < wqueue->nthreads; wndx++)
    {
      if (worker[wndx].pid != INVALID_PROCESS_ID)
        {
          nworkers++;
        }
    }

  spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);

  /* Stop delayed dispatch after new submissions have been disabled, and
   * wait for the timer callback and the posts of work_queue().
   */

  work_timer_cancel_sync(wqueue);

#ifdef CONFIG_SMP
  while (atomic_read(&wqueue->nposting) != 0)
    {
      nxsched_usleep(USEC_PER_TICK);
    }
#endif

  /* Queue a exit work for all threads */

  for (wndx = 0; wndx < wqueue->nthreads; wndx++)
    {
      nxsem_post(&wqueue->sem);
    }

  while (nworkers-- > 0)
    {
      nxsem_wait_uninterruptible(&wqueue->exsem);
    }

  return OK;
}

/****************************************************************************
 * Name: work_queue_create
 *
 * Description:
 *   Create a custom work queue and return its handle.  This function creates
 *   a pool containing nthreads workers.
 *
 * Input Parameters:
 *   name       - Name of the new task
 *   priority   - Priority of the new task
 *   stack_addr - Stack buffer of the new task
 *   stack_size - size (in bytes) of the stack needed
 *   nthreads   - Number of worker threads to create
 *
 * Returned Value:
 *   The work queue handle returned on success.  Otherwise, NULL
 *
 ****************************************************************************/

FAR struct kwork_wqueue_s *work_queue_create(FAR const char *name,
                                             int priority,
                                             FAR void *stack_addr,
                                             int stack_size, int nthreads)
{
  FAR struct kwork_wqueue_s *wqueue;
  int ret;

  if (name == NULL || stack_size <= 0)
    {
      return NULL;
    }

  wqueue = work_queue_alloc(nthreads);
  if (wqueue == NULL)
    {
      return NULL;
    }

  /* Create the work queue thread pool */

  ret = work_thread_create(name, priority, stack_addr, stack_size, wqueue);
  if (ret < 0)
    {
      work_queue_release(wqueue);
      return NULL;
    }

  return wqueue;
}

/****************************************************************************
 * Name: work_queue_init
 *
 * Description:
 *   Create a custom work queue without workers.  Up to nthreads threads
 *   that the caller creates then serve it with work_queue_run().
 *
 * Input Parameters:
 *   nthreads - Number of threads that may serve the queue
 *
 * Returned Value:
 *   The work queue handle returned on success.  Otherwise, NULL
 *
 ****************************************************************************/

FAR struct kwork_wqueue_s *work_queue_init(int nthreads)
{
  return work_queue_alloc(nthreads);
}

/****************************************************************************
 * Name: work_queue_run
 *
 * Description:
 *   Serve a queue created by work_queue_init() on the calling thread until
 *   the queue is stopped.
 *
 * Input Parameters:
 *   wqueue - The work queue handle
 *
 * Returned Value:
 *   Zero after the queue was stopped, a negated errno value on failure.
 *
 ****************************************************************************/

int work_queue_run(FAR struct kwork_wqueue_s *wqueue)
{
  FAR struct kworker_s *worker;
  irqstate_t flags;
  int wndx;

  if (wqueue == NULL)
    {
      return -EINVAL;
    }

  worker = wq_get_worker(wqueue);

  flags = spin_lock_irqsave_nopreempt(&wqueue->lock);

  if (wqueue->exit)
    {
      spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);
      return -ESHUTDOWN;
    }

  /* Take a free worker slot.  All the slots of a queue of
   * work_queue_create() are taken.
   */

  for (wndx = 0; wndx < wqueue->nthreads; wndx++)
    {
      if (worker[wndx].pid == INVALID_PROCESS_ID)
        {
          break;
        }
    }

  if (wndx == wqueue->nthreads)
    {
      spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);
      return -EBUSY;
    }

  worker[wndx].pid = nxsched_gettid();
  spin_unlock_irqrestore_nopreempt(&wqueue->lock, flags);

  work_loop(wqueue, &worker[wndx]);
  return OK;
}

/****************************************************************************
 * Name: work_queue_stop
 *
 * Description:
 *   Stop a custom work queue: discard the queued work and wait until the
 *   workers have left the work loop.  The queue memory stays valid until
 *   work_queue_free().
 *
 * Input Parameters:
 *  wqueue - The custom work queue handle
 *
 * Returned Value:
 *   Zero on success, a negated errno value on failure.
 *
 ****************************************************************************/

int work_queue_stop(FAR struct kwork_wqueue_s *wqueue)
{
  int ret;

  ret = work_queue_check(wqueue);
  if (ret < 0)
    {
      return ret;
    }

  return work_queue_halt(wqueue);
}

/****************************************************************************
 * Name: work_queue_free
 *
 * Description:
 *   Destroy a custom work queue.  The queue is stopped if it was not yet,
 *   and then freed.  The handle is invalid after this function returns.
 *
 * Input Parameters:
 *  wqueue - The custom work queue handle
 *
 * Returned Value:
 *   Zero on success, a negated errno value on failure.
 *
 ****************************************************************************/

int work_queue_free(FAR struct kwork_wqueue_s *wqueue)
{
  int ret;

  ret = work_queue_check(wqueue);
  if (ret < 0)
    {
      return ret;
    }

  work_queue_halt(wqueue);
  work_queue_release(wqueue);
  return OK;
}

/****************************************************************************
 * Name: work_queue_in_queue
 *
 * Description:
 *   Check if the execute context is in the work queue thread.
 *
 * Input Parameters:
 *  wqueue - The work queue handle
 *
 * Returned Value:
 *   true if the current thread is in the work queue, false otherwise.
 *
 * **************************************************************************/

bool work_queue_in_queue(FAR struct kwork_wqueue_s *wqueue)
{
  FAR struct kworker_s *worker = wq_get_worker(wqueue);
  pid_t pid = nxsched_gettid();
  int i;

  for (i = 0; i < wqueue->nthreads; i++)
    {
      if (pid == worker[i].pid)
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Name: work_queue_priority_wq
 *
 * Description: Get priority of the wqueue. We believe that all worker
 *   threads have the same priority.
 *
 * Input Parameters:
 *  wqueue - The work queue handle
 *
 * Returned Value:
 *   SCHED_PRIORITY_MIN ~ SCHED_PRIORITY_MAX  on success,
 *   a negated errno value on failure.
 *
 ****************************************************************************/

int work_queue_priority_wq(FAR struct kwork_wqueue_s *wqueue)
{
  FAR struct kworker_s *worker;
  FAR struct tcb_s *tcb;
  int pri;

  if (wqueue == NULL)
    {
      return -EINVAL;
    }

  /* Find for the TCB associated with matching PID */

  worker = wq_get_worker(wqueue);

  tcb = nxsched_get_tcb(worker[0].pid);

  if (!tcb)
    {
      return -ESRCH;
    }

  pri = tcb->sched_priority;
  nxsched_put_tcb(tcb);

  return pri;
}

int work_queue_priority(int qid)
{
  return work_queue_priority_wq(work_qid2wq(qid));
}

/****************************************************************************
 * Name: work_queue_setpriority_wq
 *
 * Description: Set priority of all worker threads in the work queue.
 *
 * Input Parameters:
 *  wqueue   - The work queue handle
 *  priority - New priority (SCHED_PRIORITY_MIN ~ SCHED_PRIORITY_MAX)
 *
 * Returned Value:
 *   Zero (OK) on success, a negated errno value on failure.
 *
 ****************************************************************************/

int work_queue_setpriority_wq(FAR struct kwork_wqueue_s *wqueue,
                              int priority)
{
  FAR struct kworker_s *worker;
  struct sched_param param;
  int ret = -EINVAL;
  uint8_t i;

  if (wqueue != NULL &&
      priority >= SCHED_PRIORITY_MIN &&
      priority <= SCHED_PRIORITY_MAX)
    {
      worker = wq_get_worker(wqueue);
      ret = OK;

      for (i = 0; i < wqueue->nthreads; i++)
        {
          /* Skip the slots that no work_queue_run() thread took */

          if (worker[i].pid == INVALID_PROCESS_ID)
            {
              continue;
            }

          param.sched_priority = priority;
          ret = nxsched_set_param(worker[i].pid, &param);
          if (ret < 0)
            {
              break;
            }
        }
    }

  return ret;
}

int work_queue_setpriority(int qid, int priority)
{
  return work_queue_setpriority_wq(work_qid2wq(qid), priority);
}

/****************************************************************************
 * Name: work_initialize
 *
 * Description:
 *   Set up the kernel work queues before any work can be queued.  The
 *   queues live in .bss; only the self-referencing list heads and the
 *   thread count differ from the zero state.
 *
 ****************************************************************************/

void work_initialize(void)
{
#if defined(CONFIG_SCHED_HPWORK) || defined(CONFIG_SCHED_LPWORK)
  int wndx;
#endif

#ifdef CONFIG_SCHED_HPWORK
  list_initialize(&g_hpwork.wq.expired);
  list_initialize(&g_hpwork.wq.pending);
  g_hpwork.wq.nthreads = CONFIG_SCHED_HPNTHREADS;
  for (wndx = 0; wndx < CONFIG_SCHED_HPNTHREADS; wndx++)
    {
      nxsem_init(&g_hpwork.worker[wndx].wait, 0, 0);
    }
#endif

#ifdef CONFIG_SCHED_LPWORK
  list_initialize(&g_lpwork.wq.expired);
  list_initialize(&g_lpwork.wq.pending);
  g_lpwork.wq.nthreads = CONFIG_SCHED_LPNTHREADS;
  for (wndx = 0; wndx < CONFIG_SCHED_LPNTHREADS; wndx++)
    {
      nxsem_init(&g_lpwork.worker[wndx].wait, 0, 0);
    }
#endif
}

/****************************************************************************
 * Name: work_start_highpri
 *
 * Description:
 *   Start the high-priority, kernel-mode work queue.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Return zero (OK) on success.  A negated errno value is returned on
 *   errno value is returned on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_HPWORK
int work_start_highpri(void)
{
  FAR struct kwork_wqueue_s *wq = &g_hpwork.wq;

  /* Start the high-priority, kernel mode worker thread(s) */

  sinfo("Starting high-priority kernel worker thread(s)\n");

#ifdef SCHED_HPWORKSTACKSECTION
  typedef uint8_t hp_work_stack_t[CONFIG_SCHED_HPNTHREADS]
                                 [CONFIG_SCHED_HPWORKSTACKSIZE];
  static locate_data(CONFIG_SCHED_HPWORKSTACKSECTION)
  DEFINE_PER_CPU_BSS_BMP(hp_work_stack_t, hp_work_stack);
#  define hp_work_stack this_cpu_var_bmp(hp_work_stack)

  return work_thread_create(HPWORKNAME,
                            CONFIG_SCHED_HPWORKPRIORITY,
                            hp_work_stack,
                            CONFIG_SCHED_HPWORKSTACKSIZE, wq);
#else
  return work_thread_create(HPWORKNAME, CONFIG_SCHED_HPWORKPRIORITY, NULL,
                            CONFIG_SCHED_HPWORKSTACKSIZE, wq);
#endif
}
#endif /* CONFIG_SCHED_HPWORK */

/****************************************************************************
 * Name: work_start_lowpri
 *
 * Description:
 *   Start the low-priority, kernel-mode worker thread(s)
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Return zero (OK) on success.  A negated errno value is returned on
 *   errno value is returned on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_LPWORK
int work_start_lowpri(void)
{
  FAR struct kwork_wqueue_s *wq = &g_lpwork.wq;

  /* Start the low-priority, kernel mode worker thread(s) */

  sinfo("Starting low-priority kernel worker thread(s)\n");

#ifdef SCHED_LPWORKSTACKSECTION
  typedef uint8_t lp_work_stack_t[CONFIG_SCHED_LPNTHREADS]
                                 [CONFIG_SCHED_LPWORKSTACKSIZE];
  static locate_data(CONFIG_SCHED_LPWORKSTACKSECTION)
  DEFINE_PER_CPU_BSS_BMP(lp_work_stack_t, lp_work_stack);
#  define lp_work_stack this_cpu_var_bmp(lp_work_stack)

  return work_thread_create(LPWORKNAME,
                            CONFIG_SCHED_LPWORKPRIORITY,
                            lp_work_stack,
                            CONFIG_SCHED_LPWORKSTACKSIZE, wq);
#else
  return work_thread_create(LPWORKNAME, CONFIG_SCHED_LPWORKPRIORITY, NULL,
                            CONFIG_SCHED_LPWORKSTACKSIZE, wq);
#endif
}
#endif /* CONFIG_SCHED_LPWORK */

#endif /* CONFIG_SCHED_WORKQUEUE */
