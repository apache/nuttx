/****************************************************************************
 * libs/libc/sched/task_cancelpt.c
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
 * Cancellation Points.
 *
 * Cancellation points shall occur when a thread is executing the following
 * functions:
 *
 * accept()          mq_timedsend()           putpmsg()       sigtimedwait()
 * aio_suspend()     msgrcv()                 pwrite()        sigwait()
 * clock_nanosleep() msgsnd()                 read()          sigwaitinfo()
 * close()           msync()                  readv()         sleep()
 * connect()         nanosleep()              recv()          system()
 * creat()           open()                   recvfrom()      tcdrain()
 * fcntl()           pause()                  recvmsg()       usleep()
 * fdatasync()       poll()                   select()        wait()
 * fsync()           pread()                  sem_timedwait() waitid()
 * getmsg()          pselect()                sem_wait()      waitpid()
 * getpmsg()         pthread_cond_timedwait() send()          write()
 * lockf()           pthread_cond_wait()      sendmsg()       writev()
 * mq_receive()      pthread_join()           sendto()
 * mq_send()         pthread_testcancel()     sigpause()
 * mq_timedreceive() putmsg()                 sigsuspend()
 *
 * Each of the above function must call enter_cancellation_point() on entry
 * in order to establish the cancellation point and
 * leave_cancellation_point() on exit.  These functions are described below.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sched.h>
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdlib.h>

#include <nuttx/cancelpt.h>
#include <nuttx/pthread.h>
#include <nuttx/tls.h>

#ifdef CONFIG_CANCELLATION_POINTS

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: terminate_by_signal
 *
 * Description:
 *   End the thread as the default action of a signal does, by _exit():
 *   without the cleanup handlers of the thread.  A pthread ends with
 *   nx_pthread_exit() so that the join of the thread still completes;
 *   a task ends with _exit() itself, which ends the task group.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   This function does not return.
 *
 ****************************************************************************/

#ifdef CONFIG_BUILD_FLAT
static noreturn_function void terminate_by_signal(void)
{
#ifndef CONFIG_DISABLE_PTHREAD
  /* Flat only, as the whole deferred termination is: in a flat build
   * this code exists in the single binary.  A pthread ends with
   * nx_pthread_exit(), so that the join of the thread still
   * completes; a task ends with _exit(), which ends the task group.
   */

  nx_pthread_exit(NULL);
#endif

  _exit(EXIT_FAILURE);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: enter_cancellation_point
 *
 * Description:
 *   Called at the beginning of the cancellation point to establish the
 *   cancellation point.  This function does the following:
 *
 *   1. If deferred cancellation does not apply to this thread, nothing is
 *      done, otherwise, it
 *   2. Sets state information in the caller's TCB and increments a nesting
 *      count.
 *   3. If this is the outermost nesting level, it checks if there is a
 *      pending cancellation and, if so, calls either exit() or
 *      pthread_exit(), depending upon the type of the thread.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   true is returned if a cancellation is pending but cannot be performed
 *   now due to the nesting level.
 *
 ****************************************************************************/

bool enter_cancellation_point(void)
{
  FAR struct tls_info_s *tls = tls_get_info();
  bool ret = false;

  /* If cancellation is disabled on this thread or if this thread is using
   * asynchronous cancellation, then do nothing.
   *
   * Special case: if the cpcount count is greater than zero, then we are
   * nested and the above condition was certainly true at the outermost
   * nesting level.
   */

  if (((tls->tl_cpstate & CANCEL_FLAG_NONCANCELABLE) == 0u &&
       (tls->tl_cpstate & CANCEL_FLAG_CANCEL_ASYNC) == 0u) ||
      tls->tl_cpcount > 0)
    {
#ifdef CONFIG_BUILD_FLAT
      /* A default signal action deferred the termination of a task to
       * the exit of a cancellation point.  The signal may have arrived
       * while the task was not blocked in the wait of a cancellation
       * point, with the task back at the wait soon: end it here, at
       * the entry, as the exit of the previous wait did.  Flat only:
       * the deferral is a flat-build mechanism (see
       * nxsig_abnormal_termination()).
       */

      if ((tls->tl_cpstate & CANCEL_FLAG_TERM_PENDING) != 0u &&
          tls->tl_cpcount == 0)
        {
          /* Only at the outermost level: at a nested one, the
           * termination waits for the exit of the outer cancellation
           * point, as a pending cancellation does.  The flag goes
           * before the end: the exit machinery must be able to block
           * again, the thread may have to wait for the reference that
           * the sender of the signal still holds on its TCB to go
           * away.
           */

          tls->tl_cpstate &= ~CANCEL_FLAG_TERM_PENDING;
          terminate_by_signal();
        }
#endif

      /* Check if there is a pending cancellation */

      if ((tls->tl_cpstate & CANCEL_FLAG_CANCEL_PENDING) != 0u)
        {
          /* Yes... return true (if we don't exit here) */

          ret = true;

          /* If there is a pending cancellation and we are at the outermost
           * nesting level of cancellation function calls, then exit
           * according to the type of the thread.
           */

          if (tls->tl_cpcount == 0)
            {
#ifndef CONFIG_DISABLE_PTHREAD
              pthread_exit(PTHREAD_CANCELED);
#else
              exit(EXIT_FAILURE);
#endif
            }
        }

      /* Otherwise, indicate that we are at a cancellation point by
       * incrementing the nesting level of the cancellation point
       * functions.
       */

      DEBUGASSERT(tls->tl_cpcount < INT16_MAX);
      tls->tl_cpcount++;
    }

  return ret;
}

/****************************************************************************
 * Name: leave_cancellation_point
 *
 * Description:
 *   Called at the end of the cancellation point.  This function does the
 *   following:
 *
 *   1. If deferred cancellation does not apply to this thread, nothing is
 *      done, otherwise, it
 *   2. Clears state information in the caller's TCB and decrements a
 *      nesting count.
 *   3. If this is the outermost nesting level, it checks if there is a
 *      pending cancellation and, if so, calls either exit() or
 *      pthread_exit(), depending upon the type of the thread.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void leave_cancellation_point(void)
{
  FAR struct tls_info_s *tls = tls_get_info();

  /* If cancellation is disabled on this thread or if this thread is using
   * asynchronous cancellation, then do nothing.  Here we check only the
   * nesting level: if the cpcount count is greater than zero, then the
   * required condition was certainly true at the outermost nesting level.
   */

  if (tls->tl_cpcount > 0)
    {
      /* Decrement the nesting level.  If if would decrement to zero, then
       * we are at the outermost nesting level and may need to do more.
       */

      if (tls->tl_cpcount == 1)
        {
          /* We are no longer at the cancellation point */

          tls->tl_cpcount = 0;

#ifdef CONFIG_BUILD_FLAT
          /* A default signal action deferred the termination of a thread
           * to the exit of the interrupted cancellation point: the
           * teardown of the wait has released its resources by now.  Exit
           * without the cleanup handlers of the thread: termination by a
           * signal runs none, as _exit() does.  Flat only: the
           * deferral is a flat-build mechanism.
           */

          if ((tls->tl_cpstate & CANCEL_FLAG_TERM_PENDING) != 0u)
            {
              /* The flag goes before the end: the exit machinery must
               * be able to block again, the thread may have to wait
               * for the reference that the sender of the signal still
               * holds on its TCB to go away.
               */

              tls->tl_cpstate &= ~CANCEL_FLAG_TERM_PENDING;
              terminate_by_signal();
            }
#endif

          /* If there is a pending cancellation then just exit according to
           * the type of the thread.
           */

          if ((tls->tl_cpstate & CANCEL_FLAG_CANCEL_PENDING) != 0u)
            {
#ifndef CONFIG_DISABLE_PTHREAD
              pthread_exit(PTHREAD_CANCELED);
#else
              exit(EXIT_FAILURE);
#endif
            }
        }
      else
        {
          /* We are not at the outermost nesting level.  Just decrement the
           * nesting level count.
           */

          tls->tl_cpcount--;
        }
    }
}

/****************************************************************************
 * Name: check_cancellation_point
 *
 * Description:
 *   Returns true if:
 *
 *   1. Deferred cancellation does applies to this thread,
 *   2. We are within a cancellation point (i.e., the nesting level in the
 *      TCB is greater than zero).
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   true is returned if a cancellation is pending but cannot be performed
 *   now due to the nesting level.
 *
 ****************************************************************************/

bool check_cancellation_point(void)
{
  FAR struct tls_info_s *tls = tls_get_info();
  bool ret = false;

  /* If cancellation is disabled on this thread or if this thread is using
   * asynchronous cancellation, then return false.
   *
   * If the cpcount count is greater than zero, then we within a
   * cancellation and will true if there is a pending cancellation.
   */

  if (((tls->tl_cpstate & CANCEL_FLAG_NONCANCELABLE) == 0u &&
       (tls->tl_cpstate & CANCEL_FLAG_CANCEL_ASYNC) == 0u) ||
      tls->tl_cpcount > 0)
    {
      /* Check if there is a pending cancellation.  If so, return true.
       * A termination deferred by a default signal action counts as
       * one: no wait the thread enters must block again, it ends at
       * the exit of the cancellation point.  Flat only: the deferral
       * is a flat-build mechanism.
       */

#ifdef CONFIG_BUILD_FLAT
      ret = ((tls->tl_cpstate &
              (CANCEL_FLAG_CANCEL_PENDING | CANCEL_FLAG_TERM_PENDING))
             != 0u);
#else
      ret = ((tls->tl_cpstate & CANCEL_FLAG_CANCEL_PENDING) != 0u);
#endif
    }

  return ret;
}

#endif /* CONFIG_CANCELLATION_POINTS */
