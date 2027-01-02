/****************************************************************************
 * sched/signal/sig_tgkill.c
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

#include <signal.h>
#include <errno.h>
#include <unistd.h>

#include <nuttx/sched.h>
#include <string.h>

#include <nuttx/signal.h>

#include "sched/sched.h"
#include "signal/signal.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsig_tgkill
 *
 * Description:
 *   The tgkill() system call can be used to send any signal to a thread.
 *   See kill() for further information as this is just a simple wrapper
 *   around the kill() function.
 *
 * Input Parameters:
 *   gid   - The id of the task to receive the signal.
 *   tid   - The id of the thread to receive the signal. Only positive,
 *           non-zero values of 'tid' are supported.
 *   signo - The signal number to send.  If 'signo' is zero, no signal is
 *           sent, but all error checking is performed.
 *
 * Returned Value:
 *    On success the signal was send and zero is returned. On error -1 is
 *    returned, and errno is set one of the following error numbers:
 *
 *    EINVAL An invalid signal was specified.
 *    EPERM  The thread does not have permission to send the
 *           signal to the target thread.
 *    ESRCH  No thread could be found corresponding to that
 *           specified by the given thread ID
 *    ENOSYS Do not support sending signals to process groups.
 *
 ****************************************************************************/

int nxsig_tgkill(pid_t pid, pid_t tid, int signo)
{
#if !defined(CONFIG_DISABLE_ALL_SIGNALS) && defined(CONFIG_SCHED_HAVE_PARENT)
  FAR struct tcb_s *rtcb = this_task();
#endif
  FAR struct tcb_s *stcb;
#ifndef CONFIG_DISABLE_ALL_SIGNALS
  siginfo_t info;
#endif
  int ret;

  /* tgkill() is thread-directed: the signal goes to the thread tid,
   * never to an arbitrary member of its task group.  Unless pid is
   * the -1 sentinel used by tkill(), the thread must also belong to
   * the task group pid, otherwise there is no such thread.
   */

  stcb = nxsched_get_tcb(tid);
  if (stcb == NULL ||
      (pid != (pid_t)-1 &&
       (stcb->group == NULL || stcb->group->tg_pid != pid)))
    {
      ret = -ESRCH;
      goto errout;
    }

  if (signo == 0)
    {
      ret = OK;
      goto errout;
    }

#ifdef CONFIG_DISABLE_ALL_SIGNALS
  ret = -ENOSYS;
#else
  /* Make sure that the signal is valid */

  if (!GOOD_SIGNO(signo))
    {
      ret = -EINVAL;
      goto errout;
    }

  /* Create the siginfo structure */

  /* Zero the whole siginfo first: sigaction-queued signals carry a
   * si_user field that only the sigaction queue path assigns, so a
   * stack-garbage si_user here would be memcpy'd into the pending
   * entry and handed back to a sigtimedwait() consumer.
   */

  memset(&info, 0, sizeof(siginfo_t));
  info.si_signo           = signo;
  info.si_code            = SI_USER;
  info.si_errno           = OK;
  info.si_value.sival_ptr = NULL;
#ifdef CONFIG_SCHED_HAVE_PARENT
  info.si_pid             = rtcb->pid;
  info.si_uid             = getuid();
  info.si_status          = OK;
#endif

  ret = nxsig_tcbdispatch(stcb, &info, false, NULL, false);
#endif

errout:
  nxsched_put_tcb(stcb);
  return ret;
}

/****************************************************************************
 * Name: tgkill
 *
 * Description:
 *   The tgkill() system call can be used to send any signal to a thread.
 *   See kill() for further information as this is just a simple wrapper
 *   around the kill() function.
 *
 * Input Parameters:
 *   gid   - The id of the task to receive the signal.
 *   tid   - The id of the thread to receive the signal. Only positive,
 *           non-zero values of 'tid' are supported.
 *   signo - The signal number to send.  If 'signo' is zero, no signal is
 *           sent, but all error checking is performed.
 *
 * Returned Value:
 *    On success the signal was send and zero is returned. On error -1 is
 *    returned, and errno is set one of the following error numbers:
 *
 *    EINVAL An invalid signal was specified.
 *    EPERM  The thread does not have permission to send the
 *           signal to the target thread.
 *    ESRCH  No thread could be found corresponding to that
 *           specified by the given thread ID
 *    ENOSYS Do not support sending signals to process groups.
 *
 ****************************************************************************/

int tgkill(pid_t pid, pid_t tid, int signo)
{
  int ret;

  if (signo != 0 && !nxsched_may_control(tid))
    {
      set_errno(EPERM);
      return ERROR;
    }

  ret = nxsig_tgkill(pid, tid, signo);
  if (ret < 0)
    {
      set_errno(-ret);
      ret = ERROR;
    }

  return ret;
}
