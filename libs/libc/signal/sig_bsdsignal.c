/****************************************************************************
 * libs/libc/signal/sig_bsdsignal.c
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
#include <assert.h>
#include <errno.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: bsd_signal
 *
 * Description:
 *   The bsd_signal() function provides a partially compatible interface for
 *   programs written to historical BSD signal() semantics: the signal
 *   handler remains installed, the signal is added to the signal mask while
 *   the handler executes, and SA_RESTART is set so restartable system calls
 *   are automatically restarted.
 *
 * Input Parameters:
 *   signo - Identifies the signal to operate on
 *   func  - The new disposition of the signal (SIG_DFL, SIG_IGN, or handler)
 *
 * Returned Value:
 *   Upon successful completion, bsd_signal() returns the previous
 *   disposition of the signal.  Otherwise, SIG_ERR is returned and errno is
 *   set to indicate the error.
 *
 ****************************************************************************/

_sa_handler_t bsd_signal(int signo, _sa_handler_t func)
{
  struct sigaction act;
  struct sigaction oact;
  int ret = -EINVAL;

  if (!GOOD_SIGNO(signo) || UNCAUGHT_SIGNO(signo))
    {
      goto err;
    }

  DEBUGASSERT(func != SIG_ERR && func != SIG_HOLD);

  act.sa_handler = func;
  act.sa_flags   = SA_RESTART;
  sigemptyset(&act.sa_mask);

  if (func != SIG_DFL && func != SIG_IGN)
    {
      ret = sigaddset(&act.sa_mask, signo);
      if (ret < 0)
        {
          goto err;
        }
    }

  ret = sigaction(signo, &act, &oact);
  if (ret == OK)
    {
      return oact.sa_handler;
    }

err:
  set_errno(-ret);
  return (_sa_handler_t)SIG_ERR;
}
