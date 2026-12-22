/****************************************************************************
 * sched/sched/sched_wait4.c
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

#include <sys/resource.h>
#include <sys/wait.h>
#include <string.h>
#include <errno.h>

#include <nuttx/cancelpt.h>
#include <nuttx/sched.h>

#include "sched/sched.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wait4
 *
 * Description:
 *   waitpid() that also gives the resource use of the child in rusage (if
 *   not NULL): for a child that exited, the use of the child and of its
 *   waited-for children (see getrusage()).  For a child that stopped or
 *   continued, the use of the child so far.  wait3() is wait4() for any
 *   child.  Without CONFIG_SCHED_CHILD_STATUS, the resource use is zero.
 *
 * Input Parameters:
 *   pid      - See waitpid()
 *   stat_loc - The location to return the exit status
 *   options  - See waitpid()
 *   rusage   - The location for the resource use, or NULL
 *
 * Returned Value:
 *   See waitpid().
 *
 ****************************************************************************/

pid_t wait4(pid_t pid, FAR int *stat_loc, int options,
            FAR struct rusage *rusage)
{
  struct sched_usage_s usage;
  pid_t ret;

  /* wait4() is a cancellation point */

  enter_cancellation_point();

#ifdef CONFIG_SCHED_HAVE_PARENT
  ret = nxsched_waitpid_usage(pid, stat_loc, options, &usage);
#else
  /* Without the parent, the resource use of the child is not known */

  memset(&usage, 0, sizeof(usage));
  ret = nxsched_waitpid(pid, stat_loc, options);
#endif

  if (ret < 0)
    {
      set_errno(-ret);
      ret = ERROR;
    }
  else if (ret > 0 && rusage != NULL)
    {
      /* With WNOHANG and no event, rusage stays as it is */

      nxsched_rusage(&usage, rusage);
    }

  leave_cancellation_point();
  return ret;
}
