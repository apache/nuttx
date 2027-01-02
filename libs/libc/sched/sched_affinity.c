/****************************************************************************
 * libs/libc/sched/sched_affinity.c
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
#include <errno.h>
#include <pthread.h>
#include <sched.h>

/* This file is built only when CONFIG_SMP is not set (see Make.defs and
 * CMakeLists.txt).  With CONFIG_SMP, the same interfaces are provided by
 * the OS in sched/sched/ and sched/pthread/.
 *
 * The pthread_*affinity_np() functions must not modify errno, so the work
 * is done by the static helpers below, which return a negated errno value
 * (or OK).  The sched_*affinity() functions set errno from that value.
 * A thread ID is a task ID in NuttX.  A thread ID of zero, which the SMP
 * implementation of pthread_*affinity_np() refuses (it asserts that the
 * thread is greater than zero), is accepted here and selects the calling
 * thread, as a pid of zero does for sched_*affinity().
 */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: affinity_check_task
 *
 * Description:
 *   Check that the task whose ID is pid exists (pid zero is the calling
 *   task) with sched_getparam(), which does the same lookup as the SMP
 *   implementation.  That lookup is internal to the OS and not reachable
 *   from a protected or kernel build of libc.  sched_getparam() sets errno
 *   on failure, so errno is restored.
 *
 * Returned Value:
 *   OK, or -ESRCH when the task could not be found.
 *
 ****************************************************************************/

static int affinity_check_task(pid_t pid)
{
  struct sched_param param;
  int saved;
  int ret = OK;

  saved = get_errno();
  if (sched_getparam(pid, &param) < 0)
    {
      ret = -get_errno();
      set_errno(saved);
    }

  return ret;
}

/****************************************************************************
 * Name: affinity_get
 *
 * Description:
 *   Common part of sched_getaffinity() and pthread_getaffinity_np().
 *   Does not modify errno.
 *
 * Returned Value:
 *   OK, or a negated errno value: -EINVAL when mask is NULL or cpusetsize
 *   is not sizeof(cpu_set_t), -ESRCH when the task could not be found.
 *
 ****************************************************************************/

static int affinity_get(pid_t pid, size_t cpusetsize, FAR cpu_set_t *mask)
{
  int ret;

  if (mask == NULL || cpusetsize != sizeof(cpu_set_t))
    {
      return -EINVAL;
    }

  ret = affinity_check_task(pid);
  if (ret < 0)
    {
      return ret;
    }

  CPU_ZERO(mask);
  CPU_SET(0, mask);
  return OK;
}

/****************************************************************************
 * Name: affinity_set
 *
 * Description:
 *   Common part of sched_setaffinity() and pthread_setaffinity_np().
 *   Does not modify errno.
 *
 * Returned Value:
 *   OK, or a negated errno value: -EINVAL when mask is NULL, cpusetsize is
 *   not sizeof(cpu_set_t) or mask lacks CPU 0, -ESRCH when the task could
 *   not be found.
 *
 ****************************************************************************/

static int affinity_set(pid_t pid, size_t cpusetsize,
                        FAR const cpu_set_t *mask)
{
  if (mask == NULL || cpusetsize != sizeof(cpu_set_t) || !CPU_ISSET(0, mask))
    {
      return -EINVAL;
    }

  return affinity_check_task(pid);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sched_getaffinity
 *
 * Description:
 *   A single-CPU build has exactly one CPU, CPU 0, so every task's
 *   affinity mask contains only that CPU.
 *
 *   The existence of the task is checked as described at
 *   affinity_check_task().
 *
 * Input Parameters:
 *   pid        - The ID of the task whose affinity set will be retrieved.
 *                Zero selects the calling task.
 *   cpusetsize - Size of mask.  MUST be sizeof(cpu_set_t).
 *   mask       - The location to return the affinity set.
 *
 * Returned Value:
 *   0 on success.  Otherwise ERROR (-1) with errno set to EINVAL when mask
 *   is NULL or cpusetsize is not sizeof(cpu_set_t), or to ESRCH when the
 *   task whose ID is pid could not be found.
 *
 ****************************************************************************/

int sched_getaffinity(pid_t pid, size_t cpusetsize, FAR cpu_set_t *mask)
{
  int ret = affinity_get(pid, cpusetsize, mask);

  if (ret < 0)
    {
      set_errno(-ret);
      ret = ERROR;
    }

  return ret;
}

/****************************************************************************
 * Name: sched_setaffinity
 *
 * Description:
 *   A single-CPU build can only run a task on CPU 0, so a mask is
 *   accepted when it contains CPU 0 (other bits are ignored) and rejected
 *   otherwise.  (The SMP implementation rejects only an empty mask.)
 *
 *   Nothing is changed, so there is no permission to check and EPERM is
 *   never returned.  The SMP implementation returns EPERM when the caller
 *   may not control the target task, but that test is internal to the OS
 *   and has no effect here, because the only mask that can be set is the
 *   one every task already has.
 *
 *   As in sched_getaffinity(), the existence of the task is checked as
 *   described at affinity_check_task().
 *
 * Input Parameters:
 *   pid        - The ID of the task whose affinity set will be changed.
 *                Zero selects the calling task.
 *   cpusetsize - Size of mask.  MUST be sizeof(cpu_set_t).
 *   mask       - The new affinity set.
 *
 * Returned Value:
 *   0 on success.  Otherwise ERROR (-1) with errno set to EINVAL when mask
 *   is NULL, cpusetsize is not sizeof(cpu_set_t) or mask lacks CPU 0, or
 *   to ESRCH when the task whose ID is pid could not be found.
 *
 ****************************************************************************/

int sched_setaffinity(pid_t pid, size_t cpusetsize,
                      FAR const cpu_set_t *mask)
{
  int ret = affinity_set(pid, cpusetsize, mask);

  if (ret < 0)
    {
      set_errno(-ret);
      ret = ERROR;
    }

  return ret;
}

#ifndef CONFIG_DISABLE_PTHREAD

/****************************************************************************
 * Name: pthread_getaffinity_np
 *
 * Description:
 *   Same as sched_getaffinity() for a thread, but the errno value is
 *   returned instead of being set: errno is not modified.  A thread of
 *   zero selects the calling thread.
 *
 ****************************************************************************/

int pthread_getaffinity_np(pthread_t thread, size_t cpusetsize,
                           FAR cpu_set_t *cpuset)
{
  return -affinity_get((pid_t)thread, cpusetsize, cpuset);
}

/****************************************************************************
 * Name: pthread_setaffinity_np
 *
 * Description:
 *   Same as sched_setaffinity() for a thread, but the errno value is
 *   returned instead of being set: errno is not modified.  A thread of
 *   zero selects the calling thread.  Like sched_setaffinity(), it never
 *   returns EPERM.
 *
 ****************************************************************************/

int pthread_setaffinity_np(pthread_t thread, size_t cpusetsize,
                           FAR const cpu_set_t *cpuset)
{
  return -affinity_set((pid_t)thread, cpusetsize, cpuset);
}

#endif /* !CONFIG_DISABLE_PTHREAD */
