/****************************************************************************
 * libs/libc/misc/lib_lockstat.c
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

#include <syslog.h>

#include <nuttx/lock_stat.h>
#include <nuttx/sched.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lock_stat_check_deadlock
 *
 * Description:
 *   Report deadlock chains by reusing the scheduler's shared detector
 *   nxsched_collect_deadlock(), which walks the wait-for graph across
 *   both mutexes and spinlocks.
 *
 ****************************************************************************/

void lock_stat_check_deadlock(void)
{
  pid_t deadlock[CONFIG_ARCH_DEADLOCKDUMP_MAX];
  size_t count;
  size_t i;

  count = nxsched_collect_deadlock(deadlock, CONFIG_ARCH_DEADLOCKDUMP_MAX);

  syslog(LOG_INFO, "\ndeadlock check:\n");

  if (count == 0)
    {
      syslog(LOG_INFO, "  (no deadlock detected)\n");
      return;
    }

  syslog(LOG_INFO, "  *** DEADLOCK DETECTED (%zu threads):\n", count);

  for (i = 0; i < count; i++)
    {
      FAR struct tcb_s *tcb = nxsched_get_tcb(deadlock[i]);
      FAR const char *tname = tcb != NULL ? get_task_name(tcb) : "?";

      syslog(LOG_INFO, "    thread %d (%s) is in the deadlock chain\n",
             deadlock[i], tname);
      nxsched_put_tcb(tcb);
    }
}
