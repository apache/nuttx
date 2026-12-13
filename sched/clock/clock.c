/****************************************************************************
 * sched/clock/clock.c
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

#include <time.h>

#include <nuttx/clock.h>
#include <nuttx/irq.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  clock
 *
 * Description:
 *   The clock() function returns the implementation's best approximation to
 *   the processor time used by the process since the beginning of a
 *   implementation-defined era related only to the process invocation.
 *
 *   To determine the time in seconds, the value returned by clock() should
 *   be divided by the value of the macro CLOCKS_PER_SEC as defined in
 *   <time.h>.
 *
 *   The processor time is that of CLOCK_PROCESS_CPUTIME_ID: the run time
 *   of all the threads of the process.  NuttX keeps it only with
 *   CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0.  Without it, the elapsed
 *   time since power up is returned instead.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   The processor time in microseconds (CLOCKS_PER_SEC units).
 *
 ****************************************************************************/

clock_t clock(void)
{
  struct timespec ts;

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  if (nxclock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts) < 0)
    {
      return (clock_t)-1;
    }
#else
  clock_systime_timespec(&ts);
#endif

  return (clock_t)ts.tv_sec * CLOCKS_PER_SEC + ts.tv_nsec / NSEC_PER_USEC;
}
