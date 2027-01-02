/****************************************************************************
 * sched/timer/timer.h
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

#ifndef __SCHED_TIMER_TIMER_H
#define __SCHED_TIMER_TIMER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>

#include <nuttx/compiler.h>
#include <nuttx/irq.h>
#include <nuttx/sched.h>
#include <nuttx/signal.h>
#include <nuttx/wdog.h>
#include <nuttx/spinlock.h>

#ifndef CONFIG_DISABLE_POSIX_TIMERS

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PT_FLAGS_PREALLOCATED 0x01u /* Timer comes from a pool of preallocated timers */
#define PT_FLAGS_POLL         0x02u /* The watchdog polls (timer_restart()) */

/* Timers on the CPU-time clocks need the run time of the threads */

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
#  define timer_is_cputime(t) \
     (((t)->pt_clock & CLOCK_MASK) == CLOCK_PROCESS_CPUTIME_ID || \
      ((t)->pt_clock & CLOCK_MASK) == CLOCK_THREAD_CPUTIME_ID)
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* This structure represents one POSIX timer */

struct posix_timer_s
{
  FAR struct posix_timer_s *flink;

  clockid_t        pt_clock;       /* Specifies the clock to use as the timing base. */
  uint8_t          pt_flags;       /* See PT_FLAGS_* definitions */
  uint8_t          pt_crefs;       /* Reference count */
  pid_t            pt_owner;       /* Creator of timer */
  int              pt_overrun;     /* Overruns since the last signal */
  int              pt_lastovr;     /* Overruns of the last signal taken */
  clock_t          pt_delay;       /* If non-zero, used to reset repetitive timers */
  clock_t          pt_expected;    /* Expected absolute time */
#ifdef CLOCK_ADJTIME_SOFT
  int64_t          pt_wtime;       /* Expected time on pt_wclock (ns) */
  uint8_t          pt_wclock;      /* CLOCK_REALTIME timer: WDOG_CLOCK_* */
#endif
  struct wdog_s    pt_wdog;        /* The watchdog that provides the timing */
  struct sigevent  pt_event;       /* Notification information */
#ifdef CONFIG_SIG_EVTHREAD
  struct sigwork_s pt_work;
#endif
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if CONFIG_PREALLOC_TIMERS > 0
/* This is a list of free, preallocated timer structures */

DECLARE_PER_CPU_BMP(volatile sq_queue_t, g_freetimers);
#define g_freetimers this_cpu_var_bmp(g_freetimers)
#endif

/* This is a list of instantiated timer structures -- active and inactive.
 * The timers are place on this list by timer_create() and removed from the
 * list by timer_delete() or when the owning thread exits.
 */

DECLARE_PER_CPU_BMP(volatile sq_queue_t, g_alloctimers);
#define g_alloctimers this_cpu_var_bmp(g_alloctimers)

DECLARE_PER_CPU_BMP(spinlock_t, g_locktimers);
#define g_locktimers this_cpu_var_bmp(g_locktimers)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

void timer_initialize(void);
void timer_deleteall(FAR struct tcb_s *tcb);
int timer_release(FAR struct posix_timer_s *timer);
clock_t timer_missed(FAR struct posix_timer_s *timer, FAR clock_t *next);
FAR struct posix_timer_s *timer_gethandle(timer_t timerid);
int timer_signal_overrun(FAR const void *source, int signo);

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
void timer_cpu_gettime(FAR struct posix_timer_s *timer,
                       FAR struct timespec *ts);
#endif

#else
#  define timer_signal_overrun(source, signo) 0
#endif /* CONFIG_DISABLE_POSIX_TIMERS */
#endif /* __SCHED_TIMER_TIMER_H */
