/****************************************************************************
 * sched/misc/lockdep.c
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

#include <sys/param.h>
#include <inttypes.h>
#include <sched.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/lockdep.h>
#include <nuttx/mutex.h>

#include "sched/sched.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Counters.  Each kind of problem is reported in full only once, so that
 * a problem on a common path does not flood the syslog; later ones are
 * only counted.
 */

static struct lockdep_stats_s g_lockdep_stats;
static bool g_lockdep_reported_overflow;
static bool g_lockdep_reported_not_held;
static bool g_lockdep_reported_exit_held;
static bool g_lockdep_reported_destroy_held;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Return the TCB to record in, or NULL if this context is not tracked:
 * interrupt handlers have no thread, and early boot has no task yet.
 */

static FAR struct tcb_s *lockdep_tcb(void)
{
  if (up_interrupt_context())
    {
      return NULL;
    }

  return this_task();
}

static int lockdep_find(FAR struct lockdep_task_s *ld, FAR const void *lock)
{
  int i;

  for (i = ld->depth - 1; i >= 0; i--)
    {
      if (ld->held[i].lock == lock)
        {
          return i;
        }
    }

  return -1;
}

static void lockdep_remove(FAR struct lockdep_task_s *ld, int i)
{
  ld->depth--;
  memmove(&ld->held[i], &ld->held[i + 1],
          (ld->depth - i) * sizeof(ld->held[0]));
}

static void lockdep_print_held(FAR struct tcb_s *tcb)
{
  FAR struct lockdep_task_s *ld = &tcb->lockdep;
  int i;

  syslog(LOG_WARNING, "lockdep: %s (pid %d) holds %d mutex(es)%s:\n",
         get_task_name(tcb), tcb->pid, ld->depth + ld->lost,
         ld->lost ? ", not all recorded" : "");

  for (i = 0; i < ld->depth; i++)
    {
      syslog(LOG_WARNING, "lockdep:   #%d %p locked at %p\n",
             i, ld->held[i].lock, ld->held[i].ip);
    }
}

/* Print a report the first time, with the held stack and a backtrace
 * when the architecture supports one.  The flag is set before printing
 * because printing may lock mutexes and come back here.  A NULL flag
 * prints every time.
 */

static void lockdep_report(FAR bool *reported, FAR struct tcb_s *tcb,
                           FAR const char *what, FAR const void *lock,
                           FAR void *ip)
{
  if (reported != NULL)
    {
      if (*reported)
        {
          return;
        }

      *reported = true;
    }

  syslog(LOG_WARNING, "lockdep: %s: mutex %p at %p\n", what, lock, ip);
  lockdep_print_held(tcb);
  sched_dumpstack(tcb->pid);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lockdep_acquired
 *
 * Description:
 *   Push a mutex that the calling thread has just locked.
 *
 ****************************************************************************/

void lockdep_acquired(FAR mutex_t *mutex, FAR void *ip)
{
  FAR struct lockdep_task_s *ld;
  FAR struct tcb_s *tcb;
  irqstate_t flags;
  bool overflow = false;
  int i;

  if (ip == NULL)
    {
      ip = return_address(0);
    }

  tcb = lockdep_tcb();
  if (tcb == NULL)
    {
      return;
    }

  /* Interrupts are disabled only to keep a signal handler of this same
   * thread from changing the stack half way; no other thread touches it.
   */

  ld = &tcb->lockdep;
  flags = up_irq_save();

  /* An entry for this mutex can only be stale (for example, it was
   * unlocked from an interrupt handler), so reuse it.
   */

  i = lockdep_find(ld, mutex);
  if (i >= 0)
    {
      ld->held[i].ip = ip;
    }
  else if (ld->depth < CONFIG_DEBUG_LOCKDEP_DEPTH)
    {
      ld->held[ld->depth].lock = mutex;
      ld->held[ld->depth].ip   = ip;
      ld->depth++;
    }
  else
    {
      if (ld->lost < UINT8_MAX)
        {
          ld->lost++;
        }

      g_lockdep_stats.overflow++;
      overflow = true;
    }

  if (ld->depth + ld->lost > g_lockdep_stats.max_depth)
    {
      g_lockdep_stats.max_depth = ld->depth + ld->lost;
    }

  up_irq_restore(flags);

  if (overflow)
    {
      lockdep_report(&g_lockdep_reported_overflow, tcb,
                     "held-lock stack full (CONFIG_DEBUG_LOCKDEP_DEPTH)",
                     mutex, ip);
    }
}

/****************************************************************************
 * Name: lockdep_setip
 *
 * Description:
 *   Change where the calling thread's entry for a mutex was locked.
 *
 ****************************************************************************/

void lockdep_setip(FAR mutex_t *mutex, FAR void *ip)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  irqstate_t flags;
  int i;

  if (tcb == NULL || ip == NULL)
    {
      return;
    }

  flags = up_irq_save();
  i = lockdep_find(&tcb->lockdep, mutex);
  if (i >= 0)
    {
      tcb->lockdep.held[i].ip = ip;
    }

  up_irq_restore(flags);
}

/****************************************************************************
 * Name: lockdep_release
 *
 * Description:
 *   Remove a mutex that the calling thread is unlocking.  Mutexes may be
 *   unlocked in any order, so the entry may be in the middle.
 *
 ****************************************************************************/

void lockdep_release(FAR mutex_t *mutex)
{
  FAR struct lockdep_task_s *ld;
  FAR struct tcb_s *tcb;
  irqstate_t flags;
  bool not_held = false;
  int i;

  tcb = lockdep_tcb();
  if (tcb == NULL)
    {
      return;
    }

  ld = &tcb->lockdep;
  flags = up_irq_save();

  i = lockdep_find(ld, mutex);
  if (i >= 0)
    {
      lockdep_remove(ld, i);
    }
  else if (ld->lost > 0)
    {
      /* Probably one that did not fit in the stack */

      ld->lost--;
    }
  else
    {
      g_lockdep_stats.not_held++;
      not_held = true;
    }

  up_irq_restore(flags);

  if (not_held)
    {
      lockdep_report(&g_lockdep_reported_not_held, tcb,
                     "unlocking a mutex this thread did not lock",
                     mutex, return_address(0));
    }
}

/****************************************************************************
 * Name: lockdep_destroy
 *
 * Description:
 *   Report a mutex that the calling thread destroys while it holds it, and
 *   forget it so that the thread's exit does not report it again.
 *
 ****************************************************************************/

void lockdep_destroy(FAR mutex_t *mutex, FAR void *ip)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  irqstate_t flags;
  int i;

  if (tcb == NULL || lockdep_find(&tcb->lockdep, mutex) < 0)
    {
      return;
    }

  /* Report it while it is still in the held stack, with where it was
   * locked, then forget it.
   */

  g_lockdep_stats.destroy_held++;
  lockdep_report(&g_lockdep_reported_destroy_held, tcb,
                 "mutex destroyed while held", mutex,
                 ip != NULL ? ip : return_address(0));

  flags = up_irq_save();
  i = lockdep_find(&tcb->lockdep, mutex);
  if (i >= 0)
    {
      lockdep_remove(&tcb->lockdep, i);
    }

  up_irq_restore(flags);
}

/****************************************************************************
 * Name: lockdep_task_exit
 ****************************************************************************/

void lockdep_task_exit(FAR struct tcb_s *tcb)
{
  FAR struct lockdep_task_s *ld = &tcb->lockdep;

  if (ld->depth + ld->lost == 0)
    {
      return;
    }

  g_lockdep_stats.exit_held++;
  lockdep_report(&g_lockdep_reported_exit_held, tcb,
                 "thread exits holding mutexes, last",
                 ld->depth > 0 ? ld->held[ld->depth - 1].lock : NULL,
                 ld->depth > 0 ? ld->held[ld->depth - 1].ip : NULL);

  ld->depth = 0;
  ld->lost  = 0;
}

/****************************************************************************
 * Name: lockdep_get_held
 ****************************************************************************/

int lockdep_get_held(FAR struct lockdep_held_s *held, int nheld)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  irqstate_t flags;
  int depth;

  if (tcb == NULL)
    {
      return 0;
    }

  flags = up_irq_save();
  depth = tcb->lockdep.depth;
  memcpy(held, tcb->lockdep.held,
         MIN(depth, nheld) * sizeof(tcb->lockdep.held[0]));
  up_irq_restore(flags);

  return depth;
}

/****************************************************************************
 * Name: lockdep_get_stats
 ****************************************************************************/

void lockdep_get_stats(FAR struct lockdep_stats_s *stats)
{
  *stats = g_lockdep_stats;
}

/****************************************************************************
 * Name: lockdep_dump
 ****************************************************************************/

void lockdep_dump(void)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  struct lockdep_stats_s stats = g_lockdep_stats;

  syslog(LOG_INFO, "lockdep: max depth %" PRIu32 ", overflow %" PRIu32
         ", not held %" PRIu32 ", exit holding %" PRIu32
         ", destroyed held %" PRIu32 "\n",
         stats.max_depth, stats.overflow, stats.not_held, stats.exit_held,
         stats.destroy_held);

  if (tcb != NULL)
    {
      lockdep_print_held(tcb);
    }
}
