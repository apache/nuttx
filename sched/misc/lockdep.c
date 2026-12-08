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

#include <inttypes.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <syslog.h>
#include <execinfo.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/lockdep.h>
#include <nuttx/mutex.h>
#include <nuttx/spinlock.h>

#include "sched/sched.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define LOCKDEP_MUTEX(n) \
  ((FAR mutex_t *)((FAR char *)(n) - offsetof(mutex_t, debug.node)))

/* No thread holds this many mutexes.  Every walk of a queue stops here, so
 * that a corrupted queue, for example a cycle, cannot keep a CPU in the
 * spinlock forever.
 */

#define LOCKDEP_WALK_MAX    1024

#define LOCKDEP_ALIGNED(p)  (((uintptr_t)(p) & (sizeof(uintptr_t) - 1)) == 0)

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Locking rule.  A thread's hold_mutex queue and the mutex_debug_t of the
 * mutexes in it are changed only with g_lockdep_lock held.  This is needed
 * because another thread can change them: it destroys a mutex that this
 * thread holds, or unlocks it, or this thread exits.  The thread that
 * locks or unlocks its own mutex takes the lock as well, so there is a
 * single rule.  Without SMP the lock is only irq_save().
 *
 * Nothing is printed, and no mutex is taken, with the lock held: the syslog
 * takes mutexes, which comes back here.  A report copies what it needs
 * under the lock and prints after it.
 */

static spinlock_t g_lockdep_lock = SP_UNLOCKED;
static struct lockdep_stats_s g_lockdep_stats;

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

/* Count a problem.  Return true if it is to be printed.  g_lockdep_lock
 * is held.
 */

static bool lockdep_event(FAR uint32_t *counter)
{
  (*counter)++;
  return *counter <= CONFIG_DEBUG_LOCKDEP_REPORT_LIMIT;
}

/* Check that a node that is said to be in the queue is linked the way a
 * member of the queue is: its neighbours point back at it, or it is the
 * head or the tail.  A mutex that was freed or overwritten while it was
 * held fails this, unless its memory was reused by something that looks
 * the same.  A link that is not aligned is not followed.  g_lockdep_lock
 * is held.
 */

static bool lockdep_node_ok(FAR dq_queue_t *queue, FAR dq_entry_t *node)
{
  if (!LOCKDEP_ALIGNED(node->blink) || !LOCKDEP_ALIGNED(node->flink))
    {
      return false;
    }

  if (node->blink != NULL ? node->blink->flink != node :
      queue->head != node)
    {
      return false;
    }

  return node->flink != NULL ? node->flink->blink == node :
         queue->tail == node;
}

/* Forget a queue that is not consistent: its nodes are not trusted any
 * more.  Return true if this is to be printed, with the pid.
 * g_lockdep_lock is held.
 */

static bool lockdep_corrupt(FAR struct tcb_s *tcb, FAR pid_t *pid)
{
  *pid = tcb->pid;
  dq_init(&tcb->hold_mutex);
  return lockdep_event(&g_lockdep_stats.corrupted);
}

static void lockdep_corrupt_print(pid_t pid)
{
  syslog(LOG_WARNING, "lockdep: corrupted held-mutex queue of pid %d, "
         "the queue was reset (a mutex was freed while held?)\n", pid);
}

/* Return the number of mutexes in the queue, or -1 if it is not
 * consistent.  g_lockdep_lock is held.
 */

static int lockdep_count(FAR dq_queue_t *queue)
{
  FAR dq_entry_t *node;
  int count = 0;

  for (node = queue->head; node != NULL; node = node->flink)
    {
      if (count >= LOCKDEP_WALK_MAX || !lockdep_node_ok(queue, node))
        {
          return -1;
        }

      count++;
    }

  return count;
}

/* Take the mutex out of its holder's queue.  Return false if that queue is
 * not consistent: it is then reset, and the caller is to report it with
 * lockdep_corrupt_print().  g_lockdep_lock is held.
 */

static bool lockdep_unlink(FAR mutex_t *mutex, FAR bool *report,
                           FAR pid_t *pid)
{
  FAR struct tcb_s *holder = mutex->debug.holder;

  if (holder == NULL)
    {
      return true;
    }

  mutex->debug.holder = NULL;
  if (!lockdep_node_ok(&holder->hold_mutex, &mutex->debug.node))
    {
      *report = lockdep_corrupt(holder, pid);
      return false;
    }

  dq_rem(&mutex->debug.node, &holder->hold_mutex);
  return true;
}

static void lockdep_print_lock(FAR const char *what, FAR const void *lock,
                               FAR void * const *bt)
{
  char buf[BACKTRACE_BUFFER_SIZE(CONFIG_LIBC_MUTEX_BACKTRACE)];
  int depth;

  for (depth = 0; depth < CONFIG_LIBC_MUTEX_BACKTRACE && bt[depth] != NULL;
       depth++);

  backtrace_format(buf, sizeof(buf), (FAR void **)bt, depth);
  syslog(LOG_WARNING, "lockdep:   %s %p locked at: %s\n", what, lock, buf);
}

/* Print the mutexes held by a thread.  The queue can change while it is
 * printed, so take one entry at a time, by position.
 */

static void lockdep_print_held(FAR struct tcb_s *tcb)
{
  void *bt[CONFIG_LIBC_MUTEX_BACKTRACE];
  FAR dq_entry_t *node;
  FAR mutex_t *mutex;
  irqstate_t flags;
  bool report = false;
  pid_t pid = 0;
  int count;
  int i;

  flags = spin_lock_irqsave(&g_lockdep_lock);
  count = lockdep_count(&tcb->hold_mutex);
  if (count < 0)
    {
      report = lockdep_corrupt(tcb, &pid);
      count = 0;
    }

  spin_unlock_irqrestore(&g_lockdep_lock, flags);

  if (report)
    {
      lockdep_corrupt_print(pid);
    }

  syslog(LOG_WARNING, "lockdep: %s (pid %d) holds %d mutex(es):\n",
         get_task_name(tcb), tcb->pid, count);

  for (i = 0; i < count; i++)
    {
      char what[16];
      int n;

      flags = spin_lock_irqsave(&g_lockdep_lock);
      for (node = dq_peek(&tcb->hold_mutex), n = i;
           node != NULL && n > 0; node = dq_next(node), n--);

      if (node == NULL || !lockdep_node_ok(&tcb->hold_mutex, node))
        {
          /* It changed while it was printed */

          spin_unlock_irqrestore(&g_lockdep_lock, flags);
          break;
        }

      mutex = LOCKDEP_MUTEX(node);
      memcpy(bt, mutex->backtrace, sizeof(bt));
      spin_unlock_irqrestore(&g_lockdep_lock, flags);

      snprintf(what, sizeof(what), "#%d", i);
      lockdep_print_lock(what, mutex, bt);
    }
}

/* Print a report: what happened, the mutexes held by the thread, and its
 * stack if the architecture has a backtrace.
 */

static void lockdep_report(FAR struct tcb_s *tcb, FAR const char *what,
                           FAR const void *lock)
{
  syslog(LOG_WARNING, "lockdep: %s: mutex %p\n", what, lock);
  lockdep_print_held(tcb);
  sched_dumpstack(tcb->pid);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lockdep_init
 *
 * Description:
 *   Prepare the debug part of a mutex that nxmutex_init() initializes.  It
 *   can be on a stack or in memory that is not cleared, so what it holds is
 *   not trusted.  The one thing to check is whether the mutex is in the
 *   queue of the calling thread: that is found by comparing the address of
 *   the node with the nodes of the queue, which are trusted, and never by
 *   following what the node says.  Initializing a mutex that is held, or
 *   locked with no unlock, leaves it there.
 *
 ****************************************************************************/

void lockdep_init(FAR mutex_t *mutex)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  FAR dq_entry_t *node;
  irqstate_t flags;
  bool report = false;
  bool corrupt = false;
  bool found = false;
  bool cr = false;
  pid_t pid = 0;
  int i;

  if (tcb != NULL)
    {
      flags = spin_lock_irqsave(&g_lockdep_lock);
      for (node = tcb->hold_mutex.head, i = 0;
           node != NULL && i < LOCKDEP_WALK_MAX; i++)
        {
          if (node == &mutex->debug.node)
            {
              found = true;
              break;
            }

          if (!lockdep_node_ok(&tcb->hold_mutex, node))
            {
              corrupt = true;
              break;
            }

          node = node->flink;
        }

      if (found)
        {
          if (lockdep_node_ok(&tcb->hold_mutex, node))
            {
              dq_rem(node, &tcb->hold_mutex);
            }
          else
            {
              corrupt = true;
            }

          report = lockdep_event(&g_lockdep_stats.reinit_held);
        }

      if (corrupt)
        {
          cr = lockdep_corrupt(tcb, &pid);
        }

      spin_unlock_irqrestore(&g_lockdep_lock, flags);

      if (cr)
        {
          lockdep_corrupt_print(pid);
        }

      if (report)
        {
          lockdep_report(tcb, "mutex re-initialized while held", mutex);
        }
    }

  /* Only this feature's part of the debug struct: others have fields in it */

  mutex->debug.node.flink = NULL;
  mutex->debug.node.blink = NULL;
  mutex->debug.holder     = NULL;
}

/****************************************************************************
 * Name: lockdep_acquired
 *
 * Description:
 *   Add a mutex that the calling thread has just locked to its queue.
 *
 ****************************************************************************/

void lockdep_acquired(FAR mutex_t *mutex)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  irqstate_t flags;
  bool report = false;
  pid_t pid = 0;
  int depth;

  if (tcb == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_lockdep_lock);

  /* A node that is still linked is stale, for example the mutex was
   * unlocked from an interrupt handler: move it to this thread.
   */

  lockdep_unlink(mutex, &report, &pid);
  dq_addlast(&mutex->debug.node, &tcb->hold_mutex);
  mutex->debug.holder = tcb;

  depth = lockdep_count(&tcb->hold_mutex);
  if (depth < 0)
    {
      /* Not trusted any more: start again with this mutex */

      report = lockdep_corrupt(tcb, &pid);
      dq_addlast(&mutex->debug.node, &tcb->hold_mutex);
    }
  else if ((uint32_t)depth > g_lockdep_stats.max_depth)
    {
      g_lockdep_stats.max_depth = depth;
    }

  spin_unlock_irqrestore(&g_lockdep_lock, flags);

  if (report)
    {
      lockdep_corrupt_print(pid);
    }
}

/****************************************************************************
 * Name: lockdep_release
 *
 * Description:
 *   Remove a mutex that is being unlocked.  Mutexes may be unlocked in any
 *   order, so the node may be in the middle.  An unlock from an interrupt
 *   handler is reported as well: a mutex has an owner, and an interrupt
 *   handler is not one.
 *
 ****************************************************************************/

void lockdep_release(FAR mutex_t *mutex)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  void *bt[CONFIG_LIBC_MUTEX_BACKTRACE];
  irqstate_t flags;
  bool irq = up_interrupt_context();
  bool report = false;
  bool corrupt = false;
  pid_t pid = 0;

  if (!irq && tcb == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_lockdep_lock);

  /* The mutex is released in any case, so it leaves the queue of the
   * thread that held it, if that is not the caller.
   */

  if (irq)
    {
      report = lockdep_event(&g_lockdep_stats.irq_unlock);
      memcpy(bt, mutex->backtrace, sizeof(bt));
    }
  else if (mutex->debug.holder != tcb &&
           nxmutex_get_holder(mutex) != tcb->pid)
    {
      /* Not in the caller's queue, and the semaphore does not name the
       * caller either.  A mutex locked before there was a thread, in early
       * boot, is not in any queue, and its holder is the caller.
       */

      report = lockdep_event(&g_lockdep_stats.not_held);
    }

  lockdep_unlink(mutex, &corrupt, &pid);
  spin_unlock_irqrestore(&g_lockdep_lock, flags);

  if (corrupt)
    {
      lockdep_corrupt_print(pid);
    }

  if (report && irq)
    {
      /* No thread to show: print where it was locked */

      syslog(LOG_WARNING, "lockdep: mutex %p unlocked from an interrupt "
             "handler\n", mutex);
      lockdep_print_lock("", mutex, bt);
    }
  else if (report)
    {
      lockdep_report(tcb, "unlocking a mutex this thread did not lock",
                     mutex);
    }
}

/****************************************************************************
 * Name: lockdep_reset
 *
 * Description:
 *   The lock state of a mutex is cleared by force.  Forget who held it, and
 *   do not report it.
 *
 ****************************************************************************/

void lockdep_reset(FAR mutex_t *mutex)
{
  irqstate_t flags;
  bool report = false;
  pid_t pid = 0;

  flags = spin_lock_irqsave(&g_lockdep_lock);
  lockdep_unlink(mutex, &report, &pid);
  spin_unlock_irqrestore(&g_lockdep_lock, flags);

  if (report)
    {
      lockdep_corrupt_print(pid);
    }
}

/****************************************************************************
 * Name: lockdep_destroy
 *
 * Description:
 *   Report a mutex that is destroyed while a thread holds it, whether the
 *   caller or another thread, and take it out of the holder's queue so
 *   that the exit of that thread does not report it again.  The holder is
 *   the one that the semaphore of the mutex names.  The report is printed
 *   while the mutex is still in the queue, so that the queue it shows is
 *   the one at the time of the destroy.
 *
 ****************************************************************************/

void lockdep_destroy(FAR mutex_t *mutex)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  void *bt[CONFIG_LIBC_MUTEX_BACKTRACE];
  char what[80];
  irqstate_t flags;
  bool report;
  bool corrupt = false;
  pid_t holder;
  pid_t pid = 0;

  if (tcb == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_lockdep_lock);

  if (mutex->debug.holder == NULL)
    {
      spin_unlock_irqrestore(&g_lockdep_lock, flags);
      return;
    }

  holder = nxmutex_get_holder(mutex);
  memcpy(bt, mutex->backtrace, sizeof(bt));
  report = lockdep_event(&g_lockdep_stats.destroy_held);
  spin_unlock_irqrestore(&g_lockdep_lock, flags);

  if (report)
    {
      snprintf(what, sizeof(what), "mutex destroyed while held by pid %d, "
               "destroyed by pid %d", (int)holder, tcb->pid);
      lockdep_report(tcb, what, mutex);
      lockdep_print_lock("destroyed", mutex, bt);
    }

  flags = spin_lock_irqsave(&g_lockdep_lock);
  lockdep_unlink(mutex, &corrupt, &pid);
  spin_unlock_irqrestore(&g_lockdep_lock, flags);

  if (corrupt)
    {
      lockdep_corrupt_print(pid);
    }
}

/****************************************************************************
 * Name: lockdep_task_exit
 *
 * Description:
 *   Report a thread that exits holding mutexes, and take them all out of
 *   its queue, so that another thread can take them over.  Each one is
 *   removed from the head, whatever its holder says, so the loop ends
 *   after as many steps as there are nodes, and no more than
 *   LOCKDEP_WALK_MAX.
 *
 ****************************************************************************/

void lockdep_task_exit(FAR struct tcb_s *tcb)
{
  FAR dq_entry_t *node;
  FAR mutex_t *first = NULL;
  irqstate_t flags;
  bool report = false;
  bool cr = false;
  pid_t pid = 0;
  int i;

  flags = spin_lock_irqsave(&g_lockdep_lock);

  if (dq_empty(&tcb->hold_mutex))
    {
      spin_unlock_irqrestore(&g_lockdep_lock, flags);
      return;
    }

  if (lockdep_node_ok(&tcb->hold_mutex, tcb->hold_mutex.head))
    {
      first = LOCKDEP_MUTEX(tcb->hold_mutex.head);
    }

  report = lockdep_event(&g_lockdep_stats.exit_held);
  spin_unlock_irqrestore(&g_lockdep_lock, flags);

  if (report)
    {
      lockdep_report(tcb, "thread exits holding mutexes", first);
    }

  flags = spin_lock_irqsave(&g_lockdep_lock);
  for (i = 0; i < LOCKDEP_WALK_MAX; i++)
    {
      node = dq_peek(&tcb->hold_mutex);
      if (node == NULL)
        {
          break;
        }

      if (!lockdep_node_ok(&tcb->hold_mutex, node))
        {
          cr = lockdep_corrupt(tcb, &pid);
          break;
        }

      LOCKDEP_MUTEX(node)->debug.holder = NULL;
      dq_rem(node, &tcb->hold_mutex);
    }

  if (i == LOCKDEP_WALK_MAX)
    {
      cr = lockdep_corrupt(tcb, &pid);
    }

  spin_unlock_irqrestore(&g_lockdep_lock, flags);

  if (cr)
    {
      lockdep_corrupt_print(pid);
    }
}

/****************************************************************************
 * Name: lockdep_get_held
 ****************************************************************************/

int lockdep_get_held(FAR const struct mutex_s **held, int nheld)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  FAR dq_entry_t *node;
  irqstate_t flags;
  bool report = false;
  pid_t pid = 0;
  int n = 0;

  if (tcb == NULL)
    {
      return 0;
    }

  flags = spin_lock_irqsave(&g_lockdep_lock);
  for (node = dq_peek(&tcb->hold_mutex); node != NULL; node = dq_next(node))
    {
      if (n >= LOCKDEP_WALK_MAX || !lockdep_node_ok(&tcb->hold_mutex, node))
        {
          report = lockdep_corrupt(tcb, &pid);
          n = 0;
          break;
        }

      if (n < nheld)
        {
          held[n] = LOCKDEP_MUTEX(node);
        }

      n++;
    }

  spin_unlock_irqrestore(&g_lockdep_lock, flags);

  if (report)
    {
      lockdep_corrupt_print(pid);
    }

  return n;
}

/****************************************************************************
 * Name: lockdep_get_stats
 ****************************************************************************/

void lockdep_get_stats(FAR struct lockdep_stats_s *stats)
{
  irqstate_t flags = spin_lock_irqsave(&g_lockdep_lock);

  *stats = g_lockdep_stats;
  spin_unlock_irqrestore(&g_lockdep_lock, flags);
}

/****************************************************************************
 * Name: lockdep_dump
 ****************************************************************************/

void lockdep_dump(void)
{
  FAR struct tcb_s *tcb = lockdep_tcb();
  struct lockdep_stats_s stats;

  lockdep_get_stats(&stats);

  syslog(LOG_INFO, "lockdep: max depth %" PRIu32 ", not held %" PRIu32
         ", exit holding %" PRIu32 ", destroyed held %" PRIu32
         ", re-initialized held %" PRIu32 ", unlocked in interrupt %" PRIu32
         ", corrupted %" PRIu32 "\n",
         stats.max_depth, stats.not_held, stats.exit_held,
         stats.destroy_held, stats.reinit_held, stats.irq_unlock,
         stats.corrupted);

  if (tcb != NULL)
    {
      lockdep_print_held(tcb);
    }
}
