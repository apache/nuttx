/****************************************************************************
 * sched/sched/sched.h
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

#ifndef __SCHED_SCHED_SCHED_H
#define __SCHED_SCHED_SCHED_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <sys/wait.h>
#include <stdbool.h>
#include <sched.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/hrtimer.h>
#include <nuttx/wdog.h>
#include <nuttx/queue.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>

#include "clock/clock.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PIDHASH(pid)             ((pid) & (g_npidhash - 1))

/* The wait() status of a stopped child and of a continued child */

#define WAIT_STOPPED(signo)      ((((signo) & 0xff) << 8) | 0x7f)
#define WAIT_CONTINUED           0xffff

/* The state of a task is indicated both by the task_state field of the TCB
 * and by a series of task lists.  All of these tasks lists are declared
 * below. Although it is not always necessary, most of these lists are
 * prioritized so that common list handling logic can be used (only the
 * g_readytorun and g_pendingtasks lists, and the wait lists in each
 * semaphore, event and message queue, need to be prioritized).
 */

#define list_readytorun()        (&g_readytorun)
#ifndef CONFIG_SMP
#  define list_pendingtasks()      (&g_pendingtasks)
#endif
#define list_waitingforsignal()  (&g_waitingforsignal)
#define list_waitingforfill()    (&g_waitingforfill)
#define list_stoppedtasks()      (&g_stoppedtasks)
#define list_inactivetasks()     (&g_inactivetasks)

/* These are macros to access the current CPU and the current task on a CPU.
 * These macros are intended to support a future SMP implementation.
 * NOTE: this_task() for SMP is implemented in sched_thistask.c
 */

#ifdef CONFIG_SMP
#  define current_task(cpu)      (per_cpu_var_smp(g_assignedtasks, cpu))
#else
#  define current_task(cpu)      ((FAR struct tcb_s *)list_readytorun()->head)
#endif

/* This macro returns the running task which may different from this_task()
 * during interrupt level context switches.
 */

#define running_task() \
  (up_interrupt_context() ? g_running_task : this_task())

/* List attribute flags */

#define TLIST_ATTR_PRIORITIZED   (1 << 0) /* Bit 0: List is prioritized */
#define TLIST_ATTR_INDEXED       (1 << 1) /* Bit 1: List is indexed by CPU */
#define TLIST_ATTR_RUNNABLE      (1 << 2) /* Bit 2: List includes running tasks */
#define TLIST_ATTR_OFFSET        (1 << 3) /* Bit 3: Pointer of task list is offset */

#define __TLIST_ATTR(s)          g_tasklisttable[s].attr
#define TLIST_ISPRIORITIZED(s)   ((__TLIST_ATTR(s) & TLIST_ATTR_PRIORITIZED) != 0)
#define TLIST_ISINDEXED(s)       ((__TLIST_ATTR(s) & TLIST_ATTR_INDEXED) != 0)
#define TLIST_ISRUNNABLE(s)      ((__TLIST_ATTR(s) & TLIST_ATTR_RUNNABLE) != 0)
#define TLIST_ISOFFSET(s)        ((__TLIST_ATTR(s) & TLIST_ATTR_OFFSET) != 0)

#define __TLIST_HEAD(t) \
  (TLIST_ISOFFSET((t)->task_state) ? (FAR dq_queue_t *)((FAR uint8_t *)((t)->waitobj) + \
  (uintptr_t)g_tasklisttable[(t)->task_state].list) : g_tasklisttable[(t)->task_state].list)

#ifdef CONFIG_SMP
#  define TLIST_HEAD(t,c) \
    ((TLIST_ISINDEXED((t)->task_state)) ? (&(__TLIST_HEAD(t))[c]) : __TLIST_HEAD(t))
#  define TLIST_BLOCKED(t)       __TLIST_HEAD(t)
#else
#  define TLIST_HEAD(t)          __TLIST_HEAD(t)
#  define TLIST_BLOCKED(t)       __TLIST_HEAD(t)
#endif

#ifdef CONFIG_SCHED_CRITMONITOR_MAXTIME_PANIC
#  define CRITMONITOR_PANIC(fmt, ...) \
          do \
            { \
              _alert(fmt, ##__VA_ARGS__); \
              PANIC(); \
            } \
          while(0)
#else
#  define CRITMONITOR_PANIC(fmt, ...) _alert(fmt, ##__VA_ARGS__)
#endif

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

/* This structure defines an element of the g_tasklisttable[].  This table
 * is used to map a task_state enumeration to the corresponding task list.
 */

struct tasklist_s
{
  DSEG dq_queue_t *list; /* Pointer to the task list */
  uint8_t attr;          /* List attribute flags */
};

/* This enumeration defines smp schedule task switch rule */

enum task_deliver_e
{
  SWITCH_NONE   = 0, /* No schedule switch pending */
  SWITCH_HIGHER = 1, /* Higher priority task needs to be scheduled in */
  SWITCH_EQUAL       /* Higher or equal priority task needs to be scheduled
                      * in
                      */
};

typedef struct tasklist_s tasklist_table_t[NUM_TASK_STATES];

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Declared in nx_start.c ***************************************************/

/* The state of a task is indicated both by the task_state field of the TCB
 * and by a series of task lists.  All of these tasks lists are declared
 * below. Although it is not always necessary, most of these lists are
 * prioritized so that common list handling logic can be used (only the
 * g_readytorun and g_pendingtasks lists, and the wait lists in each
 * semaphore, event and message queue, need to be prioritized).
 */

/* This is the list of all tasks that are ready to run.  This is a
 * prioritized list with head of the list holding the highest priority
 * (unassigned) task.  In the non-SMP case, the head of this list is the
 * currently active task and the tail of this list, the lowest priority
 * task, is always the IDLE task.
 */

DECLARE_PER_CPU_BMP(dq_queue_t, g_readytorun);
#define g_readytorun this_cpu_var_bmp(g_readytorun)

#ifdef CONFIG_SMP
/* In order to support SMP, the function of the g_readytorun list changes,
 * The g_readytorun is still used but in the SMP case it will contain only:
 *
 *  - Only tasks/threads that are eligible to run, but not currently running,
 *    and
 *  - Tasks/threads that have not been assigned to a CPU.
 *
 * Otherwise, the TCB will be retained in an assigned task vector,
 * g_assignedtasks.  As its name suggests, on 'g_assignedtasks vector for CPU
 * 'n' would contain only the task/thread which is running on the CPU 'n'.
 * Tasks/threads would be assigned a particular CPU by one of two
 * mechanisms:
 *
 *  - (Semi-)permanently through an RTOS interfaces such as
 *    pthread_attr_setaffinity(), or
 *  - Temporarily through scheduling logic when a previously unassigned task
 *    is made to run.
 */

DECLARE_PER_CPU_SMP(FAR struct tcb_s *, g_assignedtasks);

/* g_delivertasks is used to indicate that a task switch is scheduled for
 * another cpu to be processed.
 */

DECLARE_PER_CPU_SMP(enum task_deliver_e, g_delivertasks);

/* This is the list of idle tasks */

DECLARE_PER_CPU(FAR struct tcb_s, g_idletcb);

#endif

/* This is the list of all tasks that are ready-to-run, but cannot be placed
 * in the g_readytorun list because:  (1) They are higher priority than the
 * currently active task at the head of the g_readytorun list, and (2) the
 * currently active task has disabled pre-emption.
 */

#ifndef CONFIG_SMP
DECLARE_PER_CPU_BMP(dq_queue_t, g_pendingtasks);
#define g_pendingtasks this_cpu_var_bmp(g_pendingtasks)
#endif

/* This is the list of all tasks that are blocked waiting for a signal */

DECLARE_PER_CPU_BMP(dq_queue_t, g_waitingforsignal);
#define g_waitingforsignal this_cpu_var_bmp(g_waitingforsignal)

/* This is the list of all tasks that are blocking waiting for a page fill */

#ifdef CONFIG_LEGACY_PAGING
DECLARE_PER_CPU_BMP(dq_queue_t, g_waitingforfill);
#define g_waitingforfill this_cpu_var_bmp(g_waitingforfill)
#endif

/* This is the list of all tasks that have been stopped
 * via SIGSTOP or SIGTSTP
 */

#ifdef CONFIG_SIG_SIGSTOP_ACTION
DECLARE_PER_CPU_BMP(dq_queue_t, g_stoppedtasks);
#define g_stoppedtasks this_cpu_var_bmp(g_stoppedtasks)
#endif

/* This the list of all tasks that have been initialized, but not yet
 * activated. NOTE:  This is the only list that is not prioritized.
 */

DECLARE_PER_CPU_BMP(dq_queue_t, g_inactivetasks);
#define g_inactivetasks this_cpu_var_bmp(g_inactivetasks)

/* This is the value of the last process ID assigned to a task */

DECLARE_PER_CPU_BMP(volatile pid_t, g_lastpid);
#define g_lastpid this_cpu_var_bmp(g_lastpid)

/* The following hash table is used for two things:
 *
 * 1. This hash table greatly speeds the determination of a new unique
 *    process ID for a task, and
 * 2. Is used to quickly map a process ID into a TCB.
 */

DECLARE_PER_CPU_BMP(FAR struct tcb_s **, g_pidhash);
DECLARE_PER_CPU_BMP(volatile int, g_npidhash);
DECLARE_PER_CPU_BMP(spinlock_t, g_pidhashlock);
#define g_pidhash this_cpu_var_bmp(g_pidhash)
#define g_npidhash this_cpu_var_bmp(g_npidhash)
#define g_pidhashlock this_cpu_var_bmp(g_pidhashlock)

/* This is a table of task lists.  This table is indexed by the task stat
 * enumeration type (tstate_t) and provides a pointer to the associated
 * static task list (if there is one) as well as a a set of attribute flags
 * indicating properties of the list, for example, if the list is an
 * ordered list or not.
 */

DECLARE_PER_CPU_BMP(tasklist_table_t, g_tasklisttable);
#define g_tasklisttable this_cpu_var_bmp(g_tasklisttable)

#ifndef CONFIG_SCHED_CPULOAD_NONE
/* This is the total number of clock tick counts.  Essentially the
 * 'denominator' for all CPU load calculations.
 */

DECLARE_PER_CPU_BMP(volatile clock_t, g_cpuload_total);
#define g_cpuload_total this_cpu_var_bmp(g_cpuload_total)
#endif

/* Declared in sched_lock.c *************************************************/

/* Pre-emption is disabled via the interface sched_lock(). sched_lock()
 * works by preventing context switches from the currently executing tasks.
 * This prevents other tasks from running (without disabling interrupts) and
 * gives the currently executing task exclusive access to the (single) CPU
 * resources. Thus, sched_lock() and its companion, sched_unlock(), are
 * used to implement some critical sections.
 *
 * In the single CPU case, Pre-emption is disabled using a simple lockcount
 * in the TCB. When the scheduling is locked, the lockcount is incremented;
 * when the scheduler is unlocked, the lockcount is decremented. If the
 * lockcount for the task at the head of the g_readytorun list has a
 * lockcount > 0, then pre-emption is disabled.
 *
 * No special protection is required since only the executing task can
 * modify its lockcount.
 */

#ifdef CONFIG_SMP

/* This is the spinlock that enforces critical sections when interrupts are
 * disabled.
 */

extern volatile spinlock_t g_cpu_irqlock;

/* Used to keep track of which CPU(s) hold the IRQ lock. */

extern volatile cpu_set_t g_cpu_irqset;

/* Used to lock tasklist to prevent from concurrent access */

extern volatile spinlock_t g_cpu_tasklistlock;

#endif /* CONFIG_SMP */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

int issetugid(void);

int nxthread_create(FAR const char *name, uint8_t ttype, int priority,
                    FAR void *stack_addr, int stack_size, main_t entry,
                    FAR char * const argv[], FAR char * const envp[]);

/* Task list manipulation functions */

bool nxsched_add_readytorun(FAR struct tcb_s *btcb);
bool nxsched_remove_readytorun(FAR struct tcb_s *rtcb);
void nxsched_remove_self(FAR struct tcb_s *tcb);
void nxsched_add_blocked(FAR struct tcb_s *btcb, tstate_t task_state);
void nxsched_remove_blocked(FAR struct tcb_s *btcb);
void nxsched_park_task(void);
int  nxsched_set_priority(FAR struct tcb_s *tcb, int sched_priority);
void nxsched_releasepid(pid_t pid);

/* Release the vfork() parent suspended on this child, if there is one.
 * Called from nxsched_release_tcb(), the last point in the child's life --
 * by which time an exec()ing child has already handed its pid to the
 * program it loaded.
 */

#ifdef CONFIG_ARCH_HAVE_VFORK
void nxtask_resume_vfork(FAR struct tcb_s *child);
#endif
#ifndef CONFIG_SMP
bool nxsched_merge_pending(void);
bool nxsched_reprioritize_rtr(FAR struct tcb_s *tcb, int priority);
#endif

/* Priority inheritance support */

#ifdef CONFIG_PRIORITY_INHERITANCE
int  nxsched_reprioritize(FAR struct tcb_s *tcb, int sched_priority);
#else
#  define nxsched_reprioritize(tcb,sched_priority) \
     nxsched_set_priority(tcb,sched_priority)
#endif

/* Support for tickless operation */

#ifdef CONFIG_SCHED_TICKLESS
void nxsched_reassess_timer(void);
void nxsched_timer_start(clock_t now, clock_t delay);
#else
#  define nxsched_reassess_timer()
#  define nxsched_timer_start(now, delay)
#endif

/* Scheduler policy support */

#if CONFIG_RR_INTERVAL > 0
clock_t nxsched_process_roundrobin(FAR struct tcb_s *tcb, clock_t ticks,
                                   bool noswitches);
#  ifdef CONFIG_SCHED_TICKLESS
void nxsched_suspend_roundrobin(FAR struct tcb_s *tcb);
void nxsched_resume_roundrobin(FAR struct tcb_s *tcb);
#  endif
#endif

#ifdef CONFIG_SCHED_SPORADIC
int  nxsched_validate_sporadic(FAR const struct sched_param *param,
                                FAR clock_t *repl_ticks,
                                FAR clock_t *budget_ticks);
int  nxsched_initialize_sporadic(FAR struct tcb_s *tcb);
int  nxsched_start_sporadic(FAR struct tcb_s *tcb);
int  nxsched_stop_sporadic(FAR struct tcb_s *tcb);
int  nxsched_reset_sporadic(FAR struct tcb_s *tcb);
int  nxsched_resume_sporadic(FAR struct tcb_s *tcb);
int  nxsched_suspend_sporadic(FAR struct tcb_s *tcb);
clock_t nxsched_process_sporadic(FAR struct tcb_s *tcb, clock_t ticks,
                                 bool noswitches);
void nxsched_sporadic_lowpriority(FAR struct tcb_s *tcb);
#endif

#ifdef CONFIG_SIG_SIGSTOP_ACTION
void nxsched_suspend(FAR struct tcb_s *tcb);
#endif

#ifdef CONFIG_SCHED_WAITPID
void nxsched_reaped(pid_t pid);
#endif

#if defined(CONFIG_SCHED_WAITPID) && defined(CONFIG_SCHED_HAVE_PARENT)
int  nxsched_waitid(idtype_t idtype, pid_t id, FAR siginfo_t *info,
                    int options, FAR struct sched_usage_s *usage);
pid_t nxsched_waitpid_usage(pid_t pid, FAR int *stat_loc, int options,
                            FAR struct sched_usage_s *usage);
#endif

/* Resource use (getrusage(), wait4()) */

struct rusage; /* Forward reference */
void nxsched_rusage(FAR const struct sched_usage_s *usage,
                    FAR struct rusage *rusage);
#ifdef HAVE_SCHED_RUSAGE
void nxsched_add_usage(FAR struct sched_usage_s *total,
                       FAR const struct sched_usage_s *usage);
void nxsched_group_usage(FAR struct tcb_s *tcb,
                         FAR struct sched_usage_s *usage);
void nxsched_exec_usage(FAR struct tcb_s *ptcb, FAR struct tcb_s *chtcb);
#else
#  define nxsched_exec_usage(ptcb, chtcb)
#endif

#ifdef HAVE_SCHED_MAXRSS
void nxsched_update_maxrss(FAR struct tcb_s *tcb);
#else
#  define nxsched_update_maxrss(tcb)
#endif

static inline_function int32_t nxsched_get_policy(FAR struct tcb_s *tcb)
{
  return atomic_read(&tcb->shared_flags) & TCB_FLAG_POLICY_MASK;
}

static inline_function void nxsched_set_policy(FAR struct tcb_s *tcb,
                                               int32_t policy)
{
  int32_t old = atomic_read(&tcb->shared_flags);

  while (!atomic_try_cmpxchg(&tcb->shared_flags, &old,
                             (old & ~TCB_FLAG_POLICY_MASK) | policy));
}

#if defined(up_this_task)
#  define this_task()            up_this_task()
#elif !defined(CONFIG_SMP)
#  define this_task()            ((FAR struct tcb_s *)g_readytorun.head)
#else
noinstrument_function
static inline_function FAR struct tcb_s *this_task(void)
{
  FAR struct tcb_s *tcb;
  irqstate_t flags;

  /* Use up_irq_save directly to avoid recursion when called from
   * irq_save() -> nxsched_critmon_irqdisable() -> running_task() path.
   */

  flags = up_irq_save();

  /* Obtain the TCB which is current running on this CPU */

  tcb = current_task(this_cpu());

  /* Enable local interrupts */

  up_irq_restore(flags);
  return tcb;
}
#endif

#if defined(CONFIG_STACKCHECK_MARGIN) && \
           (CONFIG_STACKCHECK_MARGIN != -1)
void nxsched_checkstackoverflow(FAR struct tcb_s *tcb);
#else
#  define nxsched_checkstackoverflow(tcb)
#endif

#ifdef CONFIG_SMP
bool nxsched_switch_running(int cpu, bool switch_equal);
void nxsched_process_delivered(int cpu);
#else
#  define nxsched_select_cpu(a)     (0)
#endif

#define nxsched_islocked_tcb(tcb)   ((tcb)->lockcount > 0)

/* CPU load measurement support */

#if defined(CONFIG_SCHED_CPULOAD_SYSCLK) || \
    defined (CONFIG_SCHED_CPULOAD_CRITMONITOR)
void nxsched_process_taskload_ticks(FAR struct tcb_s *tcb, clock_t ticks);
void nxsched_process_cpuload_ticks(clock_t ticks);
#define nxsched_process_cpuload() nxsched_process_cpuload_ticks(1)
#endif

/* Critical section monitor */

void nxsched_switch_context(FAR struct tcb_s *from, FAR struct tcb_s *to);

#ifdef CONFIG_SCHED_CRITMONITOR
void nxsched_suspend_critmon(FAR struct tcb_s *tcb);
void nxsched_resume_critmon(FAR struct tcb_s *tcb);
#endif

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
void nxsched_update_critmon(void);
clock_t nxsched_critmon_runtime(FAR struct tcb_s *tcb);
#endif

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_PREEMPTION >= 0
void nxsched_critmon_preemption(FAR struct tcb_s *tcb, bool state,
                                FAR void *caller);
#else
#  define nxsched_critmon_preemption(t, s, c)
#endif

#ifdef CONFIG_SCHED_CAPABILITIES
bool nxsched_may_control(pid_t pid);
#else
#  define nxsched_may_control(pid) true
#endif

/****************************************************************************
 * Name: nxsched_verify_pid
 *
 * Description:
 *   Given a task ID, this function will check whether the
 *   TCB corresponding to the PID exists.
 *
 ****************************************************************************/

bool nxsched_verify_pid(pid_t pid);

/* Obtain TLS from kernel */

struct tls_info_s; /* Forward declare */
FAR struct tls_info_s *nxsched_get_tls(FAR struct tcb_s *tcb);
FAR char **nxsched_get_stackargs(FAR struct tcb_s *tcb);

/****************************************************************************
 * Inline functions
 ****************************************************************************/

/* Single body for both forms: inline in every caller, or emitted once by
 * sched_addprioritized.c (which defines SCHED_ADDPRIORITIZED_IMPL).
 */

#if defined(CONFIG_SCHED_INLINE_ADDPRIORITIZED) || \
    defined(SCHED_ADDPRIORITIZED_IMPL)
#  ifdef CONFIG_SCHED_INLINE_ADDPRIORITIZED
static inline_function
#  endif
bool nxsched_add_prioritized(FAR struct tcb_s *tcb, DSEG dq_queue_t *list)
{
  FAR struct tcb_s *next;
  FAR struct tcb_s *prev;
  int sched_priority = tcb->sched_priority;
  bool ret = false;

  /* Lets do a sanity check before we get started. */

  DEBUGASSERT(sched_priority >= SCHED_PRIORITY_MIN);

  /* Search the list to find the location to insert the new Tcb.
   * Each is list is maintained in descending sched_priority order.
   */

  for (next = (FAR struct tcb_s *)list->head;
       (next && sched_priority <= next->sched_priority);
       next = next->flink);

  /* Add the tcb to the spot found in the list.  Check if the tcb
   * goes at the end of the list. NOTE:  This could only happen if list
   * is the g_pendingtasks list!
   */

  if (next == NULL)
    {
      /* The tcb goes at the end of the list. */

      prev = (FAR struct tcb_s *)list->tail;
      if (prev == NULL)
        {
          /* Special case:  The list is empty */

          tcb->flink = NULL;
          tcb->blink = NULL;
          list->head = (FAR dq_entry_t *)tcb;
          list->tail = (FAR dq_entry_t *)tcb;
          ret = true;
        }
      else
        {
          /* The tcb goes at the end of a non-empty list */

          tcb->flink = NULL;
          tcb->blink = prev;
          prev->flink = tcb;
          list->tail = (FAR dq_entry_t *)tcb;
        }
    }
  else
    {
      /* The tcb goes just before next */

      prev = next->blink;
      if (prev == NULL)
        {
          /* Special case:  Insert at the head of the list */

          tcb->flink  = next;
          tcb->blink  = NULL;
          next->blink = tcb;
          list->head  = (FAR dq_entry_t *)tcb;
          ret = true;
        }
      else
        {
          /* Insert in the middle of the list */

          tcb->flink = next;
          tcb->blink = prev;
          prev->flink = tcb;
          next->blink = tcb;
        }
    }

  return ret;
}
#else
bool nxsched_add_prioritized(FAR struct tcb_s *tcb, DSEG dq_queue_t *list);
#endif

#  ifdef CONFIG_SMP

/* Try to switch the head of the ready-to-run list to active on "target_cpu".
 * "cpu" is "this_cpu()", and passed only for optimization.
 */

static inline_function bool
nxsched_deliver_task(int cpu, int target_cpu,
                     enum task_deliver_e priority)
{
  bool ret = false;

  /* If there is already a schedule interrupt pending, there is
   * no need to do anything now.
   */

  if (per_cpu_var_smp(g_delivertasks, target_cpu) != priority)
    {
      if (cpu == target_cpu)
        {
          ret = nxsched_switch_running(cpu, priority == SWITCH_EQUAL);
        }
      else
        {
          per_cpu_var_smp(g_delivertasks, target_cpu) = priority;
          up_send_smp_sched(target_cpu);
        }
    }

  return ret;
}

static inline_function int nxsched_select_cpu(cpu_set_t affinity)
{
  uint8_t minprio;
  int cpu;
  int i;

  minprio = SCHED_PRIORITY_MAX;
  cpu     = 0xff;

  for (i = 0; i < CPU_SETSIZE; i++)
    {
      /* Is the thread permitted to run on this CPU? */

      if ((affinity & (1 << i)) != 0)
        {
          FAR struct tcb_s *rtcb = current_task(i);

          /* If this CPU is executing its IDLE task, then use it.  The
           * IDLE task is always the last task in the assigned task list.
           */

          if (is_idle_task(rtcb))
            {
              /* The IDLE task should always be assigned to this CPU and have
               * a priority of zero.
               */

              DEBUGASSERT(rtcb->sched_priority == 0);
              return i;
            }
          else if (rtcb->sched_priority <= minprio)
            {
              DEBUGASSERT(rtcb->sched_priority > 0);
              minprio = rtcb->sched_priority;
              cpu = i;
            }
        }
    }

  DEBUGASSERT(cpu != 0xff);
  return cpu;
}
#  endif

/****************************************************************************
 * Name: tcb_timer_start
 *
 * Description:
 *   Start the wait timer with a relative delay in nanoseconds.  Returns
 *   the absolute expiration time so the caller can compute the remaining
 *   time if needed.
 *
 ****************************************************************************/

static inline_function
uint64_t tcb_timer_start(FAR struct tcb_s *tcb, uint64_t delay,
                         hrtimer_entry_t func)
{
  uint64_t expected = delay + clock_systime_nsec();
  hrtimer_start(&tcb->waittimer, func, expected, HRTIMER_MODE_ABS);
  return expected;
}

/****************************************************************************
 * Name: tcb_timer_start_ticks
 *
 * Description:
 *   Start the wait timer with a relative delay in ticks.  The delay is
 *   clamped to HRTIMER_MAX_DELAY / NSEC_PER_TICK.  Returns the absolute
 *   expiration time so the caller can compute the remaining time if needed.
 *
 ****************************************************************************/

static inline_function
uint64_t tcb_timer_start_ticks(FAR struct tcb_s *tcb, clock_t delay,
                               hrtimer_entry_t func)
{
  uint64_t ticks;

  DEBUGASSERT(delay >= 0);

  /* One tick is added so the wait is at least as long as requested */

  ticks = delay >= WDOG_MAX_DELAY ? WDOG_MAX_DELAY : delay + 1;

  return tcb_timer_start(tcb, TICK2NSEC(ticks), func);
}

/****************************************************************************
 * Name: tcb_timer_start_clock
 *
 * Description:
 *   Start the wait timer of a wait on CLOCK_REALTIME with the software slew
 *   of adjtime(): ts is an absolute time of CLOCK_REALTIME
 *   (WDOG_CLOCK_REALTIME) or a relative time of the slewed time
 *   (WDOG_CLOCK_SLEWED).  When the timer expires, it checks the clock again
 *   and starts again for the rest if the clock did not reach the time (a set
 *   of the clock back, or a slower slew); else it calls func.  Returns the
 *   absolute expiration time in nanoseconds.
 *
 ****************************************************************************/

#ifdef CLOCK_ADJTIME_SOFT
uint64_t tcb_timer_start_clock(FAR struct tcb_s *tcb, uint8_t wclock,
                               FAR const struct timespec *ts,
                               hrtimer_entry_t func);
#endif

/****************************************************************************
 * Name: tcb_timer_start_abstime
 *
 * Description:
 *   Start the wait timer with an absolute time (timespec).  If the time
 *   is already in the past, clamp to the current time so the timer fires
 *   immediately.  Returns the absolute expiration time in nanoseconds.
 *
 ****************************************************************************/

static inline_function
uint64_t tcb_timer_start_abstime(FAR struct tcb_s *tcb, clockid_t clockid,
                                 FAR const struct timespec *abstime,
                                 hrtimer_entry_t func)
{
  uint64_t expected;

#ifdef CLOCK_ADJTIME_SOFT
  if (clockid == CLOCK_REALTIME)
    {
      return tcb_timer_start_clock(tcb, WDOG_CLOCK_REALTIME, abstime, func);
    }
#endif

  expected = clock_realtime2nsec(clockid, abstime);

  hrtimer_start(&tcb->waittimer, func, expected, HRTIMER_MODE_ABS);
  return expected;
}

/****************************************************************************
 * Name: tcb_timer_start_reltime
 *
 * Description:
 *   Start the wait timer with a relative time (timespec) on the clock
 *   clockid.  One tick is added so the wait is at least as long as
 *   requested.  Returns the absolute expiration time in nanoseconds.
 *
 ****************************************************************************/

#ifdef CLOCK_ADJTIME_SOFT
static inline_function
uint64_t tcb_timer_start_reltime(FAR struct tcb_s *tcb, clockid_t clockid,
                                 FAR const struct timespec *reltime,
                                 hrtimer_entry_t func)
{
  if (clockid == CLOCK_REALTIME)
    {
      return tcb_timer_start_clock(tcb, WDOG_CLOCK_SLEWED, reltime, func);
    }

  return tcb_timer_start(tcb, clock_time2nsec(reltime) + NSEC_PER_TICK,
                         func);
}
#else
#  define tcb_timer_start_reltime(tcb, clockid, reltime, func) \
     tcb_timer_start(tcb, clock_time2nsec(reltime) + NSEC_PER_TICK, func)
#endif

/****************************************************************************
 * Name: tcb_timer_cancel
 *
 * Description:
 *   Cancel the wait timer asynchronously.  If a callback is in-flight on
 *   another CPU, it will fail the state check and no-op.
 *
 ****************************************************************************/

static inline_function
void tcb_timer_cancel(FAR struct tcb_s *tcb)
{
  hrtimer_cancel(&tcb->waittimer);

  /* The waiter is in a task state that fails the timeout wakeup state
   * check.  Corrupt the expiration snapshot as well, so the callback
   * rejects itself on the next check.
   */

  tcb->waittimer.expired += INT64_MAX;
}

/****************************************************************************
 * Name: tcb_timer_cancel_sync
 *
 * Description:
 *   Cancel the wait timer and synchronously wait for any in-flight
 *   callback to complete.
 *
 ****************************************************************************/

static inline_function
void tcb_timer_cancel_sync(FAR struct tcb_s *tcb)
{
  hrtimer_cancel_sync(&tcb->waittimer);
}

#endif /* __SCHED_SCHED_SCHED_H */
