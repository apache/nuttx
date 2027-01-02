/****************************************************************************
 * include/nuttx/sched.h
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

#ifndef __INCLUDE_NUTTX_SCHED_H
#define __INCLUDE_NUTTX_SCHED_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <sys/resource.h>
#include <stdbool.h>
#include <stdint.h>
#include <sched.h>
#include <sys/prctl.h>
#include <signal.h>
#include <pthread.h>
#include <time.h>

#include <nuttx/irq.h>
#include <nuttx/percpu.h>
#include <nuttx/clock.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/event.h>
#include <nuttx/queue.h>
#include <nuttx/wdog.h>
#include <nuttx/hrtimer.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mm/map.h>
#include <nuttx/spinlock_type.h>

#include <arch/arch.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

/* We need to track group members at least for:
 *
 * - To signal all tasks in a group. (eg. SIGCHLD)
 * - _exit() to collect siblings threads.
 */

#undef HAVE_GROUP_MEMBERS
#if !defined(CONFIG_DISABLE_PTHREAD)
#  define HAVE_GROUP_MEMBERS  1
#endif

/* The resource use of a process (getrusage(), wait4()): the CPU time needs
 * the run time of the threads, the largest resident set needs address
 * environments.
 */

#undef HAVE_SCHED_MAXRSS
#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_MM_PGALLOC)
#  define HAVE_SCHED_MAXRSS 1
#endif

#undef HAVE_SCHED_RUSAGE
#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0 || defined(HAVE_SCHED_MAXRSS)
#  define HAVE_SCHED_RUSAGE 1
#endif

/* Sporadic scheduling */

#ifndef CONFIG_SCHED_SPORADIC_MAXREPL
#  define CONFIG_SCHED_SPORADIC_MAXREPL 3
#endif

/* Task Management Definitions **********************************************/

/* Special task IDS.  Any negative PID is invalid. */

#define IDLE_PROCESS_ID            (pid_t)0
#define INVALID_PROCESS_ID         (pid_t)-1

/* This is the maximum number of times that a lock can be set */

#define MAX_LOCK_COUNT             127

/* Values for the struct tcb_s flags bits.  The creator of the TCB sets
 * the thread type and TCB_FLAG_FREE_TCB before the task runs,
 * TCB_FLAG_FREE_STACK and TCB_FLAG_EXIT_COUNTED change only while the task
 * does not run or when it exits, and only the task itself changes the other
 * bits.  So they need no atomic access.
 */

#define TCB_FLAG_TTYPE_SHIFT       (0)                           /* Bits 0-1: thread type */
#define TCB_FLAG_TTYPE_MASK        (3U << TCB_FLAG_TTYPE_SHIFT)
#  define TCB_FLAG_TTYPE_TASK      (0U << TCB_FLAG_TTYPE_SHIFT)   /*   Normal user task */
#  define TCB_FLAG_TTYPE_PTHREAD   (1U << TCB_FLAG_TTYPE_SHIFT)   /*   User pthread */
#  define TCB_FLAG_TTYPE_KERNEL    (2U << TCB_FLAG_TTYPE_SHIFT)   /*   Kernel thread */
#define TCB_FLAG_SIGNAL_ACTION     (1U << 2)                      /* Bit 2: In a signal handler */
#define TCB_FLAG_SYSCALL           (1U << 3)                      /* Bit 3: In a system call */
#define TCB_FLAG_FREE_STACK        (1U << 4)                      /* Bit 4: Free stack after exit */
#define TCB_FLAG_FREE_TCB          (1U << 5)                      /* Bit 5: Free tcb after exit */
#define TCB_FLAG_PREEMPT_SCHED     (1U << 6)                      /* Bit 6: tcb is PREEMPT_SCHED */
#define TCB_FLAG_SIGMASK_SAVED     (1U << 7)                      /* Bit 7: sigsavedmask to restore */
#define TCB_FLAG_UNINTERRUPTIBLE   (1U << 8)                      /* Bit 8: Blocking wait ignores signals */
#define TCB_FLAG_EXIT_COUNTED      (1U << 9)                      /* Bit 9: Counted as exited in group */
#define TCB_FLAG_USER_FAULT        (1U << 10)                     /* Bit 10: Bad user address in syscall */
#define TCB_FLAG_MUTEX_WAIT        (1U << 11)                     /* Bit 11: The semaphore wait is a mutex wait */
#define TCB_FLAG_FREE_GROUP        (1U << 12)                     /* Bit 12: Free group before tcb free */

/* Values for the struct tcb_s shared_flags bits.  Other tasks and CPUs
 * change them, so they are accessed with atomic operations.  They are
 * used only with shared_flags, never with flags.
 */

#define TCB_FLAG_POLICY_SHIFT      (0)                           /* Bits 0-1: Scheduling policy */
#define TCB_FLAG_POLICY_MASK       (3U << TCB_FLAG_POLICY_SHIFT)
#  define TCB_FLAG_SCHED_FIFO      (0U << TCB_FLAG_POLICY_SHIFT)  /* FIFO scheding policy */
#  define TCB_FLAG_SCHED_RR        (1U << TCB_FLAG_POLICY_SHIFT)  /* Round robin scheding policy */
#  define TCB_FLAG_SCHED_SPORADIC  (2U << TCB_FLAG_POLICY_SHIFT)  /* Sporadic scheding policy */
#  define TCB_FLAG_SCHED_OTHER     (3U << TCB_FLAG_POLICY_SHIFT)  /* Other scheduling policy */
#define TCB_FLAG_CPU_LOCKED        (1U << 2)                      /* Bit 2: Locked to this CPU */
#define TCB_FLAG_EXIT_PROCESSING   (1U << 3)                      /* Bit 3: Exiting */
#define TCB_FLAG_DETACHED          (1U << 5)                      /* Bit 5: Pthread detached */
#define TCB_FLAG_FORCED_CANCEL     (1U << 6)                      /* Bit 6: Pthread cancel is forced */
#define TCB_FLAG_JOIN_COMPLETED    (1U << 7)                      /* Bit 7: Pthread join completed */
#define TCB_FLAG_REAPED            (1U << 8)                      /* Bit 8: Exit waited for by parent */
#define TCB_FLAG_GROUP_LEFT        (1U << 9)                      /* Bit 9: Left its task group */
#define TCB_FLAG_MUTEX_WAITED      (1U << 10)                     /* Bit 10: A thread waited for its mutex */
#define TCB_FLAG_KILL_PROCESSING   (1U << 12)                     /* Bit 12: tcb is killed */

/* Values for struct task_group tg_flags */

#define GROUP_FLAG_NOCLDWAIT       (1U << 0)                      /* Bit 0: Do not retain child exit status */
#define GROUP_FLAG_PRIVILEGED      (1U << 1)                      /* Bit 1: Group is privileged */
#define GROUP_FLAG_DELETED         (1U << 2)                      /* Bit 2: Group has been deleted but not yet freed */
#define GROUP_FLAG_EXITING         (1U << 3)                      /* Bit 3: Group exit is in progress */
#define GROUP_FLAG_FD_BACKTRACE    (1U << 4)                      /* Bit 4: Enable FD backtrace for the group */
#define GROUP_FLAG_SECURE_EXEC     (1U << 5)                      /* Bit 5: Secure (setuid/setgid) executable */
#define GROUP_FLAG_DUMPABLE        (1U << 6)                      /* Bit 6: Process may be traced / coredumped */
#define GROUP_FLAG_VFORK           (1U << 7)                      /* Bit 7: In the address environment of the vfork() parent */
#define GROUP_FLAG_EXECED          (1U << 8)                      /* Bit 8: The process image came from exec() */
#define GROUP_FLAG_STOPPED         (1U << 9)                      /* Bit 9: Stopped, the parent knows it */
#define GROUP_FLAG_KERNEL          (1U << 10)                     /* Bit 10: Kernel task group (not user) */

/* Values for struct child_status_s ch_flags */

#define CHILD_FLAG_TTYPE_SHIFT     (0)                           /* Bits 0-1: child thread type */
#define CHILD_FLAG_TTYPE_MASK      (3U << CHILD_FLAG_TTYPE_SHIFT)
#  define CHILD_FLAG_TTYPE_TASK    (0U << CHILD_FLAG_TTYPE_SHIFT) /* Normal user task */
#  define CHILD_FLAG_TTYPE_PTHREAD (1U << CHILD_FLAG_TTYPE_SHIFT) /* User pthread */
#  define CHILD_FLAG_TTYPE_KERNEL  (2U << CHILD_FLAG_TTYPE_SHIFT) /* Kernel thread */
#define CHILD_FLAG_EXITED          (1U << 2)                      /* Bit 2: The child thread has exit'ed */
#define CHILD_FLAG_STOPPED         (1U << 3)                      /* Bit 3: Stopped, not reported yet */
#define CHILD_FLAG_CONTINUED       (1U << 4)                      /* Bit 4: Continued, not reported yet */
                                                                  /* Bits 5-7: Available */

/* Sporadic scheduler flags */

#define SPORADIC_FLAG_ALLOCED      (1U << 0)                      /* Bit 0: Timer is allocated */
#define SPORADIC_FLAG_MAIN         (1U << 1)                      /* Bit 1: The main timer */
#define SPORADIC_FLAG_REPLENISH    (1U << 2)                      /* Bit 2: Replenishment cycle */
                                                                  /* Bits 3-7: Available */

/* Most internal nxsched_* interfaces are not available in the user space in
 * PROTECTED and KERNEL builds.  In that context, the application semaphore
 * interfaces must be used.  The differences between the two sets of
 * interfaces are:  (1) the nxsched_* interfaces do not cause cancellation
 * points and (2) they do not modify the errno variable.
 *
 * This is only important when compiling libraries (libc or libnx) that are
 * used both by the OS (libkc.a and libknx.a) or by the applications
 * (libc.a and libnx.a).  In that case, the correct interface must be
 * used for the build context.
 *
 * REVISIT:  In the flat build, the same functions must be used both by
 * the OS and by applications.  We have to use the normal user functions
 * in this case or we will fail to set the errno or fail to create the
 * cancellation point.
 */

#if !defined(CONFIG_BUILD_FLAT) && defined(__KERNEL__)
#  define _SCHED_GETPARAM(t,p)       nxsched_get_param(t,p)
#  define _SCHED_SETPARAM(t,p)       nxsched_set_param(t,p)
#  define _SCHED_GETSCHEDULER(t)     nxsched_get_scheduler(t)
#  define _SCHED_SETSCHEDULER(t,s,p) nxsched_set_scheduler(t,s,p)
#  define _SCHED_GETAFFINITY(t,c,m)  nxsched_get_affinity(t,c,m)
#  define _SCHED_SETAFFINITY(t,c,m)  nxsched_set_affinity(t,c,m)
#  define _SCHED_ERRNO(r)            (-(r))
#  define _SCHED_ERRVAL(r)           (r)
#else
#  define _SCHED_GETPARAM(t,p)       sched_getparam(t,p)
#  define _SCHED_SETPARAM(t,p)       sched_setparam(t,p)
#  define _SCHED_GETSCHEDULER(t)     sched_getscheduler(t)
#  define _SCHED_SETSCHEDULER(t,s,p) sched_setscheduler(t,s,p)
#  define _SCHED_GETAFFINITY(t,c,m)  sched_getaffinity(t,c,m)
#  define _SCHED_SETAFFINITY(t,c,m)  sched_setaffinity(t,c,m)
#  define _SCHED_ERRNO(r)            errno
#  define _SCHED_ERRVAL(r)           (-errno)
#endif

#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
#  define _SCHED_GETTID()            nxsched_gettid()
#  define _SCHED_GETPID()            nxsched_getpid()
#  define _SCHED_GETPPID()           nxsched_getppid()
#else
#  define _SCHED_GETTID()            gettid()
#  define _SCHED_GETPID()            getpid()
#  define _SCHED_GETPPID()           getppid()
#endif

#define TCB_PID_OFF                  offsetof(struct tcb_s, pid)
#define TCB_STATE_OFF                offsetof(struct tcb_s, task_state)
#define TCB_PRI_OFF                  offsetof(struct tcb_s, sched_priority)
#if CONFIG_TASK_NAME_SIZE > 0
#  define TCB_NAME_OFF               offsetof(struct tcb_s, name)
#else
#  define TCB_NAME_OFF               0
#endif
#define TCB_REGS_OFF                 offsetof(struct tcb_s, xcp.regs)
#define TCB_REG_OFF(reg)             ((reg) * sizeof(uintptr_t))
#define TCB_STACK_OFF                offsetof(struct tcb_s, stack_base_ptr)
#define TCB_STACK_SIZE_OFF           offsetof(struct tcb_s, adj_stack_size)

/* Get a pointer to the process' memory map struct from the task_group */

#define get_group_mm(group)          (group ? &group->tg_mm_map : NULL)

/* Get a pointer to current the process' memory map struct */

#define get_current_mm()             (get_group_mm(nxsched_self()->group))

/* Get task name from tcb */

#if CONFIG_TASK_NAME_SIZE > 0
#  define get_task_name(tcb)         ((tcb)->name)
#else
#  define get_task_name(tcb)         "<noname>"
#endif

#define CPU_CALL_INITIALIZER(func, arg) {(func), (arg)}

#define running_regs()               ((FAR void **)(g_running_task->xcp.regs))

#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
#  define is_idle_task(t)            ((t)->pid < CPU_SETSIZE)
#else
#  define is_idle_task(t)            false
#endif

/* This macro is true while the scheduler has already selected a new task but
 * the context switch has not completed yet: nxsched_self() refers to the
 * incoming task while g_running_task is still the task that is actually
 * executing.  That is the window in which nxsched_suspend_scheduler() and
 * nxsched_resume_scheduler() run their hooks, and in which the outgoing
 * task's registers have not been saved (xcp.regs is still NULL).
 *
 * Code reachable from those hooks must therefore neither block nor take a
 * mutex: gettid() already reports the incoming task, so a lock owner check
 * would be made against the wrong task, and blocking in the middle of a
 * switch would corrupt the switch itself.
 */

#define sched_switch_pending()       (g_running_task != nxsched_self())
#define REGINFO_OFFSET_INVALID       -2 /* Special value for N/A offset value */
#define REGINFO_OFFSET_AUTO          -1 /* Calculate the offset in GDB g/G packet automatically */

#define REGINFO(name, size, regnum, toffset, goffset, coffset) \
  {name, size, regnum, toffset, goffset, coffset}
#define REGINFO_AUTO(name, size, regnum, toffset) \
  {name, size, regnum, toffset, REGINFO_OFFSET_AUTO, REGINFO_OFFSET_AUTO}

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef CONFIG_ARCH_ADDRENV
struct addrenv_s; /* Forward definition to avoid including addrenv.h */
#endif

/* General Task Management Types ********************************************/

/* This is the type of the task_state field of the TCB. NOTE: the order and
 * content of this enumeration is critical since there are some OS tables
 * indexed by these values.
 * The range of values is assumed to fit into a uint8_t in struct tcb_s.
 */

enum tstate_e
{
  TSTATE_TASK_INVALID    = 0, /* INVALID      - The TCB is uninitialized */
  TSTATE_TASK_PENDING,        /* READY_TO_RUN - Pending preemption unlock */
  TSTATE_TASK_READYTORUN,     /* READY-TO-RUN - But not running */
#ifdef CONFIG_SMP
  TSTATE_TASK_ASSIGNED,       /* READY-TO-RUN - Not running, but assigned to a CPU */
#endif
  TSTATE_TASK_RUNNING,        /* READY_TO_RUN - And running */

  TSTATE_TASK_INACTIVE,       /* BLOCKED      - Initialized but not yet activated */
  TSTATE_WAIT_SEM,            /* BLOCKED      - Waiting for a semaphore */
  TSTATE_WAIT_SIG,            /* BLOCKED      - Waiting for a signal */
#ifdef CONFIG_SCHED_EVENTS
  TSTATE_WAIT_EVENT,          /* BLOCKED      - Waiting for a event */
#endif
#if !defined(CONFIG_DISABLE_MQUEUE) || !defined(CONFIG_DISABLE_MQUEUE_SYSV)
  TSTATE_WAIT_MQNOTEMPTY,     /* BLOCKED      - Waiting for a MQ to become not empty. */
  TSTATE_WAIT_MQNOTFULL,      /* BLOCKED      - Waiting for a MQ to become not full. */
#endif
#ifdef CONFIG_LEGACY_PAGING
  TSTATE_WAIT_PAGEFILL,       /* BLOCKED      - Waiting for page fill */
#endif
#ifdef CONFIG_SIG_SIGSTOP_ACTION
  TSTATE_TASK_STOPPED,        /* BLOCKED      - Waiting for SIGCONT */
#endif

  NUM_TASK_STATES,
  TSTATE_SLEEPING = TSTATE_WAIT_SIG /* Map TSTATE_SLEEPING to TSTATE_WAIT_SIG */
};

typedef enum tstate_e tstate_t;

/* The following definitions are determined by tstate_t.  Ordering of values
 * in the enumeration is important!
 */

#define FIRST_READY_TO_RUN_STATE   TSTATE_TASK_READYTORUN
#define LAST_READY_TO_RUN_STATE    TSTATE_TASK_RUNNING
#define FIRST_ASSIGNED_STATE       TSTATE_TASK_ASSIGNED
#define LAST_ASSIGNED_STATE        TSTATE_TASK_RUNNING
#define FIRST_BLOCKED_STATE        TSTATE_TASK_INACTIVE
#define LAST_BLOCKED_STATE         (NUM_TASK_STATES-1)

/* The following is the form of a thread start-up function */

typedef CODE void (*start_t)(void);
typedef CODE void (*sig_deliver_t)(FAR struct tcb_s *tcb);

/* This is the entry point into the main thread of the task or into a created
 * pthread within the task.
 */

union entry_u
{
  pthread_startroutine_t pthread;
  main_t main;
};

typedef union entry_u entry_t;

/* struct sporadic_s ********************************************************/

#ifdef CONFIG_SCHED_SPORADIC

/* This structure represents one replenishment interval.  This is what is
 * received by each timeout handler.
 */

struct sporadic_s;
struct replenishment_s
{
  FAR struct tcb_s *tcb;            /* The parent TCB structure             */
  struct wdog_s timer;              /* Timer dedicated to this interval     */
  uint32_t budget;                  /* Current budget time                  */
  uint8_t  flags;                   /* See SPORADIC_FLAG_* definitions      */
};

/* This structure is an allocated "plug-in" to the main TCB structure.  It is
 * allocated when the sporadic scheduling policy is assigned to a thread.
 * Thus, in the context of numerous threads of varying policies, there the
 * overhead from this significant allocation is only borne by the threads
 * with the sporadic scheduling policy.
 */

struct sporadic_s
{
  bool      suspended;              /* Thread is currently suspended         */
  uint8_t   hi_priority;            /* Sporadic high priority                */
  uint8_t   low_priority;           /* Sporadic low priority                 */
  uint8_t   max_repl;               /* Maximum number of replenishments      */
  uint8_t   nrepls;                 /* Number of active replenishments       */
  uint32_t  repl_period;            /* Sporadic replenishment period         */
  uint32_t  budget;                 /* Sporadic execution budget period      */
  clock_t   eventtime;              /* Time thread suspended or [re-]started */

  /* This is the last interval timer activated */

  FAR struct replenishment_s *active;

  /* This is the list of replenishment interval timers */

  struct replenishment_s replenishments[CONFIG_SCHED_SPORADIC_MAXREPL];
};

#endif /* CONFIG_SCHED_SPORADIC */

/* struct sched_usage_s *****************************************************/

/* The resource use of a process that getrusage() and wait4() give: the CPU
 * time in perf_gettime() units and the largest resident set in KiB.
 */

struct sched_usage_s
{
  clock_t run_time;                 /* CPU time                                */
  size_t  maxrss;                   /* Largest resident set size, in KiB       */
};

/* struct child_status_s ****************************************************/

/* This structure is used to maintain information about child tasks.
 * pthreads work differently, they have join information.
 * This is only for child tasks.
 */

#ifdef CONFIG_SCHED_CHILD_STATUS
struct child_status_s
{
  FAR struct child_status_s *flink;

  uint8_t ch_flags;                 /* Child status:  See CHILD_FLAG_* defines */
  uint8_t ch_stopsig;               /* Signal that stopped the child           */
  pid_t   ch_pid;                   /* Child task ID                           */
#ifdef CONFIG_SCHED_PROCESS_GROUPS
  pid_t   ch_pgid;                  /* Child process group ID at exit          */
#endif
  int     ch_status;                /* Child exit status                       */
#ifdef CONFIG_SCHED_USER_IDENTITY
  uid_t   ch_uid;                   /* Child real user ID at exit              */
#endif
#ifdef HAVE_SCHED_RUSAGE
  struct sched_usage_s ch_usage;    /* Use of the child and of its waited-for
                                     * children, at exit                       */
#endif
};
#endif

/* struct dspace_s **********************************************************/

/* This structure describes a reference counted D-Space region.
 * This must be a separately allocated "break-away" structure that
 * can be owned by a task and any pthreads created by the task.
 */

#ifdef CONFIG_PIC
struct dspace_s
{
  /* The life of the structure allocation is determined by this reference
   * count.  This count is number of threads that shared the same D-Space.
   * This includes the parent task as well as any pthreads created by the
   * parent task or any of its child threads.
   */

  uint16_t crefs;

  /* This is the allocated D-Space memory region.  This may be a physical
   * address allocated with kmm_malloc(), or it may be virtual address
   * associated with an address environment (if CONFIG_ARCH_ADDRENV=y).
   */

  FAR uint8_t *region;
};
#endif

/* struct stackinfo_s *******************************************************/

/* Used to report stack information */

struct stackinfo_s
{
  size_t    adj_stack_size;              /* Stack size after adjustment      */
                                         /* for hardware, processor, etc.    */
                                         /* (for debug purposes only)        */
  FAR void *stack_alloc_ptr;             /* Pointer to allocated stack       */
                                         /* Needed to deallocate stack       */
  FAR void *stack_base_ptr;              /* Adjusted initial stack pointer   */
                                         /* after the frame has been removed */
                                         /* from the stack.                  */
};

/* struct task_join_s *******************************************************/

/* Used to save task join information */

struct task_join_s
{
  sq_entry_t     entry;                  /* Implements link list            */
  pid_t          pid;                    /* Includes pid                    */
  pthread_addr_t exit_value;             /* Returned data                   */
};

/* struct task_group_s ******************************************************/

/* All threads created by pthread_create belong in the same task group (along
 * with the thread of the original task).  struct task_group_s is a shared
 * structure referenced by the TCB of each thread that is a member of the
 * task group.
 *
 * This structure should contain *all* resources shared by tasks and threads
 * that belong to the same task group:
 *
 *   Environment variables
 *   PIC data space and address environments
 *   File descriptors
 *   FILE streams
 *   Sockets
 *   Address environments.
 *
 * Each instance of struct task_group_s is reference counted. Each instance
 * is created with a reference count of one.  The reference incremented when
 * each thread joins the group and decremented when each thread exits,
 * leaving the group.  When the reference count decrements to zero,
 * the struct task_group_s is free.
 */

#ifdef CONFIG_BINFMT_LOADABLE
struct binary_s;                    /* Forward reference                        */
                                    /* Defined in include/nuttx/binfmt/binfmt.h */
#endif

struct task_info_s;                 /* Forward reference                        */
struct mm_heap_s;                   /* Forward reference                        */
struct tls_info_s;                  /* Forward reference                        */

struct task_group_s
{
  pid_t tg_pid;                     /* The ID of the task within the group      */
  pid_t tg_ppid;                    /* This is the ID of the parent thread      */
  uint16_t tg_flags;                /* See GROUP_FLAG_* definitions             */
  atomic_t tg_refs;                 /* Group lifetime reference count           */
#ifdef CONFIG_SCHED_CAPABILITIES
  uint8_t tg_caps;                  /* See PR_CAP_* definitions                 */
#endif
  mode_t  tg_umask;                 /* File mode creation mask (umask())        */

#ifdef CONFIG_SCHED_PROCESS_GROUPS
  /* Process group and session (setpgid() and setsid()) *********************/

  pid_t   tg_pgid;                  /* Process group ID                         */
  pid_t   tg_sid;                   /* Session ID                               */
#endif

  /* Resource limits (getrlimit() and setrlimit()) **************************/

  struct rlimit tg_rlimit_stack;    /* RLIMIT_STACK                             */
  struct rlimit tg_rlimit_nofile;   /* RLIMIT_NOFILE                            */
  struct rlimit tg_rlimit_memlock;  /* RLIMIT_MEMLOCK                           */

  /* User identity (POSIX real, effective, and saved-set IDs) ***************/

#ifdef CONFIG_SCHED_USER_IDENTITY
  uid_t   tg_uid;                   /* Real user identity                       */
  gid_t   tg_gid;                   /* Real group identity                      */
  uid_t   tg_euid;                  /* Effective user identity                  */
  gid_t   tg_egid;                  /* Effective group identity                 */
  uid_t   tg_suid;                  /* Saved set-user identity                  */
  gid_t   tg_sgid;                  /* Saved set-group identity                 */
#  if CONFIG_SCHED_NGROUPS > 0
  int     tg_ngroups;               /* Number of supplementary group IDs        */
  gid_t   tg_groups[CONFIG_SCHED_NGROUPS];
#  endif
#endif

  /* Group membership *******************************************************/

#ifdef HAVE_GROUP_MEMBERS
  sq_queue_t tg_members;            /* List of members for task             */
  uint8_t tg_endstatus;             /* Status of the thread that ends it    */
#  if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  clock_t tg_run_time;              /* Run time of the members that left    */
#  endif
#endif

#ifdef HAVE_SCHED_RUSAGE
  /* Resource use (getrusage()) *********************************************/

  struct sched_usage_s tg_usage;    /* CPU time before execve(), largest RSS */
#endif

#ifdef CONFIG_BINFMT_LOADABLE
  /* Loadable module support ************************************************/

  FAR struct binary_s *tg_bininfo;  /* Describes resources used by program      */
#endif

#ifdef CONFIG_SCHED_HAVE_PARENT
  /* Child exit status ******************************************************/

#ifdef CONFIG_SCHED_CHILD_STATUS
  FAR struct child_status_s *tg_children; /* Head of a list of child status     */
#  ifdef HAVE_SCHED_RUSAGE
  struct sched_usage_s tg_cusage;         /* Use of the waited-for children     */
#  endif
#else
  uint16_t tg_nchildren;                  /* This is the number active children */
#endif
  /* Group exit status ******************************************************/

  int tg_exitcode;                        /* Exit code (status) for group   */
#endif /* CONFIG_SCHED_HAVE_PARENT */

#if defined(CONFIG_SCHED_WAITPID) && !defined(CONFIG_SCHED_HAVE_PARENT)
  /* waitpid support ********************************************************/

  /* Simple mechanism used only when there is no support for SIGCHLD        */

  uint8_t tg_nwaiters;              /* Number of waiters                    */
  uint8_t tg_waitflags;             /* User flags for waitpid behavior      */
  sem_t tg_exitsem;                 /* Support for waitpid                  */
  FAR int *tg_statloc;              /* Location to return exit status       */
#endif

#ifndef CONFIG_DISABLE_PTHREAD
  /* Pthreads ***************************************************************/

  sq_queue_t tg_joinqueue;          /* List of join status of tcb           */
#endif

  /* Thread local storage ***************************************************/

  FAR struct task_info_s *tg_info;

  /* POSIX Signal Control Fields ********************************************/

#ifdef CONFIG_ENABLE_ALL_SIGNALS
  sq_queue_t tg_sigactionq;         /* List of actions for signals              */
#endif /* CONFIG_ENABLE_ALL_SIGNALS */
#ifndef CONFIG_DISABLE_ALL_SIGNALS
  sq_queue_t tg_sigpendingq;        /* List of pending signals                  */
#endif /* !CONFIG_DISABLE_ALL_SIGNALS */

#ifdef CONFIG_SIGNAL_FD
  /* signalfd poll waiters.  Signal notification is delivered from the signal
   * dispatch path (possibly interrupt context), which cannot take the
   * per-device sleeping mutex.  Anchoring the poll waiters on the long-lived
   * task group instead of the fd-scoped device removes the dangling-pointer
   * and use-after-free hazards of the old per-device kernel-action callback.
   *
   * The waiter array is allocated lazily on first signalfd poll setup and
   * freed at group teardown, so a group that never uses signalfd carries
   * only this NULL pointer rather than a fixed-size array.  It grows by
   * CONFIG_SIGNAL_FD_NPOLLWAITERS entries when it is full.
   */

  FAR struct pollfd_s **tg_sigfds;
  unsigned int tg_nsigfds;          /* Number of entries in tg_sigfds       */
#endif

#ifdef CONFIG_SIG_DEFAULT
  sigset_t tg_sigdefault;           /* Set of signals set to the default action */
#endif

#ifndef CONFIG_DISABLE_POSIX_TIMERS
  /* Interval timers, indexed by ITIMER_* ***********************************/

#  if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  timer_t itimer[3];                /* ITIMER_REAL, _VIRTUAL and _PROF          */
#  else
  timer_t itimer[1];                /* ITIMER_REAL                              */
#  endif
#endif

  /* PIC data space and address environments ********************************/

  /* Logically the PIC data space belongs here (see struct dspace_s).  The
   * current logic needs review:  There are differences in the away that the
   * life of the PIC data is managed.
   */

  /* File descriptors *******************************************************/

  struct fdlist tg_fdlist;          /* Maps file descriptor to file         */
  FAR char *tg_cwd;                 /* Current directory, NULL = home       */

#ifdef CONFIG_FS_CHROOT
  /* chroot() jail **********************************************************/

  FAR char *tg_root;                /* Absolute jail path, NULL = no jail   */
#endif

  /* Virtual memory mapping info ********************************************/

  struct mm_map_s tg_mm_map;        /* Task group virtual memory mappings   */

  spinlock_t tg_lock;               /* SpinLock for group */
  rmutex_t   tg_mutex;              /* Mutex for group */

  /* Address environments ***************************************************/

#ifdef CONFIG_ARCH_ADDRENV
  FAR struct addrenv_s *tg_addrenv_own;  /* Task(group) own memory mappings */
#endif

  /* Task group heap ********************************************************/

#ifdef CONFIG_MM_TASK_HEAP
  FAR struct mm_heap_s *tg_heap;    /* Task group heap */
#endif
};

typedef void (*nxtask_namepool_handler_t)(pid_t pid, FAR const char *name,
                                          FAR void *arg);

/* struct tcb_s *************************************************************/

/* This is the common part of the task control block (TCB).
 * The TCB is the heart of the NuttX task-control logic.
 * Each task or thread is represented by a TCB that includes these common
 * definitions.
 */

struct tcb_s
{
  /* Fields used to support list management *********************************/

  FAR struct tcb_s *flink;               /* Doubly linked list              */
  FAR struct tcb_s *blink;

  /* Task Group *************************************************************/

  FAR struct task_group_s *group;        /* Pointer to shared task group    */

  /* Group membership *******************************************************/

#ifdef HAVE_GROUP_MEMBERS
  sq_entry_t member;                     /* List entry of task member       */
#endif

  /* Task join **************************************************************/

#ifndef CONFIG_DISABLE_PTHREAD
  sq_queue_t     join_queue;             /* List of wait entries for task   */
  sq_entry_t     join_entry;             /* List entry of task join         */
  sem_t          join_sem;               /* Semaphore for task join         */
  pthread_addr_t join_val;               /* Returned data                   */
#endif

  /* Address Environment ****************************************************/

#ifdef CONFIG_ARCH_ADDRENV
  FAR struct addrenv_s *addrenv_curr;    /* Current active memory mappings  */
#endif

  /* Task Management Fields *************************************************/

  pid_t    pid;                          /* This is the ID of the thread    */
  int      sched_priority;               /* Current priority of the thread  */
  int      init_priority;                /* Initial priority of the thread  */
  uint16_t flags;                        /* Misc. general status flags      */

  start_t  start;                        /* Thread start function           */
  entry_t  entry;                        /* Entry Point into the thread     */

  tstate_t task_state;                   /* Current state of the thread     */

#ifdef CONFIG_PRIORITY_INHERITANCE
  uint8_t  boost_priority;               /* Boosted priority of the thread  */
  uint8_t  base_priority;                /* Normal priority of the thread   */
  FAR struct semholder_s *holdsem;       /* List of held semaphores         */
#endif

#ifdef CONFIG_SMP
  uint8_t  cpu;                          /* CPU index if running/assigned   */
  cpu_set_t affinity;                    /* Bit set of permitted CPUs       */
#endif
  atomic_t shared_flags;                 /* Flags written by other tasks    */

  /* The total number that we are referenced by other tasks */

  atomic_t refs;

  /* When we exit, we need post this sem. */

  sem_t    exit_sem;
  int16_t  lockcount;                    /* 0=preemptible (not-locked)      */
#ifdef CONFIG_IRQCOUNT
  int16_t  irqcount;                     /* 0=Not in critical section       */
#endif
  int16_t  errcode;                      /* Used to pass error information  */
#if defined(CONFIG_LIB_SYSCALL) && \
    defined(CONFIG_ARCH_HAVE_SYSCALL_THREAD_RETURN)
  uint8_t  kcancel;                      /* Canceled in a system call: ends */
                                         /* when the call is over           */
#endif

#if CONFIG_RR_INTERVAL > 0 || defined(CONFIG_SCHED_SPORADIC)
  int32_t  timeslice;                    /* RR timeslice OR Sporadic budget */
                                         /* interval remaining              */
#endif
#if CONFIG_RR_INTERVAL > 0 && defined(CONFIG_SCHED_TICKLESS)
  clock_t  rr_starttime;                 /* Time when RR task was last      */
                                         /* accounted                       */
#endif
#ifdef CONFIG_SCHED_SPORADIC
  FAR struct sporadic_s *sporadic;       /* Sporadic scheduling parameters  */
#endif

  /* Spinlock debug support *************************************************/

#ifdef CONFIG_SPINLOCK_DEBUG
  sq_queue_t hold_spinlock;
  FAR spinlock_debug_t *wait_spinlock;
#endif

  struct hrtimer_s waittimer;            /* High-res timer for timed waits. */

  /* Stack-Related Fields ***************************************************/

  size_t    adj_stack_size;              /* Stack size after adjustment     */
                                         /* for hardware, processor, etc.   */
                                         /* (for debug purposes only)       */
  FAR void *stack_alloc_ptr;             /* Pointer to allocated stack      */
                                         /* Needed to deallocate stack      */
  FAR void *stack_base_ptr;              /* Adjusted initial stack pointer  */
                                         /* after the frame has been        */
                                         /* removed from the stack.         */
#ifndef CONFIG_ARCH_UNSAFE_STACK
  uintptr_t shadow_base_ptr;             /* Bottom of shadow/unsafe stack   */
  uintptr_t shadow_top_ptr;              /* Top to shadow/unsafe stack      */
#endif

  /* vfork() Support ********************************************************/

#ifdef CONFIG_ARCH_HAVE_VFORK
  FAR sem_t *vfork_rel;                  /* Non-NULL in a vfork() child:    */
                                         /* the suspended parent to release */
                                         /* when this task is torn down.    */
#endif

  /* External Module Support ************************************************/

#ifdef CONFIG_PIC
  FAR struct dspace_s *dspace;           /* Area for .bss and .data         */
#endif

  /* POSIX Semaphore and Message Queue Control Fields ***********************/

  FAR void *waitobj;                     /* Object thread waiting on        */

#ifdef CONFIG_SCHED_EVENTS
  nxevent_mask_t expect;                 /* expected event mask */
  nxevent_flags_t eflags;                /* event wait flags */
#endif

  /* POSIX Signal Control Fields ********************************************/

#ifdef CONFIG_ENABLE_ALL_SIGNALS
  sig_deliver_t sigdeliver;
  sq_queue_t sigpendactionq;             /* List of pending signal actions  */
  sq_queue_t sigpostedq;                 /* List of posted signals          */
#endif /* CONFIG_ENABLE_ALL_SIGNALS*/
#ifndef CONFIG_DISABLE_ALL_SIGNALS
  sigset_t   sigprocmask;                /* Signals that are blocked        */
  sigset_t   sigwaitmask;                /* Waiting for pending signals     */
  sigset_t   sigsavedmask;               /* Mask to restore at syscall exit */
  siginfo_t  *sigunbinfo;                /* Signal info when task unblocked */
#endif /* !CONFIG_DISABLE_ALL_SIGNALS */

  /* CPU load monitoring support ********************************************/

#ifndef CONFIG_SCHED_CPULOAD_NONE
  clock_t ticks;                         /* Number of ticks on this thread  */
#endif

  /* Pre-emption monitor support ********************************************/

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_THREAD >= 0
  clock_t run_max;                       /* Max time thread run             */
  clock_t run_time;                      /* Total time thread run           */
#endif

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_PREEMPTION >= 0
  clock_t preemp_start;                  /* Time when preemption disabled   */
  clock_t preemp_max;                    /* Max time preemption disabled    */
  void   *preemp_caller;                 /* Caller of preemption disabled   */
  void   *preemp_max_caller;             /* Caller of max preemption        */
#endif

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0
  clock_t irqdis_start;                    /* Time IRQ disabled               */
  clock_t irqdis_max;                      /* Max time IRQ disabled           */
  int     irqdis_count;                    /* Nest count of IRQ disabled      */
  void   *irqdis_caller;                   /* Caller of IRQ disable           */
  void   *irqdis_max_caller;               /* Caller of max IRQ disable time  */
#endif

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0
  clock_t busywait_start;                /* Time when thread busywait       */
  clock_t busywait_max;                  /* Max time of busywait            */
  clock_t busywait_total;                /* Total time of busywait          */
  void   *busywait_caller;               /* Caller of busywait              */
  void   *busywait_max_caller;           /* Caller of max busywait          */
#endif

  /* Perf support ***********************************************************/

#ifdef CONFIG_PERF_EVENTS
  FAR struct perf_event_context_s *perf_event_ctx;
  mutex_t perf_event_mutex;
#endif

  /* State save areas *******************************************************/

  /* The form and content of these fields are platform-specific.            */

  struct xcptcontext xcp;                /* Interrupt register save area    */

#if CONFIG_TASK_NAME_SIZE > 0
  char name[CONFIG_TASK_NAME_SIZE + 1];  /* Task name (with NUL terminator) */
#endif

#if CONFIG_SCHED_STACK_RECORD > 0
  FAR void *stackrecord_pc[CONFIG_SCHED_STACK_RECORD];
  FAR void *stackrecord_sp[CONFIG_SCHED_STACK_RECORD];
  FAR void *stackrecord_pc_deepest[CONFIG_SCHED_STACK_RECORD];
  FAR void *stackrecord_sp_deepest[CONFIG_SCHED_STACK_RECORD];
  FAR void *sp_deepest;
  size_t caller_deepest;
  size_t level_deepest;
  size_t level;
#endif
};

/* pthread startup parameters.  This structure is appended to the TCB and
 * fetched with (FAR struct pthread_entry_s *)(tcb + 1).  Pthreads thus
 * share the common struct tcb_s and need no TCB type of their own.
 */

#ifndef CONFIG_DISABLE_PTHREAD
struct pthread_entry_s
{
  /* Task Management Fields *************************************************/

  pthread_trampoline_t trampoline;       /* User-space startup function     */
  pthread_addr_t arg;                    /* Startup argument                */
};
#endif /* !CONFIG_DISABLE_PTHREAD */

/* struct reginfo_s *********************************************************/

/* The structure describes the register name and size.
 *
 * For NuttX GDB python plugin, we also use this information to understand
 * values in tcb context.
 */

struct reginfo_s
{
  const char  name[8];  /* Register name, must follow GDB, normally in lowercase */
  uint8_t     size;     /* Register size in bytes */
  uint8_t     regnum;   /* Remote register number as seen by GDB */
  int16_t     toffset;  /* Register byte offset in context registers. */
                        /* value of REGINFO_OFFSET_INVALID: This register is not provided by NuttX */
  int16_t     goffset;  /* Register byte offset in g/G packet, default to 0 that means register in order. */
  int16_t     coffset;  /* Register byte offset in coredump pr_regs */
};

/* struct tcbinfo_s *********************************************************/

/* The structure save key filed offset of tcb_s while can be used by
 * debuggers to parse the tcb information.
 *
 * Aligned so that g_tcbinfo never lands on an odd address: GDB clears
 * bit 0 of addresses in code sections on Thumb targets, so a debugger
 * looking it up by symbol would read it one byte off.
 */

begin_packed_struct struct aligned_data(8) tcbinfo_s
{
  uint16_t pid_off;                      /* Offset of tcb.pid               */
  uint16_t state_off;                    /* Offset of tcb.task_state        */
  uint16_t pri_off;                      /* Offset of tcb.sched_priority    */
  uint16_t name_off;                     /* Offset of tcb.name              */
  uint16_t stack_off;                    /* Offset of tcb.stack_alloc_ptr   */
  uint16_t stack_size_off;               /* Offset of tcb.adj_stack_size    */
  uint16_t regs_off;                     /* Offset of tcb.regs              */
  uint16_t regs_num;                     /* Num of general regs             */

  /* Offset pointer of xcp.regs, order in GDB org.gnu.gdb.xxx feature.
   * Refer to the link of `reg_off` below for more information.
   *
   * value UINT16_MAX: This register was not provided by NuttX
   */

  begin_packed_struct
  union
  {
    uint8_t                     u[8];
    FAR const struct reginfo_s *reginfo; /* Register information          */
  } u;
} end_packed_struct;

/* This is the callback type used by nxsched_foreach() */

typedef CODE void (*nxsched_foreach_t)(FAR struct tcb_s *tcb, FAR void *arg);

/* This is the callback type used by nxsched_cpu_call() */

#ifndef CONFIG_UP
typedef CODE int (*nxsched_cpu_call_t)(FAR void *arg);

struct cpu_call_cookie_s;
struct cpu_call_data_s
{
  nxsched_cpu_call_t            func;
  FAR void                     *arg;
  FAR struct cpu_call_cookie_s *cookie;
  sq_entry_t                    node[CONFIG_NCPUS];
};

struct cpu_call_delay_data_s
{
  struct cpu_call_data_s call;
  struct hrtimer_s       delay;
  cpu_set_t              cpuset;
};
#endif

#endif /* __ASSEMBLY__ */

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef __ASSEMBLY__
#if defined(__cplusplus)
extern "C"
{
#endif

/* Maximum time with pre-emption disabled or with IRQs disabled. */

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_PREEMPTION >= 0
DECLARE_PER_CPU(clock_t, g_preemp_max);
#endif /* CONFIG_SCHED_CRITMONITOR_MAXTIME_PREEMPTION  >= 0 */

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0
DECLARE_PER_CPU(clock_t, g_irqdis_max);
#endif /* CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 */

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0
DECLARE_PER_CPU(clock_t, g_busywait_max);
DECLARE_PER_CPU(clock_t, g_busywait_total);
#endif /* CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0 */

/* g_running_tasks[] holds a references to the running task for each CPU.
 * It is valid only when up_interrupt_context() returns true.
 */

DECLARE_PER_CPU(FAR struct tcb_s *, g_running_tasks);
#define g_running_task this_cpu_var(g_running_tasks)

/* The ready-to-run queue contains the current task in non-SMP builds. */

DECLARE_PER_CPU_BMP(dq_queue_t, g_readytorun);
#define g_readytorun this_cpu_var_bmp(g_readytorun)

#ifdef CONFIG_SMP
/* In SMP builds, tasks currently assigned to CPUs are held separately from
 * the ready-to-run queue.
 */

DECLARE_PER_CPU_SMP(FAR struct tcb_s *, g_assignedtasks);
#endif

/* Helpers for accessing the current and running tasks. */

#ifdef CONFIG_SMP
#  define current_task(cpu)      (per_cpu_var_smp(g_assignedtasks, cpu))
#else
#  define current_task(cpu)      ((FAR struct tcb_s *)g_readytorun.head)
#endif

#define running_task() \
  (up_interrupt_context() ? g_running_task : this_task())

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

  /* Obtain the TCB which is currently running on this CPU. */

  tcb = current_task(this_cpu());

  /* Enable local interrupts. */

  up_irq_restore(flags);
  return tcb;
}
#endif

extern const struct tcbinfo_s g_tcbinfo;

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: nxsched_has_gid
 *
 * Description:
 *   Return true if the task's group matches 'gid' via the effective GID or
 *   any supplementary group ID.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_USER_IDENTITY
static inline_function bool nxsched_has_gid(FAR struct tcb_s *tcb,
                                            gid_t gid)
{
  FAR struct task_group_s *group = tcb->group;
#if CONFIG_SCHED_NGROUPS > 0
  int i;
#endif

  if (group->tg_egid == gid)
    {
      return true;
    }

#if CONFIG_SCHED_NGROUPS > 0
  for (i = 0; i < group->tg_ngroups; i++)
    {
      if (group->tg_groups[i] == gid)
        {
          return true;
        }
    }
#endif

  return false;
}
#endif

/****************************************************************************
 * Name: nxsched_self
 *
 * Description:
 *   Return the current threads TCB.  Basically, this function just wraps the
 *   head of the ready-to-run list and manages access to the TCB from outside
 *   of the sched/ sub-directory.
 *
 ****************************************************************************/

FAR struct tcb_s *nxsched_self(void);

#ifdef CONFIG_SCHED_CAPABILITIES
#  define nxsched_capable(c) ((nxsched_self()->group->tg_caps & (c)) == (c))
#else
#  define nxsched_capable(c) true
#endif

/****************************************************************************
 * Name: nxsched_foreach
 *
 * Description:
 *   Enumerate over each task and provide the TCB of each task to a user
 *   callback functions.
 *
 *   NOTE:  This function examines the TCB and calls each handler within a
 *   critical section.  However, that critical section is released and
 *   reacquired for each TCB.  When it is released, there may be changes in
 *   tasking.  If the caller requires absolute stability through the
 *   traversal, then the caller should establish the critical section BEFORE
 *   calling this function.
 *
 * Input Parameters:
 *   handler - The function to be called with the TCB of
 *     each task
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsched_foreach(nxsched_foreach_t handler, FAR void *arg);

/****************************************************************************
 * Name: nxsched_get_tcb/nxsched_put_tcb/nxsched_get_tcb_by_index
 *
 * Description:
 *   Given a task ID,
 *   Obtain a valid TCB and increment the corresponding reference count to
 *   prevent it from being released. nxsched_get_tcb and nxsched_put_tcb
 *   must be called in pairs to ensure the proper release of the TCB.
 *
 ****************************************************************************/

FAR struct tcb_s *nxsched_get_tcb(pid_t pid);
FAR struct tcb_s *nxsched_get_tcb_by_index(int index);
void nxsched_put_tcb(FAR struct tcb_s *tcb);

/****************************************************************************
 * Name: nxsched_verify_pid
 *
 * Description:
 *   Given a task ID, this function will check whether the
 *   TCB corresponding to the PID exists.
 *
 ****************************************************************************/

bool nxsched_verify_pid(pid_t pid);

/****************************************************************************
 * Name: nxsched_get_tls
 *
 * Description:
 *   Get the TLS of any task / TCB with no security checks.
 *
 * Input Parameters:
 *   tcb - The TCB to query.
 *
 * Returned Value:
 *   Pointer to the TLS structure.
 *
 ****************************************************************************/

FAR struct tls_info_s *nxsched_get_tls(FAR struct tcb_s *tcb);

/****************************************************************************
 * Name:  nxsched_releasepid
 *
 * Description:
 *   When a task is destroyed, this function must be called to make its
 *   process ID available for reuse.
 *
 ****************************************************************************/

int nxsched_release_tcb(FAR struct tcb_s *tcb, uint8_t ttype);

/* File system helpers ******************************************************/

/* These functions all extract lists from the group structure associated with
 * the currently executing task.
 */

/****************************************************************************
 * Name: nxsched_get_fdlist_from_tcb
 *
 * Description:
 *   Return a pointer to the file descriptor list from task context.
 *
 * Input Parameters:
 *   tcb - Address of the new task's TCB
 *
 * Returned Value:
 *   A pointer to the errno.
 *
 * Assumptions:
 *
 ****************************************************************************/

FAR struct fdlist *nxsched_get_fdlist_from_tcb(FAR struct tcb_s *tcb);

/****************************************************************************
 * Name: nxsched_get_fdlist
 *
 * Description:
 *   Return a pointer to the file descriptor list for this thread.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   A pointer to the file descriptor list.
 *
 * Assumptions:
 *
 ****************************************************************************/

FAR struct fdlist *nxsched_get_fdlist(void);

/****************************************************************************
 * Name: nxtask_init
 *
 * Description:
 *   This function initializes a Task Control Block (TCB) in preparation for
 *   starting a new thread.  It performs a subset of the functionality of
 *   task_create()
 *
 *   Unlike task_create():
 *     1. Allocate the TCB.  The pre-allocated TCB is passed in argv.
 *     2. Allocate the stack.  The pre-allocated stack is passed in argv.
 *     3. Activate the task. This must be done by calling nxtask_activate().
 *
 *   Certain fields of the pre-allocated TCB may be set to change the
 *   nature of the created task.  For example:
 *
 *     - Task type may be set in the TCB flags to create kernel thread
 *
 * Input Parameters:
 *   tcb        - Address of the new task's TCB
 *   name       - Name of the new task (not used)
 *   priority   - Priority of the new task
 *   stack      - Start of the pre-allocated stack
 *   stack_size - Size (in bytes) of the stack allocated
 *   entry      - Application start point of the new task
 *   argv       - A pointer to an array of input parameters.  The array
 *                should be terminated with a NULL argv[] value. If no
 *                parameters are required, argv may be NULL.
 *   envp       - A pointer to the program's environment, envp may be NULL
 *
 * Returned Value:
 *   OK on success; negative error value on failure appropriately.  (See
 *   nxtask_setup_scheduler() for possible failure conditions).  On failure,
 *   the caller is responsible for freeing the stack memory and for calling
 *   nxsched_release_tcb() to free the TCB (which could be in most any
 *   state).
 *
 ****************************************************************************/

int nxtask_init(FAR struct tcb_s *tcb, const char *name, int priority,
                FAR void *stack, uint32_t stack_size, main_t entry,
                FAR char * const argv[], FAR char * const envp[],
                FAR const posix_spawn_file_actions_t *actions);

/****************************************************************************
 * Name: nxtask_init_with_heapsize
 *
 * Description:
 *   This function is identical to nxtask_init() except that the initial
 *   size of the task's private heap is specified.
 *
 * Input Parameters:
 *   heapsize - Size of the task's private heap, or 0 for the default
 *
 * Returned Value:
 *   See nxtask_init().
 *
 ****************************************************************************/

int nxtask_init_with_heapsize(FAR struct tcb_s *tcb, const char *name,
                              int priority, FAR void *stack,
                              uint32_t stack_size, main_t entry,
                              FAR char * const argv[],
                              FAR char * const envp[],
                              FAR const posix_spawn_file_actions_t *actions,
                              size_t heapsize);

/****************************************************************************
 * Name: nxtask_uninit
 *
 * Description:
 *   Undo all operations on a TCB performed by task_init() and release the
 *   TCB by calling kmm_free().  This is intended primarily to support
 *   error recovery operations after a successful call to task_init() such
 *   was when a subsequent call to task_activate fails.
 *
 *   Caution:  Freeing of the TCB itself might be an unexpected side-effect.
 *
 * Input Parameters:
 *   tcb - Address of the TCB initialized by task_init()
 *
 * Returned Value:
 *   OK on success; negative error value on failure appropriately.
 *
 ****************************************************************************/

void nxtask_uninit(FAR struct tcb_s *tcb);

/****************************************************************************
 * Name: nxtask_create
 *
 * Description:
 *   This function creates and activates a new user task with a specified
 *   priority and returns its system-assigned ID.
 *
 *   The entry address entry is the address of the "main" function of the
 *   task.  This function will be called once the C environment has been
 *   set up.  The specified function will be called with four arguments.
 *   Should the specified routine return, a call to exit() will
 *   automatically be made.
 *
 *   Note that four (and only four) arguments must be passed for the spawned
 *   functions.
 *
 *   nxtask_create() is identical to the function task_create(), differing
 *   only in its return value:  This function does not modify the errno
 *   variable.  This is a non-standard, internal OS function and is not
 *   intended for use by application logic.  Applications should use
 *   task_create().
 *
 * Input Parameters:
 *   name       - Name of the new task
 *   priority   - Priority of the new task
 *   stack_size - size (in bytes) of the stack needed
 *   entry      - Entry point of a new task
 *   arg        - A pointer to an array of input parameters.  The array
 *                should be terminated with a NULL argv[] value. If no
 *                parameters are required, argv may be NULL.
 *   envp       - A pointer to an array of environment strings. Terminated
 *                with a NULL entry.
 *
 * Returned Value:
 *   Returns the positive, non-zero process ID of the new task or a negated
 *   errno value to indicate the nature of any failure.  If memory is
 *   insufficient or the task cannot be created -ENOMEM will be returned.
 *
 ****************************************************************************/

int nxtask_create(FAR const char *name, int priority,
                  FAR void *stack_addr, int stack_size, main_t entry,
                  FAR char * const argv[], FAR char * const envp[]);

/****************************************************************************
 * Name: nxtask_delete
 *
 * Description:
 *   This function causes a specified task to cease to exist.  Its stack and
 *   TCB will be deallocated.
 *
 *   The logic in this function only deletes non-running tasks.  If the
 *   'pid' parameter refers to the currently running task, then processing
 *   is redirected to exit(). This can only happen if a task calls
 *   nxtask_delete() in order to delete itself.
 *
 *   This function obeys the semantics of pthread cancellation:  task
 *   deletion is deferred if cancellation is disabled or if deferred
 *   cancellation is supported (with cancellation points enabled).
 *
 * Input Parameters:
 *   pid - The task ID of the task to delete.  A pid of zero
 *         signifies the calling task.
 *
 * Returned Value:
 *   OK on success; or negated errno on failure
 *
 ****************************************************************************/

int nxtask_delete(pid_t pid);

/****************************************************************************
 * Name: nxtask_activate
 *
 * Description:
 *   This function activates tasks initialized by nxtask_setup_scheduler().
 *   Without activation, a task is ineligible for execution by the
 *   scheduler.
 *
 * Input Parameters:
 *   tcb - The TCB for the task (same as the nxtask_init argument).
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxtask_activate(FAR struct tcb_s *tcb);

/****************************************************************************
 * Name: nxtask_startup
 *
 * Description:
 *   This function is the user-space, task startup function.  It is called
 *   from up_task_start() in user-mode.
 *
 * Input Parameters:
 *   entrypt - The user-space address of the task entry point
 *   argc and argv - Standard arguments for the task entry point
 *
 * Returned Value:
 *   None.  This function does not return.
 *
 ****************************************************************************/

#ifndef CONFIG_BUILD_KERNEL
void nxtask_startup(main_t entrypt, int argc, FAR char *argv[]);
#endif

/****************************************************************************
 * Internal support for the two cloning primitives, vfork() and fork().  The
 * sequence below is common to both, and `vfork' says which one was called:
 *
 *   vfork()  the child shares the parent's memory and the parent is
 *            suspended until the child _exit()s or exec()s.
 *   fork()   the child gets its own copy of the parent's memory at the same
 *            virtual addresses, and both run.
 *
 * 1) User code calls vfork() or fork().  Both are libc wrappers around
 *    up_fork(), which is provided in architecture-specific code.
 * 2) The architecture-specific code snapshots the caller's registers and
 *    calls nxtask_setup_fork().
 * 3) nxtask_setup_fork() allocates and configures the child task's TCB.
 *    This consists of:
 *    - Allocation of the child task's TCB.
 *    - Initialization of file descriptors and streams
 *    - Configuration of environment variables
 *    - Establishing the child's address environment:  joined to the parent's
 *      for vfork(), duplicated from it for fork()
 *    - Allocating the stack, or inheriting the parent's for fork()
 *    - Setup the input parameters for the task.
 *    - Initialization of the TCB (including call to up_initial_state())
 * 4) The architecture-specific code provides any additional operating
 *    context:
 *    - Initialize special values in any CPU registers that were not
 *      already configured by up_initial_state()
 *    - Relocate the copied stack, unless the child shares the parent's
 * 5) It then calls nxtask_start_fork(), which for vfork() additionally
 *    suspends the caller.
 * 6) nxtask_start_fork() then executes the child thread.
 *
 * nxtask_abort_fork() may be called if an error occurs between
 * steps 3 and 6.
 *
 ****************************************************************************/

FAR struct tcb_s *nxtask_setup_fork(start_t retaddr, bool vfork);
pid_t nxtask_start_fork(FAR struct tcb_s *child, bool vfork);
void nxtask_abort_fork(FAR struct tcb_s *child, int errcode);

/****************************************************************************
 * Name: nxtask_argvstr
 *
 * Description:
 *   Safely read the contents of a task's argument vector, into a a safe
 *   buffer. Function skips the process's name.
 *
 * Input Parameters:
 *   tcb  - tcb of the task.
 *   args - Output buffer for the argument vector.
 *   size - Size of the buffer.
 *
 * Returned Value:
 *   The actual string length that was written.
 *
 ****************************************************************************/

size_t nxtask_argvstr(FAR struct tcb_s *tcb, FAR char *args, size_t size);

/****************************************************************************
 * Name: nxtask_namepool_record
 *
 * Description:
 *   Record a task name into the namepool cache buffer. This function caches
 *   the task name so it can be retrieved later even after the task
 *   terminates. Useful for tracing and debugging to maintain task name
 *   history.
 *
 * Input Parameters:
 *   pid  - Process ID of the task
 *   name - Task name string to cache
 *
 * Returned Value:
 *   None
 *
 *
 ****************************************************************************/

void nxtask_namepool_record(pid_t pid, FAR const char *name);

/****************************************************************************
 * Name: nxtask_namepool_get
 *
 * Description:
 *   Get the task name for a given PID. First checks the active task
 *   control block, then falls back to the cached namepool buffer if the
 *   task has already terminated. Returns "<noname>" if the name cannot
 *   be found.
 *
 * Input Parameters:
 *   pid - Process ID of the task
 *   buf - Buffer to hold the task name
 *   len - Length of the buffer
 *
 * Returned Value:
 *   None. The buffer will contain the task name or "<noname>" if not found.
 *
 *
 ****************************************************************************/

void nxtask_namepool_get(pid_t pid, FAR char *buf, size_t len);

/****************************************************************************
 * Name: nxtask_namepool_foreach
 *
 * Description:
 *   Iterate over all cached task names in the namepool and call the
 *   provided handler function for each valid entry. Useful for dumping
 *   or analyzing the history of tasks that have run on the system.
 *
 * Input Parameters:
 *   handler - Callback function to invoke for each cached task name.
 *             The function receives the PID, task name, and user argument.
 *   arg     - User argument passed to the handler callback
 *
 * Returned Value:
 *   None
 *
 *
 ****************************************************************************/

void nxtask_namepool_foreach(nxtask_namepool_handler_t handler,
                            FAR void *arg);

/****************************************************************************
 * Name: nxsched_get_param
 *
 * Description:
 *   This function gets the scheduling priority of the task specified by
 *   pid.  It is identical in function, differing only in its return value:
 *   This function does not modify the errno variable.
 *
 *   This is a non-standard, internal OS function and is not intended for
 *   use by application logic.  Applications should use the standard
 *   sched_getparam().
 *
 * Input Parameters:
 *   pid - the task ID of the task.  If pid is zero, the priority
 *     of the calling task is returned.
 *   param - A structure whose member sched_priority is the integer
 *     priority.  The task's priority is copied to the sched_priority
 *     element of this structure.
 *
 * Returned Value:
 *   0 (OK) if successful, otherwise a negated errno value is returned to
 *   indicate the nature of the failure..
 *
 *   This function can fail if param is null (EINVAL) or if pid does
 *   not correspond to any task (ESRCH).
 *
 ****************************************************************************/

int nxsched_get_param(pid_t pid, FAR struct sched_param *);

/****************************************************************************
 * Name:  nxsched_set_param
 *
 * Description:
 *   This function sets the priority of a specified task.  It is identical
 *   to the function sched_setparam(), differing only in its return value:
 *   This function does not modify the errno variable.
 *
 *   NOTE: Setting a task's priority to the same value has a similar effect
 *   to sched_yield() -- The task will be moved to  after all other tasks
 *   with the same priority.
 *
 *   This is a non-standard, internal OS function and is not intended for
 *   use by application logic.  Applications should use the standard
 *   sched_setparam().
 *
 * Input Parameters:
 *   pid - the task ID of the task to reprioritize.  If pid is zero, the
 *      priority of the calling task is changed.
 *   param - A structure whose member sched_priority is the integer priority.
 *      The range of valid priority numbers is from SCHED_PRIORITY_MIN
 *      through SCHED_PRIORITY_MAX.
 *
 * Returned Value:
 *   0 (OK) if successful, otherwise a negated errno value is returned to
 *   indicate the nature of the failure..
 *
 *   EINVAL The parameter 'param' is invalid or does not make sense for the
 *          current scheduling policy.
 *   EPERM  The calling task does not have appropriate privileges.
 *   ESRCH  The task whose ID is pid could not be found.
 *
 ****************************************************************************/

int nxsched_set_param(pid_t pid, FAR const struct sched_param *);

/****************************************************************************
 * Name: nxsched_get_scheduler
 *
 * Description:
 *   sched_getscheduler() returns the scheduling policy currently
 *   applied to the task identified by pid.  If pid equals zero, the
 *   policy of the calling task will be retrieved.
 *
 *   This functions is identical to the function sched_getscheduler(),
 *   differing only in its return value:  This function does not modify
 *   the errno variable.
 *
 *   This is a non-standard, internal OS function and is not intended for
 *   use by application logic.  Applications should use the standard
 *   sched_getscheduler().
 *
 * Input Parameters:
 *   pid - the task ID of the task to query.  If pid is zero, the
 *     calling task is queried.
 *
 * Returned Value:
 *    On success, sched_getscheduler() returns the policy for the task
 *    (either SCHED_FIFO or SCHED_RR).  On error,  a negated errno value
 *    returned:
 *
 *      ESRCH  The task whose ID is pid could not be found.
 *
 ****************************************************************************/

int nxsched_get_scheduler(pid_t pid);

/****************************************************************************
 * Name: nxsched_set_scheduler
 *
 * Description:
 *   nxsched_set_scheduler() sets both the scheduling policy and the priority
 *   for the task identified by pid. If pid equals zero, the scheduler of
 *   the calling task will be set.  The parameter 'param' holds the priority
 *   of the thread under the new policy.
 *
 *   nxsched_set_scheduler() is identical to the function sched_getparam(),
 *   differing only in its return value:  This function does not modify the
 *    errno variable.
 *
 *   This is a non-standard, internal OS function and is not intended for
 *   use by application logic.  Applications should use the standard
 *   sched_getparam().
 *
 * Input Parameters:
 *   pid - the task ID of the task to modify.  If pid is zero, the calling
 *      task is modified.
 *   policy - Scheduling policy requested (either SCHED_FIFO or SCHED_RR)
 *   param - A structure whose member sched_priority is the new priority.
 *      The range of valid priority numbers is from SCHED_PRIORITY_MIN
 *      through SCHED_PRIORITY_MAX.
 *
 * Returned Value:
 *   On success, nxsched_set_scheduler() returns OK (zero).  On error, a
 *   negated errno value is returned:
 *
 *   EINVAL The scheduling policy is not one of the recognized policies.
 *   ESRCH  The task whose ID is pid could not be found.
 *
 ****************************************************************************/

int nxsched_set_scheduler(pid_t pid, int policy,
                          FAR const struct sched_param *);

/****************************************************************************
 * Name: nxsched_get_affinity
 *
 * Description:
 *   nxsched_get_affinity() writes the affinity mask of the thread whose ID
 *   is pid into the cpu_set_t pointed to by mask.  The  cpusetsize
 *   argument specifies the size (in bytes) of mask.  If pid is zero, then
 *   the mask of the calling thread is returned.
 *
 *   nxsched_get_affinity() is identical to the function sched_getaffinity(),
 *   differing only in its return value:  This function does not modify the
 *   errno variable.
 *
 *   This is a non-standard, internal OS function and is not intended for
 *   use by application logic.  Applications should use the standard
 *   sched_getparam().
 *
 * Input Parameters:
 *   pid        - The ID of thread whose affinity set will be retrieved.
 *   cpusetsize - Size of mask.  MUST be sizeofcpu_set_t().
 *   mask       - The location to return the thread's new affinity set.
 *
 * Returned Value:
 *   Zero (OK) if successful.  Otherwise, a negated errno value is returned:
 *
 *     ESRCH  The task whose ID is pid could not be found.
 *
 ****************************************************************************/

#ifdef CONFIG_SMP
int nxsched_get_affinity(pid_t pid, size_t cpusetsize, FAR cpu_set_t *mask);
#endif

/****************************************************************************
 * Name: nxsched_set_affinity
 *
 * Description:
 *   sched_setaffinity() sets the CPU affinity mask of the thread whose ID
 *   is pid to the value specified by mask.  If pid is zero, then the
 *   calling thread is used.  The argument cpusetsize is the length (i
 *   bytes) of the data pointed to by mask.  Normally this argument would
 *   be specified as sizeof(cpu_set_t).
 *
 *   If the thread specified by pid is not currently running on one of the
 *   CPUs specified in mask, then that thread is migrated to one of the
 *   CPUs specified in mask.
 *
 *   nxsched_set_affinity() is identical to the function sched_setparam(),
 *   differing only in its return value:  This function does not modify
 *   the errno variable.  This is a non-standard, internal OS function and
 *   is not intended for use by application logic.  Applications should
 *   use the standard sched_setparam().
 *
 * Input Parameters:
 *   pid        - The ID of thread whose affinity set will be modified.
 *   cpusetsize - Size of mask.  MUST be sizeofcpu_set_t().
 *   mask       - The location to return the thread's new affinity set.
 *
 * Returned Value:
 *   Zero (OK) if successful.  Otherwise, a negated errno value is returned:
 *
 *     ESRCH  The task whose ID is pid could not be found.
 *
 ****************************************************************************/

#ifdef CONFIG_SMP
int nxsched_set_affinity(pid_t pid, size_t cpusetsize,
                         FAR const cpu_set_t *mask);
#endif

/****************************************************************************
 * Name: nxsched_get_stackinfo
 *
 * Description:
 *   Report information about a thread's stack allocation.
 *
 * Input Parameters:
 *   pid       - Identifies the thread to query.  Zero is interpreted as the
 *               the calling thread, -1 is interpreted as the calling task.
 *   stackinfo - User-provided location to return the stack information.
 *
 * Returned Value:
 *   Zero (OK) if successful.  Otherwise, a negated errno value is returned.
 *
 *     -ENOENT  Returned if pid does not refer to an active task
 *     -EACCES  The calling thread does not have privileges to access the
 *              stack of the thread associated with the pid.
 *
 ****************************************************************************/

int nxsched_get_stackinfo(pid_t pid, FAR struct stackinfo_s *stackinfo);

/****************************************************************************
 * Name: nxsched_get_stateinfo
 *
 * Description:
 *   Report information about a thread's state
 *
 * Input Parameters:
 *   tcb    - The TCB for the task (same as the nxtask_init argument).
 *   state  - User-provided location to return the state information.
 *   length - The size of the state
 *
 ****************************************************************************/

void nxsched_get_stateinfo(FAR struct tcb_s *tcb, FAR char *state,
                           size_t length);

/****************************************************************************
 * Name: nxsched_waitpid
 *
 * Description:
 *   This functions will obtain status information pertaining to one
 *   of the caller's child processes. This function will suspend
 *   execution of the calling thread until status information for one of the
 *   terminated child processes of the calling process is available, or until
 *   delivery of a signal whose action is either to execute a signal-catching
 *   function or to terminate the process. If more than one thread is
 *   suspended in nxsched_waitpid() awaiting termination of the same process,
 *   exactly one thread will return the process status at the time of the
 *   target process termination. If status information is available prior to
 *   the call to nxsched_waitpid(), return will be immediate.
 *
 * Input Parameters:
 *   pid - The task ID of the thread to waid for
 *   stat_loc - The location to return the exit status
 *   options - Modifiable behavior, see sys/wait.h.
 *
 * Returned Value:
 *   If nxsched_waitpid() returns because the status of a child process is
 *   available, it will return a value equal to the process ID of the child
 *   process for which status is reported.
 *
 *   If nxsched_waitpid() returns due to the delivery of a signal to the
 *   calling process, -1 will be returned and errno set to EINTR.
 *
 *   If nxsched_waitpid() was invoked with WNOHANG set in options, it has
 *   at least one child process specified by pid for which status is not
 *   available, and status is not available for any process specified by
 *   pid, 0 is returned.
 *
 *   Otherwise, (pid_t)-1 will be returned, and errno set to indicate the
 *   error:
 *
 *   ECHILD - The process specified by pid does not exist or is not a child
 *            of the calling process, or the process group specified by pid
 *            does not exist does not have any member process that is a child
 *            of the calling process.
 *   EINTR - The function was interrupted by a signal. The value of the
 *           location pointed to by stat_loc is undefined.
 *   EINVAL - The options argument is not valid.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_WAITPID
pid_t nxsched_waitpid(pid_t pid, FAR int *stat_loc, int options);
#endif

/****************************************************************************
 * Name: nxsched_gettid
 *
 * Description:
 *   Get the thread ID of the currently executing thread.
 *
 * Input parameters:
 *   None
 *
 * Returned Value:
 *   On success, returns the thread ID of the calling process.
 *
 ****************************************************************************/

pid_t nxsched_gettid(void);

/****************************************************************************
 * Name: nxsched_getpid
 *
 * Description:
 *   Get the Process ID of the currently executing task.
 *
 * Input parameters:
 *   None
 *
 * Returned Value:
 *   Normally when called from user applications, nxsched_getpid() will
 *   return the Process ID of the currently executing task. that is,
 *   the main task for the task groups. There is no specification for
 *   any errors returned from nxsched_getpid().
 *
 ****************************************************************************/

static inline_function pid_t nxsched_getpid(void)
{
  FAR struct tcb_s *rtcb;
  pid_t ret = IDLE_PROCESS_ID;

  /* Get the TCB at the head of the ready-to-run task list.  That
   * will usually be the currently executing task.  There is are two
   * exceptions to this:
   *
   * Early in the start-up sequence, the ready-to-run list may be
   * empty!  In this case, of course, the CPU0 start-up/IDLE thread with
   * pid == 0 must be running, and
   */

  rtcb = this_task();
  if (rtcb != NULL && rtcb->group != NULL)
    {
      /* Yes.. Return the Process ID */

      ret = rtcb->group->tg_pid;
    }

  return ret;
}

/****************************************************************************
 * Name: nxsched_getppid
 *
 * Description:
 *   Get the parent task ID of the currently executing task.
 *
 * Input parameters:
 *   None
 *
 * Returned Value:
 *   Normally when called from user applications, nxsched_getppid() will
 *   return the parent task ID of the currently executing task, that is,
 *   the task at the head of the ready-to-run list.
 *   There is no specification for any errors returned from
 *   nxsched_getppid().
 *
 *   nxsched_getppid(), however, may be called from within the OS in some
 *   cases. There are certain situations during context switching when the
 *   OS data structures are in flux and where the current task at the head
 *   of the ready-to-run task list is not actually running.
 *   In that case, nxsched_getppid() will return the error: -ESRCH
 *
 ****************************************************************************/

pid_t nxsched_getppid(void);

/****************************************************************************
 * Name: nxsched_collect_deadlock
 *
 * Description:
 *   Find mutex deadlocks and collect the IDs of participating threads.
 *
 * Input parameters:
 *   pid   - The array to store deadlocked thread IDs.
 *   count - The maximum number of thread IDs to store.
 *
 * Returned Value:
 *   The number of thread IDs stored in pid.  A return value equal to count
 *   may indicate that the result was truncated.
 *
 ****************************************************************************/

size_t nxsched_collect_deadlock(FAR pid_t *pid, size_t count);

/****************************************************************************
 * Name: nxsched_dumponexit
 *
 * Description:
 *   Dump the state of all tasks whenever on task exits.  This is debug
 *   instrumentation that was added to check file-related reference counting
 *   but could be useful again sometime in the future.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_DUMP_ON_EXIT
void nxsched_dumponexit(void);
#else
#  define nxsched_dumponexit()
#endif /* CONFIG_SCHED_DUMP_ON_EXIT */

#ifndef CONFIG_UP
/****************************************************************************
 * Name: nxsched_cpu_call_handler
 *
 * Description:
 *   SMP function call handler
 *
 * Input Parameters:
 *   irq     - Interrupt id
 *   context - Regs context before irq
 *   arg     - Interrupt arg
 *
 * Returned Value:
 *   Result
 *
 ****************************************************************************/

int nxsched_cpu_call_handler(int irq, FAR void *context,
                             FAR void *arg);

/****************************************************************************
 * Name: nxsched_cpu_call_init
 *
 * Description:
 *   Init call_data
 *
 * Input Parameters:
 *   data - Call data
 *   func - Function
 *   arg  - Function args
 *
 * Returned Value:
 *   Result
 *
 ****************************************************************************/

void nxsched_cpu_call_init(FAR struct cpu_call_data_s *data,
                           nxsched_cpu_call_t func, FAR void *arg);

/****************************************************************************
 * Name: nxsched_cpu_call_delay_init
 *
 * Description:
 *   Init call_data
 *
 * Input Parameters:
 *   data  - Call data
 *   func  - Function
 *   arg   - Function args
 *
 * Returned Value:
 *   Result
 *
 ****************************************************************************/

static inline_function
void nxsched_cpu_call_delay_init(FAR struct cpu_call_delay_data_s *data,
                                 nxsched_cpu_call_t func, FAR void *arg)
{
  nxsched_cpu_call_init(&data->call, func, arg);
  hrtimer_init(&data->delay);
  CPU_ZERO(&data->cpuset);
}

/****************************************************************************
 * Name: nxsched_cpu_call_single
 *
 * Description:
 *   Call function on single processor, wait function callback
 *
 * Input Parameters:
 *   cpuid - Target cpu id
 *   func  - Function
 *   arg   - Function args
 *
 * Returned Value:
 *   Result
 *
 ****************************************************************************/

int nxsched_cpu_call_single(int cpuid, nxsched_cpu_call_t func,
                            FAR void *arg);

/****************************************************************************
 * Name: nxsched_cpu_call
 *
 * Description:
 *   Call function on multi processors, wait function callback
 *
 * Input Parameters:
 *   cpuset - Target cpuset
 *   func   - Function
 *   arg    - Function args
 *
 * Returned Value:
 *   Result
 *
 ****************************************************************************/

int nxsched_cpu_call(cpu_set_t cpuset, nxsched_cpu_call_t func,
                     FAR void *arg);

/****************************************************************************
 * Name: nxsched_cpu_call_single_async
 *
 * Description:
 *   Call function on single processor async
 *
 * Input Parameters:
 *   cpuset - Target cpuset
 *   data   - Call data
 *
 * Returned Value:
 *   Result
 *
 ****************************************************************************/

int nxsched_cpu_call_single_async(int cpuid,
                                  FAR struct cpu_call_data_s *data);

/****************************************************************************
 * Name: nxsched_cpu_call_single_delay
 *
 * Description:
 *   Call function on single processor async after ticks delay
 *
 * Input Parameters:
 *   cpuset - Target cpuset
 *   delay  - Delay ticks
 *   data   - Call data
 *
 * Returned Value:
 *   Result
 *
 ****************************************************************************/

int nxsched_cpu_call_single_delay(int cpuid, clock_t delay,
                                  FAR struct cpu_call_delay_data_s *data);

/****************************************************************************
 * Name: nxsched_cpu_call_async
 *
 * Description:
 *   Call function on multi processors async
 *
 * Input Parameters:
 *   cpuset - Target cpuset
 *   data   - Call data
 *
 * Returned Value:
 *   Result
 *
 ****************************************************************************/

int nxsched_cpu_call_async(cpu_set_t cpuset,
                           FAR struct cpu_call_data_s *data);

/****************************************************************************
 * Name: nxsched_cpu_call_delay
 *
 * Description:
 *   Call function on multi processors async after ticks delay
 *
 * Input Parameters:
 *   cpuset - Target cpuset
 *   delay  - Delay ticks
 *   data   - Call data
 *
 * Returned Value:
 *   Result
 *
 ****************************************************************************/

int nxsched_cpu_call_delay(cpu_set_t cpuset, clock_t delay,
                           FAR struct cpu_call_delay_data_s *data);

#endif

/****************************************************************************
 * Name: nxsched_ticksleep
 *
 * Description:
 *   The nxsched_ticksleep() function will cause the calling thread to be
 *   suspended from execution for the specified number of system ticks.
 *
 *   It can only be resumed through scheduler operations.
 *
 * Input Parameters:
 *   ticks - The number of system ticks to sleep.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsched_ticksleep(clock_t ticks);

/****************************************************************************
 * Name: nxsched_usleep
 *
 * Description:
 *   The nxsched_usleep() function will cause the calling thread to be
 *   suspended from execution for the specified number of microseconds.
 *
 *   It can only be resumed through scheduler.
 *
 * Input Parameters:
 *   usec - The number of microseconds to sleep.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsched_usleep(useconds_t usec);

/****************************************************************************
 * Name: nxsched_msleep
 *
 * Description:
 *   The nxsched_msleep() function will cause the calling thread to be
 *   suspended from execution for the specified number of milliseconds.
 *
 *   It can only be resumed through scheduler.
 *
 * Input Parameters:
 *   msec - The number of milliseconds to sleep.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsched_msleep(unsigned int msec);

/****************************************************************************
 * Name: nxsched_sleep
 *
 * Description:
 *   The nxsched_sleep() function will cause the calling thread to be
 *   suspended from execution for the specified number of seconds.
 *
 *   It can only be resumed through scheduler.
 *
 * Input Parameters:
 *   sec - The number of seconds to sleep.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsched_sleep(unsigned int sec);

/****************************************************************************
 * Name: nxsched_nanosleep
 *
 * Description:
 *   Internal nanosleep implementation used by the scheduler. This function
 *   converts the requested sleep interval into system ticks, performs a
 *   tick-based blocking sleep, and optionally returns the remaining time if
 *   the sleep is interrupted by a signal.
 *
 * Input Parameters:
 *   rqtp - Requested sleep interval (may be NULL)
 *   rmtp - If the rmtp argument is non-NULL, the timespec structure
 *          referenced by it is updated to contain the amount of time
 *          remaining.
 *
 * Returned Value:
 *   Returns OK (0) on success.  Returns -EINVAL for an invalid timespec
 *   argument and -EAGAIN for a zero-length timeout, as required by POSIX.
 *
 ****************************************************************************/

int nxsched_nanosleep(FAR const struct timespec *rqtp,
                      FAR struct timespec *rmtp);

#if defined(__cplusplus)
}
#endif
#endif /* __ASSEMBLY__ */

#endif /* __INCLUDE_NUTTX_SCHED_H */
