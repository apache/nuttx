/****************************************************************************
 * drivers/note/notesnap_driver.c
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

#include <assert.h>
#include <nuttx/atomic.h>
#include <nuttx/note/note_driver.h>
#include <nuttx/panic_notifier.h>
#include <nuttx/sched_note.h>
#include <sched/sched.h>
#include <sys/param.h>

#include "note_driver.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct notesnap_chunk_s
{
  uint8_t type;
#ifdef CONFIG_SMP
  uint8_t cpu;
#endif
  pid_t pid;
  clock_t count;
  uintptr_t args;
};

struct notesnap_s
{
  struct note_driver_s driver;
  struct notifier_block nb;
  atomic_t index;
  atomic_t dumping;
  struct notesnap_chunk_s buffer[CONFIG_DRIVERS_NOTESNAP_NBUFFERS];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void notesnap_start(FAR struct note_driver_s *drv,
                           FAR struct tcb_s *tcb);
static void notesnap_stop(FAR struct note_driver_s *drv,
                          FAR struct tcb_s *tcb);
static void notesnap_taskname(FAR struct note_driver_s *drv,
                              FAR struct tcb_s *tcb);
#ifdef CONFIG_SCHED_INSTRUMENTATION_SWITCH
static void notesnap_suspend(FAR struct note_driver_s *drv,
                             FAR struct tcb_s *tcb);
static void notesnap_resume(FAR struct note_driver_s *drv,
                            FAR struct tcb_s *tcb);
static void notesnap_ready(FAR struct note_driver_s *drv,
                           FAR struct tcb_s *tcb, uint8_t state);
#endif
#ifdef CONFIG_SMP
static void notesnap_cpu_start(FAR struct note_driver_s *drv,
                               FAR struct tcb_s *tcb, int cpu);
static void notesnap_cpu_started(FAR struct note_driver_s *drv,
                                 FAR struct tcb_s *tcb);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_PREEMPTION
static void notesnap_preemption(FAR struct note_driver_s *drv,
                                FAR struct tcb_s *tcb, bool locked);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
static void notesnap_csection(FAR struct note_driver_s *drv,
                              FAR struct tcb_s *tcb, bool enter);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_SPINLOCKS
static void notesnap_spinlock(FAR struct note_driver_s *drv,
                              FAR struct tcb_s *tcb,
                              FAR volatile void *spinlock, int type);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
static void notesnap_syscall_enter(FAR struct note_driver_s *drv, int nr,
                                   int argc, FAR va_list *ap);
static void notesnap_syscall_leave(FAR struct note_driver_s *drv, int nr,
                                   uintptr_t result);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
static void notesnap_irqhandler(FAR struct note_driver_s *drv, int irq,
                                FAR void *handler, bool enter);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_WDOG
static void notesnap_wdog(FAR struct note_driver_s *drv, uint8_t event,
                          FAR void *handler, FAR const void *arg);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_WQUEUE
static void notesnap_wqueue(FAR struct note_driver_s *drv, uint8_t event,
                            FAR void *worker, FAR const void *arg);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_HEAP
static void notesnap_heap(FAR struct note_driver_s *drv, uint8_t event,
                          FAR void *heap, FAR void *mem, size_t size,
                          size_t curused);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct note_driver_ops_s g_notesnap_ops =
{
  NULL,
  notesnap_start,
  notesnap_stop,
  notesnap_taskname,
#ifdef CONFIG_SCHED_INSTRUMENTATION_SWITCH
  notesnap_suspend,
  notesnap_resume,
  notesnap_ready,
#endif
#ifdef CONFIG_SMP
  notesnap_cpu_start,
  notesnap_cpu_started,
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_PREEMPTION
  notesnap_preemption,
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
  notesnap_csection,
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_SPINLOCKS
  notesnap_spinlock,
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
  notesnap_syscall_enter,
  notesnap_syscall_leave,
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
  notesnap_irqhandler,
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_WDOG
  notesnap_wdog,
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_WQUEUE
  notesnap_wqueue,
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_HEAP
  notesnap_heap,
#endif
};

static FAR const char *g_notesnap_type[] =
{
  "NOTE_ALL",
  "NOTE_START",
  "NOTE_STOP",
  "NOTE_SUSPEND",
  "NOTE_RESUME",
  "NOTE_READY",
  "NOTE_TASKNAME",
  "NOTE_CPU_START",
  "NOTE_CPU_STARTED",
  "NOTE_PREEMPT_LOCK",
  "NOTE_PREEMPT_UNLOCK",
  "NOTE_CSECTION_ENTER",
  "NOTE_CSECTION_LEAVE",
  "NOTE_SPINLOCK_LOCK",
  "NOTE_SPINLOCK_LOCKED",
  "NOTE_SPINLOCK_UNLOCK",
  "NOTE_SPINLOCK_ABORT",
  "NOTE_SYSCALL_ENTER",
  "NOTE_SYSCALL_LEAVE",
  "NOTE_IRQ_ENTER",
  "NOTE_IRQ_LEAVE",
  "NOTE_WDOG_START",
  "NOTE_WDOG_CANCEL",
  "NOTE_WDOG_ENTER",
  "NOTE_WDOG_LEAVE",
  "NOTE_WQUEUE_START",
  "NOTE_WQUEUE_CANCEL",
  "NOTE_WQUEUE_ENTER",
  "NOTE_WQUEUE_LEAVE",
  "NOTE_HEAP_ADD",
  "NOTE_HEAP_REMOVE",
  "NOTE_HEAP_ALLOC",
  "NOTE_HEAP_FREE",
  "NOTE_DUMP_PRINTF",
  "NOTE_DUMP_BEGIN",
  "NOTE_DUMP_END",
  "NOTE_DUMP_MARK",
  "NOTE_DUMP_BINARY",
  "NOTE_DUMP_COUNTER",
  "NOTE_DUMP_THREADTIME",
  "NOTE_DUMP_ASYNC_BEGIN",
  "NOTE_DUMP_ASYNC_END",
};

static_assert(
  nitems(g_notesnap_type) == NOTE_TYPE_LAST,
  "g_notesnap_type size mismatch"
);

/****************************************************************************
 * Public Data
 ****************************************************************************/

DEFINE_PER_CPU_BMP(struct notesnap_s, g_notesnap) =
{
  {
#ifdef CONFIG_SCHED_INSTRUMENTATION_FILTER
    "snap",
    {
      {
        CONFIG_DRIVERS_NOTESNAP_FILTER_DEFAULT_MODE,
#  ifndef CONFIG_UP
        CONFIG_DRIVERS_NOTESNAP_CPUSET
#  endif
      },

#  ifdef CONFIG_SCHED_INSTRUMENTATION_DUMP
      {
        CONFIG_DRIVERS_NOTE_DEFAULT_LEVEL,
      },
#  endif
    },
#endif
    &g_notesnap_ops
  }
};
#define g_notesnap this_cpu_var_bmp(g_notesnap)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: notesnap_common
 ****************************************************************************/

static inline void notesnap_common(FAR struct note_driver_s *drv,
                                   FAR struct tcb_s *tcb, uint8_t type,
                                   uintptr_t args)
{
  FAR struct notesnap_s *snap = (FAR struct notesnap_s *)drv;
  FAR struct notesnap_chunk_s *note;
  size_t index;

  if (atomic_read(&snap->dumping))
    {
      return;
    }

  /* Atomic operation, equivalent to snap.index++; */

  index = atomic_add(&snap->index, 1);
  note = &snap->buffer[index % CONFIG_DRIVERS_NOTESNAP_NBUFFERS];

  note->type = type;
#ifdef CONFIG_SMP
  note->cpu = tcb->cpu;
#endif
  note->count = NOTE_PERF_GETTIME();
  note->pid = tcb->pid;
  note->args = args;
}

/****************************************************************************
 * Name: notesnap_*
 ****************************************************************************/

static void notesnap_start(FAR struct note_driver_s *drv,
                           FAR struct tcb_s *tcb)
{
  notesnap_common(drv, tcb, NOTE_START, 0);
}

static void notesnap_stop(FAR struct note_driver_s *drv,
                          FAR struct tcb_s *tcb)
{
  notesnap_common(drv, tcb, NOTE_STOP, 0);
}

static void notesnap_taskname(FAR struct note_driver_s *drv,
                              FAR struct tcb_s *tcb)
{
  notesnap_common(drv, tcb, NOTE_TASKNAME, 0);
}

#ifdef CONFIG_SCHED_INSTRUMENTATION_SWITCH
static void notesnap_suspend(FAR struct note_driver_s *drv,
                             FAR struct tcb_s *tcb)
{
  notesnap_common(drv, tcb, NOTE_SUSPEND, 0);
}

static void notesnap_resume(FAR struct note_driver_s *drv,
                            FAR struct tcb_s *tcb)
{
  notesnap_common(drv, tcb, NOTE_RESUME, 0);
}

static void notesnap_ready(FAR struct note_driver_s *drv,
                           FAR struct tcb_s *tcb, uint8_t state)
{
  notesnap_common(drv, tcb, NOTE_READY, state);
}
#endif

#ifdef CONFIG_SMP
static void notesnap_cpu_start(FAR struct note_driver_s *drv,
                               FAR struct tcb_s *tcb, int cpu)
{
  notesnap_common(drv, tcb, NOTE_CPU_START, cpu);
}

static void notesnap_cpu_started(FAR struct note_driver_s *drv,
                                 FAR struct tcb_s *tcb)
{
  notesnap_common(drv, tcb, NOTE_CPU_STARTED, 0);
}
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_PREEMPTION
static void notesnap_preemption(FAR struct note_driver_s *drv,
                                FAR struct tcb_s *tcb, bool locked)
{
  notesnap_common(drv, tcb, locked ? NOTE_PREEMPT_LOCK :
                  NOTE_PREEMPT_UNLOCK, 0);
}
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
static void notesnap_csection(FAR struct note_driver_s *drv,
                              FAR struct tcb_s *tcb, bool enter)
{
  notesnap_common(drv, tcb, enter ? NOTE_CSECTION_ENTER :
                  NOTE_CSECTION_LEAVE, 0);
}
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_SPINLOCKS
static void notesnap_spinlock(FAR struct note_driver_s *drv,
                              FAR struct tcb_s *tcb,
                              FAR volatile void *spinlock, int type)
{
  notesnap_common(drv, tcb, type, (uintptr_t)spinlock);
}
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
static void notesnap_irqhandler(FAR struct note_driver_s *drv, int irq,
                                FAR void *handler, bool enter)
{
  notesnap_common(drv, this_task(), enter ? NOTE_IRQ_ENTER :
                  NOTE_IRQ_LEAVE, irq);
}
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
static void notesnap_syscall_enter(FAR struct note_driver_s *drv, int nr,
                                   int argc, FAR va_list *ap)
{
  notesnap_common(drv, this_task(), NOTE_SYSCALL_ENTER, nr);
}

static void notesnap_syscall_leave(FAR struct note_driver_s *drv, int nr,
                                   uintptr_t result)
{
  notesnap_common(drv, this_task(), NOTE_SYSCALL_LEAVE, nr);
}
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_WDOG
static void notesnap_wdog(FAR struct note_driver_s *drv, uint8_t event,
                          FAR void *handler, FAR const void *arg)
{
  notesnap_common(drv, this_task(), event, (uintptr_t)handler);
}
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_WQUEUE
static void notesnap_wqueue(FAR struct note_driver_s *drv, uint8_t event,
                            FAR void *worker, FAR const void *arg)
{
  notesnap_common(drv, this_task(), event, (uintptr_t)worker);
}
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_HEAP
static void notesnap_heap(FAR struct note_driver_s *drv, uint8_t event,
                          FAR void *heap, FAR void *mem, size_t size,
                          size_t curused)
{
  notesnap_common(drv, this_task(), event, (uintptr_t)mem);
}
#endif

#ifdef CONFIG_DRIVERS_NOTESNAP_CRASH_DUMP
static void notesnap_dump(void)
{
  struct lib_syslograwstream_s stream;

  lib_syslograwstream_open(&stream);
  notesnap_dump_with_stream(&stream.common);
  lib_syslograwstream_close(&stream);
}

static int notesnap_notifier(FAR struct notifier_block *nb,
                             unsigned long action, FAR void *data)
{
  if (action == PANIC_KERNEL)
    {
      notesnap_dump();
    }

  return 0;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: notesnap_notify_register
 ****************************************************************************/

#ifdef CONFIG_DRIVERS_NOTESNAP_CRASH_DUMP
void notesnap_notify_register(void)
{
#ifdef CONFIG_DRIVERS_NOTESNAP_CRASH_DUMP
  g_notesnap.nb.notifier_call = notesnap_notifier;
  panic_notifier_chain_register(&g_notesnap.nb);
#endif
}
#endif

/****************************************************************************
 * Name: notesnap_dump_with_stream
 ****************************************************************************/

void notesnap_dump_with_stream(FAR struct lib_outstream_s *stream)
{
  size_t index = atomic_read(&g_notesnap.index) %
                 CONFIG_DRIVERS_NOTESNAP_NBUFFERS;
  size_t i;

  /* Stop recording while dumping */

  atomic_set(&g_notesnap.dumping, true);

  for (i = 0; i < CONFIG_DRIVERS_NOTESNAP_NBUFFERS; i++)
    {
      FAR struct notesnap_chunk_s *note = &g_notesnap.buffer
          [(index + i) % CONFIG_DRIVERS_NOTESNAP_NBUFFERS];
      struct timespec time;
      char name[CONFIG_TASK_NAME_SIZE + 1];

      NOTE_PERF_CONVERT(note->count, &time);
      nxtask_namepool_get(note->pid, name, sizeof(name));
      lib_sprintf(stream,
                  "snapshoot: %8s-%-3d [%d] %3" PRIu64 ".%09u: "
                  "%-16s %#" PRIxPTR "\n",
                  name, note->pid,
#ifdef CONFIG_SMP
                  note->cpu,
#else
                  0,
#endif
                  (uint64_t)time.tv_sec,
                  (unsigned)time.tv_nsec,
                  g_notesnap_type[note->type], note->args);
    }

  atomic_set(&g_notesnap.dumping, false);
}
