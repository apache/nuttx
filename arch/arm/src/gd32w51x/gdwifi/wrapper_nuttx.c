/****************************************************************************
 * arch/arm/src/gd32w51x/gdwifi/wrapper_nuttx.c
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

/* NuttX backend of the OS wrapper of the GigaDevice GD32W51x Wi-Fi SDK
 * (the sys_* facade declared in NSPE/WIFI_IOT/common/wrapper_os.h).
 *
 * The prebuilt libgd32w51x_wifi.a only reaches the OS through these
 * functions.  Their behaviour follows os/wrapper_freertos.c of the SDK,
 * which the library was built and tested with:
 *
 *  - task stack sizes are given in 32-bit words;
 *  - each task created with a queue size gets a mailbox of pointer-sized
 *    messages: sys_task_post() copies the pointer msg_ptr points to and
 *    sys_task_wait() stores it back;
 *  - a timeout of 0 means "wait forever" for sys_sema_down(),
 *    sys_task_wait() and the blocking sys_queue_fetch();
 *  - sys_queue_post() and sys_task_post() never block;
 *  - sys_timer_stop() returns 1 on success;
 *  - timer callbacks run in task context, in a work queue standing for
 *    the FreeRTOS timer daemon (same priority, above the Wi-Fi tasks), and
 *    receive the timer handle and the user argument.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <assert.h>
#include <debug.h>
#include <malloc.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/clock.h>
#include <nuttx/kmalloc.h>
#include <nuttx/kthread.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <nuttx/semaphore.h>
#include <nuttx/signal.h>
#include <nuttx/wdog.h>
#include <nuttx/wqueue.h>

#include "wrapper_os.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SDK priorities are 0..55 (configMAX_PRIORITIES of the FreeRTOS port),
 * a higher value is more urgent.  Map them linearly above the default
 * NuttX application priority (100) for the Wi-Fi base priority (16).
 */

#define GDWIFI_PRIO_SDK2NX(p) (64 + 3 * (int)(p))

#define GDWIFI_MAX_TASKS    16  /* Tasks alive at the same time */
#define GDWIFI_NAME_SIZE    16

/* Timer daemon: configTIMER_TASK_PRIORITY of the FreeRTOS port */

#define GDWIFI_TIMER_PRIO   GDWIFI_PRIO_SDK2NX(20)
#define GDWIFI_TIMER_STACK  2048

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Copying message queue, usable from interrupt handlers */

struct gdwifi_queue_s
{
  uint8_t  *buf;
  uint32_t  item_size;
  uint32_t  depth;
  uint32_t  head;       /* Next slot to read */
  uint32_t  count;      /* Items stored */
  sem_t     sem_avail;  /* Counts the stored items */
  sem_t     sem_space;  /* Counts the free slots */
};

/* A task created by sys_task_create(), with its mailbox */

struct gdwifi_task_s
{
  pid_t                  pid;
  struct gdwifi_queue_s *mbox;     /* NULL without a queue */
  task_func_t            func;
  void                  *ctx;
  sem_t                  started;
  char                   name[GDWIFI_NAME_SIZE];
};

/* A timer: the watchdog (interrupt context) re-arms a periodic timer and
 * queues a work item that runs the callback on the timer daemon.
 */

struct gdwifi_timer_s
{
  struct wdog_s     wdog;
  struct work_s     work;
  clock_t           ticks;
  bool              periodic;
  volatile bool     active;
  timer_func_t      func;
  void             *arg;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gdwifi_task_s *g_tasks[GDWIFI_MAX_TASKS];

/* Timer daemon, created on the first timer */

static struct kwork_wqueue_s *g_timer_wq;
static mutex_t g_timer_wq_lock = NXMUTEX_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Task handles are pid + 1, so that a valid handle is never NULL */

static inline void *gdwifi_pid2handle(pid_t pid)
{
  return (void *)((uintptr_t)pid + 1);
}

static inline pid_t gdwifi_handle2pid(void *task)
{
  return task == NULL ? nxsched_gettid() : (pid_t)((uintptr_t)task - 1);
}

static struct gdwifi_task_s *gdwifi_task_find(pid_t pid)
{
  int i;

  for (i = 0; i < GDWIFI_MAX_TASKS; i++)
    {
      if (g_tasks[i] != NULL && g_tasks[i]->pid == pid)
        {
          return g_tasks[i];
        }
    }

  return NULL;
}

/* Wait on a semaphore: timeout_ms < 0 waits forever, 0 does not wait */

static int gdwifi_sem_take(sem_t *sem, int timeout_ms)
{
  if (timeout_ms < 0)
    {
      return nxsem_wait_uninterruptible(sem);
    }
  else if (timeout_ms == 0)
    {
      return nxsem_trywait(sem);
    }

  return nxsem_tickwait_uninterruptible(sem, MSEC2TICK(timeout_ms));
}

static int gdwifi_queue_create(struct gdwifi_queue_s **qp, uint32_t depth,
                               uint32_t item_size)
{
  struct gdwifi_queue_s *q;

  if (depth == 0 || item_size == 0)
    {
      return -EINVAL;
    }

  q = kmm_zalloc(sizeof(*q));
  if (q == NULL)
    {
      return -ENOMEM;
    }

  q->buf = kmm_malloc(depth * item_size);
  if (q->buf == NULL)
    {
      kmm_free(q);
      return -ENOMEM;
    }

  q->item_size = item_size;
  q->depth     = depth;
  nxsem_init(&q->sem_avail, 0, 0);
  nxsem_init(&q->sem_space, 0, depth);

  *qp = q;
  return OK;
}

static void gdwifi_queue_destroy(struct gdwifi_queue_s *q)
{
  nxsem_destroy(&q->sem_avail);
  nxsem_destroy(&q->sem_space);
  kmm_free(q->buf);
  kmm_free(q);
}

static int gdwifi_queue_send(struct gdwifi_queue_s *q, const void *msg,
                             int timeout_ms)
{
  irqstate_t flags;
  uint32_t slot;
  int ret;

  ret = gdwifi_sem_take(&q->sem_space,
                        up_interrupt_context() ? 0 : timeout_ms);
  if (ret < 0)
    {
      return ret;
    }

  flags = enter_critical_section();
  slot = (q->head + q->count) % q->depth;
  memcpy(q->buf + slot * q->item_size, msg, q->item_size);
  q->count++;
  leave_critical_section(flags);

  nxsem_post(&q->sem_avail);
  return OK;
}

static int gdwifi_queue_recv(struct gdwifi_queue_s *q, void *msg,
                             int timeout_ms)
{
  irqstate_t flags;
  int ret;

  ret = gdwifi_sem_take(&q->sem_avail,
                        up_interrupt_context() ? 0 : timeout_ms);
  if (ret < 0)
    {
      return ret;
    }

  flags = enter_critical_section();
  memcpy(msg, q->buf + q->head * q->item_size, q->item_size);
  q->head = (q->head + 1) % q->depth;
  q->count--;
  leave_critical_section(flags);

  nxsem_post(&q->sem_space);
  return OK;
}

/* Remove a task from the table and free it.  The table is only changed
 * with the scheduler locked: sys_task_exist() runs from other tasks.
 */

static void gdwifi_task_release(struct gdwifi_task_s *t)
{
  int i;

  sched_lock();
  for (i = 0; i < GDWIFI_MAX_TASKS; i++)
    {
      if (g_tasks[i] == t)
        {
          g_tasks[i] = NULL;
          break;
        }
    }

  sched_unlock();

  if (t->mbox != NULL)
    {
      gdwifi_queue_destroy(t->mbox);
    }

  nxsem_destroy(&t->started);
  kmm_free(t);
}

/* Entry point of the tasks created by sys_task_create() */

static int gdwifi_task_trampoline(int argc, char *argv[])
{
  struct gdwifi_task_s *t;
  int i;

  t = (struct gdwifi_task_s *)(uintptr_t)strtoul(argv[1], NULL, 16);
  t->pid = nxsched_gettid();

  /* Register the task before the creator resumes: it may run first, at a
   * higher priority, and post to or wait on the mailbox right away.
   */

  sched_lock();
  for (i = 0; i < GDWIFI_MAX_TASKS; i++)
    {
      if (g_tasks[i] == NULL)
        {
          g_tasks[i] = t;
          break;
        }
    }

  sched_unlock();
  DEBUGASSERT(i < GDWIFI_MAX_TASKS);

  nxsem_post(&t->started);

  t->func(t->ctx);

  /* The entry function returned: same as sys_task_delete(NULL) */

  gdwifi_task_release(t);
  return 0;
}

/* Timers: watchdog (interrupt context) -> timer daemon -> callback */

static struct kwork_wqueue_s *gdwifi_timer_wq(void)
{
  nxmutex_lock(&g_timer_wq_lock);
  if (g_timer_wq == NULL)
    {
      g_timer_wq = work_queue_create("gdwifi_tmr", GDWIFI_TIMER_PRIO, NULL,
                                     GDWIFI_TIMER_STACK, 1);
    }

  nxmutex_unlock(&g_timer_wq_lock);
  return g_timer_wq;
}

static void gdwifi_timer_worker(void *arg)
{
  struct gdwifi_timer_s *t = arg;

  /* Nothing may touch the timer after the callback: it may delete it */

  t->func(t, t->arg);
}

static void gdwifi_timer_expired(wdparm_t arg)
{
  struct gdwifi_timer_s *t = (struct gdwifi_timer_s *)arg;

  if (!t->active)
    {
      return;
    }

  /* Re-arm a periodic timer here, from its last expiry: the period then
   * stretches neither by the latency of the daemon nor by the extra tick
   * wd_start() adds.
   */

  if (t->periodic)
    {
      wd_start_next(&t->wdog, t->ticks, gdwifi_timer_expired, arg);
    }
  else
    {
      t->active = false;
    }

  work_queue_wq(g_timer_wq, &t->work, gdwifi_timer_worker, t, 0);
}

static void gdwifi_timer_arm(struct gdwifi_timer_s *t, uint32_t delay_ms)
{
  wd_cancel(&t->wdog);
  work_cancel_wq(g_timer_wq, &t->work);

  /* A delay shorter than a tick still waits one tick */

  t->ticks  = MSEC2TICK(delay_ms) > 0 ? MSEC2TICK(delay_ms) : 1;
  t->active = true;
  wd_start(&t->wdog, t->ticks, gdwifi_timer_expired,
           (wdparm_t)t);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* Heap */

void *sys_malloc(size_t size)
{
  return kmm_malloc(size);
}

void *sys_calloc(size_t count, size_t size)
{
  return kmm_calloc(count, size);
}

void *sys_realloc(void *mem, size_t size)
{
  return kmm_realloc(mem, size);
}

void sys_mfree(void *ptr)
{
  kmm_free(ptr);
}

int32_t sys_free_heap_size(void)
{
  struct mallinfo info = kmm_mallinfo();

  return info.fordblks;
}

int32_t sys_min_free_heap_size(void)
{
  return sys_free_heap_size();
}

uint16_t sys_heap_block_size(void)
{
  /* Header + minimum chunk of the NuttX heap */

  return 16;
}

/* Memory */

void sys_memset(void *s, uint8_t c, uint32_t count)
{
  memset(s, c, count);
}

void sys_memcpy(void *des, const void *src, uint32_t n)
{
  memcpy(des, src, n);
}

void sys_memmove(void *des, const void *src, uint32_t n)
{
  memmove(des, src, n);
}

int32_t sys_memcmp(const void *buf1, const void *buf2, uint32_t count)
{
  return memcmp(buf1, buf2, count);
}

/* Tasks */

void *sys_task_create(void *static_tcb, const uint8_t *name,
                      uint32_t *stack_base, uint32_t stack_size,
                      uint32_t queue_size, uint32_t priority,
                      task_func_t func, void *ctx)
{
  struct gdwifi_task_s *t;
  char arg1[16];
  char *argv[2];
  int pid;

  /* A static TCB and stack are never passed by the library: NuttX
   * allocates its own.
   */

  t = kmm_zalloc(sizeof(*t));
  if (t == NULL)
    {
      return NULL;
    }

  if (queue_size > 0 &&
      gdwifi_queue_create(&t->mbox, queue_size, sizeof(void *)) < 0)
    {
      kmm_free(t);
      return NULL;
    }

  nxsem_init(&t->started, 0, 0);
  strlcpy(t->name, (const char *)name, sizeof(t->name));
  t->func = func;
  t->ctx  = ctx;

  snprintf(arg1, sizeof(arg1), "%p", t);
  argv[0] = arg1;
  argv[1] = NULL;

  pid = kthread_create(t->name, GDWIFI_PRIO_SDK2NX(priority),
                       stack_size * sizeof(uint32_t),
                       gdwifi_task_trampoline, argv);
  if (pid < 0)
    {
      wlerr("ERROR: task %s (%" PRIu32 " words) not created: %d\n",
            t->name, stack_size, pid);

      if (t->mbox != NULL)
        {
          gdwifi_queue_destroy(t->mbox);
        }

      nxsem_destroy(&t->started);
      kmm_free(t);
      return NULL;
    }

  /* Wait until the trampoline has registered the task */

  nxsem_wait_uninterruptible(&t->started);
  return gdwifi_pid2handle(pid);
}

void sys_task_delete(void *task)
{
  pid_t pid = gdwifi_handle2pid(task);
  struct gdwifi_task_s *t = gdwifi_task_find(pid);
  bool self = pid == nxsched_gettid();
  int ret;

  /* Another task: kill it first, then free what it owns.  If it cannot be
   * killed (a user task may not delete a kernel thread), its mailbox must
   * stay.
   */

  if (!self)
    {
      ret = kthread_delete(pid);
      if (ret < 0 && ret != -ESRCH)
        {
          wlerr("ERROR: task %d not deleted: %d\n", pid, ret);
          return;
        }
    }

  if (t != NULL)
    {
      gdwifi_task_release(t);
    }

  if (self)
    {
      exit(0);
    }
}

void sys_task_list(char *pwrite_buf)
{
  if (pwrite_buf != NULL)
    {
      *pwrite_buf = '\0';
    }
}

int32_t sys_task_wait(uint32_t timeout_ms, void *msg_ptr)
{
  struct gdwifi_task_s *t = gdwifi_task_find(nxsched_gettid());

  if (t == NULL || t->mbox == NULL)
    {
      return OS_ERROR;
    }

  if (gdwifi_queue_recv(t->mbox, msg_ptr,
                        timeout_ms == 0 ? -1 : (int)timeout_ms) < 0)
    {
      return OS_TIMEOUT;
    }

  return OS_OK;
}

int32_t sys_task_post(void *receiver_task, void *msg_ptr, uint8_t from_isr)
{
  struct gdwifi_task_s *t = gdwifi_task_find(
                              gdwifi_handle2pid(receiver_task));

  if (t == NULL || t->mbox == NULL)
    {
      return OS_ERROR;
    }

  return gdwifi_queue_send(t->mbox, msg_ptr, 0) < 0 ? OS_ERROR : OS_OK;
}

void sys_task_msg_flush(void *task)
{
  struct gdwifi_task_s *t = gdwifi_task_find(gdwifi_handle2pid(task));
  void *msg;

  if (t != NULL && t->mbox != NULL)
    {
      while (gdwifi_queue_recv(t->mbox, &msg, 0) == OK)
        {
        }
    }
}

int32_t sys_task_msg_num(void *task, uint8_t from_isr)
{
  struct gdwifi_task_s *t = gdwifi_task_find(gdwifi_handle2pid(task));

  if (t == NULL || t->mbox == NULL)
    {
      return OS_ERROR;
    }

  return t->mbox->count;
}

os_task_t *sys_idle_task_handle_get(void)
{
  return NULL;
}

os_task_t *sys_timer_task_handle_get(void)
{
  return NULL;
}

uint32_t sys_stack_free_get(void *task)
{
  /* Free stack, in words.  The high water mark is only known with stack
   * coloration.
   */

#ifdef CONFIG_STACK_COLORATION
  struct tcb_s *tcb = nxsched_get_tcb(gdwifi_handle2pid(task));
  uint32_t nfree;

  if (tcb != NULL)
    {
      nfree = (tcb->adj_stack_size -
               up_check_tcbstack(tcb, tcb->adj_stack_size)) /
              sizeof(uint32_t);
      nxsched_put_tcb(tcb);
      return nfree;
    }
#endif

  return 0;
}

uint8_t sys_task_exist(const uint8_t *name)
{
  uint8_t found = 0;
  int i;

  sched_lock();
  for (i = 0; i < GDWIFI_MAX_TASKS; i++)
    {
      if (g_tasks[i] != NULL &&
          strncmp(g_tasks[i]->name, (const char *)name,
                  GDWIFI_NAME_SIZE - 1) == 0)
        {
          found = 1;
          break;
        }
    }

  sched_unlock();
  return found;
}

/* Semaphores */

int32_t sys_sema_init(os_sema_t *sema, int32_t init_val)
{
  sem_t *s = kmm_malloc(sizeof(sem_t));

  if (s == NULL)
    {
      *sema = NULL;
      return OS_ERROR;
    }

  nxsem_init(s, 0, init_val);
  *sema = s;
  return OS_OK;
}

void sys_sema_free(os_sema_t *sema)
{
  if (sema != NULL && *sema != NULL)
    {
      nxsem_destroy(*sema);
      kmm_free(*sema);
      *sema = NULL;
    }
}

void sys_sema_up(os_sema_t *sema)
{
  nxsem_post(*sema);
}

void sys_sema_up_from_isr(os_sema_t *sema)
{
  nxsem_post(*sema);
}

int32_t sys_sema_down(os_sema_t *sema, uint32_t timeout_ms)
{
  if (gdwifi_sem_take(*sema,
                      timeout_ms == 0 ? -1 : (int)timeout_ms) < 0)
    {
      return OS_TIMEOUT;
    }

  return OS_OK;
}

/* Mutexes */

void sys_mutex_init(os_mutex_t *mutex)
{
  rmutex_t *m = kmm_malloc(sizeof(rmutex_t));

  DEBUGASSERT(m != NULL);
  if (m != NULL)
    {
      nxrmutex_init(m);
    }

  *mutex = m;
}

void sys_mutex_free(os_mutex_t *mutex)
{
  if (mutex != NULL && *mutex != NULL)
    {
      nxrmutex_destroy(*mutex);
      kmm_free(*mutex);
      *mutex = NULL;
    }
}

void sys_mutex_get(os_mutex_t *mutex)
{
  nxrmutex_lock(*mutex);
}

void sys_mutex_put(os_mutex_t *mutex)
{
  if (mutex != NULL && *mutex != NULL)
    {
      nxrmutex_unlock(*mutex);
    }
}

/* Message queues */

int32_t sys_queue_init(os_queue_t *queue, int32_t queue_size,
                       uint32_t item_size)
{
  struct gdwifi_queue_s *q;

  if (queue_size <= 0 ||
      gdwifi_queue_create(&q, queue_size, item_size) < 0)
    {
      *queue = NULL;
      return OS_ERROR;
    }

  *queue = q;
  return OS_OK;
}

void sys_queue_free(os_queue_t *queue)
{
  if (queue != NULL && *queue != NULL)
    {
      gdwifi_queue_destroy(*queue);
      *queue = NULL;
    }
}

int32_t sys_queue_post(os_queue_t *queue, void *msg)
{
  return gdwifi_queue_send(*queue, msg, 0) < 0 ?
         OS_ERROR : OS_OK;
}

int32_t sys_queue_fetch(os_queue_t *queue, void *msg, uint32_t timeout_ms,
                        uint8_t is_blocking)
{
  int timeout;

  if (!is_blocking)
    {
      timeout = 0;
    }
  else
    {
      timeout = timeout_ms == 0 ? -1 : (int)timeout_ms;
    }

  return gdwifi_queue_recv(*queue, msg,
                           timeout) < 0 ? OS_TIMEOUT : OS_OK;
}

/* Time */

uint32_t sys_current_time_get(void)
{
  return TICK2MSEC(clock_systime_ticks());
}

uint32_t sys_time_get(void *p)
{
  return sys_current_time_get();
}

void sys_ms_sleep(uint32_t ms)
{
  /* At least one tick, as vTaskDelay() of the FreeRTOS wrapper */

  nxsched_ticksleep(MSEC2TICK(ms) > 0 ? MSEC2TICK(ms) : 1);
}

void sys_us_delay(uint32_t nus)
{
  sched_lock();
  up_udelay(nus);
  sched_unlock();
}

void sys_yield(void)
{
  sched_yield();
}

void sys_sched_lock(void)
{
  sched_lock();
}

void sys_sched_unlock(void)
{
  sched_unlock();
}

int32_t sys_random_bytes_get(void *dst, uint32_t size)
{
  arc4random_buf(dst, size);
  return OS_OK;
}

/* Timers */

void sys_timer_init(os_timer_t *timer, const uint8_t *name, uint32_t delay,
                    uint8_t periodic, timer_func_t func, void *arg)
{
  struct gdwifi_timer_s *t = NULL;

  if (gdwifi_timer_wq() != NULL)
    {
      t = kmm_zalloc(sizeof(*t));
    }

  if (t != NULL)
    {
      t->ticks    = MSEC2TICK(delay) > 0 ? MSEC2TICK(delay) : 1;
      t->periodic = periodic != 0;
      t->func     = func;
      t->arg      = arg;
    }

  *timer = t;
}

void sys_timer_delete(os_timer_t *timer)
{
  struct gdwifi_timer_s *t;

  if (timer == NULL || *timer == NULL)
    {
      return;
    }

  t = *timer;
  *timer = NULL;

  /* The callback may be running: wait for it, unless it is the caller */

  t->active = false;
  wd_cancel(&t->wdog);
  work_cancel_sync_wq(g_timer_wq, &t->work);
  kmm_free(t);
}

void sys_timer_start(os_timer_t *timer, uint8_t from_isr)
{
  struct gdwifi_timer_s *t = *timer;

  gdwifi_timer_arm(t, TICK2MSEC(t->ticks));
}

void sys_timer_start_ext(os_timer_t *timer, uint32_t delay,
                         uint8_t from_isr)
{
  gdwifi_timer_arm(*timer, delay);
}

uint8_t sys_timer_stop(os_timer_t *timer, uint8_t from_isr)
{
  struct gdwifi_timer_s *t = *timer;

  t->active = false;
  wd_cancel(&t->wdog);
  work_cancel_wq(g_timer_wq, &t->work);
  return 1;
}

uint8_t sys_timer_pending(os_timer_t *timer)
{
  struct gdwifi_timer_s *t = *timer;

  return t->active ? 1 : 0;
}

/* OS */

void sys_os_init(void)
{
  gdwifi_timer_wq();
}

void sys_os_misc_init(void)
{
}

void sys_os_start(void)
{
  /* The NuttX scheduler is already running */
}
