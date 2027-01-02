/****************************************************************************
 * fs/vfs/fs_timerfd.c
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
#include <stdio.h>
#include <poll.h>
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <string.h>

#include <nuttx/debug.h>

#include <nuttx/clock.h>

#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/poll.h>
#include <nuttx/wdog.h>
#include <nuttx/atomic.h>
#include <nuttx/spinlock.h>
#include <nuttx/nuttx.h>
#include <nuttx/clock_notifier.h>

#include <sys/ioctl.h>
#include <sys/timerfd.h>

#include "clock/clock.h"
#include "inode/inode.h"
#include "fs_heap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Private Types
 ****************************************************************************/

typedef struct timerfd_waiter_sem_s
{
  sem_t sem;
  FAR struct timerfd_waiter_sem_s *next;
} timerfd_waiter_sem_t;

/* This structure describes the internal state of the driver */

struct timerfd_priv_s
{
  spinlock_t                lock;    /* Lock to protect the driver state */
  FAR timerfd_waiter_sem_t *rdsems;  /* List of blocking readers */
  int                       clock;   /* Clock to use as the timing base */
  clock_t                   delay;   /* If non-zero, used to reset repetitive
                                      * timers */
  struct wdog_s             wdog;    /* The watchdog that provides the timing */
  timerfd_t                 counter; /* timerfd counter */
  atomic_t                  crefs;   /* References counts on timerfd (max: 255) */
  struct notifier_block     nb;      /* The clock notifier node */
  bool                      cancel;  /* Canceled by discontinuous change to the clock */

  /* The following is a list if poll structures of threads waiting for
   * driver events.
   */

#ifdef CONFIG_TIMER_FD_POLL
  FAR struct pollfd_s *fds[CONFIG_TIMER_FD_NPOLLWAITERS];
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int timerfd_open(FAR struct file *filep);
static int timerfd_close(FAR struct file *filep);

static ssize_t timerfd_read(FAR struct file *filep, FAR char *buffer,
                            size_t len);
#ifdef CONFIG_TIMER_FD_POLL
static int timerfd_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                        bool setup);
#endif

static int timerfd_blocking_io(FAR struct timerfd_priv_s *dev,
                               FAR timerfd_waiter_sem_t  *sem,
                               FAR timerfd_waiter_sem_t **slist,
                               FAR irqstate_t *intflags);

static FAR struct timerfd_priv_s *timerfd_allocdev(void);
static void timerfd_destroy(FAR struct timerfd_priv_s *dev);

static void timerfd_timeout(wdparm_t arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_timerfd_fops =
{
  timerfd_open,  /* open */
  timerfd_close, /* close */
  timerfd_read,  /* read */
  NULL,          /* write */
  NULL,          /* seek */
  NULL,          /* ioctl */
  NULL,          /* truncate */
#ifdef CONFIG_TIMER_FD_POLL
  timerfd_poll   /* poll */
#endif
};

static DEFINE_PER_CPU_BMP(struct inode, g_timerfd_inode) =
{
  .i_crefs = 1,
  .i_flags = FSNODEFLAG_TYPE_DRIVER,
  .u.i_ops = &g_timerfd_fops,
  .i_mode  = 0444
};
#define g_timerfd_inode this_cpu_var_bmp(g_timerfd_inode)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static FAR struct timerfd_priv_s *timerfd_allocdev(void)
{
  FAR struct timerfd_priv_s *dev;

  dev = (FAR struct timerfd_priv_s *)
    fs_heap_zalloc(sizeof(struct timerfd_priv_s));
  if (dev)
    {
      /* Initialize the private structure */

      spin_lock_init(&dev->lock);
      atomic_set(&dev->crefs, 1);
    }

  return dev;
}

static void
timerfd_unregister_clock_notifier(FAR struct timerfd_priv_s *dev)
{
  if (dev->nb.notifier_call)
    {
      unregister_clock_notifier(&dev->nb);
      dev->nb.notifier_call = NULL;
    }
}

static void timerfd_destroy(FAR struct timerfd_priv_s *dev)
{
  timerfd_unregister_clock_notifier(dev);
  wd_cancel(&dev->wdog);
  fs_heap_free(dev);
}

static int timerfd_open(FAR struct file *filep)
{
  FAR struct timerfd_priv_s *priv = filep->f_priv;

  atomic_add(&priv->crefs, 1);
  return OK;
}

static int timerfd_close(FAR struct file *filep)
{
  FAR struct timerfd_priv_s *priv = filep->f_priv;

  /* Decrement the references to the driver.  If the reference count will
   * decrement to 0, then uninitialize the driver.
   */

  if (atomic_sub(&priv->crefs, 1) > 1)
    {
      /* Just decrement the reference count and release the semaphore */

      return OK;
    }

  /* Re-create the path to the driver. */

  finfo("destroy\n");

  timerfd_destroy(priv);
  return OK;
}

static int timerfd_blocking_io(FAR struct timerfd_priv_s *dev,
                               FAR  timerfd_waiter_sem_t *sem,
                               FAR timerfd_waiter_sem_t **slist,
                               FAR irqstate_t *intflags)
{
  int ret;

  sem->next = *slist;
  *slist = sem;

  /* Wait for timerfd to notify */

  spin_unlock_irqrestore(&dev->lock, *intflags);
  ret = nxsem_wait(&sem->sem);
  *intflags = spin_lock_irqsave(&dev->lock);
  if (ret < 0)
    {
      FAR timerfd_waiter_sem_t *cur_sem;

      cur_sem = *slist;
      if (cur_sem == sem)
        {
          *slist = sem->next;
        }
      else
        {
          while (cur_sem)
            {
              if (cur_sem->next == sem)
                {
                  cur_sem->next = sem->next;
                  break;
                }

              cur_sem = cur_sem->next;
            }
        }
    }

  return ret;
}

static ssize_t timerfd_read(FAR struct file *filep, FAR char *buffer,
                            size_t len)
{
  FAR struct timerfd_priv_s *dev = filep->f_priv;
  timerfd_waiter_sem_t sem;
  irqstate_t intflags;
  ssize_t ret;

  if (buffer == NULL)
    {
      return -EFAULT;
    }

  if (len < sizeof(timerfd_t))
    {
      return -EINVAL;
    }

  nxsem_init(&sem.sem, 0, 0);

  /* Ensure that interrupts are disabled and we do not lose counts
   * if expiration occurs after read, but before setting counter
   * to zero
   */

  intflags = spin_lock_irqsave(&dev->lock);

  if (dev->cancel)
    {
      dev->cancel = false;
      spin_unlock_irqrestore(&dev->lock, intflags);
      nxsem_destroy(&sem.sem);
      return -ECANCELED;
    }

  /* Wait for an incoming event */

  if (dev->counter == 0)
    {
      if (filep->f_oflags & O_NONBLOCK)
        {
          spin_unlock_irqrestore(&dev->lock, intflags);
          nxsem_destroy(&sem.sem);
          return -EAGAIN;
        }

      do
        {
          ret = timerfd_blocking_io(dev, &sem, &dev->rdsems, &intflags);
          if (ret < 0)
            {
              spin_unlock_irqrestore(&dev->lock, intflags);
              nxsem_destroy(&sem.sem);
              return ret;
            }

          if (dev->cancel)
            {
              dev->cancel = false;
              spin_unlock_irqrestore(&dev->lock, intflags);
              nxsem_destroy(&sem.sem);
              return -ECANCELED;
            }
        }
      while (dev->counter == 0);
    }

  memcpy(buffer, &dev->counter, sizeof(timerfd_t));
  dev->counter = 0;

  spin_unlock_irqrestore(&dev->lock, intflags);
  nxsem_destroy(&sem.sem);

  return sizeof(timerfd_t);
}

#ifdef CONFIG_TIMER_FD_POLL
static int timerfd_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                        bool setup)
{
  FAR struct timerfd_priv_s *dev = filep->f_priv;
  irqstate_t intflags;
  int ret = OK;
  int i;

  intflags = spin_lock_irqsave(&dev->lock);
  if (!setup)
    {
      /* This is a request to tear down the poll. */

      FAR struct pollfd_s **slot = (FAR struct pollfd_s **)fds->priv;

      /* Remove all memory of the poll setup */

      if (slot != NULL)
        {
          *slot     = NULL;
          fds->priv = NULL;
        }

      goto out;
    }

  /* This is a request to set up the poll. Find an available
   * slot for the poll structure reference
   */

  for (i = 0; i < CONFIG_TIMER_FD_NPOLLWAITERS; i++)
    {
      /* Find an available slot */

      if (!dev->fds[i])
        {
          /* Bind the poll structure and this slot */

          dev->fds[i] = fds;
          fds->priv   = &dev->fds[i];
          break;
        }
    }

  if (i >= CONFIG_TIMER_FD_NPOLLWAITERS)
    {
      fds->priv = NULL;
      ret       = -EBUSY;
      goto out;
    }

  /* Notify the POLLIN event if the counter is not zero */

  if (dev->counter > 0 || dev->cancel)
    {
      spin_unlock_irqrestore(&dev->lock, intflags);
      poll_notify(&fds, 1, POLLIN);
      return OK;
    }

out:
  spin_unlock_irqrestore(&dev->lock, intflags);
  return ret;
}
#endif

static void timerfd_notify(FAR struct timerfd_priv_s *dev)
{
  FAR timerfd_waiter_sem_t *cur_sem;

#ifdef CONFIG_TIMER_FD_POLL
  /* Notify all poll/select waiters */

  poll_notify(dev->fds, CONFIG_TIMER_FD_NPOLLWAITERS, POLLIN);
#endif

  /* Notify all of the waiting readers */

  cur_sem = dev->rdsems;
  while (cur_sem != NULL)
    {
      nxsem_post(&cur_sem->sem);
      cur_sem = cur_sem->next;
    }

  dev->rdsems = NULL;

  if (!dev->cancel && dev->delay > 0)
    {
#ifdef CLOCK_ADJTIME_SOFT
      /* A period of CLOCK_REALTIME: at the rate of the clock (adjtime()) */

      if (dev->clock == CLOCK_REALTIME)
        {
          wd_start_realdelay(&dev->wdog, dev->delay, timerfd_timeout,
                             (wdparm_t)dev);
        }
      else
#endif
        {
          wd_start(&dev->wdog, dev->delay, timerfd_timeout,
                   (wdparm_t)dev);
        }
    }
  else
    {
      timerfd_unregister_clock_notifier(dev);
    }
}

static int timerfd_changed_handler(FAR struct notifier_block *nb,
                                   unsigned long action, FAR void *data)
{
  if (action == CLOCK_REALTIME)
    {
      FAR struct timerfd_priv_s *dev;
      irqstate_t intflags;

      dev = container_of(nb, struct timerfd_priv_s, nb);
      intflags = spin_lock_irqsave(&dev->lock);
      dev->cancel = true;
      wd_cancel(&dev->wdog);
      timerfd_notify(dev);
      spin_unlock_irqrestore(&dev->lock, intflags);
    }

  return 0;
}

static void timerfd_timeout(wdparm_t arg)
{
  FAR struct timerfd_priv_s *dev = (FAR struct timerfd_priv_s *)arg;
  irqstate_t intflags;

  /* Disable interrupts to ensure that expiration counter is accessed
   * atomically
   */

  intflags = spin_lock_irqsave_nopreempt(&dev->lock);

  if (dev->cancel)
    {
      spin_unlock_irqrestore_nopreempt(&dev->lock, intflags);
      return;
    }

  /* Increment timer expiration counter */

  dev->counter++;

  timerfd_notify(dev);

  spin_unlock_irqrestore_nopreempt(&dev->lock, intflags);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int timerfd_create(int clockid, int flags)
{
  FAR struct timerfd_priv_s *new_dev;
  int new_fd;
  int ret;

  /* Sanity checks. */

  if ((clockid != CLOCK_REALTIME &&
       clockid != CLOCK_MONOTONIC &&
       clockid != CLOCK_BOOTTIME) ||
      (flags & ~(TFD_NONBLOCK | TFD_CLOEXEC)) != 0)
    {
      ret = -EINVAL;
      goto errout;
    }

  /* Allocate instance data for this driver */

  new_dev = timerfd_allocdev();
  if (new_dev == NULL)
    {
      /* Failed to allocate new device */

      ret = -ENOMEM;
      goto errout;
    }

  /* Initialize the timer instance */

  new_dev->clock = clockid;
  new_fd = file_allocate_from_inode(&g_timerfd_inode, O_RDONLY | flags,
                                    0, new_dev, 0);
  if (new_fd < 0)
    {
      ret = new_fd;
      goto errout_with_dev;
    }

  /* Device is ready for use */

  return new_fd;

errout_with_dev:
  timerfd_destroy(new_dev);
errout:
  set_errno(-ret);
  return ERROR;
}

int timerfd_settime(int fd, int flags,
                    FAR const struct itimerspec *new_value,
                    FAR struct itimerspec *old_value)
{
  FAR struct timerfd_priv_s *dev;
  FAR struct file *filep;
  irqstate_t intflags;
  clock_t delay;
  int ret;

  /* Some sanity checks */

  if (new_value == NULL)
    {
      ret = -EFAULT;
      goto errout;
    }

  if ((flags & ~(TFD_TIMER_ABSTIME | TFD_TIMER_CANCEL_ON_SET)) != 0)
    {
      ret = -EINVAL;
      goto errout;
    }

  if (!clock_timespec_validate(&new_value->it_value) ||
      !clock_timespec_validate(&new_value->it_interval))
    {
      ret = -EINVAL;
      goto errout;
    }

  /* Get file pointer by file descriptor */

  ret = file_get(fd, &filep);
  if (ret < 0)
    {
      goto errout;
    }

  if (filep->f_inode == NULL ||
      filep->f_inode->u.i_ops != &g_timerfd_fops)
    {
      ret = -EINVAL;
      goto errout_with_filep;
    }

  dev = (FAR struct timerfd_priv_s *)filep->f_priv;

  /* Disable interrupts here to ensure that expiration counter is accessed
   * atomicaly.
   */

  intflags = spin_lock_irqsave_nopreempt(&dev->lock);

  if (old_value)
    {
      /* Get the number of ticks before the underlying watchdog expires */

      delay = wd_gettime(&dev->wdog);

      /* Convert that to a struct timespec and return it */

      clock_ticks2time(&old_value->it_value, delay);
      clock_ticks2time(&old_value->it_interval, dev->delay);
    }

  /* Disarm the timer (in case the timer was already armed when
   * timerfd_settime() is called).
   */

  wd_cancel(&dev->wdog);

  /* Unregister notifier cb if it exists */

  timerfd_unregister_clock_notifier(dev);

  /* Clear expiration counter, cancel flag, and interval */

  dev->counter = 0;
  dev->cancel  = false;
  dev->delay   = 0;

  /* If the it_value member of value is zero, the timer is disarmed */

  if (clock_timespec_iszero(&new_value->it_value))
    {
      ret = OK;
      goto errout_with_csection;
    }

  if (new_value->it_interval.tv_sec >= TICK2SEC(WDOG_MAX_DELAY))
    {
      ret = -EINVAL;
      goto errout_with_csection;
    }

  /* Setup up any repetitive timer */

  delay = clock_time2ticks(&new_value->it_interval);
  dev->delay = delay;

  /* We need to disable timer interrupts through the following section so
   * that the system timer is stable.
   */

  /* Check if abstime is selected */

  if ((flags & TFD_TIMER_ABSTIME) != 0)
    {
      /* Calculate a delay corresponding to the absolute time in 'value' */

      clock_abstime2ticks(dev->clock, &new_value->it_value, &delay);
    }
  else
    {
      /* Calculate a delay assuming that 'value' holds the relative time
       * to wait.  We have internal knowledge that clock_time2ticks always
       * returns success.
       */

      delay = clock_time2ticks(&new_value->it_value);
    }

  if ((flags & TFD_TIMER_CANCEL_ON_SET) != 0 &&
      (flags & TFD_TIMER_ABSTIME) != 0 &&
      dev->clock == CLOCK_REALTIME)
    {
      dev->nb.notifier_call = timerfd_changed_handler;
      register_clock_notifier(&dev->nb);
    }

  /* If an absolute expiration time is already in the past, expire
   * immediately (which also arms the periodic interval if dev->delay > 0).
   */

  if ((flags & TFD_TIMER_ABSTIME) != 0 && delay <= 0)
    {
      dev->counter++;
      timerfd_notify(dev);
      ret = OK;
      goto errout_with_csection;
    }

  /* Then start the watchdog */

#ifdef CLOCK_ADJTIME_SOFT
  /* On CLOCK_REALTIME not before the clock reaches the time, or a relative
   * time of the clock has passed, whatever the slew or a set of the clock
   */

  if (dev->clock == CLOCK_REALTIME && (flags & TFD_TIMER_ABSTIME) != 0)
    {
      ret = wd_start_realtime(&dev->wdog, &new_value->it_value,
                              timerfd_timeout, (wdparm_t)dev);
    }
  else if (dev->clock == CLOCK_REALTIME)
    {
      ret = wd_start_realdelay(&dev->wdog, delay, timerfd_timeout,
                               (wdparm_t)dev);
    }
  else
#endif
    {
      ret = wd_start(&dev->wdog, delay, timerfd_timeout, (wdparm_t)dev);
    }

  if (ret < 0)
    {
      dev->delay = 0;
      timerfd_unregister_clock_notifier(dev);
      goto errout_with_csection;
    }

errout_with_csection:
  spin_unlock_irqrestore_nopreempt(&dev->lock, intflags);
errout_with_filep:
  file_put(filep);
errout:
  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return OK;
}

int timerfd_gettime(int fd, FAR struct itimerspec *curr_value)
{
  FAR struct timerfd_priv_s *dev;
  FAR struct file *filep;
  clock_t ticks;
  int ret;

  /* Some sanity checks */

  if (curr_value == NULL)
    {
      ret = -EFAULT;
      goto errout;
    }

  /* Get file pointer by file descriptor */

  ret = file_get(fd, &filep);
  if (ret < 0)
    {
      goto errout;
    }

  if (filep->f_inode == NULL ||
      filep->f_inode->u.i_ops != &g_timerfd_fops)
    {
      ret = -EINVAL;
      file_put(filep);
      goto errout;
    }

  dev = (FAR struct timerfd_priv_s *)filep->f_priv;

  /* Get the number of ticks before the underlying watchdog expires */

  ticks = wd_gettime(&dev->wdog);

  /* Convert that to a struct timespec and return it */

  clock_ticks2time(&curr_value->it_value, ticks);
  clock_ticks2time(&curr_value->it_interval, dev->delay);
  file_put(filep);
  return OK;

errout:
  set_errno(-ret);
  return ERROR;
}
