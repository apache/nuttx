/****************************************************************************
 * drivers/syslog/ramlog.c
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

#include <sys/types.h>
#include <sys/ioctl.h>

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <fcntl.h>
#include <string.h>
#include <poll.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <ctype.h>
#include <sys/boardctl.h>

#include <nuttx/nuttx.h>
#include <nuttx/arch.h>
#include <nuttx/init.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>
#include <nuttx/semaphore.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/syslog/ramlog.h>
#include <nuttx/compiler.h>
#include <nuttx/list.h>
#include <nuttx/irq.h>

#ifdef CONFIG_RAMLOG_DUMP_ON_PANIC
#  include <nuttx/panic_notifier.h>
#endif

#ifdef CONFIG_RAMLOG

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define RAMLOG_MAGIC_INIT  0x12340000
#define RAMLOG_MAGIC_READY (0x56780000 | sizeof(struct ramlog_header_s))

#define RAMLOG_IS_OVERWRITE(priv) ((priv)->rl_preserve == (uint32_t)-1)

/* State machine for g_ramlog_lock_ready (lives in BSS, zeroed each boot).
 * Used to reinitialize the .noinit-resident spinlock once after a cold or
 * software reset: exactly one CPU claims ownership (PENDING -> INPROG),
 * performs spin_lock_init, then publishes completion (-> DONE).
 */

#define RAMLOG_LOCK_INIT_PENDING 0
#define RAMLOG_LOCK_INIT_INPROG  1
#define RAMLOG_LOCK_INIT_DONE    2

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct ramlog_ratelimit_s
{
  unsigned int  interval; /* The interval in seconds */
  unsigned int  burst;    /* The max allowed note number during interval */
  unsigned int  printed;  /* The number of printed note during interval */
  unsigned long begin;    /* The timestamp in seconds */
};

struct ramlog_header_s
{
  atomic_t          rl_magic;    /* The rl_magic number for ramlog buffer init */
  volatile uint32_t rl_head;     /* The head index (where data is added,natural growth) */
  volatile uint32_t rl_tail;     /* The tail index (oldest valid data) */
  spinlock_t        rl_lock;     /* The lock for ramlog */
  char              rl_buffer[]; /* Circular RAM buffer */
};

struct ramlog_user_s
{
  dq_entry_t        rl_entry;      /* The dq entry of reader */
  volatile uint32_t rl_read;       /* The read index (per-reader position) */
  uint32_t          rl_threashold; /* The threshold of the reader to read log */
#ifndef CONFIG_RAMLOG_NONBLOCKING
  sem_t             rl_waitsem;    /* Used to wait for data */
#endif

  /* The following the poll structures of threads waiting for driver events.
   * The 'struct pollfd_s' reference for each open is also  retained in the
   * f_priv field of the 'struct file'.
   */

  FAR struct pollfd_s *rl_fds;
};

struct ramlog_dev_s
{
  /* The following is the header of the RAM buffer,
   * Store the RAM BUFFER init rl_magic number,
   * and read/write pointers
   */

  FAR struct ramlog_header_s *rl_header;

  uint32_t                   rl_bufsize;     /* Size of the circular buffer */
  uint32_t                   rl_preserve;    /* Max old data bytes to protect */
  dq_queue_t                 rl_queue;       /* The dq of ramlog_user_s */
  struct ramlog_ratelimit_s  rl_ratelimit;   /* The ratelimit for ramlog */
#if CONFIG_RAMLOG_POLLTIMEOUT_MS > 0
  struct wdog_s              rl_wdog;        /* The wdog for poll timeout */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Helper functions */

#ifndef CONFIG_RAMLOG_NONBLOCKING
static void    ramlog_readnotify(FAR struct ramlog_dev_s *priv);
#endif
static void    ramlog_pollnotify(FAR struct ramlog_dev_s *priv);
#if CONFIG_RAMLOG_POLLTIMEOUT_MS > 0
static void    ramlog_timeout_handler(wdparm_t arg);
#endif

/* Character driver methods */

static int     ramlog_file_open(FAR struct file *filep);
static int     ramlog_file_close(FAR struct file *filep);
static ssize_t ramlog_file_read(FAR struct file *filep, FAR char *buffer,
                                size_t buflen);
static ssize_t ramlog_file_write(FAR struct file *filep,
                                 FAR const char *buffer, size_t buflen);
static int     ramlog_file_ioctl(FAR struct file *filep, int cmd,
                                 unsigned long arg);
static int     ramlog_file_poll(FAR struct file *filep,
                                FAR struct pollfd_s *fds, bool setup);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_ramlogfops =
{
  ramlog_file_open,  /* open */
  ramlog_file_close, /* close */
  ramlog_file_read,  /* read */
  ramlog_file_write, /* write */
  NULL,              /* seek */
  ramlog_file_ioctl, /* ioctl */
  NULL,              /* truncate */
  ramlog_file_poll   /* poll */
};

/* This is the pre-allocated buffer used for the console RAM log and/or
 * for the syslogging function.
 */

#ifdef CONFIG_RAMLOG_SYSLOG
#  ifdef RAMLOG_BUFFER_SECTION
static uint32_t g_sysbuffer[CONFIG_RAMLOG_BUFSIZE / 4]
                       locate_data(CONFIG_RAMLOG_BUFFER_SECTION);
#  else
static uint32_t g_sysbuffer[CONFIG_RAMLOG_BUFSIZE / 4];
#  endif

/* This is the device structure for the console or syslogging function.  It
 * must be statically initialized because the RAMLOG ramlog_putc function
 * could be called before the driver initialization logic executes.
 */

static DEFINE_PER_CPU_BMP(struct ramlog_dev_s, g_sysdev) =
{
  (FAR struct ramlog_header_s *)g_sysbuffer,            /* rl_header */
  sizeof(g_sysbuffer) - sizeof(struct ramlog_header_s), /* rl_bufsize */
  CONFIG_RAMLOG_PRESERVE_SIZE,                          /* rl_preserve */
};
#  define g_sysdev this_cpu_var_bmp(g_sysdev)
#endif

#ifdef CONFIG_RAMLOG_DUMP_ON_PANIC
static int ramlog_panic_notifier(FAR struct notifier_block *nb,
                                 unsigned long action,
                                 FAR void *data);

static DEFINE_PER_CPU_BMP(struct notifier_block, g_ramlog_panic_nb) =
{
  .notifier_call = ramlog_panic_notifier,
  .priority      = INT_MIN,
};
#  define g_ramlog_panic_nb this_cpu_var_bmp(g_ramlog_panic_nb)
#endif

static atomic_t g_ramlog_lock_ready;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_RAMLOG_DUMP_ON_PANIC
/****************************************************************************
 * Name: ramlog_dump
 *
 * Description:
 *   Dump the RAMLOG content to serial output using up_nputs.
 *   This function is designed to work in panic context with minimal
 *   stack usage by directly outputting from the ramlog buffer.
 *
 ****************************************************************************/

static void ramlog_dump(void)
{
  FAR struct ramlog_header_s *header = g_sysdev.rl_header;
  uint32_t bufsize = g_sysdev.rl_bufsize;
  uint32_t head;
  uint32_t tail;
  uint32_t used;
  uint32_t pos;
  uint32_t len;

  /* Verify ramlog is initialized */

  if (header->rl_magic != RAMLOG_MAGIC_READY)
    {
      return;
    }

  /* Output begin marker */

  up_puts("\r\n========== RAMLOG DUMP BEGIN ==========\r\n");

  head = header->rl_head;
  tail = header->rl_tail;
  used = head - tail;
  if (used > bufsize)
    {
      tail = head - bufsize;
      used = bufsize;
    }

  /* Apply length limit */

#if CONFIG_RAMLOG_DUMP_ON_PANIC_SIZE > 0
  if (used > CONFIG_RAMLOG_DUMP_ON_PANIC_SIZE)
    {
      up_puts("[TRUNCATED]\r\n");
      tail = head - CONFIG_RAMLOG_DUMP_ON_PANIC_SIZE;
      used = CONFIG_RAMLOG_DUMP_ON_PANIC_SIZE;
    }
#endif

  if (used == 0)
    {
      up_puts("[EMPTY]\r\n");
    }
  else
    {
      /* Calculate actual position in buffer */

      pos = tail % bufsize;
      len = bufsize - pos;

      if (used <= len)
        {
          /* No wrap-around, output in one call */

          up_nputs(&header->rl_buffer[pos], used);
        }
      else
        {
          /* Wrap-around, output in two segments */

          up_nputs(&header->rl_buffer[pos], len);
          up_nputs(header->rl_buffer, used - len);
        }
    }

  /* Output end marker */

  up_puts("\r\n========== RAMLOG DUMP END ==========\r\n");
}

/****************************************************************************
 * Name: ramlog_panic_notifier
 *
 * Description:
 *   Panic notifier callback to dump RAMLOG content.
 *
 ****************************************************************************/

static int ramlog_panic_notifier(FAR struct notifier_block *nb,
                                 unsigned long action,
                                 FAR void *data)
{
  UNUSED(nb);
  UNUSED(data);

  if (action == PANIC_KERNEL_FINAL
#if defined(CONFIG_RAMLOG_DUMP_ON_PANIC_CPUID) && CONFIG_RAMLOG_DUMP_ON_PANIC_CPUID >= 0
      && up_cpu_index() == CONFIG_RAMLOG_DUMP_ON_PANIC_CPUID
#endif
  )
    {
      ramlog_dump();
    }

  return 0;
}
#endif

#if CONFIG_RAMLOG_POLLTIMEOUT_MS > 0
static inline_function
void ramlog_timeout_reset(FAR struct ramlog_dev_s * dev)
{
  /* We need locked to ensure the wdog status and dq status aligned. */

  irqstate_t flags = spin_lock_irqsave(&dev->rl_header->rl_lock);

  if (dq_empty(&dev->rl_queue))
    {
      wd_cancel(&dev->rl_wdog);
    }
  else
    {
      wd_start(&dev->rl_wdog, MSEC2TICK(CONFIG_RAMLOG_POLLTIMEOUT_MS),
               ramlog_timeout_handler, (wdparm_t)dev);
    }

  spin_unlock_irqrestore(&dev->rl_header->rl_lock, flags);
}

static void ramlog_timeout_handler(wdparm_t arg)
{
  FAR struct ramlog_dev_s *dev = (FAR struct ramlog_dev_s *)arg;
  irqstate_t flags;

  flags = spin_lock_irqsave_nopreempt(&dev->rl_header->rl_lock);
  ramlog_pollnotify(dev);
  spin_unlock_irqrestore_nopreempt(&dev->rl_header->rl_lock, flags);
  ramlog_timeout_reset(dev);
}
#else
#  define ramlog_timeout_reset(dev)
#endif

/****************************************************************************
 * Name: ramlog_header_init
 *
 * Description:
 *   Initialize the header of circular buffer.
 *
 * Input Parameters:
 *   driver - The channel of note driver
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

static inline_function void ramlog_header_init(FAR struct ramlog_dev_s *dev)
{
  uint32_t magic;
  irqstate_t flags;
  uint32_t expected;

  /* The ramlog header resides in .noinit memory, so rl_magic and the
   * embedded spinlock survive a software reset. After such a reset, the
   * spinlock may still be in locked state, which would deadlock the first
   * syslog write on every CPU.
   *
   * g_ramlog_lock_ready lives in BSS (zeroed each boot) and is used to
   * reinitialize the .noinit spinlock exactly once per boot via CAS:
   * the winning CPU transitions PENDING -> INPROG, reinitializes the
   * lock, and publishes DONE with release ordering; all other CPUs spin
   * on acquire until they observe DONE.
   *
   * The whole claim/init/publish sequence runs with local IRQs disabled
   * so that a nested interrupt on the winning CPU (e.g. an _info() call
   * while the winner is between the CAS and the release store) cannot
   * re-enter this function, see INPROG, fail the CAS, and then spin
   * forever waiting for its own preempted context to publish DONE.
   */

  flags = irq_save();
  expected = RAMLOG_LOCK_INIT_PENDING;
  if (atomic_cmpxchg_relaxed(&g_ramlog_lock_ready, &expected,
                             RAMLOG_LOCK_INIT_INPROG))
    {
      spin_lock_init(&dev->rl_header->rl_lock);
      atomic_set_release(&g_ramlog_lock_ready, RAMLOG_LOCK_INIT_DONE);
    }

  irq_restore(flags);

  while (atomic_read_acquire(&g_ramlog_lock_ready) !=
         RAMLOG_LOCK_INIT_DONE);

  while ((magic = atomic_read_acquire(&dev->rl_header->rl_magic)) !=
         RAMLOG_MAGIC_READY)
    {
      flags = irq_save();
      while (magic != RAMLOG_MAGIC_INIT &&
             atomic_cmpxchg_relaxed(&dev->rl_header->rl_magic, &magic,
                                    RAMLOG_MAGIC_INIT))
        {
          dev->rl_header->rl_head = 0;
          dev->rl_header->rl_tail = 0;
          atomic_set_release(&dev->rl_header->rl_magic, RAMLOG_MAGIC_READY);
#ifdef CONFIG_RAMLOG_DUMP_ON_PANIC
          panic_notifier_chain_register(&g_ramlog_panic_nb);
#endif
        }

      irq_restore(flags);
    }
}

/****************************************************************************
 * Name: ramlog_ratelimit
 *
 * Description:
 *   Check whether the log is limited.
 *
 * Input Parameters:
 *   dev - The pointer of ramlog device.
 *
 * Returned Value:
 *   True is returned if the log is limited.
 *
 ****************************************************************************/

static bool ramlog_ratelimit(FAR struct ramlog_dev_s *dev)
{
  bool ret;
  clock_t ticks;
  uint32_t seconds;
  FAR struct ramlog_ratelimit_s *limit;

  limit = &dev->rl_ratelimit;

  if (limit->interval == 0)
    {
      return false;
    }

  ticks = clock_systime_ticks();
  seconds = ticks * CONFIG_USEC_PER_TICK / 1000000;

  if (limit->begin == 0)
    {
      limit->begin = seconds;
    }

  /* Reset statistical information */

  if ((seconds - limit->begin) >= limit->interval)
    {
      limit->begin = seconds;
      limit->printed = 0;
    }

  /* Check if the note is limited */

  if (limit->burst && limit->burst > limit->printed)
    {
      limit->printed++;
      ret = false;
    }
  else
    {
      ret = true;
    }

  return ret;
}

/****************************************************************************
 * Name: ramlog_unread
 ****************************************************************************/

static uint32_t ramlog_unread(FAR struct ramlog_dev_s *priv,
                              FAR struct ramlog_user_s *upriv)
{
  uint32_t read = upriv->rl_read;

  if (read < priv->rl_header->rl_tail)
    {
      read = priv->rl_header->rl_tail;
    }

  return priv->rl_header->rl_head - read;
}

/****************************************************************************
 * Name: ramlog_readnotify
 ****************************************************************************/

#ifndef CONFIG_RAMLOG_NONBLOCKING
static void ramlog_readnotify(FAR struct ramlog_dev_s *priv)
{
  FAR dq_entry_t *entry;

  /* Notify all waiting readers that they can read from the FIFO */

  dq_for_every(&priv->rl_queue, entry)
    {
      FAR struct ramlog_user_s *upriv =
        container_of(entry, struct ramlog_user_s, rl_entry);

      for (; ; )
        {
          int semcount = 0;

          nxsem_get_value(&upriv->rl_waitsem, &semcount);
          if (semcount >= 0)
            {
              break;
            }

          nxsem_post(&upriv->rl_waitsem);
        }
    }
}
#endif

/****************************************************************************
 * Name: ramlog_pollnotify
 ****************************************************************************/

static void ramlog_pollnotify(FAR struct ramlog_dev_s *priv)
{
  FAR dq_entry_t *entry;

  /* This function may be called from an interrupt handler */

  dq_for_every(&priv->rl_queue, entry)
    {
      FAR struct ramlog_user_s *upriv =
        container_of(entry, struct ramlog_user_s, rl_entry);

      if (ramlog_unread(priv, upriv) >= upriv->rl_threashold)
        {
          /* Notify all poll/select waiters that they can read from
           * the FIFO
           */

          poll_notify(&upriv->rl_fds, 1, POLLIN);
        }
    }
}

/****************************************************************************
 * Name: ramlog_flush
 ****************************************************************************/

static void ramlog_bufferflush(FAR struct ramlog_dev_s *priv)
{
  FAR dq_entry_t *entry;

  priv->rl_header->rl_head = 0;
  priv->rl_header->rl_tail = 0;

  dq_for_every(&priv->rl_queue, entry)
    {
      FAR struct ramlog_user_s *upriv =
        container_of(entry, struct ramlog_user_s, rl_entry);

      upriv->rl_read = 0;
    }
}

/****************************************************************************
 * Name: ramlog_copybuf
 ****************************************************************************/

static void ramlog_copybuf(FAR struct ramlog_dev_s *priv,
                          FAR const char *buffer, size_t len)
{
  FAR struct ramlog_header_s *header = priv->rl_header;
  FAR char *buf = header->rl_buffer;
  uint32_t offset;
  uint32_t tail;

  if (len <= 0)
    {
      return;
    }

  offset = header->rl_head % priv->rl_bufsize;
  tail = priv->rl_bufsize - offset;

  if (len > tail)
    {
      memcpy(&buf[offset], buffer, tail);
      memcpy(buf, buffer + tail, len - tail);
    }
  else
    {
      memcpy(&buf[offset], buffer, len);
    }

  header->rl_head += len;

  /* Advance tail if buffer is full */

  if (header->rl_head - header->rl_tail > priv->rl_bufsize)
    {
      header->rl_tail = header->rl_head - priv->rl_bufsize;
    }
}

/****************************************************************************
 * Name: ramlog_addbuf
 ****************************************************************************/

static ssize_t ramlog_addbuf(FAR struct ramlog_dev_s *priv,
                             FAR const char *buffer, size_t len)
{
  FAR struct ramlog_header_s *header = priv->rl_header;
  size_t buflen = len;
  irqstate_t flags;

  /* Initialize the ramlog header if it has not been initialized yet. */

#ifdef CONFIG_RAMLOG_SYSLOG
  if (priv == &g_sysdev)
    {
      ramlog_header_init(priv);
    }
#endif

  /* Disable interrupts (in case we are NOT called from interrupt handler).
   *
   * Not the spinlock: spin_lock_irqsave_nopreempt() locks the scheduler,
   * which consults the current task, and on some ports this channel
   * takes syslog output before the task lists exist.  Masking interrupts
   * protects the buffer just as well while there is only one thread of
   * control.
   */

  if (OSINIT_TASK_READY())
    {
      flags = spin_lock_irqsave_nopreempt(&header->rl_lock);
    }
  else
    {
      flags = irq_save();
    }

  if (ramlog_ratelimit(priv))
    {
      if (OSINIT_TASK_READY())
        {
          spin_unlock_irqrestore_nopreempt(&header->rl_lock, flags);
        }
      else
        {
          irq_restore(flags);
        }

      return len;
    }

  if (buflen > priv->rl_bufsize)
    {
      buffer += buflen - priv->rl_bufsize;
      buflen = priv->rl_bufsize;
    }

  uint32_t used = header->rl_head - header->rl_tail;
  uint32_t free = priv->rl_bufsize - used;

  /* Reject if new data would encroach on protected region */

  if (!RAMLOG_IS_OVERWRITE(priv) &&
      buflen + (priv->rl_preserve < used ? priv->rl_preserve : used) > free)
    {
      if (OSINIT_TASK_READY())
        {
          spin_unlock_irqrestore_nopreempt(&header->rl_lock, flags);
        }
      else
        {
          irq_restore(flags);
        }

      return len;
    }

  ramlog_copybuf(priv, buffer, buflen);

  /* Was anything written?  Notify only once the scheduler exists; early
   * boot output reaches here long before it does, and locking a scheduler
   * that is not there yet faults.  The bytes land in the buffer either
   * way.
   */

  if (len > 0 && OSINIT_OS_READY())
    {
#ifndef CONFIG_RAMLOG_NONBLOCKING
      /* Are there threads waiting for read data? */

      ramlog_readnotify(priv);
#endif
      /* Notify all poll/select waiters that they can read from the FIFO */

      ramlog_pollnotify(priv);
    }

  /* We always have to return the number of bytes requested and NOT the
   * number of bytes that were actually written.  Otherwise, callers
   * probably retry, causing same error condition again.
   */

  if (OSINIT_TASK_READY())
    {
      spin_unlock_irqrestore_nopreempt(&header->rl_lock, flags);
    }
  else
    {
      irq_restore(flags);
    }

  ramlog_timeout_reset(priv);
  return len;
}

/****************************************************************************
 * Name: ramlog_read
 ****************************************************************************/

static ssize_t ramlog_file_read(FAR struct file *filep, FAR char *buffer,
                                size_t len)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct ramlog_dev_s *priv = inode->i_private;
  FAR struct ramlog_header_s *header = priv->rl_header;
  FAR struct ramlog_user_s *upriv = filep->f_priv;
  irqstate_t flags;
  uint32_t ncopy;
  ssize_t nread;
  uint32_t tail;
  uint32_t pos;

  flags = spin_lock_irqsave(&header->rl_lock);

  /* Loop until something is read */

  for (nread = 0; (size_t)nread < len; )
    {
      /* Get the next byte from the buffer */

      if (header->rl_head == upriv->rl_read)
        {
          /* The circular buffer is empty. */

          /* If the function be called from an interrupt handler,
           * then just break out of the loop.
           */

          if (up_interrupt_context())
            {
              break;
            }

#ifdef CONFIG_RAMLOG_NONBLOCKING
          /* Return what we have (with zero mean the end-of-file) */

          break;
#else
          int ret;

          /* Did we read anything? */

          if (nread > 0)
            {
              /* Yes.. break out to return what we have. */

              break;
            }

          /* If the driver was opened with O_NONBLOCK option, then don't
           * wait.
           */

          if (filep->f_oflags & O_NONBLOCK)
            {
              nread = -EAGAIN;
              break;
            }

          /* We may now be preempted!  But that should be okay because we
           * have already incremented nwaiters.  Pre-emptions is disabled
           * but will be re-enabled while we are waiting.
           */

          spin_unlock_irqrestore(&header->rl_lock, flags);
          ret = nxsem_wait(&upriv->rl_waitsem);

          /* Did we successfully get the rl_waitsem? */

          if (ret < 0)
            {
              /* No.. nxsem_wait's failed. */

              /* Return the error. We did handle the case where we read
               * anything already before waiting.
               */

              return ret;
            }
          else
            {
              flags = spin_lock_irqsave(&header->rl_lock);
            }
#endif /* CONFIG_RAMLOG_NONBLOCKING */
        }
      else
        {
          /* Clamp read pointer to valid data range [tail, head) */

          if (upriv->rl_read < header->rl_tail)
            {
              upriv->rl_read = header->rl_tail;
            }

          /* The circular buffer is not empty, get the next byte from the
           * tail index.
           */

          pos = upriv->rl_read % priv->rl_bufsize;
          ncopy = header->rl_head - upriv->rl_read;
          tail = priv->rl_bufsize - pos;

          if (ncopy > len - nread)
            {
              ncopy = len - nread;
            }

          if (ncopy > tail)
            {
              memcpy(&buffer[nread], &header->rl_buffer[pos], tail);
              memcpy(&buffer[nread + tail], header->rl_buffer, ncopy - tail);
            }
          else
            {
              memcpy(&buffer[nread], &header->rl_buffer[pos], ncopy);
            }

          upriv->rl_read += ncopy;
          nread += ncopy;

          /* Clear-on-read: in non-overwrite mode, any reader consuming
           * data advances rl_tail so other readers whose rl_read falls
           * behind tail will be clamped on next read.
           */

          if (!RAMLOG_IS_OVERWRITE(priv))
            {
              header->rl_tail = upriv->rl_read;
            }
        }
    }

  spin_unlock_irqrestore(&header->rl_lock, flags);

  /* Return the number of characters actually read */

  return nread;
}

/****************************************************************************
 * Name: ramlog_file_write
 ****************************************************************************/

static ssize_t ramlog_file_write(FAR struct file *filep,
                                 FAR const char *buffer, size_t len)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct ramlog_dev_s *priv = inode->i_private;

  return ramlog_addbuf(priv, buffer, len);
}

/****************************************************************************
 * Name: ramlog_file_ioctl
 ****************************************************************************/

static int ramlog_file_ioctl(FAR struct file *filep, int cmd,
                             unsigned long arg)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct ramlog_dev_s *priv = inode->i_private;
  FAR struct ramlog_user_s *upriv = filep->f_priv;
  FAR struct ramlog_header_s *header = priv->rl_header;
  irqstate_t flags;
  int ret = 0;

  flags = spin_lock_irqsave(&header->rl_lock);

  switch (cmd)
    {
      case FIONREAD:
        *(FAR int *)((uintptr_t)arg) = ramlog_unread(priv, upriv);
        break;
      case PIPEIOC_POLLINTHRD:
        upriv->rl_threashold = (uint32_t)arg;
        break;
      case PIPEIOC_GETSIZE:
        if (arg == 0)
          {
            ret = -EINVAL;
          }
        else
          {
            *(FAR unsigned int *)arg = priv->rl_bufsize;
          }
        break;
      case SYSLOGIOC_CLEAR:
        ramlog_bufferflush(priv);
        break;
      case SYSLOGIOC_SETPRESERVE:
        priv->rl_preserve = (uint32_t)arg;
        break;

      case SYSLOGIOC_SETRATELIMIT:
        if (arg == 0)
          {
            ret = -EINVAL;
          }
        else
          {
            FAR struct syslog_ratelimit_s *limit =
              (FAR struct syslog_ratelimit_s *)arg;

            priv->rl_ratelimit.interval = limit->interval;
            priv->rl_ratelimit.burst = limit->burst;
            ret = 0;
          }
        break;

      case SYSLOGIOC_GETRATELIMIT:
        if (arg == 0)
          {
            ret = -EINVAL;
          }
        else
          {
            FAR struct syslog_ratelimit_s *limit =
              (FAR struct syslog_ratelimit_s *)arg;

            limit->interval = priv->rl_ratelimit.interval;
            limit->burst = priv->rl_ratelimit.burst;
            ret = 0;
          }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  spin_unlock_irqrestore(&header->rl_lock, flags);
  return ret;
}

/****************************************************************************
 * Name: ramlog_file_poll
 ****************************************************************************/

static int ramlog_file_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                            bool setup)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct ramlog_dev_s *priv = inode->i_private;
  FAR struct ramlog_user_s *upriv = filep->f_priv;
  FAR struct ramlog_header_s *header = priv->rl_header;
  pollevent_t eventset = POLLOUT;
  irqstate_t flags;

  /* Get exclusive access to the poll structures */

  flags = spin_lock_irqsave(&header->rl_lock);

  /* Are we setting up the poll?  Or tearing it down? */

  if (setup)
    {
      /* This is a request to set up the poll.  Find an available
       * slot for the poll structure reference.
       */

      if (!upriv->rl_fds)
        {
          upriv->rl_fds = fds;
          fds->priv     = &upriv->rl_fds;
        }

      /* Should immediately notify on any of the requested events? */

      /* Check if the receive buffer is not empty. */

      if (ramlog_unread(priv, upriv) >= upriv->rl_threashold)
        {
          eventset |= POLLIN;
        }

      spin_unlock_irqrestore(&header->rl_lock, flags);
      poll_notify(&fds, 1, eventset);
    }
  else if (fds->priv)
    {
      /* This is a request to tear down the poll. */

      FAR struct pollfd_s **slot = (FAR struct pollfd_s **)fds->priv;

      /* Remove all memory of the poll setup */

      *slot     = NULL;
      fds->priv = NULL;
      spin_unlock_irqrestore(&header->rl_lock, flags);
    }
  else
    {
      spin_unlock_irqrestore(&header->rl_lock, flags);
    }

  ramlog_timeout_reset(priv);
  return 0;
}

/****************************************************************************
 * Name: ramlog_file_open
 ****************************************************************************/

static int ramlog_file_open(FAR struct file *filep)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct ramlog_dev_s *priv = inode->i_private;
  FAR struct ramlog_header_s *header = priv->rl_header;
  FAR struct ramlog_user_s *upriv;
  irqstate_t flags;

  upriv = kmm_zalloc(sizeof(FAR struct ramlog_user_s));
  if (upriv == NULL)
    {
      return -ENOMEM;
    }

  upriv->rl_threashold = CONFIG_RAMLOG_POLLTHRESHOLD;
#ifndef CONFIG_RAMLOG_NONBLOCKING
  nxsem_init(&upriv->rl_waitsem, 0, 0);
#endif

  flags = spin_lock_irqsave(&header->rl_lock);
  dq_addlast(&upriv->rl_entry, &priv->rl_queue);
  upriv->rl_read = header->rl_tail;
  spin_unlock_irqrestore(&header->rl_lock, flags);

  filep->f_priv = upriv;
  return 0;
}

/****************************************************************************
 * Name: ramlog_file_close
 ****************************************************************************/

static int ramlog_file_close(FAR struct file *filep)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct ramlog_dev_s *priv = inode->i_private;
  FAR struct ramlog_user_s *upriv = filep->f_priv;
  FAR struct ramlog_header_s *header = priv->rl_header;
  irqstate_t flags;

  flags = spin_lock_irqsave(&header->rl_lock);
  dq_rem(&upriv->rl_entry, &priv->rl_queue);
  spin_unlock_irqrestore(&header->rl_lock, flags);

#ifndef CONFIG_RAMLOG_NONBLOCKING
  nxsem_destroy(&upriv->rl_waitsem);
#endif
  kmm_free(upriv);
  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ramlog_register
 *
 * Description:
 *   Create the RAM logging device and register it at the specified path.
 *
 ****************************************************************************/

int ramlog_register(FAR const char *devpath, FAR char *buffer, size_t buflen)
{
  FAR struct ramlog_dev_s *priv;
  int ret = -ENOMEM;

  /* Sanity checking */

  DEBUGASSERT(devpath && buffer && buflen > sizeof(struct ramlog_header_s));

  /* Allocate a RAM logging device structure */

  priv = kmm_zalloc(sizeof(struct ramlog_dev_s));
  if (priv != NULL)
    {
      /* Initialize the non-zero values in the RAM logging device structure */

      priv->rl_bufsize = buflen - sizeof(struct ramlog_header_s);
      priv->rl_header = (FAR struct ramlog_header_s *)buffer;
      priv->rl_preserve = CONFIG_RAMLOG_PRESERVE_SIZE;

      /* Initialize the ramlog header if it has not been initialized yet. */

      ramlog_header_init(priv);

      /* Register the character driver */

      ret = register_driver(devpath, &g_ramlogfops, 0600, priv);
      if (ret < 0)
        {
          kmm_free(priv);
        }
    }

  return ret;
}

/****************************************************************************
 * Name: ramlog_syslog_register
 *
 * Description:
 *   Use a pre-allocated RAM logging device and register it at the path
 *   specified by CONFIG_RAMLOG_SYSLOG
 *
 ****************************************************************************/

#ifdef CONFIG_RAMLOG_SYSLOG
void ramlog_syslog_register(void)
{
  /* Register the syslog character driver */

  register_driver(CONFIG_SYSLOG_DEVPATH, &g_ramlogfops, 0600, &g_sysdev);
}
#endif

/****************************************************************************
 * Name: ramlog_putc
 *
 * Description:
 *   This is the low-level system logging interface.
 *
 ****************************************************************************/

#ifdef CONFIG_RAMLOG_SYSLOG
int ramlog_putc(FAR syslog_channel_t *channel, int ch)
{
  char cch = ch;

  UNUSED(channel);

  /* Add the character to the RAMLOG */

  ramlog_addbuf(&g_sysdev, &cch, 1);

  /* Return the character added on success */

  return ch;
}

ssize_t ramlog_write(FAR syslog_channel_t *channel,
                     FAR const char *buffer, size_t buflen)
{
  return ramlog_addbuf(&g_sysdev, buffer, buflen);
}
#endif

#endif /* CONFIG_RAMLOG */
