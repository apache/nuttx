/****************************************************************************
 * drivers/serial/serial.c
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

#include <ctype.h>
#include <sys/types.h>
#include <sys/param.h>
#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include <unistd.h>
#include <string.h>
#include <fcntl.h>
#include <poll.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>
#include <spawn.h>
#include <libgen.h>

#include <nuttx/irq.h>
#include <nuttx/ascii.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/init.h>
#include <nuttx/sched.h>
#include <nuttx/signal.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/uio.h>
#include <nuttx/cancelpt.h>
#include <nuttx/serial/serial.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/power/pm.h>
#include <nuttx/wqueue.h>
#include <nuttx/kthread.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Check watermark levels */

#if defined(CONFIG_SERIAL_IFLOWCONTROL) && \
    defined(CONFIG_SERIAL_IFLOWCONTROL_WATERMARKS)
#  if CONFIG_SERIAL_IFLOWCONTROL_LOWER_WATERMARK < 1
#    warning CONFIG_SERIAL_IFLOWCONTROL_LOWER_WATERMARK too small
#  endif
#  if CONFIG_SERIAL_IFLOWCONTROL_UPPER_WATERMARK > 99
#    warning CONFIG_SERIAL_IFLOWCONTROL_UPPER_WATERMARK too large
#  endif
#  if CONFIG_SERIAL_IFLOWCONTROL_LOWER_WATERMARK >= CONFIG_SERIAL_IFLOWCONTROL_UPPER_WATERMARK
#    warning CONFIG_SERIAL_IFLOWCONTROL_LOWER_WATERMARK too large
#    warning Must be less than CONFIG_SERIAL_IFLOWCONTROL_UPPER_WATERMARK
#  endif
#endif

/* Timing */

#define POLL_DELAY_USEC 1000

/* States for the local-echo VT100/ANSI escape sequence detector used by
 * uart_readv() below (dev->escape).  This does not interpret the
 * sequence, it only decides how many bytes to swallow from the local
 * echo so that raw escape sequences typed by the user are not rendered
 * as visible garbage; the sequence bytes themselves are still delivered
 * to the reader unmodified either way.
 *
 * Two forms are recognized:
 *
 *   CSI: ESC '[' <zero or more parameter/intermediate bytes, 0x20-0x3f>
 *        <one final byte, 0x40-0x7e>
 *        e.g. ESC[D (left arrow), ESC[3~ (Delete), ESC[1;5D (Ctrl+Left)
 *
 *   SS3: ESC 'O' <one final byte>
 *        e.g. ESC O F (End, as sent by xterm and many other terminals
 *        that otherwise use CSI for the plain arrow keys)
 *
 * Any other byte following ESC is treated as an unrecognized two-byte
 * "ESC x" sequence; 'x' itself is echoed normally, as before.
 */

#ifdef CONFIG_SERIAL_ESCAPE_FILTER
#  define UART_ESCAPE_NONE  0  /* Not in an escape sequence */
#  define UART_ESCAPE_START 1  /* Saw ESC, waiting for '[', 'O', or other */
#  define UART_ESCAPE_CSI   2  /* Saw "ESC [", consuming CSI bytes */
#  define UART_ESCAPE_SS3   3  /* Saw "ESC O", waiting for the final byte */
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Poll support */

static void    uart_poll_notify(FAR uart_dev_t *dev, unsigned int min,
                                unsigned int max, pollevent_t eventset);

/* Write support */

static ssize_t uart_putxmitbuf(FAR uart_dev_t *dev, FAR const char *buf,
                               size_t len, bool oktoblock);
static int     uart_putxmitchar(FAR uart_dev_t *dev, int ch,
                                bool oktoblock);
static inline ssize_t uart_irqwrite(FAR uart_dev_t *dev,
                                    FAR const char *buffer,
                                    size_t buflen, bool oktoblock);
static inline ssize_t uart_irqwritev(FAR uart_dev_t *dev,
                                     FAR struct uio *uio, bool oktoblock);
static int     uart_tcdrain(FAR uart_dev_t *dev,
                            bool cancelable, clock_t timeout);

#ifdef CONFIG_SERIAL_BREAK
static int     uart_tcsendbreak(FAR uart_dev_t *dev,
                                FAR struct file *filep,
                                unsigned int ms);
#endif

/* Character driver methods */

static int     uart_open(FAR struct file *filep);
static int     uart_close(FAR struct file *filep);
static ssize_t uart_readv(FAR struct file *filep, FAR struct uio *uio);
static ssize_t uart_writev(FAR struct file *filep, FAR struct uio *uio);
static int     uart_ioctl(FAR struct file *filep,
                          int cmd, unsigned long arg);
static int     uart_poll(FAR struct file *filep,
                         FAR struct pollfd_s *fds, bool setup);
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int     uart_unlink(FAR struct inode *inode);
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_TTY_LAUNCH_ENTRY
/* Lanch program entry, this must be supplied by the application. */

int CONFIG_TTY_LAUNCH_ENTRYPOINT(int argc, FAR char *argv[]);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_serialops =
{
  uart_open,    /* open */
  uart_close,   /* close */
  NULL,         /* read */
  NULL,         /* write */
  NULL,         /* seek */
  uart_ioctl,   /* ioctl */
  NULL,         /* truncate */
  uart_poll,    /* poll */
  uart_readv,   /* readv */
  uart_writev   /* writev */
#ifdef CONFIG_FS_FILEMAP
  , NULL        /* mmap */
#endif
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  , uart_unlink /* unlink */
#endif
};

#ifdef CONFIG_TTY_LAUNCH
static struct work_s g_serial_work;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: uart_is_termios_hw_change
 *
 * Description:
 *   Return > 0 if termios hw changed, 0 if unchanged, or -EINVAL
 *   if the requested baud rate is invalid.
 *
 ****************************************************************************/

static int uart_is_termios_hw_change(FAR struct file *filep,
                                     FAR const struct termios *new)
{
  FAR struct inode *inode = filep->f_inode;
  FAR uart_dev_t *dev = inode->i_private;
  struct termios old;
  int ret;

  if (new == NULL)
    {
      return 0;
    }

  memset(&old, 0, sizeof(old));
  ret = dev->ops->ioctl(filep, TCGETS, (unsigned long)(uintptr_t)&old);
  if (ret >= 0)
    {
      if (old.c_speed != new->c_speed)
        {
          if (new->c_speed < 2 || new->c_speed > (UINT32_MAX >> 5))
            {
              return -EINVAL;
            }

          return 1;
        }

      if ((old.c_cflag ^ new->c_cflag) & ~(HUPCL | CREAD | CLOCAL))
        {
          return 1;
        }
    }

  return 0;
}

/****************************************************************************
 * Name: uart_poll_notify
 ****************************************************************************/

static void uart_poll_notify(FAR uart_dev_t *dev, unsigned int min,
                             unsigned int max, pollevent_t eventset)
{
  irqstate_t flags;

  DEBUGASSERT(max > min && max - min <= CONFIG_SERIAL_NPOLLWAITERS);

  flags = uart_spinlock(dev, true);

  /* Notify the fds in range dev->fds[min] - dev->fds[max] */

  poll_notify(&dev->fds[min], max - min, eventset);

  uart_spinunlock(dev, true, flags);
}

/****************************************************************************
 * Name: uart_putxmitbuf
 *
 * Description:
 *   Copy up to 'len' bytes from 'buf' into the TX ring buffer,
 *   blocking (when 'oktoblock' is true) to wait for free space.  Data is
 *   moved in bulk with memcpy over the contiguous free region, removing the
 *   per-byte call/branch overhead of adding one character at a time.  This
 *   dominates large raw-mode writes (e.g. block transfers to USB CDC/ACM).
 *
 *   Concurrency: dev->xmit.head is owned by the writer under xmit.lock,
 *   which the caller must hold.  dev->xmit.tail only advances on the drain
 *   side, so reading a stale tail only underestimates the free space (safe,
 *   never overwrites unread data).
 *
 * Returned Value:
 *   The number of bytes copied into the TX buffer.  If no byte at all could
 *   be copied, a negated errno value is returned instead (-EINTR if a signal
 *   was received, -ENOTCONN if a removable device was disconnected, or
 *   -EAGAIN if non-blocking and the buffer is full).
 *
 ****************************************************************************/

static ssize_t uart_putxmitbuf(FAR uart_dev_t *dev, FAR const char *buf,
                               size_t len, bool oktoblock)
{
  size_t nwritten = 0;
  irqstate_t flags;
  int nexthead;
  int ret;

  /* Loop until all data has been added to the TX buffer (or we stop early
   * because of an error or a full buffer in non-blocking mode).
   */

  while (nwritten < len)
    {
      int head = dev->xmit.head;
      int tail = dev->xmit.tail;
      size_t space;
      size_t chunk;

      /* Determine the contiguous free space at the head of the ring
       * buffer.
       */

      if (dev->xmit.buffer == NULL)
        {
          space = 0;
        }
      else if (head >= tail)
        {
          /* Contiguous space up to the physical end of the buffer.  If tail
           * is at 0, leave the final slot free so that head == tail keeps
           * meaning "empty".
           */

          space = dev->xmit.size - head;
          if (tail == 0)
            {
              space -= 1;
            }
        }
      else
        {
          space = tail - head - 1;
        }

      if (space > 0)
        {
          /* Copy as much as fits into the contiguous region, then advance
           * (and wrap) the head pointer.
           */

          chunk = MIN(space, len - nwritten);
          memcpy(&dev->xmit.buffer[head], &buf[nwritten], chunk);

          head += chunk;
          if (head >= dev->xmit.size)
            {
              head = 0;
            }

          dev->xmit.head = head;
          nwritten      += chunk;
          continue;
        }

      /* The TX buffer is full (or not yet available).  Should we block,
       * waiting for the hardware to remove some data from the TX buffer?
       */

      if (!oktoblock)
        {
          /* The caller has requested that we not block for data.  Return the
           * count copied so far, or -EAGAIN if nothing was copied.
           */

          return nwritten > 0 ? nwritten : -EAGAIN;
        }

      /* The following steps must be atomic with respect to serial interrupt
       * handling.
       */

      flags = uart_spinlock(dev, true);

      /* Check again...  In certain race conditions an interrupt may have
       * occurred between the test at the top of the loop and entering the
       * critical section and the TX buffer may no longer be full.
       *
       * NOTE: On certain devices, such as USB CDC/ACM, the entire TX buffer
       * may have been emptied in this race condition.  In that case, the
       * logic would hang below waiting for space in the TX buffer without
       * this test.
       */

      if (dev->xmit.buffer == NULL)
        {
          nexthead = dev->xmit.tail;
        }
      else
        {
          nexthead = dev->xmit.head + 1;
          if (nexthead >= dev->xmit.size)
            {
              nexthead = 0;
            }
        }

      if (nexthead != dev->xmit.tail)
        {
          /* Space is available again; retry the copy. */

          uart_spinunlock(dev, true, flags);
          continue;
        }

#ifdef CONFIG_SERIAL_REMOVABLE
      /* Check if the removable device is no longer connected while we have
       * interrupts off.  We do not want the transition to occur as a race
       * condition before we begin the wait.
       */

      if (dev->disconnected)
        {
          uart_spinunlock(dev, true, flags);
          return nwritten > 0 ? nwritten : -ENOTCONN;
        }
#endif

      /* Wait for some characters to be sent from the buffer with the TX
       * interrupt enabled.  When the TX interrupt is enabled,
       * uart_xmitchars() should execute and remove some of the data from
       * the TX buffer.
       *
       * NOTE that interrupts will be re-enabled while we wait for the
       * semaphore.
       */

#ifdef CONFIG_SERIAL_TXDMA
      uart_dmatxavail(dev);
#endif
      uart_enabletxint(dev);
      uart_spinunlock(dev, true, flags);
      ret = nxsem_wait(&dev->xmitsem);
      flags = uart_spinlock(dev, true);
      uart_disabletxint(dev);
      uart_spinunlock(dev, true, flags);

#ifdef CONFIG_SERIAL_REMOVABLE
      /* Check if the removable device was disconnected while we were
       * waiting.
       */

      if (dev->disconnected)
        {
          return nwritten > 0 ? nwritten : -ENOTCONN;
        }
#endif

      /* Check if we were awakened by signal. */

      if (ret < 0)
        {
          /* A signal received while waiting for the xmit buffer to become
           * non-full will abort the transfer.
           */

          return nwritten > 0 ? nwritten : ret;
        }
    }

  return nwritten;
}

/****************************************************************************
 * Name: uart_putxmitchar
 ****************************************************************************/

static inline
int uart_putxmitchar(FAR uart_dev_t *dev, int ch, bool oktoblock)
{
  ssize_t nsent;
  char c = ch;

  /* Forward the single character to the batch helper. */

  nsent = uart_putxmitbuf(dev, &c, 1, oktoblock);
  return nsent < 0 ? nsent : OK;
}

/****************************************************************************
 * Name: uart_putc
 ****************************************************************************/

static inline size_t uart_putchars(FAR uart_dev_t *dev,
                                   FAR const void *buf, size_t len,
                                   bool oktoblock)
{
  FAR const char *pbuf = buf;
  size_t remaining = len;

  while (remaining > 0)
    {
      if (!uart_txready(dev))
        {
          /* Not ready.  When the caller cannot block (a non-blocking
           * drain, e.g. from a wdog callback), stop and report the short
           * write rather than busy-poll with interrupts masked.
           */

          if (!oktoblock)
            {
              break;
            }

          continue;
        }

      if (dev->ops->sendbuf)
        {
          ssize_t ret = uart_sendbuf(dev, pbuf, remaining);

          if (ret > 0)
            {
              pbuf += ret;
              remaining -= ret;
            }
          else if (!oktoblock)
            {
              /* txready raced and sendbuf took nothing; stop rather than
               * spin, since !oktoblock means a bounded call.
               */

              break;
            }
        }
      else
        {
          uart_send(dev, *pbuf++);
          remaining--;
        }
    }

#ifdef CONFIG_SERIAL_TXDMA
  if (dev->xmit.head != dev->xmit.tail)
    {
      uart_dmatxavail(dev);
    }
#endif

  return len - remaining;
}

/****************************************************************************
 * Name: uart_irqwrite
 ****************************************************************************/

static inline ssize_t uart_irqwrite(FAR uart_dev_t *dev,
                                    FAR const char *buffer,
                                    size_t buflen, bool oktoblock)
{
  bool opost = (dev->termios.oflag & OPOST) != 0;
  size_t offset = 0;
  size_t nput;

  /* Do output post-processing: locate the next character that requires
   * translation (CR under OCRNL, NL under ONLCR), emit the run of ordinary
   * bytes before it in one go, then emit the translation.  When no
   * translation is enabled the whole buffer is written in a single call.
   */

  while (offset < buflen)
    {
      FAR const char *special = NULL;
      size_t nsent = buflen - offset;
      char out[2];

      if (opost && (dev->termios.oflag & OCRNL) != 0)
        {
          special = memchr(&buffer[offset], '\r', nsent);
        }

      if (opost && (dev->termios.oflag & ONLCR) != 0)
        {
          FAR const char *nl = memchr(&buffer[offset], '\n', nsent);

          if (nl != NULL && (special == NULL || nl < special))
            {
              special = nl;
            }
        }

      if (special != NULL)
        {
          nsent = special - &buffer[offset];
        }

      nput = uart_putchars(dev, &buffer[offset], nsent, oktoblock);
      offset += nput;
      if (nput < nsent)
        {
          /* !oktoblock stall partway; report what got out. */

          return offset > 0 ? offset : -EAGAIN;
        }

      if (special == NULL)
        {
          break;
        }

      nsent = uart_termios_out_char(&dev->termios, buffer[offset],
                                    out, sizeof(out));
      if (uart_putchars(dev, out, nsent, oktoblock) != nsent)
        {
          return offset > 0 ? offset : -EAGAIN;
        }

      offset += 1;
    }

  if (offset == 0 && buflen > 0)
    {
      return -EAGAIN;
    }

  return offset;
}

/****************************************************************************
 * Name: uart_irqwritev
 ****************************************************************************/

static inline ssize_t uart_irqwritev(FAR uart_dev_t *dev,
                                     FAR struct uio *uio, bool oktoblock)
{
  ssize_t error = 0;
  ssize_t total = 0;
  int iovcnt = uio->uio_iovcnt;
  int i;

  for (i = 0; i < iovcnt; i++)
    {
      const struct iovec *iov = &uio->uio_iov[i];
      ssize_t written;

      if (iov->iov_len == 0)
        {
          continue;
        }

      written = uart_irqwrite(dev, iov->iov_base, iov->iov_len, oktoblock);

      if (written < 0)
        {
          error = written;
          break;
        }

      if (SSIZE_MAX - total < written)
        {
          error = -EOVERFLOW;
          break;
        }

      total += written;

      if (written < iov->iov_len)
        {
          /* !oktoblock stall; stop rather than reorder later iovecs. */

          break;
        }
    }

  if (error != 0 && total == 0)
    {
      return error;
    }

  return total;
}

/****************************************************************************
 * Name: uart_tcdrain
 *
 * Description:
 *   Block further TX input.
 *   Wait until all data has been transferred from the TX buffer and
 *   until the hardware TX FIFOs are empty.
 *
 ****************************************************************************/

static int uart_tcdrain(FAR uart_dev_t *dev,
                        bool cancelable, clock_t timeout)
{
  int ret;

  /* tcdrain is a cancellation point */

  if (cancelable && enter_cancellation_point())
    {
#ifdef CONFIG_CANCELLATION_POINTS
      /* If there is a pending cancellation, then do not perform
       * the wait.  Exit now with ECANCELED.
       */

      leave_cancellation_point();
      return -ECANCELED;
#endif
    }

  /* Get exclusive access to the to dev->xmit.  We cannot permit new data to
   * be written while we are trying to flush the old data.
   *
   * A signal received while waiting for access to the xmit.head will abort
   * the operation with EINTR.
   */

  ret = nxmutex_lock(&dev->xmit.lock);
  if (ret >= 0)
    {
      irqstate_t flags;
      clock_t start;
      clock_t elapsed;

      /* Take a single timestamp.  The caller-supplied timeout bounds the
       * total time spent in this function, covering both the xmit-buffer
       * drain wait below and the FIFO-empty polling loop further down.
       */

      start = clock_systime_ticks();

      /* Trigger emission to flush the contents of the tx buffer */

      flags = uart_spinlock(dev, true);

#ifdef CONFIG_SERIAL_REMOVABLE
      /* Check if the removable device is no longer connected while we have
       * interrupts off.  We do not want the transition to occur as a race
       * condition before we begin the wait.
       */

      if (dev->disconnected)
        {
          dev->xmit.tail = dev->xmit.head;  /* Drop the buffered TX data */
          ret = -ENOTCONN;
        }
      else
#endif
        {
          /* Continue waiting while the TX buffer is not empty.  The wait is
           * bounded by the caller-supplied timeout so this loop cannot hang
           * indefinitely (e.g. on hardware-flow-control stalls).  The caller
           * may still call tcflush() to discard the buffered Tx data on
           * timeout.
           */

          ret = OK;
          while (ret >= 0 && dev->xmit.head != dev->xmit.tail)
            {
              /* Wait for some characters to be sent from the buffer with
               * the TX interrupt enabled.  When the TX interrupt is
               * enabled, uart_xmitchars() should execute and remove some
               * of the data from the TX buffer.  We may have to wait several
               * times for the TX buffer to be entirely emptied.
               *
               * NOTE that interrupts will be re-enabled while we wait for
               * the semaphore.
               */

#ifdef CONFIG_SERIAL_TXDMA
              uart_dmatxavail(dev);
#endif
              uart_enabletxint(dev);
              uart_spinunlock(dev, true, flags);

              elapsed = clock_systime_ticks() - start;
              if (elapsed >= timeout)
                {
                  ret = -ETIMEDOUT;
                }
              else
                {
                  ret = nxsem_tickwait(&dev->xmitsem, timeout - elapsed);
                }

              flags = uart_spinlock(dev, true);
              uart_disabletxint(dev);
            }
        }

      uart_spinunlock(dev, true, flags);

      /* The TX buffer is empty (or an error occurred).  But there still may
       * be data in the UART TX FIFO.  We get no asynchronous indication of
       * this event, so we have to do a busy wait poll.
       */

      /* REVISIT: This is a kludge.  The correct fix would be add an
       * interface to the lower half driver so that the tcflush() operation
       * all also cause the lower half driver to clear and reset the Tx FIFO.
       */

      if (ret >= 0)
        {
          while (!uart_txempty(dev))
            {
              nxsched_usleep(POLL_DELAY_USEC);

              /* Check for a timeout */

              elapsed = clock_systime_ticks() - start;
              if (elapsed >= timeout)
                {
                  nxmutex_unlock(&dev->xmit.lock);
                  if (cancelable)
                    {
                      leave_cancellation_point();
                    }

                  return -ETIMEDOUT;
                }
            }
        }

      nxmutex_unlock(&dev->xmit.lock);
    }

  if (cancelable)
    {
      leave_cancellation_point();
    }

  return ret;
}

#ifdef CONFIG_SERIAL_BREAK
/****************************************************************************
 * Name: uart_tcsendbreak
 *
 * Description:
 *   Request a serial line Break by calling the lower half driver's
 *   BSD-compatible Break IOCTLs TIOCSBRK and TIOCCBRK, with a sleep of the
 *   specified duration between them.
 *
 * Input Parameters:
 *   dev      - Serial device.
 *   filep    - Required for issuing lower half driver IOCTL call.
 *   ms       - If non-zero, duration of the Break in milliseconds; if
 *              zero, duration is 400 milliseconds.
 *
 * Returned Value:
 *   0 on success or a negated errno value on failure.
 *
 ****************************************************************************/

static int uart_tcsendbreak(FAR uart_dev_t *dev, FAR struct file *filep,
                            unsigned int ms)
{
  int ret;

  /* REVISIT: Do we need to perform the equivalent of tcdrain() before
   * beginning the Break to avoid corrupting the transmit data? If so, note
   * that just calling uart_tcdrain() here would create a race condition,
   * since new transmit data could be written after uart_tcdrain() returns
   * but before we re-acquire the dev->xmit.lock here. Therefore, we would
   * need to refactor the functional portion of uart_tcdrain() to a separate
   * function and call it from both uart_tcdrain() and uart_tcsendbreak()
   * in critical section and with xmit lock already held.
   */

  if (dev->ops->ioctl)
    {
      ret = nxmutex_lock(&dev->xmit.lock);
      if (ret >= 0)
        {
          /* Request lower half driver to start the Break */

          ret = dev->ops->ioctl(filep, TIOCSBRK, 0);
          if (ret >= 0)
            {
              /* Wait 400 ms or the requested Break duration */

              nxsched_usleep((ms == 0) ? 400000 : ms * 1000);

              /* Request lower half driver to end the Break */

              ret = dev->ops->ioctl(filep, TIOCCBRK, 0);
            }
        }

      nxmutex_unlock(&dev->xmit.lock);
    }
  else
    {
      /* With no lower half IOCTL, we cannot request Break at all. */

      ret = -ENOTTY;
    }

  return ret;
}
#endif

/****************************************************************************
 * Name: uart_open
 *
 * Description:
 *   This routine is called whenever a serial port is opened.
 *
 ****************************************************************************/

static int uart_open(FAR struct file *filep)
{
  FAR struct inode *inode = filep->f_inode;
  FAR uart_dev_t   *dev   = inode->i_private;
  uint16_t          tmp;
  int               ret;

  /* If the port is the middle of closing, wait until the close is finished.
   * If a signal is received while we are waiting, then return EINTR.
   */

  ret = nxmutex_lock(&dev->closelock);
  if (ret < 0)
    {
      /* A signal received while waiting for the last close operation. */

      return ret;
    }

#ifdef CONFIG_SERIAL_REMOVABLE
  /* If the removable device is no longer connected, refuse to open the
   * device.  We check this after obtaining the close semaphore because
   * we might have been waiting when the device was disconnected.
   */

  if (dev->disconnected)
    {
      ret = -ENOTCONN;
      goto errout_with_lock;
    }
#endif

  /* Start up serial port */

  /* Increment the count of references to the device. */

  tmp = dev->open_count + 1;
  if (tmp == 0)
    {
      /* More than 65535 opens; uint16_t overflows to zero */

      ret = -EMFILE;
      goto errout_with_lock;
    }

  /* Check if this is the first time that the driver has been opened. */

  if (tmp == 1)
    {
      irqstate_t flags = uart_spinlock(dev, false);

      /* If this is the console, then the UART has already been
       * initialized.
       */

      if (!dev->isconsole)
        {
          /* Perform one time hardware initialization */

          ret = uart_setup(dev);
          if (ret < 0)
            {
              uart_spinunlock(dev, false, flags);
              goto errout_with_lock;
            }
        }

      /* In any event, we do have to configure for interrupt driven mode of
       * operation.  Attach the hardware IRQ(s). Hmm.. should shutdown() the
       * the device in the rare case that uart_attach() fails, tmp==1, and
       * this is not the console.
       */

      ret = uart_attach(dev);
      if (ret < 0)
        {
          if (!dev->isconsole)
            {
              uart_shutdown(dev);
            }

          uart_spinunlock(dev, false, flags);
          goto errout_with_lock;
        }

#ifdef CONFIG_SERIAL_RXDMA
      /* Notify DMA that there is free space in the RX buffer */

      uart_dmarxfree(dev);
#endif

      /* Enable the RX interrupt */

      uart_enablerxint(dev);
      uart_spinunlock(dev, false, flags);
    }

  /* Save the new open count on success */

  dev->open_count = tmp;

errout_with_lock:
  nxmutex_unlock(&dev->closelock);
  return ret;
}

/****************************************************************************
 * Name: uart_close
 *
 * Description:
 *   This routine is called when the serial port gets closed.
 *   It waits for the last remaining data to be sent.
 *
 ****************************************************************************/

static int uart_close(FAR struct file *filep)
{
  FAR struct inode *inode = filep->f_inode;
  FAR uart_dev_t   *dev   = inode->i_private;
  irqstate_t        flags;

  /* Get exclusive access to the close semaphore (to synchronize open/close
   * operations.
   * NOTE: that we do not let this wait be interrupted by a signal.
   * Technically, we should, but almost no one every checks the return value
   * from close() so we avoid a potential memory leak by ignoring signals in
   * this case.
   */

  nxmutex_lock(&dev->closelock);
  if (dev->open_count > 1)
    {
      dev->open_count--;
      nxmutex_unlock(&dev->closelock);
      return OK;
    }

  /* There are no more references to the port */

  dev->open_count = 0;

  /* Stop accepting input */

  uart_disablerxint(dev);

  /* Prevent blocking if the device is opened with O_NONBLOCK */

  if ((filep->f_oflags & O_NONBLOCK) == 0)
    {
      /* Now we wait for the transmit buffer(s) to clear */

      uart_tcdrain(dev, false, 4 * TICK_PER_SEC);
    }

  /* Free the IRQ and disable the UART */

  flags = uart_spinlock(dev, false);
  uart_detach(dev);                  /* Detach interrupts */

  /* Check for the serial console UART */

  if (!dev->isconsole)
    {
      uart_shutdown(dev);            /* Disable the UART */
    }

  uart_spinunlock(dev, false, flags);

  /* Wake up read and poll functions */

  uart_datareceived(dev);

  /* We need to re-initialize the semaphores if this is the last close
   * of the device, as the close might be caused by pthread_cancel() of
   * a thread currently blocking on any of them.
   */

  uart_reset_sem(dev);

  if (dev->unlinked)
    {
      nxmutex_unlock(&dev->closelock);
      nxmutex_destroy(&dev->xmit.lock);
      nxmutex_destroy(&dev->recv.lock);
      nxmutex_destroy(&dev->closelock);
      nxsem_destroy(&dev->xmitsem);
      nxsem_destroy(&dev->recvsem);
      uart_release(dev);
      return OK;
    }

  nxmutex_unlock(&dev->closelock);
  return OK;
}

/****************************************************************************
 * Name: uart_readv
 ****************************************************************************/

static ssize_t uart_readv(FAR struct file *filep, FAR struct uio *uio)
{
  FAR struct inode *inode = filep->f_inode;
  FAR uart_dev_t *dev = inode->i_private;
  FAR struct uart_buffer_s *rxbuf = &dev->recv;
#ifdef CONFIG_SERIAL_IFLOWCONTROL_WATERMARKS
  unsigned int nbuffered;
  unsigned int watermark;
#endif
  irqstate_t flags;
  ssize_t recvd = 0;
  ssize_t buflen;
  bool echoed = false;
  bool rawmode;
  sbuf_size_t head;
  sbuf_size_t tail;
  char ch;
  int ret;

  /* Only one user can access rxbuf->tail at a time */

  ret = nxmutex_lock(&dev->recv.lock);
  if (ret < 0)
    {
      /* A signal received while waiting for access to the recv.tail will
       * abort the transfer.  After the transfer has started, we are
       * committed and signals will be ignored.
       */

      return ret;
    }

  /* Loop while we still have data to copy to the receive buffer.
   * we add data to the head of the buffer; uart_xmitchars takes the
   * data from the end of the buffer.
   */

  buflen = uio->uio_resid;
  rawmode = (dev->termios.iflag & (INLCR | IGNCR | ICRNL)) == 0 &&
            (dev->termios.lflag & (ICANON | ECHO)) == 0;

  while (recvd < buflen)
    {
#ifdef CONFIG_SERIAL_REMOVABLE
      /* If the removable device is no longer connected, refuse to read any
       * further from the device.
       */

      if (dev->disconnected)
        {
          if (recvd == 0)
            {
              recvd = -ENOTCONN;
            }

          break;
        }
#endif

      /* Check if there is more data to return in the circular buffer.
       * NOTE: Rx interrupt handling logic may asynchronously increment
       * the head index but must not modify the tail index.  The tail
       * index is only modified in this function.  Therefore, no
       * special handshaking is required here.
       *
       * The head and tail pointers values are sized based
       * on the architecture. If the architecture reads 16-bit values
       * atomically by nature, they are 16-bit values. On architectures
       * where 16-bit access is split into two non-atomic 8-bit accesses,
       * the pointers are 8-bit.
       *
       * The following code is therefore safe even with interrupts enabled.
       */

      tail = rxbuf->tail;
      head = rxbuf->head;
      if (head != tail)
        {
          if (rawmode)
            {
              ssize_t ncopy;

              if (head > tail)
                {
                  ncopy = head - tail;
                }
              else
                {
                  ncopy = rxbuf->size - tail;
                }

              if (ncopy > buflen - recvd)
                {
                  ncopy = buflen - recvd;
                }

              uio_copyfrom(uio, recvd, &rxbuf->buffer[tail], ncopy);
              recvd += ncopy;

              tail += ncopy;
              if (tail >= rxbuf->size)
                {
                  tail = 0;
                }

              rxbuf->tail = tail;
              continue;
            }

          /* Take the next character from the tail of the buffer */

          ch = rxbuf->buffer[tail];

          /* Increment the tail index.  Most operations are done using the
           * local variable 'tail' so that the final rxbuf->tail update
           * is atomic.
           */

          if (++tail >= rxbuf->size)
            {
              tail = 0;
            }

          rxbuf->tail = tail;

          /* Do input processing if any is enabled */

          if (!uart_termios_in_char(&dev->termios, &ch))
            {
              continue;
            }

          if ((dev->termios.lflag & ICANON) &&
              (ch == ASCII_BS || ch == ASCII_DEL))
            {
              if (recvd > 0)
                {
                  static const char zero = '\0';

                  uio_copyfrom(uio, recvd, &zero, 1);
                  recvd--;
                  if (dev->termios.lflag & ECHO)
                    {
                      nxmutex_lock(&dev->xmit.lock);
                      uart_putxmitchar(dev, '\b', true);
                      uart_putxmitchar(dev, ' ', true);
                      uart_putxmitchar(dev, '\b', true);
                      nxmutex_unlock(&dev->xmit.lock);

#ifdef CONFIG_SERIAL_TXDMA
                      flags = uart_spinlock(dev, true);
                      uart_dmatxavail(dev);
                      uart_spinunlock(dev, true, flags);
#endif
                      uart_enabletxint(dev);
                    }
                }

              continue;
            }

          /* Specifically not handled:
           *
           * All of the local modes; echo, line editing, etc.
           * Anything to do with break or parity errors.
           * ISTRIP - we should be 8-bit clean.
           * IUCLC - Not Posix
           * IXON/OXOFF - no xon/xoff flow control.
           */

          /* Store the received character */

          uio_copyfrom(uio, recvd, &ch, 1);
          recvd++;

          if (dev->termios.lflag & ECHO)
            {
#ifdef CONFIG_SERIAL_ESCAPE_FILTER
              if (ch == ASCII_ESC)
                {
                  /* Start (or restart) tracking a possible escape
                   * sequence.
                   */

                  dev->escape = UART_ESCAPE_START;
                  continue;
                }
              else if (dev->escape == UART_ESCAPE_START)
                {
                  /* First byte after ESC selects the sequence type */

                  if (ch == ASCII_LBRACKET)
                    {
                      dev->escape = UART_ESCAPE_CSI;
                      continue;
                    }
                  else if (ch == ASCII_O)
                    {
                      dev->escape = UART_ESCAPE_SS3;
                      continue;
                    }

                  /* Not CSI or SS3 -- an unrecognized two-byte "ESC x"
                   * sequence.  Fall through and echo 'x' normally, as
                   * before.
                   */

                  dev->escape = UART_ESCAPE_NONE;
                }
              else if (dev->escape == UART_ESCAPE_CSI)
                {
                  /* Consuming CSI parameter/intermediate bytes
                   * (0x20-0x3f); the sequence ends with exactly one
                   * final byte in 0x40-0x7e.
                   */

                  if (ch >= 0x40 && ch <= 0x7e)
                    {
                      dev->escape = UART_ESCAPE_NONE;
                    }

                  continue;
                }
              else if (dev->escape == UART_ESCAPE_SS3)
                {
                  /* The byte following "ESC O" is always the final
                   * (and only) byte.
                   */

                  dev->escape = UART_ESCAPE_NONE;
                  continue;
                }
#endif

              /* Echo if the character is not a control byte */

              if (!iscntrl((unsigned char)ch) || ch == '\n')
                {
                  nxmutex_lock(&dev->xmit.lock);
                  if (ch == '\n')
                    {
                      uart_putxmitchar(dev, '\r', true);
                    }

                  uart_putxmitchar(dev, ch, true);
                  nxmutex_unlock(&dev->xmit.lock);

                  /* Mark the tx buffer have echoed content here,
                   * to avoid the tx buffer is empty such as special escape
                   * sequence received, but enable the tx interrupt.
                   */

                  if (dev->termios.lflag & ICANON)
                    {
#ifdef CONFIG_SERIAL_TXDMA
                      flags = uart_spinlock(dev, true);
                      uart_dmatxavail(dev);
                      uart_spinunlock(dev, true, flags);
#endif
                      uart_enabletxint(dev);
                    }
                  else
                    {
                      echoed = true;
                    }
                }
            }

          if ((dev->termios.lflag & ICANON) && ch == '\n')
            {
              break;
            }
        }

      /* Otherwise we are going to have to wait for data to arrive */

      else
        {
          /* Disable all interrupts and test again... */

          flags = uart_spinlock(dev, false);

          /* Disable Rx interrupts and test again... */

          uart_disablerxint(dev);

          /* If the Rx ring buffer still empty?  Bytes may have been added
           * between the last time that we checked and when we disabled
           * interrupts.
           */

          if (rxbuf->head == rxbuf->tail)
            {
              /* Yes.. the buffer is still empty.  We will need to wait for
               * additional data to be received.
               */

#ifdef CONFIG_SERIAL_RXDMA
              /* Notify DMA that there is free space in the RX buffer */

              uart_dmarxfree(dev);
#endif
              /* Wait with the RX interrupt re-enabled.  All interrupts are
               * disabled briefly to assure that the following operations
               * are atomic.
               */

              /* Re-enable UART Rx interrupts */

              uart_enablerxint(dev);

              /* Check again if the RX buffer is empty.  The UART driver
               * might have buffered data received between disabling the
               * RX interrupt and entering the critical section.  Some
               * drivers (looking at you, cdcacm...) will push the buffer
               * to the receive queue during uart_enablerxint().
               * Just continue processing the RX queue if this happens.
               */

              if (rxbuf->head != rxbuf->tail)
                {
                  uart_spinunlock(dev, false, flags);
                  continue;
                }

#ifdef CONFIG_DEV_SERIAL_FULLBLOCKS
              /* No... then we would have to wait to get receive more data.
               * If the user has specified the O_NONBLOCK option, then just
               * return what we have.
               */

              else if ((filep->f_oflags & O_NONBLOCK) != 0)
                {
                  /* If nothing was transferred, then return the -EAGAIN
                   * error (not zero which means end of file).
                   */

                  if (recvd < 1)
                    {
                      recvd = -EAGAIN;
                    }

                  uart_spinunlock(dev, false, flags);
                  break;
                }
#else
              /* No... the circular buffer is empty.  Have we returned
               * anything to the caller?
               */

              else if (recvd > 0 && !(dev->termios.lflag & ICANON)
#  ifdef CONFIG_SERIAL_TERMIOS
                       && (recvd >= dev->termios.vmin ||
                           (filep->f_oflags & O_NONBLOCK) != 0)
#  endif
                      )
                {
                  /* Yes.. break out of the loop and return the number
                   * of bytes received up to the wait condition.
                   */

                  uart_spinunlock(dev, false, flags);
                  break;
                }

              else if (filep->f_inode == 0)
                {
                  /* File has been closed.
                   * Descriptor is not valid.
                   */

                  recvd = -EBADFD;
                  uart_spinunlock(dev, false, flags);
                  break;
                }

              /* No... then we would have to wait to get receive some data.
               * If the user has specified the O_NONBLOCK option, then do not
               * wait.
               */

              else if ((filep->f_oflags & O_NONBLOCK) != 0)
                {
                  /* Break out of the loop returning -EAGAIN */

                  recvd = -EAGAIN;
                  uart_spinunlock(dev, false, flags);
                  break;
                }
#endif

#ifdef CONFIG_SERIAL_REMOVABLE
              /* Check again if the removable device is still connected
               * while we have interrupts off.  We do not want the transition
               * to occur as a race condition before we begin the wait.
               */

              if (dev->disconnected)
                {
                  ret = -ENOTCONN;
                }
              else
#endif
                {
                  /* Now wait with the Rx interrupt enabled.  NuttX will
                   * automatically re-enable global interrupts when this
                   * thread goes to sleep.
                   */

                  if (dev->termios.lflag & ICANON)
                    {
#ifdef CONFIG_SERIAL_TERMIOS
                      dev->minrecv = 0;
#endif
                      uart_spinunlock(dev, false, flags);
                      nxmutex_unlock(&dev->recv.lock);
                      ret = nxsem_wait(&dev->recvsem);
                      nxmutex_lock(&dev->recv.lock);
                      flags = uart_spinlock(dev, false);
                    }
                  else
                    {
#ifdef CONFIG_SERIAL_TERMIOS
                      /* TIME runs from the read() call if MIN=0 and from
                       * the last byte received if MIN>0: wake up for each
                       * byte then, the next wait restarts it.
                       */

                      dev->minrecv = dev->termios.vtime > 0 ? 1 :
                                     MIN(buflen - recvd,
                                         dev->termios.vmin - recvd);
                      if (dev->termios.vmin == 0 ||
                          (dev->termios.vtime > 0 && recvd > 0))
                        {
                          uart_spinunlock(dev, false, flags);
                          nxmutex_unlock(&dev->recv.lock);
                          ret = nxsem_tickwait(&dev->recvsem,
                                  DSEC2TICK(dev->termios.vtime));
                        }
                      else
#endif
                        {
                          uart_spinunlock(dev, false, flags);
                          nxmutex_unlock(&dev->recv.lock);
                          ret = nxsem_wait(&dev->recvsem);
                        }

                      nxmutex_lock(&dev->recv.lock);
                      flags = uart_spinlock(dev, false);

#ifdef CONFIG_SERIAL_TERMIOS
                      dev->minrecv = dev->termios.vmin;
#endif
                    }
                }

              uart_spinunlock(dev, false, flags);

#ifdef CONFIG_SERIAL_TERMIOS
              /* TIME expired: return the bytes received, if any */

              if (ret == -ETIMEDOUT)
                {
                  break;
                }
#endif

              /* Was a signal received while waiting for data to be
               * received?  Was a removable device disconnected while
               * we were waiting?
               */

#ifdef CONFIG_SERIAL_REMOVABLE
              if (ret < 0 || dev->disconnected)
#else
              if (ret < 0)
#endif
                {
                  /* POSIX requires that we return after a signal is
                   * received.
                   * If some bytes were read, we need to return the
                   * number of bytes read; if no bytes were read, we
                   * need to return -1 with the errno set correctly.
                   */

                  if (recvd == 0)
                    {
                      /* No bytes were read, return -EINTR
                       * (the VFS layer will set the errno value
                       * appropriately).
                       */

#ifdef CONFIG_SERIAL_REMOVABLE
                      recvd = dev->disconnected ? -ENOTCONN : ret;
#else
                      recvd = ret;
#endif
                    }

                  break;
                }
            }
          else
            {
              /* No... the ring buffer is no longer empty.  Just re-enable Rx
               * interrupts and accept the new data on the next time through
               * the loop.
               */

              uart_spinunlock(dev, false, flags);

              uart_enablerxint(dev);
            }
        }
    }

  if (echoed)
    {
#ifdef CONFIG_SERIAL_TXDMA
      flags = uart_spinlock(dev, true);
      uart_dmatxavail(dev);
      uart_spinunlock(dev, true, flags);
#endif
      uart_enabletxint(dev);
    }

#ifdef CONFIG_SERIAL_RXDMA
  /* Notify DMA that there is free space in the RX buffer */

  flags = uart_spinlock(dev, false);
  uart_dmarxfree(dev);
  uart_spinunlock(dev, false, flags);
#endif

  /* RX interrupt could be disabled by RX buffer overflow. Enable it now. */

  uart_enablerxint(dev);

#ifdef CONFIG_SERIAL_IFLOWCONTROL
#ifdef CONFIG_SERIAL_IFLOWCONTROL_WATERMARKS
  /* How many bytes are now buffered. Head needs to be copied
   * to a non-volatile variable to prevent TOCTOU error in case
   * the interrupt handler changes it between comparison and assignment.
   * (Copy of tail is not strictly needed but saves us few instructions.)
   */

  rxbuf = &dev->recv;
  head = rxbuf->head;
  tail = rxbuf->tail;

  if (head >= tail)
    {
      nbuffered = head - tail;
    }
  else
    {
      nbuffered = rxbuf->size - tail + head;
    }

  /* Is the level now below the watermark level that we need to report? */

  watermark = (CONFIG_SERIAL_IFLOWCONTROL_LOWER_WATERMARK *
               rxbuf->size) / 100;
  if (nbuffered <= watermark)
    {
      /* Let the lower level driver know that the watermark level has been
       * crossed.  It will probably deactivate RX flow control.
       */

      uart_rxflowcontrol(dev, nbuffered, false);
    }
#else
  /* Is the RX buffer empty? */

  if (rxbuf->head == rxbuf->tail)
    {
      /* Deactivate RX flow control. */

      uart_rxflowcontrol(dev, 0, false);
    }
#endif
#endif

  nxmutex_unlock(&dev->recv.lock);
  if (recvd >= 0)
    {
      uio_advance(uio, recvd);
    }

  return recvd;
}

/****************************************************************************
 * Name: uart_writev
 ****************************************************************************/

static ssize_t uart_writev(FAR struct file *filep, FAR struct uio *uio)
{
  FAR struct inode *inode    = filep->f_inode;
  FAR uart_dev_t   *dev      = inode->i_private;
  FAR const char   *segbuf   = NULL;
  size_t            seglen   = 0;
  size_t            nseg     = 0;
  ssize_t           nwritten;
  ssize_t           buflen;
  bool              oktoblock;
  bool              opost;
  irqstate_t        flags;
  int               ret;
  char              out[2];
  size_t            nout;
  size_t            i;

  /* Can the caller block waiting for TX space?  Computed here because the
   * interrupt-context branch below needs it too: an O_NONBLOCK note sink
   * must not spin in a wdog drain with interrupts masked.
   */

  oktoblock = ((filep->f_oflags & O_NONBLOCK) == 0);

  /* We may receive serial writes through this path from interrupt handlers
   * and from debug output in the IDLE task!  In these cases, we will need to
   * do things a little differently.
   */

  if (up_interrupt_context() || sched_idletask())
    {
#ifdef CONFIG_SERIAL_REMOVABLE
      /* If the removable device is no longer connected, refuse to write to
       * the device.
       */

      if (dev->disconnected)
        {
          return -ENOTCONN;
        }
#endif

      flags = uart_spinlock(dev, false);

      /* In panic state, drain xmit buffer first to preserve log order.
       * Earlier buffered output must appear before new direct-write data.
       * Skip in normal interrupt context to avoid excessive latency.
       */

      if (OSINIT_IS_PANIC())
        {
          sbuf_size_t tail = dev->xmit.tail;

          /* Take the buffered data out of the buffer before sending it, so
           * that uart_putchars() starts no DMA on it: the DMA would send the
           * same data again and move the tail past the head.
           *
           * uart_putchars() prefers .sendbuf; a MUX/DMA console (gsmmux)
           * leaves .send NULL, so a raw uart_send() here would jump to a
           * NULL op and recursively fault during panic handling.
           */

          dev->xmit.tail = dev->xmit.head;
          while (tail != dev->xmit.head)
            {
              uart_putchars(dev, &dev->xmit.buffer[tail], 1, true);
              if (++tail >= dev->xmit.size)
                {
                  tail = 0;
                }
            }
        }

      ret = uart_irqwritev(dev, uio, oktoblock);
      uart_spinunlock(dev, false, flags);

      return ret;
    }

  buflen = nwritten = uio->uio_resid;

  /* Only one user can access dev->xmit.head at a time */

  ret = nxmutex_lock(&dev->xmit.lock);
  if (ret < 0)
    {
      /* A signal received while waiting for access to the xmit.head will
       * abort the transfer.  After the transfer has started, we are
       * committed and signals will be ignored.
       */

      return ret;
    }

#ifdef CONFIG_SERIAL_REMOVABLE
  /* If the removable device is no longer connected, refuse to write to the
   * device.  This check occurs after taking the xmit.lock because the
   * disconnection event might have occurred while we were waiting for
   * access to the transmit buffers.
   */

  if (dev->disconnected)
    {
      nxmutex_unlock(&dev->xmit.lock);
      return -ENOTCONN;
    }
#endif

  /* Loop while we still have data to copy to the transmit buffer.
   * we add data to the head of the buffer; uart_xmitchars takes the
   * data from the end of the buffer.
   */

  uart_disabletxint(dev);

  /* Copy the payload into the TX buffer.  Output post-processing only needs
   * to translate CR (when OCRNL is set) and NL (when ONLCR is set);
   * every other byte is copied verbatim.  So within each iovec segment,
   * locate the next byte that needs translation, bulk-copy everything before
   * it with uart_putxmitbuf(), then handle that one byte.  When no
   * translation is enabled (the common raw-mode case, e.g. block transfers
   * to USB CDC/ACM) each segment is copied in a single bulk operation.
   */

  opost = (dev->termios.oflag & OPOST) != 0;

  while (buflen > 0)
    {
      FAR const char *special = NULL;
      size_t          nsent;

      if (nseg >= seglen)
        {
          /* Consume the current segment and take a pointer to the next.
           * uio_advance() steps over any zero-length iovec.
           */

          uio_advance(uio, nseg);
          segbuf = (FAR const char *)uio->uio_iov->iov_base +
                   uio->uio_offset_in_iov;
          seglen = uio->uio_iov->iov_len - uio->uio_offset_in_iov;
          nseg   = 0;
        }

      /* Number of contiguous bytes remaining in the current segment. */

      nsent = seglen - nseg;

      /* Locate the next character in this segment that requires output
       * post-processing.
       */

      if (opost && (dev->termios.oflag & OCRNL) != 0)
        {
          special = memchr(&segbuf[nseg], '\r', nsent);
        }

      if (opost && (dev->termios.oflag & ONLCR) != 0)
        {
          FAR const char *nl = memchr(&segbuf[nseg], '\n', nsent);

          if (nl != NULL && (special == NULL || nl < special))
            {
              special = nl;
            }
        }

      if (special != NULL)
        {
          nsent = special - &segbuf[nseg];
        }

      /* Bulk-copy the run of ordinary bytes that precede the special
       * character (or the rest of the segment when there is none).
       */

      if (nsent > 0)
        {
          ret = uart_putxmitbuf(dev, &segbuf[nseg], nsent, oktoblock);
          if (ret < 0)
            {
              break;
            }

          nseg   += ret;
          buflen -= ret;
          if (ret < nsent)
            {
              break;
            }
        }

      /* Copy entire segment, no special characters, goto next segment */

      if (special == NULL)
        {
          continue;
        }

      /* 'special' points at the current byte.  Translate and
       * emit that single character.
       *
       * Specifically not handled:
       *   OXTABS - primarily a full-screen terminal optimization
       *   ONOEOT - Unix interoperability hack
       *   OLCUC  - Not specified by POSIX
       *   ONOCR  - low-speed interactive optimization
       */

      nout = uart_termios_out_char(&dev->termios, segbuf[nseg],
                                   out, sizeof(out));
      for (i = 0, ret = 0; i < nout && ret >= 0; i++)
        {
          ret = uart_putxmitchar(dev, out[i], oktoblock);
        }

      /* uart_putxmitchar() might return an error under one of three
       * conditions:  (1) The wait for buffer space might have been
       * interrupted by a signal (ret should be -EINTR), (2) if
       * CONFIG_SERIAL_REMOVABLE is defined, then uart_putxmitchar()
       * might also return if the serial device was disconnected
       * (with -ENOTCONN), or (3) if O_NONBLOCK is specified, then
       * uart_putxmitchar() might return -EAGAIN if the output
       * TX buffer is full.
       */

      if (ret < 0)
        {
          break;
        }

      nseg++;
      buflen--;
    }

  /* POSIX requires that we return -1 and errno set if no data was
   * transferred.  Otherwise, we return the number of bytes in the
   * interrupted transfer.
   */

  if (nwritten > buflen)
    {
      /* Some data was transferred. Return the number of bytes that
       * were successfully transferred.
       */

      nwritten -= buflen;
    }
  else
    {
      /* No data was transferred.  Return the negated errno value.  The VFS
       * layer will set the errno value appropriately.
       */

      nwritten = ret;
    }

  /* Consume the bytes that were successfully queued */

  uio_advance(uio, nseg);

  if (dev->xmit.head != dev->xmit.tail)
    {
#ifdef CONFIG_SERIAL_TXDMA
      flags = uart_spinlock(dev, true);
      uart_dmatxavail(dev);
      uart_spinunlock(dev, true, flags);
#endif
      uart_enabletxint(dev);
    }

  nxmutex_unlock(&dev->xmit.lock);
  return nwritten;
}

/****************************************************************************
 * Name: uart_ioctl
 ****************************************************************************/

static int uart_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct inode *inode = filep->f_inode;
  FAR uart_dev_t   *dev   = inode->i_private;
  FAR struct termios *termiosp = (FAR struct termios *)(uintptr_t)arg;
  int ret = -ENOTTY;

  /* Handle TTY-level IOCTLs here */

  /* Let low-level driver handle the call first,
   * but skip TCSETS if no hardware change.
   */

  if (dev->ops->ioctl)
    {
      int hwchange = 1;

      if (cmd == TCSETS)
        {
          hwchange = uart_is_termios_hw_change(filep, termiosp);
          if (hwchange < 0)
            {
              ret = hwchange;
            }
        }

      if (hwchange > 0)
        {
          ret = dev->ops->ioctl(filep, cmd, arg);
        }
    }

  /* The device ioctl() handler returns -ENOTTY when it doesn't know
   * how to handle the command. Check if we can handle it here.
   */

  if (ret == -ENOTTY)
    {
      switch (cmd)
        {
          /* Get the number of bytes that may be read from the RX buffer
           * (without waiting)
           */

          case FIONREAD:
            {
              int count;
              irqstate_t flags = uart_spinlock(dev, false);

              /* Determine the number of bytes available in the RX buffer */

              if (dev->recv.tail <= dev->recv.head)
                {
                  count = dev->recv.head - dev->recv.tail;
                }
              else
                {
                  count = dev->recv.size - (dev->recv.tail - dev->recv.head);
                }

              uart_spinunlock(dev, false, flags);

              *(FAR int *)((uintptr_t)arg) = count;
              ret = 0;
            }
            break;

          /* Get the number of bytes that have been written to the TX
           * buffer.
           */

          case FIONWRITE:
            {
              int count;
              irqstate_t flags = uart_spinlock(dev, false);

              /* Determine the number of bytes waiting in the TX buffer */

              if (dev->xmit.tail <= dev->xmit.head)
                {
                  count = dev->xmit.head - dev->xmit.tail;
                }
              else
                {
                  count = dev->xmit.size - (dev->xmit.tail - dev->xmit.head);
                }

              uart_spinunlock(dev, false, flags);

              *(FAR int *)((uintptr_t)arg) = count;
              ret = 0;
            }
            break;

          /* Get the number of free bytes in the TX buffer */

          case FIONSPACE:
            {
              int count;
              irqstate_t flags = uart_spinlock(dev, false);

              /* Determine the number of bytes free in the TX buffer */

              if (dev->xmit.head < dev->xmit.tail)
                {
                  count = dev->xmit.tail - dev->xmit.head - 1;
                }
              else
                {
                  count = dev->xmit.size -
                         (dev->xmit.head - dev->xmit.tail) - 1;
                }

              uart_spinunlock(dev, false, flags);

              *(FAR int *)((uintptr_t)arg) = count;
              ret = 0;
            }
            break;

          case TCFLSH:
            {
              irqstate_t flags;

              /* Only TCIFLUSH, TCOFLUSH and TCIOFLUSH are supported */

              if (arg != TCIFLUSH && arg != TCOFLUSH && arg != TCIOFLUSH)
                {
                  ret = -EINVAL;
                  break;
                }

              /* Empty the tx/rx buffers */

              flags = uart_spinlock(dev, true);

              if (arg == TCIFLUSH || arg == TCIOFLUSH)
                {
                  dev->recv.tail = dev->recv.head;

#ifdef CONFIG_SERIAL_IFLOWCONTROL
                  /* De-activate RX flow control. */

                  uart_rxflowcontrol(dev, 0, false);
#endif
                }

              if (arg == TCOFLUSH || arg == TCIOFLUSH)
                {
                  dev->xmit.tail = dev->xmit.head;

                  /* Inform any waiters there there is space available. */

                  uart_datasent(dev);
                }

              uart_spinunlock(dev, true, flags);
              ret = 0;
            }
            break;

          case TCDRN:
            {
              ret = uart_tcdrain(dev, true, 10 * TICK_PER_SEC);
            }
            break;

#ifdef CONFIG_SERIAL_BREAK
          case TCSBRK:
            {
              /* Non-standard Break specifies duration in milliseconds */

              ret = uart_tcsendbreak(dev, filep, arg);
            }
            break;

          case TCSBRKP:
            {
              /* POSIX Break specifies duration in units of 100ms */

              ret = uart_tcsendbreak(dev, filep, arg * 100);
            }
            break;
#endif

#ifdef CONFIG_SERIAL_WINSIZE
          case TIOCGWINSZ:
            {
              FAR struct winsize *ws = (FAR struct winsize *)(uintptr_t)arg;

              if (ws == NULL)
                {
                  ret = -EINVAL;
                  break;
                }

              *ws = dev->winsize;
              ret = 0;
            }
            break;

          case TIOCSWINSZ:
            {
              FAR const struct winsize *ws =
                (FAR const struct winsize *)(uintptr_t)arg;

              if (ws == NULL)
                {
                  ret = -EINVAL;
                  break;
                }

              ret = 0;
              if (memcmp(&dev->winsize, ws, sizeof(*ws)) != 0)
                {
                  dev->winsize = *ws;
#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
                  if (dev->pid > 0)
                    {
                      nxsig_kill_foreground(dev->pid, SIGWINCH);
                    }
#endif
                }
            }
            break;
#endif

#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
          /* Make the controlling terminal of the calling process */

          case TIOCSCTTY:
            {
              /* Save the PID of the foreground process group that is to
               * receive tty-generated signals (SIGINT/SIGTSTP).
               *
               * POSIX passes a flag in 'arg' and uses the caller's PID, so
               * a zero 'arg' selects the calling task.  NuttX historically
               * passes the target PID directly in 'arg' (e.g. NSH registers
               * the foreground command it just spawned), so a positive
               * 'arg' is honored as the target PID.
               */

              if ((int)arg < 0)
                {
                  ret = -EINVAL;
                }
              else
                {
                  dev->pid = arg > 0 ? (pid_t)arg : nxsched_getpid();
                  ret = 0;
                }
            }
            break;

          /* Set the foreground process group: as tcsetpgrp() passes it,
           * 'arg' points to the process group ID.
           */

          case TIOCSPGRP:
            {
              FAR const pid_t *pgrp = (FAR const pid_t *)((uintptr_t)arg);

              if (pgrp == NULL || *pgrp <= 0)
                {
                  ret = -EINVAL;
                }
              else
                {
                  dev->pid = *pgrp;
                  ret = 0;
                }
            }
            break;

          case TIOCNOTTY:
            {
              dev->pid = INVALID_PROCESS_ID;
              ret = 0;
            }
            break;

          /* Get the foreground process group.  Since NuttX has no real
           * process-group abstraction, the controlling task's PID doubles
           * as the (single-member) foreground process group.
           */

          case TIOCGPGRP:
          case TIOCGSID:
            {
              if (dev->pid < 0)
                {
                  ret = -ENOTTY;
                }
              else
                {
                  *(FAR pid_t *)((uintptr_t)arg) = dev->pid;
                  ret = 0;
                }
            }
            break;
#endif
        }
    }

  /* Append any higher level TTY flags */

  if (ret == OK || ret == -ENOTTY)
    {
      switch (cmd)
        {
          case TCGETS:
            {
              if (!termiosp)
                {
                  ret = -EINVAL;
                  break;
                }

              /* And update with flags from this layer */

              uart_termios_getattr(&dev->termios, termiosp);

              /* The special characters that this layer acts on besides
               * the ones of the helpers.  ERASE cannot be changed: ICANON
               * erases with DEL and with BS.
               */

              termiosp->c_cc[VERASE] = ASCII_DEL;

              ret = 0;
            }
            break;

          case TCSETS:
            {
              if (!termiosp)
                {
                  ret = -EINVAL;
                  break;
                }

              /* Update the flags we keep at this layer */

              uart_termios_setattr(&dev->termios, termiosp);
#ifdef CONFIG_SERIAL_TERMIOS
              dev->minrecv = dev->termios.vmin;
#endif
              ret = 0;
            }
            break;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: uart_poll
 ****************************************************************************/

static int uart_poll(FAR struct file *filep,
                     FAR struct pollfd_s *fds, bool setup)
{
  FAR struct inode *inode = filep->f_inode;
  FAR uart_dev_t   *dev   = inode->i_private;
  pollevent_t       eventset;
  irqstate_t        flags;
  int               ndx;
  int               ret = OK;
  int               i;

  /* Some sanity checking */

#ifdef CONFIG_DEBUG_FEATURES
  if (dev == NULL || fds == NULL)
    {
      return -ENODEV;
    }
#endif

  flags = uart_spinlock(dev, false);

  /* Are we setting up the poll?  Or tearing it down? */

  if (setup)
    {
      /* This is a request to set up the poll.  Find an available
       * slot for the poll structure reference
       */

      for (i = 0; i < CONFIG_SERIAL_NPOLLWAITERS; i++)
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

      if (i >= CONFIG_SERIAL_NPOLLWAITERS)
        {
          fds->priv = NULL;
          ret       = -EBUSY;
          goto errout;
        }

      /* Should we immediately notify on any of the requested events?
       * First, check if the xmit buffer is full.
       *
       * Do not take xmit.lock: a writer holds it while it waits for
       * space in the xmit buffer, and poll() must not wait for that.
       */

      eventset = 0;
      ndx = dev->xmit.head + 1;
      if (ndx >= dev->xmit.size)
        {
          ndx = 0;
        }

      if (ndx != dev->xmit.tail)
        {
          eventset |= POLLOUT;
        }

      uart_spinunlock(dev, false, flags);

      /* Check if the receive buffer is empty.
       *
       * Get exclusive access to the recv buffer indices.
       * NOTE: that we do not let this wait be interrupted by a signal
       * (we probably should, but that would be a little awkward).
       */

      nxmutex_lock(&dev->recv.lock);
      if (dev->recv.head != dev->recv.tail)
        {
          eventset |= POLLIN;
        }

      nxmutex_unlock(&dev->recv.lock);

#ifdef CONFIG_SERIAL_REMOVABLE
      /* Check if a removable device has been disconnected. */

      if (dev->disconnected)
        {
          eventset |= (POLLERR | POLLHUP);
        }
#endif

      uart_poll_notify(dev, i, i + 1, eventset);
    }
  else if (fds->priv != NULL)
    {
      /* This is a request to tear down the poll. */

      FAR struct pollfd_s **slot = (FAR struct pollfd_s **)fds->priv;

#ifdef CONFIG_DEBUG_FEATURES
      if (!slot)
        {
          ret = -EIO;
          goto errout;
        }
#endif

      /* Remove all memory of the poll setup */

      *slot     = NULL;
      fds->priv = NULL;

      uart_spinunlock(dev, false, flags);
    }

  return ret;

errout:
  uart_spinunlock(dev, false, flags);
  return ret;
}

/****************************************************************************
 * Name: uart_unlink
 ****************************************************************************/

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int uart_unlink(FAR struct inode *inode)
{
  FAR uart_dev_t *dev;
  int ret;

  DEBUGASSERT(inode->i_private != NULL);

  dev = inode->i_private;
  ret = nxmutex_lock(&dev->closelock);
  if (ret < 0)
    {
      /* A signal received while waiting for the last close operation. */

      return ret;
    }

  if (dev->open_count <= 0)
    {
      nxmutex_unlock(&dev->closelock);
      nxmutex_destroy(&dev->xmit.lock);
      nxmutex_destroy(&dev->recv.lock);
      nxmutex_destroy(&dev->closelock);
      nxsem_destroy(&dev->xmitsem);
      nxsem_destroy(&dev->recvsem);
      uart_release(dev);
      return OK;
    }

  dev->unlinked = true;
  nxmutex_unlock(&dev->closelock);
  return OK;
}
#endif

/****************************************************************************
 * Name: uart_nxsched_foreach_cb
 ****************************************************************************/

#ifdef CONFIG_TTY_LAUNCH
static void uart_launch_foreach(FAR struct tcb_s *tcb, FAR void *arg)
{
#ifdef CONFIG_TTY_LAUNCH_ENTRY
  if (!strcmp(get_task_name(tcb), CONFIG_TTY_LAUNCH_ENTRYNAME))
#else
  if (!strcmp(get_task_name(tcb), CONFIG_TTY_LAUNCH_FILEPATH))
#endif
    {
      *(FAR int *)arg = 1;
    }
}

static void uart_launch_worker(void *arg)
{
#ifdef CONFIG_TTY_LAUNCH_ARGS
  FAR char *const argv[] =
  {
    CONFIG_TTY_LAUNCH_ARGS,
    NULL,
  };
#else
  FAR char *const *argv = NULL;
#endif
  int found = 0;

  nxsched_foreach(uart_launch_foreach, &found);
  if (!found)
    {
      posix_spawnattr_t attr;

      posix_spawnattr_init(&attr);
      attr.priority  = CONFIG_TTY_LAUNCH_PRIORITY;
      attr.stacksize = CONFIG_TTY_LAUNCH_STACKSIZE;

#ifdef CONFIG_TTY_LAUNCH_ENTRY
      task_spawn(CONFIG_TTY_LAUNCH_ENTRYNAME,
                 CONFIG_TTY_LAUNCH_ENTRYPOINT,
                 NULL, &attr, argv, NULL);
#else
      exec_spawn(CONFIG_TTY_LAUNCH_FILEPATH,
                 argv, NULL, NULL, 0, NULL, &attr);
#endif
      posix_spawnattr_destroy(&attr);
    }
}

static void uart_launch(void)
{
  work_queue(HPWORK, &g_serial_work, uart_launch_worker, NULL, 0);
}
#endif

static void uart_wakeup(FAR sem_t *sem)
{
  int sval;

  if (nxsem_get_value(sem, &sval) != OK)
    {
      return;
    }

  /* Yes... wake up all waiting threads */

  while (sval++ < 1)
    {
      nxsem_post(sem);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: uart_spinlock
 *
 * Description:
 *   Enter critical section for this uart.
 *
 ****************************************************************************/

irqstate_t uart_spinlock(FAR uart_dev_t *dev, bool nopreempt)
{
  if (nopreempt)
    {
      return rspin_lock_irqsave_nopreempt(&dev->lock);
    }

  return rspin_lock_irqsave(&dev->lock);
}

/****************************************************************************
 * Name: uart_spinunlock
 *
 * Description:
 *   Leave critical section for this uart.
 *
 ****************************************************************************/

void uart_spinunlock(FAR uart_dev_t *dev, bool nopreempt, irqstate_t flags)
{
  if (nopreempt)
    {
      rspin_unlock_irqrestore_nopreempt(&dev->lock, flags);
      return;
    }

  rspin_unlock_irqrestore(&dev->lock, flags);
}

/****************************************************************************
 * Name: uart_register
 *
 * Description:
 *   Register serial console and serial ports.
 *
 ****************************************************************************/

int uart_register(FAR const char *path, FAR uart_dev_t *dev)
{
  int ret;
#if defined(CONFIG_PM) && defined(CONFIG_SERIAL_CONSOLE)
  char buf[NAME_MAX];
#endif

#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
  /* Initialize  of the task that will receive SIGINT signals. */

  dev->pid = INVALID_PROCESS_ID;
#endif

#ifdef CONFIG_TTY_FORCE_PANIC
  dev->panic_count = 0;
#endif

  /* If this UART is a serial console */

  if (dev->isconsole)
    {
      /* Convert CR to LF, enable \n -> \r\n translation, and enable
       * signals, echo and canonical input by default for the console.
       */

      uart_termios_init(&dev->termios, ICRNL, OPOST | ONLCR,
                        ISIG | ECHO | ICANON);

#ifdef CONFIG_SERIAL_ESCAPE_FILTER
      /* Clear escape counter */

      dev->escape = 0;
#endif
    }
  else
    {
      uart_termios_init(&dev->termios, 0, 0, 0);
    }

  /* Initialize mutex & semaphores */

  nxmutex_init(&dev->xmit.lock);
  nxmutex_init(&dev->recv.lock);
  nxmutex_init(&dev->closelock);
  nxsem_init(&dev->xmitsem, 0, 0);
  nxsem_init(&dev->recvsem, 0, 0);
  rspin_lock_init(&dev->lock);

  /* Register the serial driver */

#if defined(CONFIG_PM) && defined(CONFIG_SERIAL_CONSOLE)
  snprintf(buf, sizeof(buf), "console-%s", basename((char *)path));
  pm_wakelock_init(&dev->wakelock, buf, PM_IDLE_DOMAIN, PM_NORMAL);
#endif

  sinfo("Registering %s\n", path);
  ret = register_driver(path, &g_serialops, 0600, dev);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_SERIAL_GDBSTUB
  ret = uart_gdbstub_register(dev, path);
#endif
  return ret;
}

/****************************************************************************
 * Name: uart_datareceived
 *
 * Description:
 *   This function is called from uart_recvchars when new serial data is
 *   place in the driver's circular buffer.  This function will wake-up any
 *   stalled read() operations that are waiting for incoming data.
 *
 ****************************************************************************/

void uart_datareceived(FAR uart_dev_t *dev)
{
  /* Notify all poll/select waiters that they can read from the recv buffer */

  uart_poll_notify(dev, 0, CONFIG_SERIAL_NPOLLWAITERS, POLLIN);

  /* Is there a thread waiting for read data?  */

  uart_wakeup(&dev->recvsem);

#if defined(CONFIG_PM) && defined(CONFIG_SERIAL_CONSOLE)
  /* Call pm_wakelock_staytimeout when characters are received
   * on the console device
   */

  if (dev->isconsole)
    {
#  if CONFIG_SERIAL_PM_ACTIVITY_PRIORITY > 0
      pm_wakelock_staytimeout(&dev->wakelock,
          CONFIG_SERIAL_PM_ACTIVITY_PRIORITY * MSEC_PER_SEC);
#  endif
    }
#endif
}

/****************************************************************************
 * Name: uart_datasent
 *
 * Description:
 *   This function is called from uart_xmitchars after serial data has been
 *   sent, freeing up some space in the driver's circular buffer. This
 *   function will wake-up any stalled write() operations that was waiting
 *   for space to buffer outgoing data.
 *
 ****************************************************************************/

void uart_datasent(FAR uart_dev_t *dev)
{
  /* Notify all poll/select waiters that they can write to xmit buffer */

  uart_poll_notify(dev, 0, CONFIG_SERIAL_NPOLLWAITERS, POLLOUT);

  /* Is there a thread waiting for space in xmit.buffer?  */

  uart_wakeup(&dev->xmitsem);
}

/****************************************************************************
 * Name: uart_connected
 *
 * Description:
 *   Serial devices (like USB serial) can be removed.
 *   In that case, the "upper half" serial driver must be informed that there
 *   is no longer a valid serial channel associated with the driver.
 *
 *   In this case, the driver will terminate all pending transfers wint
 *   ENOTCONN and will refuse all further transactions while the "lower half"
 *   is disconnected.
 *   The driver will continue to be registered, but will be in an unusable
 *   state.
 *
 *   Conversely, the "upper half" serial driver needs to know when the serial
 *   device is reconnected so that it can resume normal operations.
 *
 * Assumptions/Limitations:
 *   This function may be called from an interrupt handler.
 *
 ****************************************************************************/

#ifdef CONFIG_SERIAL_REMOVABLE
void uart_connected(FAR uart_dev_t *dev, bool connected)
{
  irqstate_t flags;

  /* Is the device disconnected?  Interrupts are disabled because this
   * function may be called from interrupt handling logic.
   */

  flags = uart_spinlock(dev, true);
  dev->disconnected = !connected;
  if (!connected)
    {
      /* Notify all poll/select waiters that a hangup occurred */

      poll_notify(dev->fds, CONFIG_SERIAL_NPOLLWAITERS, POLLERR | POLLHUP);

      /* Yes.. wake up all waiting threads.  Each thread should detect the
       * disconnection and return the ENOTCONN error.
       */

      /* Is there a thread waiting for space in xmit.buffer?  */

      uart_wakeup(&dev->xmitsem);

      /* Is there a thread waiting for read data?  */

      uart_wakeup(&dev->recvsem);
    }

  uart_spinunlock(dev, true, flags);
}
#endif

/****************************************************************************
 * Name: uart_reset_sem
 *
 * Description:
 *   This function is called when need reset uart semaphore, this may used in
 *   kill one process, but this process was reading/writing with the
 *   semaphore.
 *
 ****************************************************************************/

void uart_reset_sem(FAR uart_dev_t *dev)
{
  nxsem_reset(&dev->xmitsem,  0);
  nxsem_reset(&dev->recvsem,  0);
  nxmutex_reset(&dev->xmit.lock);
  nxmutex_reset(&dev->recv.lock);
}

/****************************************************************************
 * Name: uart_check_special
 *
 * Description:
 *   Act on the special characters in the *size characters at buf and
 *   remove them: the INTR and SUSP characters that send a signal (POSIX:
 *   the terminal discards them), the launch character and the panic
 *   character.  *size returns the number of characters that are left.
 *
 * Returned Value:
 *   SIGINT or SIGTSTP for the first INTR or SUSP character, else 0.
 *
 ****************************************************************************/

#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP) || \
    defined(CONFIG_TTY_FORCE_PANIC) || defined(CONFIG_TTY_LAUNCH)
int uart_check_special(FAR uart_dev_t *dev, FAR char *buf,
                       FAR size_t *size)
{
  FAR char *src = buf;
  FAR char *end = buf + *size;
  size_t kept = 0;
  int signo = 0;

  if ((dev->termios.lflag & ISIG) == 0)
    {
      return 0;
    }

  /* Walk the buffer, jumping to the next special character with memchr
   * instead of testing every byte.  The ordinary bytes before it are kept
   * in one move, then the special character is acted on and dropped.
   */

  while (src < end)
    {
      FAR char *special = NULL;
#if defined(CONFIG_TTY_FORCE_PANIC) || defined(CONFIG_TTY_LAUNCH)
      FAR char *tmp;
#endif
#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
      FAR char *isig = NULL;
      int sig = 0;
#endif
      size_t n;

#ifdef CONFIG_TTY_FORCE_PANIC
      tmp = memchr(src, CONFIG_TTY_FORCE_PANIC_CHAR, end - src);
      if (tmp != NULL && (special == NULL || tmp < special))
        {
          special = tmp;
        }
#endif

#ifdef CONFIG_TTY_LAUNCH
      tmp = memchr(src, CONFIG_TTY_LAUNCH_CHAR, end - src);
      if (tmp != NULL && (special == NULL || tmp < special))
        {
          special = tmp;
        }
#endif

#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
      if (dev->pid > 0)
        {
          isig = (FAR char *)uart_termios_isig_find(&dev->termios, src,
                                                    end - src, &sig);
          if (isig != NULL && (special == NULL || isig < special))
            {
              special = isig;
            }
        }
#endif

      n = (special != NULL ? special : end) - src;
      if (n > 0)
        {
          if (&buf[kept] != src)
            {
              memmove(&buf[kept], src, n);
            }

          kept += n;
#ifdef CONFIG_TTY_FORCE_PANIC
          dev->panic_count = 0;
#endif
        }

      if (special == NULL)
        {
          break;
        }

      src = special + 1;

      /* One action per special character, in this order, then drop it */

#ifdef CONFIG_TTY_FORCE_PANIC
      if (*special == CONFIG_TTY_FORCE_PANIC_CHAR)
        {
          if (++dev->panic_count >= CONFIG_TTY_FORCE_PANIC_REPEAT_COUNT)
            {
              PANIC_WITH_REGS("Force panic by user.", NULL);
            }

          continue;
        }

      dev->panic_count = 0;
#endif

#ifdef CONFIG_TTY_LAUNCH
      if (*special == CONFIG_TTY_LAUNCH_CHAR)
        {
          uart_launch();
          continue;
        }
#endif

#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
      if (special == isig && signo == 0)
        {
          signo = sig;
        }
#endif
    }

  *size = kept;
  return signo;
}
#endif
