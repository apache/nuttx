/****************************************************************************
 * drivers/serial/pty.c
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
#include <sys/ioctl.h>
#include <sys/uio.h>
#include <stdbool.h>
#include <unistd.h>
#include <sched.h>
#include <termios.h>
#include <stdio.h>
#include <string.h>
#include <poll.h>
#include <fcntl.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/ascii.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <nuttx/semaphore.h>
#include <nuttx/fs/fs.h>
#include <nuttx/serial/pty.h>
#include <nuttx/serial/serial.h>
#include <nuttx/signal.h>

#include "pty.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* States for the local-echo VT100/ANSI escape sequence detector used by
 * pty_read() below (dev->pd_escape).  This mirrors the equivalent state
 * machine in drivers/serial/serial.c (uart_readv()) -- see the comment
 * there for the full rationale.  It does not interpret the sequence, it
 * only decides how many bytes to swallow from the local echo; the
 * sequence bytes themselves are still delivered to the reader
 * unmodified either way.
 */

#define UART_ESCAPE_NONE  0  /* Not in an escape sequence */
#define UART_ESCAPE_START 1  /* Saw ESC, waiting for '[', 'O', or other */
#define UART_ESCAPE_CSI   2  /* Saw "ESC [", consuming CSI bytes */
#define UART_ESCAPE_SS3   3  /* Saw "ESC O", waiting for the final byte */

/* Maximum number of threads than can be waiting for POLL events */

#ifndef CONFIG_DEV_PTY_NPOLLWAITERS
#  define CONFIG_DEV_PTY_NPOLLWAITERS 2
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pty_poll_s
{
  FAR void *src;
  FAR void *sink;
};

/* This device structure describes on memory of the PTY device pair */

struct pty_devpair_s;
struct pty_dev_s
{
  FAR struct pty_devpair_s *pd_devpair;
  struct file pd_src;           /* Provides data to read() method (pipe output) */
  struct file pd_sink;          /* Accepts data from write() method (pipe input) */
  bool pd_master;               /* True: this is the master */
  uint8_t pd_escape;            /* Escape sequence echo-suppression state
                                  * (see the UART_ESCAPE_* values used in
                                  * pty_read())
                                  */
#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
  pid_t pd_pid;                 /* Thread PID to receive signals (-1 if none) */
#endif
  struct uart_termios_s pd_termios;
  struct pty_poll_s pd_poll[CONFIG_DEV_PTY_NPOLLWAITERS];
};

/* This structure describes the pipe pair */

struct pty_devpair_s
{
  struct pty_dev_s pp_master;   /* Maseter device */
  struct pty_dev_s pp_slave;    /* Slave device */

  bool pp_susv1;                /* SUSv1 or BSD style */
  bool pp_locked;               /* Slave is locked */
  bool pp_unlinked;             /* File has been unlinked */
  uint8_t pp_minor;             /* Minor device number */
  uint16_t pp_nopen;            /* Open file count */
#ifdef CONFIG_SERIAL_WINSIZE
  struct winsize pp_winsize;    /* Window size, same for both ends */
#endif
  sem_t pp_slavesem;            /* Slave lock semaphore */
  mutex_t pp_lock;              /* Mutual exclusion */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void    pty_closepipes(FAR struct pty_devpair_s *devpair);
static void    pty_destroy(FAR struct pty_devpair_s *devpair,
                           FAR struct pty_dev_s *unlinked);
static int     pty_pipe(FAR struct pty_devpair_s *devpair);
static int     pty_open(FAR struct file *filep);
static int     pty_close(FAR struct file *filep);
static ssize_t pty_read(FAR struct file *filep, FAR char *buffer,
                        size_t buflen);
static ssize_t pty_write(FAR struct file *filep, FAR const char *buffer,
                         size_t buflen);
static int     pty_ioctl(FAR struct file *filep, int cmd, unsigned long arg);
static int     pty_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                        bool setup);
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int     pty_unlink(FAR struct inode *inode);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_pty_fops =
{
  pty_open,      /* open */
  pty_close,     /* close */
  pty_read,      /* read */
  pty_write,     /* write */
  NULL,          /* seek */
  pty_ioctl,     /* ioctl */
  NULL,          /* truncate */
  pty_poll,      /* poll */
  NULL,          /* readv */
  NULL           /* writev */
#ifdef CONFIG_FS_FILEMAP
  , NULL         /* mmap */
#endif
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  , pty_unlink   /* unlink */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pty_closepipes
 *
 * Description:
 *   Close the pipe ends of both sides.  The first open of a pair makes both
 *   pipes, with the ends of both sides.  The last close of a side closes
 *   only its own ends, so a side that was not opened (a master closed
 *   before an open of its slave) still holds its ends.  file_close() does
 *   nothing for an end that is already closed.
 *
 ****************************************************************************/

static void pty_closepipes(FAR struct pty_devpair_s *devpair)
{
  file_close(&devpair->pp_master.pd_src);
  file_close(&devpair->pp_master.pd_sink);
  file_close(&devpair->pp_slave.pd_src);
  file_close(&devpair->pp_slave.pd_sink);
}

/****************************************************************************
 * Name: pty_destroy
 *
 * Description:
 *   Remove the devices of the pair and free it.  'unlinked' is the device
 *   that pty_unlink() is called for (NULL if none): nx_unlink() removes
 *   its node after pty_unlink() returns.
 *
 ****************************************************************************/

static void pty_destroy(FAR struct pty_devpair_s *devpair,
                        FAR struct pty_dev_s *unlinked)
{
  char devname[16];

  /* The removal of each device below calls pty_unlink().  For a pair that
   * no file has open, pty_unlink() would then free it again.  Count an
   * open, so that pty_unlink() only marks the pair.
   */

  devpair->pp_nopen++;

  if (devpair->pp_susv1)
    {
      /* Un-register the slave device */

      if (unlinked != &devpair->pp_slave)
        {
          snprintf(devname, sizeof(devname), "/dev/pts/%u",
                   devpair->pp_minor);
          unregister_driver(devname);
        }

      /* Free this minor number so that it can be reused */

      ptmx_minor_free(devpair->pp_minor);
    }
  else
    {
      /* Un-register the master device (/dev/ptyN may have already been
       * unlinked).
       */

      if (unlinked != &devpair->pp_master)
        {
          snprintf(devname, sizeof(devname), "/dev/pty%u",
                   devpair->pp_minor);
          unregister_driver(devname);
        }

      /* Un-register the slave device */

      if (unlinked != &devpair->pp_slave)
        {
          snprintf(devname, sizeof(devname), "/dev/ttyp%u",
                   devpair->pp_minor);
          unregister_driver(devname);
        }
    }

  /* Close the pipe ends that are still open */

  pty_closepipes(devpair);

  /* And free the device structure */

  nxmutex_destroy(&devpair->pp_lock);
  nxsem_destroy(&devpair->pp_slavesem);
  kmm_free(devpair);
}

/****************************************************************************
 * Name: pty_pipe
 ****************************************************************************/

static int pty_pipe(FAR struct pty_devpair_s *devpair)
{
  FAR struct file *pipe_a[2];
  FAR struct file *pipe_b[2];
  int ret;

  /* Create two pipes:
   *
   *   pipe_a:  Master source, slave sink (TX, slave-to-master)
   *   pipe_b:  Master sink, slave source (RX, master-to-slave)
   */

  pipe_a[0] = &devpair->pp_master.pd_src;
  pipe_a[1] = &devpair->pp_slave.pd_sink;

  ret = file_pipe(pipe_a, CONFIG_PSEUDOTERM_TXBUFSIZE, O_CLOEXEC);
  if (ret < 0)
    {
      return ret;
    }

  /* With ONLCR, the slave writes an NL as CR NL.  Both bytes go into the
   * pipe or none, and POLLOUT needs space for both.
   */

  file_ioctl(pipe_a[1], PIPEIOC_ATOMICWRITE, 1);
  file_ioctl(pipe_a[1], PIPEIOC_POLLOUTTHRD, 1);

  pipe_b[0] = &devpair->pp_slave.pd_src;
  pipe_b[1] = &devpair->pp_master.pd_sink;

  ret = file_pipe(pipe_b, CONFIG_PSEUDOTERM_RXBUFSIZE, O_CLOEXEC);
  if (ret < 0)
    {
      file_close(pipe_a[0]);
      file_close(pipe_a[1]);
    }

  return ret;
}

/****************************************************************************
 * Name: pty_reopen
 *
 * Description:
 *   Open the pipe ends of one side of the pair again, on the pipes of the
 *   other side: the last close of that side closed them while the other
 *   side stayed open.
 *
 ****************************************************************************/

static int pty_reopen(FAR struct pty_dev_s *dev, FAR struct pty_dev_s *peer)
{
  struct file end;
  int ret;

  /* The read end of the pipe that the peer writes to.  file_dup2() opens
   * the pipe again with the access mode of the source file, so give it a
   * copy of the peer's end with the access mode of this end.
   */

  end = peer->pd_sink;
  end.f_oflags = O_RDONLY | O_CLOEXEC;
  ret = file_dup2(&end, &dev->pd_src);
  if (ret < 0)
    {
      return ret;
    }

  /* The write end of the pipe that the peer reads from */

  end = peer->pd_src;
  end.f_oflags = O_WRONLY | O_CLOEXEC;
  ret = file_dup2(&end, &dev->pd_sink);
  if (ret < 0)
    {
      file_close(&dev->pd_src);
    }

  return ret;
}

/****************************************************************************
 * Name: pty_open
 ****************************************************************************/

static int pty_open(FAR struct file *filep)
{
  FAR struct inode *inode;
  FAR struct pty_dev_s *dev;
  FAR struct pty_devpair_s *devpair;
  int ret = OK;

  inode   = filep->f_inode;
  dev     = inode->i_private;
  DEBUGASSERT(dev != NULL && dev->pd_devpair != NULL);
  devpair = dev->pd_devpair;

  /* Get exclusive access to the device structure */

  ret = nxmutex_lock(&devpair->pp_lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Wait if this is an attempt to open the slave device and the slave
   * device is locked.
   */

  if (!dev->pd_master)
    {
      /* Slave... Check if the slave driver is locked. */

      while (devpair->pp_locked)
        {
          /* Release the exclusive access before wait */

          nxmutex_unlock(&devpair->pp_lock);

          /* Wait until unlocked.
           * We will also most certainly suspend here.
           */

          ret = nxsem_wait(&devpair->pp_slavesem);
          if (ret < 0)
            {
              return ret;
            }

          /* Restore the semaphore count */

          DEBUGVERIFY(nxsem_post(&devpair->pp_slavesem));

          /* Get exclusive access to the device structure.  This might also
           * cause suspension.
           */

          ret = nxmutex_lock(&devpair->pp_lock);
          if (ret < 0)
            {
              return ret;
            }
        }
    }

  /* First open? */

  if (devpair->pp_nopen == 0)
    {
      /* Yes, create the internal pipe */

      ret = pty_pipe(devpair);
    }
  else if (dev->pd_src.f_inode == NULL)
    {
      /* The last close of this side closed its pipe ends while the other
       * side stayed open: a slave opened again after its last close.
       * Open the ends again on the pipes of the other side.
       */

      ret = pty_reopen(dev, dev->pd_master ? &devpair->pp_slave :
                                             &devpair->pp_master);
    }

  /* Increment the count of open references on the driver */

  if (ret >= 0)
    {
      devpair->pp_nopen++;
      DEBUGASSERT(devpair->pp_nopen > 0);
    }

  nxmutex_unlock(&devpair->pp_lock);
  return ret;
}

/****************************************************************************
 * Name: pty_close
 ****************************************************************************/

static int pty_close(FAR struct file *filep)
{
  FAR struct inode *inode;
  FAR struct pty_dev_s *dev;
  FAR struct pty_devpair_s *devpair;
  int ret;

  inode   = filep->f_inode;
  dev     = inode->i_private;
  DEBUGASSERT(dev != NULL && dev->pd_devpair != NULL);
  devpair = dev->pd_devpair;

  /* Get exclusive access */

  ret = nxmutex_lock(&devpair->pp_lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Check if the decremented inode reference count would go to zero.  A
   * device still in the VFS namespace holds one reference for its
   * registration, so its last open reference is the second one.  The master
   * of a SUSv1 pair is the exception: ptmx_open() unlinks it as soon as it
   * has opened it, leaving the open itself as the only reference.
   */

  if (atomic_read(&inode->i_crefs) ==
      ((dev->pd_master && devpair->pp_susv1) ? 1 : 2))
    {
      /* Did the (single) master just close its reference? */

      if (dev->pd_master && devpair->pp_susv1)
        {
          /* Yes, then we are essentially unlinked and when all of the
           * slaves close there references, then the PTY should be
           * destroyed.
           */

          devpair->pp_unlinked = true;
        }

      /* Close the contained file structures */

      file_close(&dev->pd_src);
      file_close(&dev->pd_sink);
    }

  /* Is this the last open reference?  If so, was the driver previously
   * unlinked?
   */

  DEBUGASSERT(devpair->pp_nopen > 0);
  if (devpair->pp_nopen <= 1 && devpair->pp_unlinked)
    {
      /* Yes.. Free the device pair now (without freeing the semaphore) */

      nxmutex_unlock(&devpair->pp_lock);
      pty_destroy(devpair, NULL);
      return OK;
    }
  else
    {
      /* Otherwise just decrement the open count.  A pair that stays after
       * its last close (BSD) makes new pipes at its next open: close the
       * ends that a side that was not opened still holds.
       */

      devpair->pp_nopen--;
      if (devpair->pp_nopen == 0)
        {
          pty_closepipes(devpair);
        }
    }

  nxmutex_unlock(&devpair->pp_lock);
  return OK;
}

/****************************************************************************
 * Name: pty_pipe_end
 *
 * Description:
 *   Copy a pipe end of the device and give the copy the O_NONBLOCK of an
 *   open file.  All open files of one side of the pair share its pipe ends,
 *   but O_NONBLOCK belongs to each open file.
 *
 * Input Parameters:
 *   end    - The location of the copy
 *   shared - The pipe end of the device
 *   filep  - The open file that reads or writes
 *
 ****************************************************************************/

static void pty_pipe_end(FAR struct file *end, FAR const struct file *shared,
                         FAR const struct file *filep)
{
  *end = *shared;
  end->f_oflags = (shared->f_oflags & ~O_NONBLOCK) |
                  (filep->f_oflags & O_NONBLOCK);
}

/****************************************************************************
 * Name: pty_read
 ****************************************************************************/

static ssize_t pty_read(FAR struct file *filep, FAR char *buffer, size_t len)
{
  FAR struct inode *inode;
  FAR struct pty_dev_s *dev;
  struct file src;
  ssize_t ntotal;
  ssize_t i;
  ssize_t j;
  char ch;

  inode = filep->f_inode;
  dev   = inode->i_private;
  DEBUGASSERT(dev != NULL);

  pty_pipe_end(&src, &dev->pd_src, filep);

  /* Do input processing if any is enabled
   *
   * Specifically not handled:
   *
   *   All of the local modes; echo, line editing, etc.
   *   Anything to do with break or parity errors.
   *   ISTRIP     - We should be 8-bit clean.
   *   IUCLC      - Not Posix
   *   IXON/OXOFF - No xon/xoff flow control.
   */

  if (dev->pd_termios.iflag & (INLCR | IGNCR | ICRNL))
    {
      while ((ntotal = file_read(&src, buffer, len)) > 0)
        {
          /* Read again if every byte was an ignored CR */

          ntotal = uart_termios_in_copy(&dev->pd_termios, buffer, buffer,
                                        ntotal);
          if (ntotal != 0)
            {
              break;
            }
        }
    }
  else
    {
      /* NOTE: the source pipe will block if no data is available in the
       * pipe and O_NONBLOCK is not set.  Otherwise, it will return data
       * from the pipe.  If there are fewer than 'len' bytes in the pipe, it
       * will return with ntotal < len.
       */

      ntotal = file_read(&src, buffer, len);
    }

  if ((dev->pd_termios.lflag & ECHO) && (ntotal > 0))
    {
      size_t n = 0;

      for (i = j = 0; i < ntotal; i++)
        {
          ch = buffer[i];

          /* Detect a VT100/ANSI escape sequence (CSI "ESC [ ... <final>"
           * or SS3 "ESC O <final>") so it can be swallowed from the
           * local echo below.  See the UART_ESCAPE_* comment above.
           */

          if (ch == ASCII_ESC)
            {
              dev->pd_escape = UART_ESCAPE_START;
              continue;
            }
          else if (dev->pd_escape == UART_ESCAPE_START)
            {
              if (ch == ASCII_LBRACKET)
                {
                  dev->pd_escape = UART_ESCAPE_CSI;
                  continue;
                }
              else if (ch == ASCII_O)
                {
                  dev->pd_escape = UART_ESCAPE_SS3;
                  continue;
                }

              /* Not CSI or SS3 -- an unrecognized two-byte "ESC x"
               * sequence.  Fall through and consider 'x' for the echo
               * batch normally, as before.
               */

              dev->pd_escape = UART_ESCAPE_NONE;
            }
          else if (dev->pd_escape == UART_ESCAPE_CSI)
            {
              /* Consuming CSI parameter/intermediate bytes (0x20-0x3f);
               * the sequence ends with exactly one final byte in
               * 0x40-0x7e.
               */

              if (ch >= 0x40 && ch <= 0x7e)
                {
                  dev->pd_escape = UART_ESCAPE_NONE;
                }

              continue;
            }
          else if (dev->pd_escape == UART_ESCAPE_SS3)
            {
              /* The byte following "ESC O" is always the final (and
               * only) byte.
               */

              dev->pd_escape = UART_ESCAPE_NONE;
              continue;
            }

          /* Echo if the character in batch */

          if (ch == '\n' || (n != 0 && j + n != i))
            {
              if (n != 0)
                {
                  pty_write(filep, buffer + j, n);
                  n = 0;
                }

              if (ch == '\n')
                {
                  pty_write(filep, "\r\n", 2);
                  continue;
                }
            }

          /* Record the character can be echo */

          if (!iscntrl((unsigned char)ch) && n++ == 0)
            {
              j = i;
            }
        }

      if (n != 0)
        {
          pty_write(filep, buffer + j, n);
        }
    }

  return ntotal;
}

/****************************************************************************
 * Name: pty_write
 ****************************************************************************/

static ssize_t pty_write(FAR struct file *filep,
                         FAR const char *buffer, size_t len)
{
  FAR struct inode *inode;
  FAR struct pty_dev_s *dev;
  struct file sink;
  ssize_t ntotal = 0;
  ssize_t nwritten;
#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
  FAR const struct uart_termios_s *tc;
  pid_t pid;
#endif

  inode = filep->f_inode;
  dev   = inode->i_private;
  DEBUGASSERT(dev != NULL);

  pty_pipe_end(&sink, &dev->pd_sink, filep);

#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
  pid = dev->pd_devpair->pp_master.pd_pid;
  if (dev->pd_master)
    {
      pid = dev->pd_devpair->pp_slave.pd_pid;
    }

  /* The terminal settings of the pair are kept in the slave (TCSETS sets
   * them there also through the master), so ISIG and the INTR and SUSP
   * characters are taken from the slave for both ends.
   */

  tc = &dev->pd_devpair->pp_slave.pd_termios;
#endif

  /* Do output post-processing */

  if ((dev->pd_termios.oflag & OPOST) != 0)
    {
      /* Output post-processing is enabled.  Locate the next byte that needs
       * translation (CR under OCRNL, NL under ONLCR) or that is a tty
       * control character (SIGINT/SIGTSTP), write the run of ordinary bytes
       * before it to the sink in a single call, then handle that byte.
       *
       * Specifically not handled:
       *   OXTABS - primarily a full-screen terminal optimisation
       *   ONOEOT - Unix interoperability hack
       *   OLCUC  - Not specified by POSIX
       *   ONOCR  - low-speed interactive optimisation
       */

      FAR const char *special;
#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
      FAR const char *sig;
      int signo = 0;
#endif
      struct iovec iov;
      size_t nbulk;
      char out[2];

      while (ntotal < len)
        {
          special = NULL;

          if ((dev->pd_termios.oflag & OCRNL) != 0)
            {
              special = memchr(&buffer[ntotal], '\r', len - ntotal);
            }

          if ((dev->pd_termios.oflag & ONLCR) != 0)
            {
              FAR const char *nl;

              nl = memchr(&buffer[ntotal], '\n', len - ntotal);
              if (nl != NULL && (special == NULL || nl < special))
                {
                  special = nl;
                }
            }

#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
          sig = NULL;
          if (pid > 0)
            {
              sig = uart_termios_isig_find(tc, &buffer[ntotal],
                                           len - ntotal, &signo);
              if (sig != NULL && (special == NULL || sig < special))
                {
                  special = sig;
                }
              else
                {
                  sig = NULL;
                }
            }
#endif

          /* Write the run of ordinary bytes before the special byte (or the
           * rest of the buffer when there is none).  Without O_NONBLOCK, the
           * sink pipe write blocks until all bytes have been written.
           */

          nbulk = special != NULL ? special - &buffer[ntotal] : len - ntotal;
          if (nbulk > 0)
            {
              nwritten = file_write(&sink, &buffer[ntotal], nbulk);
              if (nwritten < 0)
                {
                  ntotal = ntotal ? ntotal : nwritten;
                  break;
                }

              ntotal += nwritten;
              if (nwritten < nbulk)
                {
                  continue;
                }
            }

          if (special == NULL)
            {
              break;
            }

#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
          if (sig != NULL)
            {
              nxsig_kill_foreground(pid, signo);
              return ntotal + 1;
            }
#endif

          /* The inserted CR is not counted, or we would return more than
           * len.  The write is atomic: a pipe with space for one byte and
           * O_NONBLOCK must not take the CR only.
           */

          iov.iov_base = out;
          iov.iov_len  = uart_termios_out_char(&dev->pd_termios,
                                               buffer[ntotal], out,
                                               sizeof(out));
          nwritten = file_writev(&sink, &iov, 1);
          if (nwritten < 0)
            {
              ntotal = ntotal ? ntotal : nwritten;
              break;
            }

          /* Update the count of bytes transferred */

          ntotal++;
        }
    }
  else
    {
      /* Write the 'len' bytes to the sink pipe.  Without O_NONBLOCK, this
       * will block until all 'len' bytes have been written to the pipe.
       */

      ntotal = file_write(&sink, buffer, len);
    }

  /* The master is closed: POSIX wants EIO after a hang-up, not EPIPE */

  if (ntotal == -EPIPE && !dev->pd_master)
    {
      ntotal = -EIO;
    }

  return ntotal;
}

/****************************************************************************
 * Name: pty_ioctl
 *
 * Description:
 *   The standard ioctl method.  This is where ALL of the PWM work is done.
 *
 ****************************************************************************/

static int pty_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct inode *inode;
  FAR struct pty_dev_s *dev;
  FAR struct pty_devpair_s *devpair;
#if defined(CONFIG_SERIAL_WINSIZE) && \
    (defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP))
  pid_t winchpid = INVALID_PROCESS_ID;
#endif
  int ret;

  inode   = filep->f_inode;
  dev     = inode->i_private;
  DEBUGASSERT(dev != NULL && dev->pd_devpair != NULL);
  devpair = dev->pd_devpair;

  /* Get exclusive access */

  ret = nxmutex_lock(&devpair->pp_lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Handle IOCTL commands */

  switch (cmd)
    {
      /* PTY IOCTL commands would be handled here */

      case TIOCGPTN:    /* Get Pty Number (of pty-mux device): FAR int* */
        {
          FAR int *ptyno = (FAR int *)((uintptr_t)arg);

          if (ptyno == NULL)
            {
              ret = -EINVAL;
            }
          else
            {
              *ptyno = devpair->pp_minor;
              ret = OK;
            }
        }
        break;

      case TIOCSPTLCK:  /* Lock/unlock Pty: int */
        {
          if (arg == 0)
            {
              if (devpair->pp_locked)
                {
                  /* Release any waiting threads */

                  ret = nxsem_post(&devpair->pp_slavesem);
                  if (ret >= 0)
                    {
                      devpair->pp_locked = false;
                    }
                }
            }
          else if (!devpair->pp_locked)
            {
              /* Locking */

              ret = nxsem_wait(&devpair->pp_slavesem);
              if (ret >= 0)
                {
                  devpair->pp_locked = true;
                }
            }
        }
        break;

      case TIOCGPTLCK:  /* Get Pty lock state: FAR int* */
        {
          FAR int *ptr = (FAR int *)((uintptr_t)arg);

          if (ptr == NULL)
            {
              ret = -EINVAL;
            }
          else
            {
              *ptr = devpair->pp_locked;
              ret = OK;
            }
        }
        break;

      case TCGETS:
        {
          FAR struct termios *termiosp = (FAR struct termios *)arg;

          if (!termiosp)
            {
              ret = -EINVAL;
              break;
            }

          /* The settings of the terminal are the ones of the slave, also
           * through the master, as on other systems.
           */

          uart_termios_getattr(&devpair->pp_slave.pd_termios, termiosp);
          ret = OK;
        }
        break;

      case TCSETS:
        {
          FAR struct termios *termiosp = (FAR struct termios *)arg;

          if (!termiosp)
            {
              ret = -EINVAL;
              break;
            }

          /* Set the terminal, the slave, also through the master.  The
           * master keeps its own flags: it never echoes what it reads.
           */

          uart_termios_setattr(&devpair->pp_slave.pd_termios, termiosp);
          ret = OK;
        }
        break;

      /* Get the number of bytes that are immediately available for reading
       * from the source pipe.
       */

      case FIONREAD:
        {
          ret = file_ioctl(&dev->pd_src, cmd, arg);
        }
        break;

      /* Get the number of bytes waiting in the sink pipe (FIONWRITE) or the
       * number of unused bytes in the sink pipe (FIONSPACE).
       */

      case FIONWRITE:
      case FIONSPACE:
        {
          ret = file_ioctl(&dev->pd_sink, cmd, arg);
        }
        break;

      /* Resize (PIPEIOC_SETSIZE) or query the size of (PIPEIOC_GETSIZE) the
       * sink pipe, following the same rule as FIONWRITE and FIONSPACE above.
       * A file writing more than the pipe holds is split into that many
       * partial writes, which a protocol carried over the PTY may not
       * tolerate, so let it size the pipe it writes into rather than making
       * every PTY in the system pay for the largest consumer through
       * CONFIG_PSEUDOTERM_RXBUFSIZE and CONFIG_PSEUDOTERM_TXBUFSIZE.  Both
       * ends of a pair have to ask for themselves, which is what keeps the
       * two directions independent.
       */

      case PIPEIOC_SETSIZE:
      case PIPEIOC_GETSIZE:
        {
          ret = file_ioctl(&dev->pd_sink, cmd, arg);
        }
        break;

#ifdef CONFIG_SERIAL_WINSIZE
      case TIOCGWINSZ:
        {
          FAR struct winsize *ws = (FAR struct winsize *)arg;

          if (ws == NULL)
            {
              ret = -EINVAL;
              break;
            }

          *ws = devpair->pp_winsize;
          ret = OK;
        }
        break;

      /* A new size from either end sends SIGWINCH to the foreground
       * process of the slave, after the lock is released.
       */

      case TIOCSWINSZ:
        {
          FAR const struct winsize *ws = (FAR const struct winsize *)arg;

          if (ws == NULL)
            {
              ret = -EINVAL;
              break;
            }

          ret = OK;
          if (memcmp(&devpair->pp_winsize, ws, sizeof(*ws)) != 0)
            {
              devpair->pp_winsize = *ws;
#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
              winchpid = devpair->pp_slave.pd_pid;
#endif
            }
        }
        break;
#endif

#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
      /* Make the controlling terminal of the calling process */

      case TIOCSCTTY:
        {
          /* Save the PID of the foreground process group that is to receive
           * tty-generated signals.  A zero 'arg' selects the calling task
           * (POSIX flag semantics); a positive 'arg' is honored as the
           * target PID (NuttX historical semantics).
           */

          if ((int)arg < 0)
            {
              ret = -EINVAL;
            }
          else
            {
              dev->pd_pid = arg > 0 ? (pid_t)arg : nxsched_getpid();
              ret = 0;
            }
        }
        break;

      /* Set the foreground process group: as tcsetpgrp() passes it, 'arg'
       * points to the process group ID.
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
              dev->pd_pid = *pgrp;
              ret = 0;
            }
        }
        break;

      case TIOCNOTTY:
        {
          dev->pd_pid = INVALID_PROCESS_ID;
          ret = 0;
        }
        break;

      /* Get the foreground process group / session leader.  pgrp == pid. */

      case TIOCGPGRP:
      case TIOCGSID:
        {
          if (dev->pd_pid < 0)
            {
              ret = -ENOTTY;
            }
          else
            {
              *(FAR pid_t *)((uintptr_t)arg) = dev->pd_pid;
              ret = 0;
            }
        }
        break;
#endif

      /* Any unrecognized IOCTL commands will be passed to the contained
       * pipe driver.
       *
       * REVISIT:  The pipe driver supports FIONREAD, FIONWRITE, FIONSPACE,
       * PIPEIOC_PEEK, PIPEIOC_SETSIZE, PIPEIOC_GETSIZE and PIPEIOC_POLICY.
       * All but the last are handled above; PIPEIOC_POLICY should not be
       * managed by applications -- it can break the PTY!
       */

      default:
        {
#if 0
          ret = file_ioctl(&dev->pd_src, cmd, arg);
          if (ret >= 0 || ret == -ENOTTY)
            {
              ret = file_ioctl(&dev->pd_sink, cmd, arg);
            }
#else
          ret = -ENOTTY;
#endif
        }
        break;
    }

  nxmutex_unlock(&devpair->pp_lock);

#if defined(CONFIG_SERIAL_WINSIZE) && \
    (defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP))
  /* In a flat build, the signal handler of the caller runs in nxsig_kill()
   * and can use this PTY.
   */

  if (winchpid > 0)
    {
      nxsig_kill_foreground(winchpid, SIGWINCH);
    }
#endif

  return ret;
}

/****************************************************************************
 * Name: pty_poll
 ****************************************************************************/

static int pty_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                    bool setup)
{
  FAR struct inode *inode;
  FAR struct pty_dev_s *dev;
  FAR struct pty_devpair_s *devpair;
  FAR struct pty_poll_s *pollp = NULL;
  int ret;
  int i;

  inode   = filep->f_inode;
  dev     = inode->i_private;
  devpair = dev->pd_devpair;

  ret = nxmutex_lock(&devpair->pp_lock);
  if (ret < 0)
    {
      return ret;
    }

  if (setup)
    {
      for (i = 0; i < CONFIG_DEV_PTY_NPOLLWAITERS; i++)
        {
          if (dev->pd_poll[i].src == NULL && dev->pd_poll[i].sink == NULL)
            {
              pollp = &dev->pd_poll[i];
              break;
            }
        }

      if (i >= CONFIG_DEV_PTY_NPOLLWAITERS)
        {
          ret = -EBUSY;
          goto errout;
        }
    }
  else
    {
      pollp = (FAR struct pty_poll_s *)fds->priv;
      if (pollp == NULL)
        {
          ret = -EINVAL;
          goto errout;
        }
    }

  /* POLLIN: Data may be read without blocking.  This is also for POLLHUP,
   * which is reported even if no event is requested.
   */

  fds->priv = pollp->src;
  ret = file_poll(&dev->pd_src, fds, setup);
  if (ret < 0)
    {
      goto errout;
    }

  pollp->src = fds->priv;

  /* POLLOUT: Normal data may be written without blocking. */

  if ((fds->events & POLLOUT) != 0)
    {
      fds->priv = pollp->sink;
      ret = file_poll(&dev->pd_sink, fds, setup);
      if (ret < 0)
        {
          if (pollp->src)
            {
              fds->priv = pollp->src;
              file_poll(&dev->pd_src, fds, false);
              pollp->src = NULL;
            }

          goto errout;
        }

      pollp->sink = fds->priv;
    }

  if (setup)
    {
      fds->priv = pollp;
    }

errout:
  nxmutex_unlock(&devpair->pp_lock);
  return ret;
}

/****************************************************************************
 * Name: pty_unlink
 ****************************************************************************/

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int pty_unlink(FAR struct inode *inode)
{
  FAR struct pty_dev_s *dev;
  FAR struct pty_devpair_s *devpair;
  int ret;

  DEBUGASSERT(inode->i_private != NULL);
  dev     = inode->i_private;
  devpair = dev->pd_devpair;
  DEBUGASSERT(dev->pd_devpair != NULL);

  /* Get exclusive access */

  ret = nxmutex_lock(&devpair->pp_lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Indicate that the driver has been unlinked */

  devpair->pp_unlinked = true;

  /* If there are no further open references to the driver, then commit
   * Hara-Kiri now.
   */

  if (devpair->pp_nopen == 0)
    {
      nxmutex_unlock(&devpair->pp_lock);
      pty_destroy(devpair, dev);
      return OK;
    }

  nxmutex_unlock(&devpair->pp_lock);
  return OK;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pty_register2
 *
 * Description:
 *   Create and register PTY master and slave devices.  The slave side of
 *   the interface is always locked initially.  The master must call
 *   unlockpt() before the slave device can be opened.
 *
 * Input Parameters:
 *   minor - The number that qualifies the naming of the created devices.
 *   susv1 - select SUSv1 or BSD behaviour
 *
 * Returned Value:
 *   0 is returned on success; otherwise, the negative error code return
 *   appropriately.
 *
 ****************************************************************************/

int pty_register2(int minor, bool susv1)
{
  FAR struct pty_devpair_s *devpair;
  char devname[16];
  int ret;

  /* Allocate a device instance */

  devpair = kmm_zalloc(sizeof(struct pty_devpair_s));
  if (devpair == NULL)
    {
      return -ENOMEM;
    }

  /* Initialize semaphores & mutex */

  nxsem_init(&devpair->pp_slavesem, 0, 0);
  nxmutex_init(&devpair->pp_lock);

  /* Map CR -> NL from terminal input (master) with ICRNL of the slave, so
   * that a raw mode set through either end turns it off.
   * For some usage like adb shell:
   *   adb shell write \r -> nsh read \n and echo input
   *   nsh write \n -> adb shell read \r\n
   */

  devpair->pp_susv1             = susv1;
  devpair->pp_minor             = minor;
  devpair->pp_locked            = true;
  devpair->pp_master.pd_devpair = devpair;
  devpair->pp_master.pd_master  = true;
  devpair->pp_slave.pd_devpair  = devpair;
  uart_termios_init(&devpair->pp_master.pd_termios, 0, OPOST, 0);
  uart_termios_init(&devpair->pp_slave.pd_termios, ICRNL, OPOST | ONLCR,
                    ECHO | ICANON | ISIG);
#if defined(CONFIG_TTY_SIGINT) || defined(CONFIG_TTY_SIGTSTP)
  /* Initialize  of the task that will receive SIGINT signals. */

  devpair->pp_master.pd_pid = INVALID_PROCESS_ID;
  devpair->pp_slave.pd_pid = INVALID_PROCESS_ID;
#endif

  /* Register the master device
   *
   * BSD style (deprecated): /dev/ptyN
   * SUSv1 style: Master: /dev/ptmx (multiplexor, see ptmx.c)
   *
   * Where N is the minor number
   */

  snprintf(devname, sizeof(devname), "/dev/pty%d", minor);

  ret = register_driver(devname, &g_pty_fops, 0600, &devpair->pp_master);
  if (ret < 0)
    {
      goto errout_with_devpair;
    }

  /* Register the slave device
   *
   * BSD style (deprecated): /dev/ttypN
   * SUSv1 style: /dev/pts/N
   *
   * Where N is the minor number
   */

  if (susv1)
    {
      snprintf(devname, sizeof(devname), "/dev/pts/%d", minor);
    }
  else
    {
      snprintf(devname, sizeof(devname), "/dev/ttyp%d", minor);
    }

  ret = register_driver(devname, &g_pty_fops, 0600, &devpair->pp_slave);
  if (ret < 0)
    {
      goto errout_with_master;
    }

  return OK;

errout_with_master:

  /* Hold a reference so that pty_unlink() does not destroy devpair */

  devpair->pp_nopen++;
  snprintf(devname, sizeof(devname), "/dev/pty%d", minor);
  unregister_driver(devname);

errout_with_devpair:
  nxmutex_destroy(&devpair->pp_lock);
  nxsem_destroy(&devpair->pp_slavesem);
  kmm_free(devpair);
  return ret;
}

/****************************************************************************
 * Name: pty_register
 *
 * Description:
 *   Create and register PTY master and slave devices.  The master device
 *   will be registered at /dev/ptyN and slave at /dev/ttypN where N is
 *   the provided minor number.
 *
 *   The slave side of the interface is always locked initially.  The
 *   master must call unlockpt() before the slave device can be opened.
 *
 * Input Parameters:
 *   minor - The number that qualifies the naming of the created devices.
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is returned on
 *   any failure.
 *
 ****************************************************************************/

int pty_register(int minor)
{
  return pty_register2(minor, false);
}
