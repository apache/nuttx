/****************************************************************************
 * arch/sim/src/sim/posix/sim_hostuart.c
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

/* posix_openpt(), grantpt(), unlockpt() and ptsname() are XSI interfaces
 * that glibc only declares with an explicit feature test macro.  BSD and
 * macOS expose them by default.
 */

#if defined(__linux__) && !defined(_GNU_SOURCE)
#  define _GNU_SOURCE
#endif

#include <sys/ioctl.h>
#include <fcntl.h>
#include <stdbool.h>
#include <unistd.h>
#include <string.h>
#include <stdlib.h>
#include <termios.h>
#include <poll.h>
#include <signal.h>
#include <pthread.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>

#include "sim_internal.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct host_uart_speed_s
{
  unsigned int baud;  /* Baud rate */
  speed_t      code;  /* Baud rate code of the host */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct termios g_cooked;
static bool g_istty;
static int g_stdin_flags = -1;
static int g_stdout_flags = -1;

/* The baud rates of the host */

static const struct host_uart_speed_s g_host_speeds[] =
{
  { 0,       B0 },
  { 50,      B50 },
  { 75,      B75 },
  { 110,     B110 },
  { 134,     B134 },
  { 150,     B150 },
  { 200,     B200 },
  { 300,     B300 },
  { 600,     B600 },
  { 1200,    B1200 },
  { 1800,    B1800 },
  { 2400,    B2400 },
  { 4800,    B4800 },
  { 9600,    B9600 },
  { 19200,   B19200 },
  { 38400,   B38400 },
#ifdef B57600
  { 57600,   B57600 },
#endif
#ifdef B115200
  { 115200,  B115200 },
#endif
#ifdef B230400
  { 230400,  B230400 },
#endif
#ifdef B460800
  { 460800,  B460800 },
#endif
#ifdef B500000
  { 500000,  B500000 },
#endif
#ifdef B576000
  { 576000,  B576000 },
#endif
#ifdef B921600
  { 921600,  B921600 },
#endif
#ifdef B1000000
  { 1000000, B1000000 },
#endif
#ifdef B1152000
  { 1152000, B1152000 },
#endif
#ifdef B1500000
  { 1500000, B1500000 },
#endif
#ifdef B2000000
  { 2000000, B2000000 },
#endif
#ifdef B2500000
  { 2500000, B2500000 },
#endif
#ifdef B3000000
  { 3000000, B3000000 },
#endif
#ifdef B3500000
  { 3500000, B3500000 },
#endif
#ifdef B4000000
  { 4000000, B4000000 },
#endif
};

#define HOST_NSPEEDS (sizeof(g_host_speeds) / sizeof(g_host_speeds[0]))

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: setrawmode
 ****************************************************************************/

static void setrawmode(int fd)
{
  struct termios raw;

  tcgetattr(fd, &raw);

  /* Switch to raw mode */

  cfmakeraw(&raw);

  /* Disable output processing, We need to exclude stdout to prevent the
   * terminal configuration from being changed after an abnormal exit.
   */

  if (fd == 0)
    {
      raw.c_oflag |= OPOST;
    }

  tcsetattr(fd, TCSANOW, &raw);
}

/****************************************************************************
 * Name: restoreblocking
 ****************************************************************************/

static void restoreblocking(int fd, int saved)
{
  int flags;

  /* Only undo O_NONBLOCK if we set it.  Keep other flag changes. */

  if (saved >= 0 && (saved & O_NONBLOCK) == 0)
    {
      flags = fcntl(fd, F_GETFL);
      if (flags >= 0 && (flags & O_NONBLOCK) != 0)
        {
          fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);
        }
    }
}

/****************************************************************************
 * Name: restoremode
 ****************************************************************************/

static void restoremode(void)
{
  if (g_istty)
    {
      tcsetattr(STDIN_FILENO, TCSANOW, &g_cooked);
    }

  restoreblocking(STDIN_FILENO, g_stdin_flags);
  restoreblocking(STDOUT_FILENO, g_stdout_flags);
}

/****************************************************************************
 * Name: restoremode_on_sigterm
 ****************************************************************************/

static void restoremode_on_sigterm(int signo)
{
  /* Keep the handler's signal mask, including SIGTTOU, during cleanup. */

  restoremode();

  /* SA_RESETHAND restored the default action.  Re-raise SIGTERM using
   * the host pthread APIs since raise() can resolve to NuttX libc.
   */

  pthread_kill(pthread_self(), signo);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: host_uart_restore
 ****************************************************************************/

void host_uart_restore(void)
{
  host_uninterruptible(restoremode);
}

/****************************************************************************
 * Name: host_uart_start
 ****************************************************************************/

void host_uart_start(void)
{
  struct sigaction act;
  int nonblock = 1;

  /* stdin and stdout can share an open file description.  Save both
   * sets of flags before making either descriptor nonblocking.
   */

  g_stdin_flags  = host_uninterruptible(fcntl, STDIN_FILENO, F_GETFL);
  g_stdout_flags = host_uninterruptible(fcntl, STDOUT_FILENO, F_GETFL);
  g_istty = host_uninterruptible(tcgetattr, STDIN_FILENO, &g_cooked) == 0;

  /* Keep inherited signal handling if it is already set.  Block
   * SIGTTOU during restoration in case the simulator is in the
   * background.
   */

  if (sigaction(SIGTERM, NULL, &act) == 0 && act.sa_handler == SIG_DFL)
    {
      memset(&act, 0, sizeof(act));
      act.sa_handler = restoremode_on_sigterm;
      act.sa_flags = SA_RESETHAND;
      sigemptyset(&act.sa_mask);
      sigaddset(&act.sa_mask, SIGTTOU);
      sigaddset(&act.sa_mask, SIGTERM);
      sigaction(SIGTERM, &act, NULL);
    }

  host_uninterruptible(atexit, host_uart_restore);
  if (g_istty)
    {
      host_uninterruptible(setrawmode, STDIN_FILENO);
    }

  host_uninterruptible(ioctl, 0, FIONBIO, &nonblock);

  /* Set stdout to non-blocking to prevent write(1, ...) from blocking
   * the entire sim process when the host pipe buffer is full.
   */

  host_uninterruptible(ioctl, 1, FIONBIO, &nonblock);
}

/****************************************************************************
 * Name: host_uart_open
 ****************************************************************************/

int host_uart_open(const char *pathname)
{
  int fd;

  fd = host_uninterruptible(open, pathname, O_RDWR | O_NONBLOCK);
  if (fd >= 0)
    {
      /* keep raw mode */

      host_uninterruptible(setrawmode, fd);
    }
  else
    {
      fd = -errno;
    }

  return fd;
}

/****************************************************************************
 * Name: host_uart_openpty
 ****************************************************************************/

int host_uart_openpty(const char *name)
{
  const char *slave;
  int flags;
  int ret;
  int fd;

  /* Use the portable POSIX pseudo-terminal interface rather than the
   * Linux-only TIOCGPTN/TIOCSPTLCK ioctls so that this builds and works on
   * every POSIX host (Linux, FreeBSD and other BSDs, macOS).
   */

  fd = posix_openpt(O_RDWR | O_NOCTTY);
  if (fd < 0)
    {
      return -errno;
    }

  if (grantpt(fd) < 0 || unlockpt(fd) < 0)
    {
      ret = -errno;
      goto errout;
    }

  slave = ptsname(fd);
  if (slave == NULL)
    {
      ret = -errno;
      goto errout;
    }

  /* posix_openpt() does not accept O_NONBLOCK/O_CLOEXEC on all hosts */

  flags = fcntl(fd, F_GETFL);
  if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0 ||
      fcntl(fd, F_SETFD, FD_CLOEXEC) < 0)
    {
      ret = -errno;
      goto errout;
    }

  setrawmode(fd);

  printf("%s connected to pseudotty: %s\n", name, slave);

  return fd;

errout:
  close(fd);
  return ret;
}

/****************************************************************************
 * Name: host_uart_close
 ****************************************************************************/

void host_uart_close(int fd)
{
  host_uninterruptible(close, fd);
}

/****************************************************************************
 * Name: host_uart_puts
 ****************************************************************************/

int host_uart_puts(int fd, const char *buf, size_t size)
{
  int ret;

  do
    {
      ret = host_uninterruptible(write, fd, buf, size);
    }
  while (ret < 0 && errno == EINTR);

  return ret < 0 ? -errno : ret;
}

/****************************************************************************
 * Name: host_uart_gets
 ****************************************************************************/

int host_uart_gets(int fd, char *buf, size_t size)
{
  int ret;

  do
    {
      ret = host_uninterruptible(read, fd, buf, size);
    }
  while (ret < 0 && errno == EINTR);

  return ret < 0 ? -errno : ret;
}

/****************************************************************************
 * Name: host_uart_getattr
 ****************************************************************************/

int host_uart_getattr(int fd, unsigned int *cflag, unsigned int *speed)
{
  struct termios t;
  speed_t code;
  size_t i;

  if (host_uninterruptible(tcgetattr, fd, &t) < 0)
    {
      return -errno;
    }

  code = cfgetospeed(&t);
  for (i = 0; i < HOST_NSPEEDS; i++)
    {
      if (g_host_speeds[i].code == code)
        {
          *cflag = t.c_cflag;
          *speed = g_host_speeds[i].baud;
          return 0;
        }
    }

  return -EINVAL;
}

/****************************************************************************
 * Name: host_uart_setattr
 ****************************************************************************/

int host_uart_setattr(int fd, unsigned int cflag, unsigned int speed)
{
  struct termios t;
  size_t i;

  for (i = 0; i < HOST_NSPEEDS; i++)
    {
      if (g_host_speeds[i].baud == speed)
        {
          break;
        }
    }

  if (i == HOST_NSPEEDS)
    {
      return -EINVAL;
    }

  if (host_uninterruptible(tcgetattr, fd, &t) < 0)
    {
      return -errno;
    }

  /* The host may keep the baud rate in c_cflag: set it after c_cflag */

  t.c_cflag = cflag;
  if (cfsetispeed(&t, g_host_speeds[i].code) < 0 ||
      cfsetospeed(&t, g_host_speeds[i].code) < 0 ||
      host_uninterruptible(tcsetattr, fd, TCSANOW, &t) < 0)
    {
      return -errno;
    }

  return 0;
}

/****************************************************************************
 * Name: host_uart_checkin
 ****************************************************************************/

bool host_uart_checkin(int fd)
{
  struct pollfd pfd;

  pfd.fd     = fd;
  pfd.events = POLLIN;
  return host_uninterruptible(poll, &pfd, 1, 0) == 1 &&
         (pfd.revents & POLLIN) != 0;
}

/****************************************************************************
 * Name: host_uart_checkout
 ****************************************************************************/

bool host_uart_checkout(int fd)
{
  struct pollfd pfd;

  pfd.fd     = fd;
  pfd.events = POLLOUT;
  return host_uninterruptible(poll, &pfd, 1, 0) == 1 &&
         (pfd.revents & POLLOUT) != 0;
}

/****************************************************************************
 * Name: host_printf
 ****************************************************************************/

void host_printf(const char *fmt, ...)
{
  va_list ap;

  va_start(ap, fmt);
  vprintf(fmt, ap);
  va_end(ap);
}
