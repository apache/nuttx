/****************************************************************************
 * fs/vfs/fs_select.c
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

#include <sys/select.h>
#include <sys/time.h>

#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <poll.h>
#include <string.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>

#include <nuttx/kmalloc.h>
#include <nuttx/cancelpt.h>
#include <nuttx/fs/fs.h>
#include <nuttx/lib/lib.h>

#include "inode/inode.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_FDCHECK
#  undef FD_ISSET
#  define FD_ISSET(fd,set) \
 (((((fd_set*)(set))->arr)[_FD_NDX(fd)] & (UINT32_C(1) << _FD_BIT(fd))) != 0)
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nx_select
 *
 * Description:
 *   nx_select() is the internal form of select() and pselect().  It
 *   returns a negated errno value on failure and does not set errno.
 *
 * Input Parameters:
 *   nfds - the maximum fd number (+1) of any descriptor in any of the
 *     three sets.
 *   readfds - the set of descriptions to monitor for read-ready events
 *   writefds - the set of descriptions to monitor for write-ready events
 *   exceptfds - the set of descriptions to monitor for error events
 *   timeout - Return at this time if none of these events of interest
 *     occur.
 *   sigmask - Optional temporary signal mask, given to nx_poll().
 *
 *  Returned Value:
 *   0: Timer expired
 *  >0: The number of bits set in the three sets of descriptors
 *  <0: A negated errno value
 *
 ****************************************************************************/

int nx_select(int nfds, FAR fd_set *readfds, FAR fd_set *writefds,
              FAR fd_set *exceptfds, FAR struct timeval *timeout,
              FAR const sigset_t *sigmask)
{
  struct pollfd *pollset = NULL;
  int fd;
  int npfds;
  int msec;
  int ndx;
  int ret;

  if (nfds < 0)
    {
      return -EINVAL;
    }

  /* Convert the timeout to milliseconds */

  if (timeout != NULL)
    {
      if (timeout->tv_sec < 0 || timeout->tv_usec < 0 ||
          timeout->tv_usec >= USEC_PER_SEC)
        {
          return -EINVAL;
        }

      /* Calculate the timeout in milliseconds, clamping to INT_MAX
       * to prevent integer overflow.
       */

      if (timeout->tv_sec > (INT_MAX - 1000) / 1000)
        {
          msec = INT_MAX;
        }
      else
        {
          msec = timeout->tv_sec * 1000 + (timeout->tv_usec + 999) / 1000;
        }
    }
  else
    {
      /* Any negative value of msec means no timeout */

      msec = -1;
    }

#ifdef CONFIG_FDCHECK
  nfds = fdcheck_restore(nfds - 1) + 1;
#endif

  if (nfds < 0 || nfds > FD_SETSIZE)
    {
      return -EINVAL;
    }

  /* How many pollfd structures do we need to allocate? */

  /* Initialize the descriptor list for poll() */

  for (fd = 0, npfds = 0; fd < nfds; fd++)
    {
      /* Check if any monitor operation is requested on this fd */

      if ((readfds   && FD_ISSET(fd, readfds))  ||
          (writefds  && FD_ISSET(fd, writefds)) ||
          (exceptfds && FD_ISSET(fd, exceptfds)))
        {
          /* Yes.. increment the count of pollfds structures needed */

          npfds++;
        }
    }

  /* Allocate the descriptor list for poll() */

  if (npfds > 0)
    {
      pollset = (FAR struct pollfd *)
        lib_get_tempbuffer(npfds * sizeof(struct pollfd));

      if (pollset == NULL)
        {
          return -ENOMEM;
        }

      memset(pollset, 0, npfds * sizeof(struct pollfd));
    }

  /* Initialize the descriptor list for poll() */

  for (fd = 0, ndx = 0; pollset != NULL && fd < nfds; fd++)
    {
      int incr = 0;

      /* The readfs set holds the set of FDs that the caller can be assured
       * of reading from without blocking.  Note that POLLHUP is included as
       * a read-able condition.  POLLHUP will be reported at the end-of-file
       * or when a connection is lost.  In either case, the read() can then
       * be performed without blocking.
       */

      if (readfds && FD_ISSET(fd, readfds))
        {
#ifdef CONFIG_FDCHECK
          pollset[ndx].fd      = fdcheck_protect(fd);
#else
          pollset[ndx].fd      = fd;
#endif
          pollset[ndx].events |= POLLIN;
          incr                 = 1;
        }

      /* The writefds set holds the set of FDs that the caller can be assured
       * of writing to without blocking.
       */

      if (writefds && FD_ISSET(fd, writefds))
        {
#ifdef CONFIG_FDCHECK
          pollset[ndx].fd      = fdcheck_protect(fd);
#else
          pollset[ndx].fd      = fd;
#endif
          pollset[ndx].events |= POLLOUT;
          incr                 = 1;
        }

      /* The exceptfds set holds the set of FDs that are watched for
       * exceptions
       */

      if (exceptfds && FD_ISSET(fd, exceptfds))
        {
#ifdef CONFIG_FDCHECK
          pollset[ndx].fd      = fdcheck_protect(fd);
#else
          pollset[ndx].fd      = fd;
#endif
          incr                  = 1;
        }

      ndx += incr;
    }

  DEBUGASSERT(ndx == npfds);

  /* Then let poll do all of the real work.  nx_poll() sets the mask only
   * after the poll setup, outside of the critical section.
   */

  ret = nx_poll(pollset, npfds, msec, sigmask);

  /* "[EBADF] One or more of the file descriptor sets specified a file
   * descriptor that is not a valid open file descriptor."  poll() reports
   * such a descriptor with POLLNVAL.  The sets stay as they are.
   */

  for (ndx = 0; ret > 0 && ndx < npfds; ndx++)
    {
      if ((pollset[ndx].revents & POLLNVAL) != 0)
        {
          ret = -EBADF;
          goto errout;
        }
    }

  /* Now set up the return values */

  if (readfds)
    {
      memset(readfds, 0, sizeof(fd_set));
    }

  if (writefds)
    {
      memset(writefds, 0, sizeof(fd_set));
    }

  if (exceptfds)
    {
      memset(exceptfds, 0, sizeof(fd_set));
    }

  /* Convert the poll descriptor list back into selects 3 bitsets */

  if (ret > 0)
    {
      ret = 0;
      for (ndx = 0; ndx < npfds; ndx++)
        {
          /* Check for read conditions.  Note that POLLHUP is included as a
           * read condition.  POLLHUP will be reported when no more data will
           * be available (such as when a connection is lost).  In either
           * case, the read() can then be performed without blocking.
           *
           * POLLERR is a read and a write condition too: a read() or a
           * write() then returns at once, with an error.  poll() reports
           * POLLHUP and POLLERR even when they were not asked for, so set
           * only the bits that the caller asked for.
           */

          if (readfds && (pollset[ndx].events & POLLIN) != 0)
            {
              if (pollset[ndx].revents & (POLLIN | POLLHUP | POLLERR))
                {
                  FD_SET(pollset[ndx].fd, readfds);
                  ret++;
                }
            }

          /* Check for write conditions */

          if (writefds && (pollset[ndx].events & POLLOUT) != 0)
            {
              if (pollset[ndx].revents & (POLLOUT | POLLHUP | POLLERR))
                {
                  FD_SET(pollset[ndx].fd, writefds);
                  ret++;
                }
            }

          /* Check for exceptions */

          if (exceptfds)
            {
              if (pollset[ndx].revents & POLLERR)
                {
                  FD_SET(pollset[ndx].fd, exceptfds);
                  ret++;
                }
            }
        }
    }

errout:
  if (pollset != NULL)
    {
      lib_put_tempbuffer(pollset);
    }

  return ret;
}

/****************************************************************************
 * Name: select
 *
 * Description:
 *   select() allows a program to monitor multiple file descriptors, waiting
 *   until one or more of the file descriptors become "ready" for some class
 *   of I/O operation (e.g., input possible).  A file descriptor is
 *   considered  ready if it is possible to perform the corresponding I/O
 *   operation (e.g., read(2)) without blocking.
 *
 *   NOTE: poll() is the fundamental API for performing such monitoring
 *   operation under NuttX.  select() is provided for compatibility and
 *   is simply a layer of added logic on top of poll().  As such, select()
 *   is more wasteful of resources and poll() is the recommended API to be
 *   used.
 *
 * Input Parameters:
 *   nfds - the maximum fd number (+1) of any descriptor in any of the
 *     three sets.
 *   readfds - the set of descriptions to monitor for read-ready events
 *   writefds - the set of descriptions to monitor for write-ready events
 *   exceptfds - the set of descriptions to monitor for error events
 *   timeout - Return at this time if none of these events of interest
 *     occur.
 *
 *  Returned Value:
 *   0: Timer expired
 *  >0: The number of bits set in the three sets of descriptors
 *  -1: An error occurred (errno will be set appropriately)
 *
 ****************************************************************************/

int select(int nfds, FAR fd_set *readfds, FAR fd_set *writefds,
           FAR fd_set *exceptfds, FAR struct timeval *timeout)
{
  int ret = nx_select(nfds, readfds, writefds, exceptfds, timeout, NULL);

  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return ret;
}
