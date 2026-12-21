/****************************************************************************
 * net/udp/udp_netpoll.c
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

#include <stdint.h>
#include <assert.h>
#include <poll.h>
#include <nuttx/debug.h>

#include <nuttx/net/net.h>
#include <nuttx/poll.h>
#include <nuttx/semaphore.h>

#include "devif/devif.h"
#include "netdev/netdev.h"
#include "socket/socket.h"
#include "utils/utils.h"
#include "udp/udp.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: udp_poll_eventhandler
 *
 * Description:
 *   This function is called to perform the actual UDP receive operation
 *   via the device interface layer.
 *
 * Input Parameters:
 *   dev      The structure of the network driver that caused the event
 *   pvpriv   An instance of struct udp_poll_s cast to void*
 *   flags    Set of events describing why the callback was invoked
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   This function must be called with the network locked.
 *
 ****************************************************************************/

static uint32_t udp_poll_eventhandler(FAR struct net_driver_s *dev,
                                      FAR void *pvpriv, uint32_t flags)
{
  FAR struct udp_poll_s *info = pvpriv;

  ninfo("flags: %" PRIx32 "\n", flags);

  DEBUGASSERT(!info || (info->conn && info->fds));

  /* 'priv' might be null in some race conditions (?) */

  if (info)
    {
      pollevent_t eventset = 0;

      /* Check for data or connection availability events. */

      if ((flags & UDP_NEWDATA) != 0)
        {
          eventset |= POLLIN;
        }

      /* Check for loss of connection events. */

      if ((flags & NETDEV_DOWN) != 0)
        {
          eventset |= (POLLHUP | POLLERR);
        }

      /* A poll is a sign that we are free to send data.  But the device
       * polls the UDP connections when any of them sends, so an epoll set
       * (POLLALWAYS) gets POLLOUT only for a send of this connection: a
       * poll while sendto() waits, or udp_pollout_notify() with write
       * buffers.  There a poll also gives it with data or after no room.
       */

#ifdef CONFIG_NET_UDP_WRITE_BUFFERS
      else if (psock_udp_cansend(info->conn) >= 0)
        {
          if ((info->fds->events & POLLALWAYS) == 0 || info->full ||
              (flags & UDP_NEWDATA) != 0)
            {
              eventset |= POLLOUT;
            }

          info->full = false;
        }
      else
        {
          info->full = true;
        }
#else
      else if (psock_udp_cansend(info->conn) >= 0 &&
               ((info->fds->events & POLLALWAYS) == 0 ||
                info->conn->sending > 0))
        {
          eventset |= POLLOUT;
        }
#endif

#ifdef CONFIG_NET_TIMESTAMP
      /* Check for timestamping data */

      if (!IOB_QEMPTY(&info->conn->sconn.s_errahead))
        {
          eventset |= POLLPRI | POLLERR;
        }
#endif

      /* Awaken the caller of poll() is requested event occurred. */

      poll_notify(&info->fds, 1, eventset);
    }

  return flags;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: udp_pollsetup
 *
 * Description:
 *   Setup to monitor events on one UDP/IP socket
 *
 * Input Parameters:
 *   psock - The UDP/IP socket of interest
 *   fds   - The structure describing the events to be monitored, OR NULL if
 *           this is a request to stop monitoring events.
 *
 * Returned Value:
 *  0: Success; Negated errno on failure
 *
 ****************************************************************************/

int udp_pollsetup(FAR struct socket *psock, FAR struct pollfd_s *fds)
{
  FAR struct udp_conn_s *conn;
  FAR struct udp_poll_s *info;
  FAR struct devif_callback_s *cb;
  FAR struct net_driver_s *dev;
  pollevent_t eventset = 0;
  int ret = OK;

  /* Some of the following must be atomic */

  conn = psock->s_conn;

  /* Sanity check */

  if (conn == NULL || fds == NULL)
    {
      return -EINVAL;
    }

  dev = udp_find_laddr_device(conn);

  conn_dev_lock(&conn->sconn, dev);

  /* Find a container to hold the poll information */

  info = conn->pollinfo;
  while (info->conn != NULL)
    {
      if (++info >= &conn->pollinfo[CONFIG_NET_UDP_NPOLLWAITERS])
        {
          ret = -ENOMEM;
          goto errout_with_lock;
        }
    }

  /* Get the device that will provide the provide the NETDEV_DOWN event.
   * NOTE: in the event that the local socket is bound to INADDR_ANY, the
   * dev value will be zero and there will be no NETDEV_DOWN notifications.
   */

  info->dev = dev;

  /* Allocate a UDP callback structure */

  cb = udp_callback_alloc(info->dev, conn);
  if (cb == NULL)
    {
      nwarn("WARNING: Failed to allocate UDP poll callback\n");
      ret = -EBUSY;
      goto errout_with_lock;
    }

  /* Initialize the poll info container */

  info->conn = conn;
  info->fds  = fds;
  info->cb   = cb;

  /* Initialize the callback structure.  Save the reference to the info
   * structure as callback private data so that it will be available during
   * callback processing.
   */

  cb->flags = NETDEV_DOWN;
  cb->priv  = info;
  cb->event = udp_poll_eventhandler;

  if ((fds->events & POLLOUT) != 0)
    {
      cb->flags |= UDP_POLL;
    }

  if ((fds->events & POLLIN) != 0)
    {
      cb->flags |= UDP_NEWDATA;
    }

#ifdef CONFIG_NET_TIMESTAMP
  if ((fds->events & POLLPRI) != 0)
    {
      cb->flags |= UDP_NEWDATA;
    }
#endif

  /* Save the reference in the poll info structure as fds private as well
   * for use during poll teardown as well.
   */

  fds->priv = info;

  /* Check for read data availability now */

  if (conn->readahead != NULL)
    {
      /* Normal data may be read without blocking. */

      eventset |= POLLRDNORM;
    }

#ifdef CONFIG_NET_TIMESTAMP
  if (!IOB_QEMPTY(&conn->sconn.s_errahead))
    {
      eventset |= POLLPRI | POLLERR;
    }
#endif

  if (psock_udp_cansend(conn) >= 0)
    {
      /* Normal data may be sent without blocking (at least one byte). */

      eventset |= POLLWRNORM;
    }

#ifdef CONFIG_NET_UDP_WRITE_BUFFERS
  info->full = (eventset & POLLWRNORM) == 0;
#endif

  /* Check if any requested events are already in effect */

  poll_notify(&fds, 1, eventset);

errout_with_lock:
  conn_dev_unlock(&conn->sconn, dev);

  return ret;
}

/****************************************************************************
 * Name: udp_pollout_notify
 *
 * Description:
 *   Report POLLOUT to the epoll sets that wait on the connection.  The
 *   send logic calls it when a datagram of the connection left its write
 *   buffers, so there is room for a new one (Linux reports EPOLLOUT when a
 *   datagram that the socket sent leaves it).  The waiters of poll() and
 *   select() get POLLOUT from each poll of the device.
 *
 * Input Parameters:
 *   conn - The UDP connection of interest
 *
 * Assumptions:
 *   The connection is locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_UDP_WRITE_BUFFERS
void udp_pollout_notify(FAR struct udp_conn_s *conn)
{
  FAR struct devif_callback_s *cb;
  FAR struct udp_poll_s *info;
  bool cansend = psock_udp_cansend(conn) >= 0;

  for (cb = conn->sconn.s_list; cb != NULL; cb = cb->nxtconn)
    {
      info = cb->priv;
      if (cb->event == udp_poll_eventhandler && info != NULL &&
          (info->fds->events & (POLLALWAYS | POLLOUT)) ==
          (POLLALWAYS | POLLOUT))
        {
          info->full = !cansend;
          if (cansend)
            {
              poll_notify(&info->fds, 1, POLLOUT);
            }
        }
    }
}

/****************************************************************************
 * Name: udp_pollout_full
 *
 * Description:
 *   Tell the epoll sets that wait on the connection that a send found no
 *   free write buffer.  They get POLLOUT at the first poll that finds one.
 *
 * Input Parameters:
 *   conn - The UDP connection of interest
 *
 * Assumptions:
 *   The connection is locked.
 *
 ****************************************************************************/

void udp_pollout_full(FAR struct udp_conn_s *conn)
{
  FAR struct devif_callback_s *cb;
  FAR struct udp_poll_s *info;

  for (cb = conn->sconn.s_list; cb != NULL; cb = cb->nxtconn)
    {
      info = cb->priv;
      if (cb->event == udp_poll_eventhandler && info != NULL)
        {
          info->full = true;
        }
    }
}
#endif

/****************************************************************************
 * Name: udp_pollteardown
 *
 * Description:
 *   Teardown monitoring of events on an UDP/IP socket
 *
 * Input Parameters:
 *   psock - The UDP socket of interest
 *   fds   - The structure describing the events to be monitored, OR NULL if
 *           this is a request to stop monitoring events.
 *
 * Returned Value:
 *  0: Success; Negated errno on failure
 *
 ****************************************************************************/

int udp_pollteardown(FAR struct socket *psock, FAR struct pollfd_s *fds)
{
  FAR struct udp_conn_s *conn;
  FAR struct udp_poll_s *info;

  /* Some of the following must be atomic? */

  conn = psock->s_conn;

  /* Sanity check */

  if (!conn || !fds->priv)
    {
      return -EINVAL;
    }

  /* Recover the socket descriptor poll state info from the poll structure */

  info = (FAR struct udp_poll_s *)fds->priv;
  DEBUGASSERT(info->fds != NULL && info->cb != NULL);
  if (info != NULL)
    {
      conn_dev_lock(&conn->sconn, info->dev);

      /* Release the callback */

      udp_callback_free(info->dev, conn, info->cb);

      /* Release the poll/select data slot */

      info->fds->priv = NULL;

      /* Then free the poll info container */

      info->conn = NULL;
      conn_dev_unlock(&conn->sconn, info->dev);
    }

  return OK;
}
