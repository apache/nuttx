/****************************************************************************
 * net/icmp/icmp_sockif.c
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
#include <sys/socket.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <netinet/in.h>
#include <nuttx/debug.h>
#include <nuttx/poll.h>

#include <nuttx/mm/iob.h>
#include <nuttx/net/net.h>
#include <nuttx/net/icmp.h>
#ifdef CONFIG_NET_IGMP_SOCKET
#  include <nuttx/net/igmp.h>
#endif
#include <socket/socket.h>

#include "icmp/icmp.h"
#include "inet/inet.h"
#include "netdev/netdev.h"
#include "netforward/netforward.h"
#include "utils/utils.h"

#ifdef CONFIG_NET_ICMP_SOCKET

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int        icmp_setup(FAR struct socket *psock);
static sockcaps_t icmp_sockcaps(FAR struct socket *psock);
static void       icmp_addref(FAR struct socket *psock);
static int        icmp_netpoll(FAR struct socket *psock,
                               FAR struct pollfd_s *fds, bool setup);
static int        icmp_close(FAR struct socket *psock);
#ifdef CONFIG_NET_SOCKOPTS
static int        icmp_getsockopt(FAR struct socket *psock, int level,
                                  int option, FAR void *value,
                                  FAR socklen_t *value_len);
static int        icmp_setsockopt(FAR struct socket *psock, int level,
                                  int option, FAR const void *value,
                                  socklen_t value_len);
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

const struct sock_intf_s g_icmp_sockif =
{
  icmp_setup,       /* si_setup */
  icmp_sockcaps,    /* si_sockcaps */
  icmp_addref,      /* si_addref */
  NULL,             /* si_bind */
  NULL,             /* si_getsockname */
  NULL,             /* si_getpeername */
  NULL,             /* si_listen */
  NULL,             /* si_connect */
  NULL,             /* si_accept */
  icmp_netpoll,     /* si_poll */
  icmp_sendmsg,     /* si_sendmsg */
  icmp_recvmsg,     /* si_recvmsg */
  icmp_close,       /* si_close */
  icmp_ioctl,       /* si_ioctl */
  NULL,             /* si_socketpair */
  NULL              /* si_shutdown */
#ifdef CONFIG_NET_SOCKOPTS
  , icmp_getsockopt /* si_getsockopt */
  , icmp_setsockopt /* si_setsockopt */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: icmp_setup
 *
 * Description:
 *   Called for socket() to verify that the provided socket type and
 *   protocol are usable by this address family.  Perform any family-
 *   specific socket fields.
 *
 * Input Parameters:
 *   psock    A pointer to a user allocated socket structure to be
 *            initialized.
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  Otherwise, a negated errno value is
 *   returned.
 *
 ****************************************************************************/

static int icmp_setup(FAR struct socket *psock)
{
  /* SOCK_DGRAM and IPPROTO_ICMP are supported, and SOCK_RAW with
   * IPPROTO_IGMP if NET_IGMP_SOCKET is enabled.
   */

  if (((psock->s_type == SOCK_DGRAM || psock->s_type == SOCK_RAW) &&
       psock->s_proto == IPPROTO_ICMP) || ICMP_IS_IGMP_SOCKET(psock))
    {
      /* Allocate the IPPROTO_ICMP socket connection structure and save in
       * the new socket instance.
       */

      FAR struct icmp_conn_s *conn = icmp_alloc();

      if (conn == NULL)
        {
          /* Failed to reserve a connection structure */

          return -ENOMEM;
        }

      /* Set the reference count on the connection structure.
       * This reference count will be incremented only if the socket is
       * dup'ed
       */

      DEBUGASSERT(conn->crefs == 0);
      conn->crefs = 1;
#ifdef CONFIG_NET_IGMP_SOCKET
      conn->proto = psock->s_proto;
      conn->mcast_ttl = IGMP_TTL;
#endif
      if (psock->s_type != SOCK_RAW)
        {
          conn->filter = UINT32_MAX;
        }

      /* Save the pre-allocated connection in the socket structure */

      psock->s_conn = conn;
      return OK;
    }
  else
    {
      nwarn("WARNING: Unsupported ICMP socket type: %d proto: %d\n",
           psock->s_type, psock->s_proto);
      return -EPROTONOSUPPORT;
    }
}

/****************************************************************************
 * Name: icmp_sockcaps
 *
 * Description:
 *   Return the bit encoded capabilities of this socket.
 *
 * Input Parameters:
 *   psock - Socket structure of the socket whose capabilities are being
 *           queried.
 *
 * Returned Value:
 *   The set of socket capabilities is returned.
 *
 ****************************************************************************/

static sockcaps_t icmp_sockcaps(FAR struct socket *psock)
{
  return SOCKCAP_NONBLOCKING;
}

/****************************************************************************
 * Name: icmp_addref
 *
 * Description:
 *   Increment the reference count on the underlying connection structure.
 *
 * Input Parameters:
 *   psock - Socket structure of the socket whose reference count will be
 *           incremented.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void icmp_addref(FAR struct socket *psock)
{
  FAR struct icmp_conn_s *conn;

  conn = psock->s_conn;
  DEBUGASSERT(conn->crefs > 0 && conn->crefs < 255);
  conn->crefs++;
}

/****************************************************************************
 * Name: icmp_netpoll
 *
 * Description:
 *   The standard poll() operation redirects operations on socket descriptors
 *   to net_poll which, indiectly, calls to function.
 *
 * Input Parameters:
 *   psock - An instance of the internal socket structure.
 *   fds   - The structure describing the events to be monitored, OR NULL if
 *           this is a request to stop monitoring events.
 *   setup - true: Setup up the poll; false: Teardown the poll
 *
 * Returned Value:
 *  0: Success; Negated errno on failure
 *
 ****************************************************************************/

static int icmp_netpoll(FAR struct socket *psock, FAR struct pollfd_s *fds,
                        bool setup)
{
  /* Check if we are setting up or tearing down the poll */

  if (setup)
    {
      /* Perform the ICMP poll() setup */

      return icmp_pollsetup(psock, fds);
    }
  else
    {
      /* Perform the ICMP poll() teardown */

      return icmp_pollteardown(psock, fds);
    }
}

/****************************************************************************
 * Name: icmp_close
 *
 * Description:
 *   Performs the close operation on a raw packet socket instance
 *
 * Input Parameters:
 *   psock   Socket instance
 *
 * Returned Value:
 *   0 on success; a negated errno value is returned on any failure.
 *
 * Assumptions:
 *
 ****************************************************************************/

static int icmp_close(FAR struct socket *psock)
{
  FAR struct icmp_conn_s *conn;

  conn = psock->s_conn;

  /* Is this the last reference to the connection structure (there could be\
   * more if the socket was dup'ed).
   */

  DEBUGASSERT(conn->crefs > 0);

  if (conn->crefs <= 1)
    {
#ifdef CONFIG_NET_IPFORWARD_MULTICAST
      /* If this socket owns the IPv4 multicast routing, release it and
       * delete its vifs and entries before the connection can be reused.
       * This fails harmlessly if it is not the owner.  The lock of the table
       * is held, as for the socket options.
       */

      if (ICMP_IS_IGMP_SOCKET(psock))
        {
          netfwd_mcast_lock();
          netfwd_mcast_done(AF_INET, conn);
          netfwd_mcast_unlock();
        }
#endif

      /* Then free the connection structure */

      conn->crefs = 0;           /* No more references on the connection */
      icmp_free(psock->s_conn);  /* Free network resources */
    }
  else
    {
      /* No.. Just decrement the reference count */

      conn->crefs--;
    }

  return OK;
}

#ifdef CONFIG_NET_SOCKOPTS
/****************************************************************************
 * Name: icmp_getsockopt_internal
 *
 * Description:
 *   icmp_getsockopt_internal() sets the ICMP-protocol socket option
 *   specified by the 'option' argument to the value pointed to by the
 *   'value' argument for the socket specified by the 'psock' argument.
 *
 *   See <netinet/in.h> for the a complete list of values of ICMP protocol
 *   socket options.
 *
 * Input Parameters:
 *   psock     Socket structure of socket to operate on
 *   option    identifies the option to set
 *   value     Points to the argument value
 *   value_len The length of the argument value
 *
 * Returned Value:
 *   Returns zero (OK) on success.  On failure, it returns a negated errno
 *   value to indicate the nature of the error.
 *
 ****************************************************************************/

static int icmp_getsockopt_internal(FAR struct socket *psock, int option,
                                    FAR void *value,
                                    FAR socklen_t *value_len)
{
  int ret;

  ninfo("option: %d\n", option);

  if (psock->s_type != SOCK_RAW)
    {
      return -ENOPROTOOPT;
    }

  switch (option)
    {
      case ICMP_FILTER:
        {
          FAR struct icmp_conn_s *conn = psock->s_conn;

#ifdef CONFIG_NET_IGMP_SOCKET
          /* As on Linux, the filter is only for IPPROTO_ICMP sockets */

          if (conn->proto != IPPROTO_ICMP)
            {
              ret = -EOPNOTSUPP;
              break;
            }
#endif

          if (*value_len > sizeof(uint32_t))
            {
              *value_len = sizeof(uint32_t);
            }

          conn_lock(&conn->sconn);
          memcpy(value, &conn->filter, *value_len);
          conn_unlock(&conn->sconn);
          ret = OK;
        }
        break;

      default:
        nerr("ERROR: Unrecognized ICMP option: %d\n", option);
        ret = -ENOPROTOOPT;
        break;
    }

  return ret;
}

/****************************************************************************
 * Name: icmp_getsockopt
 *
 * Description:
 *   icmp_getsockopt() retrieve the value for the option specified by the
 *   'option' argument at the protocol level specified by the 'level'
 *   argument. If the size of the option value is greater than 'value_len',
 *   the value stored in the object pointed to by the 'value' argument will
 *   be silently truncated. Otherwise, the length pointed to by the
 *   'value_len' argument will be modified to indicate the actual length
 *   of the 'value'.
 *
 *   The 'level' argument specifies the protocol level of the option. To
 *   retrieve options at the socket level, specify the level argument as
 *   SOL_SOCKET.
 *
 *   See <sys/socket.h> a complete list of values for the 'option' argument.
 *
 * Input Parameters:
 *   psock     Socket structure of the socket to query
 *   level     Protocol level to set the option
 *   option    identifies the option to get
 *   value     Points to the argument value
 *   value_len The length of the argument value
 *
 ****************************************************************************/

static int icmp_getsockopt(FAR struct socket *psock, int level, int option,
                           FAR void *value, FAR socklen_t *value_len)
{
  switch (level)
    {
      case SOL_SOCKET:

        /* Socket-level options are handled by psock_getsockopt()/inet layer.
         * Return -ENOPROTOOPT so upper layer will fallback to socket-level
         * handler without emitting misleading ICMP error logs.
         */

        return -ENOPROTOOPT;

      case SOL_IP:
        return ipv4_getsockopt(psock, option, value, value_len);

      case SOL_RAW:
        return icmp_getsockopt_internal(psock, option, value, value_len);

      default:
        nerr("ERROR: Unrecognized ICMP option: %d\n", option);
        return -ENOPROTOOPT;
    }
}

/****************************************************************************
 * Name: icmp_setsockopt_internal
 *
 * Description:
 *   icmp_setsockopt_internal() sets the ICMP-protocol socket option
 *   specified by the 'option' argument to the value pointed to by the
 *   'value' argument for the socket specified by the 'psock' argument.
 *
 *   See <netinet/in.h> for the a complete list of values of ICMP protocol
 *   socket options.
 *
 * Input Parameters:
 *   psock     Socket structure of socket to operate on
 *   option    identifies the option to set
 *   value     Points to the argument value
 *   value_len The length of the argument value
 *
 * Returned Value:
 *   Returns zero (OK) on success.  On failure, it returns a negated errno
 *   value to indicate the nature of the error.  See psock_setcockopt() for
 *   the list of possible error values.
 *
 ****************************************************************************/

static int icmp_setsockopt_internal(FAR struct socket *psock, int option,
                                    FAR const void *value,
                                    socklen_t value_len)
{
  int ret;

  ninfo("option: %d\n", option);

  if (psock->s_type != SOCK_RAW)
    {
      return -ENOPROTOOPT;
    }

  switch (option)
    {
      case ICMP_FILTER:
        {
          FAR struct icmp_conn_s *conn = psock->s_conn;

#ifdef CONFIG_NET_IGMP_SOCKET
          /* As on Linux, the filter is only for IPPROTO_ICMP sockets */

          if (conn->proto != IPPROTO_ICMP)
            {
              ret = -EOPNOTSUPP;
              break;
            }
#endif

          if (value_len > sizeof(uint32_t))
            {
              value_len = sizeof(uint32_t);
            }

          conn_lock(&conn->sconn);
          memcpy(&conn->filter, value, value_len);
          conn_unlock(&conn->sconn);
          ret = OK;
        }
        break;

      default:
        nerr("ERROR: Unrecognized ICMP6 option: %d\n", option);
        ret = -ENOPROTOOPT;
        break;
    }

  return ret;
}

#ifdef CONFIG_NET_IGMP_SOCKET
/****************************************************************************
 * Name: icmp_igmp_multicast_if
 *
 * Description:
 *   IP_MULTICAST_IF of a raw IPPROTO_IGMP socket: the device for sending to
 *   a multicast address.  As on Linux, the value is a struct ip_mreqn (the
 *   index, or else the local address), a struct ip_mreq or a struct in_addr
 *   (the local address).  Index 0 with INADDR_ANY clears the setting.
 *
 ****************************************************************************/

static int icmp_igmp_multicast_if(FAR struct socket *psock,
                                  FAR const void *value,
                                  socklen_t value_len)
{
  FAR struct icmp_conn_s *conn = psock->s_conn;
  FAR struct net_driver_s *dev = NULL;
  struct ip_mreqn mreq;

  memset(&mreq, 0, sizeof(mreq));
  if (value == NULL || value_len < sizeof(struct in_addr))
    {
      return -EINVAL;
    }
  else if (value_len >= sizeof(struct ip_mreqn))
    {
      memcpy(&mreq, value, sizeof(mreq));
    }
  else if (value_len >= sizeof(struct ip_mreq))
    {
      mreq.imr_address =
        ((FAR const struct ip_mreq *)value)->imr_interface;
    }
  else
    {
      memcpy(&mreq.imr_address, value, sizeof(struct in_addr));
    }

  if (mreq.imr_ifindex != 0)
    {
      dev = netdev_findbyindex(mreq.imr_ifindex);
    }
  else if (mreq.imr_address.s_addr != INADDR_ANY)
    {
      dev = netdev_findby_lipv4addr(mreq.imr_address.s_addr);
    }

  if (dev == NULL && (mreq.imr_ifindex != 0 ||
                      mreq.imr_address.s_addr != INADDR_ANY))
    {
      return -EADDRNOTAVAIL;
    }

#ifdef CONFIG_NET_BINDTODEVICE
  if (dev != NULL && conn->sconn.s_boundto != 0 &&
      dev->d_ifindex != conn->sconn.s_boundto)
    {
      return -EINVAL;
    }
#endif

  conn_lock(&conn->sconn);
  conn->mcast_ifindex = dev != NULL ? dev->d_ifindex : 0;
  conn_unlock(&conn->sconn);
  return OK;
}

/****************************************************************************
 * Name: icmp_igmp_ttl
 *
 * Description:
 *   IP_TTL and IP_MULTICAST_TTL of a raw IPPROTO_IGMP socket, as on Linux:
 *   IP_TTL is 1 to 255 for a unicast destination, and -1 restores the
 *   default.  IP_MULTICAST_TTL is 0 to 255 for a multicast destination,
 *   and -1 restores the default 1.  With 0 the message does not leave the
 *   host.
 *
 ****************************************************************************/

static int icmp_igmp_ttl(FAR struct socket *psock, int option,
                         FAR const void *value, socklen_t value_len)
{
  FAR struct icmp_conn_s *conn = psock->s_conn;
  int ttl;

  if (value == NULL || value_len == 0)
    {
      return -EINVAL;
    }

  ttl = value_len >= sizeof(int) ? *(FAR const int *)value :
                                   *(FAR const uint8_t *)value;
  if (ttl == -1)
    {
      ttl = option == IP_TTL ? 0 : IGMP_TTL;
    }
  else if (ttl < (option == IP_TTL ? 1 : 0) || ttl > 255)
    {
      return -EINVAL;
    }

  conn_lock(&conn->sconn);
  if (option == IP_TTL)
    {
      conn->ttl = ttl;
    }
  else
    {
      conn->mcast_ttl = ttl;
    }

  conn_unlock(&conn->sconn);
  return OK;
}
#endif

/****************************************************************************
 * Name: icmp_setsockopt
 *
 * Description:
 *   icmp_setsockopt() sets the option specified by the 'option' argument,
 *   at the protocol level specified by the 'level' argument, to the value
 *   pointed to by the 'value' argument for the connection.
 *
 *   The 'level' argument specifies the protocol level of the option. To set
 *   options at the socket level, specify the level argument as SOL_SOCKET.
 *
 *   See <sys/socket.h> a complete list of values for the 'option' argument.
 *
 * Input Parameters:
 *   psock     Socket structure of the socket to query
 *   level     Protocol level to set the option
 *   option    identifies the option to set
 *   value     Points to the argument value
 *   value_len The length of the argument value
 *
 ****************************************************************************/

static int icmp_setsockopt(FAR struct socket *psock, int level, int option,
                           FAR const void *value, socklen_t value_len)
{
  switch (level)
    {
      case SOL_SOCKET:

        /* Socket-level options are handled by psock_setsockopt()/inet layer.
         * Return -ENOPROTOOPT so upper layer will fallback to socket-level
         * handler without emitting misleading ICMP error logs.
         */

        return -ENOPROTOOPT;

      case SOL_IP:
#ifdef CONFIG_NET_IGMP_SOCKET
        if (ICMP_IS_IGMP_SOCKET(psock))
          {
            if (option == IP_MULTICAST_IF)
              {
                return icmp_igmp_multicast_if(psock, value, value_len);
              }
            else if (option == IP_TTL || option == IP_MULTICAST_TTL)
              {
                return icmp_igmp_ttl(psock, option, value, value_len);
              }
          }
#endif

        return ipv4_setsockopt(psock, option, value, value_len);

      case SOL_RAW:
        return icmp_setsockopt_internal(psock, option, value, value_len);

      default:
        nerr("ERROR: Unrecognized ICMP option: %d\n", option);
        return -ENOPROTOOPT;
    }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#endif /* CONFIG_NET_ICMP_SOCKET */
