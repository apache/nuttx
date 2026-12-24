/****************************************************************************
 * net/inet/ipv6_setsockopt.c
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
#include <errno.h>
#include <nuttx/debug.h>

#include <netinet/in.h>
#include <netinet6/ip6_mroute.h>

#include <nuttx/net/net.h>

#include "netdev/netdev.h"
#include "netfilter/iptables.h"
#include "netforward/netforward.h"
#include "mld/mld.h"
#include "inet/inet.h"
#include "socket/socket.h"
#include "udp/udp.h"
#include "utils/utils.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_NET_MLD
/****************************************************************************
 * Name: ipv6_setsockopt_mcast
 *
 * Description:
 *   Join or leave an IPv6 multicast group and record it in the UDP
 *   connection.
 *
 ****************************************************************************/

static int ipv6_setsockopt_mcast(FAR struct socket *psock, bool join,
                                 FAR const struct ipv6_mreq *mrec)
{
  FAR struct udp_conn_s *conn;
  int ret;
  int i;

  if (psock->s_type != SOCK_DGRAM)
    {
      return -ENOPROTOOPT;
    }

  conn = psock->s_conn;

  if (join)
    {
      int slot = -ENOBUFS;

      conn_lock(&conn->sconn);

      for (i = 0; i < CONFIG_NET_MCAST_MAX_GROUPS; i++)
        {
          if (conn->mreq6[i].ipv6mr_interface ==
                  mrec->ipv6mr_interface &&
              net_ipv6addr_cmp(
                   conn->mreq6[i].ipv6mr_multiaddr.in6_u.u6_addr16,
                               mrec->ipv6mr_multiaddr.in6_u.u6_addr16))
            {
              /* Already a member, silently ignore */

              slot = -EADDRINUSE;
              break;
            }

          if (slot < 0 &&
              net_ipv6addr_cmp(
                   conn->mreq6[i].ipv6mr_multiaddr.in6_u.u6_addr16,
                               g_ipv6_unspecaddr))
            {
              slot = i;
            }
        }

      if (slot >= 0)
        {
          /* Reserve the slot before releasing conn_lock */

          memcpy(&conn->mreq6[slot], mrec,
                 sizeof(struct ipv6_mreq));
        }

      conn_unlock(&conn->sconn);
      if (slot < 0)
        {
          ret = slot;
        }
      else
        {
          ret = mld_joingroup(mrec);
          if (ret != OK)
            {
              conn_lock(&conn->sconn);
              memset(&conn->mreq6[slot], 0,
                     sizeof(struct ipv6_mreq));
              conn_unlock(&conn->sconn);
            }
        }
    }
  else
    {
      ret = mld_leavegroup(mrec);
      conn_lock(&conn->sconn);
      if (ret == OK)
        {
          for (i = 0; i < CONFIG_NET_MCAST_MAX_GROUPS; i++)
            {
              if (conn->mreq6[i].ipv6mr_interface ==
                      mrec->ipv6mr_interface &&
                  net_ipv6addr_cmp(
                   conn->mreq6[i].ipv6mr_multiaddr.in6_u.u6_addr16,
                                 mrec->ipv6mr_multiaddr.in6_u.u6_addr16))
                {
                  memset(&conn->mreq6[i], 0,
                         sizeof(struct ipv6_mreq));
                  break;
                }
            }
        }

      conn_unlock(&conn->sconn);
    }

  return ret;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipv6_setsockopt
 *
 * Description:
 *   ipv6_setsockopt() sets the IPv6-protocol socket option specified by the
 *   'option' argument to the value pointed to by the 'value' argument for
 *   the socket specified by the 'psock' argument.
 *
 *   See <netinet/in.h> for the a complete list of values of IPv6 protocol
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

int ipv6_setsockopt(FAR struct socket *psock, int option,
                    FAR const void *value, socklen_t value_len)
{
  int ret;

  ninfo("option: %d\n", option);

#ifdef CONFIG_NET_IPFORWARD_MULTICAST
  /* The multicast routing options.  They check the length themselves:
   * MRT6_DONE takes no argument.
   */

  if (option >= MRT6_BASE && option <= MRT6_MAX)
    {
      return netfwd_mroute6_setsockopt(psock, option, value, value_len);
    }
#endif

  if (value == NULL || value_len == 0)
    {
      return -EINVAL;
    }

  switch (option)
    {
#ifdef CONFIG_NET_MLD

      /* Handle MLD-related socket options */

      case IPV6_JOIN_GROUP:       /* Join a multicast group */
      case IPV6_LEAVE_GROUP:      /* Quit a multicast group */
        if (value_len < sizeof(struct ipv6_mreq))
          {
            ret = -EINVAL;
          }
        else
          {
            ret = ipv6_setsockopt_mcast(psock, option == IPV6_JOIN_GROUP,
                                        value);
          }
        break;

      case MCAST_JOIN_GROUP:      /* Join a multicast group (RFC 3678) */
      case MCAST_LEAVE_GROUP:     /* Leave a multicast group (RFC 3678) */
        {
          FAR const struct group_req *greq =
            (FAR const struct group_req *)value;
          struct ipv6_mreq mrec;

          if (value_len < sizeof(struct group_req))
            {
              ret = -EINVAL;
              break;
            }

          if (greq->gr_group.ss_family != AF_INET6)
            {
              ret = -EADDRNOTAVAIL;
              break;
            }

          mrec.ipv6mr_multiaddr = ((FAR const struct sockaddr_in6 *)
                                   &greq->gr_group)->sin6_addr;
          mrec.ipv6mr_interface = greq->gr_interface;

          ret = ipv6_setsockopt_mcast(psock, option == MCAST_JOIN_GROUP,
                                      &mrec);
        }
        break;

      case IPV6_MULTICAST_HOPS:   /* Multicast hop limit */
        {
          FAR struct socket_conn_s *conn = psock->s_conn;

          conn_lock(conn);
          conn->s_ttl = (value_len >= sizeof(int)) ?
                        *(FAR int *)value : (int)*(FAR unsigned char *)value;
          conn_unlock(conn);
          ret = OK;
        }
        break;

      case IPV6_MULTICAST_IF:     /* Interface to use for outgoing multicast
                                   * packets */
#ifdef NET_UDP_HAVE_STACK
        {
          FAR struct net_driver_s *dev;
          FAR struct udp_conn_s *conn;
          int ifindex;

          if (psock->s_type != SOCK_DGRAM)
            {
              ret = -ENOPROTOOPT;
              break;
            }

          conn = psock->s_conn;

          if (value_len < sizeof(int))
            {
              ret = -EINVAL;
              break;
            }

          ifindex = *(FAR int *)value;
          if (ifindex > 0)
            {
              dev = netdev_findbyindex(ifindex);
              if (dev == NULL)
                {
                  ret = -ENODEV;
                  break;
                }

#ifdef CONFIG_NET_BINDTODEVICE
              conn_lock(&conn->sconn);
              if (conn->sconn.s_boundto &&
                  ifindex != conn->sconn.s_boundto)
                {
                  conn_unlock(&conn->sconn);
                  ret = -EINVAL;
                  break;
                }

              conn_unlock(&conn->sconn);
#endif
            }

          conn_lock(&conn->sconn);
          conn->mcast_ifindex = ifindex;
          conn_unlock(&conn->sconn);

          ret = OK;
          break;
        }
#endif /* NET_UDP_HAVE_STACK */

      /* The following IPv6 socket options are defined, but not implemented */

      case MCAST_BLOCK_SOURCE:
      case MCAST_UNBLOCK_SOURCE:
      case MCAST_JOIN_SOURCE_GROUP:
      case MCAST_LEAVE_SOURCE_GROUP:
        nwarn("WARNING: Unimplemented IPv6 option: %d\n", option);
        ret = -ENOSYS;
        break;
#endif /* CONFIG_NET_MLD */

      case IPV6_V6ONLY:           /* Restrict AF_INET6 socket to IPv6
                                   * communications only */
        {
          FAR struct socket_conn_s *conn = psock->s_conn;
          FAR const int *enable = value;

          /* As Linux: an int, set before bind().  Only UDP takes IPv4
           * traffic; a TCP socket is always IPv6-only.
           */

          conn_lock(conn);
          if (value_len < sizeof(int) || _SS_ISBOUND(conn->s_flags))
            {
              ret = -EINVAL;
            }
          else if (*enable)
            {
              _SO_SETOPT(conn->s_options, option);
              ret = OK;
            }
          else if (psock->s_type != SOCK_STREAM)
            {
              _SO_CLROPT(conn->s_options, option);
              ret = OK;
            }
          else
            {
              ret = -ENOPROTOOPT;
            }

          conn_unlock(conn);
        }
        break;

      case IPV6_UNICAST_HOPS:     /* Unicast hop limit */
        {
          FAR struct socket_conn_s *conn = psock->s_conn;

          conn_lock(conn);
          conn->s_ttl = (value_len >= sizeof(int)) ?
                        *(FAR int *)value : (int)*(FAR unsigned char *)value;
          conn_unlock(conn);
          ret = OK;
        }
        break;

#ifdef CONFIG_NET_MLD
      case IPV6_MULTICAST_LOOP:   /* Multicast packets are delivered back to
                                   * the local application */
#endif
      case IPV6_RECVPKTINFO:
      case IPV6_RECVHOPLIMIT:
        {
          FAR struct socket_conn_s *conn = psock->s_conn;
          int enable = (value_len >= sizeof(int)) ?
                       *(FAR int *)value : (int)*(FAR unsigned char *)value;

          conn_lock(conn);
          if (enable)
            {
              _SO_SETOPT(conn->s_options, option);
            }
          else
            {
              _SO_CLROPT(conn->s_options, option);
            }

          conn_unlock(conn);
          ret = OK;
        }
        break;

      case IPV6_TCLASS:
        {
          FAR struct socket_conn_s *conn = psock->s_conn;
          int tclass = (value_len >= sizeof(int)) ?
                       *(FAR int *)value : (int)*(FAR unsigned char *)value;

          /* According to RFC3542 6.5, the interpretation of the integer
           * traffic class value is:
           *   x < -1:        return an error of EINVAL
           *   x == -1:       use kernel default
           *   0 <= x <= 255: use x
           *   x >= 256:      return an error of EINVAL
           */

          if (tclass < -1 || tclass > 0xff)
            {
              nerr("ERROR: invalid tclass:%d\n", tclass);
              ret = -EINVAL;
            }
          else
            {
              if (tclass == -1)
                {
                  /* Default value is 0 */

                  tclass = 0;
                }

              conn_lock(conn);
              conn->s_tclass = tclass;
              conn_unlock(conn);
              ret = OK;
            }
        }
        break;

#ifdef CONFIG_NET_IPTABLES
      case IP6T_SO_SET_REPLACE:
        ret = ip6t_setsockopt(psock, option, value, value_len);
        break;
#endif

      default:
        nerr("ERROR: Unrecognized IPv6 option: %d\n", option);
        ret = -ENOPROTOOPT;
        break;
    }

  return ret;
}
