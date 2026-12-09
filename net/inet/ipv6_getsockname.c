/****************************************************************************
 * net/inet/ipv6_getsockname.c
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
#include <sys/param.h>

#include <string.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>

#include "netdev/netdev.h"
#include "route/route.h"
#include "udp/udp.h"
#include "tcp/tcp.h"
#include "utils/utils.h"
#include "inet/inet.h"

#ifdef CONFIG_NET_IPv6

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipv6_udp_srcaddr
 *
 * Description:
 *   Return the source address of the packets that a connected UDP socket
 *   without a local address sends to its peer.  Return the unspecified
 *   address if the network cannot send to the peer: no device has a route
 *   to the peer, the device has no IPv6 address, or an Ethernet device has
 *   no router for a peer off the local network.
 *
 * Input Parameters:
 *   conn - The connected UDP connection.  The caller holds its lock.
 *
 * Returned Value:
 *   The source address, or the unspecified address.
 *
 ****************************************************************************/

#ifdef NET_UDP_HAVE_STACK
static FAR const uint16_t *ipv6_udp_srcaddr(FAR struct udp_conn_s *conn)
{
  FAR struct net_driver_s *dev;
#ifdef CONFIG_NET_ETHERNET
  net_ipv6addr_t router;
#endif

  dev = udp_find_raddr_device(conn, NULL);
  if (dev == NULL)
    {
      return g_ipv6_unspecaddr;
    }

#ifdef CONFIG_NET_ETHERNET
  /* neighbor_ethernet_out() drops a packet to a peer off the local network
   * if no router can forward it.
   */

  if ((dev->d_lltype == NET_LL_ETHERNET ||
       dev->d_lltype == NET_LL_IEEE80211) &&
      !net_is_addr_mcast(conn->u.ipv6.raddr) &&
      !NETDEV_V6ADDR_ONLINK(dev, conn->u.ipv6.raddr))
    {
#ifdef CONFIG_NET_ROUTE
      netdev_ipv6_router(dev, conn->u.ipv6.raddr, router);
#else
      net_ipv6addr_copy(router, dev->d_ipv6draddr);
#endif
      if (net_is_addr_unspecified(router))
        {
          return g_ipv6_unspecaddr;
        }
    }
#endif

  return netdev_ipv6_srcaddr(dev, conn->u.ipv6.raddr);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipv6_getsockname
 *
 * Description:
 *   The ipv6_getsockname() function retrieves the locally-bound name of the
 *   specified PF_NET6 socket.
 *
 * Input Parameters:
 *   psock    Point to the socket structure instance [in]
 *   addr     sockaddr structure to receive data [out]
 *   addrlen  Length of sockaddr structure [in/out]
 *
 * Returned Value:
 *   On success, 0 is returned, the 'addr' argument points to the address
 *   of the socket, and the 'addrlen' argument points to the length of the
 *   address.  Otherwise, a negated errno value is returned.  See
 *   getsockname() for the list of returned error values.
 *
 ****************************************************************************/

int ipv6_getsockname(FAR struct socket *psock, FAR struct sockaddr *addr,
                     FAR socklen_t *addrlen)
{
  struct sockaddr_in6 outaddr;
  FAR struct net_driver_s *dev;
  net_ipv6addr_t *lipaddr;
  net_ipv6addr_t *ripaddr;

  memset(&outaddr, 0, sizeof(outaddr));

  /* Set the port number */

  switch (psock->s_type)
    {
#ifdef NET_TCP_HAVE_STACK
      case SOCK_STREAM:
        {
          FAR struct tcp_conn_s *tcp_conn = psock->s_conn;

          outaddr.sin6_port = tcp_conn->lport; /* Already in network byte order */
          lipaddr           = &tcp_conn->u.ipv6.laddr;
          ripaddr           = &tcp_conn->u.ipv6.raddr;
        }
        break;
#endif

#ifdef NET_UDP_HAVE_STACK
      case SOCK_DGRAM:
        {
          FAR struct udp_conn_s *udp_conn = psock->s_conn;

          outaddr.sin6_port = udp_conn->lport; /* Already in network byte order */
          lipaddr           = &udp_conn->u.ipv6.laddr;
          ripaddr           = &udp_conn->u.ipv6.raddr;
        }
        break;
#endif

      default:
        return -EOPNOTSUPP;
    }

  /* Check if bound to the IPv6 unspecified address */

  if (net_ipv6addr_cmp(lipaddr, g_ipv6_unspecaddr))
    {
      outaddr.sin6_family = AF_INET6;
      memcpy(outaddr.sin6_addr.in6_u.u6_addr8, g_ipv6_unspecaddr, 16);

#ifdef NET_UDP_HAVE_STACK
      /* A connected UDP socket without a local address gives the source
       * address of its packets to the peer.  A program can find the local
       * address for a peer in this way, and no packet is sent.
       */

      if (psock->s_type == SOCK_DGRAM)
        {
          FAR struct udp_conn_s *udp_conn = psock->s_conn;

          conn_lock(&udp_conn->sconn);
          if (_UDP_ISCONNECTMODE(udp_conn->flags))
            {
              net_ipv6addr_copy(outaddr.sin6_addr.in6_u.u6_addr16,
                                ipv6_udp_srcaddr(udp_conn));
            }

          conn_unlock(&udp_conn->sconn);
        }
#endif

      memcpy(addr, &outaddr, MIN(*addrlen, sizeof(outaddr)));
      *addrlen = sizeof(outaddr);

      return OK;
    }

  conn_lock(psock->s_conn);

  /* Find the device matching the IPv6 address in the connection structure.
   * NOTE:  listening sockets have no ripaddr.  Work around is to use the
   * lipaddr when ripaddr is not available.
   */

  if (net_ipv6addr_cmp(ripaddr, g_ipv6_unspecaddr))
    {
      ripaddr = lipaddr;
    }

  dev = netdev_findby_ripv6addr(*lipaddr, *ripaddr);
  if (!dev)
    {
      conn_unlock(psock->s_conn);
      return -EINVAL;
    }

  /* Set the address family and the IP address */

  outaddr.sin6_family = AF_INET6;
  net_ipv6addr_copy(outaddr.sin6_addr.in6_u.u6_addr8,
                    netdev_ipv6_srcaddr(dev, *lipaddr));

  /* Copy as much of the address as the buffer holds.  *addrlen gives the
   * length of the whole address, so the caller sees a truncation.
   */

  memcpy(addr, &outaddr, MIN(*addrlen, sizeof(outaddr)));
  *addrlen = sizeof(outaddr);

  conn_unlock(psock->s_conn);

  /* Return success */

  return OK;
}

#endif /* CONFIG_NET_IPv6 */
