/****************************************************************************
 * net/inet/ipv4_getsockname.c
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

#ifdef CONFIG_NET_IPv4

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipv4_udp_srcaddr
 *
 * Description:
 *   Return the source address of the packets that a connected UDP socket
 *   without a local address sends to its peer.  Return INADDR_ANY if the
 *   network cannot send to the peer: no device has a route to the peer, or
 *   an Ethernet device has no router for a peer off the local network.
 *
 * Input Parameters:
 *   conn - The connected UDP connection.  The caller holds its lock.
 *
 * Returned Value:
 *   The source address, or INADDR_ANY.
 *
 ****************************************************************************/

#ifdef NET_UDP_HAVE_STACK
static in_addr_t ipv4_udp_srcaddr(FAR struct udp_conn_s *conn)
{
  FAR struct net_driver_s *dev;
#ifdef CONFIG_NET_ARP
  in_addr_t ripaddr = conn->u.ipv4.raddr;
  in_addr_t router;
#endif

  dev = udp_find_raddr_device(conn, NULL);
  if (dev == NULL)
    {
      return INADDR_ANY;
    }

#ifdef CONFIG_NET_ARP
  /* arp_out() drops a packet to a peer off the local network if no
   * router can forward it.
   */

  if ((dev->d_lltype == NET_LL_ETHERNET ||
       dev->d_lltype == NET_LL_IEEE80211) &&
      !net_ipv4addr_cmp(ripaddr, INADDR_BROADCAST) &&
      !IN_MULTICAST(NTOHL(ripaddr)) &&
      !net_ipv4addr_maskcmp(ripaddr, dev->d_ipaddr, dev->d_netmask))
    {
#ifdef CONFIG_NET_ROUTE
      netdev_ipv4_router(dev, ripaddr, &router);
#else
      router = dev->d_draddr;
#endif
      if (net_ipv4addr_cmp(router, INADDR_ANY))
        {
          return INADDR_ANY;
        }
    }
#endif

  return dev->d_ipaddr;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipv4_getsockname
 *
 * Description:
 *   The ipv4_getsockname() function retrieves the locally-bound name of the
 *   specified PF_NET socket.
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

int ipv4_getsockname(FAR struct socket *psock, FAR struct sockaddr *addr,
                     FAR socklen_t *addrlen)
{
#if defined(NET_TCP_HAVE_STACK) || defined(NET_UDP_HAVE_STACK)
  struct sockaddr_in outaddr;
  FAR struct net_driver_s *dev;
  in_addr_t lipaddr;
  in_addr_t ripaddr;

  memset(&outaddr, 0, sizeof(outaddr));

  /* Set the port number */

  switch (psock->s_type)
    {
#ifdef NET_TCP_HAVE_STACK
      case SOCK_STREAM:
        {
          FAR struct tcp_conn_s *tcp_conn = psock->s_conn;

          outaddr.sin_port = tcp_conn->lport; /* Already in network byte order */
          lipaddr          = tcp_conn->u.ipv4.laddr;
          ripaddr          = tcp_conn->u.ipv4.raddr;
        }
        break;
#endif

#ifdef NET_UDP_HAVE_STACK
      case SOCK_DGRAM:
        {
          FAR struct udp_conn_s *udp_conn = psock->s_conn;

          outaddr.sin_port = udp_conn->lport; /* Already in network byte order */
          lipaddr          = udp_conn->u.ipv4.laddr;
          ripaddr          = udp_conn->u.ipv4.raddr;
        }
        break;
#endif

      default:
        return -EOPNOTSUPP;
    }

  if (lipaddr == 0)
    {
      outaddr.sin_family      = psock->s_domain;
      outaddr.sin_addr.s_addr = 0;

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
              outaddr.sin_addr.s_addr = ipv4_udp_srcaddr(udp_conn);
            }

          conn_unlock(&udp_conn->sconn);
        }
#endif

      memcpy(addr, &outaddr, MIN(*addrlen, sizeof(outaddr)));
      *addrlen = sizeof(outaddr);

      return OK;
    }

  conn_lock(psock->s_conn);

  /* Find the device matching the IPv4 address in the connection structure.
   * NOTE: listening sockets have no ripaddr.  Work around is to use the
   * lipaddr when ripaddr is not available.
   */

  if (ripaddr == 0)
    {
      ripaddr = lipaddr;
    }

  dev = netdev_findby_ripv4addr(lipaddr, ripaddr);

  if (dev == NULL)
    {
      conn_unlock(psock->s_conn);
      return -EINVAL;
    }

  /* Set the address family and the IP address */

  outaddr.sin_family      = psock->s_domain;
  outaddr.sin_addr.s_addr = netdev_ipv4_srcaddr(dev, ripaddr);

  /* Copy as much of the address as the buffer holds.  *addrlen gives the
   * length of the whole address, so the caller sees a truncation.
   */

  memcpy(addr, &outaddr, MIN(*addrlen, sizeof(outaddr)));
  *addrlen = sizeof(outaddr);

  conn_unlock(psock->s_conn);

  /* Return success */

  return OK;
#else
  return -EOPNOTSUPP;
#endif
}

#endif /* CONFIG_NET_IPv4 */
