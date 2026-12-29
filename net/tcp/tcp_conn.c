/****************************************************************************
 * net/tcp/tcp_conn.c
 *
 * SPDX-License-Identifier: BSD-3-Clause
 * SPDX-FileCopyrightText: 2007-2011, 2013-2015, 2018 Gregory Nutt.
 * SPDX-FileCopyrightText: 2001-2003, Adam Dunkels.
 * SPDX-FileContributor: Gregory Nutt <gnutt@nuttx.org>
 * SPDX-FileContributor: Adam Dunkels <adam@dunkels.com>
 *
 * Large parts of this file were leveraged from uIP logic:
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. The name of the author may not be used to endorse or promote
 *    products derived from this software without specific prior
 *    written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS
 * OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
 * GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#if defined(CONFIG_NET) && defined(CONFIG_NET_TCP)

#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <netinet/in.h>

#include <arch/irq.h>

#include <nuttx/clock.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mm/mempool.h>
#include <nuttx/net/netconfig.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/tcp.h>

#include "devif/devif.h"
#include "inet/inet.h"
#include "tcp/tcp.h"
#include "arp/arp.h"
#include "icmpv6/icmpv6.h"
#include "nat/nat.h"
#include "netdev/netdev.h"
#include "socket/socket.h"
#include "utils/utils.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_NET_TCP_MAX_CONNS
#  define CONFIG_NET_TCP_MAX_CONNS 0
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* The TCP connections rmutex */

rmutex_t g_tcp_connections_lock = NXRMUTEX_INITIALIZER;

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The array containing all TCP connections. */

MEMPOOL_DEFINE(g_tcp_connections, sizeof(struct tcp_conn_s),
               CONFIG_NET_TCP_PREALLOC_CONNS, CONFIG_NET_TCP_MAX_CONNS,
               CONFIG_NET_TCP_ALLOC_CONNS);

/* A list of all connected TCP connections */

static dq_queue_t g_active_tcp_connections;

/* The list id of the connection that entered the list last */

static uint32_t g_tcp_listid;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tcp_listener and tcp_listener_on
 *
 * Description:
 *   Given a local port number (in network byte order), find the TCP
 *   connection that listens on this port.
 *
 *   Primary uses: (1) to determine if a port number is available, (2) to
 *   To identify the socket that will accept new connections on a local port.
 *
 *   reuse: the new socket has SO_REUSEADDR.  A connection that has it too
 *   does not count, a listener always does (as Linux).
 *
 *   ifindex: the device that the new socket is bound to, or 0 (as
 *   tcp_listener()).  A socket that is bound to another device does not
 *   count.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_BINDTODEVICE
#  define tcp_listener(d,a,p,r) tcp_listener_on(d,a,p,r,0)
static FAR struct tcp_conn_s *
tcp_listener_on(uint8_t domain, FAR const union ip_addr_u *ipaddr,
                uint16_t portno, bool reuse, uint8_t ifindex)
#else
#  define tcp_listener_on(d,a,p,r,i) tcp_listener(d,a,p,r)
static FAR struct tcp_conn_s *tcp_listener(uint8_t domain,
                                           FAR const union ip_addr_u *ipaddr,
                                           uint16_t portno, bool reuse)
#endif
{
  FAR struct tcp_conn_s *conn = NULL;
#ifdef CONFIG_NET_BINDTODEVICE
  uint8_t boundto;
#endif

  /* Check if this port number is in use by any active UIP TCP connection */

  while ((conn = tcp_nextconn(conn)) != NULL)
    {
#ifdef CONFIG_NET_SOCKOPTS
      if (reuse && _SO_GETOPT(conn->sconn.s_options, SO_REUSEADDR))
        {
          continue;
        }
#endif

#ifdef CONFIG_NET_BINDTODEVICE
      boundto = conn->sconn.s_boundto;
      if (ifindex != 0 && boundto != 0 && boundto != ifindex)
        {
          continue;
        }
#endif

      /* Check if this connection is open and the local port assignment
       * matches the requested port number.
       */

      if (conn->tcpstateflags != TCP_CLOSED &&
#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
          tcp_conn_cmp(domain, ipaddr, portno, conn)
#else
          tcp_conn_cmp(ipaddr, portno, conn)
#endif
         )
        {
          return conn;
        }
    }

/* Check if this port number is in use by any listen TCP connection.
 * Since tcp_findlistener only uses laddr internally, and laddr offset is
 * 0 in the ip_binding_u union, ipaddr can be passed in through directly.
 */

#ifdef CONFIG_NET_BINDTODEVICE
  return tcp_findlistener((FAR union ip_binding_u *)ipaddr,
                          portno, domain, ifindex);
#elif defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  return tcp_findlistener((FAR union ip_binding_u *)ipaddr,
                          portno, domain);
#else
  return tcp_findlistener((FAR union ip_binding_u *)ipaddr, portno);
#endif
}

/****************************************************************************
 * Name: tcp_bindport
 *
 * Description:
 *   Verify or select the local port of bind().  If both sockets have
 *   SO_REUSEADDR, a connection on the port (for example in TIME_WAIT)
 *   does not conflict.  Two sockets that are bound to different devices
 *   do not conflict.  Otherwise as tcp_selectport().
 *
 ****************************************************************************/

static int tcp_bindport(FAR struct tcp_conn_s *conn, uint8_t domain,
                        FAR const union ip_addr_u *ipaddr, uint16_t portno)
{
#ifdef CONFIG_NET_SOCKOPTS
  bool reuse = _SO_GETOPT(conn->sconn.s_options, SO_REUSEADDR);
  uint8_t ifindex = 0;
  int ret = portno;

#  ifdef CONFIG_NET_BINDTODEVICE
  ifindex = conn->sconn.s_boundto;
#  endif

  if (portno != 0 && (reuse || ifindex != 0))
    {
      tcp_conn_list_lock();
      if (tcp_listener_on(domain, ipaddr, portno, reuse, ifindex)
#  ifdef CONFIG_NET_NAT
          || nat_port_inuse(domain, IP_PROTO_TCP, ipaddr, portno)
#  endif
         )
        {
          ret = -EADDRINUSE;
        }

      tcp_conn_list_unlock();
      return ret;
    }
#endif

  return tcp_selectport(domain, ipaddr, portno);
}

/****************************************************************************
 * Name: tcp_ipv4_active
 *
 * Description:
 *   Find a connection structure that is the appropriate
 *   connection to be used with the provided TCP/IP header
 *
 * Assumptions:
 *   This function is called from network logic with the network locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv4
static inline FAR struct tcp_conn_s *
  tcp_ipv4_active(FAR struct net_driver_s *dev, FAR struct tcp_hdr_s *tcp)
{
  FAR struct ipv4_hdr_s *ip = IPv4BUF;
  FAR struct tcp_conn_s *conn;
  in_addr_t srcipaddr;
  in_addr_t destipaddr;

  conn       = (FAR struct tcp_conn_s *)g_active_tcp_connections.head;
  srcipaddr  = net_ip4addr_conv32(ip->srcipaddr);
  destipaddr = net_ip4addr_conv32(ip->destipaddr);

  while (conn)
    {
      /* Find an open connection matching the TCP input. The following
       * checks are performed:
       *
       * - The local port number is checked against the destination port
       *   number in the received packet.
       * - The remote port number is checked if the connection is bound
       *   to a remote port.
       * - Insist that the destination IP matches the bound address. If
       *   a socket is bound to INADDRY_ANY, then it should receive all
       *   packets directed to the port.
       * - Finally, if the connection is bound to a remote IP address,
       *   the source IP address of the packet is checked.
       *
       * If all of the above are true then the newly received TCP packet
       * is destined for this TCP connection.
       */

      if (conn->tcpstateflags != TCP_CLOSED &&
          tcp->destport == conn->lport &&
          tcp->srcport  == conn->rport &&
          (net_ipv4addr_cmp(conn->u.ipv4.laddr, INADDR_ANY) ||
           net_ipv4addr_cmp(destipaddr, conn->u.ipv4.laddr)) &&
          net_ipv4addr_cmp(srcipaddr, conn->u.ipv4.raddr))
        {
          /* Matching connection found.. break out of the loop and return a
           * reference to it.
           */

          break;
        }

      /* Look at the next active connection */

      conn = (FAR struct tcp_conn_s *)conn->sconn.s_node.flink;
    }

  return conn;
}
#endif /* CONFIG_NET_IPv4 */

/****************************************************************************
 * Name: tcp_ipv6_active
 *
 * Description:
 *   Find a connection structure that is the appropriate
 *   connection to be used with the provided TCP/IP header
 *
 * Assumptions:
 *   This function is called from network logic with the network locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv6
static inline FAR struct tcp_conn_s *
  tcp_ipv6_active(FAR struct net_driver_s *dev, FAR struct tcp_hdr_s *tcp)
{
  FAR struct ipv6_hdr_s *ip = IPv6BUF;
  FAR struct tcp_conn_s *conn;
  net_ipv6addr_t *srcipaddr;
  net_ipv6addr_t *destipaddr;

  conn       = (FAR struct tcp_conn_s *)g_active_tcp_connections.head;
  srcipaddr  = (net_ipv6addr_t *)ip->srcipaddr;
  destipaddr = (net_ipv6addr_t *)ip->destipaddr;

  while (conn)
    {
      /* Find an open connection matching the TCP input. The following
       * checks are performed:
       *
       * - The local port number is checked against the destination port
       *   number in the received packet.
       * - The remote port number is checked if the connection is bound
       *   to a remote port.
       * - Insist that the destination IP matches the bound address. If
       *   a socket is bound to the IPv6 unspecified address, then it
       *   should receive all packets directed to the port.
       * - Finally, if the connection is bound to a remote IP address,
       *   the source IP address of the packet is checked.
       *
       * If all of the above are true then the newly received TCP packet
       * is destined for this TCP connection.
       */

      if (conn->tcpstateflags != TCP_CLOSED &&
          tcp->destport == conn->lport &&
          tcp->srcport  == conn->rport &&
          (net_ipv6addr_cmp(conn->u.ipv6.laddr, g_ipv6_unspecaddr) ||
           net_ipv6addr_cmp(*destipaddr, conn->u.ipv6.laddr)) &&
          net_ipv6addr_cmp(*srcipaddr, conn->u.ipv6.raddr))
        {
          /* Matching connection found.. break out of the loop and return a
           * reference to it.
           */

          break;
        }

      /* Look at the next active connection */

      conn = (FAR struct tcp_conn_s *)conn->sconn.s_node.flink;
    }

  return conn;
}
#endif /* CONFIG_NET_IPv6 */

/****************************************************************************
 * Name: tcp_ipv4_bind
 *
 * Description:
 *   This function implements the lower level parts of the standard TCP
 *   bind() operation.
 *
 * Returned Value:
 *   0 on success or -EADDRINUSE on failure
 *
 * Assumptions:
 *   This function is called from normal user level code.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv4
static inline int tcp_ipv4_bind(FAR struct tcp_conn_s *conn,
                                FAR const struct sockaddr_in *addr)
{
  int port;
  int ret;
  FAR struct net_driver_s *dev;

  /* Verify or select a local port and address */

  if (conn->lport != 0)
    {
      return -EINVAL;
    }

  if (!net_ipv4addr_cmp(addr->sin_addr.s_addr, INADDR_ANY) &&
    !net_ipv4addr_cmp(addr->sin_addr.s_addr, HTONL(INADDR_LOOPBACK)) &&
    !net_ipv4addr_cmp(addr->sin_addr.s_addr, INADDR_BROADCAST) &&
    !IN_MULTICAST(NTOHL(addr->sin_addr.s_addr)))
    {
      ret = -EADDRNOTAVAIL;

      netdev_list_lock();
      for (dev = g_netdevices; dev; dev = dev->flink)
        {
          if (NETDEV_IS_MY_V4ADDR(dev, addr->sin_addr.s_addr))
            {
              ret = 0;
              break;
            }
        }

      netdev_list_unlock();

      if (ret == -EADDRNOTAVAIL)
        {
          return ret;
        }
    }

  /* Verify or select a local port (network byte order) */

  port = tcp_bindport(conn, PF_INET,
                      (FAR const union ip_addr_u *)&addr->sin_addr.s_addr,
                      addr->sin_port);
  if (port < 0)
    {
      nerr("ERROR: tcp_bindport failed: %d\n", port);
      return port;
    }

  /* Save the local address in the connection structure (network order). */

  conn->lport = port;
  net_ipv4addr_copy(conn->u.ipv4.laddr, addr->sin_addr.s_addr);

  /* Find the device that can receive packets on the network associated with
   * this local address.
   */

  ret = tcp_local_ipv4_device(conn);
  if (ret < 0)
    {
      /* If no device is found, then the address is not reachable */

      nerr("ERROR: tcp_local_ipv4_device failed: %d\n", ret);

      /* Back out the local address setting */

      conn->lport = 0;
      net_ipv4addr_copy(conn->u.ipv4.laddr, INADDR_ANY);
    }

  return ret;
}
#endif /* CONFIG_NET_IPv4 */

/****************************************************************************
 * Name: tcp_ipv6_bind
 *
 * Description:
 *   This function implements the lower level parts of the standard TCP
 *   bind() operation.
 *
 * Returned Value:
 *   0 on success or -EADDRINUSE on failure
 *
 * Assumptions:
 *   This function is called from normal user level code.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv6
static inline int tcp_ipv6_bind(FAR struct tcp_conn_s *conn,
                                FAR const struct sockaddr_in6 *addr)
{
  int port;
  int ret;
  FAR struct net_driver_s *dev;

  /* Verify or select a local port and address */

  if (conn->lport != 0)
    {
      return -EINVAL;
    }

  if (!net_ipv6addr_cmp(addr->sin6_addr.in6_u.u6_addr16,
                        g_ipv6_unspecaddr) &&
      !net_ipv6addr_cmp(addr->sin6_addr.in6_u.u6_addr16,
                        g_ipv6_loopback) &&
      !net_ipv6addr_cmp(addr->sin6_addr.in6_u.u6_addr16,
                        g_ipv6_allnodes) &&
      !net_ipv6addr_cmp(addr->sin6_addr.in6_u.u6_addr16, g_ipv6_allnodes))
    {
      ret = -EADDRNOTAVAIL;

      netdev_list_lock();
      for (dev = g_netdevices; dev; dev = dev->flink)
        {
          if (NETDEV_IS_MY_V6ADDR(dev, addr->sin6_addr.in6_u.u6_addr16))
            {
              ret = 0;
              break;
            }
        }

      netdev_list_unlock();
      if (ret == -EADDRNOTAVAIL)
        {
          return ret;
        }
    }

  /* Verify or select a local port (network byte order) */

  /* The port number must be unique for this address binding */

  port = tcp_bindport(conn, PF_INET6,
                (FAR const union ip_addr_u *)addr->sin6_addr.in6_u.u6_addr16,
                addr->sin6_port);
  if (port < 0)
    {
      nerr("ERROR: tcp_bindport failed: %d\n", port);
      return port;
    }

  /* Save the local address in the connection structure (network order). */

  conn->lport = port;
  net_ipv6addr_copy(conn->u.ipv6.laddr, addr->sin6_addr.in6_u.u6_addr16);

  /* Find the device that can receive packets on the network
   * associated with this local address.
   */

  ret = tcp_local_ipv6_device(conn);
  if (ret < 0)
    {
      /* If no device is found, then the address is not reachable */

      nerr("ERROR: tcp_local_ipv6_device failed: %d\n", ret);

      /* Back out the local address setting */

      conn->lport = 0;
      net_ipv6addr_copy(conn->u.ipv6.laddr, g_ipv6_unspecaddr);
    }

  return ret;
}
#endif /* CONFIG_NET_IPv6 */

/****************************************************************************
 * Name: tcp_reclaimable
 *
 * Description:
 *   Return true if the connection can be freed to make room: no socket
 *   refers to it, and it is closed with its close work still queued, or
 *   it only waits for the end of its close with its close callback.  Any
 *   other connection without a socket is freed by tcp_close_work() or by
 *   tcp_close(), maybe at this moment.
 *
 ****************************************************************************/

static bool tcp_reclaimable(FAR struct tcp_conn_s *conn)
{
  if (conn->crefs != 0 || conn->dev == NULL)
    {
      return false;
    }

  if (conn->tcpstateflags == TCP_CLOSED)
    {
      return (conn->flags & TCP_CLOSE_ARRANGED) != 0;
    }

  return conn->clscb != NULL &&
         (conn->tcpstateflags == TCP_CLOSING    ||
          conn->tcpstateflags == TCP_FIN_WAIT_1 ||
          conn->tcpstateflags == TCP_FIN_WAIT_2 ||
          conn->tcpstateflags == TCP_TIME_WAIT  ||
          conn->tcpstateflags == TCP_LAST_ACK);
}

/****************************************************************************
 * Name: tcp_is_syn_backlog
 *
 * Description:
 *   Return true if the connection is in TCP_SYN_RCVD on the address and
 *   port of the listener.
 *
 ****************************************************************************/

static bool tcp_is_syn_backlog(FAR struct tcp_conn_s *listener,
                               FAR struct tcp_conn_s *conn)
{
  if (conn->tcpstateflags != TCP_SYN_RCVD)
    {
      return false;
    }

#ifdef CONFIG_NET_BINDTODEVICE
  /* A listener on another device can have the same address and port */

  if (conn->listener != listener)
    {
      return false;
    }
#endif

#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  return tcp_conn_cmp(listener->domain,
                      (FAR const union ip_addr_u *)&listener->u,
                      listener->lport, conn);
#else
  return tcp_conn_cmp((FAR const union ip_addr_u *)&listener->u,
                      listener->lport, conn);
#endif
}

/****************************************************************************
 * Name: tcp_syn_reserved
 *
 * Description:
 *   Return true if only CONFIG_NET_TCP_SYN_RESERVE free connections or
 *   fewer are left.  Free the connections that only wait for the end of
 *   their close first, as tcp_alloc_conn() does when the pool is empty.
 *
 * Input Parameters:
 *   dev - The device whose lock the caller holds.
 *
 * Returned Value:
 *   true if the free connections are kept from incoming SYNs.
 *
 ****************************************************************************/

#if CONFIG_NET_TCP_SYN_RESERVE > 0 && \
    (CONFIG_NET_TCP_ALLOC_CONNS == 0 || CONFIG_NET_TCP_MAX_CONNS > 0)
static bool tcp_syn_reserved(FAR struct net_driver_s *dev)
{
  struct mempoolinfo_s info;
  size_t navail;

  for (; ; )
    {
      /* Not mempool_navail(): it returns SIZE_MAX for a pool without
       * maxalloc, also for the preallocated pool that cannot grow.
       */

      mempool_info(&g_tcp_connections, &info);
#if CONFIG_NET_TCP_ALLOC_CONNS == 0
      navail = info.ordblks;
#else
      navail = info.maxalloc - info.aordblks;
#endif
      if (navail > CONFIG_NET_TCP_SYN_RESERVE)
        {
          return false;
        }

      if (!tcp_reclaim(dev))
        {
          return true;
        }
    }
}
#else
#  define tcp_syn_reserved(d) (false)
#endif

/****************************************************************************
 * Name: tcp_syn_room
 *
 * Description:
 *   Return true if the listener can take one more connection in
 *   TCP_SYN_RCVD.  Its connections in TCP_SYN_RCVD and the ones that wait
 *   for accept() together take at most the backlog of listen().  The last
 *   CONFIG_NET_TCP_SYN_RESERVE free connections are kept for the sockets
 *   of this device.  If there is no room, free the oldest connection in
 *   TCP_SYN_RCVD of the listener and take its place (RFC 4987, section
 *   3.4): one on this device first, else one on another device.
 *
 * Input Parameters:
 *   dev      - The device whose lock the caller holds.
 *   listener - The listening connection.
 *
 * Returned Value:
 *   true if a new connection in TCP_SYN_RCVD can be made.
 *
 ****************************************************************************/

static bool tcp_syn_room(FAR struct net_driver_s *dev,
                         FAR struct tcp_conn_s *listener)
{
  FAR struct net_driver_s *other;
  FAR struct tcp_conn_s *oldest = NULL;
  FAR struct tcp_conn_s *conn;
  size_t nsynrcvd = 0;
  size_t nfree = SIZE_MAX;
  bool room = !tcp_syn_reserved(dev);

  tcp_conn_list_lock();
#ifdef CONFIG_NET_TCPBACKLOG
  /* accept() and listen() change the backlog with the listener locked.
   * Lock it inside the list lock, as tcp_accept_connection() does.
   */

  conn_lock(&listener->sconn);
  nfree = 0;
  if (listener->backlog != NULL)
    {
      nfree = sq_count(&listener->backlog->bl_free);
    }

  conn_unlock(&listener->sconn);
#endif

  /* The list is in the order of creation: the first match is the oldest.
   * Take the oldest on this device if there is one.
   */

  for (conn = (FAR struct tcp_conn_s *)g_active_tcp_connections.head;
       conn != NULL;
       conn = (FAR struct tcp_conn_s *)conn->sconn.s_node.flink)
    {
      if (tcp_is_syn_backlog(listener, conn))
        {
          if (oldest == NULL || (oldest->dev != dev && conn->dev == dev))
            {
              oldest = conn;
            }

          nsynrcvd++;
        }
    }

  if (nsynrcvd >= nfree)
    {
      room = false;
    }

  if (!room && oldest != NULL && nsynrcvd <= nfree)
    {
      /* tcp_free() takes the device lock of the connection.  The caller
       * holds the lock of this device: only try the lock of another
       * device, as tcp_reclaim() does, and refuse the SYN if it is busy.
       */

      other = oldest->dev != dev ? oldest->dev : NULL;
      if (other == NULL || netdev_trylock(other) >= 0)
        {
          oldest->crefs = 0;
          tcp_free(oldest);
          room = true;

          if (other != NULL)
            {
              netdev_unlock(other);
            }
        }
    }

  tcp_conn_list_unlock();
  return room;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tcp_selectport
 *
 * Description:
 *   If the port number is zero; select an unused port for the connection.
 *   If the port number is non-zero, verify that no other connection has
 *   been created with this port number.
 *
 * Input Parameters:
 *   portno -- the selected port number in network order. Zero means no port
 *     selected.
 *
 * Returned Value:
 *   Selected or verified port number in network order on success, a negated
 *   errno on failure:
 *
 *   EADDRINUSE
 *     The given address is already in use.
 *   EADDRNOTAVAIL
 *     Cannot assign requested address (unlikely)
 *
 * Assumptions:
 *   Interrupts are disabled
 *
 ****************************************************************************/

int tcp_selectport(uint8_t domain,
                   FAR const union ip_addr_u *ipaddr,
                   uint16_t portno)
{
  static uint16_t g_last_tcp_port;

  /* Generate port base dynamically */

  if (portno == 0 && g_last_tcp_port == 0)
    {
      NET_PORT_RANDOM_INIT(g_last_tcp_port);
    }

  tcp_conn_list_lock();
  if (portno == 0)
    {
      uint16_t loop_start = g_last_tcp_port;

      /* No local port assigned. Loop until we find a valid listen port
       * number that is not being used by any other connection.
       */

      do
        {
          /* Guess that the next available port number will be the one after
           * the last port number assigned.
           */

          NET_PORT_NEXT_NH(portno, g_last_tcp_port);
          if (g_last_tcp_port == loop_start)
            {
              /* We have looped back, failed. */

              tcp_conn_list_unlock();
              return -EADDRINUSE;
            }
        }
      while (tcp_listener(domain, ipaddr, portno, false)
#ifdef CONFIG_NET_NAT
             || nat_port_inuse(domain, IP_PROTO_TCP, ipaddr, portno)
#endif
      );
    }
  else
    {
      /* A port number has been supplied.  Verify that no other TCP/IP
       * connection is using this local port.
       */

      if (tcp_listener(domain, ipaddr, portno, false)
#ifdef CONFIG_NET_NAT
          || nat_port_inuse(domain, IP_PROTO_TCP, ipaddr, portno)
#endif
      )
        {
          /* It is in use... return EADDRINUSE */

          tcp_conn_list_unlock();
          return -EADDRINUSE;
        }
    }

  /* Return the selected or verified port number (host byte order) */

  tcp_conn_list_unlock();
  return portno;
}

/****************************************************************************
 * Name: tcp_reclaim
 *
 * Description:
 *   Free the oldest connection that no socket refers to and that only
 *   waits for the end of its close (for example in TIME_WAIT).  This gives
 *   back the connection structure and the callbacks that it holds.
 *
 * Input Parameters:
 *   dev - The device whose lock the caller holds, or NULL if it holds no
 *         device lock and no connection lock.
 *
 * Returned Value:
 *   true if a connection was freed.
 *
 ****************************************************************************/

bool tcp_reclaim(FAR struct net_driver_s *dev)
{
  FAR struct devif_callback_s *cb;
  FAR struct devif_callback_s *next;
  FAR struct net_driver_s *conndev;
  FAR struct tcp_conn_s *conn = NULL;
  FAR struct tcp_conn_s *tmp;

  /* Search the active connection list for the oldest connection that is
   * about to be closed anyway.
   */

retry:
  conn = NULL;
  tcp_conn_list_lock();
  for (tmp = (FAR struct tcp_conn_s *)g_active_tcp_connections.head;
       tmp != NULL;
       tmp = (FAR struct tcp_conn_s *)tmp->sconn.s_node.flink)
    {
      if (tcp_reclaimable(tmp) &&
          (conn == NULL || tmp->timer < conn->timer))
        {
          conn = tmp;
        }
    }

  conndev = conn != NULL ? conn->dev : NULL;
  tcp_conn_list_unlock();

  if (conn == NULL)
    {
      return false;
    }

  /* The poll takes the device lock, then the list lock: do the same here.
   * With the lock of another device held, only try it: two such callers
   * could wait for each other.
   */

  if (dev == NULL || dev == conndev)
    {
      netdev_lock(conndev);
    }
  else if (netdev_trylock(conndev) < 0)
    {
      return false;
    }

  /* The connection may be gone meanwhile: look again */

  tcp_conn_list_lock();
  for (tmp = (FAR struct tcp_conn_s *)g_active_tcp_connections.head;
       tmp != NULL && tmp != conn;
       tmp = (FAR struct tcp_conn_s *)tmp->sconn.s_node.flink)
    {
    }

  tcp_conn_list_unlock();

  if (tmp == NULL || conn->dev != conndev || !tcp_reclaimable(conn))
    {
      /* Another caller freed it meanwhile: look for the next one */

      netdev_unlock(conndev);
      goto retry;
    }

  /* A closed connection: take its close work from the queue. */

  if ((conn->flags & TCP_CLOSE_ARRANGED) != 0)
    {
      if (work_cancel(LPWORK, &conn->clswork) < 0)
        {
          /* The work runs already and waits for the device lock held
           * here.  With the lock of the caller's device held it cannot
           * be waited for.
           */

          if (dev != NULL)
            {
              netdev_unlock(conndev);
              return false;
            }

          /* Keep the connection from the work with a reference, let the
           * work end, and free the connection here.
           */

          conn->crefs++;
          netdev_unlock(conndev);
          work_cancel_sync(LPWORK, &conn->clswork);
          netdev_lock(conndev);
          conn->crefs--;
        }

      conn->flags &= ~TCP_CLOSE_ARRANGED;
    }

  nwarn("WARNING: Closing unestablished connection: %p\n", conn);

  /* No other path frees the connection now: its close work is not queued,
   * and the events that start it need the device lock.  Take its
   * callbacks and mark it closed: then no event uses it, and its close
   * never starts tcp_close_work().  Release the locks taken here before
   * tcp_free(), as tcp_close_work() does.  A caller in the input path
   * (tcp_alloc_accept()) still holds the lock of its own device.
   */

  conn_lock(&conn->sconn);
  tcp_stop_monitor(conn, TCP_ABORT);
  for (cb = conn->sconn.s_list; cb != NULL; cb = next)
    {
      next = cb->nxtconn;
      tcp_callback_free(conn, cb);
    }

  conn->clscb = NULL;
  conn->shdcb = NULL;
#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
  conn->sndcb = NULL;
#endif
  conn->tcpstateflags = TCP_CLOSED;
  conn_unlock(&conn->sconn);
  netdev_unlock(conndev);

  /* No socket refers to it any more (crefs == 0) and close() does not
   * wait for the close callback, also not with SO_LINGER, so nobody needs
   * to be informed.
   */

  tcp_free(conn);
  return true;
}

/****************************************************************************
 * Name: tcp_alloc_conn
 *
 * Description:
 *   Find a free TCP/IP connection structure and allocate it for use.  dev
 *   is the device whose lock the caller holds, or NULL.
 *
 ****************************************************************************/

static FAR struct tcp_conn_s *tcp_alloc_conn(uint8_t domain,
                                             FAR struct net_driver_s *dev)
{
  FAR struct tcp_conn_s *conn;

  /* Because this routine is called from both event processing (with the
   * network locked) and and from user level.  Make sure that the network
   * locked in any cased while accessing g_free_tcp_connections[];
   */

  tcp_conn_list_lock();

  /* Return the entry from the head of the free list */

  conn = mempool_allocate(&g_tcp_connections, 0);
  tcp_conn_list_unlock();

  /* Is the free list empty?  As a fall-back, free the oldest connection
   * that is about to be closed anyway.
   */

  while (!conn && tcp_reclaim(dev))
    {
      /* Now there should be one free connection. If dynamic connections
       * allocation is disabled, it is guaranteed so. In case that
       * dynamic connections are used, it may be already in the free
       * list, or at least there should be enough space in the heap for
       * a new connection.
       */

      tcp_conn_list_lock();
      conn = mempool_allocate(&g_tcp_connections, 0);
      tcp_conn_list_unlock();
    }

  /* Mark the connection allocated */

  if (conn)
    {
      memset(conn, 0, sizeof(struct tcp_conn_s));
      conn->sconn.s_ttl   = IP_TTL_DEFAULT;
      conn->tcpstateflags = TCP_ALLOCATED;
#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
      conn->domain        = domain;
#endif
#ifdef CONFIG_NET_TCP_KEEPALIVE
      conn->keepidle      = 2 * DSEC_PER_HOUR;
      conn->keepintvl     = 2 * DSEC_PER_SEC;
      conn->keepcnt       = 3;
#endif
      /* Use conn_init to initialize the connection structure.  The default
       * socket buffer limits it sets are then replaced by the TCP ones,
       * which are defined also when CONFIG_NET_RECV_BUFSIZE and
       * CONFIG_NET_SEND_BUFSIZE are 0.
       */

      conn_init(&conn->sconn);

      conn->sconn.s_rcvbufs = TCP_RECV_BUFSIZE;
#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
      conn->sconn.s_sndbufs = TCP_SEND_BUFSIZE;
#endif

      /* Set the default value of mss to max, this field will changed when
       * receive SYN.
       */

#ifdef CONFIG_NET_IPv4
#ifdef CONFIG_NET_IPv6
      if (domain == PF_INET)
#endif
        {
          conn->mss = MIN_IPv4_TCP_INITIAL_MSS;
        }
#endif /* CONFIG_NET_IPv4 */

#ifdef CONFIG_NET_IPv6
#ifdef CONFIG_NET_IPv4
      else
#endif
        {
          conn->mss = MIN_IPv6_TCP_INITIAL_MSS;
        }
#endif /* CONFIG_NET_IPv6 */
    }

  return conn;
}

/****************************************************************************
 * Name: tcp_alloc
 *
 * Description:
 *   Find a free TCP/IP connection structure and allocate it
 *   for use.  This is normally something done by the implementation of the
 *   socket() API but is also called from the event processing logic when a
 *   TCP packet is received while "listening"
 *
 ****************************************************************************/

FAR struct tcp_conn_s *tcp_alloc(uint8_t domain)
{
  return tcp_alloc_conn(domain, NULL);
}

/****************************************************************************
 * Name: tcp_free_rx_buffers
 *
 * Description:
 *   Free rx buffer of a connection
 *
 ****************************************************************************/

void tcp_free_rx_buffers(FAR struct tcp_conn_s *conn)
{
  /* Release any read-ahead buffers attached to the connection */

  iob_free_chain(conn->readahead);
  conn->readahead = NULL;

#ifdef CONFIG_NET_TCP_OUT_OF_ORDER
  /* Release any out-of-order buffers */

  if (conn->nofosegs > 0)
    {
      int i;

      for (i = 0; i < conn->nofosegs; i++)
        {
          iob_free_chain(conn->ofosegs[i].data);
        }

      conn->nofosegs = 0;
    }
#endif /* CONFIG_NET_TCP_OUT_OF_ORDER */

#ifdef CONFIG_NET_TCP_SELECTIVE_ACK
  tcp_sack_reset(conn);
#endif
}

/****************************************************************************
 * Name: tcp_free
 *
 * Description:
 *   Free a connection structure that is no longer in use. This should be
 *   done by the implementation of close()
 *
 ****************************************************************************/

void tcp_free(FAR struct tcp_conn_s *conn)
{
  FAR struct devif_callback_s *cb;
  FAR struct devif_callback_s *next;
#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
  FAR struct tcp_wrbuffer_s *wrbuffer;
#endif
#ifdef CONFIG_NET_TCPBACKLOG
  FAR struct tcp_backlog_s *blg;
#endif

  DEBUGASSERT(conn->crefs == 0);

  /* Cancel close work */

  if ((conn->flags & TCP_CLOSE_ARRANGED) &&
      work_cancel(LPWORK, &conn->clswork) != OK)
    {
      /* Close work is already running, tcp_free will be called again. */

      return;
    }

  /* Make sure monitor is stopped. */

  conn_dev_lock(&conn->sconn, conn->dev);
  tcp_stop_monitor(conn, TCP_TXCLOSE);

  /* Free remaining callbacks, actually there should be only the send
   * callback for CONFIG_NET_TCP_WRITE_BUFFERS is left.
   */

  for (cb = conn->sconn.s_list; cb; cb = next)
    {
      next = cb->nxtconn;
      tcp_callback_free(conn, cb);
    }

  conn_dev_unlock(&conn->sconn, conn->dev);

  /* TCP_ALLOCATED means that that the connection is not in the active list
   * yet.
   */

  if (conn->tcpstateflags != TCP_ALLOCATED)
    {
      /* Remove the connection from the active list */

      tcp_conn_list_lock();
      dq_rem(&conn->sconn.s_node, &g_active_tcp_connections);
      tcp_conn_list_unlock();
    }

  /* Cancel tcp timer */

  tcp_stop_timer(conn);

  tcp_free_rx_buffers(conn);

#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
  /* Release any write buffers attached to the connection */

  while ((wrbuffer = (struct tcp_wrbuffer_s *)
                     sq_remfirst(&conn->write_q)) != NULL)
    {
      tcp_wrbuffer_release(wrbuffer);
    }

  while ((wrbuffer = (struct tcp_wrbuffer_s *)
                     sq_remfirst(&conn->unacked_q)) != NULL)
    {
      tcp_wrbuffer_release(wrbuffer);
    }

  /* Notify the send buffer available.  The send buffer semaphore itself
   * is destroyed by conn_uninit() below.
   */

  tcp_sendbuffer_notify(conn);
#endif

#ifdef CONFIG_NET_TCPBACKLOG
  /* Remove any backlog attached to this connection.  Take it away with the
   * list locked: tcp_input() looks at the blparent of a pending connection
   * under the same lock, and then locks this connection, so do it before
   * conn_uninit() destroys that lock.  Free the pending connections after
   * the list is unlocked: tcp_free() takes their device locks, and the
   * input path takes the list lock under a device lock.
   */

  tcp_conn_list_lock();
  blg = tcp_backlogdetach(conn);
  tcp_conn_list_unlock();

  tcp_backlogfree(blg);
#endif

  /* Use conn_uninit to release all connection resources */

  conn_uninit(&conn->sconn);

  nxrmutex_destroy(&conn->sconn.s_lock);

  /* Mark the connection available. */

  conn->tcpstateflags = TCP_CLOSED;

  /* Free the connection structure */

  mempool_release(&g_tcp_connections, conn);
}

/****************************************************************************
 * Name: tcp_conn_cmp
 *
 * Description:
 *   Compare a connection with domain, IP address and port number
 *
 ****************************************************************************/

#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
bool tcp_conn_cmp(uint8_t domain, FAR const union ip_addr_u *ipaddr,
                  uint16_t portno, FAR struct tcp_conn_s *conn)
#else
bool tcp_conn_cmp(FAR const union ip_addr_u *ipaddr, uint16_t portno,
                  FAR struct tcp_conn_s *conn)
#endif
{
  if (conn == NULL)
    {
      return false;
    }

#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  if (conn->lport == portno && conn->domain == domain)
#else
  if (conn->lport == portno)
#endif
    {
#ifdef CONFIG_NET_IPv6
#  ifdef CONFIG_NET_IPv4
      if (domain == PF_INET6)
#  endif
        {
          if (net_ipv6addr_cmp(ipaddr->ipv6, g_ipv6_unspecaddr) ||
              net_ipv6addr_cmp(conn->u.ipv6.laddr, ipaddr->ipv6) ||
              net_ipv6addr_cmp(conn->u.ipv6.laddr, g_ipv6_unspecaddr))
            {
              return true;
            }
        }
#endif

#ifdef CONFIG_NET_IPv4
#  ifdef CONFIG_NET_IPv6
      if (domain == PF_INET)
#  endif
        {
          if (net_ipv4addr_cmp(ipaddr->ipv4, INADDR_ANY) ||
              net_ipv4addr_cmp(conn->u.ipv4.laddr, ipaddr->ipv4) ||
              net_ipv4addr_cmp(conn->u.ipv4.laddr, INADDR_ANY))
            {
              return true;
            }
        }
#endif
    }

  return false;
}

/****************************************************************************
 * Name: tcp_active
 *
 * Description:
 *   Find a connection structure that is the appropriate
 *   connection to be used with the provided TCP/IP header
 *
 * Assumptions:
 *   This function is called from network logic with the network locked.
 *
 ****************************************************************************/

FAR struct tcp_conn_s *tcp_active(FAR struct net_driver_s *dev,
                                  FAR struct tcp_hdr_s *tcp)
{
  FAR struct tcp_conn_s *conn = NULL;

  tcp_conn_list_lock();
#ifdef CONFIG_NET_IPv6
#ifdef CONFIG_NET_IPv4
  if (IFF_IS_IPv6(dev->d_flags))
#endif
    {
      conn = tcp_ipv6_active(dev, tcp);
    }
#endif /* CONFIG_NET_IPv6 */

#ifdef CONFIG_NET_IPv4
#ifdef CONFIG_NET_IPv6
  else
#endif
    {
      conn = tcp_ipv4_active(dev, tcp);
    }
#endif /* CONFIG_NET_IPv4 */

  tcp_conn_list_unlock();
  return conn;
}

/****************************************************************************
 * Name: tcp_nextconn
 *
 * Description:
 *   Traverse the list of active TCP connections
 *
 * Assumptions:
 *   This function is called from network logic with the network locked.
 *
 ****************************************************************************/

FAR struct tcp_conn_s *tcp_nextconn(FAR struct tcp_conn_s *conn)
{
  if (!conn)
    {
      return (FAR struct tcp_conn_s *)g_active_tcp_connections.head;
    }
  else
    {
      return (FAR struct tcp_conn_s *)conn->sconn.s_node.flink;
    }
}

/****************************************************************************
 * Name: tcp_alloc_accept
 *
 * Description:
 *    Called when driver event processing matches the incoming packet
 *    with a connection in LISTEN. In that case, this function will create
 *    a new connection and initialize it to send a SYNACK in return.
 *
 * Assumptions:
 *   This function is called from network logic with the network locked.
 *
 ****************************************************************************/

FAR struct tcp_conn_s *tcp_alloc_accept(FAR struct net_driver_s *dev,
                                        FAR struct tcp_hdr_s *tcp,
                                        FAR struct tcp_conn_s *listener)
{
  FAR struct tcp_conn_s *conn;
  uint8_t domain;
  int ret;

  /* Get the appropriate IP domain */

#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  bool ipv6 = IFF_IS_IPv6(dev->d_flags);

  domain = ipv6 ? PF_INET6 : PF_INET;
#elif defined(CONFIG_NET_IPv4)
  domain = PF_INET;
#else /* defined(CONFIG_NET_IPv6) */
  domain = PF_INET6;
#endif

  /* Each connection in TCP_SYN_RCVD takes a connection structure: limit
   * them by the backlog, or a SYN flood takes them all.
   */

  if (!tcp_syn_room(dev, listener))
    {
      return NULL;
    }

  /* Allocate the connection structure */

  conn = tcp_alloc_conn(domain, dev);
  if (conn)
    {
      /* Set up the local address (laddr) and the remote address (raddr)
       * that describes the TCP connection.
       */

#ifdef CONFIG_NET_IPv6
#ifdef CONFIG_NET_IPv4
      if (ipv6)
#endif
        {
          FAR struct ipv6_hdr_s *ip = IPv6BUF;

          net_ipv6addr_copy(conn->u.ipv6.raddr, ip->srcipaddr);
          net_ipv6addr_copy(conn->u.ipv6.laddr, ip->destipaddr);

          /* We now have to filter all outgoing transfers so that they use
           * only the MSS of this device.
           */

          DEBUGASSERT(conn->dev == NULL || conn->dev == dev);
          conn->dev = dev;

          /* Find the device that can receive packets on the network
           * associated with this local address.
           */

          ret = tcp_remote_ipv6_device(conn);
        }
#endif /* CONFIG_NET_IPv6 */

#ifdef CONFIG_NET_IPv4
#ifdef CONFIG_NET_IPv6
      else
#endif
        {
          FAR struct ipv4_hdr_s *ip = IPv4BUF;

          net_ipv4addr_copy(conn->u.ipv4.raddr,
                            net_ip4addr_conv32(ip->srcipaddr));

          /* Set the local address as well */

          net_ipv4addr_copy(conn->u.ipv4.laddr,
                            net_ip4addr_conv32(ip->destipaddr));

          /* We now have to filter all outgoing transfers so that they use
           * only the MSS of this device.
           */

          DEBUGASSERT(conn->dev == NULL || conn->dev == dev);
          conn->dev = dev;

          /* Find the device that can receive packets on the network
           * associated with this local address.
           */

          ret = tcp_remote_ipv4_device(conn);
        }
#endif /* CONFIG_NET_IPv4 */

      /* Verify that a network device that can provide packets to this
       * local address was found.
       */

      if (ret < 0)
        {
          /* If no device is found, then the address is not reachable.
           * That should be impossible in this context and we should
           * probably really just assert here.
           */

          nerr("ERROR: Failed to find network device: %d\n", ret);
          tcp_free(conn);
          return NULL;
        }

      /* The new connection inherits all socket options of the listener. */

#ifdef CONFIG_NET_SOCKOPTS
      conn->sconn.s_options  = listener->sconn.s_options;
      conn->sconn.s_rcvtimeo = listener->sconn.s_rcvtimeo;
      conn->sconn.s_sndtimeo = listener->sconn.s_sndtimeo;
#  ifdef CONFIG_NET_SOLINGER
      conn->sconn.s_linger   = listener->sconn.s_linger;
#  endif
#  ifdef CONFIG_NET_BINDTODEVICE
      conn->sconn.s_boundto  = listener->sconn.s_boundto;
      conn->listener         = listener;
#  endif
#endif

      conn->sconn.s_tos      = listener->sconn.s_tos;
      conn->sconn.s_ttl      = listener->sconn.s_ttl;
      conn->sconn.s_rcvbufs  = listener->sconn.s_rcvbufs;
#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
      conn->sconn.s_sndbufs  = listener->sconn.s_sndbufs;
#endif
      conn->mss              = listener->mss;
#ifdef CONFIG_NET_TCPPROTO_OPTIONS
      conn->user_mss         = listener->user_mss;
#endif
#ifdef CONFIG_NET_TCP_KEEPALIVE
      conn->keepalive        = listener->keepalive;
      conn->keepidle         = listener->keepidle;
      conn->keepintvl        = listener->keepintvl;
      conn->keepcnt          = listener->keepcnt;
      conn->keeptimer        = conn->keepalive ? conn->keepidle : 0;
#endif

      /* Fill in the necessary fields for the new connection. */

      conn->rto              = TCP_RTO;
      conn->sa               = 0;
      conn->sv               = 4 * DSEC_PER_HSEC; /* Unchanged: 2 s */
      conn->nrtx             = 0;
      conn->lport            = tcp->destport;
      conn->rport            = tcp->srcport;
      conn->tcpstateflags    = TCP_SYN_RCVD;

      tcp_initsequence(conn);
      conn->rexmit_seq       = tcp_getsequence(conn->sndseq);

      conn->tx_unacked       = 1;
#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
      conn->isn              = 0;
      conn->sent             = 0;
      conn->sndseq_max       = tcp_getsequence(conn->sndseq) + 1;
#endif

#ifdef CONFIG_NET_TCP_CC_NEWRENO
      /* Initialize the variables of congestion control */

      tcp_cc_init(conn);
#endif

      /* rcvseq should be the seqno from the incoming packet + 1. */

      memcpy(conn->rcvseq, tcp->seqno, 4);
      conn->rcv_adv = tcp_getsequence(conn->rcvseq);

      /* Initialize the list of TCP read-ahead buffers */

      conn->readahead = NULL;

#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
      /* Initialize the write buffer lists */

      sq_init(&conn->write_q);
      sq_init(&conn->unacked_q);
#endif

      /* And, finally, put the connection structure into the active list.
       * Interrupts should already be disabled in this context.
       */

      tcp_add_active_conn(conn);

      tcp_update_retrantimer(conn, TCP_RTO);
    }

  return conn;
}

/****************************************************************************
 * Name: tcp_bind
 *
 * Description:
 *   This function implements the lower level parts of the standard TCP
 *   bind() operation.
 *
 * Returned Value:
 *   0 on success or -EADDRINUSE on failure
 *
 * Assumptions:
 *   This function is called from normal user level code.
 *
 ****************************************************************************/

int tcp_bind(FAR struct tcp_conn_s *conn, FAR const struct sockaddr *addr)
{
#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  if (conn->domain != addr->sa_family)
    {
      nerr("ERROR: Invalid address type: %d != %d\n", conn->domain,
           addr->sa_family);
      return -EINVAL;
    }
#endif

#ifdef CONFIG_NET_IPv4
#ifdef CONFIG_NET_IPv6
  if (conn->domain == PF_INET)
#endif
    {
      FAR const struct sockaddr_in *inaddr =
       (FAR const struct sockaddr_in *)addr;

      return tcp_ipv4_bind(conn, inaddr);
    }
#endif /* CONFIG_NET_IPv4 */

#ifdef CONFIG_NET_IPv6
#ifdef CONFIG_NET_IPv4
  else
#endif
    {
      FAR const struct sockaddr_in6 *inaddr =
       (FAR const struct sockaddr_in6 *)addr;

      return tcp_ipv6_bind(conn, inaddr);
    }
#endif /* CONFIG_NET_IPv6 */
}

/****************************************************************************
 * Name: tcp_connect
 *
 * Description:
 *   This function implements the lower level parts of the standard
 *   TCP connect() operation:  It connects to a remote host using TCP.
 *
 *   This function is used to start a new connection to the specified
 *   port on the specified host. It uses the connection structure that was
 *   allocated by a preceding socket() call.  It sets the connection to
 *   the SYN_SENT state and sets the retransmission timer to 0. This will
 *   cause a TCP SYN segment to be sent out the next time this connection
 *   is periodically processed, which usually is done within 0.5 seconds
 *   after the call to tcp_connect().
 *
 * Assumptions:
 *   This function is called from normal user level code.
 *
 ****************************************************************************/

int tcp_connect(FAR struct tcp_conn_s *conn, FAR const struct sockaddr *addr)
{
  int port;
  int ret;

  /* The connection is expected to be in the TCP_ALLOCATED state.. i.e.,
   * allocated via up_tcpalloc(), but not yet put into the active connections
   * list.
   */

  if (!conn || conn->tcpstateflags != TCP_ALLOCATED)
    {
      return -EISCONN;
    }

  /* If the TCP port has not already been bound to a local port, then select
   * one now. We assume that the IP address has been bound to a local device,
   * but the port may still be INPORT_ANY.
   */

  /* Check if the local port has been bind() */

  port = conn->lport;

  if (port == 0)
    {
#ifdef CONFIG_NET_IPv4
#ifdef CONFIG_NET_IPv6
      if (conn->domain == PF_INET)
#endif
        {
          /* Select a port that is unique for this IPv4 local address
           * (network order).
           */

          port = tcp_selectport(PF_INET,
                                (FAR const union ip_addr_u *)
                                &conn->u.ipv4.laddr, 0);
        }
#endif /* CONFIG_NET_IPv4 */

#ifdef CONFIG_NET_IPv6
#ifdef CONFIG_NET_IPv4
      else
#endif
        {
          /* Select a port that is unique for this IPv6 local address
           * (network order).
           */

          port = tcp_selectport(PF_INET6,
                                (FAR const union ip_addr_u *)
                                conn->u.ipv6.laddr, 0);
        }
#endif /* CONFIG_NET_IPv6 */

      /* Did we have a port assignment? */

      if (port < 0)
        {
          return port;
        }
    }

  /* Set up the local address (laddr) and the remote address (raddr) that
   * describes the TCP connection.
   */

#ifdef CONFIG_NET_IPv4
#ifdef CONFIG_NET_IPv6
  if (conn->domain == PF_INET)
#endif
    {
      FAR const struct sockaddr_in *inaddr =
        (FAR const struct sockaddr_in *)addr;

      conn->rport  = inaddr->sin_port;

      /* The sockaddr address is 32-bits in network order.
       * Note: 0.0.0.0 is mapped to 127.0.0.1 by convention.
       */

      if (inaddr->sin_addr.s_addr == INADDR_ANY)
        {
          net_ipv4addr_copy(conn->u.ipv4.raddr, HTONL(INADDR_LOOPBACK));
        }
      else
        {
          net_ipv4addr_copy(conn->u.ipv4.raddr, inaddr->sin_addr.s_addr);
        }

      /* Find the device that can receive packets on the network associated
       * with this remote address.
       */

      ret = tcp_remote_ipv4_device(conn);
    }
#endif /* CONFIG_NET_IPv4 */

#ifdef CONFIG_NET_IPv6
#ifdef CONFIG_NET_IPv4
  else
#endif
    {
      FAR const struct sockaddr_in6 *inaddr =
        (FAR const struct sockaddr_in6 *)addr;

      /* A TCP socket is IPv6-only: an IPv4-mapped address is not
       * reachable (as Linux with IPV6_V6ONLY).
       */

      if (ip6_is_ipv4addr(&inaddr->sin6_addr))
        {
          return -ENETUNREACH;
        }

      conn->rport   = inaddr->sin6_port;

      /* The sockaddr address is 128-bits in network order.
       * Note: ::0 is mapped to ::1 by convention.
       */

      if (net_ipv6addr_cmp(inaddr->sin6_addr.s6_addr16, g_ipv6_unspecaddr))
        {
          net_ipv6addr_copy(conn->u.ipv6.raddr, g_ipv6_loopback);
        }
      else
        {
          net_ipv6addr_copy(conn->u.ipv6.raddr, inaddr->sin6_addr.s6_addr16);
        }

      /* Find the device that can receive packets on the network associated
       * with this local address.
       */

      ret = tcp_remote_ipv6_device(conn);
    }
#endif /* CONFIG_NET_IPv6 */

  /* Verify that a network device that can provide packets to this local
   * address was found.
   */

  if (ret < 0)
    {
      /* If no device is found, then the address is not reachable.  That
       * should be impossible in this context and we should probably really
       * just assert here.
       */

      nerr("ERROR: Failed to find network device: %d\n", ret);
      return ret;
    }

#if defined(CONFIG_NET_ARP_SEND) || defined(CONFIG_NET_NEIGHBOR_SEND)
#ifdef CONFIG_NET_ARP_SEND
#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  if (conn->domain == PF_INET)
#endif
    {
      /* Make sure that the IP address mapping is in the ARP table */

      ret = arp_send_dev(TCP_RESOLVE_DEV(conn), conn->u.ipv4.raddr);
    }
#endif /* CONFIG_NET_ARP_SEND */

#ifdef CONFIG_NET_NEIGHBOR_SEND
#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  if (conn->domain == PF_INET6)
#endif
    {
      /* Make sure that the IP address mapping is in the Neighbor Table */

      ret = neighbor_send(TCP_RESOLVE_DEV(conn), conn->u.ipv6.raddr);
    }
#endif /* CONFIG_NET_NEIGHBOR_SEND */

  /* Did we successfully get the address mapping? */

  if (ret < 0)
    {
#ifdef CONFIG_NET_BINDTODEVICE
      /* SO_BINDTODEVICE can change before the next connect() */

      conn->dev = NULL;
#endif
      return ret;
    }
#endif /* CONFIG_NET_ARP_SEND || CONFIG_NET_NEIGHBOR_SEND */

  /* Initialize and return the connection structure, bind it to the port
   * number.  At this point, we do not know the size of the initial MSS We
   * know the total size of the packet buffer, but we don't yet know the
   * size of link layer header.
   */

  conn->tcpstateflags = TCP_SYN_SENT;

  conn->tx_unacked = 1;    /* TCP length of the SYN is one. */
  conn->nrtx       = 0;
  conn->timeout    = true; /* Send the SYN immediately. */
  conn->flags     |= TCP_SYNFIRST;
  conn->rto        = TCP_RTO;
  conn->sa         = 0;

  /* Initial value of the RTT variance.  Unchanged at 8 s; the literal is
   * scaled because sa/sv/rto are now expressed in deciseconds.
   */

  conn->sv         = 16 * DSEC_PER_HSEC;
  conn->lport      = (uint16_t)port;

  /* Set initial sndseq when we have both local/remote addr and port */

  tcp_initsequence(conn);

#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
  conn->isn        = 0;
  conn->sent       = 0;
  conn->sndseq_max = tcp_getsequence(conn->sndseq) + 1;
#endif

  /* Save initial sndseq to rexmit_seq, otherwise it will be zero */

  conn->rexmit_seq = tcp_getsequence(conn->sndseq);

#ifdef CONFIG_NET_TCP_CC_NEWRENO
  /* Initialize the variables of congestion control. */

  tcp_cc_init(conn);
#endif

  /* Initialize the list of TCP read-ahead buffers */

  conn->readahead = NULL;

#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
  /* Initialize the TCP write buffer lists */

  sq_init(&conn->write_q);
  sq_init(&conn->unacked_q);
#endif
  return OK;
}

/****************************************************************************
 * Name: tcp_add_active_conn
 *
 * Description:
 *   Add the connection to the list of active TCP connections, at its tail,
 *   with the next list id.  So the list ids grow from the head to the tail.
 *
 * Assumptions:
 *   This function is called from normal user level code.
 *
 ****************************************************************************/

void tcp_add_active_conn(FAR struct tcp_conn_s *conn)
{
  tcp_conn_list_lock();
  conn->listid = ++g_tcp_listid;
  dq_addlast(&conn->sconn.s_node, &g_active_tcp_connections);
  tcp_conn_list_unlock();
}

/****************************************************************************
 * Name: tcp_conn_lastid
 *
 * Description:
 *   Return the list id of the connection that entered the list of active
 *   TCP connections last.  A connection with a later list id
 *   (NET_LISTID_AFTER()) entered the list after this call.
 *
 * Assumptions:
 *   The TCP connection list is locked.
 *
 ****************************************************************************/

uint32_t tcp_conn_lastid(void)
{
  return g_tcp_listid;
}

/****************************************************************************
 * Name: tcp_removeconn
 *
 * Description:
 *   remove the connection from the list of active TCP connections
 *
 * Assumptions:
 *   The caller may hold the lock of the connection's device.
 *
 ****************************************************************************/

void tcp_removeconn(FAR struct tcp_conn_s *conn)
{
  tcp_conn_list_lock();
  dq_rem(&conn->sconn.s_node, &g_active_tcp_connections);
  tcp_conn_list_unlock();
}

/****************************************************************************
 * Name: tcp_syn_backlog_conn
 *
 * Description:
 *   Return the first connection in TCP_SYN_RCVD that the listener created,
 *   or NULL.  Only connections up to the list id lastid count.
 *
 * Assumptions:
 *   The TCP connection list is locked.
 *
 ****************************************************************************/

static FAR struct tcp_conn_s *
tcp_syn_backlog_conn(FAR struct tcp_conn_s *listener, uint32_t lastid)
{
  FAR struct tcp_conn_s *conn;

  for (conn = (FAR struct tcp_conn_s *)g_active_tcp_connections.head;
       conn != NULL;
       conn = (FAR struct tcp_conn_s *)conn->sconn.s_node.flink)
    {
      if (!NET_LISTID_AFTER(conn->listid, lastid) &&
          tcp_is_syn_backlog(listener, conn))
        {
          return conn;
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: tcp_remove_syn_backlog
 *
 * Description:
 *   This function is used to remove the currently SYN_RCVD connection
 *   created by the listener
 *
 *   Only the connections up to the list id lastid are freed: the ones that
 *   were there when the listener left the table.  A new listener on the
 *   same address and port can come meanwhile, and its connections in
 *   TCP_SYN_RCVD match too.
 *
 * Assumptions:
 *   The listener is no longer in the table of listeners.  lastid is the
 *   value of tcp_conn_lastid() when it was taken out.  The caller holds no
 *   lock of the network.
 *
 ****************************************************************************/

void tcp_remove_syn_backlog(FAR struct tcp_conn_s *listener,
                            uint32_t lastid)
{
  FAR struct net_driver_s *dev;
  FAR struct tcp_conn_s *conn;

  /* tcp_free() takes the device lock of the connection, and the input path
   * takes the list lock under the device lock.  So find the connection
   * with the list locked, then lock its device and the list again, and
   * free it if it is still there in TCP_SYN_RCVD on the same device.  The
   * loop ends: each step frees a connection up to lastid, or finds that
   * one has gone.
   */

  for (; ; )
    {
      tcp_conn_list_lock();
      conn = tcp_syn_backlog_conn(listener, lastid);
      dev  = conn != NULL ? conn->dev : NULL;
      tcp_conn_list_unlock();

      if (conn == NULL)
        {
          break;
        }

      if (dev != NULL)
        {
          netdev_lock(dev);
        }

      tcp_conn_list_lock();
      if (tcp_syn_backlog_conn(listener, lastid) == conn &&
          conn->dev == dev)
        {
          conn->crefs = 0;
          tcp_free(conn);
        }

      tcp_conn_list_unlock();
      if (dev != NULL)
        {
          netdev_unlock(dev);
        }
    }
}

#endif /* CONFIG_NET && CONFIG_NET_TCP */
