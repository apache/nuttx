/****************************************************************************
 * net/tcp/tcp_listen.c
 *
 * SPDX-License-Identifier: BSD-3-Clause
 * SPDX-FileCopyrightText: 2007-2009, 2011 Gregory Nutt.
 * SPDX-FileCopyrightText: 2001-2003, Adam Dunkels.
 * SPDX-FileContributor: Gregory Nutt <gnutt@nuttx.org>
 * SPDX-FileContributor: Adam Dunkels <adam@dunkels.com>
 *
 * A direct leverage of logic from uIP which also has b BSD style license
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
#ifdef CONFIG_NET

#include <stdint.h>
#include <stdbool.h>
#include <nuttx/debug.h>

#include <nuttx/net/netconfig.h>
#include <nuttx/net/net.h>

#include "devif/devif.h"
#include "utils/utils.h"
#include "inet/inet.h"
#include "tcp/tcp.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The tcp_listenports list all currently listening ports. */

static FAR struct tcp_conn_s *tcp_listenports[CONFIG_NET_MAX_LISTENPORTS];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tcp_islistener
 *
 * Description:
 *   Return true if the connection is in the table of listeners
 *
 * Assumptions:
 *   The TCP connection list is locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_BINDTODEVICE
static bool tcp_islistener(FAR struct tcp_conn_s *conn)
{
  int ndx;

  for (ndx = 0; ndx < CONFIG_NET_MAX_LISTENPORTS; ndx++)
    {
      if (tcp_listenports[ndx] == conn)
        {
          return conn != NULL;
        }
    }

  return false;
}
#endif

/****************************************************************************
 * Name: tcp_findlistener
 *
 * Description:
 *   Return the connection listener for connections on this port (if any).
 *   A listener that is bound to another device (SO_BINDTODEVICE) does not
 *   match.  One that is bound to this device goes before one that is not
 *   bound.
 *
 * Input Parameters:
 *   uaddr   - The local address
 *   portno  - The local port, in network byte order
 *   domain  - IP domain (PF_INET or PF_INET6)
 *   ifindex - The index of the device, or 0 for any device
 *
 * Assumptions:
 *   This function is called from network logic with the network locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_BINDTODEVICE
FAR struct tcp_conn_s *tcp_findlistener(FAR union ip_binding_u *uaddr,
                                        uint16_t portno, uint8_t domain,
                                        uint8_t ifindex)
#elif defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
FAR struct tcp_conn_s *tcp_findlistener(FAR union ip_binding_u *uaddr,
                                        uint16_t portno,
                                        uint8_t domain)
#else
FAR struct tcp_conn_s *tcp_findlistener(FAR union ip_binding_u *uaddr,
                                        uint16_t portno)
#endif
{
#ifdef CONFIG_NET_BINDTODEVICE
  FAR struct tcp_conn_s *unbound = NULL;
  uint8_t boundto;
#endif
  int ndx;

  /* Examine each connection structure in each slot of the listener list */

  tcp_conn_list_lock();
  for (ndx = 0; ndx < CONFIG_NET_MAX_LISTENPORTS; ndx++)
    {
      /* Is this slot assigned?  If so, does the connection have the same
       * local port number?
       */

      FAR struct tcp_conn_s *conn = tcp_listenports[ndx];
#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
      if (tcp_conn_cmp(domain, (FAR const union ip_addr_u *)uaddr, portno,
                       conn))
#else
      if (tcp_conn_cmp((FAR const union ip_addr_u *)uaddr, portno, conn))
#endif
        {
#ifdef CONFIG_NET_BINDTODEVICE
          /* setsockopt() can change the device at any time: read it once */

          boundto = conn->sconn.s_boundto;
          if (ifindex != 0 && boundto != ifindex)
            {
              if (boundto == 0)
                {
                  unbound = conn;
                }

              continue;
            }
#endif

          tcp_conn_list_unlock();
          return conn;
        }
    }

  /* No listener for this port */

  tcp_conn_list_unlock();
#ifdef CONFIG_NET_BINDTODEVICE
  return unbound;
#else
  return NULL;
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tcp_unlisten
 *
 * Description:
 *   Stop listening to the port bound to the specified TCP connection
 *
 * Assumptions:
 *   Called from normal user code.
 *
 ****************************************************************************/

int tcp_unlisten(FAR struct tcp_conn_s *conn)
{
  uint32_t lastid;
  int ndx;
  int ret = -EINVAL;

  tcp_conn_list_lock();
  for (ndx = 0; ndx < CONFIG_NET_MAX_LISTENPORTS; ndx++)
    {
      if (tcp_listenports[ndx] == conn)
        {
          tcp_listenports[ndx] = NULL;
          ret = OK;
          break;
        }
    }

  lastid = tcp_conn_lastid();
  tcp_conn_list_unlock();

  /* Free its connections in TCP_SYN_RCVD without the list lock: that
   * takes their device locks, which come before the list lock.  Only the
   * ones that are there now: a new listener on the same port can come
   * before the end.
   */

  if (ret == OK)
    {
      tcp_remove_syn_backlog(conn, lastid);
    }

  return ret;
}

/****************************************************************************
 * Name: tcp_listen
 *
 * Description:
 *   Start listening to the port bound to the specified TCP connection
 *
 * Assumptions:
 *   Called from normal user code.
 *
 ****************************************************************************/

int tcp_listen(FAR struct tcp_conn_s *conn)
{
  FAR struct tcp_conn_s *listener;
#ifdef CONFIG_NET_BINDTODEVICE
  uint8_t domain = 0;
#endif
  int ndx;
  int ret;

  /* This must be done with network locked because the listener table
   * is accessed from event processing logic as well.
   */

  tcp_conn_list_lock();

  /* First, check if there is already a socket listening on this port */

#ifdef CONFIG_NET_BINDTODEVICE
  /* Listeners on one port can be bound to different devices.  Look for this
   * one first: the device of another one can change after its listen().
   */

#  if defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  domain   = conn->domain;
#  endif
  listener = tcp_islistener(conn) ? conn :
             tcp_findlistener(&conn->u, conn->lport, domain,
                              conn->sconn.s_boundto);
#elif defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  listener = tcp_findlistener(&conn->u, conn->lport, conn->domain);
#else
  listener = tcp_findlistener(&conn->u, conn->lport);
#endif
  if (listener == conn)
    {
      /* listen() again on a listening socket only changes the backlog */

      ret = OK;
    }
  else if (listener != NULL)
    {
      /* Yes, then we must refuse this request */

      ret = -EADDRINUSE;
    }
  else
    {
      /* Otherwise, save a reference to the connection structure in the
       * "listener" list.
       */

      ret = -ENOBUFS; /* Assume failure */

      /* Search all slots until an available slot is found */

      for (ndx = 0; ndx < CONFIG_NET_MAX_LISTENPORTS; ndx++)
        {
          /* Is the next slot available? */

          if (!tcp_listenports[ndx])
            {
              /* Yes.. we found it */

              tcp_listenports[ndx] = conn;
              ret = OK;
              break;
            }
        }
    }

  tcp_conn_list_unlock();
  return ret;
}

/****************************************************************************
 * Name: tcp_accept_connection
 *
 * Description:
 *   Accept the new connection for the specified listening port.
 *
 * Assumptions:
 *   Called from the input path with the device locked.
 *
 ****************************************************************************/

int tcp_accept_connection(FAR struct net_driver_s *dev,
                          FAR struct tcp_conn_s *conn, uint16_t portno)
{
  FAR struct tcp_conn_s *listener;
  int ret = -EINVAL;

  /* The event processing logic has already allocated and initialized a TCP
   * connection -- now check there if is an application in place to accept
   * the connection.
   *
   * Keep the connection list locked until the listener has the new
   * connection: close() of the listener removes it from the table of
   * listeners (tcp_unlisten()) and takes its backlog away (tcp_free())
   * under this lock, and then frees it.
   */

  tcp_conn_list_lock();

#ifdef CONFIG_NET_BINDTODEVICE
  /* The listener that answered the SYN gets the connection, also if its
   * device or another listener on the port changed since then.
   */

  listener = conn->listener;
  if (!tcp_islistener(listener) || listener->lport != portno)
    {
      listener = NULL;
    }

#elif defined(CONFIG_NET_IPv4) && defined(CONFIG_NET_IPv6)
  listener = tcp_findlistener(&conn->u, portno, conn->domain);
#else
  listener = tcp_findlistener(&conn->u, portno);
#endif
  if (listener != NULL)
    {
      /* psock_tcp_accept() looks at the backlog and installs its accept
       * callback with the listener's lock held: look at the callback and
       * add to the backlog under the same lock, or a connection added
       * between the two would wait in the backlog with accept() asleep.
       */

      conn_lock(&listener->sconn);

      /* Yes, there is a listener.  Is it accepting connections now? */

      if (listener->accept)
        {
          /* Yes.. accept the connection */

          ret = listener->accept(listener, conn);
        }
#ifdef CONFIG_NET_TCPBACKLOG
      else
        {
          /* Add the connection to the backlog and notify any threads that
           * may be waiting on poll()/select() that the connection is
           * available.
           */

          ret = tcp_backlogadd(listener, conn);
          if (ret == OK)
            {
              tcp_callback(dev, listener, TCP_BACKLOG);
            }
        }
#endif

      conn_unlock(&listener->sconn);
    }

  tcp_conn_list_unlock();
  return ret;
}

#endif /* CONFIG_NET */
