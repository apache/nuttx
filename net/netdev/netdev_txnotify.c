/****************************************************************************
 * net/netdev/netdev_txnotify.c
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
#include <string.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/net/netdev.h>
#include <nuttx/net/ip.h>

#include "devif/devif.h"
#include "netdev/netdev.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_ipv4_txnotify
 *
 * Description:
 *   Notify the device driver that forwards the IPv4 address that new TX
 *   data is available.
 *
 * Input Parameters:
 *   lipaddr - The local address bound to the socket
 *   ripaddr - The remote address to send the data
 *
 * Returned Value:
 *  None
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv4
void netdev_ipv4_txnotify(in_addr_t lipaddr, in_addr_t ripaddr,
                          uint32_t polltype)
{
  /* Find the device driver that serves the subnet of the remote address */

  netdev_txnotify_dev(netdev_findby_ripv4addr(lipaddr, ripaddr), polltype);
}
#endif /* CONFIG_NET_IPv4 */

/****************************************************************************
 * Name: netdev_ipv6_txnotify
 *
 * Description:
 *   Notify the device driver that forwards the IPv4 address that new TX
 *   data is available.
 *
 * Input Parameters:
 *   lipaddr - The local address bound to the socket
 *   ripaddr - The remote address to send the data
 *
 * Returned Value:
 *  None
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv6
void netdev_ipv6_txnotify(FAR const net_ipv6addr_t lipaddr,
                          FAR const net_ipv6addr_t ripaddr,
                          uint32_t polltype)
{
  /* Find the device driver that serves the subnet of the remote address */

  netdev_txnotify_dev(netdev_findby_ripv6addr(lipaddr, ripaddr), polltype);
}
#endif /* CONFIG_NET_IPv6 */

/****************************************************************************
 * Name: netdev_txnotify_dev
 *
 * Description:
 *   Notify the device driver that new TX data is available.  This variant
 *   would be called when the upper level logic already understands how the
 *   packet will be routed.
 *
 * Input Parameters:
 *   dev - The network device driver state structure.
 *
 * Returned Value:
 *  None
 *
 ****************************************************************************/

void netdev_txnotify_dev(FAR struct net_driver_s *dev, uint32_t polltype)
{
  irqstate_t flags;

  if (dev != NULL && dev->d_txavail != NULL)
    {
      ninfo("txnotify dev: %s\n", dev->d_ifname);

      /* Set the poll type flags */

      flags = spin_lock_irqsave(&dev->d_txlock);
      dev->d_polltype |= polltype;
      spin_unlock_irqrestore(&dev->d_txlock, flags);

      /* Notify the device driver that new TX data is available. */

      dev->d_txavail(dev);
    }
}

/****************************************************************************
 * Name: netdev_txnotify_enqueue
 *
 * Description:
 *   Enqueue a connection onto the device TX-ready queue without invoking
 *   d_txavail().  Used when the caller must release locks before calling
 *   d_txavail().
 *
 ****************************************************************************/

void netdev_txnotify_enqueue(FAR struct net_driver_s *dev,
                             FAR struct socket_conn_s *sconn,
                             uint32_t polltype)
{
  irqstate_t flags;

  if (dev == NULL || dev->d_txavail == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&dev->d_txlock);

  if (sconn != NULL &&
      (polltype == TCP_POLL || polltype == UDP_POLL))
    {
      if (sconn->s_txpoll == TXPOLL_NONE)
        {
          sconn->s_txpoll = (polltype == TCP_POLL) ?
                            TXPOLL_TCP : TXPOLL_UDP;
          sconn->s_txdev  = dev;
          dq_addlast(&sconn->s_txnode, &dev->d_txready);
          dev->d_polltype |= TXREADY_POLL;
        }
      else if (sconn->s_txdev == dev)
        {
          dev->d_polltype |= TXREADY_POLL;
        }
      else
        {
          /* Already queued on another device; fall back to device poll */

          dev->d_polltype |= polltype;
        }
    }
  else
    {
      dev->d_polltype |= polltype;
    }

  spin_unlock_irqrestore(&dev->d_txlock, flags);
}

/****************************************************************************
 * Name: netdev_txnotify_conn
 *
 * Description:
 *   Notify the device driver that a specific connection has TX data ready
 *   to send.
 *
 ****************************************************************************/

void netdev_txnotify_conn(FAR struct net_driver_s *dev,
                          FAR struct socket_conn_s *sconn,
                          uint32_t polltype)
{
  if (dev != NULL && dev->d_txavail != NULL)
    {
      ninfo("txnotify dev: %s conn: %p\n", dev->d_ifname, sconn);

      netdev_txnotify_enqueue(dev, sconn, polltype);

      /* Notify the device driver that new TX data is available. */

      dev->d_txavail(dev);
    }
}

/****************************************************************************
 * Name: netdev_txnotify_cancel
 *
 * Description:
 *   Remove a connection from its device TX-ready queue before freeing it.
 *
 ****************************************************************************/

void netdev_txnotify_cancel(FAR struct socket_conn_s *sconn)
{
  FAR struct net_driver_s *dev;
  irqstate_t flags;

  if (sconn == NULL)
    {
      return;
    }

  dev = sconn->s_txdev;
  if (dev != NULL)
    {
      flags = spin_lock_irqsave(&dev->d_txlock);
      if (sconn->s_txpoll != TXPOLL_NONE && sconn->s_txdev == dev)
        {
          dq_rem(&sconn->s_txnode, &dev->d_txready);
          sconn->s_txpoll = TXPOLL_NONE;
          sconn->s_txdev  = NULL;
        }

      spin_unlock_irqrestore(&dev->d_txlock, flags);
    }
}
