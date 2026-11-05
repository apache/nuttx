/****************************************************************************
 * net/netforward/netfwd_mcast_ioctl.c
 *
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

#include <sys/socket.h>
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <string.h>
#include <netinet/in.h>
#include <net/if.h>

#include <nuttx/clock.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/ioctl.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/netfwd_mcast.h>

#include "netdev/netdev.h"
#include "netforward/netforward.h"

#ifdef CONFIG_NET_IPFORWARD_MCAST

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The longest lifetime in seconds that can be converted to ticks.
 * Converting a lifetime multiplies it by at most USEC_PER_SEC, and the
 * result must also fit in a clock_t.
 */

#define NETFWD_MCAST_MAXLIFE (CLOCK_MAX / USEC_PER_SEC)

static_assert(TICK_PER_SEC <= USEC_PER_SEC, "Tick is shorter than 1us");

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netfwd_mcast_ioctl
 *
 * Description:
 *   Handle the SIOCADDMCFWD and SIOCDELMCFWD ioctl commands.
 *
 * Input Parameters:
 *   cmd - The ioctl command
 *   arg - A pointer to a struct netfwd_mcastreq_s
 *
 * Returned Value:
 *   OK on success, -ENOTTY if cmd is not a multicast forwarding command,
 *   or another negated errno value on failure:
 *
 *   -EINVAL       - The group is not a multicast address, the lifetime is
 *                   too long, or the interface name is not terminated.
 *   -EAFNOSUPPORT - The address family of the group is not supported.
 *   -ENODEV       - There is no interface with that name.
 *   -ENOSPC       - The forwarding table is full.
 *   -ENOENT       - SIOCDELMCFWD found no such entry.
 *
 ****************************************************************************/

int netfwd_mcast_ioctl(int cmd, unsigned long arg)
{
  FAR struct netfwd_mcastreq_s *req =
    (FAR struct netfwd_mcastreq_s *)(uintptr_t)arg;
  FAR struct net_driver_s *dev;
  FAR const void *group;
  sa_family_t family;
  clock_t lifetime = 0;
  int ret;

  if (cmd != SIOCADDMCFWD && cmd != SIOCDELMCFWD)
    {
      return -ENOTTY;
    }

  if (req == NULL)
    {
      return -EINVAL;
    }

  /* Get the group and check that it is a multicast address */

  family = req->imr_group.ss_family;
  switch (family)
    {
#ifdef CONFIG_NET_IPv4
      case AF_INET:
        {
          FAR struct sockaddr_in *addr =
            (FAR struct sockaddr_in *)&req->imr_group;

          if (!IN_MULTICAST(NTOHL(addr->sin_addr.s_addr)))
            {
              return -EINVAL;
            }

          group = &addr->sin_addr.s_addr;
        }
        break;
#endif

#ifdef CONFIG_NET_IPv6
      case AF_INET6:
        {
          FAR struct sockaddr_in6 *addr =
            (FAR struct sockaddr_in6 *)&req->imr_group;

          if (!net_is_addr_mcast(addr->sin6_addr.s6_addr16))
            {
              return -EINVAL;
            }

          group = addr->sin6_addr.s6_addr16;
        }
        break;
#endif

      default:
        return -EAFNOSUPPORT;
    }

  if (strnlen(req->imr_ifname, IFNAMSIZ) == IFNAMSIZ)
    {
      return -EINVAL;
    }

  /* Convert the lifetime to ticks, refusing one that does not fit */

  if (cmd == SIOCADDMCFWD)
    {
      if (req->imr_lifetime > NETFWD_MCAST_MAXLIFE)
        {
          return -EINVAL;
        }

      lifetime = SEC2TICK((clock_t)req->imr_lifetime);
    }

  /* Resolve the interface name and update the table with the device list
   * locked, so that the device cannot be unregistered in between: that
   * clears its interface index from the table, also with the list locked.
   * The table has its own lock, which is taken inside the list lock.
   */

  netdev_list_lock();

  dev = netdev_findbyname(req->imr_ifname);
  if (dev == NULL)
    {
      ret = -ENODEV;
    }
  else if (cmd == SIOCADDMCFWD)
    {
      ret = netfwd_mcast_join(family, group, dev->d_ifindex, lifetime);
    }
  else
    {
      ret = netfwd_mcast_leave(family, group, dev->d_ifindex);
    }

  netdev_list_unlock();
  return ret;
}

#endif /* CONFIG_NET_IPFORWARD_MCAST */
