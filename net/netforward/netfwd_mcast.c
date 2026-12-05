/****************************************************************************
 * net/netforward/netfwd_mcast.c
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
#include <stdint.h>
#include <string.h>
#include <net/if.h>

#include <nuttx/clock.h>
#include <nuttx/mutex.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/ip.h>

#include "netforward/netforward.h"

#ifdef CONFIG_NET_IPFORWARD_MCAST

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The egress interfaces of an entry are kept in a uint32_t bitmap, one bit
 * for each possible interface index.
 */

static_assert(MAX_IFINDEX <= 32, "Interface bitmap is too small");

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One (*,G) entry of the multicast forwarding table */

struct netfwd_mcast_s
{
  clock_t  expire;       /* Tick when the entry expires, zero for never */
  union
  {
#ifdef CONFIG_NET_IPv4
    in_addr_t      v4;   /* IPv4 group address, network order */
#endif
#ifdef CONFIG_NET_IPv6
    net_ipv6addr_t v6;   /* IPv6 group address */
#endif
  } group;               /* Group address */
  uint32_t oifmap;       /* Egress interfaces, see NETFWD_MCAST_IFBIT() */
  uint8_t  family;       /* AF_INET or AF_INET6, zero if the entry is free */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The multicast forwarding table and its lock.  The lock is a leaf lock:
 * it is only taken by the public functions of this file, and nothing is
 * called with it held, so it can be taken with any other network lock held.
 * It is not the network lock, which the packet path does not hold.
 */

static struct netfwd_mcast_s
  g_netfwd_mcast[CONFIG_NET_IPFORWARD_MCAST_NENTRIES];
static mutex_t g_netfwd_mcast_lock = NXMUTEX_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netfwd_mcast_expired
 *
 * Description:
 *   Check if a used entry has expired.
 *
 * Input Parameters:
 *   entry - The entry to check
 *   now   - The current time in ticks
 *
 * Returned Value:
 *   true if the entry has a lifetime and it has elapsed.
 *
 ****************************************************************************/

static bool netfwd_mcast_expired(FAR const struct netfwd_mcast_s *entry,
                                 clock_t now)
{
  return entry->expire != 0 && entry->expire <= now;
}

/****************************************************************************
 * Name: netfwd_mcast_match
 *
 * Description:
 *   Check if an entry is used and belongs to the group.
 *
 * Input Parameters:
 *   entry  - The entry to check
 *   family - AF_INET or AF_INET6
 *   group  - The group address
 *
 * Returned Value:
 *   true if the entry belongs to the group.
 *
 ****************************************************************************/

static bool netfwd_mcast_match(FAR const struct netfwd_mcast_s *entry,
                               sa_family_t family, FAR const void *group)
{
  if (entry->family != family)
    {
      return false;
    }

#ifdef CONFIG_NET_IPv4
  if (family == AF_INET)
    {
      return net_ipv4addr_cmp(entry->group.v4,
                              *(FAR const in_addr_t *)group);
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (family == AF_INET6)
    {
      return net_ipv6addr_cmp(entry->group.v6, (FAR const uint16_t *)group);
    }
#endif

  return false;
}

/****************************************************************************
 * Name: netfwd_mcast_find
 *
 * Description:
 *   Find the unexpired entry of a group.
 *
 * Input Parameters:
 *   family - AF_INET or AF_INET6
 *   group  - The group address
 *   now    - The current time in ticks
 *
 * Returned Value:
 *   The entry of the group, or NULL if the group has no entry.
 *
 * Assumptions:
 *   g_netfwd_mcast_lock is held.
 *
 ****************************************************************************/

static FAR struct netfwd_mcast_s *
netfwd_mcast_find(sa_family_t family, FAR const void *group, clock_t now)
{
  int i;

  for (i = 0; i < CONFIG_NET_IPFORWARD_MCAST_NENTRIES; i++)
    {
      FAR struct netfwd_mcast_s *entry = &g_netfwd_mcast[i];

      if (netfwd_mcast_match(entry, family, group) &&
          !netfwd_mcast_expired(entry, now))
        {
          return entry;
        }
    }

  return NULL;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netfwd_mcast_join
 *
 * Description:
 *   Add an egress interface to the entry of a multicast group, creating the
 *   entry if the group does not have one.  The lifetime of the entry is
 *   restarted.
 *
 * Input Parameters:
 *   family   - AF_INET or AF_INET6
 *   group    - The group address: a pointer to an in_addr_t for AF_INET or
 *              to a net_ipv6addr_t for AF_INET6
 *   ifindex  - The index of the egress interface, 1 to MAX_IFINDEX
 *   lifetime - The lifetime of the entry in ticks, zero for no expiry
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  A negated errno value is returned on
 *   failure:
 *
 *   -EINVAL  - The address family is not supported, the group is not a
 *              multicast address, ifindex is out of range, or the lifetime
 *              is negative or too long.
 *   -ENOSPC  - The table is full.
 *
 * Assumptions:
 *   Takes the table lock, see g_netfwd_mcast_lock.
 *
 ****************************************************************************/

int netfwd_mcast_join(sa_family_t family, FAR const void *group, int ifindex,
                      clock_t lifetime)
{
  FAR struct netfwd_mcast_s *entry;
  FAR struct netfwd_mcast_s *slot = NULL;
  clock_t now;
  int i;

  DEBUGASSERT(group != NULL);

  if (ifindex < 1 || ifindex > MAX_IFINDEX)
    {
      return -EINVAL;
    }

  now = clock_systime_ticks();

  if (lifetime < 0 || lifetime > CLOCK_MAX - now)
    {
      return -EINVAL;
    }

  switch (family)
    {
#ifdef CONFIG_NET_IPv4
      case AF_INET:
        if (!IN_MULTICAST(NTOHL(*(FAR const in_addr_t *)group)))
          {
            return -EINVAL;
          }
        break;
#endif

#ifdef CONFIG_NET_IPv6
      case AF_INET6:
        if (!net_is_addr_mcast((FAR const uint16_t *)group))
          {
            return -EINVAL;
          }
        break;
#endif

      default:
        return -EINVAL;
    }

  /* Look for the entry of the group.  Remember the first entry that can be
   * reused: either free or expired.
   */

  nxmutex_lock(&g_netfwd_mcast_lock);

  for (i = 0; i < CONFIG_NET_IPFORWARD_MCAST_NENTRIES; i++)
    {
      entry = &g_netfwd_mcast[i];

      if (netfwd_mcast_match(entry, family, group))
        {
          if (netfwd_mcast_expired(entry, now))
            {
              /* Forget the interfaces of the expired entry */

              entry->oifmap = 0;
            }

          slot = entry;
          break;
        }

      if (slot == NULL &&
          (entry->family == 0 || netfwd_mcast_expired(entry, now)))
        {
          slot = entry;
        }
    }

  if (slot == NULL)
    {
      nxmutex_unlock(&g_netfwd_mcast_lock);
      return -ENOSPC;
    }

  if (!netfwd_mcast_match(slot, family, group))
    {
      /* A new entry for this group */

      memset(slot, 0, sizeof(struct netfwd_mcast_s));
      slot->family = family;

#ifdef CONFIG_NET_IPv4
      if (family == AF_INET)
        {
          slot->group.v4 = *(FAR const in_addr_t *)group;
        }
#endif

#ifdef CONFIG_NET_IPv6
      if (family == AF_INET6)
        {
          net_ipv6addr_copy(slot->group.v6, (FAR const uint16_t *)group);
        }
#endif
    }

  slot->oifmap |= NETFWD_MCAST_IFBIT(ifindex);
  slot->expire  = lifetime == 0 ? 0 : now + lifetime;

  nxmutex_unlock(&g_netfwd_mcast_lock);
  return OK;
}

/****************************************************************************
 * Name: netfwd_mcast_leave
 *
 * Description:
 *   Remove an egress interface from the entry of a multicast group.  The
 *   entry is freed when no interface is left.
 *
 * Input Parameters:
 *   family  - AF_INET or AF_INET6
 *   group   - The group address, see netfwd_mcast_join()
 *   ifindex - The index of the egress interface, 1 to MAX_IFINDEX
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  A negated errno value is returned on
 *   failure:
 *
 *   -EINVAL  - ifindex is out of range.
 *   -ENOENT  - The group has no entry, or the interface is not in it.
 *
 * Assumptions:
 *   Takes the table lock, see g_netfwd_mcast_lock.
 *
 ****************************************************************************/

int netfwd_mcast_leave(sa_family_t family, FAR const void *group,
                       int ifindex)
{
  FAR struct netfwd_mcast_s *entry;
  clock_t now;
  int ret = OK;

  DEBUGASSERT(group != NULL);

  if (ifindex < 1 || ifindex > MAX_IFINDEX)
    {
      return -EINVAL;
    }

  now = clock_systime_ticks();
  nxmutex_lock(&g_netfwd_mcast_lock);

  entry = netfwd_mcast_find(family, group, now);
  if (entry == NULL || (entry->oifmap & NETFWD_MCAST_IFBIT(ifindex)) == 0)
    {
      ret = -ENOENT;
    }
  else
    {
      entry->oifmap &= ~NETFWD_MCAST_IFBIT(ifindex);
      if (entry->oifmap == 0)
        {
          entry->family = 0;
        }
    }

  nxmutex_unlock(&g_netfwd_mcast_lock);
  return ret;
}

/****************************************************************************
 * Name: netfwd_mcast_lookup
 *
 * Description:
 *   Get the egress interfaces of a multicast group.
 *
 * Input Parameters:
 *   family - AF_INET or AF_INET6
 *   group  - The group address, see netfwd_mcast_join()
 *
 * Returned Value:
 *   The bitmap of the egress interfaces: the bit NETFWD_MCAST_IFBIT(ifindex)
 *   is set for each interface the group is to be forwarded to.  Zero is
 *   returned if the group has no entry or if its entry has expired.
 *
 * Assumptions:
 *   Takes the table lock, see g_netfwd_mcast_lock.  This is called on the
 *   packet path with the lock of the receiving device held.
 *
 ****************************************************************************/

uint32_t netfwd_mcast_lookup(sa_family_t family, FAR const void *group)
{
  FAR struct netfwd_mcast_s *entry;
  uint32_t oifmap;
  clock_t now;

  DEBUGASSERT(group != NULL);

  now = clock_systime_ticks();
  nxmutex_lock(&g_netfwd_mcast_lock);

  entry  = netfwd_mcast_find(family, group, now);
  oifmap = entry != NULL ? entry->oifmap : 0;

  nxmutex_unlock(&g_netfwd_mcast_lock);
  return oifmap;
}

/****************************************************************************
 * Name: netfwd_mcast_ifdown
 *
 * Description:
 *   Remove a network device from every entry of the table.  This is called
 *   when the device goes down or is unregistered, so that its interface
 *   index does not stay in the table.
 *
 * Input Parameters:
 *   dev - The network device
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Takes the table lock, see g_netfwd_mcast_lock.
 *
 ****************************************************************************/

void netfwd_mcast_ifdown(FAR struct net_driver_s *dev)
{
  int i;

  DEBUGASSERT(dev != NULL);

  if (dev->d_ifindex < 1 || dev->d_ifindex > MAX_IFINDEX)
    {
      return;
    }

  nxmutex_lock(&g_netfwd_mcast_lock);

  for (i = 0; i < CONFIG_NET_IPFORWARD_MCAST_NENTRIES; i++)
    {
      FAR struct netfwd_mcast_s *entry = &g_netfwd_mcast[i];

      entry->oifmap &= ~NETFWD_MCAST_IFBIT(dev->d_ifindex);
      if (entry->oifmap == 0)
        {
          entry->family = 0;
        }
    }

  nxmutex_unlock(&g_netfwd_mcast_lock);
}

#endif /* CONFIG_NET_IPFORWARD_MCAST */
