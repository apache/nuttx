/****************************************************************************
 * net/netdev/netdev_ipv4.c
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

#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/debug.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/netdev.h>

#include "inet/inet.h"
#include "utils/utils.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_ipv4_add/del
 *
 * Description:
 *   Add or delete an IPv4 address on the network device
 *
 * Returned Value:
 *   OK             - Success
 *   -EINVAL        - Invalid address or prefix length
 *   -EEXIST        - Address already exists with the same prefix length
 *   -ENOSPC        - No available slot for a new address
 *   -EADDRNOTAVAIL - Delete on non-existent address
 *
 * Assumptions:
 *   The caller has locked the network.
 *
 ****************************************************************************/

int netdev_ipv4_add(FAR struct net_driver_s *dev, in_addr_t addr,
                    unsigned int preflen)
{
  FAR struct netdev_ifaddr4_s *ifaddr;
#ifdef CONFIG_NETDEV_MULTIPLE_IPv4
  int i;
#endif

  /* Verify the prefix length and address */

  if (preflen > 32 || net_ipv4addr_cmp(addr, INADDR_ANY))
    {
      return -EINVAL;
    }

#ifndef CONFIG_NETDEV_MULTIPLE_IPv4
  ifaddr = &dev->d_ipv4[0];
#else
  /* Check if the address already exists */

  ifaddr = netdev_ipv4_lookup(dev, addr, false);
  if (ifaddr != NULL)
    {
      if (net_ipv4_mask2pref(ifaddr->mask) == preflen)
        {
          nwarn("WARNING: Existing IPv4 address %08" PRIx32 "/%u\n",
                NTOHL(addr), preflen);
          return -EEXIST;
        }

      /* Address exists with a different prefix length: update the mask. */

      ifaddr->mask = net_ipv4_pref2mask(preflen);
      return OK;
    }

  /* Find an empty slot */

  for (i = 0; i < CONFIG_NETDEV_MAX_IPv4_ADDR; i++)
    {
      FAR struct netdev_ifaddr4_s *current = &dev->d_ipv4[i];

      if (net_ipv4addr_cmp(current->addr, INADDR_ANY))
        {
          ifaddr = current;
          break;
        }
    }

  if (ifaddr == NULL)
    {
      return -ENOSPC;
    }
#endif /* CONFIG_NETDEV_MULTIPLE_IPv4 */

  net_ipv4addr_copy(ifaddr->addr, addr);
  ifaddr->mask = net_ipv4_pref2mask(preflen);

  return OK;
}

int netdev_ipv4_del(FAR struct net_driver_s *dev, in_addr_t addr,
                    unsigned int preflen)
{
  FAR struct netdev_ifaddr4_s *ifaddr;

  /* Verify the prefix length */

  if (preflen > 32)
    {
      return -EINVAL;
    }

  /* Find the matching address entry */

  ifaddr = netdev_ipv4_lookup(dev, addr, false);
  if (ifaddr == NULL)
    {
      return -EADDRNOTAVAIL;
    }

  if (net_ipv4_mask2pref(ifaddr->mask) != preflen)
    {
      return -EADDRNOTAVAIL;
    }

  /* Delete the address */

  ifaddr->addr = INADDR_ANY;
  ifaddr->mask = INADDR_ANY;

  return OK;
}

/****************************************************************************
 * Name: netdev_ipv4_srcaddr/srcifaddr
 *
 * Description:
 *   Get the source IPv4 address to use for transmitted packets.
 *   If we are responding to a received packet, use the destination address
 *   from that packet.  If we are initiating communication, pick a local
 *   address that best matches the destination address.
 *
 * Input parameters:
 *   dev - Network device that packet is being transmitted from
 *   dst - Address to compare against when choosing local address.
 *
 * Returned Value:
 *   netdev_ipv4_srcaddr() returns an in_addr_t (which may be INADDR_ANY if
 *   no address is configured).  netdev_ipv4_srcifaddr() returns a pointer
 *   to a struct netdev_ifaddr4_s contained in net_driver_s (never NULL).
 *
 * Assumptions:
 *   The caller has locked the network.
 *
 ****************************************************************************/

in_addr_t netdev_ipv4_srcaddr(FAR struct net_driver_s *dev, in_addr_t dst)
{
  return netdev_ipv4_srcifaddr(dev, dst)->addr;
}

FAR const struct netdev_ifaddr4_s *
netdev_ipv4_srcifaddr(FAR struct net_driver_s *dev, in_addr_t dst)
{
  FAR struct netdev_ifaddr4_s *best = &dev->d_ipv4[0]; /* Don't be NULL */
#ifdef CONFIG_NETDEV_MULTIPLE_IPv4
  int8_t best_rank = -1;
  uint8_t best_pref = 0;
  int i;

  for (i = 0; i < CONFIG_NETDEV_MAX_IPv4_ADDR; i++)
    {
      FAR struct netdev_ifaddr4_s *current = &dev->d_ipv4[i];
      int8_t cur_rank = 0;
      uint8_t cur_pref;

      /* Skip empty address */

      if (net_ipv4addr_cmp(current->addr, INADDR_ANY))
        {
          continue;
        }

      /* Rule 1: Prefer exact match */

      if (net_ipv4addr_cmp(dst, current->addr))
        {
          best = current;
          break;
        }

      /* Rule 2: Prefer an address on the same subnet as dst (longest mask).
       * Rule 3: Otherwise prefer an address on the default router's subnet.
       * Rule 4: Otherwise use the longest common prefix with dst.
       */

      if (!net_ipv4addr_cmp(dst, INADDR_ANY) &&
          net_ipv4addr_maskcmp(dst, current->addr, current->mask))
        {
          cur_rank = 2;
          cur_pref = net_ipv4_mask2pref(current->mask);
        }
      else if (!net_ipv4addr_cmp(dev->d_draddr, INADDR_ANY) &&
               net_ipv4addr_maskcmp(dev->d_draddr, current->addr,
                                    current->mask))
        {
          cur_rank = 1;
          cur_pref = net_ipv4_mask2pref(current->mask);
        }
      else
        {
          cur_rank = 0;
          cur_pref = net_ipv4_common_pref(current->addr, dst);
        }

      if (cur_rank > best_rank ||
          (cur_rank == best_rank && cur_pref > best_pref))
        {
          best      = current;
          best_rank = cur_rank;
          best_pref = cur_pref;
        }
    }
#endif /* CONFIG_NETDEV_MULTIPLE_IPv4 */

  return best;
}

/****************************************************************************
 * Name: netdev_ipv4_lookup
 *
 * Description:
 *   Look up an IPv4 address in the network device's IPv4 addresses
 *
 * Input Parameters:
 *   dev     - The network device to use in the lookup
 *   addr    - The IPv4 address to be looked up
 *   maskcmp - If true, then the IPv4 address is compared to the network
 *             device's IPv4 addresses with mask compare.
 *             If false, then the IPv4 address should be exactly the same as
 *             the network device's IPv4 address.
 *
 * Returned Value:
 *   A pointer to the matching IPv4 address entry is returned on success.
 *   NULL is returned if the IPv4 address is not found in the device.
 *
 * Assumptions:
 *   The caller has locked the network.
 *
 ****************************************************************************/

FAR struct netdev_ifaddr4_s *
netdev_ipv4_lookup(FAR struct net_driver_s *dev, in_addr_t addr,
                   bool maskcmp)
{
  FAR struct netdev_ifaddr4_s *best = NULL;
#ifdef CONFIG_NETDEV_MULTIPLE_IPv4
  int8_t bestpref = -1;
#endif
  int i;

  for (i = 0; i < CONFIG_NETDEV_MAX_IPv4_ADDR; i++)
    {
      FAR struct netdev_ifaddr4_s *ifaddr = &dev->d_ipv4[i];

      /* Skip empty address */

      if (net_ipv4addr_cmp(ifaddr->addr, INADDR_ANY))
        {
          continue;
        }

      /* Check if the address matches */

      if (maskcmp)
        {
          if (net_ipv4addr_maskcmp(addr, ifaddr->addr, ifaddr->mask))
            {
#ifdef CONFIG_NETDEV_MULTIPLE_IPv4
              int8_t pref = (int8_t)net_ipv4_mask2pref(ifaddr->mask);

              if (pref > bestpref)
                {
                  best     = ifaddr;
                  bestpref = pref;
                }
#else
              return ifaddr;
#endif
            }
        }
      else
        {
          if (net_ipv4addr_cmp(addr, ifaddr->addr))
            {
              return ifaddr;
            }
        }
    }

  return best;
}

/****************************************************************************
 * Name: netdev_ipv4_is_broadcast
 *
 * Description:
 *   Check whether an IPv4 address is a subnet-directed broadcast address
 *   for any IPv4 address configured on the network device.
 *
 * Input Parameters:
 *   dev  - The network device to check
 *   addr - The IPv4 address to check
 *
 * Returned Value:
 *   true if addr is a subnet-directed broadcast address on dev;
 *   false otherwise.
 *
 * Assumptions:
 *   The caller has locked the network.
 *
 ****************************************************************************/

bool netdev_ipv4_is_broadcast(FAR struct net_driver_s *dev, in_addr_t addr)
{
  int i;

  for (i = 0; i < CONFIG_NETDEV_MAX_IPv4_ADDR; i++)
    {
      FAR struct netdev_ifaddr4_s *ifaddr = &dev->d_ipv4[i];

      if (net_ipv4addr_cmp(ifaddr->addr, INADDR_ANY))
        {
          continue;
        }

      if (net_ipv4addr_maskcmp(addr, ifaddr->addr, ifaddr->mask) &&
          net_ipv4addr_broadcast(addr, ifaddr->mask))
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Name: netdev_ipv4_foreach
 *
 * Description:
 *   Enumerate each IPv4 address on a network device.  This function will
 *   terminate when either (1) all addresses have been enumerated or (2) when
 *   a callback returns any non-zero value.
 *
 * Input Parameters:
 *   dev      - The network device
 *   callback - Will be called for each IPv4 address
 *   arg      - Opaque user argument passed to callback()
 *
 * Returned Value:
 *   Zero:     Enumeration completed
 *   Non-zero: Enumeration terminated early by callback
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

int netdev_ipv4_foreach(FAR struct net_driver_s *dev,
                        devif_ipv4_callback_t callback, FAR void *arg)
{
  int i;

  if (callback == NULL)
    {
      return OK;
    }

  for (i = 0; i < CONFIG_NETDEV_MAX_IPv4_ADDR; i++)
    {
      FAR struct netdev_ifaddr4_s *ifaddr = &dev->d_ipv4[i];

      if (!net_ipv4addr_cmp(ifaddr->addr, INADDR_ANY))
        {
          int ret = callback(dev, ifaddr, arg);

          if (ret != 0) /* Stop on any error and return it */
            {
              return ret;
            }
        }
    }

  return OK;
}
