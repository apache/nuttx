/****************************************************************************
 * net/netdev/netdev_unregister.c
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
#include <stdio.h>
#include <assert.h>
#include <string.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <net/if.h>
#include <net/ethernet.h>
#include <nuttx/net/netdev.h>

#include "devif/devif.h"
#include "igmp/igmp.h"
#include "mld/mld.h"
#include "netforward/netforward.h"
#include "utils/utils.h"
#include "netdev/netdev.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_NET_SLIP
#  define NETDEV_FORMAT "sl%d"
#else
#  define NETDEV_FORMAT "eth%d"
#endif

/****************************************************************************
 * Name: free_ifindex
 *
 * Description:
 *   Free a interface index to the assigned to device.
 *
 * Input Parameters:
 *   dev - Instance of device structure for the unregistered device.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

#ifdef CONFIG_NETDEV_IFINDEX
static inline void free_ifindex(int ndx)
{
  uint32_t bit;

  /* The bit index is the interface index minus one.  Zero is reserved in
   * POSIX to mean no interface index.
   */

  DEBUGASSERT(ndx > 0 && ndx <= MAX_IFINDEX);
  ndx--;

  /* Set the bit in g_devset corresponding to the zero based index */

  bit = 1 << ndx;

  /* The bit should be in the set state */

  DEBUGASSERT((g_devset & bit) != 0 && (g_devfreed & bit) == 0);
  g_devset   &= ~bit;
  g_devfreed |= bit;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_unregister
 *
 * Description:
 *   Unregister a network device driver.
 *
 * Input Parameters:
 *   dev - The device driver structure to un-register
 *
 * Returned Value:
 *   0:Success; negated errno on failure
 *
 * Assumptions:
 *   Currently only called for USB networking devices when the device is
 *   physically removed from the slot
 *
 ****************************************************************************/

int netdev_unregister(FAR struct net_driver_s *dev)
{
  struct net_driver_s *prev;
  struct net_driver_s *curr;

  if (dev)
    {
      /* Notify clients that the network has been taken down, so that they
       * give up whatever they hold on this device.  This has to come first
       * of all:  a callback released once the device is off the device list
       * is no longer unlinked from d_devcb, which is the list this very
       * notification walks, and the lock both it and those releases take is
       * destroyed further down.
       */

      devif_dev_event(dev, NETDEV_DOWN);

      netdev_list_lock();

      /* Find the device in the list of known network devices */

      for (prev = NULL, curr = g_netdevices;
           curr && curr != dev;
           prev = curr, curr = curr->flink);

      /* Remove the device to the list of known network devices */

      if (curr)
        {
          /* Where was the entry */

          if (prev)
            {
              /* The entry was in the middle or at the end of the list */

              prev->flink = curr->flink;
            }
          else
            {
              /* The entry was at the beginning of the list */

              g_netdevices = curr->flink;
            }

          curr->flink = NULL;
        }
      else
        {
          nerr("ERROR: Device %s not found in device list\n",
               dev->d_ifname);
          netdev_list_unlock();
          return -ENODEV;
        }

#ifdef CONFIG_NET_IPFORWARD_MULTICAST
      /* Delete the multicast routing vifs of the device before its
       * interface index can be assigned to another device.  This is done
       * with the list lock held, like MRT_ADD_VIF and MRT6_ADD_MIF do, so
       * that they cannot add a vif for the device after it was deleted.
       */

      netfwd_mcast_unregister(dev);
#endif

#ifdef CONFIG_NETDEV_IFINDEX
      free_ifindex(dev->d_ifindex);
      g_netdev_by_index[dev->d_ifindex - 1] = NULL;
#endif

      netdev_list_unlock();

#ifdef CONFIG_NET_IGMP
      if ((dev->d_flags & IFF_MULTICAST) != 0)
        {
          /* Free the IGMP groups that netdev_register() created */

          igmp_grpfree_all(dev);
        }
#endif

#ifdef CONFIG_NET_MLD
      if ((dev->d_flags & IFF_MULTICAST) != 0)
        {
          /* MLD is only supported on multicast capable devices.  Free the
           * groups without the list lock: mld_grpfree() waits for the MLD
           * poll work, which takes it.
           */

          mld_grpfree_all(dev);
        }
#endif

      nxrmutex_destroy(&dev->d_lock);

#ifdef CONFIG_MM_IOB
      /* Drop any outgoing frames still queued for transmission.  This is a
       * no-op if the interface was already taken down (netdev_ifdown frees
       * the queue too), but netdev_unregister may be called without a
       * preceding ifdown.
       */

      iob_free_queue(&dev->d_txq);
#endif

#ifdef CONFIG_NET_CANFORWARD
      if (dev->d_cangw_rules != NULL)
        {
          hashtable_free(dev->d_cangw_rules);
          dev->d_cangw_rules = NULL;
        }
#endif

#if CONFIG_NETDEV_STATISTICS_LOG_PERIOD > 0
      work_cancel_sync(NETDEV_STATISTICS_WORK, &dev->d_statistics.logwork);
#endif

#ifdef CONFIG_NET_ETHERNET
      ninfo("Unregistered MAC: %02x:%02x:%02x:%02x:%02x:%02x as dev: %s\n",
            dev->d_mac.ether.ether_addr_octet[0],
            dev->d_mac.ether.ether_addr_octet[1],
            dev->d_mac.ether.ether_addr_octet[2],
            dev->d_mac.ether.ether_addr_octet[3],
            dev->d_mac.ether.ether_addr_octet[4],
            dev->d_mac.ether.ether_addr_octet[5], dev->d_ifname);
#else
      ninfo("Unregistered dev: %s\n", dev->d_ifname);
#endif
      return OK;
    }

  return -EINVAL;
}
