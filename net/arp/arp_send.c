/****************************************************************************
 * net/arp/arp_send.c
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

#include <unistd.h>
#include <string.h>
#include <inttypes.h>
#include <nuttx/debug.h>

#include <netinet/in.h>
#include <net/if.h>

#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/mm/mempool.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/ip.h>

#include "netdev/netdev.h"
#include "devif/devif.h"
#include "route/route.h"
#include "utils/utils.h"
#include "arp/arp.h"

#ifdef CONFIG_NET_ARP_SEND

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct arp_send_info_s
{
  struct arp_send_s   state;  /* ARP send state, keep first */
  struct arp_notify_s notify; /* ARP notify structure */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* This is the pool of pre-allocated ARP send states.  The pool is used to
 * hold the state of an ARP request until the request is completed.
 * Avoid accessing stack memory across threads.
 */

MEMPOOL_DEFINE(g_arp_send_infos, sizeof(struct arp_send_info_s),
               CONFIG_NET_ARP_PREALLOC_STATES, CONFIG_NET_ARP_MAX_STATES,
               CONFIG_NET_ARP_ALLOC_STATES);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arp_send_terminate
 ****************************************************************************/

static void arp_send_terminate(FAR struct net_driver_s *dev,
                               FAR struct arp_send_s *state, int result)
{
  /* Don't allow any further call backs. */

  state->snd_sent      = true;
  state->snd_result    = (int16_t)result;
  state->snd_cb->flags = 0;
  state->snd_cb->priv  = NULL;
  state->snd_cb->event = NULL;

  /* Wake up the waiting thread */

  if (!state->snd_async)
    {
      nxsem_post(&state->snd_sem);
    }

  if (state->finish_cb != NULL || state->snd_async)
    {
      nxsem_destroy(&state->snd_sem);
      arp_callback_free(dev, state->snd_cb);
      if (state->finish_cb != NULL)
        {
          state->finish_cb(dev, result);
        }

      mempool_release(&g_arp_send_infos, state);
    }
}

/****************************************************************************
 * Name: arp_send_eventhandler
 ****************************************************************************/

static uint32_t arp_send_eventhandler(FAR struct net_driver_s *dev,
                                      FAR void *priv, uint32_t flags)
{
  FAR struct arp_send_s *state = (FAR struct arp_send_s *)priv;

  ninfo("flags: %" PRIx32 " sent: %d\n", flags, state->snd_sent);

  if (state)
    {
      /* Is this the device that we need to route this request? */

      if (strncmp((FAR const char *)dev->d_ifname,
                  (FAR const char *)state->snd_ifname, IFNAMSIZ) != 0)
        {
          /* No... pass on this one and wait for the device that we want */

          return flags;
        }

      /* Check if the network is still up */

      if ((flags & NETDEV_DOWN) != 0)
        {
          nerr("ERROR: Interface is down\n");
          arp_send_terminate(dev, state, -ENETUNREACH);
          return flags;
        }

      /* Check if the outgoing packet is available. It may have been claimed
       * by a send event handler serving a different thread -OR- if the
       * output buffer currently contains unprocessed incoming data. In
       * these cases we will just have to wait for the next polling cycle.
       */

      if (dev->d_sndlen > 0 || (flags & PKT_NEWDATA) != 0)
        {
          /* Another thread has beat us sending data or the buffer is busy,
           * Check for a timeout. If not timed out, wait for the next
           * polling cycle and check again.
           */

          /* REVISIT: No timeout. Just wait for the next polling cycle */

          return flags;
        }

      /* It looks like we are good to send the data.
       *
       * Copy the packet data into the device packet buffer and send it.
       */

      arp_format(dev, state->snd_ipaddr);

      /* Don't allow any further call backs. */

      arp_send_terminate(dev, state, OK);
    }

  return flags;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arp_send_nonblock
 *
 * Description:
 *   The arp_send_nonblock() call checks if the IP address is already in
 *   the ARP table.  If not, when nonblock is false it blocks sending ARP
 *   requests until resolved or timed out; when nonblock is true it triggers
 *   an asynchronous ARP request (unless CONFIG_NET_ARP_SEND_QUEUE is
 *   enabled, where arp_out() queues the packet) and returns -EAGAIN (or OK
 *   when queued).
 *
 * Input Parameters:
 *   ipaddr   The IP address to be queried (in network order).
 *   nonblock True to avoid blocking on address resolution.
 *
 * Returned Value:
 *   Zero (OK) is returned on success (or when queued).  On error a negated
 *   errno value is returned:
 *
 *     -EAGAIN:       Resolution initiated asynchronously (nonblock == true)
 *     -ENETUNREACH:  No device or router reaches the address, or the
 *                    device went down
 *     -EHOSTUNREACH: The address resolution failed
 *     -ENOMEM:       No callback or send state available
 *
 * Assumptions:
 *   This function is called from the normal tasking context.
 *
 ****************************************************************************/

int arp_send_nonblock(in_addr_t ipaddr, bool nonblock)
{
  FAR struct net_driver_s *dev;
  FAR struct arp_send_info_s *info;
  FAR struct arp_send_s *state;
  FAR struct arp_notify_s *notify;
  bool sending = false;
  int ret;

  /* First check if destination is a local broadcast. */

  if (ipaddr == INADDR_BROADCAST)
    {
      /* We don't need to send the ARP request */

      return OK;
    }

#ifdef CONFIG_NET_IGMP
  /* Check if the destination address is a multicast address
   *
   * - IPv4: multicast addresses lie in the class D group -- The address
   *   range 224.0.0.0 to 239.255.255.255 (224.0.0.0/4)
   *
   * - IPv6 multicast addresses are have the high-order octet of the
   *   addresses=0xff (ff00::/8.)
   */

  if (NTOHL(ipaddr) >= 0xe0000000 && NTOHL(ipaddr) <= 0xefffffff)
    {
      /* We don't need to send the ARP request */

      return OK;
    }
#endif

  /* Get the device that can route this request */

  dev = netdev_findby_ripv4addr(INADDR_ANY, ipaddr);
  if (!dev)
    {
      nerr("ERROR: Unreachable: %08lx\n", (unsigned long)ipaddr);
      return -ENETUNREACH;
    }

  /* ARP support is only built if the Ethernet link layer is supported.
   * Continue and send the ARP request only if this device uses the
   * Ethernet link layer protocol.
   */

  if (dev->d_lltype != NET_LL_ETHERNET &&
      dev->d_lltype != NET_LL_IEEE80211)
    {
      return OK;
    }

  /* Check if the destination address is on the local network. */

  if (!net_ipv4addr_maskcmp(ipaddr, dev->d_ipaddr, dev->d_netmask))
    {
      in_addr_t dripaddr;

      /* Destination address is not on the local network */

#ifdef CONFIG_NET_ROUTE
      /* We have a routing table.. find the correct router to use in
       * this case (or, as a fall-back, use the device's default router
       * address).  We will use the router IP address instead of the
       * destination address when determining the MAC address.
       */

      netdev_ipv4_router(dev, ipaddr, &dripaddr);
#else
      /* Use the device's default router IP address instead of the
       * destination address when determining the MAC address.
       */

      net_ipv4addr_copy(dripaddr, dev->d_draddr);
#endif
      ipaddr = dripaddr;
      if (ipaddr == INADDR_ANY)
        {
          return -ENETUNREACH;
        }
    }

  /* The destination address is on the local network.  Check if it is
   * the sub-net broadcast address.
   */

  else if (net_ipv4addr_broadcast(ipaddr, dev->d_netmask))
    {
      /* Yes.. We don't need to send the ARP request */

      return OK;
    }

  /* No ARP packet if this device do not support ARP */

  if (IFF_IS_NOARP(dev->d_flags))
    {
      ninfo("ARP not supported on %s, no send!\n", dev->d_ifname);
      return OK;
    }

  /* Fast path: check ARP table under device lock before allocating state */

  netdev_lock(dev);
  ret = arp_find(ipaddr, NULL, dev);
  if (ret >= 0)
    {
      netdev_unlock(dev);
      return OK;
    }

  if (ret == -ENETUNREACH)
    {
      netdev_unlock(dev);
      return -EHOSTUNREACH;
    }

  if (nonblock)
    {
#ifdef CONFIG_NET_ARP_SEND_QUEUE
      netdev_unlock(dev);
      return OK;
#else
      if (ret != -EINPROGRESS)
        {
          info = mempool_allocate(&g_arp_send_infos, 0);
          if (info != NULL)
            {
              memset(info, 0, sizeof(*info));
              state = &info->state;
              state->snd_cb = arp_callback_alloc(dev);
              if (state->snd_cb != NULL)
                {
                  nxsem_init(&state->snd_sem, 0, 0);
                  state->snd_ipaddr = ipaddr;
                  strlcpy((FAR char *)state->snd_ifname,
                          (FAR const char *)dev->d_ifname, IFNAMSIZ);
                  state->snd_cb->flags = (ARP_POLL | NETDEV_DOWN);
                  state->snd_cb->priv  = (FAR void *)state;
                  state->snd_cb->event = arp_send_eventhandler;
                  state->snd_async     = true;

                  arp_update(dev, ipaddr, NULL, 0);
                  netdev_txnotify_dev(dev, ARP_POLL);
                }
              else
                {
                  mempool_release(&g_arp_send_infos, info);
                }
            }
        }

      netdev_unlock(dev);
      return -EAGAIN;
#endif
    }

  /* Release device lock before blocking mempool_allocate() */

  netdev_unlock(dev);

  /* Allocate resources to receive a callback.  This and the following
   * initialization is performed with the network lock because we don't
   * want anything to happen until we are ready.
   */

  info = mempool_allocate(&g_arp_send_infos, UINT_MAX);
  if (info == NULL)
    {
      nerr("ERROR: Failed to allocate ARP send info\n");
      return -ENOMEM;
    }

  memset(info, 0, sizeof(*info));
  state = &info->state;
  notify = &info->notify;

  nxsem_init(&state->snd_sem, 0, 0); /* Doesn't really fail */

  state->snd_retries = 0;            /* No retries yet */
  state->snd_ipaddr  = ipaddr;       /* IP address to query */
  state->snd_cb      = NULL;         /* No callback allocated yet */

  /* Remember the routing device name */

  strlcpy((FAR char *)state->snd_ifname, (FAR const char *)dev->d_ifname,
          IFNAMSIZ);

  /* Now loop, testing if the address mapping is in the ARP table and re-
   * sending the ARP request if it is not.
   */

  ret = -ETIMEDOUT; /* Assume a timeout failure */

  netdev_lock(dev);
  while (state->snd_retries < CONFIG_ARP_SEND_MAXTRIES)
    {
      /* Check if the address mapping is present in the ARP table.  This
       * is only really meaningful on the first time through the loop.
       *
       * NOTE: If the ARP table is large than this could be a performance
       * issue.
       */

      ret = arp_find(ipaddr, NULL, dev);
      if (ret >= 0)
        {
          /* We have it! Break out with ret value */

          break;
        }

      if (ret == -ENETUNREACH)
        {
          /* The resolution of the address failed a short time ago */

          ret = -EHOSTUNREACH;
          break;
        }

      /* Set up the ARP response wait BEFORE we send the ARP request */

      arp_wait_setup(ipaddr, notify);

      if (ret == -EINPROGRESS && !sending)
        {
          /* ARP request for the same destination is in progress, directly
           * wait arp response notify.
           */

          goto wait;
        }

      /* Allocate resources to receive a callback.  This and the following
       * initialization is performed with the network lock because we don't
       * want anything to happen until we are ready.
       */

      if (state->snd_cb == NULL)
        {
          state->snd_cb = arp_callback_alloc(dev);
          if (!state->snd_cb)
            {
              nerr("ERROR: Failed to allocate a callback\n");
              ret = -ENOMEM;
              break;
            }
        }

      /* Arm/re-arm the callback */

      state->snd_sent      = false;
      state->snd_result    = -EBUSY;
      state->snd_cb->flags = (ARP_POLL | NETDEV_DOWN);
      state->snd_cb->priv  = (FAR void *)state;
      state->snd_cb->event = arp_send_eventhandler;
      state->finish_cb     = NULL;

      /* MAC address marked with all zeros to limit concurrent task
       * send ARP request for same destination.
       */

      if (state->snd_retries == 0)
        {
          arp_update(dev, ipaddr, NULL, 0);
          sending = true;
        }

      /* Notify the device driver that new TX data is available. */

      netdev_txnotify_dev(dev, ARP_POLL);

      /* Wait for the send to complete or an error to occur.
       * nxsem_tickwait will also terminate if a signal is received.
       */

      do
        {
          ret = conn_dev_sem_timedwait(&state->snd_sem, true,
                                       CONFIG_ARP_SEND_DELAYMSEC, NULL, dev);
          if (ret == -ETIMEDOUT)
            {
              arp_wait_cancel(notify);
              goto timeout;
            }
        }
      while (!state->snd_sent);

      /* Check the result of the send operation */

      ret = state->snd_result;
      if (ret < 0)
        {
          /* Break out on a send failure */

          nerr("ERROR: Send failed: %d\n", ret);
          arp_wait_cancel(notify);
          break;
        }

      /* Now wait for response to the ARP response to be received. */

wait:
      ret = arp_wait(dev, notify, CONFIG_ARP_SEND_DELAYMSEC);

      /* arp_wait will return OK if and only if the matching ARP response
       * is received.  Otherwise, it will return -ETIMEDOUT.
       */

      if (ret >= OK)
        {
          /* Break out if arp_wait() fails */

          break;
        }

timeout:

      /* Increment the retry count */

      state->snd_retries++;
      nerr("ERROR: arp_wait failed: %d, ipaddr: %u.%u.%u.%u\n", ret,
           ip4_addr1(ipaddr), ip4_addr2(ipaddr),
           ip4_addr3(ipaddr), ip4_addr4(ipaddr));
    }

  nxsem_destroy(&state->snd_sem);
  arp_callback_free(dev, state->snd_cb);

  /* No reply to any of the requests: the address resolution failed */

  if (ret == -ETIMEDOUT)
    {
      ret = -EHOSTUNREACH;
    }

  netdev_unlock(dev);
  mempool_release(&g_arp_send_infos, info);
  return ret;
}

/****************************************************************************
 * Name: arp_send
 *
 * Description:
 *   The arp_send() call may be to send an ARP request to resolve an IP
 *   address.  This is a blocking wrapper around arp_send_nonblock().
 *
 * Input Parameters:
 *   ipaddr   The IP address to be queried (in network order).
 *
 * Returned Value:
 *   Zero (OK) is returned on success and the IP address mapping can now be
 *   found in the ARP table.  On error a negated errno value is returned.
 *
 * Assumptions:
 *   This function is called from the normal tasking context.
 *
 ****************************************************************************/

int arp_send(in_addr_t ipaddr)
{
  return arp_send_nonblock(ipaddr, false);
}

/****************************************************************************
 * Name: arp_send_async
 *
 * Description:
 *   The arp_send_async() call may be to send an ARP request asyncly to
 *   resolve an IPv4 address.
 *
 * Input Parameters:
 *   ipaddr   The IP address to be queried.
 *   cb       The callback when ARP send is finished, should not be NULL.
 *
 * Returned Value:
 *   Zero (OK) is returned on success the arp been sent to the driver.
 *   On error a negated errno value is returned:
 *
 *     -ETIMEDOUT:    The number or retry counts has been exceed.
 *     -EHOSTUNREACH: Could not find a route to the host
 *
 * Assumptions:
 *   This function is called from the normal tasking context.
 *
 ****************************************************************************/

int arp_send_async(in_addr_t ipaddr, arp_send_finish_cb_t cb)
{
  FAR struct net_driver_s *dev;
  FAR struct arp_send_info_s *info;
  FAR struct arp_send_s *state;
  int ret = 0;

  info = mempool_allocate(&g_arp_send_infos, UINT_MAX);
  if (!info)
    {
      nerr("ERROR: Out of memory\n");
      ret = -ENOMEM;
      goto errout;
    }

  memset(info, 0, sizeof(*info));
  state = &info->state;
  dev = netdev_findby_ripv4addr(INADDR_ANY, ipaddr);
  if (!dev)
    {
      nerr("ERROR: Unreachable: %08lx\n", (unsigned long)ipaddr);
      ret = -EHOSTUNREACH;
      goto errout;
    }

  netdev_lock(dev);
  state->snd_cb = arp_callback_alloc(dev);
  if (!state->snd_cb)
    {
      nerr("ERROR: Failed to allocate a callback\n");
      ret = -ENOMEM;
      goto errout_with_lock;
    }

  nxsem_init(&state->snd_sem, 0, 0); /* Doesn't really fail */
  state->snd_ipaddr = ipaddr;        /* IP address to query */

  /* Remember the routing device name */

  strlcpy((FAR char *)state->snd_ifname,
          (FAR const char *)dev->d_ifname, IFNAMSIZ);

  /* Arm/re-arm the callback */

  state->snd_cb->flags = (ARP_POLL | NETDEV_DOWN);
  state->snd_cb->priv  = (FAR void *)state;
  state->snd_cb->event = arp_send_eventhandler;
  state->finish_cb     = cb;

  /* Notify the device driver that new TX data is available. */

  netdev_txnotify_dev(dev, ARP_POLL);

errout_with_lock:
  netdev_unlock(dev);
errout:
  return ret;
}

#endif /* CONFIG_NET_ARP_SEND */
