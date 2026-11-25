/****************************************************************************
 * drivers/net/netdev_upperhalf.c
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

#include <assert.h>
#include <nuttx/debug.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include <nuttx/atomic.h>
#include <nuttx/kmalloc.h>
#include <nuttx/kthread.h>
#include <nuttx/mm/iob.h>
#include <nuttx/net/bridge.h>
#include <nuttx/net/can.h>
#include <nuttx/net/ieee1722.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev_lowerhalf.h>
#include <nuttx/net/pkt.h>
#include <nuttx/net/vlan.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>

#ifdef CONFIG_NET_PHYLIB
#  include <nuttx/net/phy.h>
#endif

#if defined(CONFIG_DRIVERS_NOTENET) || defined(CONFIG_SYSLOG_NETDEV) || \
    defined(CONFIG_GDBSTUB_NETDEV)
#  include "netdev_drivers.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define NETDEV_TX_CONTINUE 1 /* Return value for devif_poll */

#define NETDEV_THREAD_NAME_FMT "netdev-%s"

/****************************************************************************
 * Private Types
 ****************************************************************************/

#ifdef CONFIG_NET_VLAN
struct netdev_vlan_entry_s
{
  FAR struct netdev_lowerhalf_s *dev;
  uint16_t vid;
};
#endif

struct netdev_thread_s
{
  pid_t tid;
  sem_t sem;
  sem_t sem_exit;
};

/* This structure describes the state of the upper half driver */

struct netdev_upperhalf_s
{
  FAR struct netdev_lowerhalf_s *lower;

#ifdef CONFIG_NET_VLAN
  struct netdev_vlan_entry_s vlan[CONFIG_NET_VLAN_COUNT];
#endif

  /* The bridge port of this device, NULL if it is not bridged */

#ifdef CONFIG_NET_BRIDGE
  FAR struct bridge_port_s *bridge;
#endif

  int txing;

  /* TX completion flag (0/1), raised by netdev_lower_txdone() (possibly
   * from an ISR or another CPU) and consumed by the TX loop.  Both sides
   * must use atomic_xchg(): read-modify-writes on one location are totally
   * ordered, so the two sides cannot miss each other and strand a
   * re-queued packet.
   */

  atomic_t txdone;

  /* The device is down: the worker does no receive() and no transmit,
   * and a received frame is dropped.  Set from the registration until the
   * first ifup, and again when netdev_upper_ifdown() takes the device down.
   * netdev_upper_ifup() clears it.
   */

  bool ifdown;

  /* Deferring process to work queue or thread */

  union
  {
    struct netdev_thread_s thread[0];
    struct work_s work[0];
  };
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int netdev_upper_txavail(FAR struct net_driver_s *dev);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netpkt_get
 *
 * Description:
 *   Wraps the d_iob of dev to a netpkt.
 *
 * Assumptions:
 *   Called with the network locked.
 *
 ****************************************************************************/

static FAR netpkt_t *netpkt_get(FAR struct net_driver_s *dev,
                                enum netpkt_type_e type)
{
  FAR netpkt_t *pkt;

  DEBUGASSERT(dev && dev->d_iob);

  pkt = dev->d_iob;

  netdev_iob_clear(dev);

  return pkt;
}

/****************************************************************************
 * Name: netpkt_put
 *
 * Description:
 *   Relay IOB to dev.
 *
 * Assumptions:
 *   Called with the network locked.
 *
 ****************************************************************************/

static void netpkt_put(FAR struct net_driver_s *dev, FAR netpkt_t *pkt,
                       enum netpkt_type_e type)
{
  DEBUGASSERT(dev && pkt);
  netdev_iob_replace_l2(dev, pkt);
}

/****************************************************************************
 * Name: netdev_upper_txpoll
 *
 * Description:
 *   The transmitter is available, check if the network has any outgoing
 *   packets ready to send.  This is a callback from devif_poll().
 *   devif_poll() may be called:
 *
 *   1. When the preceding TX packet send is complete
 *   2. When the preceding TX packet send times out and the interface is
 *      reset
 *   3. During normal TX polling
 *
 * Input Parameters:
 *   dev - Reference to the NuttX driver state structure
 *
 * Returned Value:
 *   Negated errno value - Error number that occurs.
 *   NETDEV_TX_CONTINUE  - Driver can send more, continue the poll.
 *
 * Assumptions:
 *   Called with the network locked.
 *
 ****************************************************************************/

static int netdev_upper_txpoll(FAR struct net_driver_s *dev)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;
  FAR struct netdev_lowerhalf_s *lower = upper->lower;
  FAR netpkt_t                  *pkt;
  int                            ret;

  DEBUGASSERT(dev->d_len > 0);

  NETDEV_TXPACKETS(dev);

#ifdef CONFIG_NET_PKT
  /* When packet sockets are enabled, loopback the tx frame to pkt socket
   * who has protocol type of ETH_P_ALL
   */

  pkt_loopback(dev);
#endif

  pkt = netpkt_get(dev, NETPKT_TX);

  if (netpkt_getdatalen(lower, pkt) > NETDEV_PKTSIZE(dev))
    {
      nerr("ERROR: Packet too long to send!, dropping\n");
      goto drop;
    }

  IOB_SET_OWNER(pkt, "%s xmit", dev->d_ifname);
  ret = lower->ops->transmit(lower, pkt);

  if (ret == OK)
    {
      return NETDEV_TX_CONTINUE;
    }

  if (ret == -EBUSY)
    {
      /* Transient error -- re-queue to txq head for retry.  Head-insert
       * preserves packet ordering.  Returning the error breaks the TX
       * loop, and netdev_lower_txdone() drives the retry.
       *
       * Note: After netpkt_get(), dev->d_iob is already NULL.
       */

      ninfo("Transmit busy (%d), re-queue pkt\n", ret);
      iob_add_queue_head(pkt, &dev->d_txq);
      return ret;
    }

  nerr("ERROR: Transmit failed: %d, dropping pkt\n", ret);

  /* Permanent error -- drop the packet to avoid infinite retry.
   * netpkt_put() places pkt back into dev->d_iob so the caller can
   * release it.
   */

drop:
  NETDEV_TXERRORS(dev);
  netpkt_put(dev, pkt, NETPKT_TX);
  return NETDEV_TX_CONTINUE;
}

/****************************************************************************
 * Name: netdev_upper_tx
 *
 * Description:
 *   Do the actual transmission of packets, including pre-queued packets and
 *   packets from the network stack.
 *
 * Input Parameters:
 *   dev - Reference to the NuttX driver state structure
 *
 * Returned Value:
 *   Negated errno value - Error number that occurs.
 *   NETDEV_TX_CONTINUE  - Driver can send more, continue the poll.
 *
 * Assumptions:
 *   Called with the network locked.
 *
 ****************************************************************************/

static int netdev_upper_tx(FAR struct net_driver_s *dev)
{
  int ret;

  if (!IOB_QEMPTY(&dev->d_txq))
    {
      netdev_iob_replace_l2(dev, iob_remove_queue(&dev->d_txq));
      ret = netdev_upper_txpoll(dev);

      /* Release dev->d_iob if txpoll left it non-NULL.
       * This happens when txpoll drops an oversize packet via
       * netpkt_put() -- the txq path does not go through devif_poll
       * which would otherwise manage the iob lifecycle.
       * For success / transient-error, dev->d_iob is already NULL,
       * so this is a safe no-op.
       */

      netdev_iob_release(dev);
      return ret;
    }

  /* No more TX packets in queue, poll the net stack to get more packets */

  return devif_poll(dev, netdev_upper_txpoll);
}

/****************************************************************************
 * Name: netdev_upper_txavail_work
 *
 * Description:
 *   Perform an out-of-cycle tx poll on the worker thread.
 *
 * Input Parameters:
 *   upper - Reference to the upper half driver structure
 *
 * Assumptions:
 *   Called with the network locked.
 *
 ****************************************************************************/

static void netdev_upper_txavail_work(FAR struct netdev_upperhalf_s *upper)
{
  FAR struct net_driver_s *dev = &upper->lower->netdev;

  /* Ignore the notification if the interface is down */

  netdev_lock(dev);
  if (!upper->txing && !upper->ifdown)
    {
      DEBUGASSERT(dev->d_buf == NULL); /* Make sure: IOB only. */
      upper->txing = true;

      /* Clear the flag before the attempts, then run another round for
       * every completion that landed while we were transmitting.
       */

      (void)atomic_xchg(&upper->txdone, 0);

      do
        {
          while (netdev_upper_tx(dev) == NETDEV_TX_CONTINUE);
        }
      while (atomic_xchg(&upper->txdone, 0) != 0);

      upper->txing = false;
    }

  netdev_unlock(dev);
}

/****************************************************************************
 * Name: netdev_upper_queue_tx
 *
 * Description:
 *   Queue a TX packet to the upper half for sending later.
 *
 * Input Parameters:
 *   dev - Reference to the NuttX driver state structure
 *
 * Assumptions:
 *   Called with the network locked.
 *
 ****************************************************************************/

#if defined(CONFIG_NET_LOOPBACK) || defined(CONFIG_NET_ETHERNET) || \
    defined(CONFIG_DRIVERS_IEEE80211) || defined(CONFIG_NET_MBIM)
static void netdev_upper_queue_tx(FAR struct net_driver_s *dev)
{
  IOB_SET_OWNER(dev->d_iob, "%s txq", dev->d_ifname);
  iob_add_queue(dev->d_iob, &dev->d_txq);
  netdev_iob_clear(dev);
}
#endif

/****************************************************************************
 * Name: netdev_upper_vlan_dev
 *
 * Description:
 *   Get the VLAN device for the VID.
 *
 * Input Parameters:
 *   upper - Reference to the upper half driver structure
 *   vid   - VLAN ID
 *
 * Returned Value:
 *   Reference to the network device structure, or NULL if not found.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_VLAN
static FAR struct netdev_lowerhalf_s *
netdev_upper_vlan_dev(FAR struct netdev_upperhalf_s *upper, uint16_t vid)
{
  int i;

  for (i = 0; i < CONFIG_NET_VLAN_COUNT; i++)
    {
      if (upper->vlan[i].vid == vid)
        {
          return upper->vlan[i].dev;
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: netdev_upper_has_vlan
 *
 * Description:
 *   Return true if the device has at least one VLAN child attached.  The
 *   vlan[] table may be sparse (delete leaves holes without compaction), so
 *   the whole table must be scanned rather than only checking vlan[0].
 *
 ****************************************************************************/

static inline_function
bool netdev_upper_has_vlan(FAR struct netdev_upperhalf_s *upper)
{
  int i;

  for (i = 0; i < CONFIG_NET_VLAN_COUNT; i++)
    {
      if (upper->vlan[i].dev != NULL)
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Name: netdev_upper_vlan_foreach
 *
 * Description:
 *   Call the callback for each VLAN device.
 *
 * Input Parameters:
 *   upper - Reference to the upper half driver structure
 *   cb    - The callback function
 *
 ****************************************************************************/

static void
netdev_upper_vlan_foreach(FAR struct netdev_upperhalf_s *upper,
                          CODE void (*cb)(FAR struct netdev_lowerhalf_s *))
{
  int i;

  netdev_lock(&upper->lower->netdev);
  for (i = 0; i < CONFIG_NET_VLAN_COUNT; i++)
    {
      if (upper->vlan[i].dev)
        {
          cb(upper->vlan[i].dev);
        }
    }

  netdev_unlock(&upper->lower->netdev);
}

/****************************************************************************
 * Name: netdev_upper_vlan_dispatch
 *
 * Description:
 *   Dispatch the received packet to corresponding VLAN device if this is a
 *   VLAN tagged packet.
 *
 * Input Parameters:
 *   upper - Reference to the upper half driver structure
 *   pkt   - The received packet
 *
 * Returned Value:
 *   The VLAN device the packet was queued to, or NULL if it was not queued
 *   to any.  A NULL return leaves the packet owned by the caller, which has
 *   to dispose of it: feed it into the physical device's own RX path, or
 *   free it where that path is not reachable.  A frame for a VLAN device
 *   that is down or for an unknown VID is freed here, and NULL is returned
 *   with *dropped set.
 *
 *   Announcing the pending data with netdev_lower_rxready() is left to the
 *   caller, since netpoll cannot afford it.
 *
 ****************************************************************************/

static FAR struct netdev_lowerhalf_s *
netdev_upper_vlan_dispatch(FAR struct netdev_upperhalf_s *upper,
                           FAR netpkt_t *pkt, FAR bool *dropped)
{
  FAR struct netdev_lowerhalf_s *vlan;
  FAR struct netdev_lowerhalf_s *lower = upper->lower;
  FAR struct netdev_upperhalf_s *vupper;
  FAR struct eth_8021qhdr_s *vlan_hdr;
  FAR struct eth_hdr_s *eth_hdr;
  uint16_t vid;

  *dropped = false;

  if (lower->netdev.d_lltype != NET_LL_ETHERNET)
    {
      return NULL;
    }

  /* Check if this is an 802.1Q VLAN tagged packet */

  eth_hdr = (FAR struct eth_hdr_s *)netpkt_getdata(lower, pkt);
  if (eth_hdr->type != HTONS(ETHERTYPE_VLAN))
    {
      return NULL;
    }

  vlan_hdr = (FAR struct eth_8021qhdr_s *)netpkt_getdata(lower, pkt);
  vid = NTOHS(vlan_hdr->tci) & VLAN_VID_MASK;
  vlan = netdev_upper_vlan_dev(upper, vid);
  vupper = vlan != NULL ? vlan->netdev.d_private : NULL;
  if (vupper != NULL && vupper->ifdown)
    {
      /* The VLAN device is down: drop the frame, as its worker does not
       * take it from the queue of the VLAN device.
       */

      netpkt_free(lower, pkt, NETPKT_RX);
      NETDEV_RXDROPPED(&vlan->netdev);
      *dropped = true;
      return NULL;
    }
  else if (vlan == NULL)
    {
      nerr("ERROR: Dropped, unknown vlan id: %d\n", vid);
      netpkt_free(lower, pkt, NETPKT_RX);
      NETDEV_RXDROPPED(&lower->netdev);
      *dropped = true;
      return NULL;
    }

  vlan_dispatch(vlan, pkt);
  return vlan;
}
#endif

/****************************************************************************
 * Name: eth_input
 *
 * Description:
 *   Handle L2 packet input.
 *
 * Input Parameters:
 *   dev - Reference to the NuttX network driver state structure
 *
 * Assumptions:
 *   Called with the network locked.
 *
 ****************************************************************************/

#if defined(CONFIG_NET_LOOPBACK) || defined(CONFIG_NET_ETHERNET) || \
    defined(CONFIG_DRIVERS_IEEE80211)
static void eth_input(FAR struct net_driver_s *dev)
{
  FAR struct eth_hdr_s *eth_hdr = (FAR struct eth_hdr_s *)NETLLBUF;

  /* We only accept IP packets of the configured type and ARP packets */

#ifdef CONFIG_NET_IPv4
  if (eth_hdr->type == HTONS(ETHTYPE_IP))
    {
      ninfo("IPv4 frame\n");
      NETDEV_RXIPV4(dev);

      /* Receive an IPv4 packet from the network device */

      ipv4_input(dev);
    }
  else
#endif
#ifdef CONFIG_NET_IPv6
  if (eth_hdr->type == HTONS(ETHTYPE_IP6))
    {
      ninfo("IPv6 frame\n");
      NETDEV_RXIPV6(dev);

      /* Give the IPv6 packet to the network layer */

      ipv6_input(dev);
    }
  else
#endif
#ifdef CONFIG_NET_ARP
  if (eth_hdr->type == HTONS(ETHTYPE_ARP))
    {
      ninfo("ARP frame\n");
      NETDEV_RXARP(dev);

      /* Handle ARP packet */

      arp_input(dev);
    }
  else
#endif
#ifdef CONFIG_NET_CANFORWARD_IEEE1722ACF
  if (eth_hdr->type == HTONS(ETHTYPE_AVBTP))
    {
      ninfo("avtp frame\n");

      uint8_t subtype = *(FAR uint8_t *)IOB_DATA(dev->d_iob);

      if (subtype == IEEE1722_SUBTYPE_TSCF ||
          subtype == IEEE1722_SUBTYPE_NTSCF)
        {
          /* Handle AVTP ACF packet */

          ieee1722acf_input(dev, subtype);
        }
      else
        {
          /* Drop non-ACF AVTP packets for now, reserved
           * for future implementation of other AVTP subtypes.
           */

          ninfo("INFO: Dropped, not AVTP ACF: %02x\n", subtype);
          NETDEV_RXDROPPED(dev);
          dev->d_len = 0;
          netdev_iob_release(dev);
          return;
        }
    }
  else
#endif
    {
      ninfo("INFO: Dropped, Unknown type: %04x\n", eth_hdr->type);
      NETDEV_RXDROPPED(dev);
      dev->d_len = 0;
      netdev_iob_release(dev);
    }

  /* If the above function invocation resulted in data
   * that should be sent out on the network,
   * the field d_len will set to a value > 0.
   */

  if (dev->d_len > 0)
    {
      /* And queue the packet for sending later.
       * Note: RX is tried before TX, so we don't need to call txavail here.
       */

      netdev_upper_queue_tx(dev);
    }
}
#endif

/****************************************************************************
 * Name: ip_input
 *
 * Description:
 *   Handle L3 packet input.
 *
 * Input Parameters:
 *   dev - Reference to the NuttX network driver state structure
 *
 * Assumptions:
 *   Called with the network locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_MBIM
static void ip_input(FAR struct net_driver_s *dev)
{
  /* We only accept IP packets of the configured type */

#ifdef CONFIG_NET_IPv4
  if ((IPv4BUF->vhl & IP_VERSION_MASK) == IPv4_VERSION)
    {
      ninfo("IPv4 frame\n");
      NETDEV_RXIPV4(dev);

      /* Receive an IPv4 packet from the network device */

      ipv4_input(dev);
    }
  else
#endif
#ifdef CONFIG_NET_IPv6
  if ((IPv6BUF->vtc & IP_VERSION_MASK) == IPv6_VERSION)
    {
      ninfo("IPv6 frame\n");
      NETDEV_RXIPV6(dev);

      /* Give the IPv6 packet to the network layer */

      ipv6_input(dev);
    }
  else
#endif
    {
      ninfo("INFO: Dropped, Unknown type\n");
      NETDEV_RXDROPPED(dev);
      dev->d_len = 0;
    }

  /* If the above function invocation resulted in data
   * that should be sent out on the network,
   * the field d_len will set to a value > 0.
   */

  if (dev->d_len > 0)
    {
      /* And queue the packet for sending later.
       * Note: RX is tried before TX, so we don't need to call txavail here.
       */

      netdev_upper_queue_tx(dev);
    }
}
#endif

/****************************************************************************
 * Name: netdev_upper_input
 *
 * Description:
 *   Handle a received packet, which is in dev->d_iob: drop it when the
 *   interface is down, feed the packet tap, then give it to the bridge when
 *   the device is a bridge port, or to the protocol of the link layer
 *   otherwise.
 *
 * Input Parameters:
 *   dev - Reference to the NuttX network driver state structure
 *
 * Assumptions:
 *   Called with the network device locked.
 *
 ****************************************************************************/

static void netdev_upper_input(FAR struct net_driver_s *dev)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;

  if (upper->ifdown)
    {
      /* Interface down, drop frame */

      NETDEV_RXDROPPED(dev);
      netdev_iob_release(dev);
      nerr("ERROR: Dropped frame due to lower dev not up\n");
      return;
    }

  NETDEV_RXPACKETS(dev);

#ifdef CONFIG_NET_PKT
  /* When packet sockets are enabled, feed the frame into the tap */

  pkt_input(dev);
#endif

#ifdef CONFIG_NET_BRIDGE
  /* The packets of a bridge port belong to the bridge */

  if (upper->bridge != NULL)
    {
      FAR netpkt_t *pkt = dev->d_iob;

      netdev_iob_clear(dev);
      bridge_input(upper->bridge, pkt);
      return;
    }
#endif

  switch (dev->d_lltype)
    {
#ifdef CONFIG_NET_LOOPBACK
      case NET_LL_LOOPBACK:
#endif
#ifdef CONFIG_NET_ETHERNET
      case NET_LL_ETHERNET:
#endif
#ifdef CONFIG_DRIVERS_IEEE80211
      case NET_LL_IEEE80211:
#endif
#if defined(CONFIG_NET_LOOPBACK) || defined(CONFIG_NET_ETHERNET) || \
    defined(CONFIG_DRIVERS_IEEE80211)
        eth_input(dev);
        break;
#endif
#ifdef CONFIG_NET_MBIM
      case NET_LL_MBIM:
        ip_input(dev);
        break;
#endif
#ifdef CONFIG_NET_CAN
      case NET_LL_CAN:
        ninfo("CAN frame");
        can_input(dev);
        break;
#endif
      default:
        nerr("Unknown link type %d\n", dev->d_lltype);
        break;
    }
}

/****************************************************************************
 * Function: netdev_upper_rxpoll_work
 *
 * Description:
 *   Try to receive packets from device and pass packets into IP
 *   stack and send packets which is from IP stack if necessary.
 *
 * Input Parameters:
 *   upper - Reference to the upper half driver structure
 *
 * Assumptions:
 *   Called without the network device locked.  The lock is taken around
 *   each non-VLAN frame while it is handed to the network stack.
 *
 ****************************************************************************/

static void netdev_upper_rxpoll_work(FAR struct netdev_upperhalf_s *upper)
{
  FAR struct netdev_lowerhalf_s *lower = upper->lower;
  FAR struct net_driver_s       *dev   = &lower->netdev;
  FAR netpkt_t                  *pkt;
#if defined(CONFIG_NET_VLAN) && defined(CONFIG_NET_ETHERNET)
  FAR struct netdev_lowerhalf_s *vlan;
  bool                           dropped;
#endif

  /* Loop while receive() successfully retrieves valid Ethernet frames.
   * Stop when the device is down (upper->ifdown).
   */

  while (!upper->ifdown && (pkt = lower->ops->receive(lower)) != NULL)
    {
#if defined(CONFIG_NET_VLAN) && defined(CONFIG_NET_ETHERNET)
      /* If this is a VLAN tagged frame, dispatch it to the VLAN device's
       * own RX queue without taking the real device lock, then let the
       * VLAN device run its own RX poll.  This keeps VLAN RX off the real
       * device lock for better real-time behavior.
       */

      vlan = netdev_upper_vlan_dispatch(upper, pkt, &dropped);
      if (vlan != NULL)
        {
          netdev_lower_rxready(vlan);
          continue;
        }
      else if (dropped)
        {
          continue;
        }
#endif

      /* netdev_upper_input() requires the device lock, and the TX path
       * takes it too, so both sides must hold it to not race on d_iob.
       */

      netdev_lock(dev);
      netpkt_put(dev, pkt, NETPKT_RX);
      netdev_upper_input(dev);
      netdev_unlock(dev);
    }
}

/****************************************************************************
 * Name: netdev_upper_work
 *
 * Description:
 *   Perform an out-of-cycle poll on a dedicated thread or the worker thread.
 *
 * Input Parameters:
 *   arg - Reference to the upper half driver structure (cast to void *)
 *
 ****************************************************************************/

static void netdev_upper_work(FAR void *arg)
{
  FAR struct netdev_upperhalf_s *upper = arg;

#ifdef CONFIG_NET_VLAN
  netdev_upper_vlan_foreach(upper, netdev_lower_txdone);
#endif

  /* RX path may release driver-side resources, so do RX first. */

  netdev_upper_rxpoll_work(upper);
  netdev_upper_txavail_work(upper);
}

/****************************************************************************
 * Name: netdev_upper_loop
 *
 * Description:
 *   The loop for dedicated thread.
 *
 ****************************************************************************/

static int netdev_upper_loop(int argc, FAR char *argv[])
{
  FAR struct netdev_upperhalf_s *upper =
    (FAR struct netdev_upperhalf_s *)((uintptr_t)strtoul(argv[1], NULL, 16));
  int cpu = atoi(argv[2]);
  FAR struct netdev_thread_s *t = &upper->thread[cpu];

  if (upper->lower->rxtype == NETDEV_RX_THREAD_RSS)
    {
      cpu_set_t cpuset;

      CPU_ZERO(&cpuset);
      CPU_SET(cpu, &cpuset);
      sched_setaffinity(t->tid, sizeof(cpu_set_t), &cpuset);
    }

  while (nxsem_wait(&t->sem) == OK && t->tid != INVALID_PROCESS_ID)
    {
      netdev_upper_work(upper);
    }

  nwarn("WARNING: Netdev work thread quitting.");
  nxsem_post(&t->sem_exit);
  return 0;
}

/****************************************************************************
 * Name: netdev_upper_queue_work
 *
 * Description:
 *   Called when there is any work to do.
 *
 * Input Parameters:
 *   dev - Reference to the NuttX driver state structure
 *
 ****************************************************************************/

static inline void netdev_upper_queue_work(FAR struct net_driver_s *dev)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;
  int cpu = 0;

  switch (upper->lower->rxtype)
    {
      case NETDEV_RX_WORK:
        {
          FAR struct work_s *work = upper->work;

          if (work_available(work))
            {
              /* Schedule to serialize the poll on the worker thread. */

              work_queue(upper->lower->priority, work, netdev_upper_work,
                         upper, 0);
            }
        }
        break;
      case NETDEV_RX_THREAD_RSS:
        cpu = this_cpu();
      case NETDEV_RX_THREAD:
        {
          FAR struct netdev_thread_s *t = &upper->thread[cpu];
          int semcount;

          if (nxsem_get_value(&t->sem, &semcount) == OK && semcount <= 0)
            {
              nxsem_post(&t->sem);
            }
        }
        break;
    }
}

/****************************************************************************
 * Name: netdev_upper_txavail
 *
 * Description:
 *   Called when new TX data is available.
 *
 * Input Parameters:
 *   dev - Reference to the NuttX driver state structure
 *
 ****************************************************************************/

static int netdev_upper_txavail(FAR struct net_driver_s *dev)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;

  if (upper->lower->rxtype == NETDEV_RX_DIRECT)
    {
      netdev_upper_txavail_work(upper);
    }
  else if (nxrmutex_trylock(&dev->d_lock) >= 0)
    {
      /* Lock free or held by us: transmit now so txq can't overflow.
       * Drop the extra reference of the recursive lock.
       */

      netdev_upper_txavail_work(upper);
      nxrmutex_unlock(&dev->d_lock);
    }
  else
    {
      /* Locked by another thread: don't wait (ABBA when forwarding) */

      netdev_upper_queue_work(dev);
    }

  return OK;
}

/****************************************************************************
 * Name: netdev_upper_iobnext
 *
 * Description:
 *   Per-chain continuation allocator (the iob_s io_alloc callback) installed
 *   on the buffers produced by netdev_upper_alloc().  Adapts the io_alloc
 *   signature to d_alloc so the generic IOB data operations (iob_copyin,
 *   iob_clone_partial, iob_update_pktlen) can grow a driver-owned chain from
 *   the same source without any knowledge of the network device.
 *
 ****************************************************************************/

#if CONFIG_IOB_EXTRA_HEADS > 0
static FAR struct iob_s *netdev_upper_iobnext(FAR void *arg, uint16_t size,
                                              bool throttled,
                                              unsigned int timeout)
{
  FAR struct net_driver_s *dev = arg;

  return dev->d_alloc(dev, size, throttled, timeout);
}
#endif

/****************************************************************************
 * Name: netdev_upper_alloc
 *
 * Description:
 *   Driver-supplied IOB allocator (the d_alloc callback).  Delegates to the
 *   lower-half's ioballoc operation so the lower half can supply its own
 *   (e.g. DMA-capable / zero-copy) TX buffer.
 *
 *   As the allocator it also wires the buffer for chain continuation, unless
 *   the lower half already registered its own allocator and context.
 *
 * Input Parameters:
 *   dev       - Reference to the NuttX driver state structure
 *   size      - Requested total buffer capacity in bytes, including the
 *               L2 guard. 0 means "default single IOB (CONFIG_IOB_BUFSIZE)".
 *   throttled - Draw from the throttled reserve when true.
 *   timeout   - Allocation timeout in milliseconds (0 = no wait,
 *               UINT_MAX = wait forever).
 *
 * Returned Value:
 *   A prepared TX IOB on success, or NULL on failure.
 *
 ****************************************************************************/

#if CONFIG_IOB_EXTRA_HEADS > 0
static FAR struct iob_s *
netdev_upper_alloc(FAR struct net_driver_s *dev, uint16_t size,
                   bool throttled, unsigned int timeout)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;
  FAR struct iob_s *iob;

  /* Delegate to the lower-half supplied allocator. */

  iob = upper->lower->ops->alloc(upper->lower, 0, size, throttled, timeout);
  if (iob != NULL && iob->io_alloc == NULL)
    {
      /* The lower half did not register an allocator of its own, so let the
       * chain keep growing through this callback.
       */

      iob->io_alloc = netdev_upper_iobnext;
      iob->io_arg   = dev;
    }

  return iob;
}
#endif

/****************************************************************************
 * Name: netdev_upper_ethtool_ioctl
 *
 * Description:
 *   Handle upper layer ethtool IOCTL commands for a network device.
 *   This function processes ethtool-related IOCTL requests that are handled
 *   at the upper network layer, interacting with the specified network
 *   device.
 *
 * Input Parameters:
 *   dev - Pointer to the network driver structure (struct net_driver_s)
 *         representing the network device to operate on.
 *   arg - IOCTL command argument. The specific type and interpretation
 *         depend on the ethtool command being processed (e.g., may point to
 *         an struct ethtool_cmd or other ethtool-related data structure).
 *
 * Returned Value:
 *   On success, returns 0.
 *   On failure, returns a negative error code.
 ****************************************************************************/

#ifdef CONFIG_NETDEV_ETHTOOL_IOCTL
static int netdev_upper_ethtool_ioctl(FAR struct net_driver_s *dev,
                                      unsigned long arg)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;
  FAR struct netdev_lowerhalf_s *lower = upper->lower;
  uint32_t cmd = *(FAR const uint32_t *)arg;
  int ret = -EOPNOTSUPP;

  switch (cmd)
    {
      case ETHTOOL_GCHANNELS:
        if (lower->eth_ops->get_channels)
          {
            ret = lower->eth_ops->get_channels(lower,
                                  (FAR struct ethtool_chns *)arg);
          }
        break;

      case ETHTOOL_SCHANNELS:
        if (lower->eth_ops->set_channels)
          {
            ret = lower->eth_ops->set_channels(lower,
                                  (FAR struct ethtool_chns *)arg);
          }
        break;

      case ETHTOOL_GCHANNELS2:
        if (lower->eth_ops->get_channels2)
          {
            ret = lower->eth_ops->get_channels2(lower,
                                  (FAR struct ethtool_chns2 *)arg);
          }
        break;

      case ETHTOOL_SCHANNELS2:
        if (lower->eth_ops->set_channels2)
          {
            ret = lower->eth_ops->set_channels2(lower,
                                  (FAR struct ethtool_chns2 *)arg);
          }
        break;

      case ETHTOOL_GSSET_INFO:
        if (lower->eth_ops->get_sset_count)
          {
            FAR struct ethtool_sset_info *info =
                                  (FAR struct ethtool_sset_info *)arg;
            uint64_t mask = info->sset_mask;
            int i;
            int n = 0;
            int rc;

            info->sset_mask = 0;
            for (i = 0; mask != 0; i++, mask >>= 1)
              {
                if (!(mask & 1))
                  {
                    continue;
                  }

                rc = lower->eth_ops->get_sset_count(lower, i);
                if (rc >= 0)
                  {
                    info->sset_mask |= ((uint64_t)1 << i);
                    info->data[n++] = rc;
                  }
              }

            ret = 0;
          }
        break;

      case ETHTOOL_GSTRINGS:
        if (lower->eth_ops->get_strings)
          {
            ret = lower->eth_ops->get_strings(lower,
                                  (FAR struct ethtool_gstrings *)arg);
          }
        break;

      case ETHTOOL_GSTATS:
        if (lower->eth_ops->get_ethtool_stats)
          {
            ret = lower->eth_ops->get_ethtool_stats(lower,
                                  (FAR struct ethtool_stats *)arg);
          }
        break;

      default:
        ret = -ENOTTY;
        nerr("ERROR: No such cmd in ethtool opt!");
        break;
    }

  return ret;
}
#endif

/****************************************************************************
 * Name: netdev_upper_wireless_ioctl
 *
 * Description:
 *   Support for wireless handlers in ioctl.
 *
 ****************************************************************************/

#ifdef CONFIG_NETDEV_WIRELESS_HANDLER
int netdev_upper_wireless_ioctl(FAR struct netdev_lowerhalf_s *lower,
                                int cmd, unsigned long arg)
{
  int ret = -ENOTTY; /* Default to ENOTTY to indicate not serving. */
  FAR struct iwreq *iwr = (FAR struct iwreq *)arg;
  FAR const struct wireless_ops_s *ops = lower->iw_ops;
  struct ether_addr zero;

  /* Decode and dispatch the driver-specific IOCTL command */

  switch (cmd)
    {
      case SIOCSIWENCODEEXT: /* Set encoding token & mode */
        if (ops->passwd)
          {
            ret = ops->passwd(lower, iwr, true);
          }
        break;

      case SIOCGIWENCODEEXT: /* Get encoding token & mode */
        if (ops->passwd)
          {
            ret = ops->passwd(lower, iwr, false);
          }
        break;

      case SIOCSIWESSID: /* Set ESSID */
        if (ops->essid)
          {
            if ((iwr->u.essid.flags == IW_ESSID_ON) ||
                (iwr->u.essid.flags == IW_ESSID_DELAY_ON))
              {
                ret = ops->essid(lower, iwr, true);
                if (ret < 0)
                  {
                    break;
                  }

                if (iwr->u.essid.flags == IW_ESSID_ON)
                  {
                    ret = ops->connect(lower);
                    if (ret < 0)
                      {
                        nerr("ERROR: Failed to connect\n");
                        break;
                      }
                  }
              }
            else
              {
                ret = ops->disconnect(lower);
                if (ret < 0)
                  {
                    nerr("ERROR: Failed to disconnect\n");
                    break;
                  }
              }
          }
        break;

      case SIOCGIWESSID: /* Get ESSID */
        if (ops->essid)
          {
            ret = ops->essid(lower, iwr, false);
          }
        break;

      case SIOCSIWAP: /* Set access point MAC addresses */
        if (ops->bssid)
          {
            memset(&zero, 0, sizeof(zero));
            if (memcmp(iwr->u.ap_addr.sa_data, &zero, sizeof(zero)) != 0)
              {
                ret = ops->bssid(lower, iwr, true);
                if (ret < 0)
                  {
                    nerr("ERROR: Failed to set BSSID\n");
                    break;
                  }

                ret = ops->connect(lower);
                if (ret < 0)
                  {
                    nerr("ERROR: Failed to connect\n");
                    break;
                  }
              }
            else
              {
                ret = ops->disconnect(lower);
                if (ret < 0)
                  {
                    nerr("ERROR: Failed to disconnect\n");
                    break;
                  }
              }
          }
        break;

      case SIOCGIWAP: /* Get access point MAC addresses */
        if (ops->bssid)
          {
            ret = ops->bssid(lower, iwr, false);
          }
        break;

      case SIOCSIWSCAN: /* Trigger scanning */
        if (ops->scan)
          {
            ret = ops->scan(lower, iwr, true);
          }
        break;

      case SIOCGIWSCAN: /* Get scanning results */
        if (ops->scan)
          {
            ret = ops->scan(lower, iwr, false);
          }
        break;

      case SIOCSIWCOUNTRY: /* Set country code */
        if (ops->country)
          {
            ret = ops->country(lower, iwr, true);
          }
        break;

      case SIOCGIWCOUNTRY: /* Get country code */
        if (ops->country)
          {
            ret = ops->country(lower, iwr, false);
          }
        break;

      case SIOCSIWSENS: /* Set sensitivity (dBm) */
        if (ops->sensitivity)
          {
            ret = ops->sensitivity(lower, iwr, true);
          }
        break;

      case SIOCGIWSENS: /* Get sensitivity (dBm) */
        if (ops->sensitivity)
          {
            ret = ops->sensitivity(lower, iwr, false);
          }
        break;

      case SIOCSIWMODE: /* Set operation mode */
        if (ops->mode)
          {
            ret = ops->mode(lower, iwr, true);
          }
        break;

      case SIOCGIWMODE: /* Get operation mode */
        if (ops->mode)
          {
            ret = ops->mode(lower, iwr, false);
          }
        break;

      case SIOCSIWAUTH: /* Set authentication mode params */
        if (ops->auth)
          {
            ret = ops->auth(lower, iwr, true);
          }
        break;

      case SIOCGIWAUTH: /* Get authentication mode params */
        if (ops->auth)
          {
            ret = ops->auth(lower, iwr, false);
          }
        break;

      case SIOCSIWFREQ: /* Set channel/frequency (MHz) */
        if (ops->freq)
          {
            ret = ops->freq(lower, iwr, true);
          }
        break;

      case SIOCGIWFREQ: /* Get channel/frequency (MHz) */
        if (ops->freq)
          {
            ret = ops->freq(lower, iwr, false);
          }
        break;

      case SIOCSIWRATE: /* Set default bit rate (Mbps) */
        if (ops->bitrate)
          {
            ret = ops->bitrate(lower, iwr, true);
          }
        break;

      case SIOCGIWRATE: /* Get default bit rate (Mbps) */
        if (ops->bitrate)
          {
            ret = ops->bitrate(lower, iwr, false);
          }
        break;

      case SIOCSIWTXPOW: /* Set transmit power (dBm) */
        if (ops->txpower)
          {
            ret = ops->txpower(lower, iwr, true);
          }
        break;

      case SIOCGIWTXPOW: /* Get transmit power (dBm) */
        if (ops->txpower)
          {
            ret = ops->txpower(lower, iwr, false);
          }
        break;

      case SIOCGIWRANGE: /* Get range of parameters */
        if (ops->range)
          {
            ret = ops->range(lower, iwr);
          }
        break;

      default:
        nerr("ERROR: Unrecognized IOCTL command: %d\n", cmd);
        break;
    }

  return ret;
}
#endif  /* CONFIG_NETDEV_WIRELESS_HANDLER */

/****************************************************************************
 * Name: netdev_upper_vlan_ioctl
 *
 * Description:
 *   Support for VLAN handlers in ioctl.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_VLAN
int netdev_upper_vlan_ioctl(FAR struct netdev_lowerhalf_s *lower,
                            int cmd, unsigned long arg)
{
  FAR struct vlan_ioctl_args *args =
                                (FAR struct vlan_ioctl_args *)(uintptr_t)arg;

  if (cmd != SIOCSIFVLAN && cmd != SIOCGIFVLAN)
    {
      return -ENOTTY;
    }

  switch (args->cmd)
    {
      case ADD_VLAN_CMD:
        return vlan_register(lower, args->u.VID, args->vlan_qos,
                             args->rx_type, args->rx_priority);

      case DEL_VLAN_CMD:
        vlan_unregister(lower);
        return OK;
    }

  return -ENOSYS;
}
#endif /* CONFIG_NET_VLAN */

/****************************************************************************
 * Name: netdev_upper_exit_thread
 *
 * Description:
 *   Exit the dedicated thread
 *
 ****************************************************************************/

static void netdev_upper_exit_thread(FAR struct netdev_upperhalf_s *upper)
{
  int cpu = 1;

  switch (upper->lower->rxtype)
    {
      case NETDEV_RX_THREAD_RSS:
        cpu = CPU_SETSIZE;
      case NETDEV_RX_THREAD:
        while (--cpu >= 0)
          {
            FAR struct netdev_thread_s *t = &upper->thread[cpu];

            if (t->tid >= 0)
              {
                int ret;

                /* Try to tear down the dedicated thread for work.  Wait
                 * until it has ended: it can still be in receive().  The
                 * wait is short, as the thread needs only t->sem and the
                 * device lock, which the caller does not hold
                 * (netdev_upper_stop_worker()).
                 */

                t->tid = INVALID_PROCESS_ID;
                nxsem_post(&t->sem);
                ret = nxsem_wait_uninterruptible(&t->sem_exit);
                if (ret < 0)
                  {
                    /* Only -ECANCELED/-EINVAL can land here.  The thread
                     * may still be running, so report it rather than
                     * silently proceeding to tear down its resources.
                     */

                    nerr("ERROR: Wait for thread %d exit failed: %d\n",
                         cpu, ret);
                  }
              }
          }
        break;
    }
}

/****************************************************************************
 * Name: netdev_upper_stop_worker
 *
 * Description:
 *   Stop the worker (the work or the dedicated threads) and wait until no
 *   callback of it runs.  From now on the worker does no receive() and no
 *   transmit, also when it runs again later, until netdev_upper_ifup()
 *   clears upper->ifdown.
 *
 *   The worker takes the device lock (netdev_upper_rxpoll_work() and
 *   netdev_upper_txavail_work()), and the caller can hold it (SIOCSIFFLAGS
 *   holds it in netdev_ifr_ioctl()).  So wait for the worker without the
 *   lock, else neither can continue.  The lock is taken again before the
 *   return.
 *
 ****************************************************************************/

static void netdev_upper_stop_worker(FAR struct netdev_upperhalf_s *upper)
{
  FAR struct net_driver_s *dev = &upper->lower->netdev;
  unsigned int count;
  int ret;

  upper->ifdown = true;
  netdev_breaklock(dev, &count);

  switch (upper->lower->rxtype)
    {
      case NETDEV_RX_WORK:
        work_cancel_sync(upper->lower->priority, upper->work);
        break;
      case NETDEV_RX_THREAD:
      case NETDEV_RX_THREAD_RSS:
        netdev_upper_exit_thread(upper);
        break;
    }

  /* Take d_lock again, also when a signal ends the wait for it: the
   * caller holds it as before (the lower ifdown() runs under it, and the
   * caller unlocks it).
   */

  do
    {
      ret = netdev_restorelock(dev, count);
    }
  while (ret == -EINTR);

  DEBUGASSERT(ret >= 0);
}

/****************************************************************************
 * Name: netdev_upper_start_thread
 *
 * Description:
 *   Start the dedicated threads of a NETDEV_RX_THREAD or
 *   NETDEV_RX_THREAD_RSS device.  Nothing to do for the other types.
 *
 ****************************************************************************/

static int netdev_upper_start_thread(FAR struct netdev_upperhalf_s *upper)
{
  FAR struct net_driver_s *dev = &upper->lower->netdev;
  int cpu = 1;

  switch (upper->lower->rxtype)
    {
      case NETDEV_RX_THREAD_RSS:
        cpu = CPU_SETSIZE;
      case NETDEV_RX_THREAD:

        /* Try to bring up a dedicated thread for work. */

        while (--cpu >= 0)
          {
            FAR struct netdev_thread_s *t = &upper->thread[cpu];
            FAR char *argv[3];
            char      arg1[32];
            char      arg2[32];
            char      name[32];

            snprintf(arg1, sizeof(arg1), "%p", upper);
            argv[0] = arg1;

            snprintf(arg2, sizeof(arg2), "%d", cpu);
            argv[1] = arg2;
            argv[2] = NULL;

            snprintf(name, sizeof(name), NETDEV_THREAD_NAME_FMT,
                     dev->d_ifname);

            t->tid = kthread_create(name, upper->lower->priority,
                                    CONFIG_DEFAULT_TASK_STACKSIZE,
                                    netdev_upper_loop, argv);
            if (t->tid < 0)
              {
                int ret = t->tid;

                netdev_upper_stop_worker(upper);
                return ret;
              }
          }
        break;
    }

  return OK;
}

/****************************************************************************
 * Name: netdev_upper_ifup/ifdown/addmac/rmmac/ioctl
 *
 * Description:
 *   Called by net stack and relayed to lower half driver.
 *
 ****************************************************************************/

static int netdev_upper_ifup(FAR struct net_driver_s *dev)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;
  int ret;

  ret = netdev_upper_start_thread(upper);
  if (ret < 0)
    {
      return ret;
    }

  ret = -ENOSYS;
  if (upper->lower->ops->ifup)
    {
      ret = upper->lower->ops->ifup(upper->lower);
    }

  if (ret < 0)
    {
      /* The device stays down: stop the threads that started above */

      netdev_upper_stop_worker(upper);
      return ret;
    }

  /* The worker may touch the lower half only now that it is up.  A work
   * that was queued meanwhile returned without it: queue it again.
   */

  upper->ifdown = false;
  netdev_upper_queue_work(dev);

#if defined(CONFIG_DRIVERS_NOTENET) || defined(CONFIG_SYSLOG_NETDEV) || \
    defined(CONFIG_GDBSTUB_NETDEV)
  /* Bind the netdev drivers.  The interface is already up, so a failure
   * here must not fail ifup.
   */

  if (netdev_drivers_init(upper->lower) < 0)
    {
      nwarn("WARNING: failed to bind netdev drivers to %s\n",
            dev->d_ifname);
    }
#endif

  return ret;
}

static int netdev_upper_ifdown(FAR struct net_driver_s *dev)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;
  int ret = -ENOSYS;

  /* Another thread takes the device down now and waits for the worker.
   * IFF_UP stays set until netdev_ifdown() clears it after this function,
   * so netdev_ifup() does not start while the device lock is free.
   */

  if (upper->ifdown)
    {
      return -EBUSY;
    }

  netdev_upper_stop_worker(upper);

  /* Drain the TX queue before tearing down the interface. */

  iob_free_queue(&dev->d_txq);
  atomic_set(&upper->txdone, 0);

  if (upper->lower->ops->ifdown)
    {
      ret = upper->lower->ops->ifdown(upper->lower);
    }

  if (ret != OK)
    {
      /* The device stays up: start the worker again.  When this fails,
       * netdev_upper_start_thread() stops the threads again, and the
       * device stays up without them.
       */

      if (netdev_upper_start_thread(upper) < 0)
        {
          nerr("ERROR: no worker thread for %s\n", dev->d_ifname);
        }

      upper->ifdown = false;
      netdev_upper_queue_work(dev);
    }

  return ret;
}

#ifdef CONFIG_NET_MCASTGROUP
static int netdev_upper_addmac(FAR struct net_driver_s *dev,
                               FAR const uint8_t *mac)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;

  if (upper->lower->ops->addmac)
    {
      return upper->lower->ops->addmac(upper->lower, mac);
    }

  return -ENOSYS;
}
#endif

#ifdef CONFIG_NET_MCASTGROUP
static int netdev_upper_rmmac(FAR struct net_driver_s *dev,
                              FAR const uint8_t *mac)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;

  if (upper->lower->ops->rmmac)
    {
      return upper->lower->ops->rmmac(upper->lower, mac);
    }

  return -ENOSYS;
}
#endif

#ifdef CONFIG_NETDEV_IOCTL
static int netdev_upper_ioctl(FAR struct net_driver_s *dev, int cmd,
                              unsigned long arg)
{
  FAR struct netdev_upperhalf_s *upper = dev->d_private;
  FAR struct netdev_lowerhalf_s *lower = upper->lower;
  int ret = -ENOTTY;

#ifdef CONFIG_NET_PHYLIB
  if (lower->phydev != NULL)
    {
      ret = phy_ioctl(lower->phydev, cmd, arg);
      if (ret != -ENOTTY)
        {
          return ret;
        }
    }
#endif

#ifdef CONFIG_NETDEV_ETHTOOL_IOCTL
  if (cmd == SIOCETHTOOL && lower->eth_ops)
    {
      ret = netdev_upper_ethtool_ioctl(dev, arg);
      if (ret != -ENOTTY)
        {
          return ret;
        }
    }
#endif

#ifdef CONFIG_NETDEV_WIRELESS_HANDLER
  if (lower->iw_ops)
    {
      ret = netdev_upper_wireless_ioctl(lower, cmd, arg);
      if (ret != -ENOTTY)
        {
          return ret;
        }
    }
#endif

#ifdef CONFIG_NET_VLAN
  ret = netdev_upper_vlan_ioctl(lower, cmd, arg);
  if (ret != -ENOTTY)
    {
      return ret;
    }
#endif

  if (lower->ops->ioctl)
    {
      return lower->ops->ioctl(lower, cmd, arg);
    }

  return ret;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_lower_register
 *
 * Description:
 *   Register a network device driver and assign a name to it so that it can
 *   be found in subsequent network ioctl operations on the device.
 *
 * Input Parameters:
 *   dev    - The lower half device driver structure to be registered.
 *   lltype - Link level protocol used by the driver (Ethernet, SLIP, TUN,
 *            ...
 *
 * Returned Value:
 *   0:Success; negated errno on failure.
 *
 ****************************************************************************/

int netdev_lower_register(FAR struct netdev_lowerhalf_s *dev,
                          enum net_lltype_e lltype)
{
  FAR struct netdev_upperhalf_s *upper;
  size_t extra_size;
  int cpu = 0;
  int ret;

  if (dev == NULL || dev->ops == NULL ||
      dev->ops->transmit == NULL || dev->ops->receive == NULL)
    {
      nerr("ERROR: Invalid lower half device\n");
      return -EINVAL;
    }

  switch (dev->rxtype)
    {
      case NETDEV_RX_WORK:
        extra_size = sizeof(struct work_s);
        break;
      case NETDEV_RX_DIRECT:
        extra_size = 0; /* No extra size needed for direct mode */
        break;
      case NETDEV_RX_THREAD:
        extra_size = sizeof(struct netdev_thread_s);
        cpu = 1;
        break;
      case NETDEV_RX_THREAD_RSS:
        extra_size = sizeof(struct netdev_thread_s) * CPU_SETSIZE;
        cpu = CPU_SETSIZE;
        break;
      default:
        nerr("ERROR: Unrecognized device rxtype: %d\n", dev->rxtype);
        return -EINVAL;
    }

  upper = kmm_zalloc(sizeof(struct netdev_upperhalf_s) + extra_size);
  if (upper == NULL)
    {
      nerr("ERROR: Allocation failed\n");
      return -ENOMEM;
    }

  upper->lower = dev;
  dev->netdev.d_private = upper;

  upper->txing  = false;
  upper->ifdown = true;

  dev->netdev.d_ifup    = netdev_upper_ifup;
  dev->netdev.d_ifdown  = netdev_upper_ifdown;
  dev->netdev.d_txavail = netdev_upper_txavail;
  dev->netdev.d_features |= NETDEV_UPPERHALF;
#ifdef CONFIG_NET_MCASTGROUP
  dev->netdev.d_addmac  = netdev_upper_addmac;
  dev->netdev.d_rmmac   = netdev_upper_rmmac;
#endif
#ifdef CONFIG_NETDEV_IOCTL
  dev->netdev.d_ioctl   = netdev_upper_ioctl;
#endif
#if CONFIG_IOB_EXTRA_HEADS > 0
  if (dev->ops->alloc != NULL)
    {
      dev->netdev.d_alloc = netdev_upper_alloc;
    }
#endif

  dev->netdev.d_private = upper;

  ret = netdev_register(&dev->netdev, lltype);
  if (ret < 0)
    {
      nerr("ERROR: Netdev_register failed: %d\n", ret);
      kmm_free(upper);
      dev->netdev.d_private = NULL;
      return ret;
    }

  while (--cpu >= 0)
    {
      FAR struct netdev_thread_s *t = &upper->thread[cpu];

      t->tid = INVALID_PROCESS_ID;
      nxsem_init(&t->sem, 0, 0);
      nxsem_init(&t->sem_exit, 0, 0);
    }

  return ret;
}

/****************************************************************************
 * Name: netdev_lower_unregister
 *
 * Description:
 *   Unregister a network device driver.
 *
 * Input Parameters:
 *   dev - The lower half device driver structure to un-register
 *
 * Returned Value:
 *   0:Success; negated errno on failure
 *
 ****************************************************************************/

int netdev_lower_unregister(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct netdev_upperhalf_s *upper;
  int cpu = 1;
  int ret;

  if (dev == NULL || dev->netdev.d_private == NULL)
    {
      nerr("ERROR: Invalid lower half device\n");
      return -EINVAL;
    }

  upper = (FAR struct netdev_upperhalf_s *)dev->netdev.d_private;

#ifdef CONFIG_NET_VLAN
  netdev_upper_vlan_foreach(upper, vlan_unregister);
#endif

#ifdef CONFIG_NET_BRIDGE
  /* Unconditionally, because the port is looked up under the lock of the
   * bridges: reading upper->bridge here would race with a SIOCBRADDIF that
   * is attaching this very device.
   */

  bridge_port_detach(dev);
#endif

  ret = netdev_unregister(&dev->netdev);
  if (ret < 0)
    {
      return ret;
    }

  switch (dev->rxtype)
    {
      case NETDEV_RX_THREAD_RSS:
        cpu = CPU_SETSIZE;
      case NETDEV_RX_THREAD:

        /* Stop the dedicated thread for network operations in thread mode */

        netdev_upper_exit_thread(upper);
        while (--cpu >= 0)
          {
            FAR struct netdev_thread_s *t = &upper->thread[cpu];

            nxsem_destroy(&t->sem);
            nxsem_destroy(&t->sem_exit);
          }
        break;
    }

  kmm_free(upper);
  dev->netdev.d_private = NULL;

  return OK;
}

/****************************************************************************
 * Name: netdev_lower_carrier_on
 *
 * Description:
 *   Notifies the networking layer about an available carrier.
 *   (e.g. a cable was plugged in)
 *
 * Input Parameters:
 *   dev - The lower half device driver structure
 *
 ****************************************************************************/

void netdev_lower_carrier_on(FAR struct netdev_lowerhalf_s *dev)
{
#ifdef CONFIG_NET_VLAN
  FAR struct netdev_upperhalf_s *upper = dev->netdev.d_private;

  netdev_upper_vlan_foreach(upper, netdev_lower_carrier_on);
#endif

  netdev_lock(&dev->netdev);
  netdev_carrier_on(&dev->netdev);
  netdev_unlock(&dev->netdev);
}

/****************************************************************************
 * Name: netdev_lower_carrier_off
 *
 * Description:
 *   Notifies the networking layer about an disappeared carrier.
 *   (e.g. a cable was unplugged)
 *
 * Input Parameters:
 *   dev - The lower half device driver structure
 *
 ****************************************************************************/

void netdev_lower_carrier_off(FAR struct netdev_lowerhalf_s *dev)
{
#ifdef CONFIG_NET_VLAN
  FAR struct netdev_upperhalf_s *upper = dev->netdev.d_private;

  netdev_upper_vlan_foreach(upper, netdev_lower_carrier_off);
#endif

  netdev_lock(&dev->netdev);
  netdev_carrier_off(&dev->netdev);
  netdev_unlock(&dev->netdev);
}

/****************************************************************************
 * Name: netdev_lower_rxready
 *
 * Description:
 *   Notifies the networking layer about an RX packet is ready to read.
 *
 * Input Parameters:
 *   dev - The lower half device driver structure
 *
 ****************************************************************************/

void netdev_lower_rxready(FAR struct netdev_lowerhalf_s *dev)
{
  /* Note: Don't need to handle VLAN here, because RX of VLAN is handled
   * in eth_input.
   */

  if (dev->rxtype == NETDEV_RX_DIRECT)
    {
      netdev_upper_rxpoll_work(dev->netdev.d_private);

      /* After all RX packets are processed, if any protocol processing
       * (e.g. ARP/neighbor resolution) has set d_polltype flags for
       * deferred TX work, trigger txavail to flush pending packets
       * outside the RX loop.
       */

      if (dev->netdev.d_polltype != 0 || !IOB_QEMPTY(&dev->netdev.d_txq))
        {
          netdev_upper_txavail_work(dev->netdev.d_private);
        }
    }
  else
    {
      netdev_upper_queue_work(&dev->netdev);
    }
}

/****************************************************************************
 * Name: netdev_lower_txdone
 *
 * Description:
 *   Notifies the networking layer about a TX packet is sent.
 *
 * Input Parameters:
 *   dev - The lower half device driver structure
 *
 ****************************************************************************/

void netdev_lower_txdone(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct netdev_upperhalf_s *upper = dev->netdev.d_private;

#ifdef CONFIG_NET_BRIDGE
  /* The bridge device may wait for room on its ports */

  if (upper->bridge != NULL)
    {
      bridge_txdone(upper->bridge);
    }
#endif

  /* Record the completion before looking at txq: both sides do a read-modify
   * -write on this location, and those are totally ordered, so the TX loop
   * cannot miss a completion and strand a re-queued packet.
   */

  (void)atomic_xchg(&upper->txdone, 1);

#ifdef CONFIG_NET_VLAN
  /* VLAN children transmit through the real device.  A child whose packet
   * got -EBUSY keeps it in its own txq and waits for a completion, which
   * only the real device reports.  So always notify the children, even
   * when the real device itself has nothing queued; otherwise their
   * packets stay queued until the real device sends something.
   *
   * The recursion is bounded: VLAN devices do not have grand-children,
   * so the inner call only walks an empty vlan[] table.
   *
   * For NETDEV_RX_DIRECT we drive the children synchronously here.
   * For the worker-thread variants the propagation is done inside
   * netdev_upper_work (scheduled below).
   */

  if (dev->rxtype == NETDEV_RX_DIRECT)
    {
      netdev_upper_vlan_foreach(upper, netdev_lower_txdone);
    }
#endif

  if (!IOB_QEMPTY(&dev->netdev.d_txq))
    {
      if (dev->rxtype == NETDEV_RX_DIRECT)
        {
          netdev_upper_txavail_work(dev->netdev.d_private);
        }
      else
        {
          netdev_upper_queue_work(&dev->netdev);
        }
    }
#ifdef CONFIG_NET_VLAN
  else if (dev->rxtype != NETDEV_RX_DIRECT && netdev_upper_has_vlan(upper))
    {
      /* The physical has nothing of its own to send, but VLAN children
       * might.  Schedule the worker so netdev_upper_work can run the
       * VLAN foreach (work_queue() dedups duplicate enqueues, so this
       * is safe to call unconditionally).
       */

      netdev_upper_queue_work(&dev->netdev);
    }
#endif

  NETDEV_TXDONE(&dev->netdev);
}

/****************************************************************************
 * Name: netdev_lower_vlan_add
 *
 * Description:
 *   Add a VLAN device to the network device.
 *
 * Input Parameters:
 *   dev  - The lower half device driver structure
 *   vid  - VLAN ID
 *   vlan - The VLAN device to add
 *
 * Returned Value:
 *   0:Success; negated errno on failure
 *
 ****************************************************************************/

#ifdef CONFIG_NET_VLAN
int netdev_lower_vlan_add(FAR struct netdev_lowerhalf_s *dev, uint16_t vid,
                          FAR struct netdev_lowerhalf_s *vlan)
{
  FAR struct netdev_upperhalf_s  *upper = dev->netdev.d_private;
  FAR struct netdev_vlan_entry_s *entry = NULL;
  int i;

  for (i = 0; i < CONFIG_NET_VLAN_COUNT; i++)
    {
      if (upper->vlan[i].vid == vid)
        {
          return -EEXIST;
        }

      if (upper->vlan[i].vid == 0 && entry == NULL)
        {
          entry = &upper->vlan[i];
        }
    }

  if (entry)
    {
      entry->vid = vid;
      entry->dev = vlan;
      return OK;
    }

  return -ENOMEM;
}

/****************************************************************************
 * Name: netdev_lower_vlan_del
 *
 * Description:
 *   Delete a VLAN device from the network device.
 *
 * Input Parameters:
 *   dev - The lower half device driver structure
 *   vid - VLAN ID
 *
 * Returned Value:
 *   0:Success; negated errno on failure
 *
 ****************************************************************************/

int netdev_lower_vlan_del(FAR struct netdev_lowerhalf_s *dev, uint16_t vid)
{
  FAR struct netdev_upperhalf_s *upper = dev->netdev.d_private;
  int i;

  for (i = 0; i < CONFIG_NET_VLAN_COUNT; i++)
    {
      if (upper->vlan[i].vid == vid)
        {
          upper->vlan[i].vid = 0;
          upper->vlan[i].dev = NULL;
          return OK;
        }
    }

  return -ENOENT;
}

/****************************************************************************
 * Name: netdev_lower_vlan_rxpoll
 *
 * Description:
 *   Pull every pending frame out of a physical device and dispatch it into
 *   the RX queue of the VLAN device owning its VID, so that a subsequent
 *   receive() on a VLAN device can return it.
 *
 *   This exists for netpoll: the upper-half RX path that normally performs
 *   this dispatch cannot run with interrupts disabled.  It shares the
 *   dispatch with the regular path, and simply skips the
 *   netdev_lower_rxready() that path does afterwards, so no blocking lock
 *   is taken and the network stack is not entered.
 *
 *   Any frame that is not delivered to a VLAN device is dropped, whether
 *   it is untagged, carries an unknown VID, or is a truncated tag.  Such a
 *   frame belongs to the physical device's own RX path, and reaching that
 *   path needs netdev_lock() plus the network stack below it, neither of
 *   which is available here.  This mirrors what netpoll already does on a
 *   physical device, where netpoll_udp_recv() discards everything that is
 *   not a UDP datagram addressed to us.
 *
 * Input Parameters:
 *   dev - The physical (trunk) lower half device
 *
 * Assumptions:
 *   Called from netpoll context, i.e. with interrupts disabled.  Must not
 *   be used as a general RX path: the upper half owns that while it runs.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_NETPOLL
void netdev_lower_vlan_rxpoll(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct netdev_upperhalf_s *upper = dev->netdev.d_private;
  FAR netpkt_t *pkt;
  bool dropped;

  while ((pkt = dev->ops->receive(dev)) != NULL)
    {
      NETDEV_RXPACKETS(&dev->netdev);

      /* A queued frame is left for vlan_receive() to pick up, with the
       * (dormant) upper half not notified.  A frame that the dispatch did
       * not take comes back to us still owned, and has nowhere to go while
       * netpoll owns the RX path.
       */

      if (netdev_upper_vlan_dispatch(upper, pkt, &dropped) == NULL &&
          !dropped)
        {
          NETDEV_RXDROPPED(&dev->netdev);
          netpkt_free(dev, pkt, NETPKT_RX);
        }
    }
}
#endif /* CONFIG_NET_NETPOLL */
#endif /* CONFIG_NET_VLAN */

/****************************************************************************
 * Name: netdev_lower_get
 *
 * Description:
 *   Get the lower half of a network device.
 *
 * Input Parameters:
 *   dev - The network device
 *
 * Returned Value:
 *   The lower half device driver structure, or NULL if the device is not
 *   managed by the upper half network driver (e.g. legacy drivers).
 *
 ****************************************************************************/

FAR struct netdev_lowerhalf_s *
netdev_lower_get(FAR struct net_driver_s *dev)
{
  FAR struct netdev_upperhalf_s *upper;

  if (dev == NULL || dev->d_ifup != netdev_upper_ifup)
    {
      return NULL;
    }

  upper = dev->d_private;
  return upper->lower;
}

/****************************************************************************
 * Name: netdev_lower_input
 *
 * Description:
 *   Pass a packet to the network stack as if the device had received it.
 *   Used by virtual devices (bridge) that get their packets from another
 *   device.
 *
 * Input Parameters:
 *   dev - The lower half device driver structure
 *   pkt - The packet, owned by the network stack from now on
 *
 ****************************************************************************/

void netdev_lower_input(FAR struct netdev_lowerhalf_s *dev,
                        FAR netpkt_t *pkt)
{
  FAR struct net_driver_s *netdev = &dev->netdev;

  netdev_lock(netdev);
  netdev_iob_replace_l2(netdev, pkt);
  netdev_upper_input(netdev);
  netdev_iob_release(netdev);
  netdev_unlock(netdev);

  if (!IOB_QEMPTY(&netdev->d_txq))
    {
      netdev_upper_txavail_work(netdev->d_private);
    }
}

/****************************************************************************
 * Name: netdev_lower_bridge_set
 *
 * Description:
 *   Make the device a port of a bridge, or release it from the bridge.
 *   The packets received by a bridge port are given to the bridge instead
 *   of the network stack.
 *
 * Input Parameters:
 *   dev  - The lower half device driver structure
 *   port - The bridge port, or NULL to release the device
 *
 ****************************************************************************/

#ifdef CONFIG_NET_BRIDGE
void netdev_lower_bridge_set(FAR struct netdev_lowerhalf_s *dev,
                             FAR struct bridge_port_s *port)
{
  FAR struct netdev_upperhalf_s *upper = dev->netdev.d_private;

  netdev_lock(&dev->netdev);
  upper->bridge = port;
  netdev_unlock(&dev->netdev);
}

/****************************************************************************
 * Name: netdev_lower_bridge_get
 *
 * Description:
 *   Return the bridge port of the device, or NULL when the device is not a
 *   port of any bridge.
 *
 * Input Parameters:
 *   dev - The lower half device driver structure
 *
 ****************************************************************************/

FAR struct bridge_port_s *
netdev_lower_bridge_get(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct netdev_upperhalf_s *upper = dev->netdev.d_private;
  FAR struct bridge_port_s *port;

  netdev_lock(&dev->netdev);
  port = upper->bridge;
  netdev_unlock(&dev->netdev);

  return port;
}
#endif

/****************************************************************************
 * Name: netpkt_alloc
 *
 * Description:
 *   Allocate a netpkt structure.
 *
 * Input Parameters:
 *   dev  - The lower half device driver structure
 *   type - Whether used for TX or RX
 *
 * Returned Value:
 *   Pointer to the packet, NULL on failure
 *
 ****************************************************************************/

FAR netpkt_t *netpkt_alloc(FAR struct netdev_lowerhalf_s *dev,
                           enum netpkt_type_e type)
{
  FAR netpkt_t *pkt;

  pkt = netdev_iob_tryalloc(&dev->netdev,
                            MIN(dev->netdev.d_pktsize, CONFIG_IOB_BUFSIZE),
                            false);
  if (pkt == NULL)
    {
      return NULL;
    }

  IOB_SET_OWNER(pkt, "%s", dev->netdev.d_ifname);

  iob_reserve(pkt, NET_LL_GUARDSIZE(&dev->netdev));
  return pkt;
}

/****************************************************************************
 * Name: netpkt_free
 *
 * Description:
 *   Release a netpkt structure.
 *
 * Input Parameters:
 *   dev  - The lower half device driver structure
 *   pkt  - The packet to release
 *   type - Whether used for TX or RX
 *
 ****************************************************************************/

void netpkt_free(FAR struct netdev_lowerhalf_s *dev, FAR netpkt_t *pkt,
                 enum netpkt_type_e type)
{
  iob_free_chain(pkt);
}

/****************************************************************************
 * Name: netpkt_copyin
 *
 * Description:
 *   Copy 'len' bytes of data from a buffer into the netpkt, starting at
 *   'offset' of netpkt.
 *
 * Input Parameters:
 *   dev    - The lower half device driver structure
 *   pkt    - The net packet
 *   src    - The source buffer
 *   len    - How many bytes to copy
 *   offset - The offset of netpkt to put the data
 *
 * Returned Value:
 *   The number of bytes that were copied; negated errno on failure
 *
 ****************************************************************************/

int netpkt_copyin(FAR struct netdev_lowerhalf_s *dev, FAR netpkt_t *pkt,
                  FAR const uint8_t *src, unsigned int len, int offset)
{
  return iob_trycopyin(pkt, src, len,
                       offset - NET_LL_HDRLEN(&dev->netdev), false);
}

/****************************************************************************
 * Name: netpkt_copyout
 *
 * Description:
 *   Copy 'len' bytes of data from netpkt into a buffer, starting at
 *   'offset' of netpkt.
 *
 * Input Parameters:
 *   dev    - The lower half device driver structure
 *   dest   - The destination buffer
 *   pkt    - The net packet
 *   len    - How many bytes to copy
 *   offset - The offset of netpkt to get the data
 *
 * Returned Value:
 *   The number of bytes that were copied; negated errno on failure
 *
 ****************************************************************************/

int netpkt_copyout(FAR struct netdev_lowerhalf_s *dev, FAR uint8_t *dest,
                   FAR const netpkt_t *pkt, unsigned int len, int offset)
{
  return iob_copyout(dest, pkt, len, offset - NET_LL_HDRLEN(&dev->netdev));
}

/****************************************************************************
 * Name: netpkt_getdata/getbase
 *
 * Description:
 *   Get the pointer of data/base in a netpkt, used when NETPKT_BUFLEN is
 *   big enough to fit a full packet in.
 *
 * Input Parameters:
 *   dev    - The lower half device driver structure
 *   pkt    - The net packet
 *
 * Returned Value:
 *   Pointer data/base, NULL on failure.
 *
 ****************************************************************************/

FAR uint8_t *netpkt_getdata(FAR struct netdev_lowerhalf_s *dev,
                             FAR netpkt_t *pkt)
{
  return IOB_DATA(pkt) - NET_LL_HDRLEN(&dev->netdev);
}

FAR uint8_t *netpkt_getbase(FAR netpkt_t *pkt)
{
  return pkt->io_data;
}

/****************************************************************************
 * Name: netpkt_setdatalen
 *
 * Description:
 *   Set the length of data in netpkt, used when data is written into
 *   netpkt by data/base pointer, no need to set this length after
 *   copying.
 *
 * Input Parameters:
 *   dev    - The lower half device driver structure
 *   pkt    - The net packet
 *   len    - The length of data in netpkt
 *
 * Returned Value:
 *   The new effective data length, or a negated errno value on error.
 *
 ****************************************************************************/

int netpkt_setdatalen(FAR struct netdev_lowerhalf_s *dev,
                      FAR netpkt_t *pkt, unsigned int len)
{
  uint8_t llhdrlen = NET_LL_HDRLEN(&dev->netdev);
  int ret = iob_update_pktlen(pkt, len - llhdrlen, false);

  return ret >= 0 ? ret + llhdrlen : ret;
}

/****************************************************************************
 * Name: netpkt_getdatalen
 *
 * Description:
 *   Get the length of data in netpkt.
 *
 * Input Parameters:
 *   dev    - The lower half device driver structure
 *   pkt    - The net packet
 *
 * Returned Value:
 *   The length of data in netpkt.
 *
 ****************************************************************************/

unsigned int netpkt_getdatalen(FAR struct netdev_lowerhalf_s *dev,
                               FAR netpkt_t *pkt)
{
  return pkt->io_pktlen + NET_LL_HDRLEN(&dev->netdev);
}

/****************************************************************************
 * Name: netpkt_reset_reserved
 *
 * Description:
 *   Reset the reserved length (the starting point of data) of netpkt
 *
 * Input Parameters:
 *   dev    - The lower half device driver structure
 *   pkt    - The net packet
 *   len    - The reserved length
 *
 ****************************************************************************/

void netpkt_reset_reserved(FAR struct netdev_lowerhalf_s *dev,
                           FAR netpkt_t *pkt, unsigned int len)
{
  iob_reserve(pkt, len + NET_LL_HDRLEN(&dev->netdev));
}

/****************************************************************************
 * Name: netpkt_is_fragmented
 *
 * Description:
 *   Returns whether the netpkt is fragmented into different blocks.
 *     In other words, NETPKT_BUFLEN < reserved + total data
 *
 * Input Parameters:
 *   pkt - The net packet
 *
 ****************************************************************************/

bool netpkt_is_fragmented(FAR netpkt_t *pkt)
{
  return pkt->io_flink != NULL;
}

/****************************************************************************
 * Name: netpkt_to_iov
 *
 * Description:
 *   Write each piece of data/len into iov array.
 *
 * Input Parameters:
 *   dev    - The lower half device driver structure
 *   pkt    - The net packet
 *   iov    - The iov array to write
 *   iovcnt - The number of elements in the iov array
 *
 * Returned Value:
 *   The actual written count of iov entries.
 *
 ****************************************************************************/

int netpkt_to_iov(FAR struct netdev_lowerhalf_s *dev, FAR netpkt_t *pkt,
                  FAR struct iovec *iov, int iovcnt)
{
  int i;

  for (i = 0; pkt != NULL && i < iovcnt; pkt = pkt->io_flink, i++)
    {
      if (i == 0)
        {
          iov[i].iov_base = IOB_DATA(pkt) - NET_LL_HDRLEN(&dev->netdev);
          iov[i].iov_len  = pkt->io_len   + NET_LL_HDRLEN(&dev->netdev);
        }
      else
        {
          iov[i].iov_base = IOB_DATA(pkt);
          iov[i].iov_len  = pkt->io_len;
        }
    }

  return i;
}
