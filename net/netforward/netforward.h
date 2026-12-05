/****************************************************************************
 * net/netforward/netforward.h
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

#ifndef __NET_IPFORWARD_IPFORWARD_H
#define __NET_IPFORWARD_IPFORWARD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/types.h>
#include <sys/socket.h>

#undef HAVE_FWDALLOC
#ifdef CONFIG_NET_FORWARD

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define HAVE_FWDALLOC 1

#ifndef CONFIG_NET_FORWARD_NSTRUCT
#  define CONFIG_NET_FORWARD_NSTRUCT 4
#endif

#if defined(CONFIG_NET_CANFORWARD) && defined(CONFIG_NET_CAN_NBUFFERS)
static_assert(CONFIG_IOB_NBUFFERS + CONFIG_NET_CAN_NBUFFERS >
              CONFIG_NET_FORWARD_NSTRUCT,
              "net forward may consume all the IOB and break netdev logic");
#else
static_assert(CONFIG_IOB_NBUFFERS > CONFIG_NET_FORWARD_NSTRUCT,
              "net forward may consume all the IOB and break netdev logic");
#endif

#ifdef CONFIG_NET_IPFORWARD_MCAST
/* Bit of an interface in an egress interface bitmap of the multicast
 * forwarding table.  Interface indices start at one.
 */

#  define NETFWD_MCAST_IFBIT(ifindex) ((uint32_t)1 << ((ifindex) - 1))

/* Egress interface bitmap that selects every interface */

#  define NETFWD_MCAST_ALLIF          UINT32_MAX
#endif

/* Allocate a new IP forwarding data callback */

#define netfwd_callback_alloc(dev)   devif_callback_alloc(dev, \
                                                          &(dev)->d_conncb, \
                                                          &(dev)->d_conncb_tail)
#define netfwd_callback_free(dev,cb) devif_dev_callback_free(dev, cb)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* This is the send state structure */

struct devif_callback_s; /* Forward reference */
struct net_driver_s;     /* Forward reference */
struct iob_s;            /* Forward reference */

struct forward_s
{
  FAR struct forward_s        *f_flink;   /* Supports a singly linked list */
  FAR struct net_driver_s     *f_dev;     /* Forwarding device */
  FAR struct iob_s            *f_iob;     /* IOB chain containing the packet */
  FAR struct devif_callback_s *f_cb;      /* Reference to callback instance */
  uint8_t                      f_domain;  /* Domain: PF_INET or PF_INET6
                                           * or PF_CAN */
};

#ifdef CONFIG_NET_IPFORWARD_MCAST
/* This is the argument of the callbacks that forward a broadcast or
 * multicast packet through a network device.
 */

struct netfwd_bcastarg_s
{
  FAR struct net_driver_s *dev;       /* Device that received the packet */
  uint32_t                 oifmap;    /* Egress interfaces, see
                                       * NETFWD_MCAST_IFBIT() */
  bool                     forwarded; /* True if the packet was forwarded
                                       * through at least one device (only
                                       * used for IPv4) */
};
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

struct ipv4_hdr_s; /* Forward reference */
struct ipv6_hdr_s; /* Forward reference */

/****************************************************************************
 * Name: netfwd_alloc
 *
 * Description:
 *   Allocate a forwarding structure by removing a pre-allocated entry from
 *   a free list.
 *
 * Assumptions:
 *   Caller holds the network lock.  Mutually excluvive access to the free
 *   list is assured by this lock.
 *
 ****************************************************************************/

FAR struct forward_s *netfwd_alloc(void);

/****************************************************************************
 * Name: netfwd_free
 *
 * Description:
 *   Free a forwarding structure by adding it to a free list.
 *
 * Assumptions:
 *   Caller holds the network lock.  Mutually excluvive access to the free
 *   list is assured by this lock.
 *
 ****************************************************************************/

void netfwd_free(FAR struct forward_s *fwd);

/****************************************************************************
 * Name: ipv4_forward_broadcast
 *
 * Description:
 *   This function is called from ipv4_input when a broadcast or multicast
 *   packet is received.  If CONFIG_NET_IPFORWARD_BROADCAST is enabled, this
 *   function will forward the broadcast packet to other networks through
 *   other network devices.
 *
 *   If CONFIG_NET_IPFORWARD_MCAST is enabled, a multicast packet is
 *   forwarded only through the devices that its group has in the multicast
 *   forwarding table, and nothing is forwarded if the group has no entry.
 *   Broadcast packets are still forwarded through all devices.
 *
 * Input Parameters:
 *   dev   - The device on which the packet was received and which contains
 *           the IPv4 packet.
 *   ipv4  - A convenience pointer to the IPv4 header in within the IPv4
 *           packet
 *
 *   On input:
 *   - dev->d_buf holds the received packet.
 *   - dev->d_len holds the length of the received packet MINUS the
 *     size of the L1 header.  That was subtracted out by ipv4_input.
 *   - ipv4 points to the IPv4 header with dev->d_buf.
 *
 * Returned Value:
 *   None, unless CONFIG_NET_IPFORWARD_MCAST is enabled.  In that case, true
 *   is returned if the packet was forwarded through at least one device.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPFORWARD_MCAST
bool ipv4_forward_broadcast(FAR struct net_driver_s *dev,
                            FAR struct ipv4_hdr_s *ipv4);
#elif defined(CONFIG_NET_IPFORWARD_BROADCAST)
void ipv4_forward_broadcast(FAR struct net_driver_s *dev,
                            FAR struct ipv4_hdr_s *ipv4);
#endif

/****************************************************************************
 * Name: ipv6_forward_broadcast
 *
 * Description:
 *   This function is called from ipv6_input when a broadcast or multicast
 *   packet is received.  If CONFIG_NET_IPFORWARD_BROADCAST is enabled, this
 *   function will forward the broadcast packet to other networks through
 *   other network devices.
 *
 * Input Parameters:
 *   dev   - The device on which the packet was received and which contains
 *           the IPv6 packet.
 *   ipv6  - A convenience pointer to the IPv6 header in within the IPv6
 *           packet
 *
 *   On input:
 *   - dev->d_buf holds the received packet.
 *   - dev->d_len holds the length of the received packet MINUS the
 *     size of the L1 header.  That was subtracted out by ipv6_input.
 *   - ipv6 points to the IPv6 header with dev->d_buf.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPFORWARD_BROADCAST
void ipv6_forward_broadcast(FAR struct net_driver_s *dev,
                            FAR struct ipv6_hdr_s *ipv6);
#endif

/****************************************************************************
 * Name: devif_forward
 *
 * Description:
 *   Called from protocol-specific IP forwarding logic to re-send a packet.
 *
 * Input Parameters:
 *   fwd - An initialized instance of the common forwarding structure that
 *         includes everything needed to perform the forwarding operation.
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

void devif_forward(FAR struct forward_s *fwd);

/****************************************************************************
 * Name: ipfwd_forward
 *
 * Description:
 *   Called by the IP forwarding logic when a packet is received on one
 *   network device, but must be forwarded on another network device.
 *
 *   Set up to forward the packet on the specified device.  This function
 *   will set up a send event handler that will perform the actual send
 *   asynchronously and must return without waiting for the send to
 *   complete.
 *
 * Input Parameters:
 *   fwd - An initialized instance of the common forwarding structure that
 *         includes everything needed to perform the forwarding operation.
 *
 * Returned Value:
 *   Zero is returned if the packet was successfully forwarded;  A negated
 *   errno value is returned if the packet is not forwardable.  In that
 *   latter case, the caller should free the IOB list and drop the packet.
 *
 ****************************************************************************/

int netfwd_forward(FAR struct net_driver_s *dev, FAR struct forward_s *fwd);

/****************************************************************************
 * Name: netfwd_poll
 *
 * Description:
 *   Poll all pending transfer for ARP requests to send.
 *
 * Assumptions:
 *   This function is called from the MAC device driver indirectly through
 *   devif_poll().
 *
 ****************************************************************************/

void netfwd_poll(FAR struct net_driver_s *dev);

/****************************************************************************
 * Name: netfwd_dropstats
 *
 * Description:
 *   Update statistics for a dropped packet.
 *
 * Input Parameters:
 *   fwd - The forwarding state structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef CONFIG_NET_STATISTICS
void netfwd_dropstats(FAR struct forward_s *fwd);
#else
#  define netfwd_dropstats(fwd)
#endif

/****************************************************************************
 * Name: can_forward
 *
 * Description:
 *   This function is called from can_input when a packet is received that
 *   is not destined for us.  In this case, the packet may need to be
 *   forwarded to another device depending routing table information.
 *
 * Input Parameters:
 *   dev   - The device on which the packet was received and which contains
 *           the can packet.
 *
 *   On input:
 *   - dev->d_buf holds the received packet.
 *   - dev->d_len holds the length of the received packet
 *
 * Returned Value:
 *   Always return Zero to let the packet be continue received by can_input;
 *
 ****************************************************************************/

#ifdef CONFIG_NET_CANFORWARD
int can_forward(FAR struct net_driver_s *dev);
#endif

/****************************************************************************
 * Name: ipv4_forward
 *
 * Description:
 *   This function is called from ipv4_input when a packet is received that
 *   is not destined for us.  In this case, the packet may need to be
 *   forwarded to another device (or sent back out the same device)
 *   depending configuration, routing table information, and the IPv4
 *   networks served by various network devices.
 *
 * Input Parameters:
 *   dev   - The device on which the packet was received and which contains
 *           the IPv4 packet.
 *   ipv4  - A convenience pointer to the IPv4 header in within the IPv4
 *           packet
 *
 *   On input:
 *   - dev->d_buf holds the received packet.
 *   - dev->d_len holds the length of the received packet MINUS the
 *     size of the L1 header.  That was subtracted out by ipv4_input.
 *   - ipv4 points to the IPv4 header with dev->d_buf.
 *
 * Returned Value:
 *   Zero is returned if the packet was successfully forward;  A negated
 *   errno value is returned if the packet is not forwardable.  In that
 *   latter case, the caller (ipv4_input()) should drop the packet.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv4
int ipv4_forward(FAR struct net_driver_s *dev, FAR struct ipv4_hdr_s *ipv4);
#endif

/****************************************************************************
 * Name: ipv6_forward
 *
 * Description:
 *   This function is called from ipv6_input when a packet is received that
 *   is not destined for us.  In this case, the packet may need to be
 *   forwarded to another device (or sent back out the same device)
 *   depending configuration, routing table information, and the IPv6
 *   networks served by various network devices.
 *
 * Input Parameters:
 *   dev   - The device on which the packet was received and which contains
 *           the IPv6 packet.
 *   ipv6  - A convenience pointer to the IPv6 header in within the IPv6
 *           packet
 *
 * Returned Value:
 *   Zero is returned if the packet was successfully forward;  A negated
 *   errno value is returned if the packet is not forwardable.  In that
 *   latter case, the caller (ipv6_input()) should drop the packet.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv6
int ipv6_forward(FAR struct net_driver_s *dev, FAR struct ipv6_hdr_s *ipv6);
#endif

/****************************************************************************
 * Name: ipv6_dropstats
 *
 * Description:
 *   Update statistics for a dropped Ipv6 packet.
 *
 * Input Parameters:
 *   ipv6  - A pointer to the IPv6 header in within the IPv6 packet to be
 *           dropped.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#if defined(CONFIG_NET_STATISTICS) && defined(CONFIG_NET_IPv6) && \
    defined(CONFIG_NET_IPFORWARD)
void ipv6_dropstats(FAR struct ipv6_hdr_s *ipv6);
#else
#  define ipv6_dropstats(ipv6)
#endif

/****************************************************************************
 * Name: ipv4_dropstats
 *
 * Description:
 *   Update statistics for a dropped Ipv4 packet.
 *
 * Input Parameters:
 *   ipv4  - A pointer to the IPv4 header in within the IPv4 packet to be
 *           dropped.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#if defined(CONFIG_NET_STATISTICS) && defined(CONFIG_NET_IPv4) && \
    defined(CONFIG_NET_IPFORWARD)
void ipv4_dropstats(FAR struct ipv4_hdr_s *ipv4);
#else
#  define ipv4_dropstats(ipv4)
#endif

#ifdef CONFIG_NET_IPFORWARD_MCAST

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
 *   failure: -EINVAL for a bad argument, -ENOSPC if the table is full.
 *
 * Assumptions:
 *   Takes the lock of the table, never the network lock.
 *
 ****************************************************************************/

int netfwd_mcast_join(sa_family_t family, FAR const void *group, int ifindex,
                      clock_t lifetime);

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
 *   failure: -EINVAL if ifindex is out of range, -ENOENT if the group has
 *   no entry or the interface is not in it.
 *
 * Assumptions:
 *   Takes the lock of the table, never the network lock.
 *
 ****************************************************************************/

int netfwd_mcast_leave(sa_family_t family, FAR const void *group,
                       int ifindex);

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
 *   Takes the lock of the table, never the network lock.
 *
 ****************************************************************************/

uint32_t netfwd_mcast_lookup(sa_family_t family, FAR const void *group);

/****************************************************************************
 * Name: netfwd_mcast_ifdown
 *
 * Description:
 *   Remove a network device from every entry of the table.  This is called
 *   when the device goes down or is unregistered.
 *
 * Input Parameters:
 *   dev - The network device
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Takes the lock of the table, never the network lock.
 *
 ****************************************************************************/

struct net_driver_s; /* Forward reference */

void netfwd_mcast_ifdown(FAR struct net_driver_s *dev);

#endif /* CONFIG_NET_IPFORWARD_MCAST */

#endif /* CONFIG_NET_IPFORWARD */
#endif /* __NET_IPFORWARD_IPFORWARD_H */
