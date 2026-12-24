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
#include <nuttx/mm/iob.h>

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

static_assert(CONFIG_IOB_NBUFFERS_MAX > CONFIG_NET_FORWARD_NSTRUCT,
              "net forward may consume all the IOB and break netdev logic");

#ifdef CONFIG_NET_IPFORWARD_MULTICAST
/* Bit of an interface in an egress interface bitmap of the multicast
 * forwarding table.  Interface indices start at one.
 */

#  define NETFWD_MCAST_IFBIT(ifindex) ((uint32_t)1 << ((ifindex) - 1))

/* Number of virtual interfaces of each family, MAXVIFS and MAXMIFS */

#  define NETFWD_MCAST_MAXVIFS        32

/* Parent that matches an entry whatever its parent: vif 0 is a valid
 * parent, as on Linux, where mr_mfc_find_parent() takes -1 for this.
 */

#  define NETFWD_MCAST_ANYPARENT      (-1)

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
 *   If CONFIG_NET_IPFORWARD_MULTICAST is enabled, a multicast packet is
 *   forwarded only through the devices that the multicast forwarding table
 *   gives for its group and the device it arrived on, and nothing is
 *   forwarded if no entry matches.  Broadcast packets are still forwarded
 *   through all devices.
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
 *   True if the packet was forwarded through at least one device.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPFORWARD_BROADCAST
bool ipv4_forward_broadcast(FAR struct net_driver_s *dev,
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
 *   True if the packet was forwarded through at least one device.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPFORWARD_BROADCAST
bool ipv6_forward_broadcast(FAR struct net_driver_s *dev,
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
 *   dev - The device on which the packet was received and which contains
 *         the can packet.
 *
 *   On input:
 *   - dev->d_buf holds the received packet.
 *   - dev->d_len holds the length of the received packet
 *
 * Returned Value:
 *   true  - The frame should be delivered to local listeners by can_input.
 *   false - The frame is route-only (or filtered) and must not be received.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_CANFORWARD
bool can_forward(FAR struct net_driver_s *dev);

/****************************************************************************
 * Name: can_forward_match
 *
 * Description:
 *   Lightweight pre-filter used by the IEEE1722 ACF input path to decide,
 *   before allocating and parsing a CAN IOB, whether a CAN frame with the
 *   given id matches any enabled gateway rule on the device.  No forwarding
 *   or local delivery is performed here.
 *
 * Returned Value:
 *   true if at least one enabled rule matches; false otherwise (including
 *   when no rule is configured, so unmatched ACF frames are dropped early).
 *
 * Assumptions:
 *   Caller holds netdev_lock(dev).
 *
 ****************************************************************************/

#  ifdef CONFIG_NET_CANFORWARD_IEEE1722ACF
bool can_forward_match(FAR struct net_driver_s *dev, uint32_t id);
#  endif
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

#ifdef CONFIG_NET_IPFORWARD_MULTICAST

/* The functions below implement the multicast routing table of Linux for
 * (*,G) entries.  Each address family has an owner, the connection that
 * configures it, a set of virtual interfaces (vifs), each one a network
 * device, and entries that give the vif a group arrives on (its parent)
 * and a bitmap of the vifs it is forwarded to.
 *
 * Unless stated otherwise, they return zero (OK) on success or a negated
 * errno value on failure and never take the network lock.  The functions
 * from netfwd_mcast_init() to netfwd_mcast_flush() must be called with the
 * lock of the table held, see netfwd_mcast_lock(), and do not take it: the
 * caller checks the owner with netfwd_mcast_isowner() and makes the change
 * with the lock held all the while, as netfwd_mroute_setsockopt() does.
 * Only netfwd_mcast_done() checks the owner itself.  The errno values are
 * those of the matching MRT_* socket option on Linux.
 *
 * Locking order: the device list lock, if it is needed, then the lock of
 * the table.  Nothing else is locked with the lock of the table held.
 */

struct net_driver_s; /* Forward reference */
struct socket;       /* Forward reference */

/****************************************************************************
 * Name: netfwd_mcast_lock
 *
 * Description:
 *   Take the lock of the multicast routing table, and netfwd_mcast_unlock()
 *   releases it.  It is not recursive.
 *
 ****************************************************************************/

void netfwd_mcast_lock(void);
void netfwd_mcast_unlock(void);

/****************************************************************************
 * Name: netfwd_mcast_init
 *
 * Description:
 *   Make a connection the owner of the multicast routing of a family.
 *
 * Input Parameters:
 *   family - AF_INET or AF_INET6
 *   owner  - The owning connection
 *
 * Returned Value:
 *   -EADDRINUSE if the family already has an owner.
 *
 ****************************************************************************/

int netfwd_mcast_init(sa_family_t family, FAR const void *owner);

/****************************************************************************
 * Name: netfwd_mcast_done
 *
 * Description:
 *   Release the multicast routing of a family and delete all of its vifs
 *   and entries.  This is called for MRT_DONE and when the owner is
 *   closed.
 *
 * Input Parameters:
 *   family - AF_INET or AF_INET6
 *   owner  - The owning connection
 *
 ****************************************************************************/

int netfwd_mcast_done(sa_family_t family, FAR const void *owner);

/****************************************************************************
 * Name: netfwd_mcast_isowner
 *
 * Description:
 *   Check if a connection is the owner of the multicast routing of a
 *   family.  The lock of the table must be held.
 *
 * Returned Value:
 *   true if it is.
 *
 ****************************************************************************/

bool netfwd_mcast_isowner(sa_family_t family, FAR const void *owner);

/****************************************************************************
 * Name: netfwd_mcast_hasowner
 *
 * Description:
 *   Check if the multicast routing of a family has an owner.  It takes the
 *   lock of the table itself.
 *
 * Returned Value:
 *   true if it has.
 *
 ****************************************************************************/

bool netfwd_mcast_hasowner(sa_family_t family);

/****************************************************************************
 * Name: netfwd_mcast_addvif
 *
 * Description:
 *   Add a virtual interface for a network device.  The device list lock
 *   must be held, taken before the lock of the table.
 *
 * Input Parameters:
 *   family  - AF_INET or AF_INET6
 *   vif     - The index of the vif
 *   ifindex - The interface index of the device
 *
 * Returned Value:
 *   -ENFILE if vif is out of range, -EADDRINUSE if the vif exists or the
 *   device has a vif already (a device has one vif at most, unlike Linux),
 *   -EADDRNOTAVAIL if there is no such device.
 *
 * Assumptions:
 *   Takes the device list lock, then the lock of the table.
 *
 ****************************************************************************/

int netfwd_mcast_addvif(sa_family_t family, unsigned int vif, int ifindex);

/****************************************************************************
 * Name: netfwd_mcast_delvif
 *
 * Description:
 *   Delete a virtual interface.  The entries keep it in their vif bitmaps.
 *
 * Returned Value:
 *   -EADDRNOTAVAIL if the vif does not exist.
 *
 ****************************************************************************/

int netfwd_mcast_delvif(sa_family_t family, unsigned int vif);

/****************************************************************************
 * Name: netfwd_mcast_addmfc
 *
 * Description:
 *   Add the (*,G) entry of a group, or update it if it exists: its parent
 *   and thresholds are replaced.  Only the vifs that exist are kept.
 *
 * Input Parameters:
 *   family      - AF_INET or AF_INET6
 *   group       - The group address: a pointer to an in_addr_t for AF_INET
 *                 or to a net_ipv6addr_t for AF_INET6, a multicast address
 *   parent      - The vif the group arrives on, 0 to
 *                 NETFWD_MCAST_MAXVIFS - 1
 *   matchparent - The parent of the entry to update, as the _PROXY options
 *                 do, or NETFWD_MCAST_ANYPARENT to update the first entry
 *                 of the group, whatever its parent
 *   ttls        - The TTL threshold of each vif, an array of
 *                 NETFWD_MCAST_MAXVIFS values.  A packet is forwarded to
 *                 vif n if its TTL is above ttls[n].  0 and 255 mean that
 *                 the group is not forwarded to the vif.
 *
 * Returned Value:
 *   -EINVAL if the group is not a multicast address, -ENOMEM if the table
 *   is full.
 *
 ****************************************************************************/

int netfwd_mcast_addmfc(sa_family_t family, FAR const void *group,
                        int parent, int matchparent,
                        FAR const uint8_t *ttls);

/****************************************************************************
 * Name: netfwd_mcast_delmfc
 *
 * Description:
 *   Delete the (*,G) entry of a group.  If parent is not
 *   NETFWD_MCAST_ANYPARENT, only an entry with that parent is deleted, as
 *   the _PROXY options do; see netfwd_mcast_addmfc() for the other
 *   parameters.
 *
 * Returned Value:
 *   -ENOENT if there is no such entry.
 *
 ****************************************************************************/

int netfwd_mcast_delmfc(sa_family_t family, FAR const void *group,
                        int parent);

/****************************************************************************
 * Name: netfwd_mcast_flush
 *
 * Description:
 *   Delete all entries (mfc) and/or all vifs (vifs) of a family.
 *
 ****************************************************************************/

int netfwd_mcast_flush(sa_family_t family, bool mfc, bool vifs);

/****************************************************************************
 * Name: netfwd_mcast_lookup
 *
 * Description:
 *   Get the egress interfaces of a multicast packet.  The packet must have
 *   arrived on a vif, the group must have an entry whose parent is a vif
 *   of the receiving device and which also lists the arrival vif, as Linux
 *   requires of a (*,G) entry.  The
 *   packet is forwarded to the vifs of the entry whose threshold is below
 *   its TTL.  The receiving device can be among the egress interfaces: the
 *   forwarding path never sends a packet back out the device that it came
 *   in on.
 *
 * Input Parameters:
 *   family - AF_INET or AF_INET6
 *   group  - The group address, see netfwd_mcast_addmfc()
 *   dev    - The device that received the packet
 *   ttl    - The TTL or hop limit of the packet, before it is decremented
 *
 * Returned Value:
 *   The bitmap of the egress interfaces: the bit NETFWD_MCAST_IFBIT(ifindex)
 *   is set for each interface the packet is to be forwarded to.  Zero if
 *   the family has no owner or nothing matches.
 *
 * Assumptions:
 *   Called on the packet path, with the lock of the receiving device held.
 *   It takes the lock of the table itself.
 *
 ****************************************************************************/

uint32_t netfwd_mcast_lookup(sa_family_t family, FAR const void *group,
                             FAR const struct net_driver_s *dev,
                             uint8_t ttl);

/****************************************************************************
 * Name: netfwd_mcast_unregister
 *
 * Description:
 *   Delete the vifs of a network device that is unregistered.  The entries
 *   keep them in their vif bitmaps.
 *
 * Assumptions:
 *   Called with the device list lock held, before the interface index of
 *   the device is freed.  It takes the lock of the table itself.
 *
 ****************************************************************************/

void netfwd_mcast_unregister(FAR struct net_driver_s *dev);

/****************************************************************************
 * Name: netfwd_mroute_setsockopt
 *
 * Description:
 *   Set one of the IPv4 multicast routing options MRT_BASE..MRT_MAX at the
 *   level IPPROTO_IP, as Linux does.  Only a raw IPPROTO_IGMP socket can
 *   set them, and only the owner, the socket that set MRT_INIT, can set
 *   options other than MRT_INIT.
 *
 * Input Parameters:
 *   psock     - The socket
 *   option    - The option, MRT_BASE..MRT_MAX
 *   value     - The argument of the option
 *   value_len - Its length
 *
 * Returned Value:
 *   Zero (OK) on success or a negated errno value on failure: -EOPNOTSUPP
 *   if the socket is not a raw IPPROTO_IGMP socket, -EACCES if it is not
 *   the owner, -ENOPROTOOPT for the options that are not supported, or the
 *   errors of the netfwd_mcast_*() functions.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv4
int netfwd_mroute_setsockopt(FAR struct socket *psock, int option,
                             FAR const void *value, socklen_t value_len);

/****************************************************************************
 * Name: netfwd_mroute_getsockopt
 *
 * Description:
 *   Get one of the IPv4 multicast routing options MRT_BASE..MRT_MAX at the
 *   level IPPROTO_IP.  Only MRT_VERSION is supported, on a raw IPPROTO_IGMP
 *   socket.
 *
 ****************************************************************************/

int netfwd_mroute_getsockopt(FAR struct socket *psock, int option,
                             FAR void *value, FAR socklen_t *value_len);
#endif

/****************************************************************************
 * Name: netfwd_mroute6_setsockopt and netfwd_mroute6_getsockopt
 *
 * Description:
 *   The same for the IPv6 multicast routing options MRT6_BASE..MRT6_MAX at
 *   the level IPPROTO_IPV6, on a raw IPPROTO_ICMPV6 socket.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv6
int netfwd_mroute6_setsockopt(FAR struct socket *psock, int option,
                              FAR const void *value, socklen_t value_len);
int netfwd_mroute6_getsockopt(FAR struct socket *psock, int option,
                              FAR void *value, FAR socklen_t *value_len);
#endif

#endif /* CONFIG_NET_IPFORWARD_MULTICAST */

#endif /* CONFIG_NET_IPFORWARD */
#endif /* __NET_IPFORWARD_IPFORWARD_H */
