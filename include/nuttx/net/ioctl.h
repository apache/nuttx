/****************************************************************************
 * include/nuttx/net/ioctl.h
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

#ifndef __INCLUDE_NUTTX_NET_IOCTL_H
#define __INCLUDE_NUTTX_NET_IOCTL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/fs/ioctl.h> /* _SIOCBASE, etc. */
#include <net/if.h>       /* struct ifreq, etc. */

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* These are ioctl commands to use with a socket FD.  At present, commands
 * are accepted only to set/get IP addresses, broadcast address, network
 * masks, and hardware address, and a few others
 */

/* IPv4 interface control operations */

#define SIOCGIFADDR      _SIOCWR(0x0001, struct ifreq)          /* Get IP address */
#define SIOCSIFADDR      _IOC(_IOC_WRITE, _SIOCBASE, 0x0002, 0) /* Set IP address */
#define SIOCGIFDSTADDR   _SIOCWR(0x0003, struct ifreq)          /* Get P-to-P address */
#define SIOCSIFDSTADDR   _SIOCW(0x0004, struct ifreq)           /* Set P-to-P address */
#define SIOCGIFBRDADDR   _SIOCWR(0x0005, struct ifreq)          /* Get broadcast IP address */
#define SIOCSIFBRDADDR   _SIOCW(0x0006, struct ifreq)           /* Set broadcast IP address */
#define SIOCGIFNETMASK   _SIOCWR(0x0007, struct ifreq)          /* Get network mask */
#define SIOCSIFNETMASK   _SIOCW(0x0008, struct ifreq)           /* Set network mask */
#define SIOCGIFMTU       _SIOCWR(0x0009, struct ifreq)          /* Get MTU size */
#define SIOCSIFMTU       _SIOCW(0x0033, struct ifreq)           /* Set MTU size */

/* IPv6 interface control operations */

#define SIOCGLIFADDR     _SIOCWR(0x000a, struct lifreq) /* Get IP address */
#define SIOCSLIFADDR     _SIOCW(0x000b, struct lifreq)  /* Set IP address */
#define SIOCGLIFDSTADDR  _SIOCWR(0x000c, struct lifreq) /* Get P-to-P address */
#define SIOCSLIFDSTADDR  _SIOCW(0x000d, struct lifreq)  /* Set P-to-P address */
#define SIOCGLIFBRDADDR  _SIOCWR(0x000e, struct lifreq) /* Get broadcast IP address */
#define SIOCSLIFBRDADDR  _SIOCW(0x000f, struct lifreq)  /* Set broadcast IP address */
#define SIOCGLIFNETMASK  _SIOCWR(0x0010, struct lifreq) /* Get network mask */
#define SIOCSLIFNETMASK  _SIOCW(0x0011, struct lifreq)  /* Set network mask */
#define SIOCGLIFMTU      _SIOCWR(0x0012, struct lifreq) /* Get MTU size */
#define SIOCIFAUTOCONF   _SIOCW(0x0013, struct lifreq)  /* Perform ICMPv6 auto-configuration */

/* Common interface control operations */

#define SIOCGIFHWADDR    _SIOCWR(0x0014, struct ifreq)          /* Get hardware address */
#define SIOCSIFHWADDR    _SIOCW(0x0015, struct ifreq)           /* Set hardware address */
#define SIOCDIFADDR      _IOC(_IOC_WRITE, _SIOCBASE, 0x0016, 0) /* Delete IP address (IPv4 and IPv6) */
#define SIOCGIFCOUNT     _SIOCR(0x0017, struct ifreq)           /* Get number of devices */
#define SIOCGIFCONF      _SIOCWR(0x0018, struct ifconf)         /* Return an interface list (IPv4) */
#define SIOCGLIFCONF     _SIOCWR(0x0019, struct lifconf)        /* Return an interface list (IPv6) */

#define SIOCGIFNAME      _SIOCWR(0x002A, struct ifreq) /* Get interface name string */
#define SIOCGIFINDEX     _SIOCWR(0x002B, struct ifreq) /* Get index based name string */
#define SIOCSIFNAME      _SIOCW(0x0034, struct ifreq)  /* Set interface name string*/

/* Interface flags */

#define SIOCSIFFLAGS     _SIOCW(0x001a, struct ifreq)  /* Sets the interface flags */
#define SIOCGIFFLAGS     _SIOCWR(0x001b, struct ifreq) /* Gets the interface flags */

#define SIOCGIPMSFILTER  _SIOCWR(0x001c, struct ip_msfilter) /* Retrieve source filter addresses */
#define SIOCSIPMSFILTER  _SIOCW(0x001d, struct ip_msfilter)  /* Set source filter content */

/* Routing table.  Argument is a reference to struct rtentry as defined in
 * include/net/route.h
 */

#define SIOCADDRT        _SIOCW(0x0021, struct rtentry) /* Add an entry to the routing table */
#define SIOCDELRT        _SIOCW(0x0022, struct rtentry) /* Delete an entry from the routing table */

/* MDIO/MCD *****************************************************************/

/* Receive notification via signal on
 * PHY state change
 */

#define SIOCMIINOTIFY    _SIOCW(0x0023, struct ifreq)

#define SIOCGMIIPHY      _SIOCWR(0x0024, struct ifreq) /* Get address of MII PHY in use */
#define SIOCGMIIREG      _SIOCWR(0x0025, struct ifreq) /* Get a MII register via MDIO */
#define SIOCSMIIREG      _SIOCW(0x0026, struct ifreq)  /* Set a MII register via MDIO */

/* Unix domain sockets ******************************************************/

/* Returns the amount of queued unread
 * data in the receive
 */

#define SIOCINQ          _SIOCR(0x0027, int)

/* TUN/TAP driver ***********************************************************/

#define TUNSETIFF        _SIOCWR(0x0028, struct ifreq) /* Set TUN/TAP interface */
#define TUNGETIFF        _SIOCR(0x0035, struct ifreq)  /* Get TUN/TAP interface */
#define TUNSETCARRIER    _SIOCW(0x0040, int)           /* Set TUN/TAP carrier state */

/* Telnet driver ************************************************************/

/* Create a Telnet sessions.
 * See include/nuttx/net/telnet.h
 */

#define SIOCTELNET       _SIOCWR(0x0029, struct telnet_session_s)

/* SocketCAN ****************************************************************/

#define SIOCGCANBITRATE    _SIOCWR(0x002C, struct ifreq) /* Get bitrate from a CAN controller */
#define SIOCSCANBITRATE    _SIOCW(0x002D, struct ifreq)  /* Set bitrate of a CAN controller */
#define SIOCACANEXTFILTER  _SIOCW(0x002E, struct ifreq)  /* Add hardware-level extended ID filter */
#define SIOCDCANEXTFILTER  _SIOCW(0x002F, struct ifreq)  /* Delete hardware-level extended ID filter */
#define SIOCACANSTDFILTER  _SIOCW(0x0030, struct ifreq)  /* Add hardware-level standard ID filter */
#define SIOCDCANSTDFILTER  _SIOCW(0x0031, struct ifreq)  /* Delete hardware-level standard ID filter */
#define SIOCCANRECOVERY    _SIOCW(0x0032, struct ifreq)  /* Recovery can, work only when bus-off state */
#define SIOCGCANSTATE      _SIOCWR(0x0041, struct ifreq) /* Get state from a CAN/LIN controller */
#define SIOCSCANSTATE      _SIOCW(0x0042, struct ifreq)  /* Set the LIN/CAN controller state */
#define SIOCGCANERRORS     _SIOCWR(0x0045, struct ifreq) /* Get CAN error counters and fault
                                                         * confinement state */
#define SIOCGCANTRSVSTATE  _SIOCWR(0x0046, struct ifreq) /* Get state from CAN transceiver */
#define SIOCSCANTRSVSTATE  _SIOCW(0x0047, struct ifreq)  /* Set the CAN transceiver state */
#define SIOCCANOFLUSH      _SIOCW(0x0048, struct ifreq)  /* Flush data written but not transmitted */

/* Network socket control ***************************************************/

#define SIOCDENYINETSOCK _SIOCW(0x003C, uint8_t) /* Deny network socket. */

/* Bridge calls *************************************************************/

#define SIOCBRADDBR        _IOC(_IOC_WRITE, _SIOCBASE, 0x0036, 0) /* Create new bridge device */
#define SIOCBRDELBR        _IOC(_IOC_WRITE, _SIOCBASE, 0x0037, 0) /* Remove bridge device */
#define SIOCBRADDIF        _SIOCW(0x0038, struct ifreq)           /* Add interface to bridge */
#define SIOCBRDELIF        _SIOCW(0x0039, struct ifreq)           /* Remove interface from bridge */
#define SIOCGIFBR          _SIOC(0x003A)                          /* Bridging support */
#define SIOCSIFBR          _SIOC(0x003B)                          /* Set bridging options */

/* ETH Tool calls ***********************************************************/

#define SIOCETHTOOL        _SIOCW(0x003D, struct ifreq) /* Ethtool interface */

/* TCP socket control *******************************************************/

/* Determine whether socket is at
 * out-of-band mark
 */

#define SIOCATMARK         _SIOCR(0x003E, int)

/* RSS notify recv cpu calls ************************************************/

#define SIOCNOTIFYRECVCPU  _SIOCW(0x003F, struct netdev_rss_s) /* RSS notify recv cpu */

/* VLAN control *************************************************************/

#define SIOCGIFVLAN        _SIOCWR(0x0043, struct vlan_ioctl_args) /* Get VLAN interface */
#define SIOCSIFVLAN        _SIOCW(0x0044, struct vlan_ioctl_args)  /* Set VLAN interface */

/* Device private ioctl calls ***********************************************/

/* These 16 ioctls are available to devices via the do_ioctl() device
 * vector. Each device should include this file and redefine these names
 * as their own. Because these are device dependent it is a good idea
 * _NOT_ to issue them to random objects and hope.
 */

#define SIOCDEVPRIVATE      _SIOC(0x00F0)  /* Start of device-private ioctl */

/* End of device-private ioctl */

#define SIOCDEVPRIVATE_END  (SIOCDEVPRIVATE + 15)

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

/* See include/net/if.h, include/net/route.h, and include/net/arp.h */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#endif /* __INCLUDE_NUTTX_NET_IOCTL_H */
