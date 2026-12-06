/****************************************************************************
 * include/nuttx/net/netfwd_mcast.h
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

#ifndef __INCLUDE_NUTTX_NET_NETFWD_MCAST_H
#define __INCLUDE_NUTTX_NET_NETFWD_MCAST_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/socket.h>
#include <stdint.h>
#include <net/if.h>

#ifdef CONFIG_NET_IPFORWARD_MULTICAST

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* The argument of the SIOCADDMCFWD and SIOCDELMCFWD ioctl commands.  The
 * forwarding entry of a multicast group lists the egress interfaces that
 * packets for the group are forwarded through.
 */

struct netfwd_mcastreq_s
{
  struct sockaddr_storage imr_group;            /* Group, AF_INET or AF_INET6 */
  char                    imr_ifname[IFNAMSIZ]; /* Name of the egress interface */
  uint32_t                imr_lifetime;         /* Lifetime of the entry in
                                                 * seconds, zero for no expiry.
                                                 * Only used to add */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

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

int netfwd_mcast_ioctl(int cmd, unsigned long arg);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_NET_IPFORWARD_MULTICAST */
#endif /* __INCLUDE_NUTTX_NET_NETFWD_MCAST_H */
