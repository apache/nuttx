/****************************************************************************
 * net/netforward/netfwd_mroute.c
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
#include <sys/prctl.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <netinet/in.h>
#include <netinet/ip_mroute.h>
#include <netinet6/ip6_mroute.h>

#include <nuttx/sched.h>
#include <nuttx/net/net.h>
#include <nuttx/net/ip.h>

#include "netdev/netdev.h"
#include "netforward/netforward.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The version that MRT_VERSION and MRT6_VERSION return, as on Linux */

#define NETFWD_MROUTE_VERSION 0x0305

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netfwd_mroute_version
 *
 * Description:
 *   Return the version for MRT_VERSION and MRT6_VERSION.  As on Linux, at
 *   most sizeof(int) bytes are returned.
 *
 ****************************************************************************/

static int netfwd_mroute_version(FAR void *value, FAR socklen_t *value_len)
{
  int version = NETFWD_MROUTE_VERSION;

  if (*value_len > sizeof(int))
    {
      *value_len = sizeof(int);
    }

  memcpy(value, &version, *value_len);
  return OK;
}

#ifdef CONFIG_NET_IPv4
/****************************************************************************
 * Name: netfwd_mroute_ipv4_mfc
 *
 * Description:
 *   Add or delete a (*,G) entry for MRT_ADD_MFC, MRT_DEL_MFC and their
 *   _PROXY variants.
 *
 ****************************************************************************/

static int netfwd_mroute_ipv4_mfc(int option, FAR const void *value,
                                  socklen_t value_len)
{
  struct mfcctl mfc;
  in_addr_t group;
  int matchparent;

  if (value_len != sizeof(struct mfcctl))
    {
      return -EINVAL;
    }

  memcpy(&mfc, value, sizeof(struct mfcctl));
  group = mfc.mfcc_mcastgrp.s_addr;

  /* The _PROXY options also match the parent of the entry, as on Linux.
   * The others take the first entry of the group, whatever its parent.
   */

  if (option == MRT_ADD_MFC_PROXY || option == MRT_DEL_MFC_PROXY)
    {
      matchparent = mfc.mfcc_parent;
    }
  else
    {
      matchparent = NETFWD_MCAST_ANYPARENT;
    }

  /* Only (*,G) entries are supported: no source, and a group */

  if (mfc.mfcc_origin.s_addr != INADDR_ANY || group == INADDR_ANY)
    {
      return -EOPNOTSUPP;
    }

  if (option == MRT_DEL_MFC || option == MRT_DEL_MFC_PROXY)
    {
      return netfwd_mcast_delmfc(AF_INET, &group, matchparent);
    }

  if (mfc.mfcc_parent >= MAXVIFS)
    {
      return -ENFILE;
    }

  /* The thresholds are mfcc_ttls, as on Linux: a packet is forwarded to a
   * vif if its TTL is above its threshold, and 0 and 255 mean that the
   * vif is not used.
   */

  return netfwd_mcast_addmfc(AF_INET, &group, mfc.mfcc_parent,
                             matchparent, mfc.mfcc_ttls);
}
#endif /* CONFIG_NET_IPv4 */

#ifdef CONFIG_NET_IPv6
/****************************************************************************
 * Name: netfwd_mroute_ipv6_isany
 *
 * Description:
 *   Check if an IPv6 address is the unspecified address ::.
 *
 ****************************************************************************/

static bool netfwd_mroute_ipv6_isany(FAR const net_ipv6addr_t addr)
{
  int i;

  for (i = 0; i < 8; i++)
    {
      if (addr[i] != 0)
        {
          return false;
        }
    }

  return true;
}

/****************************************************************************
 * Name: netfwd_mroute_ipv6_mfc
 *
 * Description:
 *   Add or delete a (*,G) entry for MRT6_ADD_MFC, MRT6_DEL_MFC and their
 *   _PROXY variants.
 *
 ****************************************************************************/

static int netfwd_mroute_ipv6_mfc(int option, FAR const void *value,
                                  socklen_t value_len)
{
  struct mf6cctl mfc;
  net_ipv6addr_t origin;
  net_ipv6addr_t group;
  uint8_t ttls[MAXMIFS];
  int matchparent;
  int i;

  if (value_len < sizeof(struct mf6cctl))
    {
      return -EINVAL;
    }

  memcpy(&mfc, value, sizeof(struct mf6cctl));
  memcpy(origin, &mfc.mf6cc_origin.sin6_addr, sizeof(net_ipv6addr_t));
  memcpy(group, &mfc.mf6cc_mcastgrp.sin6_addr, sizeof(net_ipv6addr_t));

  /* The _PROXY options also match the parent of the entry, as on Linux.
   * The others take the first entry of the group, whatever its parent.
   */

  if (option == MRT6_ADD_MFC_PROXY || option == MRT6_DEL_MFC_PROXY)
    {
      matchparent = mfc.mf6cc_parent;
    }
  else
    {
      matchparent = NETFWD_MCAST_ANYPARENT;
    }

  /* Only (*,G) entries are supported: no source, and a group */

  if (!netfwd_mroute_ipv6_isany(origin) || netfwd_mroute_ipv6_isany(group))
    {
      return -EOPNOTSUPP;
    }

  if (option == MRT6_DEL_MFC || option == MRT6_DEL_MFC_PROXY)
    {
      return netfwd_mcast_delmfc(AF_INET6, group, matchparent);
    }

  if (mfc.mf6cc_parent >= MAXMIFS)
    {
      return -ENFILE;
    }

  /* The mifs in the set are forwarded to, as with a TTL threshold of 1 on
   * Linux.  Bits from MAXMIFS on are ignored.
   */

  for (i = 0; i < MAXMIFS; i++)
    {
      ttls[i] = IF_ISSET(i, &mfc.mf6cc_ifset) ? 1 : 0;
    }

  return netfwd_mcast_addmfc(AF_INET6, group, mfc.mf6cc_parent,
                             matchparent, ttls);
}
#endif /* CONFIG_NET_IPv6 */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_NET_IPv4
/****************************************************************************
 * Name: netfwd_mroute_ipv4_set
 *
 * Description:
 *   Check the owner and set an MRT_* option.  The lock of the table is
 *   held, and for MRT_ADD_VIF the device list lock too.
 *
 ****************************************************************************/

static int netfwd_mroute_ipv4_set(FAR const void *owner, int option,
                                  FAR const void *value,
                                  socklen_t value_len)
{
  struct vifctl vif;
  int flags;

  /* As on Linux, the owner can set every option.  Another socket needs
   * PR_CAP_ADMIN, the capability to act outside one's own process, and it
   * cannot release the routing with MRT_DONE.  MRT_INIT is not checked
   * here: it fails with EADDRINUSE when there is an owner.  The lock of the
   * table is held, so the check and the change that follows cannot be
   * separated.
   */

  if (option != MRT_INIT && !netfwd_mcast_isowner(AF_INET, owner) &&
      (option == MRT_DONE || !nxsched_capable(PR_CAP_ADMIN)))
    {
      return -EACCES;
    }

  switch (option)
    {
      case MRT_INIT:
        if (value_len != sizeof(int))
          {
            return -EINVAL;
          }

        return netfwd_mcast_init(AF_INET, owner);

      case MRT_DONE:
        return netfwd_mcast_done(AF_INET, owner);

      case MRT_ADD_VIF:
      case MRT_DEL_VIF:
        if (value_len != sizeof(struct vifctl))
          {
            return -EINVAL;
          }

        memcpy(&vif, value, sizeof(struct vifctl));
        if (vif.vifc_vifi >= MAXVIFS)
          {
            return -ENFILE;
          }

        if (option == MRT_DEL_VIF)
          {
            return netfwd_mcast_delvif(AF_INET, vif.vifc_vifi);
          }

        /* Only interfaces given by their index are supported.  The
         * threshold of the vif, vifc_threshold, is not used for forwarding
         * on Linux either: the entries have their own.
         */

        if (vif.vifc_flags != VIFF_USE_IFINDEX)
          {
            return -EINVAL;
          }

        return netfwd_mcast_addvif(AF_INET, vif.vifc_vifi,
                                   vif.vifc_lcl_ifindex);

      case MRT_ADD_MFC:
      case MRT_DEL_MFC:
      case MRT_ADD_MFC_PROXY:
      case MRT_DEL_MFC_PROXY:
        return netfwd_mroute_ipv4_mfc(option, value, value_len);

      case MRT_FLUSH:
        if (value_len != sizeof(int))
          {
            return -EINVAL;
          }

        memcpy(&flags, value, sizeof(int));
        return netfwd_mcast_flush(AF_INET, (flags & MRT_FLUSH_MFC) != 0,
                                  (flags & MRT_FLUSH_VIFS) != 0);

      default:

        /* MRT_VERSION cannot be set.  MRT_ASSERT, MRT_PIM and MRT_TABLE
         * are not supported.
         */

        return -ENOPROTOOPT;
    }
}

/****************************************************************************
 * Name: netfwd_mroute_setsockopt
 *
 * Description:
 *   Set an MRT_* option.  See netforward.h.
 *
 ****************************************************************************/

int netfwd_mroute_setsockopt(FAR struct socket *psock, int option,
                             FAR const void *value, socklen_t value_len)
{
  bool devlock = option == MRT_ADD_VIF;
  int ret;

  /* Only a raw IPPROTO_IGMP socket can configure IPv4 multicast routing */

  if (psock->s_domain != PF_INET || psock->s_type != SOCK_RAW ||
      psock->s_proto != IPPROTO_IGMP)
    {
      return -EOPNOTSUPP;
    }

  /* A vif needs the device list lock, which is taken before the lock of the
   * table.  Both are held until the change is done.
   */

  if (devlock)
    {
      netdev_list_lock();
    }

  netfwd_mcast_lock();
  ret = netfwd_mroute_ipv4_set(psock->s_conn, option, value, value_len);
  netfwd_mcast_unlock();

  if (devlock)
    {
      netdev_list_unlock();
    }

  return ret;
}

/****************************************************************************
 * Name: netfwd_mroute_getsockopt
 *
 * Description:
 *   Get an MRT_* option.  See netforward.h.
 *
 ****************************************************************************/

int netfwd_mroute_getsockopt(FAR struct socket *psock, int option,
                             FAR void *value, FAR socklen_t *value_len)
{
  if (psock->s_domain != PF_INET || psock->s_type != SOCK_RAW ||
      psock->s_proto != IPPROTO_IGMP)
    {
      return -EOPNOTSUPP;
    }

  if (option == MRT_VERSION)
    {
      return netfwd_mroute_version(value, value_len);
    }

  return -ENOPROTOOPT;
}
#endif /* CONFIG_NET_IPv4 */

#ifdef CONFIG_NET_IPv6
/****************************************************************************
 * Name: netfwd_mroute_ipv6_set
 *
 * Description:
 *   Check the owner and set an MRT6_* option.  The lock of the table is
 *   held, and for MRT6_ADD_MIF the device list lock too.
 *
 ****************************************************************************/

static int netfwd_mroute_ipv6_set(FAR const void *owner, int option,
                                  FAR const void *value,
                                  socklen_t value_len)
{
  struct mif6ctl mif;
  mifi_t mifi;
  int flags;

  /* As on Linux, the owner can set every option.  Another socket needs
   * PR_CAP_ADMIN and cannot release the routing with MRT6_DONE.  The lock
   * of the table is held, so the check and the change that follows cannot
   * be separated.
   */

  if (option != MRT6_INIT && !netfwd_mcast_isowner(AF_INET6, owner) &&
      (option == MRT6_DONE || !nxsched_capable(PR_CAP_ADMIN)))
    {
      return -EACCES;
    }

  switch (option)
    {
      case MRT6_INIT:
        if (value_len < sizeof(int))
          {
            return -EINVAL;
          }

        return netfwd_mcast_init(AF_INET6, owner);

      case MRT6_DONE:
        return netfwd_mcast_done(AF_INET6, owner);

      case MRT6_ADD_MIF:
        if (value_len < sizeof(struct mif6ctl))
          {
            return -EINVAL;
          }

        memcpy(&mif, value, sizeof(struct mif6ctl));
        if (mif.mif6c_mifi >= MAXMIFS)
          {
            return -ENFILE;
          }

        /* Only interfaces given by their index, flags 0, are supported */

        if (mif.mif6c_flags != 0)
          {
            return -EINVAL;
          }

        return netfwd_mcast_addvif(AF_INET6, mif.mif6c_mifi,
                                   mif.mif6c_pifi);

      case MRT6_DEL_MIF:

        /* The argument is only the index of the mif.  An index out of
         * range fails like a mif that does not exist, as on Linux.
         */

        if (value_len < sizeof(mifi_t))
          {
            return -EINVAL;
          }

        memcpy(&mifi, value, sizeof(mifi_t));
        return netfwd_mcast_delvif(AF_INET6, mifi);

      case MRT6_ADD_MFC:
      case MRT6_DEL_MFC:
      case MRT6_ADD_MFC_PROXY:
      case MRT6_DEL_MFC_PROXY:
        return netfwd_mroute_ipv6_mfc(option, value, value_len);

      case MRT6_FLUSH:
        if (value_len != sizeof(int))
          {
            return -EINVAL;
          }

        memcpy(&flags, value, sizeof(int));
        return netfwd_mcast_flush(AF_INET6, (flags & MRT6_FLUSH_MFC) != 0,
                                  (flags & MRT6_FLUSH_MIFS) != 0);

      default:

        /* MRT6_VERSION cannot be set.  MRT6_ASSERT, MRT6_PIM and
         * MRT6_TABLE are not supported.
         */

        return -ENOPROTOOPT;
    }
}

/****************************************************************************
 * Name: netfwd_mroute6_setsockopt
 *
 * Description:
 *   Set an MRT6_* option.  See netforward.h.
 *
 ****************************************************************************/

int netfwd_mroute6_setsockopt(FAR struct socket *psock, int option,
                              FAR const void *value, socklen_t value_len)
{
  bool devlock = option == MRT6_ADD_MIF;
  int ret;

  /* Only a raw IPPROTO_ICMPV6 socket can configure IPv6 multicast
   * routing.
   */

  if (psock->s_domain != PF_INET6 || psock->s_type != SOCK_RAW ||
      psock->s_proto != IPPROTO_ICMPV6)
    {
      return -EOPNOTSUPP;
    }

  /* A mif needs the device list lock, which is taken before the lock of the
   * table.  Both are held until the change is done.
   */

  if (devlock)
    {
      netdev_list_lock();
    }

  netfwd_mcast_lock();
  ret = netfwd_mroute_ipv6_set(psock->s_conn, option, value, value_len);
  netfwd_mcast_unlock();

  if (devlock)
    {
      netdev_list_unlock();
    }

  return ret;
}

/****************************************************************************
 * Name: netfwd_mroute6_getsockopt
 *
 * Description:
 *   Get an MRT6_* option.  See netforward.h.
 *
 ****************************************************************************/

int netfwd_mroute6_getsockopt(FAR struct socket *psock, int option,
                              FAR void *value, FAR socklen_t *value_len)
{
  if (psock->s_domain != PF_INET6 || psock->s_type != SOCK_RAW ||
      psock->s_proto != IPPROTO_ICMPV6)
    {
      return -EOPNOTSUPP;
    }

  if (option == MRT6_VERSION)
    {
      return netfwd_mroute_version(value, value_len);
    }

  return -ENOPROTOOPT;
}
#endif /* CONFIG_NET_IPv6 */
