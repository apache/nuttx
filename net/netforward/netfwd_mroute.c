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
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <netinet/in.h>
#include <netinet/ip_mroute.h>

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

#ifdef CONFIG_NET_IPv4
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
