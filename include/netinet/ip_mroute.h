/****************************************************************************
 * include/netinet/ip_mroute.h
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

#ifndef __INCLUDE_NETINET_IP_MROUTE_H
#define __INCLUDE_NETINET_IP_MROUTE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <netinet/in.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* IPv4 multicast routing socket options, level IPPROTO_IP.  They are only
 * accepted on a raw IPPROTO_IGMP socket, see
 * Documentation/os/networking/ipforward_mcast.rst for the supported
 * subset.  The values are those of Linux.
 */

#define MRT_BASE              200
#define MRT_INIT              (MRT_BASE)      /* Own the routing table */
#define MRT_DONE              (MRT_BASE + 1)  /* Release and flush it */
#define MRT_ADD_VIF           (MRT_BASE + 2)  /* Add a virtual interface */
#define MRT_DEL_VIF           (MRT_BASE + 3)  /* Delete a virtual interface */
#define MRT_ADD_MFC           (MRT_BASE + 4)  /* Add a forwarding entry */
#define MRT_DEL_MFC           (MRT_BASE + 5)  /* Delete a forwarding entry */
#define MRT_VERSION           (MRT_BASE + 6)  /* Get the version */
#define MRT_ASSERT            (MRT_BASE + 7)  /* Not supported */
#define MRT_PIM               (MRT_BASE + 8)  /* Not supported */
#define MRT_TABLE             (MRT_BASE + 9)  /* Not supported */
#define MRT_ADD_MFC_PROXY     (MRT_BASE + 10) /* Add an entry by parent */
#define MRT_DEL_MFC_PROXY     (MRT_BASE + 11) /* Delete an entry by parent */
#define MRT_FLUSH             (MRT_BASE + 12) /* Flush entries and/or vifs */
#define MRT_MAX               (MRT_BASE + 12)

/* Flags of MRT_FLUSH */

#define MRT_FLUSH_MFC         1  /* Flush the forwarding entries */
#define MRT_FLUSH_MFC_STATIC  2  /* Flush the static entries (none) */
#define MRT_FLUSH_VIFS        4  /* Flush the virtual interfaces */
#define MRT_FLUSH_VIFS_STATIC 8  /* Flush the static vifs (none) */

/* Virtual interfaces */

#define MAXVIFS               32
#define ALL_VIFS              ((vifi_t)(-1))

#define VIFM_SET(n, m)        ((m) |= (1 << (n)))
#define VIFM_CLR(n, m)        ((m) &= ~(1 << (n)))
#define VIFM_ISSET(n, m)      ((m) & (1 << (n)))
#define VIFM_CLRALL(m)        ((m) = 0)
#define VIFM_COPY(mfrom, mto) ((mto) = (mfrom))
#define VIFM_SAME(m1, m2)     ((m1) == (m2))

/* Flags of struct vifctl.  Only VIFF_USE_IFINDEX is supported. */

#define VIFF_TUNNEL           0x1  /* IPIP tunnel */
#define VIFF_SRCRT            0x2  /* Source route */
#define VIFF_REGISTER         0x4  /* PIM register vif */
#define VIFF_USE_IFINDEX      0x8  /* Use vifc_lcl_ifindex */

/****************************************************************************
 * Public Types
 ****************************************************************************/

typedef unsigned long  vifbitmap_t;
typedef unsigned short vifi_t;

/* Argument of MRT_ADD_VIF and MRT_DEL_VIF */

struct vifctl
{
  vifi_t        vifc_vifi;            /* Index of the vif */
  unsigned char vifc_flags;           /* VIFF_* flags */
  unsigned char vifc_threshold;       /* TTL threshold, ignored */
  unsigned int  vifc_rate_limit;      /* Rate limit, ignored */
  union
  {
    struct in_addr vifc_lcl_addr;     /* Local address, not supported */
    int            vifc_lcl_ifindex;  /* Interface index */
  };
  struct in_addr vifc_rmt_addr;       /* Tunnel address, not supported */
};

/* Argument of MRT_ADD_MFC, MRT_DEL_MFC and their _PROXY variants */

struct mfcctl
{
  struct in_addr mfcc_origin;         /* Source, must be INADDR_ANY */
  struct in_addr mfcc_mcastgrp;       /* Group */
  vifi_t         mfcc_parent;         /* Vif the group arrives on */
  unsigned char  mfcc_ttls[MAXVIFS];  /* 1: forward to the vif; 0 or 255:
                                       * don't */
  unsigned int   mfcc_pkt_cnt;        /* Ignored */
  unsigned int   mfcc_byte_cnt;       /* Ignored */
  unsigned int   mfcc_wrong_if;       /* Ignored */
  int            mfcc_expire;         /* Ignored */
};

#endif /* __INCLUDE_NETINET_IP_MROUTE_H */
