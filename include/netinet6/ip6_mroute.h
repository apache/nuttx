/****************************************************************************
 * include/netinet6/ip6_mroute.h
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

#ifndef __INCLUDE_NETINET6_IP6_MROUTE_H
#define __INCLUDE_NETINET6_IP6_MROUTE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>
#include <strings.h>
#include <netinet/in.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* IPv6 multicast routing socket options, level IPPROTO_IPV6.  They are
 * only accepted on a raw IPPROTO_ICMPV6 socket, see
 * Documentation/os/networking/ipforward_mcast.rst for the supported
 * subset.  The values are those of Linux.
 */

#define MRT6_BASE              200
#define MRT6_INIT              (MRT6_BASE)      /* Own the routing table */
#define MRT6_DONE              (MRT6_BASE + 1)  /* Release and flush it */
#define MRT6_ADD_MIF           (MRT6_BASE + 2)  /* Add a virtual interface */
#define MRT6_DEL_MIF           (MRT6_BASE + 3)  /* Delete a virtual interface */
#define MRT6_ADD_MFC           (MRT6_BASE + 4)  /* Add a forwarding entry */
#define MRT6_DEL_MFC           (MRT6_BASE + 5)  /* Delete a forwarding entry */
#define MRT6_VERSION           (MRT6_BASE + 6)  /* Get the version */
#define MRT6_ASSERT            (MRT6_BASE + 7)  /* Not supported */
#define MRT6_PIM               (MRT6_BASE + 8)  /* Not supported */
#define MRT6_TABLE             (MRT6_BASE + 9)  /* Not supported */
#define MRT6_ADD_MFC_PROXY     (MRT6_BASE + 10) /* Add an entry by parent */
#define MRT6_DEL_MFC_PROXY     (MRT6_BASE + 11) /* Delete an entry by parent */
#define MRT6_FLUSH             (MRT6_BASE + 12) /* Flush entries and/or mifs */
#define MRT6_MAX               (MRT6_BASE + 12)

/* Flags of MRT6_FLUSH */

#define MRT6_FLUSH_MFC         1  /* Flush the forwarding entries */
#define MRT6_FLUSH_MFC_STATIC  2  /* Flush the static entries (none) */
#define MRT6_FLUSH_MIFS        4  /* Flush the virtual interfaces */
#define MRT6_FLUSH_MIFS_STATIC 8  /* Flush the static mifs (none) */

/* Virtual interfaces */

#define MAXMIFS                32
#define ALL_MIFS               ((mifi_t)(-1))

/* Flag of struct mif6ctl, not supported */

#define MIFF_REGISTER          0x1  /* PIM register mif */

/* Sets of interfaces, for mf6cc_ifset */

#ifndef IF_SETSIZE
#  define IF_SETSIZE           256
#endif

#define NIFBITS                (sizeof(if_mask) * 8)

#define IF_SET(n, p)   ((p)->ifs_bits[(n) / NIFBITS] |= (1 << ((n) % NIFBITS)))
#define IF_CLR(n, p)   ((p)->ifs_bits[(n) / NIFBITS] &= ~(1 << ((n) % NIFBITS)))
#define IF_ISSET(n, p) ((p)->ifs_bits[(n) / NIFBITS] & (1 << ((n) % NIFBITS)))
#define IF_COPY(f, t)  bcopy(f, t, sizeof(*(f)))
#define IF_ZERO(p)     bzero(p, sizeof(*(p)))

/****************************************************************************
 * Public Types
 ****************************************************************************/

typedef unsigned long  mifbitmap_t;
typedef unsigned short mifi_t;
typedef uint32_t       if_mask;

typedef struct if_set
{
  if_mask ifs_bits[(IF_SETSIZE + 31) / 32];
} if_set;

/* Argument of MRT6_ADD_MIF */

struct mif6ctl
{
  mifi_t        mif6c_mifi;      /* Index of the mif */
  unsigned char mif6c_flags;     /* Must be zero */
  unsigned char vifc_threshold;  /* TTL threshold, ignored */
  uint16_t      mif6c_pifi;      /* Interface index */
  unsigned int  vifc_rate_limit; /* Rate limit, ignored */
};

/* Argument of MRT6_ADD_MFC, MRT6_DEL_MFC and their _PROXY variants */

struct mf6cctl
{
  struct sockaddr_in6 mf6cc_origin;   /* Source, must be :: */
  struct sockaddr_in6 mf6cc_mcastgrp; /* Group */
  mifi_t              mf6cc_parent;   /* Mif the group arrives on */
  struct if_set       mf6cc_ifset;    /* Mifs to forward to */
};

#endif /* __INCLUDE_NETINET6_IP6_MROUTE_H */
