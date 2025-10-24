/****************************************************************************
 * net/ipfilter/ipfilter.c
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

#include <nuttx/debug.h>

#include <nuttx/atomic.h>
#include <nuttx/clock.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/net/icmpv6.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/tcp.h>
#include <nuttx/net/udp.h>
#include <nuttx/queue.h>

#include "icmp/icmp.h"
#include "icmpv6/icmpv6.h"
#include "ipfilter/ipfilter.h"
#include "utils/utils.h"

#ifdef CONFIG_NET_IPFILTER

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define SPORT_MATCH(entry, sport) \
  (((sport) >= (entry)->match.tcpudp.sports[0] && \
    (sport) <= (entry)->match.tcpudp.sports[1]) ^ (entry)->inv_sport)

#define DPORT_MATCH(entry, dport) \
  (((dport) >= (entry)->match.tcpudp.dports[0] && \
    (dport) <= (entry)->match.tcpudp.dports[1]) ^ (entry)->inv_dport)

#define ICMP_MATCH(entry, icmphdr) \
  (((entry)->match.icmp.type == 0xFF || \
    (entry)->match.icmp.type == (icmphdr)->type) ^ (entry)->inv_icmp)

/* Getting L4 header from IPv4/IPv6 header. */

#define IPv4_L4HDR(ipv4) \
  ((FAR void *)((FAR uint8_t *)(ipv4) + (((ipv4)->vhl & IPv4_HLMASK) << 2)))

#define IPv6_L4HDR(ipv6, proto) \
  ((FAR void *)(net_ipv6_payload((FAR struct ipv6_hdr_s *)(ipv6), &(proto))))

/* Per-chain atomic metadata: protocol interest mask + default target.
 * Zero represents an empty chain with default ACCEPT.
 */

#define IPFILTER_PROTO_TCP          (1u << 0)
#define IPFILTER_PROTO_UDP          (1u << 1)
#define IPFILTER_PROTO_ICMP         (1u << 2)
#define IPFILTER_PROTO_ICMP6        (1u << 3)
#define IPFILTER_PROTO_OTHER        (1u << 4)
#define IPFILTER_PROTO_ALL          (IPFILTER_PROTO_TCP | \
                                     IPFILTER_PROTO_UDP | \
                                     IPFILTER_PROTO_ICMP | \
                                     IPFILTER_PROTO_ICMP6 | \
                                     IPFILTER_PROTO_OTHER)

#define IPFILTER_META_TARGET_SHIFT  8
#define IPFILTER_META_TARGET_ACCEPT (0u << IPFILTER_META_TARGET_SHIFT)
#define IPFILTER_META_TARGET_DROP   (1u << IPFILTER_META_TARGET_SHIFT)
#define IPFILTER_META_TARGET_REJECT (2u << IPFILTER_META_TARGET_SHIFT)
#define IPFILTER_META_TARGET_MASK   (3u << IPFILTER_META_TARGET_SHIFT)

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_NET_IPv4
static sq_queue_t g_ipv4_filters[IPFILTER_CHAIN_MAX];
static atomic_t g_ipv4_meta[IPFILTER_CHAIN_MAX];
#endif
#ifdef CONFIG_NET_IPv6
static sq_queue_t g_ipv6_filters[IPFILTER_CHAIN_MAX];
static atomic_t g_ipv6_meta[IPFILTER_CHAIN_MAX];
#endif

/* The packet path walks the filter lists under the lock of its own device
 * only, so the lists need their own lock against ipfilter_cfg_replace().
 */

static mutex_t g_ipfilter_lock = NXMUTEX_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline_function uint32_t ipfilter_proto_bit(uint8_t proto)
{
  switch (proto)
    {
      case IP_PROTO_TCP:
        return IPFILTER_PROTO_TCP;

      case IP_PROTO_UDP:
        return IPFILTER_PROTO_UDP;

      case IP_PROTO_ICMP:
        return IPFILTER_PROTO_ICMP;

      case IP_PROTO_ICMP6:
        return IPFILTER_PROTO_ICMP6;

      default:
        return IPFILTER_PROTO_OTHER;
    }
}

static inline_function uint32_t
ipfilter_entry_proto_mask(FAR const struct ipfilter_entry_s *entry)
{
  uint32_t bit;

  if (entry->proto == 0)
    {
      return IPFILTER_PROTO_ALL;
    }

  bit = ipfilter_proto_bit(entry->proto);
  if (entry->inv_proto)
    {
      if (bit == IPFILTER_PROTO_OTHER)
        {
          return IPFILTER_PROTO_ALL;
        }

      return IPFILTER_PROTO_ALL & ~bit;
    }

  return bit;
}

static inline_function uint32_t ipfilter_encode_target(int8_t target)
{
  if (target == IPFILTER_TARGET_DROP)
    {
      return IPFILTER_META_TARGET_DROP;
    }

  if (target == IPFILTER_TARGET_REJECT)
    {
      return IPFILTER_META_TARGET_REJECT;
    }

  return IPFILTER_META_TARGET_ACCEPT;
}

static inline_function int ipfilter_decode_target(uint32_t meta)
{
  switch (meta & IPFILTER_META_TARGET_MASK)
    {
      case IPFILTER_META_TARGET_DROP:
        return IPFILTER_TARGET_DROP;

      case IPFILTER_META_TARGET_REJECT:
        return IPFILTER_TARGET_REJECT;

      default:
        return IPFILTER_TARGET_ACCEPT;
    }
}

static bool
ipfilter_entry_is_unconditional(sa_family_t family,
                                FAR const struct ipfilter_entry_s *entry)
{
  if (entry->indev != NULL || entry->outdev != NULL ||
      entry->proto != 0 || entry->inv_proto ||
      entry->match_tcpudp || entry->match_icmp ||
      entry->match_flags || entry->match_limit ||
      entry->inv_srcip || entry->inv_dstip)
    {
      return false;
    }

#ifdef CONFIG_NET_IPv4
  if (family == PF_INET)
    {
      FAR const struct ipv4_filter_entry_s *f =
        (FAR const struct ipv4_filter_entry_s *)entry;

      return f->smsk == 0 && f->dmsk == 0;
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (family == PF_INET6)
    {
      FAR const struct ipv6_filter_entry_s *f =
        (FAR const struct ipv6_filter_entry_s *)entry;
      int i;

      for (i = 0; i < 8; i++)
        {
          if ((f->smsk[i] | f->dmsk[i]) != 0)
            {
              return false;
            }
        }

      return true;
    }
#endif

  return false;
}

static uint32_t ipfilter_chain_meta(sa_family_t family,
                                    FAR const sq_queue_t *queue)
{
  FAR const struct ipfilter_entry_s *tail;
  FAR const sq_entry_t *entry;
  FAR const sq_entry_t *stop = NULL;
  uint32_t mask = 0;
  int8_t def_target = IPFILTER_TARGET_ACCEPT;

  if (sq_empty(queue))
    {
      return IPFILTER_META_TARGET_ACCEPT;
    }

  tail = (FAR const struct ipfilter_entry_s *)sq_tail(queue);
  if (ipfilter_entry_is_unconditional(family, tail))
    {
      def_target = tail->target;
      stop = (FAR const sq_entry_t *)tail;
    }

  sq_for_every(queue, entry)
    {
      FAR const struct ipfilter_entry_s *filter =
        (FAR const struct ipfilter_entry_s *)entry;

      if (entry == stop)
        {
          break;
        }

      mask |= ipfilter_entry_proto_mask(filter);
    }

  return mask | ipfilter_encode_target(def_target);
}

/****************************************************************************
 * Name: ipfilter_match_device
 *
 * Description:
 *   Match the packet with the filter entries on devices.
 *
 * Input Parameters:
 *   entry  - The filter entry to match
 *   indev  - The network device that the packet comes from
 *   outdev - The network device that the packet goes to
 *
 * Returned Value:
 *   true  - The input packet is matched
 *   false - The input packet is not matched
 *
 ****************************************************************************/

static bool ipfilter_match_device(FAR const struct ipfilter_entry_s *entry,
                                  FAR const struct net_driver_s *indev,
                                  FAR const struct net_driver_s *outdev)
{
  bool matched;

  if (indev != NULL && entry->indev != NULL)
    {
      matched = (indev == entry->indev) ^ entry->inv_indev;
      if (!matched)
        {
          return false;
        }
    }

  if (outdev != NULL && entry->outdev != NULL)
    {
      matched = (outdev == entry->outdev) ^ entry->inv_outdev;
      if (!matched)
        {
          return false;
        }
    }

  return true;
}

/****************************************************************************
 * Name: ipfilter_match_limit
 *
 * Description:
 *   Match the rate limit of the filter entry (iptables -m limit), with a
 *   token bucket.  The credit grows with time up to the burst, and each
 *   matched packet spends the cost of one packet.  Without enough credit
 *   the entry does not match, and the next entry of the chain applies.
 *
 * Input Parameters:
 *   entry - The filter entry to match
 *
 * Returned Value:
 *   true  - The packet is in the rate, or the entry has no rate limit
 *   false - The packet is over the rate
 *
 ****************************************************************************/

static bool ipfilter_match_limit(FAR struct ipfilter_entry_s *entry)
{
  uint64_t add;
  clock_t now;

  if (!entry->match_limit)
    {
      return true;
    }

  now = clock_systime_ticks();
  add = now - entry->prev;
  add *= IPFILTER_LIMIT_SCALE;
  entry->prev = now;

  if (add >= entry->credit_cap - entry->credit)
    {
      entry->credit = entry->credit_cap;
    }
  else
    {
      entry->credit += add;
    }

  if (entry->credit < entry->cost)
    {
      return false;
    }

  entry->credit -= entry->cost;
  return true;
}

/****************************************************************************
 * Name: ipfilter_match_proto
 *
 * Description:
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

static bool ipfilter_match_proto(FAR const struct ipfilter_entry_s *entry,
                                 FAR const void *l4hdr, uint8_t proto)
{
  bool matched;

  if (entry->proto)
    {
      matched = (entry->proto == proto) ^ entry->inv_proto;
      if (!matched)
        {
          return false;
        }
    }

  if (entry->inv_proto)
    {
      /* Cannot match port/type for inversed proto, just success. */

      return true;
    }

  switch (proto)
    {
      case IP_PROTO_TCP:
        if (entry->match_flags)
          {
            FAR const struct tcp_hdr_s *tcp = l4hdr;

            if (!(((tcp->flags & entry->flg_mask) == entry->flg_cmp) ^
                  entry->inv_flags))
              {
                return false;
              }
          }

        /* Fall through to the port match. */

      case IP_PROTO_UDP:
        if (entry->match_tcpudp)
          {
            /* Ports in TCP & UDP headers have same offset. */

            FAR const struct udp_hdr_s *udp = l4hdr;

            return SPORT_MATCH(entry, NTOHS(udp->srcport)) &&
                   DPORT_MATCH(entry, NTOHS(udp->destport));
          }
        break;

      case IP_PROTO_ICMP:
        if (entry->match_icmp)
          {
            FAR const struct icmp_hdr_s *icmp = l4hdr;

            return ICMP_MATCH(entry, icmp);
          }
        break;

      case IP_PROTO_ICMP6:
        if (entry->match_icmp)
          {
            FAR const struct icmpv6_hdr_s *icmpv6 = l4hdr;

            return ICMP_MATCH(entry, icmpv6);
          }
        break;

      default:
        break;
    }

  return true;
}

/****************************************************************************
 * Name: ipv4_filter_match / ipv6_filter_match
 *
 * Description:
 *   Match the input packet with the filter entries in the specified chain.
 *
 * Input Parameters:
 *   indev     - The network device that the packet comes from
 *   outdev    - The network device that the packet goes to
 *   ipv4/ipv6 - The IPv4/IPv6 header
 *   chain     - The chain to match the filter entries
 *
 * Returned Value:
 *   IPFILTER_TARGET_ACCEPT(0)  - The input packet is accepted
 *   IPFILTER_TARGET_DROP(-1)   - The input packet needs to be dropped
 *   IPFILTER_TARGET_REJECT(-2) - The input packet is rejected
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv4
static int ipv4_filter_match(FAR const struct net_driver_s *indev,
                             FAR const struct net_driver_s *outdev,
                             FAR const struct ipv4_hdr_s *ipv4,
                             enum ipfilter_chain_e chain)
{
  FAR struct ipv4_filter_entry_s *filter;
  FAR const sq_queue_t *queue = &g_ipv4_filters[chain];
  FAR const sq_entry_t *entry;
  FAR const void *l4hdr;
  in_addr_t srcip;
  in_addr_t dstip;
  uint32_t meta;
  bool matched;
  int ret = IPFILTER_TARGET_ACCEPT;

  /* Handle unexpected status, return ACCEPT to indicate doing nothing. */

  if ((indev == NULL && outdev == NULL) || ipv4 == NULL)
    {
      return IPFILTER_TARGET_ACCEPT;
    }

  /* Fast path: skip header parsing, mutex lock, and rule scan when the
   * chain has no non-default rule matching this packet's L4 protocol.
   */

  meta = atomic_read_acquire(&g_ipv4_meta[chain]);
  if ((meta & ipfilter_proto_bit(ipv4->proto)) == 0)
    {
      return ipfilter_decode_target(meta);
    }

  l4hdr = IPv4_L4HDR(ipv4);
  srcip = net_ip4addr_conv32(ipv4->srcipaddr);
  dstip = net_ip4addr_conv32(ipv4->destipaddr);

  nxmutex_lock(&g_ipfilter_lock);
  sq_for_every(queue, entry)
    {
      filter = (FAR struct ipv4_filter_entry_s *)entry;

      /* Match device */

      if (!ipfilter_match_device(&filter->common, indev, outdev))
        {
          continue;
        }

      /* Match addresses */

      matched = net_ipv4addr_maskcmp(filter->sip, srcip, filter->smsk)
                ^ filter->common.inv_srcip;
      if (!matched)
        {
          continue;
        }

      matched = net_ipv4addr_maskcmp(filter->dip, dstip, filter->dmsk)
                ^ filter->common.inv_dstip;
      if (!matched)
        {
          continue;
        }

      /* Match protocol */

      if (!ipfilter_match_proto(&filter->common, l4hdr, ipv4->proto))
        {
          continue;
        }

      /* Match rate limit last: only a matched packet spends credit. */

      if (!ipfilter_match_limit(&filter->common))
        {
          continue;
        }

      /* Return the target action if matched. */

      ret = filter->common.target;
      break;
    }

  nxmutex_unlock(&g_ipfilter_lock);

  /* Normally there should be a default rule in chain, won't reach here. */

  if (entry == NULL)
    {
      ninfo("No filter matched, maybe uninitialized.\n");
    }

  return ret;
}
#endif

#ifdef CONFIG_NET_IPv6
static int ipv6_filter_match(FAR const struct net_driver_s *indev,
                             FAR const struct net_driver_s *outdev,
                             FAR const struct ipv6_hdr_s *ipv6,
                             enum ipfilter_chain_e chain)
{
  FAR struct ipv6_filter_entry_s *filter;
  FAR const sq_queue_t *queue = &g_ipv6_filters[chain];
  FAR const sq_entry_t *entry;
  FAR const void *l4hdr;
  uint32_t meta;
  uint8_t proto;
  bool matched;
  int ret = IPFILTER_TARGET_ACCEPT;

  /* Handle unexpected status, return ACCEPT to indicate doing nothing. */

  if ((indev == NULL && outdev == NULL) || ipv6 == NULL)
    {
      return IPFILTER_TARGET_ACCEPT;
    }

  /* Fast path: skip IPv6 extension-header walk and lock on empty or
   * default-policy-only chains, and skip lock/scan when no non-default
   * rule matches the resolved L4 protocol.
   */

  meta = atomic_read_acquire(&g_ipv6_meta[chain]);
  if ((meta & IPFILTER_PROTO_ALL) == 0)
    {
      return ipfilter_decode_target(meta);
    }

  l4hdr = IPv6_L4HDR(ipv6, proto);
  if ((meta & ipfilter_proto_bit(proto)) == 0)
    {
      return ipfilter_decode_target(meta);
    }

  nxmutex_lock(&g_ipfilter_lock);
  sq_for_every(queue, entry)
    {
      filter = (FAR struct ipv6_filter_entry_s *)entry;

      /* Match device */

      if (!ipfilter_match_device(&filter->common, indev, outdev))
        {
          continue;
        }

      /* Match addresses */

      matched = net_ipv6addr_maskcmp(filter->sip, ipv6->srcipaddr,
                                     filter->smsk)
                ^ filter->common.inv_srcip;
      if (!matched)
        {
          continue;
        }

      matched = net_ipv6addr_maskcmp(filter->dip, ipv6->destipaddr,
                                     filter->dmsk)
                ^ filter->common.inv_dstip;
      if (!matched)
        {
          continue;
        }

      /* Match protocol */

      if (!ipfilter_match_proto(&filter->common, l4hdr, proto))
        {
          continue;
        }

      /* Match rate limit last: only a matched packet spends credit. */

      if (!ipfilter_match_limit(&filter->common))
        {
          continue;
        }

      /* Return the target action if matched. */

      ret = filter->common.target;
      break;
    }

  nxmutex_unlock(&g_ipfilter_lock);

  /* Normally there should be a default rule in chain, won't reach here. */

  if (entry == NULL)
    {
      ninfo("No filter matched, maybe uninitialized.\n");
    }

  return ret;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipfilter_cfg_alloc
 *
 * Description:
 *   Allocate a new filter configuration entry for the given address family.
 *
 * Input Parameters:
 *   family - The address family of the filter entry
 *
 * Returned Value:
 *   A pointer to the newly allocated filter entry.  NULL is returned on
 *   failure.
 *
 ****************************************************************************/

FAR struct ipfilter_entry_s *ipfilter_cfg_alloc(sa_family_t family)
{
  /* We may optimize alloc / free later if we really have lots of configs. */

#ifdef CONFIG_NET_IPv4
  if (family == PF_INET)
    {
      return kmm_zalloc(sizeof(struct ipv4_filter_entry_s));
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (family == PF_INET6)
    {
      return kmm_zalloc(sizeof(struct ipv6_filter_entry_s));
    }
#endif

  return NULL;
}

/****************************************************************************
 * Name: ipfilter_cfg_replace
 *
 * Description:
 *   Replace all chains of the given address family with the chains that
 *   the caller built, and free the old entries.
 *   The packet path walks the chains under g_ipfilter_lock, so it sees
 *   either all the old chains or all the new chains.  The old entries are
 *   freed after the lock is released.
 *
 * Input Parameters:
 *   family - The address family of the filter entries
 *   queues - The new chains, one for each ipfilter_chain_e.  They are
 *            empty on return.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void ipfilter_cfg_replace(sa_family_t family,
                          FAR sq_queue_t queues[IPFILTER_CHAIN_MAX])
{
  FAR sq_queue_t *filters = NULL;
  FAR atomic_t *meta = NULL;
  sq_queue_t old[IPFILTER_CHAIN_MAX];
  int chain;

#ifdef CONFIG_NET_IPv4
  if (family == PF_INET)
    {
      filters = g_ipv4_filters;
      meta = g_ipv4_meta;
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (family == PF_INET6)
    {
      filters = g_ipv6_filters;
      meta = g_ipv6_meta;
    }
#endif

  DEBUGASSERT(filters != NULL);

  nxmutex_lock(&g_ipfilter_lock);

  for (chain = 0; chain < IPFILTER_CHAIN_MAX; chain++)
    {
      sq_move(&filters[chain], &old[chain]);
      sq_move(&queues[chain], &filters[chain]);
      atomic_set_release(&meta[chain],
                         ipfilter_chain_meta(family, &filters[chain]));
    }

  nxmutex_unlock(&g_ipfilter_lock);

  for (chain = 0; chain < IPFILTER_CHAIN_MAX; chain++)
    {
      while (!sq_empty(&old[chain]))
        {
          kmm_free(sq_remfirst(&old[chain]));
        }
    }
}

/****************************************************************************
 * Name: ipv4_filter_in / ipv6_filter_in
 *
 * Description:
 *   Handling IPv4/IPv6 filter on local input.  Do nothing if the input
 *   packet is accepted, set d_len to 0 if the input packet needs to be
 *   dropped, and set d_iob to reject reply if the input packet is rejected.
 *
 * Input Parameters:
 *   dev - The network device that the packet comes from
 *
 * Returned Value:
 *   IPFILTER_TARGET_ACCEPT(0)  - The input packet is accepted
 *   IPFILTER_TARGET_DROP(-1)   - The input packet needs to be dropped
 *   IPFILTER_TARGET_REJECT(-2) - The input packet is rejected
 *
 * Assumptions:
 *   The network is locked.  The d_iob and d_len in the dev are set.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPv4
int ipv4_filter_in(FAR struct net_driver_s *dev)
{
  FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;
  int ret = ipv4_filter_match(dev, NULL, ipv4, IPFILTER_CHAIN_INPUT);

  if (ret == IPFILTER_TARGET_DROP)
    {
      dev->d_len = 0;
    }

  if (ret == IPFILTER_TARGET_REJECT)
    {
      /* TODO: Support more --reject-with types later. */

#ifdef NET_ICMP_HAVE_STACK
      icmp_reply(dev, ICMP_DEST_UNREACHABLE, ICMP_NET_UNREACH);
#else
      dev->d_len = 0;
#endif
    }

  return ret;
}
#endif

#ifdef CONFIG_NET_IPv6
int ipv6_filter_in(FAR struct net_driver_s *dev)
{
  FAR struct ipv6_hdr_s *ipv6 = IPv6BUF;
  int ret = ipv6_filter_match(dev, NULL, ipv6, IPFILTER_CHAIN_INPUT);

  if (ret == IPFILTER_TARGET_DROP)
    {
      dev->d_len = 0;
    }

  if (ret == IPFILTER_TARGET_REJECT)
    {
      /* TODO: Support more --reject-with types later. */

#ifdef NET_ICMPv6_HAVE_STACK
      icmpv6_reply(dev, ICMPv6_DEST_UNREACHABLE, ICMPv6_ADDR_UNREACH, 0);
#else
      dev->d_len = 0;
#endif
    }

  return ret;
}
#endif

/****************************************************************************
 * Name: ipfilter_out
 *
 * Description:
 *   Handling filter on local output.  Do nothing if the output packet
 *   is accepted, set d_len to 0 if the output packet needs to be dropped,
 *   and set d_iob to reject reply if the output packet is rejected.
 *
 * Input Parameters:
 *   dev - The network device that the packet goes to
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The network is locked.  Only IPv4 and IPv6 packets call this function.
 *
 ****************************************************************************/

void ipfilter_out(FAR struct net_driver_s *dev)
{
  if (dev->d_iob == NULL || dev->d_len == 0)
    {
      return;
    }

#ifdef CONFIG_NET_IPv4
  if (IFF_IS_IPv4(dev->d_flags))
    {
      FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;
      int ret = ipv4_filter_match(NULL, dev, ipv4, IPFILTER_CHAIN_OUTPUT);

      if (ret == IPFILTER_TARGET_DROP)
        {
          dev->d_len = 0;
        }

      if (ret == IPFILTER_TARGET_REJECT)
        {
#ifdef NET_ICMP_HAVE_STACK
          icmp_reply(dev, ICMP_DEST_UNREACHABLE, ICMP_NET_UNREACH);
#else
          dev->d_len = 0;
#endif
        }
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (IFF_IS_IPv6(dev->d_flags))
    {
      FAR struct ipv6_hdr_s *ipv6 = IPv6BUF;
      int ret = ipv6_filter_match(NULL, dev, ipv6, IPFILTER_CHAIN_OUTPUT);

      if (ret == IPFILTER_TARGET_DROP)
        {
          dev->d_len = 0;
        }

      if (ret == IPFILTER_TARGET_REJECT)
        {
#ifdef NET_ICMPv6_HAVE_STACK
          icmpv6_reply(dev, ICMPv6_DEST_UNREACHABLE, ICMPv6_ADDR_UNREACH, 0);
#else
          dev->d_len = 0;
#endif
        }
    }
#endif
}

/****************************************************************************
 * Name: ipv4_filter_fwd / ipv6_filter_fwd
 *
 * Description:
 *   Handling IPv4/IPv6 filter on forwarding.  Just return the target action,
 *   and relies on the caller to do the actual drop / reject.
 *
 * Input Parameters:
 *   indev     - The network device that the packet comes from
 *   outdev    - The network device that the packet goes to
 *   ipv4/ipv6 - The IPv4/IPv6 header
 *
 * Returned Value:
 *   IPFILTER_TARGET_ACCEPT(0)  - The input packet is accepted
 *   IPFILTER_TARGET_DROP(-1)   - The input packet needs to be dropped
 *   IPFILTER_TARGET_REJECT(-2) - The input packet needs to be rejected
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

#if defined(CONFIG_NET_IPFORWARD) && defined(CONFIG_NET_IPv4)
int ipv4_filter_fwd(FAR struct net_driver_s *indev,
                    FAR struct net_driver_s *outdev,
                    FAR struct ipv4_hdr_s *ipv4)
{
  return ipv4_filter_match(indev, outdev, ipv4, IPFILTER_CHAIN_FORWARD);
}
#endif

#if defined(CONFIG_NET_IPFORWARD) && defined(CONFIG_NET_IPv6)
int ipv6_filter_fwd(FAR struct net_driver_s *indev,
                    FAR struct net_driver_s *outdev,
                    FAR struct ipv6_hdr_s *ipv6)
{
  return ipv6_filter_match(indev, outdev, ipv6, IPFILTER_CHAIN_FORWARD);
}
#endif

#endif /* CONFIG_NET_IPFILTER */
