/****************************************************************************
 * net/netforward/can_forward.c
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

#include <string.h>
#include <assert.h>
#include <debug.h>
#include <errno.h>

#include <nuttx/can.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mm/iob.h>
#include <nuttx/net/can.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/netstats.h>
#include <netpacket/cangw.h>

#include "devif/devif.h"
#include "netforward/netforward.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Exact-match rules are hashed by CAN ID into 2^N buckets; wildcard,
 * partial-mask and inverted rules go into one extra bucket.
 */

#define NET_CANFORWARD_HASH_SIZE ((1 << CONFIG_NET_CANFORWARD_HASH_BITS) + 1)
#define NET_CANFORWARD_WILDCARD_BUCKET  (NET_CANFORWARD_HASH_SIZE - 1)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: can_forward_is_exact_match
 *
 * Description:
 *   Check if a rule is an exact-match rule suitable for hash indexing:
 *   no CAN_INV_FILTER, and a mask covering all 11 bits of a standard ID or
 *   all 29 bits of an extended ID.
 *
 ****************************************************************************/

static inline_function bool
can_forward_is_exact_match(FAR const struct cangw_rule_s *rule)
{
  canid_t id   = rule->gw.ccgw.filter.can_id;
  canid_t mask = rule->gw.ccgw.filter.can_mask;

  if (id & CAN_INV_FILTER)
    {
      return false;
    }

  if (id & CAN_EFF_FLAG)
    {
      return (mask & CAN_EFF_MASK) == CAN_EFF_MASK;
    }

  return (mask & CAN_SFF_MASK) == CAN_SFF_MASK;
}

/****************************************************************************
 * Name: can_dev_forward
 *
 * Description:
 *   This function is called from can_forward when it is necessary to
 *   forward a packet from the current device to different device.  In this
 *   case, the forwarding operation must be performed asynchronously when
 *   the TX poll is received from the forwarding device.
 *
 * Input Parameters:
 *   dev      - The device on which the packet was received and which
 *              contains the packet.
 *   fwdrule   - The forward target rule.
 *
 * Returned Value:
 *   Zero is returned if the packet was successfully forward;  A negated
 *   errno value is returned if the packet is not forwardable.
 *
 ****************************************************************************/

static int can_dev_forward(FAR struct net_driver_s *dev,
                           FAR struct cangw_rule_s *fwdrule)
{
  FAR struct forward_s *fwd;
  FAR struct net_driver_s *fwddev = fwdrule->dest_dev;
  int ret = -ENOMEM;

  /* Check if forwarding is enabled on the destination device. */

  if (IFF_IS_NODST_FORWARD(fwddev->d_flags))
    {
      nwarn("WARNING: CAN forwarding disabled on destination device %s\n",
            fwddev->d_ifname);
      ret = -EOPNOTSUPP;
      goto errout;
    }

  /* If the interface isn't "Running", we can't forward. */

  if (!IFF_IS_RUNNING(fwddev->d_flags))
    {
      nwarn("WARNING: device is DOWN\n");
      ret = -EHOSTUNREACH;
      goto errout;
    }

  /* Get a pre-allocated forwarding structure,  This structure will be
   * completely zeroed when we receive it.
   */

  fwd = netfwd_alloc();
  if (fwd == NULL)
    {
      nwarn("WARNING: Failed to allocate forwarding structure\n");
      goto errout;
    }

  /* Initialize the easy stuff in the forwarding structure */

  fwd->f_dev = fwddev;     /* Forwarding device */
  fwd->f_domain = PF_CAN;  /* CAN domain */

  /* Clone the device buffer into a buffer for the forwarding device */

  fwd->f_iob = netdev_iob_clone_alloc(fwddev, dev->d_iob, true);
  if (fwd->f_iob == NULL)
    {
      nwarn("WARNING: Failed to clone IOB\n");
      goto errout_with_fwd;
    }

  /* Then set up to forward the packet according to the protocol. */

  ret = netfwd_forward(dev, fwd);
  if (ret >= 0)
    {
#ifdef CONFIG_NET_STATISTICS
      g_netstats.cangw.forward++;
#endif
      return OK;
    }

errout_with_fwd:
  if (fwd->f_iob != NULL)
    {
      iob_free_chain(fwd->f_iob);
    }

  netfwd_free(fwd);

errout:
#ifdef CONFIG_NET_STATISTICS
  g_netstats.cangw.drop++;
#endif
  return ret;
}

/****************************************************************************
 * Name: can_forward_filter
 *
 * Description:
 *   Check if the input id are match to one forward target rule.
 *
 * Input Parameters:
 *   filter   - The forward filter.
 *   id       - CAN msg ID.
 *
 * Returned Value:
 *   0 - not match, 1 = match
 *
 ****************************************************************************/

static inline_function int can_forward_filter(FAR struct can_filter *filter,
                                              canid_t id)
{
  if (filter->can_id & CAN_INV_FILTER)
    {
      return ((id & filter->can_mask) !=
                ((filter->can_id & ~CAN_INV_FILTER) & filter->can_mask));
    }
  else
    {
      return ((id & filter->can_mask) ==
                (filter->can_id & filter->can_mask));
    }

  return 0;
}

/****************************************************************************
 * Name: can_forward_match_bucket
 *
 * Description:
 *   Forward the frame with every enabled rule of one bucket that matches it.
 *
 ****************************************************************************/

static inline_function void
can_forward_match_bucket(FAR struct net_driver_s *dev,
                         FAR hash_head_t *bucket, canid_t id)
{
  FAR struct cangw_rule_s *fwdrule;

  dq_for_every_entry(bucket, fwdrule, struct cangw_rule_s, node)
    {
      if (fwdrule->flags & CGW_FLAGS_CAN_DISABLED)
        {
          continue;
        }

      switch (fwdrule->gwtype)
        {
          case CGW_TYPE_CAN_CAN:
            if (can_forward_filter(&fwdrule->gw.ccgw.filter, id))
              {
                can_dev_forward(dev, fwdrule);
#ifdef CONFIG_NET_STATISTICS
                g_netstats.cangw.recv++;
#endif
              }
            break;

          default:
            break;
        }
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: add_cangw_rule
 *
 * Description:
 *   Add a CAN->CAN gateway rule to a dev gw rule list.
 *
 ****************************************************************************/

int add_cangw_rule(FAR struct net_driver_s *dev,
                   FAR struct cangw_rule_s *cgw_rules)
{
  unsigned int bucket;

  DEBUGASSERT(dev && cgw_rules);

  netdev_lock(dev);

  /* Allocate the hash table on the first rule */

  if (dev->d_cangw_rules == NULL)
    {
      dev->d_cangw_rules = hashtable_alloc_n(NET_CANFORWARD_HASH_SIZE);
      if (dev->d_cangw_rules == NULL)
        {
          netdev_unlock(dev);
          return -ENOMEM;
        }
    }

  if (can_forward_is_exact_match(cgw_rules))
    {
      bucket = HASH(cgw_rules->gw.ccgw.filter.can_id,
                    CONFIG_NET_CANFORWARD_HASH_BITS);
    }
  else
    {
      bucket = NET_CANFORWARD_WILDCARD_BUCKET;
    }

  dq_addlast(&cgw_rules->node, &dev->d_cangw_rules[bucket]);
  netdev_unlock(dev);
  return OK;
}

/****************************************************************************
 * Name: cangw_rule_match
 *
 * Description:
 *   Check if a rule in the list matches the given criteria.
 *
 * Input Parameters:
 *   rtrule - The rule in the device's rule list.
 *   rule   - The match criteria provided by the caller.
 *
 * Returned Value:
 *   true if the rule matches, false otherwise.
 *
 ****************************************************************************/

static inline_function bool
cangw_rule_match(FAR const struct cangw_rule_s *rtrule,
                 FAR const struct cangw_rule_s *rule)
{
  /* Match filter if caller provided a non-zero filter */

  if (rule->gw.ccgw.filter.can_id != 0 ||
      rule->gw.ccgw.filter.can_mask != 0)
    {
      if (rtrule->gw.ccgw.filter.can_id !=
                                       rule->gw.ccgw.filter.can_id ||
          rtrule->gw.ccgw.filter.can_mask !=
                                       rule->gw.ccgw.filter.can_mask)
        {
          return false;
        }
    }

  /* Match destination device if specified */

  if (rule->dest_dev && rtrule->dest_dev != rule->dest_dev)
    {
      return false;
    }

  return true;
}

/****************************************************************************
 * Name: remove_cangw_rule
 *
 * Description:
 *   Remove CAN->CAN gateway rules from a device's rule list.
 *
 * Input Parameters:
 *   dev     - The network device whose rule list to modify.
 *   rule    - Match criteria. If NULL, all rules on the device are removed.
 *   removed - If non-NULL, removed nodes are collected into this queue
 *             and the caller is responsible for freeing them.
 *             If NULL, heap-allocated nodes are freed immediately;
 *             non-heap nodes (e.g. embedded in a static config struct)
 *             are only unlinked from the list.
 *
 * Returned Value:
 *   The number of rules removed.
 *
 ****************************************************************************/

int remove_cangw_rule(FAR struct net_driver_s *dev,
                      FAR const struct cangw_rule_s *rule,
                      FAR dq_queue_t *removed)
{
  FAR struct cangw_rule_s *rtrule;
  FAR struct cangw_rule_s *tmp;
  int count = 0;
  int i;

  DEBUGASSERT(dev);

  if (removed)
    {
      dq_init(removed);
    }

  netdev_lock(dev);

  if (dev->d_cangw_rules == NULL)
    {
      netdev_unlock(dev);
      return 0;
    }

  hashtable_for_every_entry_safe_n(dev->d_cangw_rules, rtrule, tmp, i,
                                   NET_CANFORWARD_HASH_SIZE,
                                   struct cangw_rule_s, node)
    {
      /* If rule is NULL, remove all; otherwise match by criteria */

      if (rule == NULL || cangw_rule_match(rtrule, rule))
        {
          dq_rem(&rtrule->node, &dev->d_cangw_rules[i]);
          if (removed)
            {
              /* Caller takes ownership — collect for deferred free */

              dq_addlast(&rtrule->node, removed);
            }
          else if (kmm_heapmember(rtrule))
            {
              /* Only free nodes that were individually heap-allocated */

              kmm_free(rtrule);
            }

          count++;
        }
    }

  netdev_unlock(dev);
  return count;
}

/****************************************************************************
 * Name: modify_cangw_rule
 *
 * Description:
 *   Modify flags of CAN gateway rules on a device. If rule is provided,
 *   only matching rules are affected; otherwise all rules are affected.
 *   Only the CGW_FLAGS_CAN_DISABLED bit from flags is applied.
 *
 * Input Parameters:
 *   dev   - Source device whose rule list to search
 *   rule  - Rule to match (NULL = affect all rules)
 *   flags - Flags to apply (only CGW_FLAGS_CAN_DISABLED bit is used)
 *
 * Returned Value:
 *   Number of rules affected, or -ENOENT if no matching rule found.
 *
 ****************************************************************************/

int modify_cangw_rule(FAR struct net_driver_s *dev,
                      FAR const struct cangw_rule_s *rule,
                      uint16_t flags)
{
  FAR struct cangw_rule_s *rtrule;
  int count = 0;
  int i;

  DEBUGASSERT(dev);

  netdev_lock(dev);

  if (dev->d_cangw_rules == NULL)
    {
      netdev_unlock(dev);
      return -ENOENT;
    }

  hashtable_for_every_entry_n(dev->d_cangw_rules, rtrule, i,
                              NET_CANFORWARD_HASH_SIZE,
                              struct cangw_rule_s, node)
    {
      if (rule == NULL || cangw_rule_match(rtrule, rule))
        {
          rtrule->flags = (rtrule->flags & ~CGW_FLAGS_CAN_DISABLED) |
                          (flags & CGW_FLAGS_CAN_DISABLED);
          count++;
        }
    }

  netdev_unlock(dev);
  return count > 0 ? count : -ENOENT;
}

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
 *   - dev->d_len holds the length of the received packet.
 *
 * Returned Value:
 *   Always return Zero to let the packet be continue received by can_input;
 *
 ****************************************************************************/

int can_forward(FAR struct net_driver_s *dev)
{
#ifdef CONFIG_NET_CAN_CANFD
  FAR struct canfd_frame *frame = NETLLBUF;
#else
  FAR struct can_frame *frame = NETLLBUF;
#endif
  unsigned int bucket;

  /* Check if forwarding is enabled on the source device. */

  if (IFF_IS_NOSRC_FORWARD(dev->d_flags))
    {
      nwarn("WARNING: CAN forwarding disabled on source device %s\n",
            dev->d_ifname);
      return -EOPNOTSUPP;
    }

  if (dev->d_iob->io_conn != NULL || (frame->can_id & CAN_ERR_FLAG) != 0)
    {
      /* Do not forward transmit confirmation frames & error frames */

      return OK;
    }

  if (dev->d_cangw_rules == NULL)
    {
      return OK;
    }

  /* The exact-match bucket of this ID first, then the wildcard bucket.
   * An extended-ID rule carries CAN_EFF_FLAG in filter.can_id, like the
   * received frame, so both hash to the same bucket.
   */

  bucket = HASH(frame->can_id, CONFIG_NET_CANFORWARD_HASH_BITS);
  can_forward_match_bucket(dev, &dev->d_cangw_rules[bucket],
                           frame->can_id);
  bucket = NET_CANFORWARD_WILDCARD_BUCKET;
  can_forward_match_bucket(dev, &dev->d_cangw_rules[bucket],
                           frame->can_id);

  /* Return success. can_input will return to the network driver with
   * dev->d_len set to the packet size and the network driver will perform
   * the transfer.
   */

  return OK;
}
