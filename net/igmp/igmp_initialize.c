/****************************************************************************
 * net/igmp/igmp_initialize.c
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

#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/net/ip.h>
#include <nuttx/net/igmp.h>
#include <nuttx/net/netstats.h>

#include "devif/devif.h"
#include "netdev/netdev.h"
#include "igmp/igmp.h"

#ifdef CONFIG_NET_IGMP

/****************************************************************************
 * Public Data
 ****************************************************************************/

const in_addr_t g_ipv4_allsystems = HTONL(0xe0000001);
const in_addr_t g_ipv4_allrouters = HTONL(0xe0000002);

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  igmp_devinit
 *
 * Description:
 *   Called when a new network device is registered to configure that device
 *   for IGMP support.
 *
 ****************************************************************************/

void igmp_devinit(struct net_driver_s *dev)
{
  ninfo("IGMP initializing dev %p\n", dev);
  DEBUGASSERT(dev->d_igmp_grplist.head == NULL);

  /* Add the all systems address to the group */

  igmp_grpalloc(dev, &g_ipv4_allsystems);
}

/****************************************************************************
 * Name:  igmp_devup
 *
 * Description:
 *   Called when the device is brought up: set the MAC filters of all
 *   groups and send a Membership Report for each group that this host
 *   joined.
 *
 * Assumptions:
 *   The device is locked.
 *
 ****************************************************************************/

void igmp_devup(FAR struct net_driver_s *dev)
{
  FAR struct igmp_group_s *group;

  igmp_addmcastmac(dev, &g_ipv4_allrouters);
  igmp_addmcastmac(dev, &g_ipv4_allsystems);

  for (group = (FAR struct igmp_group_s *)dev->d_igmp_grplist.head;
       group != NULL;
       group = group->next)
    {
      if (group->njoins == 0)
        {
          continue;
        }

      igmp_addmcastmac(dev, &group->grpaddr);

      /* Send the report now and once more from the timer, as on a join.
       * A message that waits since before the ifdown is sent as it is.
       */

      CLR_IDLEMEMBER(group->flags);
      if (IS_SCHEDMSG(group->flags))
        {
          netdev_txnotify(dev, IGMP_POLL);
        }
      else
        {
          IGMP_STATINCR(g_netstats.igmp.report_sched);
          igmp_schedmsg(group, IGMPv2_MEMBERSHIP_REPORT);
        }

      igmp_starttimer(group, 10);
    }
}

/****************************************************************************
 * Name:  igmp_devdown
 *
 * Description:
 *   Called when the device is taken down: stop the group timers and remove
 *   the MAC filters.  The groups are kept for the next igmp_devup().
 *
 * Assumptions:
 *   The device is locked.
 *
 ****************************************************************************/

void igmp_devdown(FAR struct net_driver_s *dev)
{
  FAR struct igmp_group_s *group;

  for (group = (FAR struct igmp_group_s *)dev->d_igmp_grplist.head;
       group != NULL;
       group = group->next)
    {
      work_cancel(LPWORK, &group->work);
      if (group->njoins > 0)
        {
          igmp_removemcastmac(dev, &group->grpaddr);
        }
    }

  igmp_removemcastmac(dev, &g_ipv4_allsystems);
  igmp_removemcastmac(dev, &g_ipv4_allrouters);
}

#endif /* CONFIG_NET_IGMP */
