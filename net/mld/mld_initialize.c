/****************************************************************************
 * net/mld/mld_initialize.c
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
#include <nuttx/debug.h>

#include <nuttx/wdog.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/mld.h>

#include "devif/devif.h"
#include "inet/inet.h"
#include "netdev/netdev.h"
#include "mld/mld.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  mld_devinit
 *
 * Description:
 *   Called when a new network device is registered to configure that device
 *   for MLD support.
 *
 ****************************************************************************/

void mld_devinit(struct net_driver_s *dev)
{
  FAR struct mld_group_s *group;

  mldinfo("MLD initializing dev %p\n", dev);

  /* Initialize the MLD state in the device structure */

  memset(&dev->d_mld, 0, sizeof(struct mld_netdev_s));

  /* All routers start up as a Querier on each of their attached links. */

  SET_MLD_QUERIER(dev->d_mld.flags);

  /* Add the all nodes address to the group
   * REVISIT: Do we need this?  What is it for?  It is clone from IGMP and
   * probably is not relevant here.
   */

  group = mld_grpalloc(dev, g_ipv6_allnodes);
  if (group != NULL)
    {
      /* This host is implicitly a member of the all-nodes group:  it is
       * joined here rather than via mld_joingroup() and is never left.
       * Account for that member so that a join/leave pair on this group
       * from the application does not underflow njoins.
       */

      group->njoins = 1;
    }

  /* mld_grpalloc() starts the general query timer for the first group.
   * The device is down here: mld_devup() starts it.
   */

  wd_cancel(&dev->d_mld.gendog);
}

/****************************************************************************
 * Name:  mld_devup
 *
 * Description:
 *   Called when the device is brought up: set the MAC filters of all
 *   groups, start the general query timer and send the start-up Reports
 *   for each group that this host joined.
 *
 * Assumptions:
 *   The device is locked.
 *
 ****************************************************************************/

void mld_devup(FAR struct net_driver_s *dev)
{
  FAR struct mld_group_s *group;

  mld_addmcastmac(dev, g_ipv6_allnodes);
  mld_addmcastmac(dev, g_ipv6_allrouters);
  mld_addmcastmac(dev, g_ipv6_allmldv2routers);

  for (group = (FAR struct mld_group_s *)dev->d_mld.grplist.head;
       group != NULL;
       group = group->next)
    {
      /* The all-nodes group is never reported */

      if (group->njoins == 0 ||
          net_ipv6addr_cmp(group->grpaddr, g_ipv6_allnodes))
        {
          continue;
        }

      mld_addmcastmac(dev, group->grpaddr);

      /* The poll timer sends the start-up Reports, as on a join.  A
       * message that waits since before the ifdown is sent first: the
       * timer must not schedule another one before it is out.
       */

      SET_MLD_STARTUP(group->flags);
      group->count = MLD_UNSOLREPORT_COUNT - 1;
      if (IS_MLD_SCHEDMSG(group->flags))
        {
          netdev_txnotify(dev, MLD_POLL);
          mld_start_polltimer(group, MSEC2TICK(MLD_UNSOLREPORT_MSEC));
        }
      else
        {
          mld_start_polltimer(group, 1);
        }
    }

  mld_start_gentimer(dev, MSEC2TICK(MLD_QUERY_MSEC));
}

/****************************************************************************
 * Name:  mld_devdown
 *
 * Description:
 *   Called when the device is taken down: stop the timers and remove the
 *   MAC filters.  The groups are kept for the next mld_devup().
 *
 * Assumptions:
 *   The device is locked.
 *
 ****************************************************************************/

void mld_devdown(FAR struct net_driver_s *dev)
{
  FAR struct mld_group_s *group;

  wd_cancel(&dev->d_mld.gendog);
  wd_cancel(&dev->d_mld.v1dog);
  CLR_MLD_V1COMPAT(dev->d_mld.flags);

  for (group = (FAR struct mld_group_s *)dev->d_mld.grplist.head;
       group != NULL;
       group = group->next)
    {
      CLR_MLD_STARTUP(group->flags);
      wd_cancel(&group->polldog);
      work_cancel(LPWORK, &group->work);
      if (group->njoins > 0 &&
          !net_ipv6addr_cmp(group->grpaddr, g_ipv6_allnodes))
        {
          mld_removemcastmac(dev, group->grpaddr);
        }
    }

  mld_removemcastmac(dev, g_ipv6_allnodes);
  mld_removemcastmac(dev, g_ipv6_allrouters);
  mld_removemcastmac(dev, g_ipv6_allmldv2routers);
}
