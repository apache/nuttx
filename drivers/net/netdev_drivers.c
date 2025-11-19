/****************************************************************************
 * drivers/net/netdev_drivers.c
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

#include <debug.h>
#include <string.h>

#ifdef CONFIG_DRIVERS_NOTENET
#  include <nuttx/note/notenet_driver.h>
#endif

#ifdef CONFIG_SYSLOG_NETDEV
#  include <nuttx/syslog/syslog_netdev.h>
#endif

#ifdef CONFIG_GDBSTUB_NETDEV
#  include <nuttx/net/netdev_gdbstub.h>
#endif

#include "netdev_drivers.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_match_intf
 *
 * Description:
 *   Check if ifname matches any entry in a comma-separated interface list.
 *
 * Input Parameters:
 *   ifname - The interface name to match (e.g. "eth0.65")
 *   intfs  - Comma-separated interface list (e.g. "eth0.65,eth0.47")
 *
 * Returned Value:
 *   true if ifname matches any entry in the list
 *
 ****************************************************************************/

#if defined(CONFIG_DRIVERS_NOTENET) || defined(CONFIG_SYSLOG_NETDEV)
static bool netdev_match_intf(FAR const char *ifname,
                              FAR const char *intfs)
{
  FAR const char *p;
  size_t namelen = strlen(ifname);
  size_t len;

  while (*intfs)
    {
      p = strchrnul(intfs, ',');
      len = p - intfs;
      if (namelen == len && memcmp(ifname, intfs, len) == 0)
        {
          return true;
        }

      intfs = *p ? p + 1 : p;
    }

  return false;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_drivers_init
 *
 * Description:
 *   Register all enabled NETDEV drivers.
 *
 * Input Parameters:
 *   dev    - The lower half device driver structure
 *
 * Returned Value:
 *   0:Success; negated errno on failure
 *
 ****************************************************************************/

int netdev_drivers_init(FAR struct netdev_lowerhalf_s *dev)
{
  int ret = OK;

#ifdef CONFIG_DRIVERS_NOTENET
  if (netdev_match_intf(dev->netdev.d_ifname, CONFIG_DRIVERS_NOTENET_INTF))
    {
      ninfo("bind NOTE with netdev = %p\n", dev);
      ret = notenet_init(dev);
      if (ret < 0)
        {
          nerr("ERROR: netdev_note_init failed: %d\n", ret);
          return ret;
        }
    }
#endif

#ifdef CONFIG_SYSLOG_NETDEV
  if (netdev_match_intf(dev->netdev.d_ifname, CONFIG_SYSLOG_NETDEV_INTF))
    {
      ninfo("bind SYSLOG with netdev = %p\n", dev);
      ret = syslog_netdev_init(dev);
      if (ret < 0)
        {
          nerr("ERROR: netdev_syslog_init failed: %d\n", ret);
          return ret;
        }
    }
#endif

#ifdef CONFIG_GDBSTUB_NETDEV
  if (strcmp(dev->netdev.d_ifname, CONFIG_GDBSTUB_NETDEV_INTF) == 0)
    {
      ninfo("bind GDBSTUB with netdev = %p\n", dev);
      ret = netdev_gdbstub_init(dev);
      if (ret < 0)
        {
          nerr("ERROR: netdev_gdbstub_init failed: %d\n", ret);
          return ret;
        }
    }
#endif

  return ret;
}
