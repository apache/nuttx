/****************************************************************************
 * net/netdev/netdev_foreach.c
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

#include <net/if.h>

#include <nuttx/debug.h>
#include <nuttx/net/netdev.h>

#include "netdev/netdev.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_foreach
 *
 * Description:
 *   Enumerate each registered network device.  This function will terminate
 *   when either (1) all devices have been enumerated or (2) when a callback
 *   returns any non-zero value.
 *
 *   NOTE 1:  The network must be locked throughout the enumeration.
 *   NOTE 2:  No checks are made on devices.  For examples, callbacks will
 *            will be made on network devices that are in the 'down' state.
 *            The callback implementations must take into account all
 *            network device state.  Typically, a network in the down state
 *            would not terminate the traversal.
 *
 * Input Parameters:
 *   callback - Will be called for each registered device
 *   arg      - Opaque user argument passed to callback()
 *
 * Returned Value:
 *  0: Enumeration completed
 *  1: Enumeration terminated early by callback
 *
 * Assumptions:
 *  The network is locked.
 *
 ****************************************************************************/

int netdev_foreach(netdev_callback_t callback, FAR void *arg)
{
  FAR struct net_driver_s *dev;
  int ret = 0;

  if (callback != NULL)
    {
      netdev_list_lock();
      for (dev = g_netdevices; dev; dev = dev->flink)
        {
          if (callback(dev, arg) != 0)
            {
              ret = 1;
              break;
            }
        }

      netdev_list_unlock();
    }

  return ret;
}

/****************************************************************************
 * Name: netdev_foreach_unlocked
 *
 * Description:
 *   Like netdev_foreach(), but the callback is made without the device list
 *   lock.  The devices are recorded under the lock in an array on the
 *   stack, then the lock is released and the callback is made for each
 *   recorded device.  Nothing is allocated.
 *
 *   Use this when the callback takes a device lock (d_lock).  The receive
 *   path takes a device lock first and the list lock second, so a callback
 *   that takes a device lock must not run under the list lock.
 *
 *   NOTE 1:  The device list lock is not held during the callback, and the
 *            device is not pinned.  There is no reference count, so a
 *            device unregistered while the callback runs is not protected.
 *            This is the same as for the unicast forwarding path, which
 *            uses the device found by netdev_findby*() after the list lock
 *            is released.
 *   NOTE 2:  The number of devices is assumed to be at most MAX_IFINDEX.
 *            That is guaranteed with CONFIG_NETDEV_IFINDEX, which fails the
 *            registration of more devices.  Without it the list is not
 *            bounded: this asserts in a debug build, and otherwise warns
 *            and skips the devices past MAX_IFINDEX.
 *   NOTE 3:  No checks are made on devices, as for netdev_foreach().
 *
 * Input Parameters:
 *   callback - Will be called for each registered device
 *   arg      - Opaque user argument passed to callback()
 *
 * Returned Value:
 *  0: Enumeration completed
 *  1: Enumeration terminated early by callback
 *
 ****************************************************************************/

int netdev_foreach_unlocked(netdev_callback_t callback, FAR void *arg)
{
  FAR struct net_driver_s *devs[MAX_IFINDEX];
  FAR struct net_driver_s *dev;
  unsigned int n = 0;
  unsigned int i;

  if (callback == NULL)
    {
      return 0;
    }

  netdev_list_lock();

  for (dev = g_netdevices; dev != NULL && n < MAX_IFINDEX; dev = dev->flink)
    {
      devs[n++] = dev;
    }

  netdev_list_unlock();

  /* dev is only compared here, not used: the lock is no longer held */

  DEBUGASSERT(dev == NULL);

  if (dev != NULL)
    {
      nwarn("WARNING: more than %d devices, the rest are skipped\n",
            MAX_IFINDEX);
    }

  for (i = 0; i < n; i++)
    {
      if (callback(devs[i], arg) != 0)
        {
          return 1;
        }
    }

  return 0;
}
