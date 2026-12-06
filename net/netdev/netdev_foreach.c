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

#include <nuttx/debug.h>

#include <nuttx/net/netdev.h>

#include "netdev/netdev.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Number of devices recorded under the list lock by
 * netdev_foreach_unlocked() before the callbacks are made.
 */

#define NETDEV_FOREACH_BATCH 8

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
 *   lock.  The devices are recorded under the lock, in batches kept on the
 *   stack, then the lock is released and the callback is made for each
 *   recorded device.  This is repeated until the list has been walked.
 *   Nothing is allocated and the number of devices is not limited.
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
 *   NOTE 2:  The list may change between batches.  The enumeration is
 *            resumed after the last device that was recorded, found by
 *            pointer in the list.  A device that was registered meanwhile
 *            is appended to the list and is visited.  If the last recorded
 *            device was unregistered, the enumeration continues with the
 *            device that followed it when it was recorded.  If that device
 *            is gone too, the enumeration stops.  A device is never
 *            visited twice.  The pointers are only compared, never used,
 *            while the lock is not held.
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
  FAR struct net_driver_s *batch[NETDEV_FOREACH_BATCH];
  FAR struct net_driver_s *last = NULL;
  FAR struct net_driver_s *after = NULL;
  FAR struct net_driver_s *dev;
  unsigned int n;
  unsigned int i;

  if (callback == NULL)
    {
      return 0;
    }

  do
    {
      netdev_list_lock();

      if (last == NULL)
        {
          /* First pass */

          dev = g_netdevices;
        }
      else
        {
          /* Resume after the last device that was recorded */

          for (dev = g_netdevices; dev != NULL && dev != last;
               dev = dev->flink);

          if (dev != NULL)
            {
              dev = dev->flink;
            }
          else
            {
              /* It was unregistered, continue with the device that
               * followed it.
               */

              for (dev = g_netdevices; dev != NULL && dev != after;
                   dev = dev->flink);
            }
        }

      for (n = 0; dev != NULL && n < NETDEV_FOREACH_BATCH; n++)
        {
          batch[n] = dev;
          dev = dev->flink;
        }

      if (n > 0)
        {
          last  = batch[n - 1];
          after = dev;
        }

      netdev_list_unlock();

      for (i = 0; i < n; i++)
        {
          if (callback(batch[i], arg) != 0)
            {
              return 1;
            }
        }
    }
  while (dev != NULL);

  return 0;
}
