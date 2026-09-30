/****************************************************************************
 * net/netdev/netdev_notifier.c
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

/* Consumer contract: the worker runs on LPWORK, some time after the edge
 * that queued it.  A queued edge may be stale by the time the worker runs
 * (e.g. the carrier came back up before a queued DOWN worker executes), so
 * a worker must re-read the interface state and act idempotently; it must
 * not assume that the interface is still in the state that queued it.
 */

#include <assert.h>

#include <nuttx/wqueue.h>
#include <nuttx/net/netdev.h>

#include "netdev/netdev.h"

/****************************************************************************
 * Description
 *
 * A carrier-state notifier for in-kernel consumers, shared by the UP and
 * DOWN directions and built on the generic work_notifier.  It is the
 * counterpart of, and supersedes, the old netdown_notifier.
 *
 * The two directions differ in how they key the work_notifier (which does
 * exact qualifier matching):
 *
 *   DOWN - like the old netdown_notifier, a subscriber monitors an interface
 *     that is already up, so it names that dev at subscribe time and the
 *     signal matches on dev.
 *   UP   - a subscriber usually cannot name the target dev at subscribe time
 *     (the interface may not exist yet, e.g. the netdev console registered
 *     during drivers_initialize before its VLAN sub-interface exists), so
 *     it subscribes with a NULL qualifier and netdev_notifier_signal() emits
 *     a NULL-qualified UP event that wakes every UP subscriber.  Such a
 *     subscriber resolves and filters the interface in its own worker (e.g.
 *     via netdev_findbyname()).
 *
 * The work_notifier is one-shot: a subscription fires once and is then
 * freed, so a subscriber that wants further events re-arms from its worker.
 ****************************************************************************/

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_notifier_setup
 *
 * Description:
 *   Set up to perform a callback to the worker function when a network
 *   interface's carrier changes in the requested direction.  The worker runs
 *   on the low priority work queue.  'dev' is the qualifier the signal is
 *   matched against: pass the monitored interface for DOWN; pass NULL for UP
 *   (to be woken for any interface coming up, then resolve/filter it in the
 *   worker) when the target device is not known at subscribe time.
 *
 *   The notification is one-shot (see work_notifier_setup): it fires once
 *   and is then torn down automatically.  A worker that wants subsequent
 *   events must call netdev_notifier_setup() again.
 *
 * Input Parameters:
 *   worker - The worker function to execute on the low priority work queue.
 *   event  - WORK_NET_UP or WORK_NET_DOWN.
 *   dev    - The interface to match on, or NULL to match any (see above).
 *   arg    - A user-defined argument passed to the worker.
 *
 * Returned Value:
 *   > 0   - The key used later in a call to netdev_notifier_teardown().
 *   < 0   - A negated errno value on failure.
 *
 ****************************************************************************/

int netdev_notifier_setup(worker_t worker, enum work_evtype_e event,
                          FAR struct net_driver_s *dev, FAR void *arg)
{
  struct work_notifier_s info;

  DEBUGASSERT(worker != NULL);

  info.evtype    = event;
  info.qid       = LPWORK;
  info.qualifier = dev;
  info.arg       = arg;
  info.worker    = worker;

  return work_notifier_setup(&info);
}

/****************************************************************************
 * Name: netdev_notifier_teardown
 *
 * Description:
 *   Eliminate a notification previously setup by netdev_notifier_setup().
 *   Only needed to abort a notification before it fires; it is torn down
 *   automatically once the worker runs.
 *
 * Input Parameters:
 *   key - The key returned by netdev_notifier_setup().
 *
 ****************************************************************************/

void netdev_notifier_teardown(int key)
{
  work_notifier_teardown(key);
}

/****************************************************************************
 * Name: netdev_notifier_signal
 *
 * Description:
 *   A network interface's carrier has changed.  Execute the worker functions
 *   of all subscribers of that event.  Called from netdev_carrier_on()
 *   (UP) and netdev_carrier_off()/ifdown (DOWN); the workers run later on
 *   the low priority work queue, so this is safe from a locked context.
 *
 * Input Parameters:
 *   dev   - The interface whose carrier changed.
 *   event - WORK_NET_UP or WORK_NET_DOWN.
 *
 ****************************************************************************/

void netdev_notifier_signal(FAR struct net_driver_s *dev,
                            enum work_evtype_e event)
{
  /* UP subscribers cannot name the device at subscribe time (the interface
   * may not exist yet), so they subscribe with a NULL qualifier; match them
   * with a NULL-qualified signal.  DOWN subscribers monitor an already-up
   * interface and subscribe with its dev (as the old netdown_notifier did),
   * so match them on dev.  work_notifier does exact qualifier matching, so
   * the two directions must agree on the qualifier they use.
   */

  work_notifier_signal(event, event == WORK_NET_UP ? NULL : dev);
}
