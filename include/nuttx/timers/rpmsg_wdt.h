/****************************************************************************
 * include/nuttx/timers/rpmsg_wdt.h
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

#ifndef __INCLUDE_NUTTX_TIMERS_RPMSG_WDT_H
#define __INCLUDE_NUTTX_TIMERS_RPMSG_WDT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef CONFIG_RPMSG_WDT_SERVER
/****************************************************************************
 * Name: rpmsg_wdt_server_init
 *
 * Description:
 *   Serve the watchdog devices of this cpu to the remote cpus that run
 *   rpmsg_wdt_initialize().  Each remote cpu gets a channel of its own
 *   on the device it names, which it arms, feeds and disarms through
 *   rpmsg.  The device must be supervised by the auto-monitor
 *   (CONFIG_WATCHDOG_AUTOMONITOR_TASKS), so that a remote cpu which stops
 *   feeding makes this cpu reset.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int rpmsg_wdt_server_init(void);

/****************************************************************************
 * Name: rpmsg_wdt_export
 *
 * Description:
 *   Same as rpmsg_wdt_server_init(), for a remote cpu that does not
 *   ask for the device but binds to the endpoint this cpu announces, e.g.
 *   the Linux rpmsg_wdt driver.
 *
 * Input Parameters:
 *   remotecpu - The remote cpu to export the device to.
 *   localpath - The watchdog device, e.g. CONFIG_WATCHDOG_DEVPATH.  Both
 *               strings must stay valid, they are not copied.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int rpmsg_wdt_export(FAR const char *remotecpu, FAR const char *localpath);
#endif

#ifdef CONFIG_RPMSG_WDT
/****************************************************************************
 * Name: rpmsg_wdt_register
 *
 * Description:
 *   Register at localpath a watchdog device that drives the watchdog
 *   remotepath of the remote cpu remotecpu.  Starting, feeding and
 *   stopping it arm, feed and disarm the channel of this cpu on the remote
 *   watchdog.  The device appears once the remote cpu is up.
 *
 * Input Parameters:
 *   remotecpu  - The remote cpu that runs rpmsg_wdt_server_init().
 *   remotepath - The watchdog device on the remote cpu.
 *   localpath  - The device to register, remotepath if NULL.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int rpmsg_wdt_register(FAR const char *remotecpu,
                       FAR const char *remotepath,
                       FAR const char *localpath);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_TIMERS_RPMSG_WDT_H */
