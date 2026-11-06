/****************************************************************************
 * drivers/timers/rpmsg_wdt.h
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

#ifndef __DRIVERS_TIMERS_RPMSG_WDT_H
#define __DRIVERS_TIMERS_RPMSG_WDT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/compiler.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The endpoint name is the prefix followed by the watchdog device path on
 * the server, e.g. "rpwdt/dev/watchdog0".
 */

#define RPMSG_WDT_NAME_PREFIX     "rpwdt"
#define RPMSG_WDT_NAME_PREFIX_LEN 5

#define RPMSG_WDT_START           0
#define RPMSG_WDT_STOP            1
#define RPMSG_WDT_KEEPALIVE       2
#define RPMSG_WDT_SETTIMEOUT      3
#define RPMSG_WDT_GETSTATUS       4

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Every request is answered with the same message, cookie included */

begin_packed_struct struct rpmsg_wdt_msg_s
{
  uint32_t command;
  int32_t  result;
  uint64_t cookie;
  uint32_t timeout;   /* START, SETTIMEOUT and GETSTATUS, in ms */
  uint32_t timeleft;  /* GETSTATUS reply, in ms */
  uint32_t flags;     /* GETSTATUS reply, WDFLAGS_* */
} end_packed_struct;

#endif /* __DRIVERS_TIMERS_RPMSG_WDT_H */
