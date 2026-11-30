/****************************************************************************
 * sched/wdog/wd_initialize.c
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

#include <nuttx/list.h>

#include "wdog/wdog.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* HRTimer queue for all active watchdog timers.
 * The queue is ordered by absolute expiration time and may be empty.
 * All queue mutations are protected by enter_critical_section() to
 * guarantee that the timeout processing executes atomically.
 */

#undef g_wdqueue
DEFINE_PER_CPU_BSS_BMP(struct hrtimer_queue_s, g_wdqueue);
#define g_wdqueue this_cpu_var_bmp(g_wdqueue)

/* HRTimer that sits in the default (system) hrtimer queue.
 * When it fires, its callback wd_timer() processes all expired watchdog
 * timers from g_wdqueue.
 */

#undef g_wdtimer
DEFINE_PER_CPU_BSS_BMP(struct hrtimer_s, g_wdtimer);
#define g_wdtimer this_cpu_var_bmp(g_wdtimer)

/* Flag set while wd_timer() is processing watchdog callbacks. */

#undef g_wdtimernested
DEFINE_PER_CPU_BSS_BMP(bool, g_wdtimernested);
#define g_wdtimernested this_cpu_var_bmp(g_wdtimernested)

/****************************************************************************
 * Public Functions
 ****************************************************************************/
