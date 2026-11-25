/****************************************************************************
 * arch/x86_64/src/intel64/intel64_hpet_alarm.c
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

#include <inttypes.h>
#include <syslog.h>

#include <nuttx/debug.h>
#include <nuttx/timers/arch_alarm.h>

#include "intel64_lowsetup.h"
#include "intel64_oneshot.h"
#include "x86_64_internal.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_ARCH_INTEL64_HPET_ALARM_TSC
static bool g_intel64_use_tsc;
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_ARCH_INTEL64_HPET_ALARM
void up_timer_initialize(void)
{
  struct oneshot_lowerhalf_s *lower =
    oneshot_initialize(CONFIG_ARCH_INTEL64_HPET_ALARM_CHAN, 10);
#ifdef CONFIG_ARCH_INTEL64_HPET_ALARM_TSC
  FAR const char *source;
  uint64_t freq;

  /* The HPET is initialized now: it is the reference for the frequency of
   * the TSC, and the timer if the TSC cannot be used.
   */

  freq = intel64_tsc_probe(&source);
  if (freq != 0)
    {
      g_intel64_use_tsc = true;
      lower = intel64_tsc_initialize(freq);
    }

  /* The time of the system depends on this choice: always tell it */

  syslog(LOG_INFO, "System timer: %s, TSC %" PRIu64 " Hz (%s)\n",
         g_intel64_use_tsc ? "TSC deadline" : "HPET", freq, source);
#endif

  up_alarm_set_lowerhalf(lower);
}

void intel64_timer_secondary_init(void)
{
#ifdef CONFIG_ARCH_INTEL64_HPET_ALARM_TSC
  if (g_intel64_use_tsc)
    {
      intel64_tsc_secondary_init();
    }
#endif
}
#endif
