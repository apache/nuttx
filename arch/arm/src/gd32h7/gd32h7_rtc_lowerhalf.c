/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_rtc_lowerhalf.c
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

#include <errno.h>
#include <stdbool.h>
#include <time.h>

#include <nuttx/arch.h>
#include <nuttx/timers/rtc.h>

#include "gd32h7_rtc.h"

#ifdef CONFIG_RTC_DRIVER

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32_rdtime(struct rtc_lowerhalf_s *lower,
                       struct rtc_time *rtctime);
static int gd32_settime(struct rtc_lowerhalf_s *lower,
                        const struct rtc_time *rtctime);
static bool gd32_havesettime(struct rtc_lowerhalf_s *lower);

#ifdef CONFIG_RTC_ALARM
static int gd32_setalarm(struct rtc_lowerhalf_s *lower,
                         const struct lower_setalarm_s *alarminfo);
static int gd32_setrelative(struct rtc_lowerhalf_s *lower,
                            const struct lower_setrelative_s *alarminfo);
static int gd32_cancelalarm(struct rtc_lowerhalf_s *lower, int alarmid);
static int gd32_rdalarm(struct rtc_lowerhalf_s *lower,
                        struct lower_rdalarm_s *alarminfo);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct rtc_ops_s g_rtc_ops =
{
  .rdtime      = gd32_rdtime,
  .settime     = gd32_settime,
  .havesettime = gd32_havesettime,
#ifdef CONFIG_RTC_ALARM
  .setalarm    = gd32_setalarm,
  .setrelative = gd32_setrelative,
  .cancelalarm = gd32_cancelalarm,
  .rdalarm     = gd32_rdalarm,
#endif
};

/* The state is in gd32h7_rtc.c, which also serializes the accesses */

static struct rtc_lowerhalf_s g_rtc_lowerhalf =
{
  .ops = &g_rtc_ops,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_rdtime
 *
 * Description:
 *   Implements the rdtime() method of the RTC driver interface.
 *
 ****************************************************************************/

static int gd32_rdtime(struct rtc_lowerhalf_s *lower,
                       struct rtc_time *rtctime)
{
  /* struct rtc_time is cast compatible with struct tm */

  return up_rtc_getdatetime((struct tm *)rtctime);
}

/****************************************************************************
 * Name: gd32_settime
 *
 * Description:
 *   Implements the settime() method of the RTC driver interface.
 *
 ****************************************************************************/

static int gd32_settime(struct rtc_lowerhalf_s *lower,
                        const struct rtc_time *rtctime)
{
  struct timespec ts;

  ts.tv_sec  = timegm((struct tm *)rtctime);
  ts.tv_nsec = 0;

  return up_rtc_settime(&ts);
}

/****************************************************************************
 * Name: gd32_havesettime
 *
 * Description:
 *   Implements the havesettime() method of the RTC driver interface.
 *
 ****************************************************************************/

static bool gd32_havesettime(struct rtc_lowerhalf_s *lower)
{
  return gd32_rtc_havesettime();
}

#ifdef CONFIG_RTC_ALARM
/****************************************************************************
 * Name: gd32_setalarm
 *
 * Description:
 *   Implements the setalarm() method of the RTC driver interface.
 *
 ****************************************************************************/

static int gd32_setalarm(struct rtc_lowerhalf_s *lower,
                         const struct lower_setalarm_s *alarminfo)
{
  return gd32_rtc_setalarm(alarminfo->id,
                           timegm((struct tm *)&alarminfo->time),
                           alarminfo->cb, alarminfo->priv);
}

/****************************************************************************
 * Name: gd32_setrelative
 *
 * Description:
 *   Implements the setrelative() method of the RTC driver interface.
 *
 ****************************************************************************/

static int gd32_setrelative(struct rtc_lowerhalf_s *lower,
                            const struct lower_setrelative_s *alarminfo)
{
  struct tm now;
  int ret;

  if (alarminfo->reltime <= 0)
    {
      return -EINVAL;
    }

  ret = up_rtc_getdatetime(&now);
  if (ret < 0)
    {
      return ret;
    }

  /* One more second, because part of the current one is already gone: the
   * alarm never expires early.
   */

  return gd32_rtc_setalarm(alarminfo->id,
                           timegm(&now) + alarminfo->reltime + 1,
                           alarminfo->cb, alarminfo->priv);
}

/****************************************************************************
 * Name: gd32_cancelalarm
 *
 * Description:
 *   Implements the cancelalarm() method of the RTC driver interface.
 *
 ****************************************************************************/

static int gd32_cancelalarm(struct rtc_lowerhalf_s *lower, int alarmid)
{
  return gd32_rtc_cancelalarm(alarmid);
}

/****************************************************************************
 * Name: gd32_rdalarm
 *
 * Description:
 *   Implements the rdalarm() method of the RTC driver interface.
 *
 ****************************************************************************/

static int gd32_rdalarm(struct rtc_lowerhalf_s *lower,
                        struct lower_rdalarm_s *alarminfo)
{
  time_t time;
  int ret;

  ret = gd32_rtc_rdalarm(alarminfo->id, &time);
  if (ret < 0)
    {
      return ret;
    }

  gmtime_r(&time, (struct tm *)alarminfo->time);
  return OK;
}
#endif /* CONFIG_RTC_ALARM */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_rtc_lowerhalf
 *
 * Description:
 *   Get the RTC lower half driver, to be registered with rtc_initialize().
 *
 ****************************************************************************/

struct rtc_lowerhalf_s *gd32_rtc_lowerhalf(void)
{
  return &g_rtc_lowerhalf;
}

#endif /* CONFIG_RTC_DRIVER */
