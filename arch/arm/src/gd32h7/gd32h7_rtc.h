/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_rtc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_RTC_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_RTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <time.h>

#include <nuttx/timers/rtc.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define GD32_RTC_NALARMS  2  /* Alarms of the hardware */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_rtc_havesettime
 *
 * Description:
 *   Tell whether the date was ever set.
 *
 ****************************************************************************/

bool gd32_rtc_havesettime(void);

#ifdef CONFIG_RTC_ALARM
/****************************************************************************
 * Name: gd32_rtc_setalarm
 *
 * Description:
 *   Set alarm 'id' (0 or 1) to expire once at 'time'.  The callback runs
 *   in the interrupt handler.
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL if there is no such alarm or if the time
 *   is already past; -ETIMEDOUT if the RTC does not answer
 *
 ****************************************************************************/

int gd32_rtc_setalarm(int id, time_t time, rtc_alarm_callback_t cb,
                      void *priv);

/****************************************************************************
 * Name: gd32_rtc_cancelalarm
 *
 * Description:
 *   Cancel alarm 'id'.
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL if there is no such alarm
 *
 ****************************************************************************/

int gd32_rtc_cancelalarm(int id);

/****************************************************************************
 * Name: gd32_rtc_rdalarm
 *
 * Description:
 *   Get the expiration time of alarm 'id'.
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL if there is no such alarm; -ENOENT if
 *   the alarm is not set
 *
 ****************************************************************************/

int gd32_rtc_rdalarm(int id, time_t *time);
#endif

#ifdef CONFIG_RTC_DRIVER
/****************************************************************************
 * Name: gd32_rtc_lowerhalf
 *
 * Description:
 *   Get the RTC lower half driver, to be registered with rtc_initialize().
 *
 ****************************************************************************/

struct rtc_lowerhalf_s *gd32_rtc_lowerhalf(void);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_RTC_H */
