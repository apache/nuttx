/****************************************************************************
 * boards/arm/pp502x/apple-ipod-video/src/apple_ipod_video.h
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

#ifndef __BOARDS_ARM_PP502X_APPLE_IPOD_VIDEO_SRC_APPLE_IPOD_VIDEO_H
#define __BOARDS_ARM_PP502X_APPLE_IPOD_VIDEO_SRC_APPLE_IPOD_VIDEO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_PP502X_I2C) && defined(CONFIG_RTC_PCF50605)
#  define HAVE_PCF50605_RTC 1
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************
 * Name: pp502x_dev_gpio_init
 *
 * Description:
 *   Register /dev/gpio0 (input: USB power), /dev/gpio1 (output: backlight
 *   LED switch) and /dev/gpio2 (hold switch: an input with the click wheel,
 *   which takes its interrupt, and an interrupt on each change without).
 *   /dev/gpio1 is left out when the LCD driver owns the backlight.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_DEV_GPIO
int pp502x_dev_gpio_init(void);
#endif

/****************************************************************************
 * Name: pp502x_pwm_setup
 *
 * Description:
 *   Initialize PWM and register the PWM device.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_PP502X_PWM
int pp502x_pwm_setup(void);
#endif

/****************************************************************************
 * Name: pp502x_tone_setup
 *
 * Description:
 *   Register the tone generator of the piezo speaker as /dev/tone0.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_AUDIO_TONE
int pp502x_tone_setup(void);
#endif

/****************************************************************************
 * Name: pp502x_rtc_initialize
 *
 * Description:
 *   Bind the RTC of the power management unit on I2C bus 0 and set the
 *   system time from it.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef HAVE_PCF50605_RTC
int pp502x_rtc_initialize(void);
#endif

#endif /* __ASSEMBLY__ */

#endif /* __BOARDS_ARM_PP502X_APPLE_IPOD_VIDEO_SRC_APPLE_IPOD_VIDEO_H */
