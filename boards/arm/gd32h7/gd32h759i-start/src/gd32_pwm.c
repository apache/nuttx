/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_pwm.c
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
#include <nuttx/debug.h>

#include <nuttx/timers/pwm.h>

#include "gd32h7_pwm.h"
#include "gd32h759i-start.h"

#ifdef CONFIG_GD32H7_PWM

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_pwm_setup
 *
 * Description:
 *   Register the PWM devices of the board:
 *
 *     /dev/pwm0  TIMER2, CH1 on PA7 (JP6 D5) and CH2 on PB0 (JP6 D6),
 *                PWM channels 2 and 3
 *
 ****************************************************************************/

int gd32_pwm_setup(void)
{
#ifdef CONFIG_GD32H7_TIMER2_PWM
  struct pwm_lowerhalf_s *pwm;
  int ret;

  pwm = gd32_pwminitialize(2);
  if (pwm == NULL)
    {
      pwmerr("ERROR: gd32_pwminitialize(2) failed\n");
      return -ENODEV;
    }

  ret = pwm_register("/dev/pwm0", pwm);
  if (ret < 0)
    {
      pwmerr("ERROR: pwm_register(/dev/pwm0) failed: %d\n", ret);
      return ret;
    }
#endif

  return OK;
}

#endif /* CONFIG_GD32H7_PWM */
