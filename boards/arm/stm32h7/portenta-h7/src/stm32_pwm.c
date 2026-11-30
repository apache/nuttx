/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_pwm.c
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
#include <arch/board/board.h>

#include "stm32_pwm.h"
#include "portenta-h7.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_pwm_register
 ****************************************************************************/

static int stm32_pwm_register(FAR const char *devname, int timer)
{
  FAR struct pwm_lowerhalf_s *pwm;
  int ret;

  pwm = stm32_pwminitialize(timer);
  if (pwm == NULL)
    {
      tmrerr("ERROR: Failed to get TIM%d PWM lower half\n", timer);
      return -ENODEV;
    }

  ret = pwm_register(devname, pwm);
  if (ret < 0)
    {
      tmrerr("ERROR: pwm_register(%s) failed: %d\n", devname, ret);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_pwm_setup
 *
 * Description:
 *   Register the analog outputs: /dev/pwm0 is TIM1 (CH1 = AO1,
 *   CH2 = AO0), /dev/pwm1 is TIM3 (CH2 = AO3).
 *
 ****************************************************************************/

int stm32_pwm_setup(void)
{
  int ret = OK;

#ifdef CONFIG_STM32_TIM1_PWM
  ret = stm32_pwm_register("/dev/pwm0", 1);
  if (ret < 0)
    {
      return ret;
    }
#endif

#ifdef CONFIG_STM32_TIM3_PWM
  ret = stm32_pwm_register("/dev/pwm1", 3);
#endif

  return ret;
}
