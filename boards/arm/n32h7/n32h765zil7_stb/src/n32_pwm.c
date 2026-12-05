/****************************************************************************
 * boards/arm/n32h7/n32h765zil7_stb/src/n32_pwm.c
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
#include <debug.h>

#include <nuttx/timers/pwm.h>
#include <sys/stat.h>
#include <arch/board/board.h>

#include "chip.h"
#include "arm_internal.h"
#include "n32_pwm.h"
#include "n32h765zil7_stb.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

#define HAVE_PWM 1

#ifndef CONFIG_PWM
#  undef HAVE_PWM
#endif

#ifndef CONFIG_N32H7_ATIM1
#  undef HAVE_PWM
#endif

#ifndef CONFIG_N32H7_ATIM1_PWM
#  undef HAVE_PWM
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: n32_pwm_setup
 *
 * Description:
 *   Initialize PWM and register the PWM device.
 *
 ****************************************************************************/

int n32_pwm_setup(void)
{
#ifdef HAVE_PWM
  static bool initialized = false;
  struct pwm_lowerhalf_s *pwm;
  int ret;

  /* Have we already initialized? */

  if (!initialized)
    {
      mkdir("/dev/pwm", 0666);

      /* Get an instance of the PWM interface */

      pwm = n32_pwminitialize(N32H762IIL7_PWM0TIMER);
      if (!pwm)
        {
          tmrerr("ERROR: Failed to get the N32H7 PWM lower half\n");
          return -ENODEV;
        }

      /* Register the PWM driver at "/dev/pwm/0" */

      ret = pwm_register("/dev/pwm/0", pwm);
      if (ret < 0)
        {
          tmrerr("ERROR: pwm_register failed: %d\n", ret);
          return ret;
        }

      /* Get an instance of the PWM interface */

      pwm = n32_pwminitialize(N32H762IIL7_PWM1TIMER);
      if (!pwm)
        {
          tmrerr("ERROR: Failed to get the N32H7 PWM lower half\n");
          return -ENODEV;
        }

      /* Register the PWM driver at "/dev/pwm/1" */

      ret = pwm_register("/dev/pwm/1", pwm);
      if (ret < 0)
        {
          tmrerr("ERROR: pwm_register failed: %d\n", ret);
          return ret;
        }

      /* Now we are initialized */

      initialized = true;
    }

  return OK;
#else
  return -ENODEV;
#endif
}
