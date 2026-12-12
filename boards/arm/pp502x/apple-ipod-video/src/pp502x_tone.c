/****************************************************************************
 * boards/arm/pp502x/apple-ipod-video/src/pp502x_tone.c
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

#include <nuttx/audio/tone.h>
#include <nuttx/debug.h>
#include <nuttx/timers/oneshot.h>
#include <nuttx/timers/pwm.h>

#include "pp502x_oneshot.h"
#include "pp502x_pwm.h"
#include "apple_ipod_video.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* PWM channel 0 drives the piezo speaker */

#define SPEAKER_PWMCHANNEL 0

/* The channel number that the tone driver passes to the PWM lower half */

#define SPEAKER_TONECHANNEL 1

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_tone_setup
 *
 * Description:
 *   Register the tone generator of the piezo speaker as /dev/tone0.
 *
 ****************************************************************************/

int pp502x_tone_setup(void)
{
  static bool initialized = false;
  struct oneshot_lowerhalf_s *oneshot;
  struct pwm_lowerhalf_s *pwm;
  int ret;

  if (!initialized)
    {
      pwm = pp502x_pwminitialize(SPEAKER_PWMCHANNEL);
      if (!pwm)
        {
          auderr("ERROR: Failed to get the PP502x PWM lower half\n");
          return -ENODEV;
        }

      /* The tone driver starts the PWM without opening it */

      pwm->ops->setup(pwm);

      oneshot = pp502x_oneshot_initialize();

      ret = tone_register("/dev/tone0", pwm, SPEAKER_TONECHANNEL, oneshot);
      if (ret < 0)
        {
          auderr("ERROR: tone_register failed: %d\n", ret);
          return ret;
        }

      initialized = true;
    }

  return OK;
}
