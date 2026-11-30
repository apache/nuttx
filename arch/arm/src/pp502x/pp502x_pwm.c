/****************************************************************************
 * arch/arm/src/pp502x/pp502x_pwm.c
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
#include <inttypes.h>
#include <stdint.h>

#include <nuttx/debug.h>
#include <nuttx/timers/pwm.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/pp502x_pwm.h"
#include "hardware/pp502x_sysctl.h"
#include "pp502x_pwm.h"

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* PWM driver methods */

static int pwm_setup(struct pwm_lowerhalf_s *dev);
static int pwm_shutdown(struct pwm_lowerhalf_s *dev);
static int pwm_start(struct pwm_lowerhalf_s *dev,
                     const struct pwm_info_s *info);
static int pwm_stop(struct pwm_lowerhalf_s *dev);
static int pwm_ioctl(struct pwm_lowerhalf_s *dev,
                     int cmd, unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* This is the list of lower half PWM driver methods used by the upper half
 * driver
 */

static const struct pwm_ops_s g_pwmops =
{
  .setup      = pwm_setup,
  .shutdown   = pwm_shutdown,
  .start      = pwm_start,
  .stop       = pwm_stop,
  .ioctl      = pwm_ioctl,
};

static struct pwm_lowerhalf_s g_pwm_ch0 =
{
  .ops        = &g_pwmops,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pwm_setup
 *
 * Description:
 *   This method is called when the driver is opened.  The lower half driver
 *   should configure and initialize the device so that it is ready for use.
 *   It should not, however, output pulses until the start method is called.
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *
 * Returned Value:
 *   OK on success; A negated errno value on failure.
 *
 ****************************************************************************/

static int pwm_setup(struct pwm_lowerhalf_s *dev)
{
  modifyreg32(PP502X_DEV_INIT1, PP502X_DEV_INIT1_PWM0_MASK, 0);
  modifyreg32(PP502X_DEV_EN, 0, PP502X_DEV_PWM);
  putreg32(0, PP502X_PWM0_CTRL);

  return OK;
}

/****************************************************************************
 * Name: pwm_shutdown
 *
 * Description:
 *   This method is called when the driver is closed.  It stops the output
 *   and the clock of the block.
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *
 * Returned Value:
 *   OK on success; A negated errno value on failure.
 *
 ****************************************************************************/

static int pwm_shutdown(struct pwm_lowerhalf_s *dev)
{
  putreg32(0, PP502X_PWM0_CTRL);
  modifyreg32(PP502X_DEV_EN, PP502X_DEV_PWM, 0);

  return OK;
}

/****************************************************************************
 * Name: pwm_start
 *
 * Description:
 *   (Re-)initialize the timer resources and start the pulsed output.  A
 *   duty of 0% stops the output.
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *   info - A reference to the characteristics of the pulsed output
 *
 * Returned Value:
 *   OK on success; A negated errno value on failure.
 *
 ****************************************************************************/

static int pwm_start(struct pwm_lowerhalf_s *dev,
                     const struct pwm_info_s *info)
{
  uint32_t frequency;
  uint32_t divider = 0;
  uint32_t duty;

  if (info->channels[0].duty == 0)
    {
      /* Output nothing if duty cycle is 0% */

      putreg32(0, PP502X_PWM0_CTRL);
      return OK;
    }

#ifdef CONFIG_PWM_FREQUENCY_FIXED
  frequency = b32toi(info->frequency);
#else
  frequency = info->frequency;
#endif

  if (frequency > 0)
    {
      divider = (BOARD_XTAL_FREQUENCY / PP502X_PWM_STEPS + frequency / 2) /
                frequency;
    }

  if (divider < 2 || divider > PP502X_PWM_CTRL_PERIOD_MASK + 1)
    {
      pwmerr("Frequency out of range. %" PRIu32 "\n", frequency);
      return -EINVAL;
    }

  duty = (info->channels[0].duty * PP502X_PWM_STEPS + 0x8000) >> 16;
  if (duty < 1)
    {
      duty = 1;
    }
  else if (duty > PP502X_PWM_STEPS - 1)
    {
      duty = PP502X_PWM_STEPS - 1;
    }

  /* The period is only written while the output is stopped */

  putreg32(0, PP502X_PWM0_CTRL);
  putreg32(PP502X_PWM_CTRL_ENABLE | duty << PP502X_PWM_CTRL_DUTY_SHIFT |
           (divider - 1), PP502X_PWM0_CTRL);

  return OK;
}

/****************************************************************************
 * Name: pwm_stop
 *
 * Description:
 *   Stop the pulsed output and reset the timer resources
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *
 * Returned Value:
 *   OK on success; A negated errno value on failure.
 *
 ****************************************************************************/

static int pwm_stop(struct pwm_lowerhalf_s *dev)
{
  putreg32(0, PP502X_PWM0_CTRL);

  return OK;
}

/****************************************************************************
 * Name: pwm_ioctl
 *
 * Description:
 *   Lower-half logic may support platform-specific ioctl commands
 *
 * Input Parameters:
 *   dev - A reference to the lower half PWM driver state structure
 *   cmd - The ioctl command
 *   arg - The argument accompanying the ioctl command
 *
 * Returned Value:
 *   OK on success; A negated errno value on failure.
 *
 ****************************************************************************/

static int pwm_ioctl(struct pwm_lowerhalf_s *dev, int cmd,
                     unsigned long arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_pwminitialize
 *
 * Description:
 *   Initialize PWM channel for use with the upper-half PWM driver.
 *
 * Input Parameters:
 *   channel - PWM channel number.  Only channel 0 is supported.
 *
 * Returned Value:
 *   On success, a pointer to the PP502x lower half PWM driver is returned.
 *   NULL is returned on any failure.
 *
 ****************************************************************************/

struct pwm_lowerhalf_s *pp502x_pwminitialize(int channel)
{
  if (channel != 0)
    {
      pwmerr("Illegal channel number:%d\n", channel);
      return NULL;
    }

  return &g_pwm_ch0;
}
