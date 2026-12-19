/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_camera.c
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
#include <string.h>

#include <nuttx/i2c/i2c_master.h>
#include <nuttx/signal.h>
#include <nuttx/timers/pwm.h>
#include <nuttx/video/imgdata.h>
#include <nuttx/video/imgsensor.h>
#include <nuttx/video/ov2640.h>
#include <nuttx/video/v4l2_cap.h>
#include <arch/board/board.h>

#include "gd32h7_dci.h"
#include "gd32h7_pwm.h"
#include "gd32h779i-eval.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_GD32H7_TIMER0_CH0
#  error "The camera clock needs CONFIG_GD32H7_TIMER0_CH0"
#endif

/* Time with the clock on before the first access to the sensor */

#define CAMERA_CLOCK_DELAY_US   10000

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_camera_setup
 ****************************************************************************/

int gd32_camera_setup(struct i2c_master_s *i2c)
{
  struct pwm_lowerhalf_s *pwm;
  struct imgsensor_s *sensor;
  struct pwm_info_s info;
  int ret;

  /* Input clock of the sensor, which its control bus needs too */

  pwm = gd32_pwminitialize(0);
  if (pwm == NULL)
    {
      return -ENODEV;
    }

  memset(&info, 0, sizeof(info));
  info.frequency           = BOARD_CAMERA_XCLK;
  info.channels[0].channel = 1;
  info.channels[0].duty    = b16HALF;

  ret = pwm->ops->setup(pwm);
  if (ret < 0)
    {
      return ret;
    }

  ret = pwm->ops->start(pwm, &info);
  if (ret < 0)
    {
      return ret;
    }

  nxsig_usleep(CAMERA_CLOCK_DELAY_US);

  sensor = ov2640_sensor_initialize(i2c);
  if (sensor == NULL)
    {
      return -ENOMEM;
    }

  imgdata_register(gd32_dci_initialize());

  ret = imgsensor_register(sensor);
  if (ret < 0)
    {
      return ret;
    }

  return capture_initialize("/dev/video");
}
