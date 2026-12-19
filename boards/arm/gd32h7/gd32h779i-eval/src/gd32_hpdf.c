/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_hpdf.c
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

#include <nuttx/audio/audio.h>
#include <nuttx/audio/audio_i2s.h>
#include <nuttx/audio/i2s.h>

#include "gd32h7_hpdf.h"
#include "gd32h779i-eval.h"

#if defined(CONFIG_GD32H7_HPDF) && defined(CONFIG_AUDIO_I2S)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_hpdf_setup
 *
 * Description:
 *   Initialize the HPDF with the PDM microphones U11 and U12, and register
 *   them as the capture device /dev/audio/pcm_in0.
 *
 ****************************************************************************/

int gd32_hpdf_setup(void)
{
  struct audio_lowerhalf_s *audio;
  struct i2s_dev_s *hpdf;
  int ret;

  hpdf = gd32_hpdf_initialize();
  if (hpdf == NULL)
    {
      auderr("ERROR: Failed to initialize the HPDF\n");
      return -ENODEV;
    }

  audio = audio_i2s_initialize(hpdf, false);
  if (audio == NULL)
    {
      auderr("ERROR: Failed to create the audio input\n");
      return -ENODEV;
    }

  ret = audio_register("pcm_in0", audio);
  if (ret < 0)
    {
      auderr("ERROR: Failed to register /dev/audio/pcm_in0: %d\n", ret);
    }

  return ret;
}

#endif /* CONFIG_GD32H7_HPDF && CONFIG_AUDIO_I2S */
