/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_i2s.c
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
#include <nuttx/audio/pcm.h>

#include "gd32h7_i2s.h"
#include "gd32h759i-start.h"

#ifdef CONFIG_GD32H7_I2S5

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_i2s_setup
 *
 * Description:
 *   Initialize I2S5 for an I2S amplifier without control interface (such
 *   as the MAX98357A).  Register it as /dev/audio/pcm0, through the PCM
 *   decoder that reads WAV headers, with CONFIG_AUDIO_I2S, and as
 *   /dev/i2schar0 with CONFIG_AUDIO_I2SCHAR.  Only one of them may be used
 *   at a time.
 *
 ****************************************************************************/

int gd32_i2s_setup(void)
{
  struct i2s_dev_s *i2s;
#if defined(CONFIG_AUDIO_I2S) && defined(CONFIG_AUDIO_FORMAT_PCM)
  struct audio_lowerhalf_s *audio_i2s;
  struct audio_lowerhalf_s *pcm;
#endif
  int ret = OK;

  i2s = gd32_i2sbus_initialize(5);
  if (i2s == NULL)
    {
      auderr("ERROR: Failed to initialize I2S5\n");
      return -ENODEV;
    }

#ifdef CONFIG_AUDIO_I2SCHAR
  ret = i2schar_register(i2s, 0);
  if (ret < 0)
    {
      auderr("ERROR: i2schar_register failed: %d\n", ret);
      return ret;
    }
#endif

#if defined(CONFIG_AUDIO_I2S) && defined(CONFIG_AUDIO_FORMAT_PCM)
  audio_i2s = audio_i2s_initialize(i2s, true);
  if (audio_i2s == NULL)
    {
      auderr("ERROR: audio_i2s_initialize failed\n");
      return -ENODEV;
    }

  pcm = pcm_decode_initialize(audio_i2s);
  if (pcm == NULL)
    {
      auderr("ERROR: pcm_decode_initialize failed\n");
      return -ENODEV;
    }

  ret = audio_register("pcm0", pcm);
  if (ret < 0)
    {
      auderr("ERROR: Failed to register /dev/audio/pcm0: %d\n", ret);
    }
#endif

  return ret;
}

#endif /* CONFIG_GD32H7_I2S5 */
