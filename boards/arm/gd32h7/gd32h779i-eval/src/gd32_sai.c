/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_sai.c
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
#include <nuttx/audio/cs4344.h>
#include <nuttx/audio/i2s.h>
#include <nuttx/audio/pcm.h>

#include "gd32h7_sai.h"
#include "gd32h779i-eval.h"

#if defined(CONFIG_GD32H7_SAI1) && defined(CONFIG_AUDIO_CS4344)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_sai_setup
 *
 * Description:
 *   Initialize the audio block 1 of SAI1 and the CS4344 DAC (U14) that
 *   drives the headphone jack J3, and register them as /dev/audio/pcm1,
 *   through the PCM decoder that reads WAV headers.
 *
 ****************************************************************************/

int gd32_sai_setup(void)
{
  struct audio_lowerhalf_s *cs4344;
  struct audio_lowerhalf_s *pcm;
  struct i2s_dev_s *i2s;
  int ret;

  i2s = gd32_saibus_initialize(1);
  if (i2s == NULL)
    {
      auderr("ERROR: Failed to initialize SAI1\n");
      return -ENODEV;
    }

  cs4344 = cs4344_initialize(i2s);
  if (cs4344 == NULL)
    {
      auderr("ERROR: Failed to initialize the CS4344\n");
      return -ENODEV;
    }

  pcm = pcm_decode_initialize(cs4344);
  if (pcm == NULL)
    {
      auderr("ERROR: Failed to create the PCM decoder\n");
      return -ENODEV;
    }

  ret = audio_register("pcm1", pcm);
  if (ret < 0)
    {
      auderr("ERROR: Failed to register /dev/audio/pcm1: %d\n", ret);
    }

  return ret;
}

#endif /* CONFIG_GD32H7_SAI1 && CONFIG_AUDIO_CS4344 */
