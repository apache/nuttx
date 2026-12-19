/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_adc.c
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
#include <stdint.h>
#include <sys/param.h>

#include <nuttx/debug.h>
#include <nuttx/analog/adc.h>

#include "gd32h7_adc.h"
#include "gd32h779i-eval.h"

#ifdef CONFIG_GD32H7_ADC2

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The routine sequence of ADC2.  IN0 and IN1 are the dedicated analog pads
 * PC2_C and PC3_C, which need no GPIO configuration.
 */

static const uint8_t g_adc2_chanlist[] =
{
  0, 1
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_adc_setup
 *
 * Description:
 *   Register /dev/adc0: ADC2 converting IN0 (PC2_C, wiper of the trimmer
 *   VR1 between VREF and GND) and IN1 (PC3_C, extension header JP7-34), in
 *   this order.
 *
 ****************************************************************************/

int gd32_adc_setup(void)
{
  struct adc_dev_s *adc;
  int ret;

  adc = gd32_adc_initialize(2, g_adc2_chanlist, nitems(g_adc2_chanlist));
  if (adc == NULL)
    {
      aerr("ERROR: gd32_adc_initialize(2) failed\n");
      return -ENODEV;
    }

  ret = adc_register("/dev/adc0", adc);
  if (ret < 0)
    {
      aerr("ERROR: adc_register(/dev/adc0) failed: %d\n", ret);
      return ret;
    }

  return OK;
}

#endif /* CONFIG_GD32H7_ADC2 */
