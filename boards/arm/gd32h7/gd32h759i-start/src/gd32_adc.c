/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_adc.c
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
#include <arch/board/board.h>

#include "gd32h7_gpio.h"
#include "gd32h7_adc.h"
#include "gd32h759i-start.h"

#ifdef CONFIG_GD32H7_ADC0

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The routine sequence of ADC0 and the pins of its channels */

static const uint8_t g_adc0_chanlist[] =
{
  2, 6
};

static const uint32_t g_adc0_pinlist[] =
{
  GPIO_ADC0_IN2, GPIO_ADC0_IN6
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_adc_setup
 *
 * Description:
 *   Register /dev/adc0: ADC0 converting IN2 (PF11, JP9-9) and IN6 (PF12,
 *   JP9-10), in this order.
 *
 ****************************************************************************/

int gd32_adc_setup(void)
{
  struct adc_dev_s *adc;
  size_t i;
  int ret;

  for (i = 0; i < nitems(g_adc0_pinlist); i++)
    {
      gd32_gpio_config(g_adc0_pinlist[i]);
    }

  adc = gd32_adc_initialize(0, g_adc0_chanlist, nitems(g_adc0_chanlist));
  if (adc == NULL)
    {
      aerr("ERROR: gd32_adc_initialize(0) failed\n");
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

#endif /* CONFIG_GD32H7_ADC0 */
