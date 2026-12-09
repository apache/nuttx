/****************************************************************************
 * boards/arm/efr32/xg24-ek2703a/src/efr32_adc.c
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

#include <nuttx/analog/adc.h>

#include "efr32_iadc.h"
#include "xg24-ek2703a.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* /dev/adc0 channels: the mikroBUS AN pin and the internal inputs */

static const struct efr32_iadc_chan_s g_adc_chanlist[] =
{
  { EFR32_IADC_PB(0),     EFR32_IADC_GND },  /* 0: PB00, mikroBUS AN */
  { EFR32_IADC_AVDD,      EFR32_IADC_GND },  /* 1: AVDD / 4 */
  { EFR32_IADC_IOVDD,     EFR32_IADC_GND },  /* 2: IOVDD / 4 */
  { EFR32_IADC_DVDD,      EFR32_IADC_GND },  /* 3: DVDD / 4 */
  { EFR32_IADC_DECOUPLE,  EFR32_IADC_GND },  /* 4: DECOUPLE */
  { EFR32_IADC_VSS,       EFR32_IADC_GND },  /* 5: VSS */
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_adc_setup
 *
 * Description:
 *   Register IADC0 as /dev/adc0.
 *
 ****************************************************************************/

int efr32_adc_setup(void)
{
  FAR struct adc_dev_s *adc;

  adc = efr32_iadc_initialize(g_adc_chanlist,
                              sizeof(g_adc_chanlist) /
                              sizeof(g_adc_chanlist[0]));
  if (adc == NULL)
    {
      return -ENODEV;
    }

  return adc_register("/dev/adc0", adc);
}
