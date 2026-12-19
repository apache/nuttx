/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_dac.c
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

#include <nuttx/debug.h>
#include <nuttx/analog/dac.h>

#include "gd32h7_dac.h"
#include "gd32h779i-eval.h"

#ifdef CONFIG_GD32H7_DAC0

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_dac_setup
 *
 * Description:
 *   Register /dev/dac0: DAC0 OUT0 on PA4 (JP8-10) is channel 0 and OUT1 on
 *   PA5 (JP71-2, with JP35 in 2-3) is channel 1.
 *
 ****************************************************************************/

int gd32_dac_setup(void)
{
  struct dac_dev_s *dac;
  int ret;

  dac = gd32_dac_initialize();
  if (dac == NULL)
    {
      aerr("ERROR: gd32_dac_initialize() failed\n");
      return -ENODEV;
    }

  ret = dac_register("/dev/dac0", dac);
  if (ret < 0)
    {
      aerr("ERROR: dac_register(/dev/dac0) failed: %d\n", ret);
      return ret;
    }

  return OK;
}

#endif /* CONFIG_GD32H7_DAC0 */
