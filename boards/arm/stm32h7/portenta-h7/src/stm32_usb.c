/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_usb.c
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

#include <stdbool.h>
#include <nuttx/debug.h>
#include <nuttx/arch.h>
#include <nuttx/usb/usbdev.h>

#include "stm32_gpio.h"
#include "stm32_otg.h"
#include "portenta-h7.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  stm32_usbsuspend
 *
 * Description:
 *   Called when the USB enters or leaves suspend mode.
 *
 ****************************************************************************/

void stm32_usbsuspend(struct usbdev_s *dev, bool resume)
{
  uinfo("resume: %d\n", resume);
}

#ifdef CONFIG_STM32_OTGHS_EXTERNAL_ULPI
/****************************************************************************
 * Name:  stm32_usbulpireset
 *
 * Description:
 *   Reset the external ULPI PHY.
 *
 ****************************************************************************/

void stm32_usbulpireset(struct usbdev_s *dev)
{
  stm32_configgpio(GPIO_ULPI_RESET);

  stm32_gpiowrite(GPIO_ULPI_RESET, false);
  up_mdelay(10);
  stm32_gpiowrite(GPIO_ULPI_RESET, true);
  up_mdelay(10);
}
#endif
