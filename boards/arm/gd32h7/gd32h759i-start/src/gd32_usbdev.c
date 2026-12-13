/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_usbdev.c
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

#include <nuttx/usb/usbdev.h>

#include "gd32h7_usbdev.h"
#include "gd32h759i-start.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_usbsuspend
 *
 * Description:
 *   Called whenever the USB enters or leaves suspend mode.  The board has
 *   nothing to switch off: the USB PHY is in the MCU.  In device mode the
 *   host supplies VBUS on CN3, so the VBUS switch (PB13) is never driven.
 *
 ****************************************************************************/

void gd32_usbsuspend(struct usbdev_s *dev, bool resume)
{
  uinfo("Resume: %d\n", resume);
}
