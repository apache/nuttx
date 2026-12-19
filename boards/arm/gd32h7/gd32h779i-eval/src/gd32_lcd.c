/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_lcd.c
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

#include <nuttx/board.h>
#include <nuttx/video/fb.h>

#include "gd32h7_gpio.h"
#include "gd32h7_tli.h"
#include "gd32h779i-eval.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_fbinitialize
 *
 * Description:
 *   Start the LCD.  The backlight goes on after the TLI, with a cleared
 *   framebuffer, so that the panel never shows the noise of the memory.
 *
 ****************************************************************************/

int up_fbinitialize(int display)
{
  int ret = gd32_tli_initialize();

  if (ret == OK)
    {
      gd32_gpio_config(GPIO_LCD_BACKLIGHT);
    }

  return ret;
}

/****************************************************************************
 * Name: up_fbgetvplane
 *
 * Description:
 *   Return a reference to the framebuffer object of a video plane.
 *
 ****************************************************************************/

struct fb_vtable_s *up_fbgetvplane(int display, int vplane)
{
  return gd32_tli_getvplane(vplane);
}

/****************************************************************************
 * Name: up_fbuninitialize
 *
 * Description:
 *   Turn the backlight off and stop the LCD.
 *
 ****************************************************************************/

void up_fbuninitialize(int display)
{
  gd32_gpio_write(GPIO_LCD_BACKLIGHT, false);
  gd32_tli_uninitialize();
}
