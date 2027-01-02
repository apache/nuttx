/****************************************************************************
 * boards/arm/pp502x/apple-ipod-video/src/pp502x_boot.c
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
#include <stdbool.h>
#include <syslog.h>

#include <nuttx/board.h>
#include <nuttx/irq.h>

#include <arch/board/board.h>

#if defined(CONFIG_APPLE_IPOD_VIDEO_LCD) && \
    defined(CONFIG_LCD_FRAMEBUFFER) && defined(CONFIG_VIDEO_FB)
#  define HAVE_LCD_FB 1
#  include <nuttx/video/fb.h>
#endif

#if defined(CONFIG_PP502X_I2C) && defined(CONFIG_I2C_DRIVER)
#  include <nuttx/i2c/i2c_master.h>
#  include "pp502x_i2c.h"
#endif

#include "apple_ipod_video.h"
#include "pp502x_gpio.h"
#include "pp502x_serial_opto.h"

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_PP502X_SERIAL_OPTO
static bool pp502x_hold_state(const struct ipod_clickwheel_hold_s *hold);
static int pp502x_hold_attach(const struct ipod_clickwheel_hold_s *hold,
                              xcpt_t isr, void *arg);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_PP502X_SERIAL_OPTO
static const struct ipod_clickwheel_hold_s g_hold =
{
  .state  = pp502x_hold_state,
  .attach = pp502x_hold_attach,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_hold_state
 *
 * Description:
 *   Return true while the hold switch is on, which pulls its pin low.
 *
 ****************************************************************************/

#ifdef CONFIG_PP502X_SERIAL_OPTO
static bool pp502x_hold_state(const struct ipod_clickwheel_hold_s *hold)
{
  return !pp502x_gpio_get(GPIO_HOLD);
}

/****************************************************************************
 * Name: pp502x_hold_attach
 *
 * Description:
 *   Attach and enable the interrupt of the hold switch on each change, or
 *   disable and detach it if isr is NULL.
 *
 ****************************************************************************/

static int pp502x_hold_attach(const struct ipod_clickwheel_hold_s *hold,
                              xcpt_t isr, void *arg)
{
  int ret;

  if (isr == NULL)
    {
      pp502x_gpio_disable_irq(GPIO_HOLD);
    }

  ret = pp502x_gpio_irq_attach(GPIO_HOLD, PP502X_GPIO_INTR_CHANGE, isr, arg);
  if (ret >= 0 && isr != NULL)
    {
      pp502x_gpio_enable_irq(GPIO_HOLD);
    }

  return ret;
}
#endif

/****************************************************************************
 * Name: pp502x_i2c_register
 *
 * Description:
 *   Register one I2C bus as /dev/i2cN.
 *
 ****************************************************************************/

#if defined(CONFIG_PP502X_I2C) && defined(CONFIG_I2C_DRIVER)
static void pp502x_i2c_register(int bus)
{
  struct i2c_master_s *i2c;
  int ret;

  i2c = pp502x_i2cbus_initialize(bus);
  if (i2c == NULL)
    {
      syslog(LOG_ERR, "Failed to get I2C bus %d\n", bus);
    }
  else
    {
      ret = i2c_register(i2c, bus);
      if (ret < 0)
        {
          syslog(LOG_ERR, "Failed to register /dev/i2c%d: %d\n", bus, ret);
          pp502x_i2cbus_uninitialize(i2c);
        }
    }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_late_initialize
 *
 * Description:
 *   Called after the OS has initialized, before the init task starts.
 *   Registers the GPIO pins with the GPIO driver, the I2C bus as
 *   /dev/i2c0, the LCD as /dev/fb0 and the PWM as /dev/pwm0, each when its
 *   driver is enabled. With the tone driver the PWM is registered as
 *   /dev/tone0 instead. Binds the RTC of the power management unit and
 *   registers the click wheel with the hold switch as /dev/kbd0, each when
 *   its driver is enabled.
 *
 ****************************************************************************/

#ifdef CONFIG_BOARD_LATE_INITIALIZE
void board_late_initialize(void)
{
#ifdef CONFIG_PP502X_SERIAL_OPTO
  struct ipod_clickwheel_lowerhalf_s *wheel;
#endif
#if defined(CONFIG_DEV_GPIO) || defined(HAVE_LCD_FB) || \
    defined(CONFIG_PP502X_PWM) || defined(CONFIG_AUDIO_TONE) || \
    defined(HAVE_PCF50605_RTC) || defined(CONFIG_PP502X_SERIAL_OPTO)
  int ret;
#endif

#ifdef CONFIG_DEV_GPIO
  ret = pp502x_dev_gpio_init();
  if (ret < 0)
    {
      syslog(LOG_ERR, "Failed to initialize GPIO Driver: %d\n", ret);
    }
#endif

#if defined(CONFIG_PP502X_I2C) && defined(CONFIG_I2C_DRIVER)
  pp502x_i2c_register(0);
#endif

#ifdef HAVE_LCD_FB
  ret = fb_register(0, 0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "Failed to register /dev/fb0: %d\n", ret);
    }
#endif

#if defined(CONFIG_AUDIO_TONE)
  ret = pp502x_tone_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: pp502x_tone_setup() failed: %d\n", ret);
    }
#elif defined(CONFIG_PP502X_PWM)
  ret = pp502x_pwm_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: pp502x_pwm_setup() failed: %d\n", ret);
    }
#endif

#ifdef HAVE_PCF50605_RTC
  ret = pp502x_rtc_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "Failed to initialize the RTC: %d\n", ret);
    }
#endif

#ifdef CONFIG_PP502X_SERIAL_OPTO
  pp502x_gpio_set_function(GPIO_HOLD, true);
  pp502x_gpio_setdir(GPIO_HOLD, false);

  wheel = pp502x_serial_opto_initialize();
  ret   = wheel != NULL ?
          ipod_clickwheel_register(wheel, &g_hold, "/dev/kbd0") : -ENODEV;
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register /dev/kbd0: %d\n", ret);
    }
#endif
}
#endif
