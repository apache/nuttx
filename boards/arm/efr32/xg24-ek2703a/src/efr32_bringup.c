/****************************************************************************
 * boards/arm/efr32/xg24-ek2703a/src/efr32_bringup.c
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

#include <sys/types.h>
#include <syslog.h>

#include <nuttx/fs/fs.h>

#ifdef CONFIG_USERLED
#  include <nuttx/leds/userled.h>
#endif

#ifdef CONFIG_INPUT_BUTTONS
#  include <nuttx/input/buttons.h>
#endif

#if defined(CONFIG_RTC_DRIVER) && defined(CONFIG_EFR32_BURTC)
#  include <nuttx/timers/rtc.h>
#  include "efr32_burtc.h"
#endif

#ifdef CONFIG_EFR32_EMU_TEMP
#  include "efr32_emu_temp.h"
#endif

#ifdef CONFIG_EFR32_TIMER0_PWM
#  include <nuttx/timers/pwm.h>
#  include "efr32_pwm.h"
#endif

#ifdef CONFIG_EFR32_TIMER1_TIMER
#  include "efr32_tim_lowerhalf.h"
#endif

#if defined(CONFIG_SPI_DRIVER) && defined(CONFIG_EFR32_EUSART1_ISSPI)
#  include <nuttx/spi/spi_transfer.h>
#  include "efr32_spi.h"
#endif

#if defined(CONFIG_I2C_DRIVER) && defined(CONFIG_EFR32_I2C)
#  include <nuttx/i2c/i2c_master.h>
#  include "efr32_i2c.h"
#endif

#ifdef CONFIG_EFR32_WDOG0
#  include "efr32_wdog.h"
#endif

#include "xg24-ek2703a.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_i2c_register
 *
 * Description:
 *   Register one I2C bus as the character device /dev/i2c<bus>.
 *
 ****************************************************************************/

#if defined(CONFIG_I2C_DRIVER) && defined(CONFIG_EFR32_I2C)
static void efr32_i2c_register(int bus)
{
  FAR struct i2c_master_s *i2c;
  int ret;

  i2c = efr32_i2cbus_initialize(bus);
  if (i2c == NULL)
    {
      syslog(LOG_ERR, "Failed to initialize I2C%d\n", bus);
      return;
    }

  ret = i2c_register(i2c, bus);
  if (ret < 0)
    {
      syslog(LOG_ERR, "Failed to register /dev/i2c%d: %d\n", bus, ret);
      efr32_i2cbus_uninitialize(i2c);
    }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=n && CONFIG_BOARDCTL=y :
 *     Called from the NSH library via board_app_initialize()
 *
 ****************************************************************************/

int efr32_bringup(void)
{
  int ret = OK;
#ifdef CONFIG_EFR32_TIMER0_PWM
  FAR struct pwm_lowerhalf_s *pwm;
#endif
#if defined(CONFIG_SPI_DRIVER) && defined(CONFIG_EFR32_EUSART1_ISSPI)
  FAR struct spi_dev_s *spi;
#endif

#ifdef CONFIG_FS_PROCFS
  /* Mount the procfs file system */

  ret = nx_mount(NULL, "/proc", "procfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to mount procfs: %d\n", ret);
    }
#endif

#if defined(CONFIG_USERLED) && !defined(CONFIG_ARCH_LEDS)
  /* Register the LED driver */

  ret = userled_lower_initialize("/dev/userleds");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: userled_lower_initialize() failed: %d\n",
             ret);
    }
#endif

#ifdef CONFIG_INPUT_BUTTONS_LOWER
  /* Register the BUTTON driver */

  ret = btn_lower_initialize("/dev/buttons");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: btn_lower_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_RTC_DRIVER) && defined(CONFIG_EFR32_BURTC)
  /* Register the BURTC as /dev/rtc0 */

  ret = rtc_initialize(0, efr32_burtc_lowerhalf());
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: rtc_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_EFR32_EMU_TEMP
  /* Register the die temperature sensor as /dev/uorb/sensor_temp0 */

  ret = efr32_emu_temp_register(0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: efr32_emu_temp_register() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_EFR32_TIMER0_PWM
  /* Register TIMER0 as the PWM device, channel 1 (CC0) on PA00 */

  pwm = efr32_pwminitialize(0);
  if (pwm == NULL)
    {
      syslog(LOG_ERR, "ERROR: efr32_pwminitialize() failed\n");
    }
  else
    {
      ret = pwm_register("/dev/pwm0", pwm);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: pwm_register() failed: %d\n", ret);
        }
    }
#endif

#ifdef CONFIG_EFR32_TIMER1_TIMER
  /* Register TIMER1 as the timer device */

  ret = efr32_timer_initialize("/dev/timer0", 1);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: efr32_timer_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_SPI_DRIVER) && defined(CONFIG_EFR32_EUSART1_ISSPI)
  /* EUSART1: SPI bus of the mikroBUS socket, /dev/spi1 */

  spi = efr32_spibus_initialize(1);
  if (spi == NULL)
    {
      syslog(LOG_ERR, "ERROR: Failed to initialize EUSART1 as SPI\n");
    }
  else
    {
      ret = spi_register(spi, 1);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register /dev/spi1: %d\n", ret);
        }
    }
#endif

#if defined(CONFIG_I2C_DRIVER) && defined(CONFIG_EFR32_I2C0)
  /* I2C0: mikroBUS socket (PB4/PB5) */

  efr32_i2c_register(0);
#endif

#if defined(CONFIG_I2C_DRIVER) && defined(CONFIG_EFR32_I2C1)
  /* I2C1: Qwiic connector (PC4/PC5) */

  efr32_i2c_register(1);
#endif

#ifdef CONFIG_EFR32_WDOG0
  /* Register the WDOG0 watchdog */

  ret = efr32_wdog_initialize("/dev/watchdog0", 0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: efr32_wdog_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_EFR32_IADC0
  /* Register IADC0 as /dev/adc0 */

  ret = efr32_adc_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "efr32_adc_setup() failed: %d\n", ret);
    }
#endif

  UNUSED(ret);
  return OK;
}
