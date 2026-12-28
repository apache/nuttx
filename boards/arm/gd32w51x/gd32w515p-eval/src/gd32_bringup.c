/****************************************************************************
 * boards/arm/gd32w51x/gd32w515p-eval/src/gd32_bringup.c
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

#include <sys/param.h>
#include <sys/types.h>
#include <debug.h>

#include <nuttx/fs/fs.h>

#ifdef CONFIG_USERLED_LOWER
#  include <nuttx/leds/userled.h>
#endif
#ifdef CONFIG_INPUT_BUTTONS_LOWER
#  include <nuttx/input/buttons.h>
#endif
#ifdef CONFIG_MTD_PROGMEM
#  include <nuttx/mtd/mtd.h>
#endif
#ifdef CONFIG_I2C_DRIVER
#  include <nuttx/i2c/i2c_master.h>
#endif
#ifdef CONFIG_I2C_EE_24XX
#  include <nuttx/eeprom/eeprom.h>
#endif
#ifdef CONFIG_VIDEO_FB
#  include <nuttx/video/fb.h>
#endif
#ifdef CONFIG_GD32W51X_ADC
#  include <nuttx/analog/adc.h>
#endif
#ifdef CONFIG_GD32W51X_PWM
#  include <nuttx/timers/pwm.h>
#endif
#if defined(CONFIG_CDCACM) && !defined(CONFIG_CDCACM_CONSOLE)
#  include <nuttx/usb/cdcacm.h>
#endif
#if defined(CONFIG_NET_CDCNCM) && !defined(CONFIG_CDCNCM_COMPOSITE)
#  include <nuttx/usb/cdcncm.h>
#endif
#if defined(CONFIG_RNDIS) && !defined(CONFIG_RNDIS_COMPOSITE)
#  include <nuttx/usb/rndis.h>
#endif

#include <arch/board/board.h>

#ifdef CONFIG_GD32W51X_ADC
#  include "gd32w51x_adc.h"
#endif
#ifdef CONFIG_GD32W51X_EFUSE
#  include "gd32w51x_efuse.h"
#endif
#ifdef CONFIG_GD32W51X_I2C1
#  include "gd32w51x_i2c.h"
#endif
#ifdef CONFIG_GD32W51X_PWM
#  include "gd32w51x_pwm.h"
#endif
#ifdef CONFIG_GD32W51X_WIFI
#  include "gd32w51x_wlan.h"
#endif

#include "gd32w515p-eval.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=n && CONFIG_BOARDCTL=y :
 *     Called from the NSH library
 *
 ****************************************************************************/

int gd32_bringup(void)
{
#ifdef CONFIG_MTD_PROGMEM
  struct mtd_dev_s *mtd;
#endif
#ifdef CONFIG_GD32W51X_I2C1
  struct i2c_master_s *i2c;
#endif
#ifdef CONFIG_GD32W51X_ADC
  /* The VR1 potentiometer (PA0, through 1 kOhm), the temperature sensor
   * and the internal reference voltage
   */

  static const uint8_t chanlist[] =
  {
    0, 9, 10
  };

  struct adc_dev_s *adc;
#endif
#if defined(CONFIG_GD32W51X_PWM) && defined(CONFIG_GD32W51X_TIMER0)
  struct pwm_lowerhalf_s *pwm;
#endif
  int ret = OK;

#ifdef CONFIG_FS_PROCFS
  /* Mount the procfs file system */

  ret = nx_mount(NULL, "/proc", "procfs", 0, NULL);
  if (ret < 0)
    {
      ferr("ERROR: Failed to mount procfs at /proc: %d\n", ret);
    }
#endif

#ifdef CONFIG_USERLED_LOWER
  ret = userled_lower_initialize("/dev/userleds");
  if (ret < 0)
    {
      ferr("ERROR: userled_lower_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_INPUT_BUTTONS_LOWER
  /* The Tamper/Wakeup key and the touch keys TK1 and TK2, as /dev/buttons */

  ret = btn_lower_initialize("/dev/buttons");
  if (ret < 0)
    {
      ferr("ERROR: btn_lower_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32W51X_EFUSE
  /* The efuse as /dev/efuse */

  ret = gd32_efuse_initialize("/dev/efuse");
  if (ret < 0)
    {
      ferr("ERROR: gd32_efuse_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32W51X_ADC
  adc = gd32_adc_initialize(0, chanlist, nitems(chanlist));
  if (adc == NULL)
    {
      ferr("ERROR: failed to initialize the ADC\n");
    }
  else
    {
      ret = adc_register("/dev/adc0", adc);
      if (ret < 0)
        {
          ferr("ERROR: failed to register /dev/adc0: %d\n", ret);
        }
    }
#endif

#if defined(CONFIG_GD32W51X_PWM) && defined(CONFIG_GD32W51X_TIMER0)
  /* TIMER0 as /dev/pwm0, channel 2 (TIMER0_CH1) on LED3 */

  pwm = gd32_pwminitialize(0);
  if (pwm == NULL)
    {
      ferr("ERROR: failed to initialize the PWM of TIMER0\n");
    }
  else
    {
      ret = pwm_register("/dev/pwm0", pwm);
      if (ret < 0)
        {
          ferr("ERROR: failed to register /dev/pwm0: %d\n", ret);
        }
    }
#endif

#ifdef CONFIG_GD32W51X_I2C1
  /* I2C1, with the AT24C02C EEPROM as /dev/eeprom */

  i2c = gd32_i2cbus_initialize(1);
  if (i2c == NULL)
    {
      ferr("ERROR: failed to initialize I2C1\n");
    }
  else
    {
#  ifdef CONFIG_I2C_DRIVER
      ret = i2c_register(i2c, 1);
      if (ret < 0)
        {
          ferr("ERROR: failed to register /dev/i2c1: %d\n", ret);
        }
#  endif

#  ifdef CONFIG_I2C_EE_24XX
      ret = ee24xx_initialize(i2c, 0x50, "/dev/eeprom", EEPROM_AT24C02,
                              false);
      if (ret < 0)
        {
          ferr("ERROR: failed to register /dev/eeprom: %d\n", ret);
        }
#  endif
    }
#endif

#ifdef CONFIG_VIDEO_FB
  /* The ILI9341 LCD module on SPI1 as /dev/fb0 */

  ret = fb_register(0, 0);
  if (ret < 0)
    {
      ferr("ERROR: fb_register() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_MTD_PROGMEM
  /* The progmem region of the internal flash as an MTD device, see
   * CONFIG_GD32W51X_PROGMEM_START_ADDR.
   */

  mtd = progmem_initialize();
  if (mtd == NULL)
    {
      ferr("ERROR: progmem_initialize failed\n");
    }
  else
    {
      ret = register_mtddriver("/dev/gd32flash", mtd, 0750, NULL);
      if (ret < 0)
        {
          ferr("ERROR: failed to register /dev/gd32flash: %d\n", ret);
        }
#ifdef CONFIG_FS_LITTLEFS
      else
        {
          ret = nx_mount("/dev/gd32flash", "/data", "littlefs", 0,
                         "autoformat");
          if (ret < 0)
            {
              ferr("ERROR: failed to mount /data: %d\n", ret);
            }
        }
#endif
    }
#endif

#if defined(CONFIG_GD32W51X_SDIO) && defined(CONFIG_MMCSD)
  /* The microSD card as /dev/mmcsd0, mounted on /mnt/sd if it holds a FAT
   * file system, unless it is exported over USB (USB mass storage): the
   * host then owns the file system.
   */

  ret = gd32_sdio_initialize();
  if (ret < 0)
    {
      ferr("ERROR: gd32_sdio_initialize() failed: %d\n", ret);
    }
#  if defined(CONFIG_FS_FAT) && !defined(CONFIG_USBMSC)
  else
    {
      ret = nx_mount("/dev/mmcsd0", "/mnt/sd", "vfat", 0, NULL);
      if (ret < 0)
        {
          ferr("ERROR: failed to mount /mnt/sd: %d\n", ret);
        }
    }
#  endif
#endif

#if defined(CONFIG_GD32W51X_USBFS) && defined(CONFIG_USBHOST)
  /* The USB host on CN1 (/dev/sda for a mass storage device) */

  ret = gd32_usbhost_initialize();
  if (ret < 0)
    {
      ferr("ERROR: gd32_usbhost_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_CDCACM) && !defined(CONFIG_CDCACM_CONSOLE)
  /* The CDC/ACM serial port on the USBFS as /dev/ttyACM0 */

  ret = cdcacm_initialize(0, NULL);
  if (ret < 0)
    {
      ferr("ERROR: cdcacm_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_NET_CDCNCM) && !defined(CONFIG_CDCNCM_COMPOSITE)
  /* The CDC-NCM Ethernet-over-USB on the USBFS as eth0 */

  ret = cdcncm_initialize(0, NULL);
  if (ret < 0)
    {
      ferr("ERROR: cdcncm_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_RNDIS) && !defined(CONFIG_RNDIS_COMPOSITE)
  /* The RNDIS Ethernet-over-USB on the USBFS as eth0, with the default MAC
   * address of the host side of the link (02:00:00:11:22:33)
   */

  ret = usbdev_rndis_initialize(NULL);
  if (ret < 0)
    {
      ferr("ERROR: usbdev_rndis_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32W51X_WIFI
  /* The Wi-Fi as wlan0 */

  ret = gd32_wlan_initialize();
  if (ret < 0)
    {
      ferr("ERROR: gd32_wlan_initialize() failed: %d\n", ret);
    }
#endif

  UNUSED(ret);
  return OK;
}
