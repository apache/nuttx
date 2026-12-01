/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_bringup.c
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
#include <errno.h>

#include "stm32_i2c.h"
#include "stm32_wdg.h"

#include <arch/board/board.h>

#include <nuttx/fs/fs.h>

#include "portenta-h7.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_i2c_register
 *
 * Description:
 *   Register one I2C drivers for the I2C tool.
 *
 ****************************************************************************/

#if defined(CONFIG_I2C) && defined(CONFIG_SYSTEM_I2CTOOL)
static void stm32_i2c_register(int bus)
{
  struct i2c_master_s *i2c;
  int ret;

  i2c = stm32_i2cbus_initialize(bus);
  if (i2c == NULL)
    {
      syslog(LOG_ERR, "ERROR: Failed to get I2C%d interface\n", bus);
    }
  else
    {
      ret = i2c_register(i2c, bus);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register I2C%d driver: %d\n",
                 bus, ret);
          stm32_i2cbus_uninitialize(i2c);
        }
    }
}
#endif

/****************************************************************************
 * Name: stm32_i2ctool
 *
 * Description:
 *   Register I2C drivers for the I2C tool.
 *
 ****************************************************************************/

#if defined(CONFIG_I2C) && defined(CONFIG_SYSTEM_I2CTOOL)
static void stm32_i2ctool(void)
{
#ifdef CONFIG_STM32_I2C1
  stm32_i2c_register(1);
#endif
#ifdef CONFIG_STM32_I2C2
  stm32_i2c_register(2);
#endif
#ifdef CONFIG_STM32_I2C3
  stm32_i2c_register(3);
#endif
#ifdef CONFIG_STM32_I2C4
  stm32_i2c_register(4);
#endif
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 ****************************************************************************/

int stm32_bringup(void)
{
  int ret = OK;

  UNUSED(ret);

#if defined(CONFIG_I2C) && defined(CONFIG_SYSTEM_I2CTOOL)
  stm32_i2ctool();
#endif

#ifdef CONFIG_STM32_IWDG
  /* Initialize the watchdog timer */

  stm32_iwdginitialize("/dev/watchdog0", STM32_LSI_FREQUENCY);
#endif

#if defined(CONFIG_PORTENTAH7_MACHINE_CONTROL) && defined(CONFIG_RTC_PCF8563)
  ret = stm32_pcf8563_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_pcf8563_initialize() failed: %d\n",
             ret);
    }
#endif

#if defined(CONFIG_STM32_FDCAN_CHARDRIVER) && defined(CONFIG_STM32_FDCAN1)
  ret = stm32_can_setup(1);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register FDCAN1: %d\n", ret);
    }
#endif

#if defined(CONFIG_SENSORS_QENCODER) && \
    defined(CONFIG_PORTENTAH7_MACHINE_CONTROL)
  ret = stm32_qencoder_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_qencoder_initialize() failed: %d\n",
             ret);
    }
#endif

#if defined(CONFIG_PWM) && defined(CONFIG_PORTENTAH7_MACHINE_CONTROL)
  ret = stm32_pwm_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_pwm_setup() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_ADC) && defined(CONFIG_PORTENTAH7_MACHINE_CONTROL)
  ret = stm32_adc_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_adc_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_PORTENTAH7_PMC_TEMP_RTD
  ret = stm32_temp_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_temp_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_DEV_GPIO) && defined(CONFIG_PORTENTAH7_MACHINE_CONTROL)
  ret = stm32_gpio_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_gpio_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_PORTENTAH7_MACHINE_CONTROL) && \
    defined(CONFIG_IOEXPANDER_TCA64XX) && defined(CONFIG_GPIO_LOWER_HALF)
  ret = stm32_tca64xx_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_tca64xx_initialize() failed: %d\n",
             ret);
    }
#endif

#if defined(CONFIG_STM32_I2C1) && defined(CONFIG_DEV_ATECC608)
  ret = stm32_atecc608_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_atecc608_initialize() failed: %d\n",
             ret);
    }
#endif

#if defined(CONFIG_STM32_I2C1) && \
    (defined(CONFIG_MAX1726X) || defined(CONFIG_PF1550))
  ret = stm32_battery_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_battery_initialize() failed: %d\n",
             ret);
    }
#endif

#if defined(CONFIG_STM32_QSPI) && defined(CONFIG_MTD_MX25RXX)
  ret = stm32_mx25_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_mx25_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_IEEE80211_BROADCOM_FULLMAC_SDIO
  ret = stm32_wlan_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_wlan_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_BLUETOOTH_BCM4343X
  ret = stm32_bluetooth_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_bluetooth_initialize() failed: %d\n",
             ret);
    }
#endif

#ifdef CONFIG_FS_PROCFS
  /* Mount the procfs file system */

  ret = nx_mount(NULL, STM32_PROCFS_MOUNTPOINT, "procfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR,
             "ERROR: Failed to mount the PROC filesystem: %d\n",  ret);
    }
#endif

#ifdef CONFIG_FS_TMPFS
  /* Mount the tmpfs file system */

  ret = nx_mount(NULL, CONFIG_LIBC_TMPDIR, "tmpfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to mount tmpfs at %s: %d\n",
             CONFIG_LIBC_TMPDIR, ret);
    }
#endif

  return OK;
}
