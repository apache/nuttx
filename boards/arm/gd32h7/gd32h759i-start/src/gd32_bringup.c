/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_bringup.c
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

#include <arch/board/board.h>

#ifdef CONFIG_USERLED
#  include <nuttx/leds/userled.h>
#endif

#ifdef CONFIG_INPUT_BUTTONS
#  include <nuttx/input/buttons.h>
#endif

#if defined(CONFIG_CDCACM) && !defined(CONFIG_CDCACM_CONSOLE) && \
    !defined(CONFIG_CDCACM_COMPOSITE)
#  include <nuttx/usb/cdcacm.h>
#endif

#if defined(CONFIG_NET_CDCNCM) && !defined(CONFIG_CDCNCM_COMPOSITE)
#  include <nuttx/usb/cdcncm.h>
#endif

#ifdef CONFIG_GD32H7_I2C3
#  include <nuttx/i2c/i2c_master.h>
#  include "gd32h7_i2c.h"
#endif

#ifdef CONFIG_SENSORS_SHT3X
#  include <nuttx/sensors/sht3x.h>
#endif

#ifdef CONFIG_GD32H7_QENCODER
#  include "gd32h7_qencoder.h"
#endif

#ifdef CONFIG_I2C_EE_24XX
#  include <nuttx/eeprom/eeprom.h>
#endif

#ifdef CONFIG_GD32H7_FWDGT
#  include "gd32h7_fwdgt.h"
#endif

#ifdef CONFIG_GD32H7_WWDGT
#  include "gd32h7_wwdgt.h"
#endif

#ifdef CONFIG_GD32H7_CAN
#  include "gd32h7_can.h"
#endif

#ifdef CONFIG_GD32H7_CMP
#  include <nuttx/analog/comp.h>
#  include "gd32h7_cmp.h"
#endif

#ifdef CONFIG_GD32H7_EFUSE
#  include "gd32h7_efuse.h"
#endif

#include "gd32h759i-start.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization.
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=n && CONFIG_BOARDCTL=y :
 *     Called from the NSH library through board_app_initialize().
 *
 ****************************************************************************/

int gd32_bringup(void)
{
#ifdef CONFIG_GD32H7_I2C3
  struct i2c_master_s *i2c;
#endif
  int ret = OK;

#ifdef CONFIG_FS_PROCFS
  /* Mount the procfs file system */

  ret = nx_mount(NULL, "/proc", "procfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to mount procfs: %d\n", ret);
    }
#endif

#ifdef CONFIG_USERLED
  /* Register the LED driver */

  ret = userled_lower_initialize("/dev/userleds");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: userled_lower_initialize() failed: %d\n",
             ret);
    }
#endif

#ifdef CONFIG_INPUT_BUTTONS_LOWER
  /* Register the button driver */

  ret = btn_lower_initialize("/dev/buttons");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: btn_lower_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_USBHS0) && defined(CONFIG_USBHOST)
  /* Start the USB host.  The waiter thread enumerates the devices, so this
   * does not block the boot.
   */

  ret = gd32_usbhost_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_usbhost_setup() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_CDCACM) && !defined(CONFIG_CDCACM_CONSOLE) && \
    !defined(CONFIG_CDCACM_COMPOSITE)
  /* The CDC/ACM serial port on USBHS0 (CN3) as /dev/ttyACM0.  As a console
   * (CONFIG_CDCACM_CONSOLE), NSH starts it through boardctl() instead.
   */

  ret = cdcacm_initialize(0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: cdcacm_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_NET_CDCNCM) && !defined(CONFIG_CDCNCM_COMPOSITE)
  /* The CDC-NCM Ethernet-over-USB on USBHS0 (CN3) */

  ret = cdcncm_initialize(0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: cdcncm_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_FWDGT
  /* Free watchdog (IRC32K) as /dev/watchdog0 */

  gd32_fwdgt_initialize("/dev/watchdog0", BOARD_IRC32K_FREQUENCY);
#endif

#ifdef CONFIG_GD32H7_WWDGT
  /* Window watchdog (PCLK3) as /dev/watchdog1 */

  gd32_wwdgt_initialize("/dev/watchdog1");
#endif

#ifdef CONFIG_GD32H7_EFUSE
  /* Efuse as /dev/efuse; programming is off unless a
   * CONFIG_GD32H7_EFUSE_WRITE_* option allows it.
   */

  ret = gd32h7_efuse_initialize("/dev/efuse");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32h7_efuse_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_PWM
  /* PWM outputs on the Arduino header: /dev/pwm0 (TIMER2) */

  ret = gd32_pwm_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_pwm_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_TIMER2_QE
  /* Quadrature encoder on the Arduino header: /dev/qe0 (TIMER2) */

  ret = gd32_qeinitialize("/dev/qe0", 2);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_qeinitialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_ADC0
  /* ADC0 on the extension header: /dev/adc0 */

  ret = gd32_adc_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_adc_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_DAC0
  /* DAC0 on the Arduino header: /dev/dac0 */

  ret = gd32_dac_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_dac_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_CMP0
  /* Analog comparator CMP0 as /dev/comp0 */

  ret = comp_register("/dev/comp0", gd32_cmp_initialize(0));
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register CMP0: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_CMP1
  /* Analog comparator CMP1 as /dev/comp1 */

  ret = comp_register("/dev/comp1", gd32_cmp_initialize(1));
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register CMP1: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_I2C3
  /* I2C3 on the Arduino header: /dev/i2c3, the SHT3x as /dev/temp0 and
   * a 24xx256 EEPROM as /dev/eeprom
   */

  i2c = gd32_i2cbus_initialize(3);
  if (i2c == NULL)
    {
      syslog(LOG_ERR, "ERROR: Failed to initialize I2C3\n");
    }
  else
    {
#ifdef CONFIG_I2C_DRIVER
      ret = i2c_register(i2c, 3);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register /dev/i2c3: %d\n", ret);
        }
#endif

#ifdef CONFIG_SENSORS_SHT3X
      /* Sensirion SHT3x at 0x44 (ADDR low; 0x45 with ADDR high) */

      ret = sht3x_register("/dev/temp0", i2c, 0x44);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register the SHT3x: %d\n", ret);
        }
#endif

#ifdef CONFIG_I2C_EE_24XX
      /* 24xx256 EEPROM (32 KiB) at 0x50 (A2..A0 low) as /dev/eeprom */

      ret = ee24xx_initialize(i2c, 0x50, "/dev/eeprom", EEPROM_24XX256, 0);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register the EEPROM: %d\n",
                 ret);
        }
#endif
    }
#endif

#ifdef CONFIG_GD32H7_CAN0
  /* CAN0 as the SocketCAN interface can0 */

  ret = gd32_caninitialize(0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_caninitialize(0) failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_CAN1
  /* CAN1 as the SocketCAN interface can1 */

  ret = gd32_caninitialize(1);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_caninitialize(1) failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_SPI3
  /* SPI3 on the Arduino header, with the SD card slot as /dev/mmcsd0 */

  ret = gd32_spi_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_spi_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_FAT_DMAMEMORY
  /* Sector buffers of the FAT file system, before any mount */

  ret = gd32_dma_alloc_init();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_dma_alloc_init() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_SDIO1) && defined(CONFIG_MMCSD_SDIO)
  /* SD card slot on SDIO1 */

  ret = gd32_sdio_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_sdio_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_I2S5
  /* I2S amplifier on I2S5: /dev/audio/pcm0 */

  ret = gd32_i2s_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_i2s_setup() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_OSPI0) && defined(CONFIG_MTD_GD25)
  /* Quad SPI NOR flash on OSPI0: /dev/qspiflash and /flash */

  ret = gd32_ospi_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_ospi_setup() failed: %d\n", ret);
    }
#endif

  UNUSED(ret);
  return OK;
}
