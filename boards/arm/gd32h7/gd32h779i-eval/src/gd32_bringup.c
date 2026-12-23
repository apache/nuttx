/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_bringup.c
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

#if defined(CONFIG_NET_CDCNCM) && !defined(CONFIG_CDCNCM_COMPOSITE)
#  include <nuttx/usb/cdcncm.h>
#endif

#if defined(CONFIG_RNDIS) && !defined(CONFIG_RNDIS_COMPOSITE)
#  include <nuttx/usb/rndis.h>
#endif

#ifdef CONFIG_VIDEO_FB
#  include <nuttx/video/fb.h>
#endif

#if defined(CONFIG_MTD_PROGMEM) || defined(CONFIG_GD32H7_ECNVM_MTD)
#  include <nuttx/mtd/mtd.h>
#endif

#ifdef CONFIG_INPUT_BUTTONS
#  include <nuttx/input/buttons.h>
#endif

#ifdef CONFIG_GD32H7_I2C2
#  include <nuttx/i2c/i2c_master.h>
#  include "gd32h7_i2c.h"
#endif

#ifdef CONFIG_I2C_EE_24XX
#  include <nuttx/eeprom/eeprom.h>
#endif

#ifdef CONFIG_RTC_DRIVER
#  include <nuttx/timers/rtc.h>
#  include "gd32h7_rtc.h"
#endif

#ifdef CONFIG_GD32H7_LPDTS
#  include "gd32h7_lpdts.h"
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

#ifdef CONFIG_GD32H7_TMU
#  include "gd32h7_tmu.h"
#endif

#ifdef CONFIG_GD32H7_FFT
#  include "gd32h7_fft.h"
#endif

#ifdef CONFIG_GD32H7_PKCAU_MPI
#  include "gd32h7_pkcau.h"
#endif

#ifdef CONFIG_GD32H7_CMP
#  include <nuttx/analog/comp.h>
#  include "gd32h7_cmp.h"
#endif

#ifdef CONFIG_GD32H7_ECNVM_MTD
#  include "gd32h7_progmem.h"
#endif

#ifdef CONFIG_GD32H7_OTP
#  include "gd32h7_otp.h"
#endif

#ifdef CONFIG_GD32H7_TIM_LOWERHALF
#  include "gd32h7_tim_lowerhalf.h"
#endif

#ifdef CONFIG_GD32H7_ONESHOT
#  include <nuttx/timers/oneshot.h>
#endif

#ifdef CONFIG_GD32H7_HWSEM
#  include "gd32h7_hwsem.h"
#endif

#ifdef CONFIG_GD32H7_FAC
#  include "gd32h7_fac.h"
#endif

#ifdef CONFIG_GD32H7_CTC
#  include "gd32h7_ctc.h"
#endif

#ifdef CONFIG_GD32H7_CPDM
#  include "gd32h7_cpdm.h"
#endif

#ifdef CONFIG_GD32H7_EDIM
#  include "gd32h7_edim.h"
#endif

#ifdef CONFIG_GD32H7_EDOUT
#  include "gd32h7_edout.h"
#endif

#ifdef CONFIG_GD32H7_RDCM
#  include "gd32h7_rdcm.h"
#endif

#ifdef CONFIG_GD32H7_GPSI
#  include "gd32h7_gpsi.h"
#endif

#ifdef CONFIG_GD32H7_MDIO
#  include "gd32h7_mdio.h"
#endif

#if defined(CONFIG_GD32H7_RSPDIF) && defined(CONFIG_AUDIO_I2SCHAR)
#  include <nuttx/audio/i2s.h>
#  include "gd32h7_rspdif.h"
#endif

#include "gd32h779i-eval.h"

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
#ifdef CONFIG_GD32H7_I2C2
  struct i2c_master_s *i2c;
#endif
#if defined(CONFIG_MTD_PROGMEM) || defined(CONFIG_GD32H7_ECNVM_MTD)
  struct mtd_dev_s *mtd;
#endif
  int ret = OK;

#ifdef CONFIG_BOARDCTL_RESET_CAUSE
  /* Reset flags of this boot, read by the "resetcause" NSH command */

  gd32_reset_cause_latch();
#endif

#ifdef CONFIG_FS_PROCFS
  /* Mount the procfs file system */

  ret = nx_mount(NULL, "/proc", "procfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to mount procfs: %d\n", ret);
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

#ifdef CONFIG_GD32H7_I2C2
  /* I2C2 as /dev/i2c2 and the AT24C02C EEPROM as /dev/eeprom */

  i2c = gd32_i2cbus_initialize(2);
  if (i2c == NULL)
    {
      syslog(LOG_ERR, "ERROR: Failed to initialize I2C2\n");
    }
  else
    {
#ifdef CONFIG_I2C_DRIVER
      ret = i2c_register(i2c, 2);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register /dev/i2c2: %d\n", ret);
        }
#endif

#ifdef CONFIG_I2C_EE_24XX
      /* 256 bytes at 0x50 (A2..A0 low), write protection off (WP low) */

      ret = ee24xx_initialize(i2c, 0x50, "/dev/eeprom", EEPROM_AT24C02, 0);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register the EEPROM: %d\n",
                 ret);
        }
#endif

#if defined(CONFIG_GD32H7_DCI) && defined(CONFIG_VIDEO_OV2640_SENSOR)
      /* Camera module on the DCI: /dev/video */

      ret = gd32_camera_setup(i2c);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: gd32_camera_setup() failed: %d\n", ret);
        }
#endif
    }
#endif

#if defined(CONFIG_GD32H7_SDIO0) && defined(CONFIG_MMCSD_SDIO)
  /* Micro SD card on SDIO0: /dev/mmcsd0 */

  ret = gd32_sdio_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_sdio_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_MTD_PROGMEM
  /* The progmem region at the end of the internal flash: /dev/progmem */

  mtd = progmem_initialize();
  if (mtd == NULL)
    {
      syslog(LOG_ERR, "ERROR: progmem_initialize() failed\n");
    }
  else
    {
      ret = register_mtddriver("/dev/progmem", mtd, 0755, NULL);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register /dev/progmem: %d\n",
                 ret);
        }
    }
#endif

#ifdef CONFIG_GD32H7_ECNVM_MTD
  /* The start of the extended flash (ECNVM) as /dev/ecnvm */

  mtd = gd32h7_ecnvm_initialize();
  if (mtd == NULL)
    {
      syslog(LOG_ERR, "ERROR: gd32h7_ecnvm_initialize() failed\n");
    }
  else
    {
      ret = register_mtddriver("/dev/ecnvm", mtd, 0755, NULL);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register /dev/ecnvm: %d\n",
                 ret);
        }
    }
#endif

#if defined(CONFIG_GD32H7_OSPI0) && defined(CONFIG_MTD_GD25X512ME)
  /* Octal NOR flash on OSPI0: /dev/ospiflash and /flash */

  ret = gd32_ospi_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_ospi_setup() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_ADC1) || defined(CONFIG_GD32H7_ADC2)
  /* ADC2 on the trimmer and the extension header: /dev/adc0.  ADC1 on
   * PA5 and two internal channels: /dev/adc1.
   */

  ret = gd32_adc_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_adc_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_DAC0
  /* DAC0 on JP71 (OUT1) and the extension header: /dev/dac0 */

  ret = gd32_dac_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_dac_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_VIDEO_FB
  /* LCD on the TLI: /dev/fb0 */

  ret = fb_register(0, 0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: fb_register() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_INPUT_GT9XX
  /* Touch controller of the LCD: /dev/input0 */

  ret = gd32_touchscreen_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the GT911: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_USBHS) && defined(CONFIG_USBHOST)
  /* Start the USB host.  The waiter thread enumerates the devices, so this
   * does not wait for one.
   */

  ret = gd32_usbhost_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_usbhost_setup() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_NET_CDCNCM) && !defined(CONFIG_CDCNCM_COMPOSITE)
  /* CDC-NCM Ethernet over the USB device port */

  ret = cdcncm_initialize(0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: cdcncm_initialize() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_RNDIS) && !defined(CONFIG_RNDIS_COMPOSITE)
  /* RNDIS Ethernet over the USB device port, with the default addresses */

  ret = usbdev_rndis_initialize(NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: usbdev_rndis_initialize() failed: %d\n", ret);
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

#ifdef CONFIG_GD32H7_CAN2
  /* CAN2 as the SocketCAN interface can2 */

  ret = gd32_caninitialize(2);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_caninitialize(2) failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_RTC_DRIVER
  /* RTC as /dev/rtc0 */

  ret = rtc_initialize(0, gd32_rtc_lowerhalf());
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the RTC: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_LPDTS
  /* Temperature of the die: /dev/uorb/sensor_temp0 */

  ret = gd32_lpdts_register(0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the LPDTS: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_SPI5
  /* GD25Q16 flash on SPI5: /dev/spiflash and /flash */

  ret = gd32_spi_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_spi_setup() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_I2S1) && defined(CONFIG_AUDIO_CS4344)
  /* CS4344 DAC on I2S1, headphone jack J2: /dev/audio/pcm0 */

  ret = gd32_i2s_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_i2s_setup() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_SAI1) && defined(CONFIG_AUDIO_CS4344)
  /* CS4344 DAC on SAI1, headphone jack J3: /dev/audio/pcm1 */

  ret = gd32_sai_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_sai_setup() failed: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_HPDF) && defined(CONFIG_AUDIO_I2S)
  /* PDM microphones U11 and U12 on the HPDF: /dev/audio/pcm_in0 */

  ret = gd32_hpdf_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_hpdf_setup() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_WL_ESP_HOSTED_UART
  /* esp-hosted Wi-Fi co-processor on UART6: wlan0 */

  ret = gd32_esp_hosted_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32_esp_hosted_initialize() failed: %d\n",
             ret);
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

#ifdef CONFIG_GD32H7_TMU
  /* CORDIC co-processor as /dev/cordic0 */

  ret = gd32_tmu_register("/dev/cordic0");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the TMU: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_FFT
  /* FFT accelerator as /dev/fft0 */

  ret = gd32_fft_register("/dev/fft0");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the FFT: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_PKCAU_MPI
  /* PKCAU as the multiple precision integer driver /dev/mpi0 */

  ret = gd32_pkcau_mpi_register("/dev/mpi0");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the MPI driver: %d\n",
             ret);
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

#ifdef CONFIG_GD32H7_OTP
  /* OTP as an efuse device: /dev/otp.  Programming is off unless a
   * CONFIG_GD32H7_OTP_WRITE_* option allows it.
   */

  ret = gd32h7_otp_initialize("/dev/otp");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: gd32h7_otp_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_TIMER5_TIM
  /* Basic timers as timer devices: /dev/timer5, 6 and 50 */

  ret = gd32_timer_initialize("/dev/timer5", 5);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register TIMER5: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_TIMER6_TIM
  ret = gd32_timer_initialize("/dev/timer6", 6);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register TIMER6: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_TIMER50_TIM
  ret = gd32_timer_initialize("/dev/timer50", 50);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register TIMER50: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_TIMER51_ONESHOT) && defined(CONFIG_ONESHOT)
  /* TIMER51 as the oneshot timer /dev/oneshot51, 1 us resolution */

  {
    FAR struct oneshot_lowerhalf_s *os = oneshot_initialize(51, 1);

    ret = os != NULL ? oneshot_register("/dev/oneshot51", os) : -ENODEV;
    if (ret < 0)
      {
        syslog(LOG_ERR, "ERROR: Failed to register TIMER51: %d\n", ret);
      }
  }
#endif

#ifdef CONFIG_GD32H7_HWSEM
  /* Hardware semaphores as /dev/hwsem */

  ret = gd32h7_hwsem_register("/dev/hwsem");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the HWSEM: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_FAC
  /* Filter arithmetic accelerator as /dev/fac */

  ret = gd32_fac_register("/dev/fac");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the FAC: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_CTC
  /* IRC48M trim controller as /dev/ctc */

  ret = gd32h7_ctc_register("/dev/ctc");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the CTC: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_CPDM
  /* Clock phase delay modules: /dev/cpdm0 (SDIO0), 1 (SDIO1), 2 (OSPI0)
   * and 3 (OSPI1)
   */

  {
    static const char *const paths[] =
    {
      "/dev/cpdm0", "/dev/cpdm1", "/dev/cpdm2", "/dev/cpdm3"
    };

    int i;

    for (i = 0; i < 4; i++)
      {
        ret = gd32h7_cpdm_register(i, paths[i]);
        if (ret < 0)
          {
            syslog(LOG_ERR, "ERROR: Failed to register CPDM%d: %d\n", i,
                   ret);
          }
      }
  }
#endif

#ifdef CONFIG_GD32H7_EDIM
  /* Encoder digital interface module as /dev/edim */

  ret = gd32_edim_register("/dev/edim");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the EDIM: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_EDOUT
  /* Encoder pulse output as /dev/edout */

  ret = gd32_edout_register("/dev/edout");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the EDOUT: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_RDCM
  /* Resolver to digital converter as /dev/rdcm */

  ret = gd32_rdcm_register("/dev/rdcm");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the RDCM: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_GPSI
  /* Parallel synchronous interface on the camera pins as /dev/gpsi */

  ret = gd32_gpsi_register("/dev/gpsi");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the GPSI: %d\n", ret);
    }
#endif

#ifdef CONFIG_GD32H7_MDIO
  /* MDIO slave on the ENET0 management pins as /dev/mdio */

  ret = gd32_mdio_register("/dev/mdio");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: Failed to register the MDIO: %d\n", ret);
    }
#endif

#if defined(CONFIG_GD32H7_RSPDIF) && defined(CONFIG_AUDIO_I2SCHAR)
  /* S/PDIF receiver as the I2S character device /dev/i2schar0 */

  {
    FAR struct i2s_dev_s *i2s = gd32_rspdif_initialize();

    ret = i2s != NULL ? i2schar_register(i2s, 0) : -ENODEV;
    if (ret < 0)
      {
        syslog(LOG_ERR, "ERROR: Failed to register the RSPDIF: %d\n", ret);
      }
  }
#endif

  UNUSED(ret);
  return OK;
}
