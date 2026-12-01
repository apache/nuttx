/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_wlan.c
 *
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
#include <syslog.h>
#include <nuttx/debug.h>
#include <nuttx/macro.h>

#include <nuttx/wireless/ieee80211/bcmf_sdio.h>
#include <nuttx/wireless/ieee80211/bcmf_board.h>

#include <arch/board/board.h>

#include "stm32_gpio.h"
#include "stm32_sdmmc.h"

#include "portenta-h7.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct sdio_dev_s *g_sdio_dev;

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Murata 1DX NVRAM, from the Arduino Portenta H7 Wi-Fi support.  The MAC
 * address comes from the chip OTP.
 */

const char
aligned_data(CONFIG_IEEE80211_BROADCOM_DMABUF_ALIGNMENT)
ap6212_nvram_image[] =
  "manfid=0x2d0"                  "\x00"
  "prodid=0x0726"                 "\x00"
  "vendid=0x14e4"                 "\x00"
  "devid=0x43e2"                  "\x00"
  "boardtype=0x0726"              "\x00"
  "boardrev=0x1202"               "\x00"
  "boardnum=22"                   "\x00"
  "sromrev=11"                    "\x00"
  "boardflags=0x00404201"         "\x00"
  "boardflags3=0x04000000"        "\x00"
  "xtalfreq=37400"                "\x00"
  "nocrc=1"                       "\x00"
  "ag0=0"                         "\x00"
  "aa2g=1"                        "\x00"
  "ccode=ALL"                     "\x00"
  "extpagain2g=0"                 "\x00"
  "pa2ga0=-145,6667,-751"         "\x00"
  "AvVmid_c0=0x0,0xc8"            "\x00"
  "cckpwroffset0=2"               "\x00"
  "maxp2ga0=74"                   "\x00"
  "cckbw202gpo=0"                 "\x00"
  "legofdmbw202gpo=0x88888888"    "\x00"
  "mcsbw202gpo=0xaaaaaaaa"        "\x00"
  "propbw202gpo=0xdd"             "\x00"
  "ofdmdigfilttype=18"            "\x00"
  "ofdmdigfilttypebe=18"          "\x00"
  "papdmode=1"                    "\x00"
  "papdvalidtest=1"               "\x00"
  "pacalidx2g=48"                 "\x00"
  "papdepsoffset=-22"             "\x00"
  "papdendidx=58"                 "\x00"
  "wl0id=0x431b"                  "\x00"
  "muxenab=0x10"                  "\x00"
  "\x00\x00";

const unsigned int ap6212_nvram_image_len = sizeof(ap6212_nvram_image);

/* CYW4343W firmware and CLM blob, provided by the user */

#ifdef PORTENTA_WLAN_FW_FILE
__asm__(".section .rodata\n"
        ".balign 32\n"
        ".globl ap6212_firmware_image\n"
        "ap6212_firmware_image:\n"
        ".incbin \"" STRINGIFY(PORTENTA_WLAN_FW_FILE) "\"\n"
        "ap6212_firmware_image_end:\n"
        ".balign 4\n"
        ".globl ap6212_firmware_len\n"
        "ap6212_firmware_len:\n"
        ".word ap6212_firmware_image_end - ap6212_firmware_image\n"
        ".balign 32\n"
        ".globl ap6212_clm_blob\n"
        "ap6212_clm_blob:\n"
        ".incbin \"" STRINGIFY(PORTENTA_WLAN_CLM_FILE) "\"\n"
        "ap6212_clm_blob_end:\n"
        ".balign 4\n"
        ".globl ap6212_clm_blob_len\n"
        "ap6212_clm_blob_len:\n"
        ".word ap6212_clm_blob_end - ap6212_clm_blob\n"
        ".previous\n");
#else
const uint8_t ap6212_firmware_image[1];
const unsigned int ap6212_firmware_len;
const uint8_t ap6212_clm_blob[1];
const unsigned int ap6212_clm_blob_len;
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: bcmf_board_reset
 ****************************************************************************/

void bcmf_board_reset(int minor, bool reset)
{
  if (minor != SDIO_WLAN0_MINOR)
    {
      return;
    }

  stm32_gpiowrite(GPIO_WLAN_REG_ON, !reset);
}

/****************************************************************************
 * Name: bcmf_board_power
 ****************************************************************************/

void bcmf_board_power(int minor, bool power)
{
  /* The module is powered from the board rails, WL_REG_ON is the reset */
}

/****************************************************************************
 * Name: bcmf_board_initialize
 ****************************************************************************/

void bcmf_board_initialize(int minor)
{
  if (minor != SDIO_WLAN0_MINOR)
    {
      return;
    }

  /* Configure WL_REG_ON and keep the chip in reset */

  stm32_configgpio(GPIO_WLAN_REG_ON);
  bcmf_board_reset(minor, true);
}

/****************************************************************************
 * Name: bcmf_board_setup_oob_irq
 ****************************************************************************/

void bcmf_board_setup_oob_irq(int minor, int (*func)(void *), void *arg)
{
  if (minor != SDIO_WLAN0_MINOR)
    {
      return;
    }

  /* Use the SDIO card in-band interrupt */

  if (g_sdio_dev != NULL)
    {
      sdio_set_sdio_card_isr(g_sdio_dev, func, arg);
    }
}

/****************************************************************************
 * Name: bcmf_board_etheraddr
 ****************************************************************************/

bool bcmf_board_etheraddr(struct ether_addr *ethaddr)
{
  /* Use the MAC address from the chip OTP */

  return false;
}

/****************************************************************************
 * Name: stm32_wlan_initialize
 ****************************************************************************/

int stm32_wlan_initialize(void)
{
  int ret;

#ifndef PORTENTA_WLAN_FW_FILE
  syslog(LOG_ERR, "ERROR: CYW4343W firmware not provided, "
         "see CONFIG_PORTENTAH7_WLAN_FIRMWARE\n");
  return -ENOENT;
#endif

  g_sdio_dev = sdio_initialize(SDIO_WLAN0_SLOTNO);
  if (g_sdio_dev == NULL)
    {
      wlerr("ERROR: Failed to initialize SDIO slot %d\n",
            SDIO_WLAN0_SLOTNO);
      return -ENODEV;
    }

  ret = bcmf_sdio_initialize(SDIO_WLAN0_MINOR, g_sdio_dev);
  if (ret < 0)
    {
      wlerr("ERROR: Failed to bind SDIO to bcmf driver: %d\n", ret);
    }

  return ret;
}
