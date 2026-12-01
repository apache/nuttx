/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_bluetooth.c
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
#include <nuttx/signal.h>

#include <nuttx/wireless/bluetooth/bt_uart.h>
#include <nuttx/wireless/bluetooth/bt_uart_shim.h>

#include <arch/board/board.h>

#include "stm32_gpio.h"

#include "portenta-h7.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* CYW4343W Bluetooth patch, provided by the user */

#ifdef PORTENTA_BT_FW_FILE
__asm__(".section .rodata\n"
        ".balign 4\n"
        ".globl g_bt_firmware_hcd\n"
        "g_bt_firmware_hcd:\n"
        ".incbin \"" STRINGIFY(PORTENTA_BT_FW_FILE) "\"\n"
        "g_bt_firmware_hcd_end:\n"
        ".balign 4\n"
        ".globl g_bt_firmware_len\n"
        "g_bt_firmware_len:\n"
        ".word g_bt_firmware_hcd_end - g_bt_firmware_hcd\n"
        ".previous\n");
#else
const uint8_t g_bt_firmware_hcd[1];
const long int g_bt_firmware_len;
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_bluetooth_initialize
 ****************************************************************************/

int stm32_bluetooth_initialize(void)
{
  FAR struct btuart_lowerhalf_s *lower;

#ifndef PORTENTA_BT_FW_FILE
  syslog(LOG_ERR, "ERROR: CYW4343W Bluetooth patch not provided, "
         "see CONFIG_PORTENTAH7_BT_FIRMWARE\n");
  return -ENOENT;
#endif

  stm32_configgpio(GPIO_BT_HOST_WAKE);
  stm32_configgpio(GPIO_BT_DEV_WAKE);
  stm32_configgpio(GPIO_BT_REG_ON);

  /* Reset pulse, then wait for the controller to boot */

  nxsig_usleep(1000);
  stm32_gpiowrite(GPIO_BT_REG_ON, true);
  nxsig_usleep(500000);

  lower = btuart_shim_getdevice(CONFIG_PORTENTAH7_BT_UART);
  if (lower == NULL)
    {
      wlerr("ERROR: Failed to open %s\n", CONFIG_PORTENTAH7_BT_UART);
      return -ENODEV;
    }

  return btuart_register(lower);
}
