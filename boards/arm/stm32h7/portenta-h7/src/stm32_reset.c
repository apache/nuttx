/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_reset.c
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
#include <nuttx/arch.h>

#include <sys/boardctl.h>

#include "arm_internal.h"
#include "stm32_pwr.h"
#include "stm32_rcc.h"
#include "hardware/stm32_rtcc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The Arduino bootloader stays in DFU mode if this magic is found in
 * the RTC backup register 0 after reset.
 */

#define ARDUINO_BOOTLOADER_MAGIC  0xdf59

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_reset
 *
 * Description:
 *   Reset board.  Support for this function is required by board-level
 *   logic if CONFIG_BOARDCTL_RESET is selected.
 *
 * Input Parameters:
 *   status - Status information provided with the reset event.  This
 *            meaning of this status information is board-specific.  If not
 *            used by a board, the value zero may be provided in calls to
 *            board_reset().
 *
 * Returned Value:
 *   If this function returns, then it was not possible to power-off the
 *   board due to some constraints.  The return value int this case is a
 *   board-specific reason for the failure to shutdown.
 *
 ****************************************************************************/

int board_reset(int status)
{
#ifdef CONFIG_PORTENTAH7_ARDUINO_BOOTLOADER
  if (status == BOARDIOC_SOFTRESETCAUSE_ENTER_BOOTLOADER)
    {
      modifyreg32(STM32_RCC_APB4ENR, 0, RCC_APB4ENR_RTCAPBEN);
      stm32_pwr_enablebkp(true);
      putreg32(ARDUINO_BOOTLOADER_MAGIC, STM32_RTC_BKR(0));

      /* Read it back so the write completes before the reset */

      getreg32(STM32_RTC_BKR(0));
    }
#endif

  up_systemreset();
  return 0;
}
