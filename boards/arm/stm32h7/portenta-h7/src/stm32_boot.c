/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_boot.c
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

#include <nuttx/debug.h>

#include <nuttx/board.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "mpu.h"
#include "stm32_gpio.h"
#include "stm32_pwr.h"
#include "stm32_start.h"
#include "hardware/stm32_memorymap.h"
#include "portenta-h7.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_boardinitialize
 *
 * Description:
 *   All STM32 architectures must provide the following entry point.
 *   This entry point is called early in the initialization -- after all
 *   memory has been configured and mapped but before any devices have been
 *   initialized.
 *
 ****************************************************************************/

void stm32_boardinitialize(void)
{
#if defined(CONFIG_STM32_FMC) && defined(CONFIG_ARM_MPU)
  /* The SDRAM is Device memory in the default memory map, map it as
   * normal memory for the heap.
   */

  mpu_priv_extsram(STM32_FMC_BANK5, BOARD_SDRAM1_SIZE);
  mpu_control(true, false, true);
#endif

#ifdef CONFIG_STM32_BKPSRAM
  /* Allow writes to the backup SRAM (.bbram section) */

  stm32_pwr_enablebkp(true);
#endif

#ifdef CONFIG_STM32_ETHMAC
  /* Release the Ethernet PHY from reset */

  stm32_configgpio(GPIO_ETH_RESET);
#endif

#ifdef CONFIG_PORTENTAH7_MACHINE_CONTROL
  /* Serial transceiver: enabled, mode from Kconfig, no slew limit.  The
   * receiver (RE#) is always on, DE is the RS-485 direction pin.
   */

#  ifdef CONFIG_PORTENTAH7_PMC_SERIAL_TERM
  stm32_configgpio(GPIO_PMC_SP335_TERM(1));
  stm32_configgpio(GPIO_PMC_SP335_TXTERM(1));
#  else
  stm32_configgpio(GPIO_PMC_SP335_TERM(0));
  stm32_configgpio(GPIO_PMC_SP335_TXTERM(0));
#  endif
#  ifdef CONFIG_PORTENTAH7_PMC_SERIAL_RS232
  stm32_configgpio(GPIO_PMC_SP335_485(0));
  stm32_configgpio(GPIO_PMC_SP335_HALF(0));
#  elif defined(CONFIG_PORTENTAH7_PMC_SERIAL_RS485_HALF)
  stm32_configgpio(GPIO_PMC_SP335_485(1));
  stm32_configgpio(GPIO_PMC_SP335_HALF(1));
#  else
  stm32_configgpio(GPIO_PMC_SP335_485(1));
  stm32_configgpio(GPIO_PMC_SP335_HALF(0));
#  endif
  stm32_configgpio(GPIO_PMC_SP335_SLEW(1));
  stm32_configgpio(GPIO_PMC_SP335_RE(0));
#  ifdef CONFIG_PORTENTAH7_PMC_SERIAL_RS485_FULL
  stm32_configgpio(GPIO_PMC_SP335_DE(1));
#  else
  stm32_configgpio(GPIO_PMC_SP335_DE(0));
#  endif
  stm32_configgpio(GPIO_PMC_SP335_SHDN(1));

#  ifdef CONFIG_STM32_FDCAN1
  /* CAN transceiver out of standby */

  stm32_configgpio(GPIO_PMC_CAN_STB);
#  endif

  /* Keep the carrier digital outputs off until the drivers are up */

  stm32_configgpio(GPIO_PMC_DOUT0);
  stm32_configgpio(GPIO_PMC_DOUT1);
  stm32_configgpio(GPIO_PMC_DOUT2);
  stm32_configgpio(GPIO_PMC_DOUT3);
  stm32_configgpio(GPIO_PMC_DOUT4);
  stm32_configgpio(GPIO_PMC_DOUT5);
  stm32_configgpio(GPIO_PMC_DOUT6);
  stm32_configgpio(GPIO_PMC_DOUT7);
  stm32_configgpio(GPIO_PMC_DOUT_LATCH);
  stm32_configgpio(GPIO_PMC_PDOUT_LATCH);
#endif

#ifdef CONFIG_STM32_SPI
  /* Configure SPI chip selects */

  stm32_spidev_initialize();
#endif

#ifdef CONFIG_ARCH_LEDS
  /* Configure on-board LEDs if LED support has been selected. */

  board_autoled_initialize();
#endif
}

/****************************************************************************
 * Name: board_late_initialize
 *
 * Description:
 *   If CONFIG_BOARD_LATE_INITIALIZE is selected, then an additional
 *   initialization call will be performed in the boot-up sequence to a
 *   function called board_late_initialize().  board_late_initialize()
 *   will be called immediately after up_initialize() is called and just
 *   before the initial application is started.  This additional
 *   initialization phase may be used, for example, to initialize board-
 *   specific device drivers.
 *
 ****************************************************************************/

#ifdef CONFIG_BOARD_LATE_INITIALIZE
void board_late_initialize(void)
{
  stm32_bringup();
}
#endif
