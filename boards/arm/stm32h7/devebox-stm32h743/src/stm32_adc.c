/****************************************************************************
 * boards/arm/stm32h7/devebox-stm32h743/src/stm32_adc.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.
 * The ASF licenses this file to you under the Apache License, Version 2.0
 * (the "License"); you may not use this file except in compliance with
 * the License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <syslog.h>

#include <nuttx/debug.h>

#include <nuttx/board.h>
#include <nuttx/analog/adc.h>
#include <arch/board/board.h>

#include "chip.h"
#include "stm32_gpio.h"
#include "stm32_adc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* ADC channel configuration (DevEBox STM32H7XX-M, LQFP100 package):
 *
 * ADC1 IN16 on PA0 — loopback candidate from the board schematic analysis
 *   (task 04 verifies the final pin).  Plain PA0 is ADC1_INP16 (DS12110
 *   Table 9; stm32h7x3xx_pinmap.h GPIO_ADC1_INP16_0); the fast-channel pad
 *   PA0_C (ADC12_INP0) is not bonded out on LQFP100.
 * ADC2 IN15 on PA3 — free pin (PA0-PA4, PB0-PB1, PC0-PC3 are uncommitted;
 *   PA4 is the DAC1_CH1 output and PA2 is kept clean for the task 04
 *   loopback candidate NLPA2 = ADC12_INP14).
 * ADC3 IN10 on PC0 — free pin (PC2 excluded: DCMI per the D8 analysis).
 *
 * The pins are configured directly here rather than through the shared H7
 * x3xx pinmap macros for historical reasons: the original IN0 variant
 * (GPIO_ADC12_INP0_0) references the fast-channel pad PA0_C, which is not
 * bonded out on LQFP100.  The current pins do have working pinmap
 * definitions (GPIO_ADC1_INP16_0 = PA0, GPIO_ADC12_INP15_0 = PA3,
 * GPIO_ADC123_INP10_0 = PC0), so the direct configuration is functionally
 * identical to using them.
 */

#define ADC1_NCHANNELS 1
#define ADC2_NCHANNELS 1
#define ADC3_NCHANNELS 1

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_STM32_ADC1

/* Identifying number of each ADC channel: ADC1 IN16 (PA0) */

static const uint8_t g_adc1_chanlist[ADC1_NCHANNELS] =
{
  16
};

/* Configurations of pins used by each ADC channel: PA0 in analog mode */

static const uint32_t g_adc1_pinlist[ADC1_NCHANNELS] =
{
  GPIO_ANALOG | GPIO_PORTA | GPIO_PIN0
};
#endif

#ifdef CONFIG_STM32_ADC2

/* Identifying number of each ADC channel: ADC2 IN15 (PA3) */

static const uint8_t g_adc2_chanlist[ADC2_NCHANNELS] =
{
  15
};

/* Configurations of pins used by each ADC channel: PA3 in analog mode */

static const uint32_t g_adc2_pinlist[ADC2_NCHANNELS] =
{
  GPIO_ANALOG | GPIO_PORTA | GPIO_PIN3
};
#endif

#ifdef CONFIG_STM32_ADC3

/* Identifying number of each ADC channel: ADC3 IN10 (PC0) */

static const uint8_t g_adc3_chanlist[ADC3_NCHANNELS] =
{
  10
};

/* Configurations of pins used by each ADC channel: PC0 in analog mode */

static const uint32_t g_adc3_pinlist[ADC3_NCHANNELS] =
{
  GPIO_ANALOG | GPIO_PORTC | GPIO_PIN0
};
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_adc_setup
 *
 * Description:
 *   Initialize the ADCs and register the ADC drivers.
 *
 ****************************************************************************/

int stm32_adc_setup(void)
{
  static bool initialized = false;
  struct adc_dev_s *adc;
  int ret;
  int i;

  /* Check if we have already initialized */

  if (initialized)
    {
      return OK;
    }

#ifdef CONFIG_STM32_ADC1

  /* Configure the pins as analog inputs for the selected channels */

  for (i = 0; i < ADC1_NCHANNELS; i++)
    {
      stm32_configgpio(g_adc1_pinlist[i]);
    }

  /* Get an instance of the ADC1 interface */

  adc = stm32_adc_initialize(1, g_adc1_chanlist, ADC1_NCHANNELS);
  if (adc == NULL)
    {
      aerr("ERROR: Failed to get ADC1 interface\n");
      return -ENODEV;
    }

  /* Register the ADC driver at "/dev/adc0" */

  ret = adc_register("/dev/adc0", adc);
  if (ret < 0)
    {
      aerr("ERROR: adc_register(/dev/adc0) failed: %d\n", ret);
      return ret;
    }

  /* Confirmation line for the console log check.  The board configuration
   * routes syslog() to RAMLOG only (RAMLOG_SYSLOG=y, SYSLOG_CONSOLE/
   * SYSLOG_CHAR are not set), so the message is also written directly to
   * the console to make the registration visible in the console log.
   */

  syslog(LOG_INFO, "ADC1: /dev/adc0 registered (IN16/PA0)\n");
#endif

#ifdef CONFIG_STM32_ADC2

  for (i = 0; i < ADC2_NCHANNELS; i++)
    {
      stm32_configgpio(g_adc2_pinlist[i]);
    }

  adc = stm32_adc_initialize(2, g_adc2_chanlist, ADC2_NCHANNELS);
  if (adc == NULL)
    {
      aerr("ERROR: Failed to get ADC2 interface\n");
      return -ENODEV;
    }

  ret = adc_register("/dev/adc1", adc);
  if (ret < 0)
    {
      aerr("ERROR: adc_register(/dev/adc1) failed: %d\n", ret);
      return ret;
    }

  syslog(LOG_INFO, "ADC2: /dev/adc1 registered (IN15/PA3)\n");
#endif

#ifdef CONFIG_STM32_ADC3

  for (i = 0; i < ADC3_NCHANNELS; i++)
    {
      stm32_configgpio(g_adc3_pinlist[i]);
    }

  adc = stm32_adc_initialize(3, g_adc3_chanlist, ADC3_NCHANNELS);
  if (adc == NULL)
    {
      aerr("ERROR: Failed to get ADC3 interface\n");
      return -ENODEV;
    }

  ret = adc_register("/dev/adc2", adc);
  if (ret < 0)
    {
      aerr("ERROR: adc_register(/dev/adc2) failed: %d\n", ret);
      return ret;
    }

  syslog(LOG_INFO, "ADC3: /dev/adc2 registered (IN10/PC0)\n");
#endif

  initialized = true;
  return OK;
}

