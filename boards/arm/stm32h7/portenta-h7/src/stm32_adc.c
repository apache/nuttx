/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_adc.c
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
#include <nuttx/debug.h>

#include <nuttx/analog/adc.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "stm32_adc.h"
#include "stm32_gpio.h"
#include "hardware/stm32h7x3xx_syscfg.h"
#include "portenta-h7.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_STM32_ADC1
#  error "CONFIG_STM32_ADC1 is required for analog input 2"
#endif

#ifndef CONFIG_STM32_ADC3
#  error "CONFIG_STM32_ADC3 is required for analog inputs 0 and 1"
#endif

/* Analog input modes */

#if defined(CONFIG_PORTENTAH7_PMC_AI0_4_20MA)
#  define PMC_AI0_MODE PMC_AI_4_20MA
#elif defined(CONFIG_PORTENTAH7_PMC_AI0_NTC)
#  define PMC_AI0_MODE PMC_AI_NTC
#else
#  define PMC_AI0_MODE PMC_AI_0_10V
#endif

#if defined(CONFIG_PORTENTAH7_PMC_AI1_4_20MA)
#  define PMC_AI1_MODE PMC_AI_4_20MA
#elif defined(CONFIG_PORTENTAH7_PMC_AI1_NTC)
#  define PMC_AI1_MODE PMC_AI_NTC
#else
#  define PMC_AI1_MODE PMC_AI_0_10V
#endif

#if defined(CONFIG_PORTENTAH7_PMC_AI2_4_20MA)
#  define PMC_AI2_MODE PMC_AI_4_20MA
#elif defined(CONFIG_PORTENTAH7_PMC_AI2_NTC)
#  define PMC_AI2_MODE PMC_AI_NTC
#else
#  define PMC_AI2_MODE PMC_AI_0_10V
#endif

/* Mode bit n drives switch IN(4 - n): bit 3 is IN1 */

#define PMC_AI_IN(mode, n)  (((mode) >> (3 - (n))) & 1)

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* /dev/adc0: ADC3, AI0 (PC3_C, INP1) and AI1 (PC2_C, INP0) */

static const uint8_t g_adc3_chanlist[] =
{
  1, 0
};

/* /dev/adc1: ADC1, AI2 (PA1_C, INP1) */

static const uint8_t g_adc1_chanlist[] =
{
  1
};

/* Mode switch pins of AI0-AI2, IN1-IN4 */

static const uint32_t g_ai_mode[3][4] =
{
  {
    GPIO_PMC_AI(GPIO_PORTD, GPIO_PIN4, PMC_AI_IN(PMC_AI0_MODE, 0)),
    GPIO_PMC_AI(GPIO_PORTD, GPIO_PIN5, PMC_AI_IN(PMC_AI0_MODE, 1)),
    GPIO_PMC_AI(GPIO_PORTE, GPIO_PIN3, PMC_AI_IN(PMC_AI0_MODE, 2)),
    GPIO_PMC_AI(GPIO_PORTG, GPIO_PIN3, PMC_AI_IN(PMC_AI0_MODE, 3)),
  },
  {
    GPIO_PMC_AI(GPIO_PORTD, GPIO_PIN7, PMC_AI_IN(PMC_AI1_MODE, 0)),
    GPIO_PMC_AI(GPIO_PORTH, GPIO_PIN6, PMC_AI_IN(PMC_AI1_MODE, 1)),
    GPIO_PMC_AI(GPIO_PORTJ, GPIO_PIN7, PMC_AI_IN(PMC_AI1_MODE, 2)),
    GPIO_PMC_AI(GPIO_PORTH, GPIO_PIN15, PMC_AI_IN(PMC_AI1_MODE, 3)),
  },
  {
    GPIO_PMC_AI(GPIO_PORTH, GPIO_PIN10, PMC_AI_IN(PMC_AI2_MODE, 0)),
    GPIO_PMC_AI(GPIO_PORTA, GPIO_PIN4, PMC_AI_IN(PMC_AI2_MODE, 1)),
    GPIO_PMC_AI(GPIO_PORTA, GPIO_PIN8, PMC_AI_IN(PMC_AI2_MODE, 2)),
    GPIO_PMC_AI(GPIO_PORTC, GPIO_PIN6, PMC_AI_IN(PMC_AI2_MODE, 3)),
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_adc_register
 ****************************************************************************/

static int stm32_adc_register(FAR const char *devname, int intf,
                              FAR const uint8_t *chanlist, int nchannels)
{
  FAR struct adc_dev_s *adc;
  int ret;

  adc = stm32_adc_initialize(intf, chanlist, nchannels);
  if (adc == NULL)
    {
      aerr("ERROR: Failed to get ADC%d interface\n", intf);
      return -ENODEV;
    }

  ret = adc_register(devname, adc);
  if (ret < 0)
    {
      aerr("ERROR: adc_register(%s) failed: %d\n", devname, ret);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_adc_setup
 *
 * Description:
 *   Set the analog input modes and register the ADC drivers.
 *
 ****************************************************************************/

int stm32_adc_setup(void)
{
  int ret;
  int i;
  int j;

  for (i = 0; i < 3; i++)
    {
      for (j = 0; j < 4; j++)
        {
          stm32_configgpio(g_ai_mode[i][j]);
        }
    }

  /* The inputs use the dedicated _C pads, keep them separated from PA1,
   * PC2 and PC3 (SPI2).
   */

  modifyreg32(STM32_SYSCFG_PMC, 0, SYSCFG_PMC_PA1SO | SYSCFG_PMC_PC2SO |
              SYSCFG_PMC_PC3SO);

  ret = stm32_adc_register("/dev/adc0", 3, g_adc3_chanlist,
                           sizeof(g_adc3_chanlist));
  if (ret < 0)
    {
      return ret;
    }

  return stm32_adc_register("/dev/adc1", 1, g_adc1_chanlist,
                            sizeof(g_adc1_chanlist));
}
