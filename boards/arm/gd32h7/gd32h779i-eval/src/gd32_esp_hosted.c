/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_esp_hosted.c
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

#include <stdbool.h>

#include <nuttx/wireless/esp_hosted.h>

#include "gd32h7_gpio.h"
#include "gd32h779i-eval.h"

#ifdef CONFIG_WL_ESP_HOSTED_UART

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The Wi-Fi co-processor is wired to UART6 (PA15 TX, PB3 RX).  USART0 is
 * the console, so UART6 is the next port.
 */

#define ESP_HOSTED_UART_PATH   "/dev/ttyS1"
#define ESP_HOSTED_UART_BAUD   CONFIG_UART6_BAUD

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void esp_hosted_reset(const struct esp_hosted_lower_s *lower,
                             bool assert);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct esp_hosted_lower_s g_esp_hosted_lower =
{
  .baud      = ESP_HOSTED_UART_BAUD,
  .reset     = esp_hosted_reset,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void esp_hosted_reset(const struct esp_hosted_lower_s *lower,
                             bool assert)
{
  gd32_gpio_write(GPIO_ESP_HOSTED_RESET, !assert);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_esp_hosted_initialize
 *
 * Description:
 *   Configure the RESET line of the Wi-Fi co-processor and register its
 *   network driver on UART6.
 *
 ****************************************************************************/

int gd32_esp_hosted_initialize(void)
{
  gd32_gpio_config(GPIO_ESP_HOSTED_RESET);

  return esp_hosted_register_uart(ESP_HOSTED_UART_PATH,
                                  &g_esp_hosted_lower);
}

#endif /* CONFIG_WL_ESP_HOSTED_UART */
