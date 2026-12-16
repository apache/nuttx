/****************************************************************************
 * boards/arm/stm32h7/weact-stm32h743/src/stm32_esp_hosted.c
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

#include <debug.h>
#include <errno.h>
#include <stdbool.h>

#include <nuttx/sdio.h>
#include <nuttx/spi/spi.h>
#include <nuttx/wireless/esp_hosted.h>

#include "stm32_exti.h"
#include "stm32_gpio.h"
#include "stm32_sdmmc.h"
#include "stm32_spi.h"
#include "weact-stm32h743.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_WL_ESP_HOSTED_SPI

/* The Wi-Fi co-processor is wired to SPI2 */

#define ESP_HOSTED_SPI_BUS     2

/* SPI2 runs from PLL2P: 75 MHz / 4 */

#define ESP_HOSTED_SPI_FREQ    18750000

#elif defined(CONFIG_WL_ESP_HOSTED_SDIO) && \
      defined(CONFIG_SDMMC1_WIDTH_D1_ONLY)

/* SDMMC1 does not report the interrupt of the card when the data uses only
 * D0, but the card signals it in D1 all the same: take it from the pin.
 */

#define ESP_HOSTED_SDIO_EXTI   (GPIO_INPUT | GPIO_PULLUP | GPIO_EXTI | \
                                GPIO_PORTC | GPIO_PIN9)

#elif defined(CONFIG_WL_ESP_HOSTED_UART)

/* The Wi-Fi co-processor is wired to USART1 on PA9 and PA10.  UART4 is the
 * console.
 */

#define ESP_HOSTED_UART_PATH   "/dev/ttyS1"
#define ESP_HOSTED_UART_BAUD   CONFIG_USART1_BAUD

#endif

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void esp_hosted_reset(const struct esp_hosted_lower_s *lower,
                             bool assert);
#ifdef CONFIG_WL_ESP_HOSTED_SPI
static bool esp_hosted_handshake(const struct esp_hosted_lower_s *lower);
static bool esp_hosted_dataready(const struct esp_hosted_lower_s *lower);
static int  esp_hosted_attach(const struct esp_hosted_lower_s *lower,
                              xcpt_t handshake, xcpt_t dataready,
                              void *arg);
#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
static void esp_hosted_interrupt(const struct esp_hosted_lower_s *lower,
                                 int (*handler)(void *arg), void *arg);

#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct esp_hosted_lower_s g_esp_hosted_lower =
{
  .reset     = esp_hosted_reset,
#ifdef CONFIG_WL_ESP_HOSTED_SPI
  .devid     = SPIDEV_WIRELESS(0),
  .frequency = ESP_HOSTED_SPI_FREQ,
  .handshake = esp_hosted_handshake,
  .dataready = esp_hosted_dataready,
  .attach    = esp_hosted_attach,
#elif defined(CONFIG_WL_ESP_HOSTED_UART)
  .baud      = ESP_HOSTED_UART_BAUD,
#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
  .interrupt = esp_hosted_interrupt,
#endif
};

#ifdef CONFIG_WL_ESP_HOSTED_SDIO
static struct sdio_dev_s *g_esp_hosted_sdio;
#endif

#ifdef ESP_HOSTED_SDIO_EXTI
static int (*g_esp_hosted_handler)(void *arg);
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void esp_hosted_reset(const struct esp_hosted_lower_s *lower,
                             bool assert)
{
  stm32_gpiowrite(GPIO_ESP_HOSTED_RESET, !assert);
}

#ifdef CONFIG_WL_ESP_HOSTED_SPI
static bool esp_hosted_handshake(const struct esp_hosted_lower_s *lower)
{
  return stm32_gpioread(GPIO_ESP_HOSTED_HANDSHAKE);
}

static bool esp_hosted_dataready(const struct esp_hosted_lower_s *lower)
{
  return stm32_gpioread(GPIO_ESP_HOSTED_DATAREADY);
}

static int esp_hosted_attach(const struct esp_hosted_lower_s *lower,
                             xcpt_t handshake, xcpt_t dataready,
                             void *arg)
{
  int ret;

  ret = stm32_gpiosetevent(GPIO_ESP_HOSTED_HANDSHAKE, true, false, true,
                           handshake, arg);
  if (ret < 0)
    {
      return ret;
    }

  return stm32_gpiosetevent(GPIO_ESP_HOSTED_DATAREADY, true, false, true,
                            dataready, arg);
}
#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
#ifdef ESP_HOSTED_SDIO_EXTI
static int esp_hosted_d1_isr(int irq, void *context, void *arg)
{
  return g_esp_hosted_handler != NULL ? g_esp_hosted_handler(arg) : OK;
}
#endif

static void esp_hosted_interrupt(const struct esp_hosted_lower_s *lower,
                                 int (*handler)(void *arg), void *arg)
{
  irqstate_t flags = enter_critical_section();

#ifdef ESP_HOSTED_SDIO_EXTI
  g_esp_hosted_handler = handler;
  stm32_gpiosetevent(ESP_HOSTED_SDIO_EXTI, false, handler != NULL, false,
                     handler != NULL ? esp_hosted_d1_isr : NULL, arg);

  /* The line is active low and there is no edge if it is already low */

  if (handler != NULL && !stm32_gpioread(ESP_HOSTED_SDIO_EXTI))
    {
      handler(arg);
    }
#else
  sdio_set_sdio_card_isr(g_esp_hosted_sdio, handler, arg);
#endif

  leave_critical_section(flags);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_esp_hosted_initialize
 *
 * Description:
 *   Configure the control lines of the Wi-Fi co-processor and register its
 *   network driver.
 *
 ****************************************************************************/

int stm32_esp_hosted_initialize(void)
{
#ifdef CONFIG_WL_ESP_HOSTED_SPI
  struct spi_dev_s *spi;

  stm32_configgpio(GPIO_ESP_HOSTED_RESET);
  stm32_configgpio(GPIO_ESP_HOSTED_HANDSHAKE);
  stm32_configgpio(GPIO_ESP_HOSTED_DATAREADY);

  spi = stm32_spibus_initialize(ESP_HOSTED_SPI_BUS);
  if (spi == NULL)
    {
      wlerr("ERROR: failed to initialize SPI%d\n", ESP_HOSTED_SPI_BUS);
      return -ENODEV;
    }

  return esp_hosted_register(spi, &g_esp_hosted_lower);
#elif defined(CONFIG_WL_ESP_HOSTED_UART)
  stm32_configgpio(GPIO_ESP_HOSTED_RESET);

  return esp_hosted_register_uart(ESP_HOSTED_UART_PATH,
                                  &g_esp_hosted_lower);
#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
  stm32_configgpio(GPIO_ESP_HOSTED_RESET);

  g_esp_hosted_sdio = sdio_initialize(SDIO_SLOTNO);
  if (g_esp_hosted_sdio == NULL)
    {
      wlerr("ERROR: failed to initialize SDMMC1\n");
      return -ENODEV;
    }

  return esp_hosted_register_sdio(g_esp_hosted_sdio, &g_esp_hosted_lower);
#endif
}
