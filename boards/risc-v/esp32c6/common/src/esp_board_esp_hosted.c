/****************************************************************************
 * boards/risc-v/esp32c6/common/src/esp_board_esp_hosted.c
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
#include <stdint.h>
#include <string.h>

#include <nuttx/spi/spi.h>
#include <nuttx/wireless/esp_hosted.h>

#include <arch/chip/gpio_sig_map.h>

#include "espressif/esp_gpio.h"
#include "espressif/esp_spi.h"

#include "esp_board_esp_hosted.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The co-processor is wired to SPI2 plus these lines */

#define ESP_HOSTED_RESET_PIN      1
#define ESP_HOSTED_DATAREADY_PIN  3
#define ESP_HOSTED_HANDSHAKE_PIN  11

/* 80 MHz / 3 */

#define ESP_HOSTED_SPI_FREQ       26666666

/* Longer than the threshold from which the SPI driver uses DMA */

#define ESP_HOSTED_SPI_IDLE_SIZE  128

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void esp_hosted_reset(const struct esp_hosted_lower_s *lower,
                             bool assert);
static bool esp_hosted_handshake(const struct esp_hosted_lower_s *lower);
static bool esp_hosted_dataready(const struct esp_hosted_lower_s *lower);
static int  esp_hosted_attach(const struct esp_hosted_lower_s *lower,
                              xcpt_t handshake, xcpt_t dataready,
                              void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct esp_hosted_lower_s g_esp_hosted_lower =
{
  .devid     = SPIDEV_WIRELESS(0),
  .frequency = ESP_HOSTED_SPI_FREQ,
  .reset     = esp_hosted_reset,
  .handshake = esp_hosted_handshake,
  .dataready = esp_hosted_dataready,
  .attach    = esp_hosted_attach,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void esp_hosted_reset(const struct esp_hosted_lower_s *lower,
                             bool assert)
{
  esp_gpiowrite(ESP_HOSTED_RESET_PIN, !assert);
}

static bool esp_hosted_handshake(const struct esp_hosted_lower_s *lower)
{
  return esp_gpioread(ESP_HOSTED_HANDSHAKE_PIN);
}

static bool esp_hosted_dataready(const struct esp_hosted_lower_s *lower)
{
  return esp_gpioread(ESP_HOSTED_DATAREADY_PIN);
}

static int esp_hosted_attach(const struct esp_hosted_lower_s *lower,
                             xcpt_t handshake, xcpt_t dataready,
                             void *arg)
{
  int ret;

  /* This also enables the interrupt of each pin */

  ret = esp_gpio_irq(ESP_HOSTED_HANDSHAKE_PIN, handshake, arg);
  if (ret < 0)
    {
      return ret;
    }

  return esp_gpio_irq(ESP_HOSTED_DATAREADY_PIN, dataready, arg);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_esp_hosted_initialize
 *
 * Description:
 *   Configure the control lines of the Wi-Fi co-processor and register its
 *   network driver.  It blocks for about two seconds.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int board_esp_hosted_initialize(void)
{
  uint8_t idle[ESP_HOSTED_SPI_IDLE_SIZE] aligned_data(4);
  struct spi_dev_s *spi;

  /* RESET goes to the RST pin of the co-processor board, which has its own
   * pull-up and button: never drive it high.
   */

  esp_gpiowrite(ESP_HOSTED_RESET_PIN, true);
  esp_gpio_matrix_out(ESP_HOSTED_RESET_PIN, SIG_GPIO_OUT_IDX, 0, 0);
  esp_configgpio(ESP_HOSTED_RESET_PIN, OUTPUT_OPEN_DRAIN);

  esp_configgpio(ESP_HOSTED_HANDSHAKE_PIN, INPUT_PULLDOWN | RISING);
  esp_configgpio(ESP_HOSTED_DATAREADY_PIN, INPUT_PULLDOWN | RISING);

  spi = esp_spibus_initialize(ESPRESSIF_SPI2);
  if (spi == NULL)
    {
      wlerr("ERROR: failed to initialize SPI%d\n", ESPRESSIF_SPI2);
      return -ENODEV;
    }

  /* The clock only takes its idle level, high in mode 3, when a transfer
   * starts.  Do one with the chip select high, or the co-processor counts
   * that edge as a bit of the first frame.
   */

  memset(idle, 0, sizeof(idle));
  SPI_LOCK(spi, true);
  SPI_SETFREQUENCY(spi, ESP_HOSTED_SPI_FREQ);
  SPI_SETMODE(spi, SPIDEV_MODE3);
  SPI_SETBITS(spi, 8);
  SPI_EXCHANGE(spi, idle, idle, sizeof(idle));
  SPI_LOCK(spi, false);

  return esp_hosted_register(spi, &g_esp_hosted_lower);
}
