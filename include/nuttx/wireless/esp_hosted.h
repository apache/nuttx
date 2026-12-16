/****************************************************************************
 * include/nuttx/wireless/esp_hosted.h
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

#ifndef __INCLUDE_NUTTX_WIRELESS_ESP_HOSTED_H
#define __INCLUDE_NUTTX_WIRELESS_ESP_HOSTED_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/irq.h>
#include <nuttx/sdio.h>
#include <nuttx/spi/spi.h>

#ifdef CONFIG_WL_ESP_HOSTED

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* A Wi-Fi co-processor that runs a firmware compatible with the
 * esp-hosted-mcu protocol is connected to the host through a UART, an SPI
 * bus (mode 3, the host is the master) or an SDIO bus, plus these GPIOs:
 *
 *   RESET      - output, rests high, a low pulse restarts the co-processor
 *
 * And, with SPI:
 *
 *   HANDSHAKE  - input, active high, the co-processor is ready for the next
 *                SPI transaction
 *   DATA READY - input, active high, the co-processor has a frame to send
 *
 * The board logic provides an instance of this structure describing how to
 * drive these lines.  The two inputs need a pull-down: the co-processor
 * releases them while it is in reset.  The chip select must be driven by the
 * board's <spi>select() function for the device ID 'devid'.
 *
 * The SDIO bus needs its usual pull-ups in CMD and DAT0-3.
 */

struct esp_hosted_lower_s
{
#ifdef CONFIG_WL_ESP_HOSTED_SPI
  uint32_t devid;      /* SPI device ID used for chip select */
  uint32_t frequency;  /* SPI clock frequency (Hz) */
#elif defined(CONFIG_WL_ESP_HOSTED_UART)
  uint32_t baud;       /* UART baud rate, 8N1 without flow control */
#endif

  /* Control the RESET line: true = drive it low */

  CODE void (*reset)(FAR const struct esp_hosted_lower_s *lower,
                     bool assert);

#ifdef CONFIG_WL_ESP_HOSTED_SPI
  /* Read the HANDSHAKE and DATA READY lines: true = line high.  They are
   * also called from interrupt context.
   */

  CODE bool (*handshake)(FAR const struct esp_hosted_lower_s *lower);
  CODE bool (*dataready)(FAR const struct esp_hosted_lower_s *lower);

  /* Attach the handlers of the rising edge of each line and enable both
   * interrupts.
   */

  CODE int  (*attach)(FAR const struct esp_hosted_lower_s *lower,
                      xcpt_t handshake, xcpt_t dataready, FAR void *arg);
#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
  /* Enable the interrupt of the SDIO card (DAT1) and call this handler when
   * it comes, or right away if the line is already low; NULL disables it.
   * It is also called from the handler.
   */

  CODE void (*interrupt)(FAR const struct esp_hosted_lower_s *lower,
                         CODE int (*handler)(FAR void *arg), FAR void *arg);
#endif
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: esp_hosted_register, esp_hosted_register_uart,
 *       esp_hosted_register_sdio
 *
 * Description:
 *   Reset the Wi-Fi co-processor, wait for it to boot and register its
 *   network interface.  It blocks for about two seconds.
 *
 * Input Parameters:
 *   spi   - SPI bus the co-processor is connected to
 *   path  - Device path of the UART the co-processor is connected to
 *   sdio  - SDIO bus the co-processor is connected to
 *   lower - Board specific lower half.  It must persist for the lifetime
 *           of the driver.
 *
 * Returned Value:
 *   OK on success; -ENODEV if the co-processor does not answer; another
 *   negated errno value on other failures.
 *
 ****************************************************************************/

#ifdef CONFIG_WL_ESP_HOSTED_SPI
int esp_hosted_register(FAR struct spi_dev_s *spi,
                        FAR const struct esp_hosted_lower_s *lower);
#elif defined(CONFIG_WL_ESP_HOSTED_UART)
int esp_hosted_register_uart(FAR const char *path,
                             FAR const struct esp_hosted_lower_s *lower);
#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
int esp_hosted_register_sdio(FAR struct sdio_dev_s *sdio,
                             FAR const struct esp_hosted_lower_s *lower);
#endif

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_WL_ESP_HOSTED */
#endif /* __INCLUDE_NUTTX_WIRELESS_ESP_HOSTED_H */
