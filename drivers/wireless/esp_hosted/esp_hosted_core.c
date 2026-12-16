/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_core.c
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

#include <assert.h>
#include <debug.h>
#include <errno.h>
#include <fcntl.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/kmalloc.h>
#include <nuttx/signal.h>

#include "esp_hosted.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_WL_ESP_HOSTED_SDIO
/* The heap may be in several memories, and the DMA of the SDIO controller
 * may not reach all of them.
 */

static struct esph_dev_s g_esph_sdio;
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Only one co-processor is supported */

FAR struct esph_dev_s *g_esph_dev;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_boot_event
 *
 * Description:
 *   Handle the event the co-processor sends when it starts.
 *
 ****************************************************************************/

static void esph_boot_event(FAR struct esph_dev_s *dev,
                            FAR const uint8_t *payload, size_t len)
{
  struct esph_boot_s boot;

  if (esph_boot_parse(payload, len, &boot) < 0)
    {
      dev->stats.rxbad++;
      return;
    }

  /* A message cut by the restart will not be completed */

  esph_reasm_reset(&dev->rpcrx);

  dev->boot = boot;
  dev->stats.boots++;

  /* There will be no response to a command sent before the restart */

  esph_rpc_cancel(dev);
  esph_netdev_restart(dev);
#ifdef CONFIG_WL_ESP_HOSTED_BT
  esph_bt_restart(dev);
#endif

  /* The last step: who waits for this sends a command right away, which
   * must not be cancelled.
   */

  nxsem_post(&dev->boot_sem);
}

/****************************************************************************
 * Name: esph_serial_rx
 *
 * Description:
 *   Handle a frame of the RPC interface.
 *
 ****************************************************************************/

static void esph_serial_rx(FAR struct esph_dev_s *dev,
                           FAR const uint8_t *payload, size_t len, bool more)
{
  FAR const uint8_t *msg;
  size_t msglen;
  bool event;
  int ret;

  ret = esph_reasm_add(&dev->rpcrx, payload, len, more);
  if (ret == 0)
    {
      return;
    }

  if (ret < 0 ||
      esph_tlv_parse(dev->rpcrx.buf, dev->rpcrx.len, &event, &msg,
                     &msglen) < 0)
    {
      dev->stats.rpcbad++;
    }
  else
    {
      esph_rpc_rx(dev, msg, msglen);
    }

  esph_reasm_reset(&dev->rpcrx);
}

/****************************************************************************
 * Name: esph_alloc
 *
 * Description:
 *   Allocate the driver state.
 *
 ****************************************************************************/

static int esph_alloc(FAR const struct esp_hosted_lower_s *lower,
                      FAR struct esph_dev_s **devp)
{
  FAR struct esph_dev_s *dev;

  DEBUGASSERT(lower != NULL);

  if (g_esph_dev != NULL)
    {
      return -EBUSY;
    }

#ifdef CONFIG_WL_ESP_HOSTED_SDIO
  dev = &g_esph_sdio;
  memset(dev, 0, sizeof(struct esph_dev_s));
#else
  dev = kmm_zalloc(sizeof(struct esph_dev_s));
  if (dev == NULL)
    {
      return -ENOMEM;
    }
#endif

  dev->lower      = lower;
  dev->rpcrx.buf  = dev->rpcrxbuf;
  dev->rpcrx.size = sizeof(dev->rpcrxbuf);
  nxsem_init(&dev->boot_sem, 0, 0);
  esph_rpc_initialize(dev);

  *devp = dev;
  return OK;
}

/****************************************************************************
 * Name: esph_free
 *
 * Description:
 *   Release the driver state, if the transport did not start.
 *
 ****************************************************************************/

static void esph_free(FAR struct esph_dev_s *dev)
{
  esph_rpc_uninitialize(dev);
  nxsem_destroy(&dev->boot_sem);
#ifndef CONFIG_WL_ESP_HOSTED_SDIO
  kmm_free(dev);
#endif
}

/****************************************************************************
 * Name: esph_start
 *
 * Description:
 *   Start the co-processor and register its devices.
 *
 ****************************************************************************/

static int esph_start(FAR struct esph_dev_s *dev)
{
  int ret;

  ret = esph_core_restart(dev);
  if (ret < 0)
    {
      return ret;
    }

#ifndef CONFIG_WL_ESP_HOSTED_SPI
  /* The SPI transport gave it enough time during the reset */

  nxsched_usleep(ESPH_READY_DELAY_MS * 1000);
#endif

#ifdef CONFIG_WL_ESP_HOSTED_OTA
  /* Before the Wi-Fi: a firmware that cannot start it can be replaced */

  ret = esph_ota_register(dev);
  if (ret < 0)
    {
      wlerr("ERROR: failed to register the firmware update: %d\n", ret);
    }
#endif

  ret = esph_netdev_register(dev);

#ifdef CONFIG_WL_ESP_HOSTED_BT
  /* Not every co-processor has Bluetooth: do without it */

  if (ret >= 0 && esph_bt_register(dev) < 0)
    {
      wlwarn("WARNING: the co-processor has no Bluetooth\n");
    }
#endif

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_core_txpending
 *
 * Description:
 *   Tell if there is any frame to send.
 *
 ****************************************************************************/

bool esph_core_txpending(FAR struct esph_dev_s *dev)
{
#ifdef CONFIG_WL_ESP_HOSTED_BT
  if (esph_bt_txpending(dev))
    {
      return true;
    }
#endif

  return dev->rpctxlen > 0 || esph_netdev_txpending(dev);
}

/****************************************************************************
 * Name: esph_core_txnext
 *
 * Description:
 *   Build the next frame to send in dev->txbuf.
 *
 ****************************************************************************/

int esph_core_txnext(FAR struct esph_dev_s *dev)
{
  FAR uint8_t *payload = dev->txbuf + ESPH_HDR_SIZE;
  struct esph_hdr_s hdr;

  memset(&hdr, 0, sizeof(hdr));

  /* The commands go first, and Ethernet last: it may have a lot to send */

  nxmutex_lock(&dev->rpctx_lock);
  if (dev->rpctxlen > 0)
    {
      hdr.if_type = ESPH_IF_SERIAL;
      hdr.len     = dev->rpctxlen;
      memcpy(payload, dev->rpctx, hdr.len);
      dev->rpctxlen = 0;
    }

  nxmutex_unlock(&dev->rpctx_lock);

#ifdef CONFIG_WL_ESP_HOSTED_BT
  if (hdr.len == 0)
    {
      hdr.if_type = ESPH_IF_HCI;
      hdr.len     = esph_bt_txnext(dev, &hdr.pkt_type, payload);
    }
#endif

  if (hdr.len == 0)
    {
      hdr.if_type = ESPH_IF_STA;
      hdr.len     = esph_netdev_txnext(dev, payload);
      if (hdr.len == 0)
        {
          return 0;
        }
    }

  hdr.seq = ++dev->seq;
  return esph_hdr_build(dev->txbuf, &hdr);
}

/****************************************************************************
 * Name: esph_core_rx
 *
 * Description:
 *   Dispatch a received frame.
 *
 ****************************************************************************/

void esph_core_rx(FAR struct esph_dev_s *dev,
                  FAR const struct esph_hdr_s *hdr,
                  FAR const uint8_t *payload)
{
  switch (hdr->if_type)
    {
      case ESPH_IF_SERIAL:
        esph_serial_rx(dev, payload, hdr->len,
                       (hdr->flags & ESPH_FLAG_MORE_FRAG) != 0);
        break;

      case ESPH_IF_STA:
        esph_netdev_rx(dev, payload, hdr->len);
        break;

#ifdef CONFIG_WL_ESP_HOSTED_BT
      case ESPH_IF_HCI:
        esph_bt_rx(dev, payload, hdr->len);
        break;
#endif

      case ESPH_IF_PRIV:
        if (hdr->pkt_type == ESPH_PKT_EVENT)
          {
            esph_boot_event(dev, payload, hdr->len);
            break;
          }

        /* Fall through */

      default:
        dev->stats.rxdrop++;
        break;
    }
}

/****************************************************************************
 * Name: esph_core_restart
 *
 * Description:
 *   Reset the co-processor and wait for its boot event.
 *
 ****************************************************************************/

int esph_core_restart(FAR struct esph_dev_s *dev)
{
  int ret;

  memset(&dev->boot, 0, sizeof(dev->boot));
  nxsem_reset(&dev->boot_sem, 0);
  esph_rpc_cancel(dev);

  ret = esph_transport_reset(dev);
  if (ret < 0)
    {
      return ret;
    }

  ret = nxsem_tickwait_uninterruptible(&dev->boot_sem,
                                       MSEC2TICK(ESPH_BOOT_TIMEOUT_MS));
  if (ret < 0)
    {
      wlerr("ERROR: no boot event from the co-processor: %d\n", ret);
      return -ENODEV;
    }

  wlinfo("co-processor firmware %u.%u.%u\n",
         (unsigned int)ESPH_VERSION_MAJOR(dev->boot.version),
         (unsigned int)ESPH_VERSION_MINOR(dev->boot.version),
         (unsigned int)ESPH_VERSION_PATCH(dev->boot.version));
  return OK;
}

#ifdef CONFIG_WL_ESP_HOSTED_SPI
/****************************************************************************
 * Name: esp_hosted_register
 *
 * Description:
 *   Register a Wi-Fi co-processor connected by SPI.
 *
 ****************************************************************************/

int esp_hosted_register(FAR struct spi_dev_s *spi,
                        FAR const struct esp_hosted_lower_s *lower)
{
  FAR struct esph_dev_s *dev;
  int ret;

  DEBUGASSERT(spi != NULL);

  ret = esph_alloc(lower, &dev);
  if (ret < 0)
    {
      return ret;
    }

  dev->spi = spi;

  ret = esph_transport_initialize(dev);
  if (ret < 0)
    {
      esph_free(dev);
      return ret;
    }

  /* From here on the transport thread and the interrupts use dev: it is not
   * released, not even if the co-processor does not answer.
   */

  g_esph_dev = dev;
  return esph_start(dev);
}

#elif defined(CONFIG_WL_ESP_HOSTED_UART)
/****************************************************************************
 * Name: esp_hosted_register_uart
 *
 * Description:
 *   Register a Wi-Fi co-processor connected by UART.
 *
 ****************************************************************************/

int esp_hosted_register_uart(FAR const char *path,
                             FAR const struct esp_hosted_lower_s *lower)
{
  FAR struct esph_dev_s *dev;
  int ret;

  ret = esph_alloc(lower, &dev);
  if (ret < 0)
    {
      return ret;
    }

  ret = file_open(&dev->uart, path, O_RDWR | O_CLOEXEC);
  if (ret < 0)
    {
      wlerr("ERROR: failed to open %s: %d\n", path, ret);
      esph_free(dev);
      return ret;
    }

  ret = esph_transport_initialize(dev);
  if (ret < 0)
    {
      file_close(&dev->uart);
      esph_free(dev);
      return ret;
    }

  /* From here on the transport threads use dev: it is not released, not even
   * if the co-processor does not answer.
   */

  g_esph_dev = dev;
  return esph_start(dev);
}

#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
/****************************************************************************
 * Name: esp_hosted_register_sdio
 *
 * Description:
 *   Register a Wi-Fi co-processor connected by SDIO.
 *
 ****************************************************************************/

int esp_hosted_register_sdio(FAR struct sdio_dev_s *sdio,
                             FAR const struct esp_hosted_lower_s *lower)
{
  FAR struct esph_dev_s *dev;
  int ret;

  DEBUGASSERT(sdio != NULL);

  ret = esph_alloc(lower, &dev);
  if (ret < 0)
    {
      return ret;
    }

  dev->sdio = sdio;

  ret = esph_transport_initialize(dev);
  if (ret < 0)
    {
      esph_free(dev);
      return ret;
    }

  /* From here on the transport thread and the interrupt use dev: it is not
   * released, not even if the co-processor does not answer.
   */

  g_esph_dev = dev;
  return esph_start(dev);
}
#endif
