/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_spi.c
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

/* SPI transport.  Every transaction moves one full frame in each direction,
 * with the chip select low, and the co-processor decides when:
 *
 *   - it raises HANDSHAKE once it has armed its DMA, and lowers it when the
 *     chip select falls;
 *   - it keeps DATA READY high while it has a frame queued.
 *
 * The host may start a transaction only once per rising edge of HANDSHAKE.
 * Looking at the level is not enough: right after a frame it may still be
 * high, because the co-processor lowers it in an interrupt, and a
 * transaction started there is lost on both sides.  So the interrupt
 * records the edge, and the level alone is only trusted if no edge came for
 * a long time, in case one was lost.
 *
 * A host that has nothing to send clocks out a frame with an all zero
 * header, and one that has nothing to receive gets such a frame.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <debug.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/clock.h>
#include <nuttx/kthread.h>
#include <nuttx/signal.h>

#include "esp_hosted.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Longest sleep of the thread, and age of the last transaction from which
 * the handshake level alone is trusted.
 */

#define POLL_MS                20

/* Reset pulse, and time for the co-processor firmware to start */

#define RESET_PULSE_MS         50
#define RESET_SETTLE_MS        1500

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_spi_wake
 *
 * Description:
 *   Wake up the thread.  One pending post is enough, it looks at everything
 *   when it runs.
 *
 ****************************************************************************/

static void esph_spi_wake(FAR struct esph_dev_s *dev)
{
  int count;

  if (nxsem_get_value(&dev->wake, &count) >= 0 && count < 1)
    {
      nxsem_post(&dev->wake);
    }
}

/****************************************************************************
 * Name: esph_handshake_isr
 *
 * Description:
 *   Rising edge of HANDSHAKE.
 *
 ****************************************************************************/

static int esph_handshake_isr(int irq, FAR void *context, FAR void *arg)
{
  FAR struct esph_dev_s *dev = arg;

  /* The line runs next to the SPI clock: an edge without the level is only
   * noise.
   */

  if (!dev->lower->handshake(dev->lower))
    {
      dev->stats.hs_glitches++;
      return OK;
    }

  dev->stats.hs_edges++;
  dev->armed = true;
  esph_spi_wake(dev);
  return OK;
}

/****************************************************************************
 * Name: esph_dataready_isr
 *
 * Description:
 *   Rising edge of DATA READY.
 *
 ****************************************************************************/

static int esph_dataready_isr(int irq, FAR void *context, FAR void *arg)
{
  esph_spi_wake(arg);
  return OK;
}

/****************************************************************************
 * Name: esph_spi_ready
 *
 * Description:
 *   Tell if the co-processor expects a transaction.
 *
 ****************************************************************************/

static bool esph_spi_ready(FAR struct esph_dev_s *dev)
{
  if (!dev->lower->handshake(dev->lower))
    {
      return false;
    }

  if (!dev->armed)
    {
      if (clock_systime_ticks() - dev->last < MSEC2TICK(POLL_MS))
        {
          return false;
        }

      dev->stats.hs_fallback++;
    }

  return true;
}

/****************************************************************************
 * Name: esph_spi_exchange
 *
 * Description:
 *   Clock one frame in each direction: dev->txbuf and dev->rxbuf.
 *
 ****************************************************************************/

static void esph_spi_exchange(FAR struct esph_dev_s *dev)
{
  FAR struct spi_dev_s *spi = dev->spi;
  uint32_t devid = dev->lower->devid;

  SPI_LOCK(spi, true);
  SPI_SETFREQUENCY(spi, dev->lower->frequency);
  SPI_SETMODE(spi, SPIDEV_MODE3);
  SPI_SETBITS(spi, 8);
  SPI_HWFEATURES(spi, 0);

  /* The next edge can only come after the chip select falls */

  dev->armed = false;
  SPI_SELECT(spi, devid, true);
  SPI_EXCHANGE(spi, dev->txbuf, dev->rxbuf, ESPH_FRAME_SIZE);
  SPI_SELECT(spi, devid, false);
  SPI_LOCK(spi, false);

  dev->last = clock_systime_ticks();
  dev->stats.xfers++;
}

/****************************************************************************
 * Name: esph_spi_service
 *
 * Description:
 *   Run transactions while there is something to move and the co-processor
 *   is ready.
 *
 ****************************************************************************/

static void esph_spi_service(FAR struct esph_dev_s *dev)
{
  struct esph_hdr_s hdr;
  int ret;

  while ((dev->lower->dataready(dev->lower) || esph_core_txpending(dev)) &&
         esph_spi_ready(dev))
    {
      if (esph_core_txnext(dev) > 0)
        {
          dev->stats.txframes++;
        }
      else
        {
          memset(dev->txbuf, 0, ESPH_HDR_SIZE);
        }

      esph_spi_exchange(dev);

      ret = esph_hdr_parse(dev->rxbuf, ESPH_FRAME_SIZE, &hdr);
      if (ret == -ENODATA || (ret == OK && hdr.len == 0))
        {
          dev->stats.rxidle++;
        }
      else if (ret < 0)
        {
          dev->stats.rxbad++;
        }
      else
        {
          dev->stats.rxframes++;
          esph_core_rx(dev, &hdr, dev->rxbuf + ESPH_HDR_SIZE);
        }
    }
}

/****************************************************************************
 * Name: esph_spi_thread
 *
 * Description:
 *   Transport thread.
 *
 ****************************************************************************/

static int esph_spi_thread(int argc, FAR char *argv[])
{
  FAR struct esph_dev_s *dev =
    (FAR struct esph_dev_s *)((uintptr_t)strtoul(argv[1], NULL, 16));

  for (; ; )
    {
      /* The timeout covers a lost edge */

      nxsem_tickwait_uninterruptible(&dev->wake, MSEC2TICK(POLL_MS));

      nxmutex_lock(&dev->xfer_lock);
      if (dev->running)
        {
          esph_spi_service(dev);
        }

      nxmutex_unlock(&dev->xfer_lock);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_transport_kick
 *
 * Description:
 *   Wake up the transport thread: there is a frame to send.
 *
 ****************************************************************************/

void esph_transport_kick(FAR struct esph_dev_s *dev)
{
  esph_spi_wake(dev);
}

/****************************************************************************
 * Name: esph_transport_reset
 *
 * Description:
 *   Stop the transport, reset the co-processor and start again.
 *
 ****************************************************************************/

int esph_transport_reset(FAR struct esph_dev_s *dev)
{
  FAR const struct esp_hosted_lower_s *lower = dev->lower;

  nxmutex_lock(&dev->xfer_lock);
  dev->running = false;
  nxmutex_unlock(&dev->xfer_lock);

  lower->reset(lower, true);
  nxsched_usleep(RESET_PULSE_MS * 1000);
  dev->armed = false;
  lower->reset(lower, false);

  /* The lines may move while the co-processor boots: ignore them until its
   * firmware is running.
   */

  nxsched_usleep(RESET_SETTLE_MS * 1000);

  nxmutex_lock(&dev->xfer_lock);
  dev->running = true;
  nxmutex_unlock(&dev->xfer_lock);
  esph_spi_wake(dev);
  return OK;
}

/****************************************************************************
 * Name: esph_transport_initialize
 *
 * Description:
 *   Start the SPI transport.
 *
 ****************************************************************************/

int esph_transport_initialize(FAR struct esph_dev_s *dev)
{
  FAR char *argv[2];
  char arg[20];
  int pid;
  int ret;

  nxmutex_init(&dev->xfer_lock);
  nxsem_init(&dev->wake, 0, 0);

  snprintf(arg, sizeof(arg), "%" PRIxPTR, (uintptr_t)dev);
  argv[0] = arg;
  argv[1] = NULL;

  pid = kthread_create("esp_hosted", CONFIG_WL_ESP_HOSTED_PRIORITY,
                       CONFIG_WL_ESP_HOSTED_STACKSIZE, esph_spi_thread,
                       argv);
  if (pid < 0)
    {
      ret = pid;
      goto errout;
    }

  ret = dev->lower->attach(dev->lower, esph_handshake_isr,
                           esph_dataready_isr, dev);
  if (ret < 0)
    {
      kthread_delete(pid);
      goto errout;
    }

  return OK;

errout:
  wlerr("ERROR: failed to start the transport: %d\n", ret);
  nxsem_destroy(&dev->wake);
  nxmutex_destroy(&dev->xfer_lock);
  return ret;
}
