/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_uart.c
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

/* UART transport.  The frames follow each other with no padding and no
 * control lines: header, payload, header...  The directions are independent,
 * one thread serves each.
 *
 * A position of the stream that does not hold a frame is skipped byte by
 * byte until one is found.  A false header may ask for more bytes than the
 * co-processor is going to send, so an incomplete frame is given up when the
 * line stays quiet.
 *
 * Without flow control by hardware, the co-processor may announce a receive
 * credit in its boot event.  See struct esph_credit_s.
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
#include <termios.h>

#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/kthread.h>
#include <nuttx/signal.h>

#include "esp_hosted.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Reset pulse, and time for the co-processor to go down after it: until
 * then it may still send frames of the previous session.
 */

#define RESET_PULSE_MS         50
#define RESET_QUIET_MS         100

/* A read ends after this time without bytes, in tenths of a second */

#define READ_TIMEOUT_DS        1

/* No credit at all for this long with the window full: bytes were lost */

#define CREDIT_LOST_MS         200

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_uart_setup
 *
 * Description:
 *   Raw mode at the baud rate of the board.
 *
 ****************************************************************************/

static int esph_uart_setup(FAR struct esph_dev_s *dev)
{
  struct termios tio;
  int ret;

  ret = file_ioctl(&dev->uart, TCGETS, (unsigned long)(uintptr_t)&tio);
  if (ret < 0)
    {
      return ret;
    }

  cfmakeraw(&tio);
  cfsetspeed(&tio, dev->lower->baud);
  tio.c_cflag     &= ~(CRTSCTS | CSTOPB);
  tio.c_cflag     |= CLOCAL | CREAD;
  tio.c_cc[VMIN]   = 1;
  tio.c_cc[VTIME]  = READ_TIMEOUT_DS;

  return file_ioctl(&dev->uart, TCSETS, (unsigned long)(uintptr_t)&tio);
}

/****************************************************************************
 * Name: esph_uart_post
 *
 * Description:
 *   Post a semaphore that only tells that something changed.
 *
 ****************************************************************************/

static void esph_uart_post(FAR sem_t *sem)
{
  int count;

  if (nxsem_get_value(sem, &count) >= 0 && count < 1)
    {
      nxsem_post(sem);
    }
}

/****************************************************************************
 * Name: esph_uart_dispatch
 *
 * Description:
 *   Handle a valid frame.
 *
 ****************************************************************************/

static void esph_uart_dispatch(FAR struct esph_dev_s *dev,
                               FAR const struct esph_hdr_s *hdr,
                               FAR const uint8_t *payload)
{
  struct esph_boot_s boot;
  bool valid;

  nxmutex_lock(&dev->credit_lock);

  if (hdr->if_type == ESPH_IF_PRIV && hdr->pkt_type == ESPH_PKT_EVENT &&
      esph_boot_parse(payload, hdr->len, &boot) == OK)
    {
      /* The co-processor has just started to count */

      esph_credit_start(&dev->credit, boot.credit_unit, boot.credit_window,
                        hdr->credit);
      valid = true;
    }
  else
    {
      valid = esph_credit_update(&dev->credit, hdr->credit);
    }

  nxmutex_unlock(&dev->credit_lock);

  if (valid)
    {
      esph_uart_post(&dev->credit_sem);
    }
  else
    {
      dev->stats.credit_bad++;
    }

  /* A frame without payload only carries the credit */

  if (hdr->len == 0)
    {
      dev->stats.rxidle++;
      return;
    }

  dev->stats.rxframes++;
  esph_core_rx(dev, hdr, payload);
}

/****************************************************************************
 * Name: esph_uart_rxthread
 *
 * Description:
 *   Receive thread.
 *
 ****************************************************************************/

static int esph_uart_rxthread(int argc, FAR char *argv[])
{
  FAR struct esph_dev_s *dev =
    (FAR struct esph_dev_s *)((uintptr_t)strtoul(argv[1], NULL, 16));
  struct esph_hdr_s hdr;
  size_t used = 0;
  size_t pos;
  ssize_t nread;
  int ret;

  for (; ; )
    {
      nread = file_read(&dev->uart, dev->rxbuf + used,
                        sizeof(dev->rxbuf) - used);

      if (!dev->running)
        {
          /* Bytes of the previous session */

          used = 0;
          if (nread < 0 && nread != -ETIMEDOUT)
            {
              nxsched_usleep(10000);
            }

          continue;
        }

      if (nread > 0)
        {
          used += nread;
        }
      else if (nread < 0 && nread != -ETIMEDOUT)
        {
          dev->stats.rxerr++;
          nxsched_usleep(10000);
          continue;
        }

      pos = 0;
      if (nread <= 0 && used > 0)
        {
          /* The rest of this frame should have come long ago */

          dev->stats.stale++;
          dev->stats.skipped++;
          pos = 1;
        }

      while (pos < used)
        {
          ret = esph_stream_parse(dev->rxbuf + pos, used - pos, &hdr);
          if (ret == 0)
            {
              break;
            }
          else if (ret < 0)
            {
              dev->stats.skipped++;
              pos++;
            }
          else
            {
              esph_uart_dispatch(dev, &hdr,
                                 dev->rxbuf + pos + ESPH_HDR_SIZE);
              pos += ret;
            }
        }

      used -= pos;
      if (pos > 0 && used > 0)
        {
          memmove(dev->rxbuf, dev->rxbuf + pos, used);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: esph_uart_waitcredit
 *
 * Description:
 *   Wait until the co-processor has room for len bytes.
 *
 ****************************************************************************/

static void esph_uart_waitcredit(FAR struct esph_dev_s *dev, size_t len)
{
  bool waited = false;
  bool fits;

  for (; ; )
    {
      nxmutex_lock(&dev->credit_lock);
      fits = esph_credit_take(&dev->credit, len);
      nxmutex_unlock(&dev->credit_lock);

      if (fits || !dev->running)
        {
          return;
        }

      if (!waited)
        {
          dev->stats.credit_waits++;
          waited = true;
        }

      if (nxsem_tickwait_uninterruptible(&dev->credit_sem,
                                         MSEC2TICK(CREDIT_LOST_MS)) < 0)
        {
          dev->stats.credit_lost++;
          nxmutex_lock(&dev->credit_lock);
          esph_credit_resync(&dev->credit);
          nxmutex_unlock(&dev->credit_lock);
        }
    }
}

/****************************************************************************
 * Name: esph_uart_write
 *
 * Description:
 *   Send the frame in dev->txbuf.
 *
 ****************************************************************************/

static void esph_uart_write(FAR struct esph_dev_s *dev, size_t len)
{
  size_t done = 0;
  ssize_t ret;

  esph_uart_waitcredit(dev, len);

  while (done < len)
    {
      ret = file_write(&dev->uart, dev->txbuf + done, len - done);
      if (ret == -EINTR)
        {
          continue;
        }
      else if (ret <= 0)
        {
          dev->stats.txerr++;
          return;
        }

      done += ret;
    }

  dev->stats.xfers++;
  dev->stats.txframes++;
}

/****************************************************************************
 * Name: esph_uart_txthread
 *
 * Description:
 *   Transmit thread.
 *
 ****************************************************************************/

static int esph_uart_txthread(int argc, FAR char *argv[])
{
  FAR struct esph_dev_s *dev =
    (FAR struct esph_dev_s *)((uintptr_t)strtoul(argv[1], NULL, 16));
  int ret;

  for (; ; )
    {
      nxsem_wait_uninterruptible(&dev->wake);

      nxmutex_lock(&dev->xfer_lock);
      while (dev->running && (ret = esph_core_txnext(dev)) > 0)
        {
          esph_uart_write(dev, ret);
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
 *   Tell the transport that there is a frame to send.
 *
 ****************************************************************************/

void esph_transport_kick(FAR struct esph_dev_s *dev)
{
  esph_uart_post(&dev->wake);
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

  /* Let a frame being sent finish */

  dev->running = false;
  esph_uart_post(&dev->credit_sem);
  nxmutex_lock(&dev->xfer_lock);

  nxmutex_lock(&dev->credit_lock);
  memset(&dev->credit, 0, sizeof(dev->credit));
  nxmutex_unlock(&dev->credit_lock);

  lower->reset(lower, true);
  nxsched_usleep(RESET_PULSE_MS * 1000);
  lower->reset(lower, false);

  /* The receive thread keeps reading all the time, not to miss the boot
   * event, and drops what comes before this point.
   */

  nxsched_usleep(RESET_QUIET_MS * 1000);
  dev->running = true;
  nxmutex_unlock(&dev->xfer_lock);

  esph_transport_kick(dev);
  return OK;
}

/****************************************************************************
 * Name: esph_transport_initialize
 *
 * Description:
 *   Start the transport.
 *
 ****************************************************************************/

int esph_transport_initialize(FAR struct esph_dev_s *dev)
{
  FAR char *argv[2];
  char arg[20];
  int rxpid;
  int ret;

  ret = esph_uart_setup(dev);
  if (ret < 0)
    {
      wlerr("ERROR: failed to set up the UART: %d\n", ret);
      return ret;
    }

  nxmutex_init(&dev->xfer_lock);
  nxmutex_init(&dev->credit_lock);
  nxsem_init(&dev->wake, 0, 0);
  nxsem_init(&dev->credit_sem, 0, 0);

  snprintf(arg, sizeof(arg), "%" PRIxPTR, (uintptr_t)dev);
  argv[0] = arg;
  argv[1] = NULL;

  rxpid = kthread_create("esp_hosted_rx", CONFIG_WL_ESP_HOSTED_PRIORITY,
                         CONFIG_WL_ESP_HOSTED_STACKSIZE, esph_uart_rxthread,
                         argv);
  if (rxpid < 0)
    {
      ret = rxpid;
      goto errout;
    }

  ret = kthread_create("esp_hosted_tx", CONFIG_WL_ESP_HOSTED_PRIORITY,
                       CONFIG_WL_ESP_HOSTED_STACKSIZE, esph_uart_txthread,
                       argv);
  if (ret < 0)
    {
      kthread_delete(rxpid);
      goto errout;
    }

  return OK;

errout:
  wlerr("ERROR: failed to start the transport: %d\n", ret);
  nxsem_destroy(&dev->credit_sem);
  nxsem_destroy(&dev->wake);
  nxmutex_destroy(&dev->credit_lock);
  nxmutex_destroy(&dev->xfer_lock);
  return ret;
}
