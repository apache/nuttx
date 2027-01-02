/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_sdio.c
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

/* SDIO transport.  The co-processor is an SDIO card with one function, that
 * has some registers and a data window:
 *
 *   - it counts the bytes it has put in its send queue, and the buffers it
 *     has given to receive, modulo the size of each counter.  The host keeps
 *     its own count of both, the difference is what it can read and write;
 *   - the address of a transfer in the window tells its length: the window
 *     ends where the data does.  What goes beyond its end is discarded, so
 *     that every transfer can have whole blocks.
 *
 * What it sends in one go may have several frames.  Each one starts in a
 * multiple of four bytes, unless the boot event says otherwise.
 *
 * Only the thread uses the bus, also to reset the co-processor.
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
#include <sys/param.h>

#include <nuttx/clock.h>
#include <nuttx/kthread.h>
#include <nuttx/nuttx.h>
#include <nuttx/sdio.h>
#include <nuttx/signal.h>

#include "esp_hosted.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Registers of function 1.  The ones that are read are in one block of
 * ESPH_SDIO_NREGS bytes.
 */

#define REG_BASE               0x040
#define REG_TOKEN              0x044   /* Bits 16-27: receive buffers */
#define REG_INT_RAW            0x050
#define REG_PKT_LEN            0x060   /* Bits 0-19: bytes to read */
#define REG_TO_CP              0x08c   /* Interrupts to the co-processor */
#define REG_INT_CLR            0x0d4

#define TOKEN_SHIFT            16
#define TOKEN_MASK             0xfff
#define PKT_LEN_MASK           0xfffff

/* Interrupts: eight of general use, underflow, overflow and new packet */

#define INT_ALL                0x008300ff

/* REG_TO_CP: the host is ready.  The boot event comes after it. */

#define TO_CP_OPEN             (1 << 0)

/* Data window */

#define WINDOW_END             0x1f800
#define WINDOW_SIZE            0x1f000

/* Size of the receive buffers of the co-processor, at least */

#define CP_BUFFER_SIZE         1536

/* Longest sleep of the thread, in case an interrupt is lost */

#define POLL_MS                100

/* Card reset and abort, in SDIO_CCCR_IOABORT */

#define CMD52_IOABORT          ((UINT32_C(1) << 31) | \
                                (SDIO_CCCR_IOABORT << 9))
#define CCCR_RESET             (1 << 3)
#define CCCR_ABORT             1            /* Transfer of function 1 */

/* Argument and answer of CMD5 */

#define OCR_VOLTAGE            0x00300000   /* 3.2 to 3.4 V */
#define OCR_READY              0x80000000

/* Reset pulse, time for the firmware to start and to keep trying */

#define RESET_PULSE_MS         50
#define RESET_SETTLE_MS        300
#define IDENT_DELAY_MS         10
#define IDENT_RETRIES          20
#define PROBE_RETRY_MS         100
#define PROBE_TIMEOUT_MS       3000

/* Failed transfers in a row that mean that the co-processor is lost */

#define MAX_ERRORS             3

/* Times to look for credit before sleeping.  Each one takes some tens of
 * microseconds, and a tick may be as long as 10 ms.
 */

#define CREDIT_RETRIES         50

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_sdio_le32
 ****************************************************************************/

static uint32_t esph_sdio_le32(FAR const uint8_t *p)
{
  return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

/****************************************************************************
 * Name: esph_sdio_wake
 *
 * Description:
 *   Wake up the thread.  One pending post is enough, it looks at everything
 *   when it runs.
 *
 ****************************************************************************/

static void esph_sdio_wake(FAR struct esph_dev_s *dev)
{
  int count;

  if (nxsem_get_value(&dev->wake, &count) >= 0 && count < 1)
    {
      nxsem_post(&dev->wake);
    }
}

/****************************************************************************
 * Name: esph_sdio_isr
 *
 * Description:
 *   Interrupt of the card.  It is a level, that stays until the thread
 *   clears its cause: disable it meanwhile.
 *
 ****************************************************************************/

static int esph_sdio_isr(FAR void *arg)
{
  FAR struct esph_dev_s *dev = arg;

  dev->lower->interrupt(dev->lower, NULL, NULL);
  dev->stats.irqs++;
  esph_sdio_wake(dev);
  return OK;
}

/****************************************************************************
 * Name: esph_sdio_xfer
 *
 * Description:
 *   Transfer whole blocks between a buffer and the end of the data window.
 *
 * Input Parameters:
 *   left - Bytes up to the end of the data
 *   len  - Bytes to transfer
 *
 ****************************************************************************/

static int esph_sdio_xfer(FAR struct esph_dev_s *dev, bool write,
                          FAR uint8_t *buf, size_t left, size_t len)
{
  int ret;

  dev->stats.xfers++;
  ret = sdio_io_rw_extended(dev->sdio, write, 1, WINDOW_END - left, true,
                            buf, ESPH_SDIO_BLOCK,
                            howmany(len, ESPH_SDIO_BLOCK));
  if (ret == OK)
    {
      dev->errors = 0;
    }

  return ret;
}

/****************************************************************************
 * Name: esph_sdio_parse
 *
 * Description:
 *   Dispatch the frames of a buffer.
 *
 * Returned Value:
 *   Bytes of the incomplete frame at the end of the buffer.  Zero if there
 *   is none, and also if the rest of the data has to be skipped: then *skip
 *   is true.
 *
 ****************************************************************************/

static size_t esph_sdio_parse(FAR struct esph_dev_s *dev,
                              FAR const uint8_t *p, size_t len,
                              FAR bool *skip)
{
  struct esph_hdr_s hdr;
  size_t size;
  int ret;

  while (len >= ESPH_HDR_SIZE)
    {
      ret = esph_hdr_parse(p, ESPH_FRAME_SIZE, &hdr);
      if (ret < 0 || hdr.len == 0)
        {
          /* Zeros are the filling after the last frame.  With anything else
           * there is no way to find the next one.
           */

          if (ret != -ENODATA && ret < 0)
            {
              dev->stats.rxbad++;
            }

          *skip = true;
          return 0;
        }

      size = ESPH_HDR_SIZE + hdr.len;
      if (size > len)
        {
          break;
        }

      dev->stats.rxframes++;
      esph_core_rx(dev, &hdr, p + ESPH_HDR_SIZE);

      /* The last one may come without its filling */

      if (!dev->boot.sdio_stream)
        {
          size = MIN(ALIGN_UP(size, 4), len);
        }

      p   += size;
      len -= size;
    }

  return len;
}

/****************************************************************************
 * Name: esph_sdio_receive
 *
 * Description:
 *   Read what the co-processor has to send, and dispatch the frames.
 *
 ****************************************************************************/

static int esph_sdio_receive(FAR struct esph_dev_s *dev, size_t left)
{
  FAR uint8_t *chunk = dev->rxbuf + ESPH_FRAME_SIZE;
  size_t partial = 0;
  bool skip = false;
  size_t len;
  int ret;

  /* Whatever happens it will not be read again */

  dev->rxbytes += left;

  while (left > 0)
    {
      len = MIN(left, ESPH_SDIO_CHUNK);
      ret = esph_sdio_xfer(dev, false, chunk, left, len);
      if (ret < 0)
        {
          return ret;
        }

      left -= len;
      if (!skip)
        {
          /* The start of an incomplete frame was left right before */

          FAR uint8_t *p = chunk - partial;

          len    += partial;
          partial = esph_sdio_parse(dev, p, len, &skip);
          memmove(chunk - partial, p + len - partial, partial);
        }
    }

  if (partial > 0)
    {
      dev->stats.rxbad++;
    }

  return OK;
}

/****************************************************************************
 * Name: esph_sdio_status
 *
 * Description:
 *   Read the registers, clear the interrupts and tell what there is to do.
 *
 * Output Parameters:
 *   rxlen  - Bytes to read
 *   credit - Frames that can be sent
 *
 * Returned Value:
 *   Positive if there was any interrupt, zero if not; a negated errno value
 *   on failure.
 *
 ****************************************************************************/

static int esph_sdio_status(FAR struct esph_dev_s *dev, FAR size_t *rxlen,
                            FAR uint32_t *credit)
{
  uint32_t pending;
  int ret;
  int i;

  ret = sdio_io_rw_extended(dev->sdio, false, 1, REG_BASE, true, dev->regs,
                            ESPH_SDIO_NREGS, 0);
  if (ret < 0)
    {
      return ret;
    }

  *rxlen  = (esph_sdio_le32(&dev->regs[REG_PKT_LEN - REG_BASE]) -
             dev->rxbytes) & PKT_LEN_MASK;
  *credit = ((esph_sdio_le32(&dev->regs[REG_TOKEN - REG_BASE]) >>
              TOKEN_SHIFT) - dev->txbufs) & TOKEN_MASK;
  pending = esph_sdio_le32(&dev->regs[REG_INT_RAW - REG_BASE]) & INT_ALL;

  for (i = 0; i < 4; i++)
    {
      uint8_t bits = pending >> (8 * i);

      if (bits != 0)
        {
          ret = sdio_io_rw_direct(dev->sdio, true, 1, REG_INT_CLR + i, bits,
                                  NULL);
          if (ret < 0)
            {
              return ret;
            }
        }
    }

  return pending != 0;
}

/****************************************************************************
 * Name: esph_sdio_service
 *
 * Description:
 *   Transfer while there is something to move.
 *
 ****************************************************************************/

static int esph_sdio_service(FAR struct esph_dev_s *dev)
{
  uint32_t credit;
  size_t rxlen;
  int retries = 0;
  bool busy;
  int len;
  int ret;

  while (!dev->restart)
    {
      /* A frame may come between the read of the length and the clear of the
       * interrupt: if there was any, look again before leaving.
       */

      ret = esph_sdio_status(dev, &rxlen, &credit);
      if (ret < 0)
        {
          return ret;
        }

      busy = ret > 0;

      if (rxlen > WINDOW_SIZE)
        {
          return -EPROTO;
        }
      else if (rxlen > 0)
        {
          busy = true;
          ret  = esph_sdio_receive(dev, rxlen);
          if (ret < 0)
            {
              return ret;
            }
        }

      while (credit > 0 && (len = esph_core_txnext(dev)) > 0)
        {
          uint32_t needed = howmany(len, CP_BUFFER_SIZE);

          busy = true;
          ret  = esph_sdio_xfer(dev, true, dev->txbuf, len, len);
          if (ret < 0)
            {
              return ret;
            }

          dev->txbufs += needed;
          credit      -= MIN(credit, needed);
          dev->stats.txframes++;
        }

      if (busy)
        {
          retries = 0;
        }
      else if (!esph_core_txpending(dev))
        {
          break;
        }
      else if (++retries >= CREDIT_RETRIES)
        {
          /* There is no interrupt for new credit */

          dev->stats.credit_waits++;
          nxsched_usleep(1000);
          retries = 0;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: esph_sdio_command
 *
 * Description:
 *   Send a command without data.  It returns the answer, which may be an
 *   old one if the card did not answer.
 *
 ****************************************************************************/

static uint32_t esph_sdio_command(FAR struct sdio_dev_s *sdio,
                                  uint32_t cmd, uint32_t arg)
{
  uint32_t resp = 0;

  SDIO_SENDCMD(sdio, cmd, arg);
  SDIO_WAITRESPONSE(sdio, cmd);

  if (cmd == SDIO_CMD5)
    {
      SDIO_RECVR4(sdio, cmd, &resp);
    }
  else if (cmd == SDIO_CMD52)
    {
      SDIO_RECVR5(sdio, cmd, &resp);
    }

  return resp;
}

/****************************************************************************
 * Name: esph_sdio_reset
 *
 * Description:
 *   Reset the card interface of the co-processor and wait until it is ready:
 *   sdio_probe() does neither, and the card does not answer to CMD3 while it
 *   is busy.  The reset makes a new identification possible also when the
 *   RESET line is not wired.
 *
 ****************************************************************************/

static int esph_sdio_reset(FAR struct sdio_dev_s *sdio)
{
  int retries;

  esph_sdio_command(sdio, SDIO_CMD52, CMD52_IOABORT | CCCR_RESET);
  esph_sdio_command(sdio, MMCSD_CMD0, 0);
  nxsched_usleep(IDENT_DELAY_MS * 1000);

  for (retries = IDENT_RETRIES; retries > 0; retries--)
    {
      if ((esph_sdio_command(sdio, SDIO_CMD5, OCR_VOLTAGE) & OCR_READY) != 0)
        {
          return OK;
        }

      nxsched_usleep(IDENT_DELAY_MS * 1000);
    }

  return -ENODEV;
}

/****************************************************************************
 * Name: esph_sdio_probe
 *
 * Description:
 *   Initialize the card.
 *
 ****************************************************************************/

static int esph_sdio_probe(FAR struct esph_dev_s *dev, bool cold)
{
  FAR struct sdio_dev_s *sdio = dev->sdio;
  int ret;

  if (!cold)
    {
      SDIO_WIDEBUS(sdio, false);
      SDIO_CLOCK(sdio, CLOCK_IDMODE);

      ret = esph_sdio_reset(sdio);
      if (ret < 0)
        {
          return ret;
        }
    }

  ret = sdio_probe(sdio);
  if (ret < 0)
    {
      return ret;
    }

  /* sdio_probe() always selects four data lines */

  if ((SDIO_CAPABILITIES(sdio) & SDIO_CAPS_1BIT_ONLY) != 0)
    {
      ret = sdio_io_rw_direct(sdio, true, 0, SDIO_CCCR_BUS_IF, 0, NULL);
      if (ret < 0)
        {
          return ret;
        }

      SDIO_WIDEBUS(sdio, false);
      SDIO_CLOCK(sdio, CLOCK_SD_TRANSFER_1BIT);
    }
  else
    {
      SDIO_CLOCK(sdio, CLOCK_SD_TRANSFER_4BIT);
    }

  ret = sdio_enable_function(sdio, 1);
  if (ret < 0)
    {
      return ret;
    }

  ret = sdio_set_blocksize(sdio, 0, ESPH_SDIO_BLOCK);
  if (ret < 0)
    {
      return ret;
    }

  ret = sdio_set_blocksize(sdio, 1, ESPH_SDIO_BLOCK);
  if (ret < 0)
    {
      return ret;
    }

  /* The bit 0 enables all the others */

  ret = sdio_enable_interrupt(sdio, 0);
  if (ret < 0)
    {
      return ret;
    }

  return sdio_enable_interrupt(sdio, 1);
}

/****************************************************************************
 * Name: esph_sdio_open
 *
 * Description:
 *   Reset the co-processor, wait for its firmware and tell it to start.
 *
 ****************************************************************************/

static int esph_sdio_open(FAR struct esph_dev_s *dev, bool cold)
{
  FAR const struct esp_hosted_lower_s *lower = dev->lower;
  clock_t start;
  int ret;

  lower->interrupt(lower, NULL, NULL);
  if (!cold)
    {
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
      esph_c6_reset(dev);
#endif
      lower->reset(lower, true);
      nxsched_usleep(RESET_PULSE_MS * 1000);
      lower->reset(lower, false);
      nxsched_usleep(RESET_SETTLE_MS * 1000);
#ifdef CONFIG_WL_ESP_HOSTED_SDIO_PRESTARTED
      /* The board reset restored the initial bus state. Let sdio_probe()
       * query the OCR first, as it does at power-up. Keep the normal
       * reset sequence for a retry after a partial probe.
       */

      cold = true;
#endif
    }

  start = clock_systime_ticks();
  while ((ret = esph_sdio_probe(dev, cold)) < 0)
    {
      /* A partial probe may have selected the card. Use normal recovery
       * on retry, even when the first probe followed a hardware reset.
       */

      cold = false;
      if (clock_systime_ticks() - start > MSEC2TICK(PROBE_TIMEOUT_MS))
        {
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
          if (dev->netdev != NULL && dev->profile == ESPH_UNSET)
            {
              return ret;
            }
#endif

          wlerr("ERROR: no SDIO card: %d\n", ret);
          return ret;
        }

      nxsched_usleep(PROBE_RETRY_MS * 1000);
    }

  dev->rxbytes = 0;
  dev->txbufs  = 0;
  dev->errors  = 0;

  return sdio_io_rw_direct(dev->sdio, true, 1, REG_TO_CP, TO_CP_OPEN, NULL);
}

/****************************************************************************
 * Name: esph_sdio_thread
 *
 * Description:
 *   Transport thread.
 *
 ****************************************************************************/

static int esph_sdio_thread(int argc, FAR char *argv[])
{
  FAR struct esph_dev_s *dev =
    (FAR struct esph_dev_s *)((uintptr_t)strtoul(argv[1], NULL, 16));
#ifdef CONFIG_WL_ESP_HOSTED_SDIO_PRESTARTED
  bool cold = true;
#else
  bool cold = false;
#endif
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  clock_t opened = 0;
  bool reported = false;
#endif

  for (; ; )
    {
      nxsem_tickwait_uninterruptible(&dev->wake, MSEC2TICK(POLL_MS));

      if (dev->restart)
        {
          dev->restart = false;
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
          if (dev->profile == ESPH_REJECTED)
            {
              dev->running = false;
              continue;
            }

          if (dev->netdev != NULL && !reported)
            {
              wlerr("ERROR: restarting companion, retrying until ready\n");
              reported = true;
            }
#endif

          dev->running = esph_sdio_open(dev, cold) >= 0;
          cold = false;
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
          opened = clock_systime_ticks();
#endif

          /* The interface stays without link until it comes back */

          if (!dev->running && dev->netdev != NULL)
            {
              dev->restart = true;
            }
        }

      if (!dev->running)
        {
          continue;
        }

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
      if (dev->profile == ESPH_LEGACY || dev->profile == ESPH_NATIVE)
        {
          reported = false;
        }

      /* SDIO may respond even when the legacy boot event is lost. */

      if (dev->netdev != NULL && dev->profile == ESPH_UNSET &&
          clock_systime_ticks() - opened > MSEC2TICK(PROBE_TIMEOUT_MS))
        {
          dev->running = false;
          dev->restart = true;
          continue;
        }
#endif

      if (esph_sdio_service(dev) < 0)
        {
          /* A lost frame is a matter of the upper layers.  But if nothing
           * works the co-processor restarted by itself, or hangs.
           */

          dev->stats.buserr++;
          esph_sdio_command(dev->sdio, SDIO_CMD52,
                            CMD52_IOABORT | CCCR_ABORT);
          if (++dev->errors >= MAX_ERRORS)
            {
#ifndef CONFIG_WL_ESP_HOSTED_C6_AUTO
              wlerr("ERROR: the co-processor does not answer\n");
#endif
              dev->stats.reopens++;
              dev->running = false;
              dev->restart = true;
              esph_rpc_cancel(dev);
              esph_netdev_stop(dev);
            }

          esph_sdio_wake(dev);
          continue;
        }

      dev->lower->interrupt(dev->lower, esph_sdio_isr, dev);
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
  esph_sdio_wake(dev);
}

/****************************************************************************
 * Name: esph_transport_reset
 *
 * Description:
 *   Tell the thread to reset the co-processor and start again.
 *
 ****************************************************************************/

int esph_transport_reset(FAR struct esph_dev_s *dev)
{
  dev->restart = true;
  esph_sdio_wake(dev);
  return OK;
}

/****************************************************************************
 * Name: esph_transport_initialize
 *
 * Description:
 *   Start the SDIO transport.
 *
 ****************************************************************************/

int esph_transport_initialize(FAR struct esph_dev_s *dev)
{
  FAR char *argv[2];
  char arg[20];
  int ret;

#ifdef CONFIG_ARCH_HAVE_SDIO_PREFLIGHT
  /* sdio_io_rw_extended() would only time out */

  ret = SDIO_DMAPREFLIGHT(dev->sdio, dev->rxbuf + ESPH_FRAME_SIZE,
                          ESPH_SDIO_CHUNK);
  if (ret < 0)
    {
      wlerr("ERROR: the SDIO DMA cannot use the buffers: %d\n", ret);
      return ret;
    }
#endif

  ret = SDIO_ATTACH(dev->sdio);
  if (ret < 0)
    {
      wlerr("ERROR: failed to attach the SDIO interrupt: %d\n", ret);
      return ret;
    }

  nxsem_init(&dev->wake, 0, 0);

  snprintf(arg, sizeof(arg), "%" PRIxPTR, (uintptr_t)dev);
  argv[0] = arg;
  argv[1] = NULL;

  ret = kthread_create("esp_hosted", CONFIG_WL_ESP_HOSTED_PRIORITY,
                       CONFIG_WL_ESP_HOSTED_STACKSIZE, esph_sdio_thread,
                       argv);
  if (ret < 0)
    {
      wlerr("ERROR: failed to start the transport: %d\n", ret);
      nxsem_destroy(&dev->wake);
      return ret;
    }

  return OK;
}
