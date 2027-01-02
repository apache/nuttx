/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/tab5_sdio.c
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
#include <string.h>
#include "pxsd_p4_host.h"
#include "tab5_native_sd.h"
#include <nuttx/sdio.h>
#include <nuttx/mmcsd.h>

#define B(n) (UINT32_C(1) << (n))

#if defined(CONFIG_PXSD_P4_WRITE) && \
    (defined(CONFIG_MMCSD_READONLY) || defined(CONFIG_FS_FAT_READONLY))
#  error Inconsistent native SD write configuration
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Boot-only, serialized during registration. CPU copies only:
 * no DMA descriptor ever points at these verification buffers. Separate
 * from the 8384-byte DMA pool; force internal SRAM Low, verified at link.
 */

static uint8_t s_verify_before[512]
    __attribute__((section(".dram0.data"), aligned(64))) =
    {
      1
    };

static uint8_t s_verify_after[512]
    __attribute__((section(".dram0.data"), aligned(64))) =
    {
      1
    };

static uint8_t s_verify_scr[8]
    __attribute__((section(".dram0.data"), aligned(64))) =
    {
      1
    };

static struct pxsd_p4_host_s *g_host;
static struct pxsd_transport_s *g_bus;
static uint32_t g_words[4];
static uint32_t g_command;
static uint8_t *g_rx;
static size_t g_size;
static int g_result;
static int g_error;
static bool g_transfer;
static bool g_selected;
static bool g_pending_app;
static sdio_eventset_t g_event;
static bool g_autostop;
static const uint8_t *g_tx;
static unsigned int g_erase;
static bool g_checked;
static bool g_precount;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sdio_maxrequest
 ****************************************************************************/

static size_t sdio_maxrequest(struct sdio_dev_s *dev)
{
  return 8192;
}

/****************************************************************************
 * Name: sdio_status
 ****************************************************************************/

static sdio_statset_t sdio_status(struct sdio_dev_s *dev)
{
  sdio_statset_t wp = SDIO_STATUS_WRPROTECTED;

#ifdef CONFIG_PXSD_P4_WRITE
  if (g_host->memory_write_supported && !g_host->poisoned &&
      !g_host->fault_locked)
    {
      wp = 0;
    }
#endif

  return wp | (g_host->active && !g_host->fault_locked &&
               !g_host->poisoned ? SDIO_STATUS_PRESENT : 0);
}

/****************************************************************************
 * Name: sdio_caps
 ****************************************************************************/

static sdio_capset_t sdio_caps(struct sdio_dev_s *dev)
{
  sdio_capset_t caps;

#ifdef CONFIG_PXSD_P4_ONEBIT
  caps = SDIO_CAPS_1BIT_ONLY;
#else
  caps = SDIO_CAPS_4BIT;
#endif
#ifdef CONFIG_PXSD_P4_WRITE
  caps |= SDIO_CAPS_DMABEFOREWRITE;
#endif
  return caps;
}

/****************************************************************************
 * Name: sdio_attach
 ****************************************************************************/

static int sdio_attach(struct sdio_dev_s *dev)
{
  return g_host->active ? 0 : -ENODEV;
}

/****************************************************************************
 * Name: sdio_cancel
 ****************************************************************************/

static int sdio_cancel(struct sdio_dev_s *dev)
{
  if (g_precount || g_erase || g_autostop)
    {
      /* An accepted count cannot be rolled back by clearing RAM. */

      g_host->poisoned = true;
    }

  g_pending_app = false;
  g_tx = NULL;
  g_erase = 0;
  g_precount = false;
  g_autostop = false;
  g_rx = NULL;
  g_size = 0;
  g_event = SDIOWAIT_ERROR;
  return 0;
}

/****************************************************************************
 * Name: sdio_reset
 ****************************************************************************/

static void sdio_reset(struct sdio_dev_s *dev)
{
  sdio_cancel(dev);
  if (g_transfer)
    {
      g_error = -EBUSY;
    }
}

/****************************************************************************
 * Name: sdio_clock
 ****************************************************************************/

static void sdio_clock(struct sdio_dev_s *dev, enum sdio_clock_e rate)
{
  bool narrow = rate == CLOCK_SD_TRANSFER_1BIT &&
                g_host->one_bit_ready;
  int rc;

  if (rate == CLOCK_SDIO_DISABLED || g_error)
    {
      return;
    }

  if (g_transfer || (rate != CLOCK_IDMODE &&
                     rate != CLOCK_SD_TRANSFER_1BIT &&
                     rate != CLOCK_SD_TRANSFER_4BIT))
    {
      g_error = -ENOTSUP;
      return;
    }

  /* The first 1-bit request precedes SCR discovery. */

#ifdef CONFIG_PXSD_P4_ONEBIT
  narrow = narrow || (rate == CLOCK_SD_TRANSFER_4BIT && !g_selected);
#endif

  rc = pxsd_p4_clock(g_host, rate == CLOCK_SD_TRANSFER_4BIT ||
                     narrow ? 20000 : 400);
  if (rc == 0)
    {
      rc = pxsd_continuous_clock(g_host, true);
    }

  if (rc == 0 && narrow)
    {
      g_transfer = true;
    }
  else if (rc == 0 && rate == CLOCK_SD_TRANSFER_4BIT)
    {
      if (!g_selected)
        {
          rc = -EIO;
        }
      else
        {
          g_bus->state = PXSD_FOUR_BIT;
          g_transfer = true;
        }
    }

  g_error = rc;
}

/****************************************************************************
 * Name: sdio_width
 ****************************************************************************/

static void sdio_width(struct sdio_dev_s *dev, bool wide)
{
  if (wide && !g_error && !g_transfer)
    {
      g_error = pxsd_p4_host_width(g_host, 4);
      g_selected = g_error == 0;
    }
  else if (g_transfer)
    {
      g_error = -EBUSY;
    }
}

/****************************************************************************
 * Name: sdio_setup
 ****************************************************************************/

static int sdio_setup(struct sdio_dev_s *dev, uint8_t *buf, size_t n)
{
  if (g_tx || g_rx || !buf || (n != 8 && (!n || n > 8192 || n % 512)))
    {
      return -EINVAL;
    }

  g_rx = buf;
  g_size = n;
  return 0;
}

/****************************************************************************
 * Name: sdio_txsetup
 ****************************************************************************/

static int sdio_txsetup(struct sdio_dev_s *dev, const uint8_t *buf,
                          size_t n)
{
#ifdef CONFIG_PXSD_P4_WRITE
  if (g_host->poisoned || g_host->fault_locked)
    {
      return -EIO;
    }

  if (!g_checked || !g_host->memory_write_supported)
    {
      return -EROFS;
    }

  if (!buf || g_rx || g_tx || !n || n > 8192 || n % 512 ||
      (n == 512 ? g_erase != 0 : g_erase * 512 != n))
    {
      return -EINVAL;
    }

  g_tx = buf;
  g_size = n;
  return 0;
#else
  return -EROFS;
#endif
}

/****************************************************************************
 * Name: sdio_xfer
 ****************************************************************************/

static int sdio_xfer(unsigned int op, uint32_t arg)
{
  struct pxsd_p4_host_s *h = g_host;
  struct pxsd_host_ops_s ops;
  bool acmd = g_pending_app;
  enum reply type;
  uint8_t *dma = NULL;
  size_t n = 0;
  int rc;

  g_pending_app = false;
  if (g_error || h->poisoned || h->fault_locked)
    {
      return -EIO;
    }

  if (g_transfer && acmd && op != 23)
    {
      return -EINVAL;
    }

  if (g_tx && op != 24 && op != 25)
    {
      return -EINVAL;
    }

  if (g_erase && op != 23 && op != 25)
    {
      return -EINVAL;
    }

  if (g_precount && op != (g_erase ? 25 : 18))
    {
      return -EINVAL;
    }

  if (g_autostop && op != 12)
    {
      return -EINVAL;
    }

  if (g_transfer && op != 13 && op != 16 && op != 17 && op != 18 &&
#ifdef CONFIG_PXSD_P4_WRITE
      op != 24 && op != 25 && op != 55 &&
#endif
      op != 12 && op != 23)
    {
      return -EROFS;
    }

  switch (op)
    {
      case 0:
        type = NONE;
        break;
      case 2:
      case 9:
        type = R2;
        break;
      case 3:
        type = R6;
        break;
      case 7:
        type = R1B;
        break;
      case 8:
        type = R7;
        break;
      case 13:
      case 16:
        type = R1;
        break;
      case 12:

        /* ACD and card_ready already confirmed the hardware stop.
         * Report current R1 via CMD13 without stopping the card twice.
         */

        if (!g_autostop || arg)
          {
            return -EINVAL;
          }

        g_autostop = false;
        rc = pxsd_request(h, 13, h->rca << 16, R1, NULL, 0, 0, g_words);
        if (rc < 0 || (g_words[0] & (B(25) | 0x1f00)) != 0x900)
          {
            h->poisoned = true;
            return rc < 0 ? rc : -EIO;
          }

        return 0;

      case 23:
        /* ACMD23 is an erase hint. A following plain CMD23 is a
         * separate counted transfer, before sendsetup on writes.
         */

#ifdef CONFIG_PXSD_P4_WRITE
        if (g_transfer && (acmd || g_erase))
          {
            if (!g_checked || !h->memory_write_supported || g_rx ||
                g_tx || arg < 2 || arg > 16 ||
                (acmd ? g_erase != 0 : g_erase != arg))
              {
                return -EINVAL;
              }

            type = R1;
            break;
          }
#endif

        if (!g_transfer || acmd || !g_rx || arg < 2 || arg > 16 ||
            arg * 512 != g_size)
          {
            return -EINVAL;
          }

        type = R1;
        break;

#ifdef CONFIG_PXSD_P4_WRITE
      case 24:
      case 25:
        if (!g_checked || !g_transfer || !h->memory_write_supported ||
            !g_tx || !h->is_sdhc || g_rx ||
            (op == 24 ? g_size != 512 : g_size < 1024) ||
            (uint64_t)arg + g_size / 512 > h->capacity_sectors)
          {
            return -EINVAL;
          }

        if (op == 24)
          {
            rc = pxsd_card_ready(h);
            if (rc < 0)
              {
                h->poisoned = true;
                return rc;
              }
          }

        type = R1;
        dma = g_bus->dma_buffer;
        n = g_size;
        memcpy(dma, g_tx, n);
        break;
#endif

      case 17:
      case 18:
        if (!g_transfer || !g_rx || !h->is_sdhc ||
            (op == 17 ? g_size != 512 : g_size < 1024) ||
            (uint64_t)arg + g_size / 512 > h->capacity_sectors)
          {
            return -EINVAL;
          }

        type = R1;
        dma = g_bus->dma_buffer;
        n = g_size;
        break;

      case 41:
      case 42:
      case 6:
      case 51:
        if (!acmd || (op == 6 && arg != 2))
          {
            return -EINVAL;
          }

        type = op == 41 ? R3 : R1;
        if (op == 51)
          {
            if (!g_rx || g_size != 8)
              {
                return -EINVAL;
              }

            n = 8;
            dma = h->scr_dma;
          }

        break;
      case 55:
#ifdef CONFIG_PXSD_P4_WRITE
        if (g_transfer)
          {
            if (!g_checked || !h->memory_write_supported ||
                arg != h->rca << 16)
              {
                return -EROFS;
              }

            rc = pxsd_card_ready(h);
            if (rc < 0)
              {
                h->poisoned = true;
                return rc;
              }
          }
#endif

        type = arg ? R1 : R1_OCR_APP;
        break;
      default:
        return -EROFS;
    }

  /* Only a successful CMD23 suppresses automatic CMD12 and ACD. */

  h->counted = g_precount;
  g_precount = false;
  rc = pxsd_request(h, op, arg, type, dma, n,
                    op == 18 || op == 25 ? 512 : n, g_words);
  g_autostop = !rc && (op == 18 || op == 25) && !h->counted;
  h->counted = false;
  g_precount = !rc && op == 23 && !acmd;
  if (op == 23 && acmd && rc == 0)
    {
      g_erase = arg;
    }

  if (op == 24 || op == 25)
    {
      g_tx = NULL;
      g_erase = 0;
      g_size = 0;
      if (rc == 0)
        {
          rc = pxsd_card_ready(h);
        }

      if (rc < 0)
        {
          h->poisoned = true;
        }

      g_event = rc == 0 ? SDIOWAIT_TRANSFERDONE : SDIOWAIT_ERROR;
      return rc;
    }

  if (rc < 0)
    {
      return rc;
    }

  if (op == 55)
    {
      g_pending_app = (g_words[0] & B(5)) != 0;
      if (g_transfer && !g_pending_app)
        {
          return -EIO;
        }
    }
  else if (op == 41 && (g_words[0] & B(31)))
    {
      h->ocr = g_words[0];
      h->is_sdhc = (h->ocr & B(30)) != 0;
    }
  else if (op == 3)
    {
      h->rca = g_words[0] >> 16;
    }
  else if (op == 9)
    {
      h->max_khz = pxsd_csd_speed_khz(g_words[3]);
      if (pxsd_card_capacity(h, g_words) < 0 || h->max_khz < 20000 ||
          !h->is_sdhc || g_bus->initialized)
        {
          return -ENOTSUP;
        }

      pxsd_p4_fill_transfer_ops(&ops);
      ops.write_sectors_dma = NULL;
      ops.sync_write = NULL;
      return pxsd_transport_init(g_bus, &ops, h, h->capacity_sectors);
    }
  else if (op == 7)
    {
      return pxsd_card_ready(h);
    }

  if (n)
    {
      rc = pxsd_card_ready(h);
      if (rc < 0 && (op == 17 || op == 18))
        {
          /* A completed DMA transfer does not prove the card is ready.
           * Block further reads until the host is reinitialized.
           */

          h->poisoned = true;
        }

      if (rc == 0 && (op == 17 || op == 18))
        {
          rc = pxsd_p4_dma_invalidate(h, dma, n);
        }

      if (rc == 0)
        {
          memcpy(g_rx, dma, n);
          if (op == 51)
            {
              h->supports4 = (dma[1] & 4) != 0;
              h->one_bit_ready = true;
              memcpy(s_verify_scr, dma, 8);
              rc = pxsd_transport_read(g_bus, 0, 1, s_verify_before);
            }
        }

      g_rx = NULL;
      g_size = 0;
      g_event = rc == 0 ? SDIOWAIT_TRANSFERDONE : SDIOWAIT_ERROR;
    }

  return rc;
}

/****************************************************************************
 * Name: sdio_send
 ****************************************************************************/

static int sdio_send(struct sdio_dev_s *dev, uint32_t cmd, uint32_t arg)
{
  unsigned int op = cmd & MMCSD_CMDIDX_MASK;
  int rc;

  g_command = cmd;
  memset(g_words, 0, sizeof(g_words));
  if (g_transfer)
    {
      rc = pxsd_p4_lock(g_host);
      if (rc == 0)
        {
          rc = sdio_xfer(op, arg);
#ifdef CONFIG_ESP32P4_TAB5_HOSTED
          int retired = pxsd_p4_retire(g_host, PXSD_OWNER_SD);

          if (rc == 0)
            {
              rc = retired;
            }
#else
          pxsd_p4_unlock(g_host);
#endif
        }
    }
  else
    {
      /* No slot 1 borrower exists during identification. */

      rc = sdio_xfer(op, arg);
    }

  g_result = rc;
  if (rc < 0)
    {
      sdio_cancel(dev);
    }

  return rc;
}

/****************************************************************************
 * Name: sdio_wait
 ****************************************************************************/

static int sdio_wait(struct sdio_dev_s *dev, uint32_t cmd)
{
  return cmd == g_command ? g_result : -EINVAL;
}

/****************************************************************************
 * Name: sdio_short
 ****************************************************************************/

static int sdio_short(struct sdio_dev_s *dev, uint32_t cmd, uint32_t *out)
{
  int rc = sdio_wait(dev, cmd);

  if (out && rc == 0)
    {
      *out = g_words[0];
    }

  return rc;
}

/****************************************************************************
 * Name: sdio_long
 ****************************************************************************/

static int sdio_long(struct sdio_dev_s *dev, uint32_t cmd, uint32_t out[4])
{
  int rc = sdio_wait(dev, cmd);
  int i;

  if (!rc && out)
    {
      for (i = 0; i < 4; i++)
        {
          out[i] = g_words[3 - i];
        }
    }

  return rc;
}

/****************************************************************************
 * Name: sdio_enable
 ****************************************************************************/

static void sdio_enable(struct sdio_dev_s *dev, sdio_eventset_t events,
                         uint32_t timeout)
{
  /* Polling pxsd_request() completes before sendcmd returns. */

  g_event = SDIOWAIT_ERROR;
}

/****************************************************************************
 * Name: sdio_event
 ****************************************************************************/

static sdio_eventset_t sdio_event(struct sdio_dev_s *dev)
{
  sdio_eventset_t event = g_event;

  g_event = SDIOWAIT_ERROR;
  return event;
}

#if defined(CONFIG_SCHED_WORKQUEUE) && defined(CONFIG_SCHED_HPWORK)
static int sdio_register(struct sdio_dev_s *dev, worker_t cb, void *arg)
{
  return -ENOSYS;
}

static void sdio_callback(struct sdio_dev_s *dev, sdio_eventset_t events)
{
}
#endif

/****************************************************************************
 * Name: sdio_verify
 ****************************************************************************/

static int sdio_verify(struct pxsd_p4_host_s *host,
                       struct pxsd_transport_s *bus)
{
  int rc = pxsd_app(host, 51, 0, R1, host->scr_dma, 8, NULL);

  if (rc < 0 || pxsd_transport_read(bus, 0, 1, s_verify_after) < 0)
    {
      return -EIO;
    }

  if (memcmp(s_verify_scr, host->scr_dma, 8) ||
      memcmp(s_verify_before, s_verify_after, 512))
    {
      return -EILSEQ;
    }

  return s_verify_after[510] == 0x55 && s_verify_after[511] == 0xaa ?
         0 : -EINVAL;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tab5_sdio_register
 ****************************************************************************/

int tab5_sdio_register(struct pxsd_p4_host_s *host,
                        struct pxsd_transport_s *bus)
{
  static struct sdio_dev_s dev =
  {
    .reset = sdio_reset,
    .capabilities = sdio_caps,
    .status = sdio_status,
    .maxrequest = sdio_maxrequest,
    .widebus = sdio_width,
    .clock = sdio_clock,
    .attach = sdio_attach,
    .sendcmd = sdio_send,
    .recvsetup = sdio_setup,
    .sendsetup = sdio_txsetup,
    .cancel = sdio_cancel,
    .waitresponse = sdio_wait,
    .recv_r1 = sdio_short,
    .recv_r2 = sdio_long,
    .recv_r3 = sdio_short,
    .recv_r6 = sdio_short,
    .recv_r7 = sdio_short,
    .waitenable = sdio_enable,
    .eventwait = sdio_event,
#if defined(CONFIG_SCHED_WORKQUEUE) && defined(CONFIG_SCHED_HPWORK)
    .callbackenable = sdio_callback,
    .registercallback = sdio_register,
#endif
  };

  int rc;

  g_host = host;
  g_bus = bus;
  rc = nxmutex_init(&dev.mutex);
  if (rc < 0)
    {
      return rc;
    }

  rc = mmcsd_slotinitialize(0, &dev);
  if (!rc && !g_error && !g_transfer && host->one_bit_ready &&
      !g_selected && !host->poisoned)
    {
      /* Stay narrow only if the card has not switched width. */

      sdio_clock(&dev, CLOCK_SD_TRANSFER_1BIT);
    }

  if (rc || !g_transfer || g_error || bus->dma_chunk_sectors != 16)
    {
      host->poisoned = true;
      return -EIO;
    }

  rc = sdio_verify(host, bus);
  if (rc == -EILSEQ && g_selected && !host->poisoned &&
      !host->fault_locked)
    {
      /* Both commands completed but the wide data differed. Switch
       * the card first, then the controller. Never replay a write.
       */

      rc = pxsd_app(host, 6, 0, R1, NULL, 0, NULL);
      if (rc == 0)
        {
          rc = pxsd_p4_host_width(host, 1);
        }

      if (rc == 0)
        {
          g_selected = false;
          bus->state = PXSD_ONE_BIT;
          rc = sdio_verify(host, bus);
        }
    }

  if (rc < 0)
    {
      host->poisoned = true;
      return rc;
    }

  g_checked = true;
  return 0;
}

#ifdef CONFIG_PXSD_P4_WRITE
/****************************************************************************
 * Name: tab5_sdio_writable
 ****************************************************************************/

int tab5_sdio_writable(void)
{
  return g_checked && !(sdio_status(NULL) & SDIO_STATUS_WRPROTECTED);
}
#endif
