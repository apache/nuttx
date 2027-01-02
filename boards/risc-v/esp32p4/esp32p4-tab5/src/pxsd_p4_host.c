/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/pxsd_p4_host.c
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
 * Native SDMMC R1: independent polling request engine, SD memory protocol
 * and IDMAC lifetime management. Hardware contract: ESP32-P4 HW_VER1,
 * ESP-IDF v5.5.4 SDMMC LL and host/transaction interfaces.
 * The default profile mounts read-only with one native controller owner.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#ifdef __NuttX__
#  include <nuttx/config.h>
#endif

#include "pxsd_p4_host.h"
#include "nxt_sd_read_retry.h"
#include <assert.h>
#include <errno.h>
#include <string.h>
#ifdef CONFIG_ESP32P4_TAB5_HOSTED
#  include <syslog.h>
#endif
extern int ets_printf(const char *, ...);

/* Normal boot is quiet. Enable only for development builds. */

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef PXSD_BOOT_VERBOSE
#  define PXSD_BOOT_VERBOSE 0
#endif
#define PXSD_TRACE(...)     \
  do                             \
    {                            \
      if (PXSD_BOOT_VERBOSE)     \
        ets_printf(__VA_ARGS__); \
    }                            \
  while (0)

#define B(n) (UINT32_C(1) << (n))

/****************************************************************************
 * Private Types
 ****************************************************************************/

enum
{
  CTRL = 0,
  CLKDIV = 8,
  CLKSRC = 12,
  CLKENA = 16,
  TMOUT = 20,
  CTYPE = 24,
  BLKSIZ = 28,
  BYTCNT = 32,
  INTMASK = 36,
  ARG = 40,
  CMD = 44,
  RESP = 48,
  RINT = 68,
  STATUS = 72,
  CDETECT = 80,
  TCBCNT = 92,
  TBBCNT = 96,
  UHS = 116,
  RST_N = 0x78,
  BMOD = 128,
  POLL = 132,
  DBADDR = 136,
  IDSTS = 140,
  IDINTEN = 144,
  CARDTHRCTL = 0x100,
  CLK_EDGE_SEL = 0x800
};
enum phase
{
  IDLE,
  ARMED,
  ACCEPTED,
  RESPONSE,
  DATA,
  BUSY,
  COMPLETE,
  ABORTING,
  QUIESCENT,
  FAULT_LOCKED
};

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define START B(31)
#define HOLD B(29)
#define WAIT B(13)
#define UPDATE B(21)
#define CMD_DONE B(2)
#define DTO B(3)
#define ACD B(14)
#define ERRORS \
  (B(1) | B(6) | B(7) | B(8) | B(9) | B(10) | B(11) | B(12) | B(13) | B(15))
#define DMA_ERRORS (B(2) | B(4) | B(5) | B(9))
#define DMA_W1C (B(0) | B(1) | DMA_ERRORS | B(8))
#define DMA_FSM (15u << 13)
#define R1_ERRORS UINT32_C(0xfdffe088)
#define LIMIT_US 1000000u
#define RESET_US 100000u
static_assert(sizeof(struct pxsd_p4_desc_s) == 64, "P4 descriptor ABI");

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: get
 *
 * Description:
 *   Read one SD host register through the platform accessor.
 *
 * Input Parameters:
 *   h - Controller state
 *   r - Register offset
 *
 * Returned Value:
 *   Register value.
 ****************************************************************************/

static uint32_t get(struct pxsd_p4_host_s *h, unsigned r)
{
  return h->ops.reg_read(h->opaque, PXSD_P4_SDHOST_BASE + r);
}

/****************************************************************************
 * Name: put
 *
 * Description:
 *   Write one SD host register through the platform accessor.
 *
 * Input Parameters:
 *   h - Controller state
 *   r - Register offset
 *   v - Register value
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void put(struct pxsd_p4_host_s *h, unsigned r, uint32_t v)
{
  h->ops.reg_write(h->opaque, PXSD_P4_SDHOST_BASE + r, v);
}

/* Preserve CTRL configuration outside the SD command/DMA engine. Do not
 * replay self-clearing reset or command strobes from a readback.
 */

/****************************************************************************
 * Name: ctrl_update
 *
 * Description:
 *   Change control bits without replaying self-clearing strobes.
 *
 * Input Parameters:
 *   h - Controller state
 *   set - Bits to set
 *   clear - Bits to clear
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void ctrl_update(struct pxsd_p4_host_s *h, uint32_t set,
                        uint32_t clear)
{
  uint32_t v = get(h, CTRL);

  v &= ~(7u | B(7) | B(8) | B(9) | clear);
  put(h, CTRL, v | set);
}

/****************************************************************************
 * Name: fence
 *
 * Description:
 *   Order device and memory accesses on the RISC-V core.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void fence(void)
{
  __asm__ __volatile__("fence iorw, iorw" ::: "memory");
}

/* Thread context under the existing native-host mutex. DMA owns its
 * buffers throughout the pause; no second owner, no watchdog feeding.
 */

/****************************************************************************
 * Name: sd_poll_pause
 *
 * Description:
 *   Yield during a stall while retaining the host mutex.
 *
 * Input Parameters:
 *   h - Controller state
 *   last - Last polling pause timestamp
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void sd_poll_pause(struct pxsd_p4_host_s *h, uint64_t *last)
{
  uint64_t now = h->ops.time_us(h->opaque);

  if (now - *last >= 5000u)
    {
      h->ops.delay_us(h->opaque, 10000u);
      *last = h->ops.time_us(h->opaque);
    }
}

/****************************************************************************
 * Name: zero
 *
 * Description:
 *   Poll until the selected register bits clear or time expires.
 *
 * Input Parameters:
 *   h - Controller state
 *   r - Register offset
 *   m - Register bit mask
 *   us - Interval in microseconds
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -ETIMEDOUT.
 ****************************************************************************/

static int zero(struct pxsd_p4_host_s *h, unsigned r, uint32_t m,
                unsigned us)
{
  uint64_t start = h->ops.time_us(h->opaque);
  uint64_t last_pause = start;

  for (unsigned i = 0; i < us; i++)
    {
      if (!(get(h, r) & m))
        {
          return 0;
        }

      if (h->ops.time_us(h->opaque) - start >= us)
        {
          break;
        }

      sd_poll_pause(h, &last_pause);
      h->ops.delay_us(h->opaque, 1);
    }

  return -ETIMEDOUT;
}

/* Capture first, then acknowledge only observed W1C event bits. */

/****************************************************************************
 * Name: capture
 *
 * Description:
 *   Accumulate and acknowledge observed host and IDMAC events.
 *
 * Input Parameters:
 *   h - Controller state
 *   ev - Controller status accumulator
 *   dma - IDMAC status
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void capture(struct pxsd_p4_host_s *h, uint32_t *ev, uint32_t *dma)
{
  uint32_t e = get(h, RINT) & 0xffffu;
  uint32_t d = get(h, IDSTS) & DMA_W1C;

  *ev |= e;
  *dma |= d;
  if (e)
    {
      put(h, RINT, e);
    }

  if (d)
    {
      put(h, IDSTS, d);
    }
}

/****************************************************************************
 * Name: discard_old
 *
 * Description:
 *   Acknowledge stale status before starting another command.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void discard_old(struct pxsd_p4_host_s *h)
{
  uint32_t e = 0;
  uint32_t d = 0;

  capture(h, &e, &d);
}

/****************************************************************************
 * Name: clock_latch
 *
 * Description:
 *   Commit the clock registers through a clock update command.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO, -ETIMEDOUT.
 ****************************************************************************/

static int clock_latch(struct pxsd_p4_host_s *h)
{
  uint32_t e = 0;
  uint32_t d = 0;

  if (zero(h, CMD, START, LIMIT_US) < 0)
    {
      return -ETIMEDOUT;
    }

  discard_old(h);
  put(h, ARG, 0);
  put(h, CMD, START | HOLD | WAIT | UPDATE);
  int ret = zero(h, CMD, START, LIMIT_US);

  capture(h, &e, &d);
  h->last_hw_status = e;
  h->last_dma_status = d;
  return ret < 0 ? ret : (e & B(12)) ? -EIO : 0;
}

/****************************************************************************
 * Name: stop_dma
 *
 * Description:
 *   Quiesce the DMA engines before returning buffer ownership.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO.
 ****************************************************************************/

static int stop_dma(struct pxsd_p4_host_s *h)
{
  put(h, IDINTEN, 0);
  ctrl_update(h, 0, B(4) | B(5) | B(25));
  put(h, BMOD, 0);
  ctrl_update(h, B(2) | B(1), 0);
  put(h, BMOD, B(0));
  if (zero(h, CTRL, B(2) | B(1), RESET_US) < 0 ||
      zero(h, BMOD, B(0), RESET_US) < 0 ||
      zero(h, IDSTS, DMA_FSM, RESET_US) < 0)
    {
      h->fault_locked = true;
      h->poisoned = true;
      h->state = FAULT_LOCKED;
      return -EIO;
    }

  fence();
  return 0;
}

/****************************************************************************
 * Name: reset_host
 *
 * Description:
 *   Reset controller state and wait for the reset bits to clear.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO, -ETIMEDOUT.
 ****************************************************************************/

static int reset_host(struct pxsd_p4_host_s *h)
{
  ctrl_update(h, 7, B(4) | B(5) | B(25));
  if (zero(h, CTRL, 7, RESET_US) < 0)
    {
      return -ETIMEDOUT;
    }

  if (stop_dma(h) < 0)
    {
      return -EIO;
    }

  put(h, INTMASK, 0);
  put(h, CTYPE, 0);
  put(h, UHS, 0);
  put(h, CLKENA, 0);
  put(h, CLKSRC, 0);
  discard_old(h);
  /* Enable the DMA interface, not the descriptor engine. No descriptor
   * ownership or bus transfer until a data command is armed.
   */

  ctrl_update(h, B(5), B(4) | B(25));
  put(h, IDINTEN, B(8) | B(1) | B(0));
  /* HW_VER1 only. Deassert slot0 reset; never toggle other slot reset.
   * CARDTHRCTL bit1 is busy-clear IRQ, disabled for this polling host.
   * CLK_EDGE_SEL bit23 enables the controller clock; preserve phase/DLL
   * configuration. IDF configures normal phases in HP_SYS_CLKRST instead.
   * No write to reserved 0x108, FIFO or DLL controls.
   */

  put(h, RST_N, get(h, RST_N) | B(0));
  put(h, CARDTHRCTL, get(h, CARDTHRCTL) & ~B(1));
  put(h, CLK_EDGE_SEL, get(h, CLK_EDGE_SEL) | B(23));
  if (!(get(h, RST_N) & B(0)) || (get(h, CARDTHRCTL) & B(1)) ||
      !(get(h, CLK_EDGE_SEL) & B(23)))
    {
      return -EIO;
    }

  PXSD_TRACE("[NATIVE SD R1 FIX4] HOST_CONTRACT rst=%08x "
                  "threshold=%08x edge=%08x ctrl=%08x\n",
                  get(h, RST_N), get(h, CARDTHRCTL), get(h, CLK_EDGE_SEL),
                  get(h, CTRL));
  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pxsd_p4_clock
 *
 * Description:
 *   Set the card clock subject to the supported divider range.
 *
 * Input Parameters:
 *   arg - Callback context
 *   khz - Requested card clock in kHz
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL, -EIO.
 ****************************************************************************/

int pxsd_p4_clock(void *arg, unsigned khz)
{
  struct pxsd_p4_host_s *h = arg;
  unsigned root;
  unsigned div;

#ifdef CONFIG_ESP32P4_TAB5_HOSTED
  if (!h || h->poisoned || h->shared_live)
#else
  if (!h || h->poisoned)
#endif
    {
      return -EIO;
    }

  if (khz == 400)
    {
      root = 10;
      div = 20;
    }
  else if (khz == 20000)
    {
#ifdef CONFIG_ESP32P4_TAB5_HOSTED
      /* Set the parent once with clocks gated. Slot 0 stays at 20 MHz. */

      root = 4;
      div = 1;
#else
      root = 8;
      div = 0;
#endif
    }
  else
    {
      return -EINVAL;
    }

  put(h, CLKENA, 0);
  int rc = clock_latch(h);

  if (rc < 0)
    {
      return rc;
    }

  put(h, CLKDIV, div);
  if ((rc = h->ops.set_root_divider(h->opaque, root)) < 0)
    {
      return rc;
    }

  if ((rc = clock_latch(h)) < 0)
    {
      return rc;
    }

  /* IDF contract: enable low-power clock gating for both frequencies;
   * CMD0 send_init supplies the initialization clocks.
   */

  put(h, CLKENA, B(0) | B(16));
  if ((rc = clock_latch(h)) < 0)
    {
      return rc;
    }

  put(h, TMOUT, (khz * 100u << 8) | 255u);
  PXSD_TRACE("[NATIVE SD R1] CLOCK khz=%u div=%u clkena=%08x\n", khz,
                  div, get(h, CLKENA));
  return 0;
}

/****************************************************************************
 * Name: pxsd_continuous_clock
 *
 * Description:
 *   Update the power saving policy of the slot clock.
 *
 * Input Parameters:
 *   h - Controller state
 *   on - Continuous clock selection
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO.
 ****************************************************************************/

int pxsd_continuous_clock(struct pxsd_p4_host_s *h, bool on)
{
#ifdef CONFIG_ESP32P4_TAB5_HOSTED
  if (h->poisoned || h->fault_locked || h->shared_live)
#else
  if (h->poisoned || h->fault_locked)
#endif
    {
      return -EIO;
    }

  put(h, CLKENA, B(0) | (on ? 0 : B(16)));
  int rc = clock_latch(h);

  if (rc < 0)
    {
      h->poisoned = true;
      return rc;
    }

  PXSD_TRACE("[NATIVE SD R1 FIX3] CLOCK_CONTINUOUS %u\n",
                  (unsigned)on);
  return 0;
}

/****************************************************************************
 * Name: response_check
 *
 * Description:
 *   Validate the card status carried by the selected response.
 *
 * Input Parameters:
 *   type - Expected reply type
 *   r - Response words
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO, -ENOTSUP.
 ****************************************************************************/

static int response_check(enum reply type, uint32_t r)
{
  if ((type == R1 || type == R1B || type == R1_OCR_APP) && (r & R1_ERRORS))
    {
      return -EIO;
    }

  if (type == R5 && (r & 0xcb00u))
    {
      return -EIO;
    }

  if (type == R6 && (r & 0xe000u))
    {
      return -EIO;
    }

  if (type == R7 && (r & 0xfffu) != 0x1aau)
    {
      return -ENOTSUP;
    }

  return 0;
}

/****************************************************************************
 * Name: desc_view
 *
 * Description:
 *   Select the CPU view of the IDMAC descriptor array.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   Buffer address on success or NULL on failure.
 ****************************************************************************/

static volatile struct pxsd_p4_desc_s *desc_view(struct pxsd_p4_host_s *h)
{
  if (h->ops.desc_cpu_view)
    {
      return h->ops.desc_cpu_view(h->opaque, h->desc, 128);
    }

  return h->desc;
}

/* Before any command/DMA, prove that the aliases address the same storage.
 * The final invalidate leaves no cached descriptor line resident.
 */

/****************************************************************************
 * Name: desc_probe
 *
 * Description:
 *   Verify that the direct and cached mappings share storage.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO.
 ****************************************************************************/

static int desc_probe(struct pxsd_p4_host_s *h)
{
  volatile struct pxsd_p4_desc_s *d = desc_view(h);
  volatile struct pxsd_p4_desc_s *cached = h->desc;
  int rc;

  if (!h->ops.desc_cpu_view)
    {
      return 0;
    }

  if (!d || d == cached)
    {
      return -EIO;
    }

  rc = h->ops.dma_sync_for_device(h->opaque, h->desc, 128);
  if (rc < 0)
    {
      return rc;
    }

  d[0].ctrl = 0x12345678u;
  d[1].ctrl = 0x23456789u;
  fence();
  rc = h->ops.dma_sync_from_device(h->opaque, h->desc, 128);
  if (rc < 0)
    {
      return rc;
    }

  if (cached[0].ctrl != 0x12345678u || cached[1].ctrl != 0x23456789u)
    {
      return -EIO;
    }

  rc = h->ops.dma_sync_from_device(h->opaque, h->desc, 128);
  if (rc < 0)
    {
      return rc;
    }

  d[0].ctrl = 0;
  d[1].ctrl = 0;
  fence();
  PXSD_TRACE("[NXT DEV33] SD_DESC_DIRECT_ALIAS_PASS bus=%08x cpu=%08x\n",
             (unsigned)(uintptr_t)h->desc, (unsigned)(uintptr_t)d);
  return 0;
}

/* The cached fallback remains available to non-Tab5 platform tests.
 * The real board exclusively publishes/consumes descriptors via direct CPU
 * stores, keeping the existing DMA-visible DBADDR and next addresses.
 */

/****************************************************************************
 * Name: desc_direct_prepare
 *
 * Description:
 *   Build descriptor links before publishing ownership.
 *
 * Input Parameters:
 *   h - Controller state
 *   buf - Transfer buffer
 *   n - Buffer length in bytes
 *   count - Descriptor count
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO.
 ****************************************************************************/

static int desc_direct_prepare(struct pxsd_p4_host_s *h, void *buf,
                               unsigned n, unsigned count)
{
  volatile struct pxsd_p4_desc_s *d = desc_view(h);

  if (!d)
    {
      return -EIO;
    }

  for (unsigned i = 0; i < 2; i++)
    {
      d[i].ctrl = 0;
      d[i].bytes = 0;
      d[i].buf = 0;
      d[i].next = 0;
      for (unsigned j = 0; j < 12; j++)
        {
          d[i].pad[j] = 0;
        }
    }

  for (unsigned i = 0; i < count; i++)
    {
      unsigned sz = n - 4096u * i;

      if (sz > 4096u)
        {
          sz = 4096u;
        }

      d[i].bytes = sz;
      d[i].buf = (uint32_t)(uintptr_t)((uint8_t *)buf + 4096u * i);
      if (i + 1 < count)
        {
          d[i].next = (uint32_t)(uintptr_t)&h->desc[i + 1];
        }
    }

  /* All descriptor fields must be visible before OWN is published. */

  fence();
  for (unsigned i = 0; i < count; i++)
    {
      d[i].ctrl =
          B(31) | B(4) | (i ? 0 : B(3)) | (i + 1 == count ? B(2) : B(1));
    }

  fence();

  /* Read back the direct view before enabling the IDMAC. */

  for (unsigned i = 0; i < count; i++)
    {
      unsigned sz = n - 4096u * i;

      if (sz > 4096u)
        {
          sz = 4096u;
        }

      if (d[i].ctrl != (B(31) | B(4) | (i ? 0 : B(3)) |
                        (i + 1 == count ? B(2) : B(1))) ||
          d[i].bytes != sz ||
          d[i].buf != (uint32_t)(uintptr_t)((uint8_t *)buf + 4096u * i) ||
          d[i].next !=
              (i + 1 == count ? 0u : (uint32_t)(uintptr_t)&h->desc[i + 1]))
        {
          return -EIO;
        }
    }

  return 0;
}

/****************************************************************************
 * Name: arm_dma
 *
 * Description:
 *   Prepare payload and descriptors and start IDMAC polling.
 *
 * Input Parameters:
 *   h - Controller state
 *   buf - Transfer buffer
 *   n - Buffer length in bytes
 *   block - Block size in bytes
 *   count - Descriptor count output
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL.
 ****************************************************************************/

static int arm_dma(struct pxsd_p4_host_s *h, void *buf, unsigned n,
                   unsigned block, unsigned *count)
{
  if (!h->desc || !n || n > 8192 || !block || n % block || n % 4 ||
      !h->ops.dma_capable(h->opaque, buf, (n + 63u) & ~63u))
    {
      return -EINVAL;
    }

  *count = (n + 4095) / 4096;
  if (h->ops.desc_cpu_view)
    {
      int rc = h->ops.dma_sync_for_device(h->opaque, buf, (n + 63u) & ~63u);

      if (rc < 0)
        {
          return rc;
        }

      rc = desc_direct_prepare(h, buf, n, *count);
      if (rc < 0)
        {
          return rc;
        }
    }
  else
    {
      /* DMA is stopped. Drop retired exclusive descriptor lines. */

      fence();
      int rc = h->ops.dma_sync_from_device(h->opaque, h->desc, 128);

      if (rc < 0)
        {
          return rc;
        }

      memset(h->desc, 0, 128);
      for (unsigned i = 0; i < *count; i++)
        {
          unsigned sz = n - 4096 * i;

          if (sz > 4096)
            {
              sz = 4096;
            }

          h->desc[i].bytes = sz;
          h->desc[i].buf = (uint32_t)(uintptr_t)((uint8_t *)buf + 4096 * i);
          if (i + 1 < *count)
            {
              h->desc[i].next = (uint32_t)(uintptr_t)&h->desc[i + 1];
            }

          h->desc[i].ctrl = B(31) | B(4) | (i ? 0 : B(3)) |
                            (i + 1 == *count ? B(2) : B(1));
        }

      fence();
      rc = h->ops.dma_sync_for_device(h->opaque, buf, (n + 63u) & ~63u);
      if (rc < 0)
        {
          return rc;
        }

      rc = h->ops.dma_sync_for_device(h->opaque, h->desc, 128);
      if (rc < 0)
        {
          return rc;
        }
    }

  fence();
  put(h, BLKSIZ, block);
  put(h, BYTCNT, n);
  put(h, DBADDR, (uint32_t)(uintptr_t)h->desc);
  fence();
  put(h, IDINTEN, B(8) | B(1) | B(0) | DMA_ERRORS);
  ctrl_update(h, B(5) | B(25), B(4));
  put(h, BMOD, B(7) | B(1));
  fence();
  put(h, POLL, 1);
  fence();
  return 0;
}

/* A response error is recoverable only after a real CMD_DONE and a
 * quiescent CIU. Keep late events; never treat acceptance/software timeout,
 * data/DMA errors or a stuck state machine as a card response timeout.
 */

/****************************************************************************
 * Name: response_error_clean
 *
 * Description:
 *   Check whether a response error left the engine idle.
 *
 * Input Parameters:
 *   h - Controller state
 *   e - Controller event bits
 *   d - IDMAC event bits
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

static bool response_error_clean(struct pxsd_p4_host_s *h, uint32_t *e,
                                 uint32_t *d)
{
  uint64_t start = h->ops.time_us(h->opaque);

  for (unsigned i = 0; i < LIMIT_US; i++)
    {
      capture(h, e, d);
      if ((*e & ERRORS) & ~(B(8) | B(6) | B(1)))
        {
          return false;
        }

      if (*d || (*e & (DTO | ACD)))
        {
          return false;
        }

      if ((*e & CMD_DONE) && !(get(h, CMD) & START) &&
          !(get(h, STATUS) & ((15u << 4) | B(9) | B(10))))
        {
          capture(h, e, d);
          return !((*e & ERRORS) & ~(B(8) | B(6) | B(1))) && !*d &&
                 !(*e & (DTO | ACD));
        }

      if (h->ops.time_us(h->opaque) - start >= LIMIT_US)
        {
          break;
        }

      h->ops.delay_us(h->opaque, 1);
    }

  return false;
}

/* A DTO/RI interrupt can be observed before the last bus writeback,
 * descriptor ownership update, and counter synchronisation. The host
 * must not reset DMA at that boundary. Validate the card-side count,
 * descriptor return and FIFO state after the data engines settle.
 * TBBCNT is the BIU/FIFO counter, not an independent DMA completion
 * event. In this IDMAC path retain it for reporting, not as a second
 * mandatory equality gate (IDF's transaction contract is DTO + DMA
 * completion). A card-side short transfer is still rejected.
 */

/****************************************************************************
 * Name: data_complete
 *
 * Description:
 *   Check transfer counters, descriptor ownership and FIFO state.
 *
 * Input Parameters:
 *   h - Controller state
 *   buf - Transfer buffer
 *   n - Buffer length in bytes
 *   count - Descriptor count
 *   op - Command index
 *
 * Returned Value:
 *   One on completion, zero while pending or a negative error code. Local
 *   errors include -EIO.
 ****************************************************************************/

static int data_complete(struct pxsd_p4_host_s *h, void *buf, unsigned n,
                         unsigned count, unsigned op)
{
  uint32_t status = get(h, STATUS);
  uint32_t idsts = get(h, IDSTS);
  unsigned fsm = (idsts >> 13) & 15u;

  if ((status & ((15u << 4) | B(9) | B(10))) || !(status & B(2)) ||
      (status & (0x1fffu << 17)) || fsm > 1)
    {
      return 0;
    }

  volatile struct pxsd_p4_desc_s *d = desc_view(h);

  if (!d)
    {
      return -EIO;
    }

  if (!h->ops.desc_cpu_view)
    {
      int rc = h->ops.dma_sync_from_device(h->opaque, h->desc, 128);

      if (rc < 0)
        {
          PXSD_TRACE("[NATIVE SD R1 FIX6] DESC_SYNC_FAIL cmd=%u rc=%d\n",
                     op, rc);
          return rc;
        }
    }

  fence();
  for (unsigned j = 0; j < count; j++)
    {
      uint32_t ctl = d[j].ctrl;
      unsigned sz = n - j * 4096u;

      if (sz > 4096u)
        {
          sz = 4096u;
        }

      if (ctl & B(30))
        {
          PXSD_TRACE(
              "[NATIVE SD R1 FIX6] DESC_CES cmd=%u desc=%u ctl=%08x\n", op,
              j, ctl);
          return -EIO;
        }

      if (ctl & B(31))
        {
          return 0;
        }

      if ((ctl & (B(2) | B(3) | B(4))) !=
              (B(4) | (j ? 0 : B(3)) | (j + 1 == count ? B(2) : 0)) ||
          (d[j].bytes & 0x1fffu) != sz ||
          d[j].buf != (uint32_t)(uintptr_t)((uint8_t *)buf + j * 4096u) ||
          d[j].next !=
              (j + 1 == count ? 0u : (uint32_t)(uintptr_t)&h->desc[j + 1]))
        {
          PXSD_TRACE("[NATIVE SD R1 FIX6] DESC_CONTRACT_FAIL cmd=%u "
                     "desc=%u ctl=%08x len=%08x\n",
                     op, j, ctl, d[j].bytes);
          return -EIO;
        }
    }

  uint32_t ciu = get(h, TCBCNT);
  uint32_t biu = get(h, TBBCNT);
  /* A short/stale CIU count may still be catching up. Keep the original
   * request deadline; never accept it as success, even after DTO/RI.
   */

  if (ciu != n)
    {
      return 0;
    }

  if (biu > n)
    {
      PXSD_TRACE("[NATIVE SD R1 FIX6] BIU_OVERRUN cmd=%u expected=%u "
                 "ciu=%u biu=%u\n",
                 op, n, ciu, biu);
      return -EIO;
    }

  /* The verified CIU byte count, DTO, RI, returned descriptors and empty
   * FIFO constitute completion; an under-reporting BIU count alone is
   * not fatal. Log control-plane transfers, and first sector discrepancy
   * once per boot, without serial output on every filesystem read.
   */

  static bool sector_counter_reported;

  if ((PXSD_BOOT_VERBOSE && (op == 51 || op == 13)) ||
      (biu != n && !sector_counter_reported))
    {
      PXSD_TRACE("[NATIVE SD R1 FIX6] DMA_COMPLETE cmd=%u bytes=%u ciu=%u "
                 "biu=%u fsm=%u\n",
                 op, n, ciu, biu, fsm);
      if (op == 17 || op == 18)
        {
          sector_counter_reported = true;
        }
    }

  return 1;
}

/****************************************************************************
 * Name: response_has_crc
 *
 * Description:
 *   Determine whether a reply carries a valid CRC.
 *
 * Input Parameters:
 *   r - Reply type
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

static bool response_has_crc(enum reply r)
{
  return r != NONE && r != R3 && r != R4;
}

/* One request; accumulate early and late events across phase transitions.
 */

/****************************************************************************
 * Name: pxsd_request
 *
 * Description:
 *   Issue a slot 0 command and retire or abort its data phase.
 *
 * Input Parameters:
 *   h - Controller state
 *   op - Command index
 *   arg - Command argument
 *   reply - Expected response type
 *   buf - Transfer buffer
 *   n - Buffer length in bytes
 *   block - Block size in bytes
 *   out - Response words
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EAGAIN, -EILSEQ, -EIO, -ENODEV, -ETIMEDOUT.
 ****************************************************************************/

int pxsd_request(struct pxsd_p4_host_s *h, unsigned op, uint32_t arg,
                   enum reply reply, void *buf, unsigned n, unsigned block,
                   uint32_t out[4])
{
#ifdef CONFIG_ESP32P4_TAB5_HOSTED
  if (h->shared_live && h->owner != PXSD_OWNER_SD)
    {
      return -EPERM;
    }

#endif
  bool tail_status = h->tail_complete;
  bool tail_data = false;
  bool retried = false;
  bool tx = op == 24 || op == 25;
  unsigned limit = tx ? 2000000u : LIMIT_US;
  uint32_t saved = 0;
  uint32_t complete = tx ? B(0) : B(1);

  h->tail_complete = false;

  if (tx)
    {
#ifndef CONFIG_PXSD_P4_WRITE
      return -EROFS;
#else
      if (!h->memory_write_supported || !h->is_sdhc ||
          !h->one_bit_ready || !h->active)
        {
          return -EROFS;
        }

      if (!buf || block != 512 || n % 512 || n > 8192 ||
          (op == 24 ? n != 512 : n < 1024) ||
          (uint64_t)arg + n / 512 > h->capacity_sectors)
        {
          return -EINVAL;
        }
#endif
    }

retry_request:;
  uint32_t e = 0;
  uint32_t d = 0;
  uint32_t r[4] =
  {
    0
  };

  uint32_t flags = op | HOLD | START;
  unsigned count = 0;
  bool dma_started = false;
  bool issued = false;
  int rc;

  if (h->poisoned || h->fault_locked)
    {
      return -EIO;
    }

  h->last_cmd = op;
  h->state = IDLE;
  h->last_hw_status = h->last_dma_status = 0;
  if (get(h, CDETECT) & 1u)
    {
      return -ENODEV;
    }

  if ((rc = zero(h, CMD, START, LIMIT_US)) < 0)
    {
      goto fail;
    }

  discard_old(h);
  h->state = ARMED;
  if (op == 0)
    {
      flags |= B(15);
    }
  else if (op == 12)
    {
      flags |= B(14);
    }
  else
    {
      flags |= WAIT;
    }

  if (reply != NONE)
    {
      flags |= B(6);
    }

  if (response_has_crc(reply))
    {
      flags |= B(8);
    }

  if (reply == R2)
    {
      flags |= B(7);
    }

  if (buf)
    {
      rc = arm_dma(h, buf, n, block, &count);
      if (rc < 0)
        {
          goto fail;
        }

      dma_started = true;
      flags |= B(9) | (tx ? B(10) : 0);
      if (n > block && !h->counted)
        {
          flags |= B(12);
        }
    }

  if (tx)
    {
      /* 500 ms at 20 MHz. Restore the read timeout on exit. */

      saved = get(h, TMOUT);
      put(h, TMOUT, (10000000u << 8) | 255u);
    }

  put(h, ARG, arg);
  put(h, CMD, flags);
  issued = true;
  uint64_t start = h->ops.time_us(h->opaque);
  uint64_t last_pause = start;

  for (unsigned i = 0; i < limit; i++)
    {
      capture(h, &e, &d);
      h->last_hw_status = e;
      h->last_dma_status = d;
      if (h->state == ARMED && !(get(h, CMD) & START))
        {
          h->state = ACCEPTED;
        }

      uint32_t errors = e & ERRORS;

      if (!response_has_crc(reply))
        {
          errors &= ~B(6);
        }

      if (errors || (d & DMA_ERRORS))
        {
          if (reply != NONE && !buf && !dma_started &&
              h->state == ACCEPTED && errors &&
              !(errors & ~(B(8) | B(6) | B(1))) && !d &&
              response_error_clean(h, &e, &d))
            {
              h->last_hw_status = e;
              h->last_dma_status = d;
              h->state = QUIESCENT;
              errors = e & ERRORS;
              if (!response_has_crc(reply))
                {
                  errors &= ~B(6);
                }

              /* Never present an invalid/stale response to protocol
               * callers.
               */

              rc = errors == B(8)   ? -ETIMEDOUT
                   : errors == B(6) ? -EILSEQ
                                    : -EIO;
              PXSD_TRACE("[NATIVE SD R1 FIX3] RESPONSE_RECOVERED "
                              "cmd=%u rc=%d int=%08x status=%08x\n",
                              op, rc, e, get(h, STATUS));
              return rc;
            }

          errors = e & ERRORS;
          if (!response_has_crc(reply))
            {
              errors &= ~B(6);
            }

          rc = (errors && !(errors & ~(B(8) | B(9) | B(10))) &&
                !(d & DMA_ERRORS))
                   ? -ETIMEDOUT
                   : -EIO;
          goto fail;
        }

      if (h->state == ACCEPTED && (e & CMD_DONE))
        {
          h->state = RESPONSE;
          if (reply != NONE)
            {
              r[0] = get(h, RESP);
            }

          if (reply == R2)
            {
              for (unsigned j = 1; j < 4; j++)
                {
                  r[j] = get(h, RESP + 4 * j);
                }
            }

          /* CMD55 immediately before ACMD41 is special: a memory-only card
           * may report previous-command ILLEGAL_COMMAND or COM_CRC_ERROR
           * (SD Physical Layer 4.10.1, clear condition B). Never use that
           * response as permission to send ACMD41. Retry CMD55 within the
           * existing OCR error budget, requiring a clean APP_CMD response.
           * Do not relax any ordinary R1, data, DMA or transport error.
           */

          if (reply == R1_OCR_APP)
            {
              const uint32_t bad = r[0] & R1_ERRORS;
              const bool idle_unlocked = (r[0] & (B(25) | (15u << 9))) == 0;
              const bool retry_status =
                  bad ? !(bad & ~(B(22) | B(23))) : !(r[0] & B(5));

              PXSD_TRACE("[NATIVE SD R1 FIX5] OCR_CMD55_R1 raw=%08x "
                              "errors=%08x app=%u state=%u\n",
                              r[0], bad, (unsigned)((r[0] >> 5) & 1u),
                              (unsigned)((r[0] >> 9) & 15u));
              if (retry_status && idle_unlocked &&
                  response_error_clean(h, &e, &d) && !(e & ERRORS))
                {
                  h->last_hw_status = e;
                  h->last_dma_status = d;
                  h->state = QUIESCENT;
                  PXSD_TRACE(
                      "[NATIVE SD R1 FIX5] OCR_CMD55_RETRY raw=%08x\n",
                      r[0]);
                  return -EAGAIN;
                }

              if (!idle_unlocked || bad || !(r[0] & B(5)))
                {
                  rc = -EIO;
                  goto fail;
                }
            }

          /* SD Physical Layer 9.10, Block Read. The final user block
           * can cause OUT_OF_RANGE even for a valid CMD18. Accept only
           * the immediate CMD13 with READY_FOR_DATA, TRAN and no other
           * flags. Preserve the raw response for diagnostics.
           */

          rc = response_check(reply, r[0]);
          if (tail_status && op == 13 && reply == R1 && !buf && !n &&
              h->rca && arg == (h->rca << 16) &&
              r[0] == (B(31) | B(11) | B(8)))
            {
              rc = 0;
            }

          if (rc < 0)
            {
              PXSD_TRACE("[NATIVE SD R1 FIX5] CARD_RESPONSE_REJECT cmd=%u "
                         "raw=%08x rc=%d\n",
                         op, r[0], rc);
              goto fail;
            }

          h->state = buf ? DATA : reply == R1B ? BUSY : COMPLETE;
        }

      if (h->state == DATA && (e & DTO) && (d & complete) &&
          (n == block || h->counted || (e & ACD)))
        {
          rc = data_complete(h, buf, n, count, op);
          if (rc < 0)
            {
              goto fail;
            }

          if (rc > 0)
            {
              /* Snapshot both counters before the DMA reset. */

              tail_data = op == 18 && reply == R1 && h->is_sdhc &&
                          block == 512 && n >= 1024 && n % 512 == 0 &&
                          (uint64_t)arg + n / 512 == h->capacity_sectors &&
                          get(h, TCBCNT) == n && get(h, TBBCNT) == n;
              h->state = BUSY;
            }
        }

      if (h->state == BUSY && !(get(h, STATUS) & (B(9) | B(10))))
        {
          h->state = COMPLETE;
        }

      if (h->state == COMPLETE)
        {
          capture(h, &e, &d);
          h->last_hw_status = e;
          h->last_dma_status = d;
          uint32_t late = e & ERRORS;

          if (!response_has_crc(reply))
            {
              late &= ~B(6);
            }

          if (late || (d & DMA_ERRORS))
            {
              rc = -EIO;
              goto fail;
            }

          if (dma_started)
            {
              if ((rc = stop_dma(h)) < 0)
                {
                  goto fail;
                }

              if (!tx && (rc = h->ops.dma_sync_from_device(
                    h->opaque, buf, (n + 63u) & ~63u)) < 0)
                {
                  goto fail;
                }
            }

          if (tx)
            {
              put(h, TMOUT, saved);
            }

          /* Publish only after late errors, stop and cache sync pass. */

          h->tail_complete = tail_data;
          if (out)
            {
              memcpy(out, r, sizeof(r));
            }

          return 0;
        }

      if (h->ops.time_us(h->opaque) - start >= limit)
        {
          break;
        }

      if ((i & 63u) == 0)
        {
          sd_poll_pause(h, &last_pause);
        }

      /* Avoid a delay during ordinary DMA streaming; bounded elapsed time.
       */

      if ((i & 63u) == 0 ||
          (h->state == DATA && (e & DTO) && (d & complete)))
        {
          h->ops.delay_us(h->opaque, 1);
        }
    }

  rc = -ETIMEDOUT;
fail:
  h->failed_state = h->state;
  h->state = ABORTING;
  h->poisoned = true;
  capture(h, &e, &d);
  h->last_hw_status = e;
  h->last_dma_status = d;
  bool early_du = nxt_sd_read_retry_eligible(
      retried,
      op == 17 && issued && dma_started && n == 512 && block == 512,
      h->failed_state == ACCEPTED, e, d, get(h, TCBCNT), get(h, TBBCNT));

  if (dma_started)
    {
      if ((d & B(4)) && h->ops.desc_cpu_view)
        {
          volatile struct pxsd_p4_desc_s *v = desc_view(h);

          fence();
          if (v)
            {
              PXSD_TRACE("[NXT DEV33] SD_DU desc=%08x dbaddr=%08x own=%08x "
                         "len=%08x next=%08x retried=%u\n",
                         (unsigned)(uintptr_t)h->desc, get(h, DBADDR),
                         v[0].ctrl, v[0].bytes, v[0].next,
                         (unsigned)retried);
            }
        }

      PXSD_TRACE("[NATIVE SD R1 FIX6] DMA_FAIL_DETAIL cmd=%u expected=%u "
                 "ciu=%u biu=%u status=%08x idsts=%08x phase=%u rc=%d\n",
                 op, n, get(h, TCBCNT), get(h, TBBCNT), get(h, STATUS),
                 get(h, IDSTS), h->failed_state, rc);
    }

  if (dma_started)
    {
      PXSD_TRACE("[NXT DEV32] SD_ABORT_BEGIN cmd=%u int=%08x dma=%08x\n",
                 op, e, d);
    }

  if (dma_started || h->fault_locked)
    {
      int stop_rc = h->fault_locked ? -EIO : stop_dma(h);

      if (stop_rc < 0)
        {
          h->fault_locked = true;
        }

      if (dma_started)
        {
          PXSD_TRACE("[NXT DEV32] SD_ABORT_END rc=%d fsm=%08x\n", stop_rc,
                     get(h, IDSTS) & DMA_FSM);
        }
    }

  /* Only a zero-progress, early CMD17 DU may re-arm. The original
   * stop_dma fence and all completion checks still apply. CMD13
   * must prove READY/TRAN; no card reset or retry while DATA/busy.
   */

  if (early_du && !h->fault_locked && !(get(h, CMD) & START) &&
      !(get(h, IDSTS) & DMA_FSM) &&
      !(get(h, STATUS) & ((15u << 4) | B(9) | B(10))))
    {
      uint32_t card[4] =
      {
        0
      };

      unsigned int failure = h->failed_state;
      int status_rc;
      bool quiescent;

      h->poisoned = false;
      h->state = QUIESCENT;
      status_rc = pxsd_request(h, 13, h->rca << 16, R1, NULL, 0, 0, card);
      quiescent = !(get(h, CMD) & START) && !(get(h, IDSTS) & DMA_FSM) &&
                  !(get(h, STATUS) & ((15u << 4) | B(9) | B(10)));
      if (!h->poisoned &&
          nxt_sd_read_retry_ready(h->fault_locked, quiescent, status_rc,
                                  card[0]))
        {
          retried = true;
          goto retry_request;
        }

      h->poisoned = true;
      h->failed_state = failure;
      h->last_cmd = op;
      h->last_hw_status = e;
      h->last_dma_status = d;
    }

  if (tx && issued && !h->fault_locked)
    {
      put(h, TMOUT, saved);
    }

  /* For a failed multi-block request, attempt the card-side stop only
   * after DMA quiescence. Preserve the original error for reporting.
   */

  if ((op == 18 || op == 25) && issued && !h->fault_locked &&
      !(e & ACD))
    {
      unsigned failure = h->failed_state;

      h->poisoned = false;
      int abort_rc = pxsd_request(h, 12, 0, R1B, NULL, 0, 0, NULL);

      h->poisoned = true;
      h->failed_state = failure;
      h->last_cmd = op;
      h->last_hw_status = e;
      h->last_dma_status = d;
      PXSD_TRACE("[NATIVE SD R1] CARD_STOP rc=%d\n", abort_rc);
    }

  h->state = h->fault_locked ? FAULT_LOCKED : QUIESCENT;
  PXSD_TRACE("[NATIVE SD R1] REQUEST_FAIL cmd=%u phase=%u rc=%d int=%08x "
             "dma=%08x status=%08x\n",
             op, h->failed_state, rc, e, d, get(h, STATUS));
  return rc;
}

/****************************************************************************
 * Name: pxsd_app
 *
 * Description:
 *   Prefix an application command with CMD55.
 *
 * Input Parameters:
 *   h - Controller state
 *   cmd - Command number
 *   arg - Command argument
 *   type - Expected reply type
 *   data - Data buffer
 *   len - Transfer length in bytes
 *   r - Response words
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO.
 ****************************************************************************/

int pxsd_app(struct pxsd_p4_host_s *h, unsigned cmd, uint32_t arg,
               enum reply type, void *data, unsigned len, uint32_t r[4])
{
  uint32_t a[4];
  enum reply prefix = (cmd == 41 && !h->ocr && !h->rca) ? R1_OCR_APP : R1;
  int rc = pxsd_request(h, 55, h->rca << 16, prefix, NULL, 0, 0, a);

  if (rc < 0)
    {
      return rc;
    }

  if (!(a[0] & B(5)))
    {
      return -EIO;
    }

  return pxsd_request(h, cmd, arg, type, data, len, len, r);
}

/****************************************************************************
 * Name: pxsd_card_ready
 *
 * Description:
 *   Poll card status until the transfer state is available.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -ETIMEDOUT.
 ****************************************************************************/

int pxsd_card_ready(struct pxsd_p4_host_s *h)
{
  uint32_t r[4];
  uint64_t start = h->ops.time_us(h->opaque);

  for (unsigned i = 0; i < 500; i++)
    {
      int rc = pxsd_request(h, 13, h->rca << 16, R1, NULL, 0, 0, r);

      if (rc < 0)
        {
          return rc;
        }

      if (r[0] & B(25))
        {
          return -EACCES;
        }

      if ((r[0] & B(8)) && ((r[0] >> 9) & 15u) == 4)
        {
          return 0;
        }

      if (h->ops.time_us(h->opaque) - start >= 5000000u)
        {
          break;
        }

      h->ops.delay_us(h->opaque, 10000);
    }

  return -ETIMEDOUT;
}

/* CSD is returned as four words, least significant word first.
 * Derive addressing exclusively from mutually consistent OCR and CSD.
 */

/****************************************************************************
 * Name: pxsd_card_capacity
 *
 * Description:
 *   Decode CSD capacity and update the host sector count.
 *
 * Input Parameters:
 *   h - Controller state
 *   r - Response words
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO, -ENOTSUP.
 ****************************************************************************/

int pxsd_card_capacity(struct pxsd_p4_host_s *h, const uint32_t r[4])
{
  unsigned version = r[3] >> 30;
  uint64_t sectors;

  if (h->is_sdhc)
    {
      if (version != 1)
        {
          return -ENOTSUP;
        }

      sectors =
          ((((uint64_t)(r[2] & 63u) << 16) | (r[1] >> 16)) + 1) * 1024;
    }
  else
    {
      if (version != 0)
        {
          return -ENOTSUP;
        }

      unsigned block_exp = (r[2] >> 16) & 15u;
      unsigned size = ((r[2] & 1023u) << 2) | (r[1] >> 30);
      unsigned mult = (r[1] >> 15) & 7u;

      if (block_exp < 9 || block_exp > 11)
        {
          return -ENOTSUP;
        }

      uint64_t bytes = ((uint64_t)size + 1) << (block_exp + mult + 2);

      /* Byte-addressed commands have only a 32-bit argument. */

      if (bytes > UINT64_C(0x100000000))
        {
          return -ENOTSUP;
        }

      sectors = bytes / 512;
    }

  if (!sectors)
    {
      return -EIO;
    }

  h->capacity_sectors = sectors;

  /* CSD CCC bit4 (CSD bit88), permanent/temp WP bits13/12. */

  h->memory_write_supported = !!(r[2] & B(24)) && !(r[0] & (B(13) | B(12)));
  return 0;
}

/****************************************************************************
 * Name: read_arg
 *
 * Description:
 *   Convert a sector number to the addressing mode of this card.
 *
 * Input Parameters:
 *   h - Controller state
 *   lba - First logical sector
 *   arg - Card address output
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL.
 ****************************************************************************/

static int read_arg(const struct pxsd_p4_host_s *h, uint32_t lba,
                    uint32_t *arg)
{
  uint64_t address = h->is_sdhc ? lba : (uint64_t)lba * 512;

  if (address > UINT32_MAX)
    {
      return -EINVAL;
    }

  *arg = (uint32_t)address;
  return 0;
}

/* CSD TRAN_SPEED (bits 103:96): only default-speed operation is used. */

/****************************************************************************
 * Name: pxsd_csd_speed_khz
 *
 * Description:
 *   Decode the transfer rate field in the CSD.
 *
 * Input Parameters:
 *   csd_hi - High word of the CSD
 *
 * Returned Value:
 *   Rate in kHz or zero for an unsupported encoding.
 ****************************************************************************/

unsigned pxsd_csd_speed_khz(uint32_t csd_hi)
{
  static const unsigned mul10[] =
  {
    0,  10, 12, 13, 15, 20, 25, 30,
                                    35, 40, 45, 50, 55, 60, 70, 80
  };

  static const unsigned unit_khz[] =
  {
    100, 1000, 10000, 100000
  };

  unsigned x = csd_hi & 255u;
  unsigned unit = x & 7u;

  if ((x & 128u) || unit >= 4)
    {
      return 0;
    }

  return unit_khz[unit] * mul10[(x >> 3) & 15u] / 10u;
}

/****************************************************************************
 * Name: pxsd_p4_host_start
 *
 * Description:
 *   Initialize platform resources at identification speed.
 *
 * Input Parameters:
 *   h - Controller state
 *   o - Host callbacks
 *   arg - Platform context
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL, -ENOMEM.
 ****************************************************************************/

int pxsd_p4_host_start(struct pxsd_p4_host_s *h,
                       const struct pxsd_p4_platform_s *o, void *arg)
{
  if (!h || !o || !o->configure_slot0 || !o->prepare_p4_slot0 ||
      !o->reg_read || !o->reg_write || !o->time_us || !o->delay_us ||
      !o->set_root_divider || !o->connect_dat3_native || !o->dma_alloc ||
      !o->dma_free || !o->dma_capable || !o->dma_sync_for_device ||
      !o->dma_sync_from_device || !o->lock || !o->unlock)
    {
      return -EINVAL;
    }

  memset(h, 0, sizeof(*h));
  h->ops = *o;
  h->opaque = arg;
  int rc = o->prepare_p4_slot0(arg);

  if (rc < 0)
    {
      return rc;
    }

  h->active = true;
  if ((rc = reset_host(h)) < 0)
    {
      goto fail;
    }

  if ((rc = o->configure_slot0(arg)) < 0)
    {
      goto fail;
    }

  h->desc = o->dma_alloc(arg, 64, 128);
  h->scr_dma = o->dma_alloc(arg, 64, 64);
  if (!h->desc || !h->scr_dma)
    {
      rc = -ENOMEM;
      goto fail;
    }

  rc = desc_probe(h);
  if (rc < 0)
    {
      goto fail;
    }

  rc = pxsd_p4_clock(h, 400);
  if (rc == 0)
    {
      return 0;
    }

fail:
  PXSD_TRACE("[NATIVE SD R1] ENUM_FAIL rc=%d cmd=%u int=%08x\n", rc,
             h->last_cmd, h->last_hw_status);
  pxsd_p4_host_release(h);
  return rc;
}

/****************************************************************************
 * Name: pxsd_p4_host_release
 *
 * Description:
 *   Release resources after stopping controller activity.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

void pxsd_p4_host_release(struct pxsd_p4_host_s *h)
{
  if (!h)
    {
      return;
    }

#ifdef CONFIG_ESP32P4_TAB5_HOSTED
  /* The shared host cannot be released by one consumer. */

  if (h->shared_live)
    {
      return;
    }

#endif
  if (h->active)
    {
      if (stop_dma(h) < 0)
        {
          return;
        }

      /* Reset CIU before pin handoff, including failed commands. */

      ctrl_update(h, 7, B(4) | B(5) | B(25));
      if (zero(h, CTRL, 7, RESET_US) < 0)
        {
          h->fault_locked = true;
          return;
        }

      put(h, CLKENA, 0);
      if (clock_latch(h) < 0)
        {
          h->fault_locked = true;
          return;
        }
    }

  h->fault_locked = false;
  if (h->desc)
    {
      h->ops.dma_free(h->opaque, h->desc);
    }

  if (h->scr_dma)
    {
      h->ops.dma_free(h->opaque, h->scr_dma);
    }

  memset(h, 0, sizeof(*h));
}

/****************************************************************************
 * Name: pxsd_p4_card_width
 *
 * Description:
 *   Ask the card to select four-bit mode.
 *
 * Input Parameters:
 *   arg - Callback context
 *   width - Bus width in bits
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL.
 ****************************************************************************/

int pxsd_p4_card_width(void *arg, unsigned width)
{
  struct pxsd_p4_host_s *h = arg;

  return width == 4 && h->one_bit_ready && h->supports4
             ? pxsd_app(h, 6, 2, R1, NULL, 0, NULL)
             : -EINVAL;
}

/****************************************************************************
 * Name: pxsd_p4_host_width
 *
 * Description:
 *   Set the controller width and confirm card readiness.
 *
 * Input Parameters:
 *   arg - Callback context
 *   width - Bus width in bits
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL.
 ****************************************************************************/

int pxsd_p4_host_width(void *arg, unsigned width)
{
  struct pxsd_p4_host_s *h = arg;

#ifdef CONFIG_ESP32P4_TAB5_HOSTED
  if ((width != 1 && width != 4) || h->poisoned || h->shared_live)
#else
  if ((width != 1 && width != 4) || h->poisoned)
#endif
    {
      return -EINVAL;
    }

  put(h, CTYPE, width == 4 ? 1 : 0);
  int rc = h->ops.connect_dat3_native(h->opaque);

  if (rc < 0)
    {
      h->poisoned = true;
      return rc;
    }

  /* ACMD13 is a 64-byte data read, distinct from ordinary CMD13.
   * Reuse the SCR cache line; original SCR was saved before the switch.
   */

  rc = pxsd_app(h, 13, 0, R1, h->scr_dma, 64, NULL);
  if (rc < 0)
    {
      h->poisoned = true;
      return rc;
    }

  memcpy(h->ssr, h->scr_dma, 64);
  PXSD_TRACE("[NATIVE SD R1 FIX3] SSR_PASS bytes=64\n");
  return pxsd_card_ready(h);
}

/****************************************************************************
 * Name: pxsd_p4_read_dma
 *
 * Description:
 *   Read sectors via the slot 0 DMA engine.
 *
 * Input Parameters:
 *   arg - Callback context
 *   lba - First logical sector
 *   sectors - Number of sectors
 *   buf - Transfer buffer
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL.
 ****************************************************************************/

int pxsd_p4_read_dma(void *arg, uint32_t lba, unsigned sectors, void *buf)
{
  struct pxsd_p4_host_s *h = arg;

  if (!h || !h->one_bit_ready || !h->active || h->poisoned || !buf ||
      !sectors || sectors > 16 ||
      (uint64_t)lba + sectors > h->capacity_sectors)
    {
      return -EINVAL;
    }

  uint32_t addr;
  int rc = read_arg(h, lba, &addr);

  if (rc < 0)
    {
      return rc;
    }

  rc = pxsd_request(h, sectors > 1 ? 18 : 17, addr, R1, buf, sectors * 512,
                    512, NULL);
  if (rc == 0)
    {
      rc = pxsd_card_ready(h);
    }

  if (rc < 0)
    {
      h->poisoned = true;
    }

  return rc;
}

/****************************************************************************
 * Name: pxsd_p4_dma_invalidate
 *
 * Description:
 *   Synchronize received data for CPU access.
 *
 * Input Parameters:
 *   arg - Callback context
 *   p - DMA buffer
 *   n - Buffer length in bytes
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure.
 ****************************************************************************/

int pxsd_p4_dma_invalidate(void *arg, void *p, size_t n)
{
  struct pxsd_p4_host_s *h = arg;

  return h->ops.dma_sync_from_device(h->opaque, p, n);
}

/****************************************************************************
 * Name: pxsd_p4_lock
 *
 * Description:
 *   Acquire the shared controller mutex.
 *
 * Input Parameters:
 *   arg - Callback context
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure.
 ****************************************************************************/

#ifdef CONFIG_ESP32P4_TAB5_HOSTED
/* Shared arbitration: both clients use the same platform mutex. The
 * clock profile is pinned after slot 1 setup; only its own width bits may
 * be changed explicitly. All accesses below are in thread context.
 * DAT0 reflects the selected card and is not a generic idle predicate.
 * Actual data commands retain their existing strict completion checks.
 */

static const unsigned g_share_regs[] =
{
  CLKENA, CLKDIV, CLKSRC, CTYPE,
  TMOUT,  RST_N,  INTMASK
};

static bool share_wait_idle(struct pxsd_p4_host_s *h)
{
  uint64_t start = h->ops.time_us(h->opaque);

  for (unsigned i = 0; i < 10000; i++)
    {
      if (!(get(h, CMD) & START) &&
          !(get(h, STATUS) & ((15u << 4) | B(10) | (0x1fffu << 17))) &&
          !(get(h, IDSTS) & DMA_FSM) && !(get(h, CTRL) & (7u | B(25))) &&
          !(get(h, BMOD) & B(7)))
        {
          return true;
        }

      if (h->ops.time_us(h->opaque) - start >= 10000u)
        {
          break;
        }

      h->ops.delay_us(h->opaque, 1);
    }

  return false;
}

static bool share_profile_ok(struct pxsd_p4_host_s *h)
{
  for (unsigned i = 0; i < sizeof(g_share_regs) / sizeof(g_share_regs[0]);
       i++)
    {
      if (get(h, g_share_regs[i]) != h->shared_profile[i])
        {
          return false;
        }
    }

  return true;
}

static int share_fault(struct pxsd_p4_host_s *h, const char *reason)
{
  if (!h->fault_locked)
    {
      syslog(LOG_ERR, "SDMMC stopped (%s), reset host\n", reason);
    }

  h->poisoned = true;
  h->fault_locked = true;
  h->state = FAULT_LOCKED;
  return -EIO;
}

int pxsd_p4_claim(struct pxsd_p4_host_s *h, enum pxsd_owner_e owner)
{
  int rc;

  if (!h || (owner != PXSD_OWNER_SD && owner != PXSD_OWNER_C6))
    {
      return -EINVAL;
    }

  rc = h->ops.lock(h->opaque);
  if (rc < 0)
    {
      return rc;
    }

  if (h->owner != PXSD_OWNER_NONE ||
      (h->shared_live && (h->fault_locked ||
                          !share_profile_ok(h) || !share_wait_idle(h))))
    {
      rc = share_fault(h, h->fault_locked ? "stopped" :
                       h->owner != PXSD_OWNER_NONE ? "owner" :
                       !share_profile_ok(h) ? "claim profile" :
                       "claim busy");
      h->ops.unlock(h->opaque);
      return rc;
    }

  /* A failed card does not invalidate a quiescent shared controller. */

  if (owner == PXSD_OWNER_SD && h->poisoned)
    {
      h->ops.unlock(h->opaque);
      return -EIO;
    }

  if (owner == PXSD_OWNER_C6 &&
      (!h->active || (!h->shared_live && h->poisoned) || h->fault_locked))
    {
      h->ops.unlock(h->opaque);
      return -ENODEV;
    }

  h->owner = owner;
  return 0;
}

int pxsd_p4_retire(struct pxsd_p4_host_s *h, enum pxsd_owner_e owner)
{
  int rc = 0;

  if (!h || h->owner != owner || owner == PXSD_OWNER_NONE)
    {
      return -EPERM;
    }

  if (h->shared_live && (h->fault_locked ||
                         !share_wait_idle(h) || !share_profile_ok(h)))
    {
      rc = share_fault(h, h->fault_locked ? "stopped" :
                       !share_profile_ok(h) ? "release profile" :
                       "release busy");
    }

  if (owner == PXSD_OWNER_SD && h->poisoned)
    {
      rc = -EIO;
    }

  h->owner = PXSD_OWNER_NONE;
  h->ops.unlock(h->opaque);
  return rc;
}

int pxsd_p4_share_enable(struct pxsd_p4_host_s *h)
{
  if (!h || h->owner != PXSD_OWNER_C6 || h->shared_live || h->poisoned ||
      h->fault_locked)
    {
      return -EPERM;
    }

  if (!share_wait_idle(h) || (get(h, CLKENA) & 3u) != 3u ||
      (get(h, CLKDIV) & 65535u) != 0x3201u ||
      (get(h, CLKSRC) & 15u) != 4u || (get(h, RST_N) & 3u) != 3u ||
      get(h, INTMASK) != 0)
    {
      return share_fault(h, "enable");
    }

  for (unsigned i = 0; i < sizeof(g_share_regs) / sizeof(g_share_regs[0]);
       i++)
    {
      h->shared_profile[i] = get(h, g_share_regs[i]);
    }

  h->shared_live = true;
  return 0;
}

int pxsd_p4_share_width(struct pxsd_p4_host_s *h, unsigned width)
{
  if (!h || h->owner != PXSD_OWNER_C6 || !h->shared_live)
    {
      return -EPERM;
    }

  if (width != 1 && width != 4)
    {
      return -EINVAL;
    }

  if (!share_profile_ok(h) || !share_wait_idle(h))
    {
      return share_fault(h, "width idle");
    }

  uint32_t type =
      (h->shared_profile[3] & ~(B(1) | B(17))) | (width == 4 ? B(1) : 0);

  put(h, CTYPE, type);
  h->shared_profile[3] = type;
  return share_profile_ok(h) ? 0 : share_fault(h, "width readback");
}

int pxsd_p4_lock(void *arg)
{
  return pxsd_p4_claim(arg, PXSD_OWNER_SD);
}

void pxsd_p4_unlock(void *arg)
{
  /* Legacy transport callback is void. A failed retirement permanently
   * blocks later operations; the standard SDIO path propagates the error.
   */

  (void)pxsd_p4_retire(arg, PXSD_OWNER_SD);
}
#else
int pxsd_p4_lock(void *arg)
{
  struct pxsd_p4_host_s *h = arg;

  return h->ops.lock(h->opaque);
}

/****************************************************************************
 * Name: pxsd_p4_unlock
 *
 * Description:
 *   Release the shared controller mutex.
 *
 * Input Parameters:
 *   arg - Callback context
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

void pxsd_p4_unlock(void *arg)
{
  struct pxsd_p4_host_s *h = arg;

  h->ops.unlock(h->opaque);
}

#endif
/****************************************************************************
 * Name: pxsd_p4_dma_alloc
 *
 * Description:
 *   Reserve a platform DMA buffer.
 *
 * Input Parameters:
 *   arg - Callback context
 *   a - Required alignment
 *   n - Buffer length in bytes
 *
 * Returned Value:
 *   Buffer address on success or NULL on failure.
 ****************************************************************************/

void *pxsd_p4_dma_alloc(void *arg, size_t a, size_t n)
{
  struct pxsd_p4_host_s *h = arg;

  return h->ops.dma_alloc(h->opaque, a, n);
}

/****************************************************************************
 * Name: pxsd_p4_dma_free
 *
 * Description:
 *   Return the DMA buffer to the platform.
 *
 * Input Parameters:
 *   arg - Callback context
 *   p - DMA buffer
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

void pxsd_p4_dma_free(void *arg, void *p)
{
  struct pxsd_p4_host_s *h = arg;

  if (!h->fault_locked)
    {
      h->ops.dma_free(h->opaque, p);
    }
}

/****************************************************************************
 * Name: pxsd_p4_dma_capable
 *
 * Description:
 *   Check the platform DMA address and alignment constraints.
 *
 * Input Parameters:
 *   arg - Callback context
 *   p - DMA buffer
 *   n - Buffer length in bytes
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

bool pxsd_p4_dma_capable(void *arg, const void *p, size_t n)
{
  struct pxsd_p4_host_s *h = arg;

  return h->ops.dma_capable(h->opaque, p, n);
}

/****************************************************************************
 * Name: pxsd_p4_fill_transfer_ops
 *
 * Description:
 *   Populate the transport callback table.
 *
 * Input Parameters:
 *   o - Host callbacks
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

void pxsd_p4_fill_transfer_ops(struct pxsd_host_ops_s *o)
{
  *o = (struct pxsd_host_ops_s)
  {
    .dma_alloc = pxsd_p4_dma_alloc,
    .dma_free = pxsd_p4_dma_free,
    .dma_capable = pxsd_p4_dma_capable,
    .invalidate_after_read =
                                     pxsd_p4_dma_invalidate,
    .read_sectors_dma = pxsd_p4_read_dma,
    .write_sectors_dma = NULL,
    .sync_write = NULL,
    .set_card_bus_width = pxsd_p4_card_width,
    .set_host_bus_width = pxsd_p4_host_width,
    .set_card_clock_khz = pxsd_p4_clock,
    .lock = pxsd_p4_lock,
    .unlock = pxsd_p4_unlock
  };
}

#ifdef CONFIG_ESP32P4_TAB5_HOSTED
/****************************************************************************
 * Name: slot1_response_error_clean
 *
 * Description:
 *   Check recovery eligibility after a slot 1 response error.
 *
 * Input Parameters:
 *   h - Controller state
 *   e - Controller event bits
 *   d - IDMAC event bits
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

static bool slot1_response_error_clean(struct pxsd_p4_host_s *h, uint32_t *e,
                           uint32_t *d)
{
  uint64_t start = h->ops.time_us(h->opaque);

  for (unsigned i = 0; i < 10000u; i++)
    {
      capture(h, e, d);
      if ((*e & ERRORS) & ~(B(8) | B(6) | B(1)))
        {
          return false;
        }

      if (*d || (*e & (DTO | ACD)))
        {
          return false;
        }

      if ((*e & CMD_DONE) && !(get(h, CMD) & START) &&
          !(get(h, STATUS) & ((15u << 4) | B(10))))
        {
          capture(h, e, d);
          return !((*e & ERRORS) & ~(B(8) | B(6) | B(1))) && !*d &&
                 !(*e & (DTO | ACD));
        }

      if (h->ops.time_us(h->opaque) - start >= 10000u)
        {
          break;
        }

      h->ops.delay_us(h->opaque, 1);
    }

  return false;
}

/****************************************************************************
 * Name: request_slot
 *
 * Description:
 *   Execute a command on the specified slot under the host lock.
 *
 * Input Parameters:
 *   h - Controller state
 *   op - Command index
 *   arg - Command argument
 *   reply - Expected response type
 *   buf - Transfer buffer
 *   n - Buffer length in bytes
 *   block - Block size in bytes
 *   out - Response words
 *   slot - SD host slot
 *   write - Transfer direction
 *   limit - Command deadline bound
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EAGAIN, -EILSEQ, -EIO, -ENODEV, -ETIMEDOUT.
 ****************************************************************************/

static int request_slot(struct pxsd_p4_host_s *h, unsigned op, uint32_t arg,
             enum reply reply, void *buf, unsigned n, unsigned block,
             uint32_t out[4], unsigned slot, bool write, unsigned limit)
{
  uint32_t e = 0;
  uint32_t d = 0;
  uint32_t r[4] =
  {
    0
  };

  uint32_t flags = op | HOLD | START | (slot << 16);
  unsigned count = 0;
  bool dma_started = false;

  int rc;

  if (h->poisoned || h->fault_locked)
    {
      return -EIO;
    }

  h->last_cmd = op;
  h->state = IDLE;
  h->last_hw_status = h->last_dma_status = 0;
  if (get(h, CDETECT) & B(slot))
    {
      return -ENODEV;
    }

  if ((rc = zero(h, CMD, START, LIMIT_US)) < 0)
    {
      goto fail;
    }

  discard_old(h);
  h->state = ARMED;
  if (op == 0)
    {
      flags |= B(15);
    }
  else if (op == 12)
    {
      flags |= B(14);
    }
  else
    {
      flags |= WAIT;
    }

  if (reply != NONE)
    {
      flags |= B(6);
    }

  if (response_has_crc(reply))
    {
      flags |= B(8);
    }

  if (reply == R2)
    {
      flags |= B(7);
    }

  if (buf)
    {
      rc = arm_dma(h, buf, n, block, &count);
      if (rc < 0)
        {
          goto fail;
        }

      dma_started = true;
      flags |= B(9);
      if (write)
        {
          flags |= B(10);
        }

      if (!slot && n > block)
        {
          flags |= B(12);
        }
    }

  put(h, ARG, arg);
  put(h, CMD, flags);

  uint64_t start = h->ops.time_us(h->opaque);

  uint64_t last_pause = start;

  for (unsigned i = 0; i < limit; i++)
    {
      capture(h, &e, &d);
      h->last_hw_status = e;
      h->last_dma_status = d;
      if (h->state == ARMED && !(get(h, CMD) & START))
        {
          h->state = ACCEPTED;
        }

      uint32_t errors = e & ERRORS;

      if (!response_has_crc(reply))
        {
          errors &= ~B(6);
        }

      if (errors || (d & DMA_ERRORS))
        {
          if (reply != NONE && !buf && !dma_started &&
              h->state == ACCEPTED && errors &&
              !(errors & ~(B(8) | B(6) | B(1))) && !d &&
              slot1_response_error_clean(h, &e, &d))
            {
              h->last_hw_status = e;
              h->last_dma_status = d;
              h->state = QUIESCENT;
              errors = e & ERRORS;
              if (!response_has_crc(reply))
                {
                  errors &= ~B(6);
                }

              /* Never present an invalid/stale response to protocol
               * callers.
               */

              rc = errors == B(8)   ? -ETIMEDOUT
                   : errors == B(6) ? -EILSEQ
                                    : -EIO;
              PXSD_TRACE("[NATIVE SD R1 FIX3] RESPONSE_RECOVERED "
                         "cmd=%u rc=%d int=%08x status=%08x\n",
                         op, rc, e, get(h, STATUS));
              return rc;
            }

          errors = e & ERRORS;
          if (!response_has_crc(reply))
            {
              errors &= ~B(6);
            }

          rc = (errors && !(errors & ~(B(8) | B(9) | B(10))) &&
                !(d & DMA_ERRORS))
                   ? -ETIMEDOUT
                   : -EIO;
          goto fail;
        }

      if (h->state == ACCEPTED && (e & CMD_DONE))
        {
          h->state = RESPONSE;
          if (reply != NONE)
            {
              r[0] = get(h, RESP);
            }

          if ((rc = response_check(reply, r[0])) < 0)
            {
              PXSD_TRACE("[NATIVE SD R1 FIX5] CARD_RESPONSE_REJECT cmd=%u "
                         "raw=%08x rc=%d\n",
                         op, r[0], rc);
              goto fail;
            }

          h->state = buf ? DATA : reply == R1B ? BUSY : COMPLETE;
        }

      if (h->state == DATA && (e & DTO) && (d & B(write ? 0 : 1)) &&
          (slot || n == block || (e & ACD)))
        {
          rc = data_complete(h, buf, n, count, op);
          if (rc < 0)
            {
              goto fail;
            }

          if (rc > 0)
            {
              h->state = BUSY;
            }
        }

      if (h->state == BUSY && !(get(h, STATUS) & (B(9) | B(10))))
        {
          h->state = COMPLETE;
        }

      if (h->state == COMPLETE)
        {
          capture(h, &e, &d);
          h->last_hw_status = e;
          h->last_dma_status = d;
          uint32_t late = e & ERRORS;

          if (!response_has_crc(reply))
            {
              late &= ~B(6);
            }

          if (late || (d & DMA_ERRORS))
            {
              rc = -EIO;
              goto fail;
            }

          if (dma_started)
            {
              if ((rc = stop_dma(h)) < 0)
                {
                  goto fail;
                }

              if (!write && (rc = h->ops.dma_sync_from_device(
                                 h->opaque, buf, (n + 63u) & ~63u)) < 0)
                {
                  goto fail;
                }
            }

          if (out)
            {
              memcpy(out, r, sizeof(r));
            }

          return 0;
        }

      if (h->ops.time_us(h->opaque) - start >= limit)
        {
          break;
        }

      /* Avoid a delay during ordinary DMA streaming; bounded elapsed time.
       */

      if ((i & 63u) == 0 ||
          (h->state == DATA && (e & DTO) && (d & B(write ? 0 : 1))))
        {
          sd_poll_pause(h, &last_pause);
          h->ops.delay_us(h->opaque, 1);
        }
    }

  rc = -ETIMEDOUT;
fail:
  h->failed_state = h->state;
  h->state = ABORTING;
  h->poisoned = true;
  capture(h, &e, &d);
  h->last_hw_status = e;
  h->last_dma_status = d;
  if (dma_started)
    {
      PXSD_TRACE("[NATIVE SD R1 FIX6] DMA_FAIL_DETAIL cmd=%u expected=%u "
                 "ciu=%u biu=%u status=%08x idsts=%08x phase=%u rc=%d\n",
                 op, n, get(h, TCBCNT), get(h, TBBCNT), get(h, STATUS),
                 get(h, IDSTS), h->failed_state, rc);
    }

  if (dma_started || h->fault_locked)
    {
      if (stop_dma(h) < 0)
        {
          h->fault_locked = true;
        }
    }

  h->state = h->fault_locked ? FAULT_LOCKED : QUIESCENT;
  PXSD_TRACE("[NATIVE SD R1] REQUEST_FAIL cmd=%u phase=%u rc=%d int=%08x "
             "dma=%08x status=%08x\n",
             op, h->failed_state, rc, e, d, get(h, STATUS));
  return rc;
}

/* Slot1 is a borrower of the live Slot0 owner. The caller
 * must hold the host mutex. The bounce buffer is slot-local. Board
 * pin/aux routing is a separate prerequisite. No controller reset here.
 */

/****************************************************************************
 * Name: slot1_latch
 *
 * Description:
 *   Commit the slot 1 clock settings.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO, -ETIMEDOUT.
 ****************************************************************************/

static int slot1_latch(struct pxsd_p4_host_s *h)
{
  if (zero(h, CMD, START, RESET_US) < 0)
    {
      return -ETIMEDOUT;
    }

  discard_old(h);
  put(h, ARG, 0);
  put(h, CMD, START | HOLD | WAIT | UPDATE | B(16));
  int rc = zero(h, CMD, START, RESET_US);
  uint32_t e = 0;
  uint32_t d = 0;

  capture(h, &e, &d);
  if (rc < 0 || (e & ERRORS) || (d & DMA_ERRORS))
    {
      PXSD_TRACE("[SDIO] SLOT1_CLOCK_FAIL rc=%d int=%08x dma=%08x "
                 "clk=%08x src=%08x div=%08x\n",
                 rc, (unsigned)e, (unsigned)d, (unsigned)get(h, CLKENA),
                 (unsigned)get(h, CLKSRC), (unsigned)get(h, CLKDIV));
      return rc < 0 ? rc : -EIO;
    }

  return 0;
}

/****************************************************************************
 * Name: shared_idle
 *
 * Description:
 *   Test the shared command and data paths for idle status.
 *
 * Input Parameters:
 *   h - Controller state
 *   need_dat0 - Require DAT0 to be released
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

static bool shared_idle(struct pxsd_p4_host_s *h, bool need_dat0)
{
  uint32_t busy = (15u << 4) | B(10) | (0x1fffu << 17);

  if (need_dat0)
    {
      busy |= B(9);
    }

  return !(get(h, CMD) & START) && !(get(h, STATUS) & busy) &&
         !(get(h, IDSTS) & DMA_FSM) && !(get(h, CTRL) & (7u | B(25))) &&
         !(get(h, BMOD) & B(7));
}

/****************************************************************************
 * Name: shared_wait_idle
 *
 * Description:
 *   Wait for the shared controller to become idle.
 *
 * Input Parameters:
 *   h - Controller state
 *   need_dat0 - Require DAT0 to be released
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

static bool shared_wait_idle(struct pxsd_p4_host_s *h, bool need_dat0)
{
  uint64_t start = h->ops.time_us(h->opaque);

  for (unsigned i = 0; i < 10000u; i++)
    {
      if (shared_idle(h, need_dat0))
        {
          return true;
        }

      if (h->ops.time_us(h->opaque) - start >= 10000u)
        {
          break;
        }

      h->ops.delay_us(h->opaque, 1);
    }

  return false;
}

/****************************************************************************
 * Name: pxsd_p4_slot1_prepare_locked
 *
 * Description:
 *   Prepare the companion slot with the controller lock held.
 *
 * Input Parameters:
 *   h - Controller state
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EBUSY, -EIO, -ENODEV, -ENOTSUP.
 ****************************************************************************/

int pxsd_p4_slot1_prepare_locked(struct pxsd_p4_host_s *h)
{
  if (!h || !h->active || h->poisoned || h->fault_locked ||
      h->owner != PXSD_OWNER_C6 || h->shared_live)
    {
      return -ENODEV;
    }

  if (!shared_wait_idle(h, false))
    {
      return -EBUSY;
    }

  if (!(get(h, CLKENA) & B(0)) || (get(h, CLKENA) & B(1)) ||
      (get(h, CLKDIV) & 255u) != 1u || (get(h, CLKSRC) & 3u) ||
      !h->one_bit_ready || !h->desc)
    {
      return -EBUSY;
    }

  uint32_t en = get(h, CLKENA);
  uint32_t src = get(h, CLKSRC);
  uint32_t div = get(h, CLKDIV);
  uint32_t type = get(h, CTYPE);
  uint32_t rst = get(h, RST_N);

  put(h, CLKENA, en & ~(B(1) | B(17)));
  if (slot1_latch(h) < 0)
    {
      goto fault;
    }

  put(h, CLKDIV, (div & ~(255u << 8)) | (50u << 8));
  put(h, CLKSRC, (src & ~(3u << 2)) | (1u << 2));
  put(h, CTYPE, type & ~(B(1) | B(17)));
  put(h, RST_N, rst | B(1));
  if (slot1_latch(h) < 0)
    {
      goto fault;
    }

  put(h, CLKENA, en | B(1) | B(17));
  if (slot1_latch(h) < 0)
    {
      goto fault;
    }

  if ((get(h, CLKENA) & (B(0) | B(1) | B(16) | B(17))) !=
          ((en | B(1) | B(17)) & (B(0) | B(1) | B(16) | B(17))) ||
      (get(h, CLKDIV) & 0xffffu) != ((div & 255u) | (50u << 8)) ||
      (get(h, CLKSRC) & 15u) != ((src & 3u) | 4u))
    {
      goto fault;
    }

  return pxsd_p4_share_enable(h);
fault:

  /* Unknown clock state: do not silently return the bus to filesystem. */

  return share_fault(h, "slot 1 clock setup");
}

int pxsd_p4_c6_rate(struct pxsd_p4_host_s *h, bool fast)
{
  uint32_t div;
  uint32_t en;
  int ret = pxsd_p4_claim(h, PXSD_OWNER_C6);

  if (ret < 0)
    {
      return ret;
    }

  if (!h->shared_live || !shared_wait_idle(h, false))
    {
      ret = -EBUSY;
      goto out;
    }

  en = get(h, CLKENA);
  div = get(h, CLKDIV);
  if ((div & 255u) != 1u || (get(h, CLKSRC) & 15u) != 4u ||
      (fast && !(get(h, CTYPE) & B(1))))
    {
      ret = -EIO;
      goto out;
    }

  div = (div & ~(255u << 8)) | (fast ? 0u : (50u << 8));
  if (div == get(h, CLKDIV))
    {
      goto out;
    }

  /* Only gate slot 1. Do not touch the parent or slot 0 here. */

  put(h, CLKENA, en & ~(B(1) | B(17)));
  if (slot1_latch(h) < 0)
    {
      goto fault;
    }

  put(h, CLKDIV, div);
  if (slot1_latch(h) < 0)
    {
      goto fault;
    }

  put(h, CLKENA, en);
  if (slot1_latch(h) < 0 || get(h, CLKDIV) != div ||
      get(h, CLKENA) != en)
    {
      goto fault;
    }

  h->shared_profile[1] = div;
  goto out;

fault:
  ret = share_fault(h, "clock switch");

out:
  {
    int retired = pxsd_p4_retire(h, PXSD_OWNER_C6);

    return ret < 0 ? ret : retired;
  }
}

static int slot1_exec(struct pxsd_p4_host_s *h, unsigned op, uint32_t arg,
           unsigned bits, bool crc, bool write, void *buf, size_t n,
           uint32_t *response, unsigned timeout_ms)
{
  if (!h || !h->active || h->fault_locked)
    {
      return -ENODEV;
    }

  if (!shared_wait_idle(h, op == 53) || !(get(h, CLKENA) & B(1)))
    {
      return -EBUSY;
    }

  if (!timeout_ms || timeout_ms > 2000)
    {
      return -EINVAL;
    }

  enum reply reply;

  switch (op)
    {
      case 0:
        reply = NONE;
        break;
      case 5:
        reply = R4;
        break;
      case 3:
        reply = R6;
        break;
      case 7:
        reply = R1;
        break;
      case 52:
      case 53:
        reply = R5;
        break;
      default:
        return -EINVAL;
    }

  if (bits != (op == 0 ? 0u : 48u) || crc != response_has_crc(reply))
    {
      return -EINVAL;
    }

  if (op == 53)
    {
      if (!buf || !n || n > 4096 || !(arg & B(26)) ||
          ((arg >> 28) & 7u) != 1 ||
          ((arg & B(27)) ? (n % 512 || (arg & 511u) != n / 512)
                         : (write || n != 64 || (arg & 511u) != 64 ||
                            ((arg >> 9) & 0x1ffffu) != 0x40)) ||
          write != !!(arg & B(31)))
        {
          return -EINVAL;
        }
    }
  else if (buf || n || (op != 52 && write) ||
           (op == 52 && write != !!(arg & B(31))))
    {
      return -EINVAL;
    }

  /* CMD52 writes a CCCR/FBR byte, not a DMA write. CMD53 only Slot1.
   * Keep separate software request state; share the sole descriptor pool.
   */

  struct pxsd_p4_host_s temp = *h;
  uint32_t r[4] =
  {
    0
  };

  uint32_t old_timeout = get(h, TMOUT);

  /* Only the private slot 1 request may ignore slot 0 card failure. */

  temp.poisoned = false;

  /* The hardware data timer has only 24 bits. */

  bool fast = (get(h, CLKDIV) & 0xff00u) == 0;
  uint32_t cycles = (fast ? 40000u : 400u) * timeout_ms;

  if (cycles > 0xffffffu)
    {
      cycles = 0xffffffu;
    }

  if (op == 53 && !fast)
    {
      return -EPERM;
    }

  put(h, TMOUT, (cycles << 8) | 255u);
  int rc = request_slot(&temp, op, arg, reply, buf, n,
                        n == 64 ? 64 : (n ? 512 : 0), r, 1,
                        op == 53 && write, timeout_ms * 1000u);

  /* DAT0 belongs to the selected card. Check it before CMD53 and
   * during write completion, but only require controller and DMA
   * quiescence to return ownership after a failed transfer.
   */

  if (temp.fault_locked || !shared_wait_idle(h, false))
    {
      share_fault(h, temp.fault_locked ? "slot 1 DMA stop" :
                                        "slot 1 busy");
      return rc < 0 ? rc : -EIO;
    }

  put(h, TMOUT, old_timeout);

  /* An ordinary C6 protocol error must not poison the SD software state.
   * Leave protocol recovery to the transport. Do not replay FIFO data.
   */

  if (rc == 0 && response)
    {
      *response = r[0];
    }

  return rc;
}

/****************************************************************************
 * Name: pxsd_p4_slot1_command
 *
 * Description:
 *   Submit a companion command. This function takes the host lock.
 *
 * Input Parameters:
 *   h - Controller state
 *   op - Command index
 *   arg - Command argument
 *   bits - Response bit count
 *   crc - Response CRC policy
 *   write - Transfer direction
 *   buf - Transfer buffer
 *   n - Buffer length in bytes
 *   response - Response output
 *   timeout_ms - Timeout in milliseconds
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EBUSY, -EINVAL, -EIO, -ENODEV.
 ****************************************************************************/

int pxsd_p4_slot1_command(struct pxsd_p4_host_s *h, unsigned op,
                             uint32_t arg, unsigned bits, bool crc,
                             bool write, void *buf, size_t n,
                             uint32_t *response, unsigned ms)
{
  int rc = pxsd_p4_claim(h, PXSD_OWNER_C6);
  int retired;

  if (rc < 0)
    {
      return rc;
    }

  rc = h->shared_live
           ? slot1_exec(h, op, arg, bits, crc, write, buf, n, response, ms)
           : -ENODEV;
  retired = pxsd_p4_retire(h, PXSD_OWNER_C6);
  return rc < 0 ? rc : retired;
}

/****************************************************************************
 * Name: pxsd_p4_slot1_width
 *
 * Description:
 *   Configure slot 1 width. This function takes the host lock.
 *
 * Input Parameters:
 *   h - Controller state
 *   width - Bus width in bits
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL, -EIO.
 ****************************************************************************/

int pxsd_p4_slot1_width(struct pxsd_p4_host_s *h, unsigned width)
{
  int rc = pxsd_p4_claim(h, PXSD_OWNER_C6);
  int retired;

  if (rc < 0)
    {
      return rc;
    }

  rc = pxsd_p4_share_width(h, width);
  retired = pxsd_p4_retire(h, PXSD_OWNER_C6);
  return rc < 0 ? rc : retired;
}
#endif
