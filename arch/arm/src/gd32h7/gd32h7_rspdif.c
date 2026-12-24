/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_rspdif.c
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
 * The RSPDIF decodes the S/PDIF stream (IEC 60958) of one of its inputs
 * RSPDIF_CH0..3, CONFIG_GD32H7_RSPDIF_INPUT.  This driver is a
 * receive-only I2S lower half (struct i2s_dev_s) for audio_i2s.c, like
 * gd32h7_hpdf.c, whose buffering it follows.
 *
 * The stream sets the sample rate: the receiver locks to it (the RX_SYNC
 * state), then stores each sub-frame in RSPDIF_DATA.  The data format is
 * the MSB one (RSPDIF_DATA_F1): the 24-bit sample left aligned in bits
 * 8-31, and the preamble type in bits 4-5, which tells channel A (left,
 * preambles B and M) from channel B (right, preamble W).  The V, U, C and
 * P bits are not copied.  The stereo mode keeps the two sub-frames of a
 * frame together when an overrun drops data.
 *
 * One DMA channel writes the sub-frames to a ring of 32-bit words in
 * circular mode.  The half and full transfer interrupts hand each half of
 * the ring to the high priority work queue, which pairs the sub-frames
 * into frames and copies them into the audio buffers, as 16 or 32-bit
 * samples, two channels or the left one only.  The first buffer queued
 * starts the receiver, as does AUDIOIOC_START.  A decoding error
 * (frame, synchronization or timeout error) stops the receiver, which is
 * then started again, so the stream may come and go.
 *
 * Clocks: the RSPDIF decodes with CK_RSPDIF, which must be at least 704
 * times the sample rate (135.2 MHz for 192 kHz).  The board may select it
 * with BOARD_RSPDIF_CLKSEL (the RSPDIFSEL value of RCU_CFG1) and
 * BOARD_RSPDIF_FREQUENCY; the default is the reset value, CK_PLL0Q.
 *
 * Not supported: the channel status and user data flow (RSPDIF_CHSTAT,
 * its DMA request), the symbol clock output, and the non-linear (IEC
 * 61937) streams, which come out as PCM samples.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <sys/types.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/cache.h>
#include <nuttx/clock.h>
#include <nuttx/compiler.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/queue.h>
#include <nuttx/wqueue.h>
#include <nuttx/audio/audio.h>
#include <nuttx/audio/i2s.h>

#include <arch/board/board.h>

#include "arm_internal.h"

#include "chip.h"
#include "gd32h7_dma.h"
#include "gd32h7_gpio.h"
#include "gd32h7_rspdif.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_RSPDIF

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef GPIO_RSPDIF_IN
#  error "board.h must define GPIO_RSPDIF_IN, the pin of the input"
#endif

#if (CONFIG_GD32H7_RSPDIF_DMAWORDS & 7) != 0
#  error "CONFIG_GD32H7_RSPDIF_DMAWORDS must be a multiple of 8"
#endif

/* Sub-frames in one half of the DMA ring */

#define GD32_RSPDIF_HALF       CONFIG_GD32H7_RSPDIF_DMAWORDS

/* Decoding clock: the RSPDIFSEL field of RCU_CFG1 selects it.  The default
 * is the reset value, CK_PLL0Q.
 */

#ifdef BOARD_RSPDIF_CLKSEL
#  define GD32_RSPDIF_CLKSEL   BOARD_RSPDIF_CLKSEL
#  define GD32_RSPDIF_KERCLK   BOARD_RSPDIF_FREQUENCY
#else
#  define GD32_RSPDIF_CLKSEL   0
#  define GD32_RSPDIF_KERCLK   \
     (BOARD_SYSCLK_FREQUENCY * BOARD_PLL0_P / BOARD_PLL0_Q)
#endif

/* The decoding clock must be at least 704 times the sample rate (user
 * manual, 33.3.7).
 */

#define GD32_RSPDIF_CKRATIO    704

/* Wait after a decoding error before the receiver starts again, in
 * milliseconds.
 */

#define GD32_RSPDIF_RETRYMS    10

/* Control register: the input, 63 synchronization retries, wait for
 * activity on the input, the MSB format with the preamble type, stereo
 * mode, DMA of the data flow.
 */

#define GD32_RSPDIF_CTL \
  (RSPDIF_CTL_RXCHSEL(CONFIG_GD32H7_RSPDIF_INPUT) | RSPDIF_CTL_MAXRT_63 | \
   RSPDIF_CTL_WFRXA | RSPDIF_CTL_RXDF_MSB | RSPDIF_CTL_RXSTEOMEN | \
   RSPDIF_CTL_PNCPEN | RSPDIF_CTL_VNCPEN | RSPDIF_CTL_CUNCPEN | \
   RSPDIF_CTL_DMAREN)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One queued audio buffer */

struct gd32_rspdifbuf_s
{
  struct gd32_rspdifbuf_s *flink;     /* Link in a queue or free list */
  i2s_callback_t callback;            /* Called when the buffer is full */
  void *arg;                          /* Argument of the callback */
  struct ap_buffer_s *apb;            /* The audio buffer */
  uint32_t nbytes;                    /* Bytes received so far */
  int result;                         /* Result of the transfer */
};

struct gd32_rspdif_s
{
  struct i2s_dev_s dev;         /* Externally visible I2S interface */
  bool     initialized;         /* Clocks, pins and DMA set up */
  volatile bool running;        /* Receiver and DMA started */
  bool     paused;              /* Samples dropped while paused */
  bool     haveleft;            /* left holds a channel A sample */
  uint8_t  channels;            /* Number of channels, 1 or 2 */
  uint8_t  datalen;             /* Bits per sample, 16 or 32 */
  uint8_t  next;                /* Next half of the ring to convert */
  volatile uint8_t ready;       /* Halves filled by the DMA */
  uint32_t samplerate;          /* Sample rate told by the client */
  uint32_t left;                /* Sample of channel A of this frame */
  uint32_t lost;                /* Halves not converted in time */
  uint32_t dropped;             /* Frames received with no buffer */
  uint32_t errors;              /* Decoding errors */
  uint32_t overruns;            /* Overrun errors */
  DMA_HANDLE dma;               /* DMA of the data flow */
  mutex_t  lock;                /* Serializes i2s_receive */
  sq_queue_t pend;              /* Buffers being filled */
  sq_queue_t done;              /* Buffers full, waiting for the callback */
  struct work_s work;           /* Converts the samples, runs callbacks */
  struct work_s rework;         /* Starts again after an error */
  sem_t    bufsem;              /* Counts the free containers */
  struct gd32_rspdifbuf_s *freelist;
  struct gd32_rspdifbuf_s containers[CONFIG_GD32H7_RSPDIF_MAXINFLIGHT];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void     gd32_rspdif_dma_callback(DMA_HANDLE handle, uint8_t status,
                                         void *arg);
static void     gd32_rspdif_worker(void *arg);

static int      gd32_rspdif_rxchannels(struct i2s_dev_s *dev,
                                       uint8_t channels);
static int32_t  gd32_rspdif_rxsamplerate(struct i2s_dev_s *dev,
                                         uint32_t rate);
static int32_t  gd32_rspdif_rxdatawidth(struct i2s_dev_s *dev, int bits);
static int      gd32_rspdif_receive(struct i2s_dev_s *dev,
                                    struct ap_buffer_s *apb,
                                    i2s_callback_t callback, void *arg,
                                    uint32_t timeout);
static int      gd32_rspdif_ioctl(struct i2s_dev_s *dev, int cmd,
                                  unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct i2s_ops_s g_rspdifops =
{
  .i2s_rxchannels   = gd32_rspdif_rxchannels,
  .i2s_rxsamplerate = gd32_rspdif_rxsamplerate,
  .i2s_rxdatawidth  = gd32_rspdif_rxdatawidth,
  .i2s_receive      = gd32_rspdif_receive,
  .i2s_ioctl        = gd32_rspdif_ioctl,
};

static struct gd32_rspdif_s g_rspdifdev =
{
  .dev.ops   = &g_rspdifops,
  .lock      = NXMUTEX_INITIALIZER,
};

/* The DMA ring, aligned on cache lines */

static uint32_t g_rspdif_ring[2 * GD32_RSPDIF_HALF]
  aligned_data(ARCH_DCACHE_LINESIZE);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_rspdif_buf_allocate
 *
 * Description:
 *   Take a buffer container from the free list, waiting for one if all
 *   are queued.
 *
 ****************************************************************************/

static struct gd32_rspdifbuf_s *
gd32_rspdif_buf_allocate(struct gd32_rspdif_s *priv)
{
  struct gd32_rspdifbuf_s *bfcontainer;
  irqstate_t flags;
  int ret;

  ret = nxsem_wait_uninterruptible(&priv->bufsem);
  if (ret < 0)
    {
      return NULL;
    }

  flags = enter_critical_section();
  bfcontainer = priv->freelist;
  DEBUGASSERT(bfcontainer != NULL);
  priv->freelist = bfcontainer->flink;
  leave_critical_section(flags);

  return bfcontainer;
}

/****************************************************************************
 * Name: gd32_rspdif_buf_free
 *
 * Description:
 *   Give a buffer container back to the free list.
 *
 ****************************************************************************/

static void gd32_rspdif_buf_free(struct gd32_rspdif_s *priv,
                                 struct gd32_rspdifbuf_s *bfcontainer)
{
  irqstate_t flags;

  flags = enter_critical_section();
  bfcontainer->flink = priv->freelist;
  priv->freelist     = bfcontainer;
  leave_critical_section(flags);

  nxsem_post(&priv->bufsem);
}

/****************************************************************************
 * Name: gd32_rspdif_schedule
 *
 * Description:
 *   Queue the worker.
 *
 ****************************************************************************/

static void gd32_rspdif_schedule(struct gd32_rspdif_s *priv)
{
  int ret;

  if (work_available(&priv->work))
    {
      ret = work_queue(HPWORK, &priv->work, gd32_rspdif_worker, priv, 0);
      if (ret != 0)
        {
          i2serr("ERROR: Failed to queue the RSPDIF work: %d\n", ret);
        }
    }
}

/****************************************************************************
 * Name: gd32_rspdif_hwstop
 *
 * Description:
 *   Put the receiver in the idle state, which flushes its buffer and
 *   clears the decoding errors, and stop the DMA.
 *
 * Assumptions:
 *   Interrupts are disabled.
 *
 ****************************************************************************/

static void gd32_rspdif_hwstop(struct gd32_rspdif_s *priv)
{
  priv->running = false;

  putreg32(0, GD32H7_RSPDIF_INTEN);
  modifyreg32(GD32H7_RSPDIF_CTL, RSPDIF_CTL_RXCFG_MASK,
              RSPDIF_CTL_RXCFG_IDLE);
  gd32_dma_stop(priv->dma);
  putreg32(RSPDIF_STATC_PERRC | RSPDIF_STATC_RXORERRC |
           RSPDIF_STATC_SYNDBC | RSPDIF_STATC_SYNDOC, GD32H7_RSPDIF_STATC);
}

/****************************************************************************
 * Name: gd32_rspdif_hwstart
 *
 * Description:
 *   Start the circular DMA into the ring, then the receiver.  The control
 *   fields are written while the receiver is idle, and the DMA request is
 *   enabled before the reception starts (user manual, 33.3.8).
 *
 * Assumptions:
 *   Interrupts are disabled.  The receiver is idle.
 *
 ****************************************************************************/

static int gd32_rspdif_hwstart(struct gd32_rspdif_s *priv)
{
  struct gd32_dma_config_s cfg;
  int ret;

  cfg.paddr = GD32H7_RSPDIF_DATA;
  cfg.maddr = (uintptr_t)g_rspdif_ring;
  cfg.ndata = 2 * GD32_RSPDIF_HALF;
  cfg.ctl   = DMA_CHCTL_TM_P2M | DMA_CHCTL_CMEN | DMA_CHCTL_MNAGA |
              DMA_CHCTL_PWIDTH_32BIT | DMA_CHCTL_MWIDTH_32BIT |
              DMA_CHCTL_PRIO_HIGH;
  cfg.fctl  = 0;

  ret = gd32_dma_setup(priv->dma, &cfg);
  if (ret < 0)
    {
      return ret;
    }

  priv->ready    = 0;
  priv->next     = 0;
  priv->haveleft = false;
  priv->running  = true;

  gd32_dma_start(priv->dma, gd32_rspdif_dma_callback, priv, true);

  putreg32(GD32_RSPDIF_CTL | RSPDIF_CTL_RXCFG_IDLE, GD32H7_RSPDIF_CTL);
  putreg32(RSPDIF_STATC_PERRC | RSPDIF_STATC_RXORERRC |
           RSPDIF_STATC_SYNDBC | RSPDIF_STATC_SYNDOC, GD32H7_RSPDIF_STATC);
  putreg32(RSPDIF_INTEN_SYNDOIE | RSPDIF_INTEN_RXDCERRIE |
           RSPDIF_INTEN_RXORERRIE, GD32H7_RSPDIF_INTEN);
  putreg32(GD32_RSPDIF_CTL | RSPDIF_CTL_RXCFG_RCV, GD32H7_RSPDIF_CTL);
  return OK;
}

/****************************************************************************
 * Name: gd32_rspdif_start
 *
 * Description:
 *   Start the reception.
 *
 ****************************************************************************/

static int gd32_rspdif_start(struct gd32_rspdif_s *priv)
{
  irqstate_t flags;
  int ret;

  flags = enter_critical_section();

  if (priv->running)
    {
      gd32_rspdif_hwstop(priv);
    }

  ret = gd32_rspdif_hwstart(priv);
  if (ret < 0)
    {
      gd32_rspdif_hwstop(priv);
      i2serr("ERROR: RSPDIF DMA setup failed: %d\n", ret);
    }

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Name: gd32_rspdif_restart
 *
 * Description:
 *   Work queue: start the receiver again after a decoding error.
 *
 ****************************************************************************/

static void gd32_rspdif_restart(void *arg)
{
  struct gd32_rspdif_s *priv = arg;
  irqstate_t flags;

  flags = enter_critical_section();
  if (priv->running)
    {
      gd32_rspdif_hwstop(priv);
      if (gd32_rspdif_hwstart(priv) < 0)
        {
          gd32_rspdif_hwstop(priv);
          i2serr("ERROR: RSPDIF restart failed\n");
        }
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_rspdif_interrupt
 *
 * Description:
 *   Synchronization done, overrun and decoding errors.  After a decoding
 *   error the receiver is in the stop state: it goes back to idle here,
 *   and starts again from the work queue.
 *
 ****************************************************************************/

static int gd32_rspdif_interrupt(int irq, void *context, void *arg)
{
  struct gd32_rspdif_s *priv = arg;
  uint32_t stat = getreg32(GD32H7_RSPDIF_STAT);

  if ((stat & RSPDIF_STAT_SYNDO) != 0)
    {
      putreg32(RSPDIF_STATC_SYNDOC, GD32H7_RSPDIF_STATC);
      i2sinfo("RSPDIF: locked, %" PRIu32 " cycles of CK_RSPDIF in 5 "
              "symbols\n", (stat & RSPDIF_STAT_CKCNT5_MASK) >>
              RSPDIF_STAT_CKCNT5_SHIFT);
    }

  if ((stat & RSPDIF_STAT_RXORERR) != 0)
    {
      putreg32(RSPDIF_STATC_RXORERRC, GD32H7_RSPDIF_STATC);
      priv->overruns++;
    }

  if ((stat & RSPDIF_STAT_DECERR) != 0)
    {
      priv->errors++;
      putreg32(0, GD32H7_RSPDIF_INTEN);
      modifyreg32(GD32H7_RSPDIF_CTL, RSPDIF_CTL_RXCFG_MASK,
                  RSPDIF_CTL_RXCFG_IDLE);
      if (priv->running && work_available(&priv->rework))
        {
          work_queue(HPWORK, &priv->rework, gd32_rspdif_restart, priv,
                     MSEC2TICK(GD32_RSPDIF_RETRYMS));
        }
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_rspdif_dma_callback
 *
 * Description:
 *   Half or full transfer of the DMA: a half of the ring is ready for the
 *   worker.
 *
 ****************************************************************************/

static void gd32_rspdif_dma_callback(DMA_HANDLE handle, uint8_t status,
                                     void *arg)
{
  struct gd32_rspdif_s *priv = arg;
  uint8_t halves = 0;

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      i2serr("ERROR: RSPDIF DMA error 0x%02x\n", status);
      return;
    }

  if ((status & DMA_STATUS_HALF) != 0)
    {
      halves |= 1 << 0;
    }

  if ((status & DMA_STATUS_FULL) != 0)
    {
      halves |= 1 << 1;
    }

  if ((priv->ready & halves) != 0)
    {
      priv->lost++;
    }

  priv->ready |= halves;
  gd32_rspdif_schedule(priv);
}

/****************************************************************************
 * Name: gd32_rspdif_put
 *
 * Description:
 *   Store one sample of the sample width at dest.
 *
 ****************************************************************************/

static uint8_t *gd32_rspdif_put(struct gd32_rspdif_s *priv, uint8_t *dest,
                                uint32_t word)
{
  int32_t value = (int32_t)(word & RSPDIF_DATAF1_DATA_MASK);
  int16_t value16;

  if (priv->datalen == 16)
    {
      value16 = (int16_t)(value >> 16);
      memcpy(dest, &value16, sizeof(value16));
      return dest + sizeof(value16);
    }

  memcpy(dest, &value, sizeof(value));
  return dest + sizeof(value);
}

/****************************************************************************
 * Name: gd32_rspdif_frame
 *
 * Description:
 *   Copy one frame into the first buffer being filled, and move it to
 *   priv->done when full.
 *
 ****************************************************************************/

static void gd32_rspdif_frame(struct gd32_rspdif_s *priv, uint32_t left,
                              uint32_t right)
{
  struct gd32_rspdifbuf_s *bfcontainer;
  struct ap_buffer_s *apb;
  irqstate_t flags;
  uint32_t framebytes = priv->channels * (priv->datalen / 8);
  uint8_t *dest;

  flags = enter_critical_section();
  bfcontainer = (struct gd32_rspdifbuf_s *)sq_peek(&priv->pend);
  leave_critical_section(flags);

  if (bfcontainer == NULL)
    {
      priv->dropped++;
      return;
    }

  apb  = bfcontainer->apb;
  dest = &apb->samp[bfcontainer->nbytes];
  dest = gd32_rspdif_put(priv, dest, left);
  if (priv->channels == 2)
    {
      gd32_rspdif_put(priv, dest, right);
    }

  bfcontainer->nbytes += framebytes;

  if (apb->nmaxbytes - bfcontainer->nbytes < framebytes)
    {
      apb->nbytes         = bfcontainer->nbytes;
      bfcontainer->result = OK;

      flags = enter_critical_section();
      sq_remfirst(&priv->pend);
      sq_addlast((sq_entry_t *)bfcontainer, &priv->done);
      leave_critical_section(flags);
    }
}

/****************************************************************************
 * Name: gd32_rspdif_convert
 *
 * Description:
 *   Pair the sub-frames of one half of the ring into frames: a channel A
 *   sub-frame (preamble B or M) followed by a channel B one (preamble W).
 *   A sub-frame out of that order is dropped.
 *
 ****************************************************************************/

static void gd32_rspdif_convert(struct gd32_rspdif_s *priv, int half)
{
  const uint32_t *ring = &g_rspdif_ring[half * GD32_RSPDIF_HALF];
  uint32_t word;
  uint32_t pref;
  int i;

  up_invalidate_dcache((uintptr_t)ring,
                       (uintptr_t)(ring + GD32_RSPDIF_HALF));

  for (i = 0; i < GD32_RSPDIF_HALF; i++)
    {
      word = ring[i];
      pref = word & RSPDIF_DATAF1_PREF_MASK;

      if (pref == RSPDIF_DATAF1_PREF_B || pref == RSPDIF_DATAF1_PREF_M)
        {
          priv->left     = word;
          priv->haveleft = true;
        }
      else if (pref == RSPDIF_DATAF1_PREF_W && priv->haveleft)
        {
          priv->haveleft = false;
          if (!priv->paused)
            {
              gd32_rspdif_frame(priv, priv->left, word);
            }
        }
      else
        {
          priv->haveleft = false;
        }
    }
}

/****************************************************************************
 * Name: gd32_rspdif_worker
 *
 * Description:
 *   Convert the halves of the ring filled by the DMA, then run the
 *   callbacks of the full buffers and release them.
 *
 ****************************************************************************/

static void gd32_rspdif_worker(void *arg)
{
  struct gd32_rspdif_s *priv = arg;
  struct gd32_rspdifbuf_s *bfcontainer;
  irqstate_t flags;
  int half;

  for (; ; )
    {
      flags = enter_critical_section();
      if (!priv->running || (priv->ready & (1 << priv->next)) == 0)
        {
          leave_critical_section(flags);
          break;
        }

      half         = priv->next;
      priv->ready &= ~(1 << half);
      priv->next  ^= 1;
      leave_critical_section(flags);

      gd32_rspdif_convert(priv, half);
    }

  for (; ; )
    {
      flags = enter_critical_section();
      bfcontainer = (struct gd32_rspdifbuf_s *)sq_remfirst(&priv->done);
      leave_critical_section(flags);

      if (bfcontainer == NULL)
        {
          break;
        }

      bfcontainer->callback(&priv->dev, bfcontainer->apb,
                            bfcontainer->arg, bfcontainer->result);
      apb_free(bfcontainer->apb);
      gd32_rspdif_buf_free(priv, bfcontainer);
    }
}

/****************************************************************************
 * Name: gd32_rspdif_cleanup
 *
 * Description:
 *   Return every queued buffer, with the samples received so far, to its
 *   owner.  The last one is marked final.
 *
 ****************************************************************************/

static void gd32_rspdif_cleanup(struct gd32_rspdif_s *priv)
{
  struct gd32_rspdifbuf_s *bfcontainer;
  sq_queue_t all;
  irqstate_t flags;

  sq_init(&all);

  flags = enter_critical_section();
  sq_cat(&priv->done, &all);
  sq_cat(&priv->pend, &all);
  leave_critical_section(flags);

  while ((bfcontainer = (struct gd32_rspdifbuf_s *)sq_remfirst(&all)) !=
         NULL)
    {
      bfcontainer->apb->nbytes = bfcontainer->nbytes;
      if (sq_empty(&all))
        {
          bfcontainer->apb->flags |= AUDIO_APB_FINAL;
        }

      bfcontainer->callback(&priv->dev, bfcontainer->apb,
                            bfcontainer->arg, OK);
      apb_free(bfcontainer->apb);
      gd32_rspdif_buf_free(priv, bfcontainer);
    }

  i2sinfo("RSPDIF: %" PRIu32 " decoding errors, %" PRIu32 " overruns, %"
          PRIu32 " halves late, %" PRIu32 " frames without a buffer\n",
          priv->errors, priv->overruns, priv->lost, priv->dropped);
}

/****************************************************************************
 * Name: gd32_rspdif_rxchannels
 ****************************************************************************/

static int gd32_rspdif_rxchannels(struct i2s_dev_s *dev, uint8_t channels)
{
  struct gd32_rspdif_s *priv = (struct gd32_rspdif_s *)dev;

  if (channels != 1 && channels != 2)
    {
      i2serr("ERROR: RSPDIF: %u channels not supported\n", channels);
      return -EINVAL;
    }

  priv->channels = channels;
  return OK;
}

/****************************************************************************
 * Name: gd32_rspdif_rxsamplerate
 *
 * Description:
 *   The stream sets the sample rate: only check that the decoding clock
 *   is fast enough for the rate the client expects.
 *
 * Returned Value:
 *   The rate, or -EINVAL if CK_RSPDIF is too slow for it.
 *
 ****************************************************************************/

static int32_t gd32_rspdif_rxsamplerate(struct i2s_dev_s *dev,
                                        uint32_t rate)
{
  struct gd32_rspdif_s *priv = (struct gd32_rspdif_s *)dev;

  if (rate == 0 ||
      (uint64_t)rate * GD32_RSPDIF_CKRATIO > GD32_RSPDIF_KERCLK)
    {
      i2serr("ERROR: RSPDIF: %" PRIu32 " Hz needs CK_RSPDIF of %" PRIu32
             " Hz or more\n", rate, rate * GD32_RSPDIF_CKRATIO);
      return -EINVAL;
    }

  priv->samplerate = rate;
  return rate;
}

/****************************************************************************
 * Name: gd32_rspdif_rxdatawidth
 ****************************************************************************/

static int32_t gd32_rspdif_rxdatawidth(struct i2s_dev_s *dev, int bits)
{
  struct gd32_rspdif_s *priv = (struct gd32_rspdif_s *)dev;

  if (bits != 16 && bits != 32)
    {
      i2serr("ERROR: RSPDIF: %d-bit samples not supported\n", bits);
      return -EINVAL;
    }

  priv->datalen = bits;
  return OK;
}

/****************************************************************************
 * Name: gd32_rspdif_receive
 *
 * Description:
 *   Queue an audio buffer to be filled.  The callback runs on the high
 *   priority work queue once the buffer is full.  The timeout is not
 *   supported.
 *
 ****************************************************************************/

static int gd32_rspdif_receive(struct i2s_dev_s *dev,
                               struct ap_buffer_s *apb,
                               i2s_callback_t callback, void *arg,
                               uint32_t timeout)
{
  struct gd32_rspdif_s *priv = (struct gd32_rspdif_s *)dev;
  struct gd32_rspdifbuf_s *bfcontainer;
  irqstate_t flags;
  int ret;

  DEBUGASSERT(priv != NULL && apb != NULL && callback != NULL);
  i2sinfo("apb=%p nmaxbytes=%" PRIu32 "\n", apb, (uint32_t)apb->nmaxbytes);

  bfcontainer = gd32_rspdif_buf_allocate(priv);
  if (bfcontainer == NULL)
    {
      return -EINTR;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      gd32_rspdif_buf_free(priv, bfcontainer);
      return ret;
    }

  /* audio_i2s.c may send AUDIOIOC_START after the buffers: the first
   * buffer starts the receiver.
   */

  if (!priv->running)
    {
      ret = gd32_rspdif_start(priv);
      if (ret < 0)
        {
          nxmutex_unlock(&priv->lock);
          gd32_rspdif_buf_free(priv, bfcontainer);
          return ret;
        }
    }

  apb_reference(apb);

  bfcontainer->callback = callback;
  bfcontainer->arg      = arg;
  bfcontainer->apb      = apb;
  bfcontainer->nbytes   = 0;
  bfcontainer->result   = -EBUSY;

  flags = enter_critical_section();
  sq_addlast((sq_entry_t *)bfcontainer, &priv->pend);
  leave_critical_section(flags);

  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: gd32_rspdif_ioctl
 ****************************************************************************/

static int gd32_rspdif_ioctl(struct i2s_dev_s *dev, int cmd,
                             unsigned long arg)
{
  struct gd32_rspdif_s *priv = (struct gd32_rspdif_s *)dev;
  struct audio_buf_desc_s *bufdesc;
  irqstate_t flags;
  int ret = -ENOTTY;

  switch (cmd)
    {
      case AUDIOIOC_START:
        i2sinfo("RSPDIF: start\n");
        priv->paused = false;
        ret = priv->running ? OK : gd32_rspdif_start(priv);
        break;

#ifndef CONFIG_AUDIO_EXCLUDE_STOP
      case AUDIOIOC_STOP:
        i2sinfo("RSPDIF: stop\n");
        flags = enter_critical_section();
        gd32_rspdif_hwstop(priv);
        leave_critical_section(flags);
        work_cancel_sync(HPWORK, &priv->rework);
        work_cancel_sync(HPWORK, &priv->work);
        gd32_rspdif_cleanup(priv);
        ret = OK;
        break;
#endif

#ifndef CONFIG_AUDIO_EXCLUDE_PAUSE_RESUME
      /* While paused the reception goes on and the samples are dropped */

      case AUDIOIOC_PAUSE:
        priv->paused = true;
        ret = OK;
        break;

      case AUDIOIOC_RESUME:
        priv->paused = false;
        ret = OK;
        break;
#endif

      case AUDIOIOC_SHUTDOWN:
        flags = enter_critical_section();
        gd32_rspdif_hwstop(priv);
        leave_critical_section(flags);
        ret = OK;
        break;

      case AUDIOIOC_ALLOCBUFFER:
        bufdesc = (struct audio_buf_desc_s *)arg;
        ret = apb_alloc(bufdesc);
        break;

      case AUDIOIOC_FREEBUFFER:
        bufdesc = (struct audio_buf_desc_s *)arg;
        DEBUGASSERT(bufdesc->u.buffer != NULL);
        apb_free(bufdesc->u.buffer);
        ret = sizeof(struct audio_buf_desc_s);
        break;

      default:
        break;
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_rspdif_initialize
 *
 * Description:
 *   Initialize the RSPDIF as a receive-only I2S device.  See
 *   gd32h7_rspdif.h.
 *
 ****************************************************************************/

struct i2s_dev_s *gd32_rspdif_initialize(void)
{
  struct gd32_rspdif_s *priv = &g_rspdifdev;
  int ret;
  int i;

  if (priv->initialized)
    {
      return &priv->dev;
    }

  if (!gd32_dma_capable((uintptr_t)g_rspdif_ring, sizeof(g_rspdif_ring)))
    {
      i2serr("ERROR: RSPDIF buffer out of reach of the DMA\n");
      return NULL;
    }

  priv->dma = gd32_dma_channel_alloc(DMAMUX_REQ_RSPDIF_DATA);
  if (priv->dma == NULL)
    {
      i2serr("ERROR: RSPDIF: no free DMA channel\n");
      return NULL;
    }

  ret = irq_attach(GD32H7_IRQ_RSPDIF, gd32_rspdif_interrupt, priv);
  if (ret < 0)
    {
      gd32_dma_channel_free(priv->dma);
      return NULL;
    }

  /* Select the decoding clock, then enable and reset the RSPDIF */

  modifyreg32(GD32H7_RCU_CFG1, RCU_CFG1_RSPDIFSEL_MASK,
              GD32_RSPDIF_CLKSEL << RCU_CFG1_RSPDIFSEL_SHIFT);
  modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_RSPDIFEN);
  modifyreg32(GD32H7_RCU_APB1RST, 0, RCU_APB1RST_RSPDIFRST);
  modifyreg32(GD32H7_RCU_APB1RST, RCU_APB1RST_RSPDIFRST, 0);

  gd32_gpio_config(GPIO_RSPDIF_IN);

  sq_init(&priv->pend);
  sq_init(&priv->done);

  priv->freelist = NULL;
  nxsem_init(&priv->bufsem, 0, CONFIG_GD32H7_RSPDIF_MAXINFLIGHT);
  for (i = 0; i < CONFIG_GD32H7_RSPDIF_MAXINFLIGHT; i++)
    {
      priv->containers[i].flink = priv->freelist;
      priv->freelist = &priv->containers[i];
    }

  priv->channels   = 2;
  priv->datalen    = 16;
  priv->samplerate = 48000;

  up_enable_irq(GD32H7_IRQ_RSPDIF);

  priv->initialized = true;
  return &priv->dev;
}

#endif /* CONFIG_GD32H7_RSPDIF */
