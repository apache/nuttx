/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_hpdf.c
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
 * The HPDF filters the bit streams of PDM microphones.  This driver is a
 * receive-only I2S lower half (struct i2s_dev_s) for audio_i2s.c, for one
 * microphone or for two that share a data line.
 *
 * CKOUT clocks the microphones.  The data pin of channel n
 * (GPIO_HPDF_DATAIN, CONFIG_GD32H7_HPDF_CHANNEL = n) feeds channel n,
 * sampled on the rising edge of CKOUT, and channel n - 1, which takes the
 * pins of channel n and samples them on the falling edge.  A microphone
 * with its L/R pin low drives the line while CKOUT is low, so it is read
 * on the rising edge: it is the left channel, and the one recorded in
 * mono.  Filter 0 converts the left channel and filter 1, started together
 * with filter 0, the right one.
 *
 * Each filter is a sinc4 in fast continuous mode, which gives one sample
 * every SFOR periods of CKOUT (Table 45-9 of the user manual).  For each
 * sample rate the driver picks the CKOUT divider and SFOR that come
 * closest to the rate with CKOUT between CONFIG_GD32H7_HPDF_CKOUT_MIN and
 * CONFIG_GD32H7_HPDF_CKOUT_MAX, the range of the microphones.  The data
 * right shift (DTRS) brings the peak of the filter, SFOR^4, into 24 bits.
 *
 * Each filter writes its samples to a ring of 32-bit words by circular
 * DMA.  The half and full transfer interrupts of filter 0 hand each half
 * of the rings to the high priority work queue, which scales the samples
 * by CONFIG_GD32H7_HPDF_GAIN and copies them, interleaved, into the audio
 * buffers.  The first buffer queued starts the HPDF, as does
 * AUDIOIOC_START; the samples of the first 20 ms are dropped while the
 * microphones and the filters settle.
 *
 * CKOUT comes from the audio clock CK_SAI0 if the board defines
 * BOARD_SAI0_CLKSEL (the SAI0SEL value of RCU_CFG2) and
 * BOARD_SAI0_FREQUENCY, otherwise from the HPDF clock, CK_APB2.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/cache.h>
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
#include "gd32h7_hpdf.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_HPDF

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if !defined(GPIO_HPDF_CKOUT) || !defined(GPIO_HPDF_DATAIN)
#  error "board.h must define GPIO_HPDF_CKOUT and GPIO_HPDF_DATAIN"
#endif

#if (CONFIG_GD32H7_HPDF_DMASAMPLES & 7) != 0
#  error "CONFIG_GD32H7_HPDF_DMASAMPLES must be a multiple of 8"
#endif

/* Channels: left on the pins of channel n, right on channel n - 1 */

#define GD32_HPDF_LEFT         CONFIG_GD32H7_HPDF_CHANNEL
#define GD32_HPDF_RIGHT        (CONFIG_GD32H7_HPDF_CHANNEL - 1)

/* Samples in one half of each DMA ring */

#define GD32_HPDF_HALF         CONFIG_GD32H7_HPDF_DMASAMPLES

/* Sinc4 oversampling range.  The peak of the filter, SFOR^4, must fit in
 * 31 bits, so SFOR is at most 215.
 */

#define GD32_HPDF_MINSFOR      32
#define GD32_HPDF_MAXSFOR      215
#define GD32_HPDF_ORDER        4

/* CKOUT divider range: CKOUTDIV + 1 with CKOUTDIV 1..255 */

#define GD32_HPDF_MINDIV       2
#define GD32_HPDF_MAXDIV       256

/* Source of CKOUT */

#ifdef BOARD_SAI0_CLKSEL
#  define GD32_HPDF_KERCLK     BOARD_SAI0_FREQUENCY
#  define GD32_HPDF_CKOUTSEL   HPDF_CH0CTL_CKOUTSEL
#else
#  define GD32_HPDF_KERCLK     BOARD_PCLK2_FREQUENCY
#  define GD32_HPDF_CKOUTSEL   0
#endif

/* Time dropped at start, in 1/n of a second: 20 ms.  A PDM microphone
 * wakes up in about 10 ms after CKOUT starts, and gives zeros (the negative
 * full scale) until then.
 */

#define GD32_HPDF_SETTLE       50

/* DC blocking filter: y[n] = x[n] - x[n-1] + (1 - 2^-k) * y[n-1], with y
 * kept with 16 fractional bits.  k is the smallest shift that brings the
 * corner, about rate / (2 * pi * 2^k), to 10 Hz or below.
 */

#define GD32_HPDF_DCFRAC       16
#define GD32_HPDF_DCCORNER     63   /* 2 * pi * 10 Hz */

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One queued audio buffer */

struct gd32_hpdfbuf_s
{
  struct gd32_hpdfbuf_s *flink; /* Link in a queue or in the free list */
  i2s_callback_t callback;      /* Called when the buffer is full */
  void *arg;                    /* Argument of the callback */
  struct ap_buffer_s *apb;      /* The audio buffer */
  uint32_t nbytes;              /* Bytes received so far */
  int result;                   /* Result of the transfer */
};

struct gd32_hpdf_s
{
  struct i2s_dev_s dev;         /* Externally visible I2S interface */
  bool     initialized;         /* Clocks, pins and DMA set up */
  volatile bool running;        /* Converting, DMA running */
  bool     paused;              /* Samples dropped while paused */
  uint8_t  channels;            /* Number of channels, 1 or 2 */
  uint8_t  datalen;             /* Bits per sample, 16 or 32 */
  uint8_t  dtrs;                /* Data right shift */
  uint8_t  next;                /* Next half of the rings to convert */
  volatile uint8_t ready;       /* Halves filled by the DMA */
  uint16_t sfor;                /* Sinc filter oversampling */
  uint16_t ckdiv;               /* CKOUT divider */
  uint32_t samplerate;          /* Requested sample rate */
  uint32_t actual;              /* Sample rate obtained */
  uint32_t skip;                /* Samples still to drop after start */
  uint32_t lost;                /* Halves not converted in time */
  uint32_t dropped;             /* Samples received with no buffer */
#ifdef CONFIG_GD32H7_HPDF_DCBLOCK
  uint8_t  dcshift;             /* k of the DC blocking filter */
  bool     dcprimed[2];         /* x[n-1] holds a sample */
  int32_t  dcx[2];              /* x[n-1] of each channel */
  int64_t  dcy[2];              /* y[n-1] of each channel */
#endif
  DMA_HANDLE dma[2];            /* DMA of filter 0 and filter 1 */
  mutex_t  lock;                /* Serializes i2s_receive */
  sq_queue_t pend;              /* Buffers being filled */
  sq_queue_t done;              /* Buffers full, waiting for the callback */
  struct work_s work;           /* Converts the samples, runs callbacks */
  sem_t    bufsem;              /* Counts the free containers */
  struct gd32_hpdfbuf_s *freelist;
  struct gd32_hpdfbuf_s containers[CONFIG_GD32H7_HPDF_MAXINFLIGHT];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void     gd32_hpdf_dma_callback(DMA_HANDLE handle, uint8_t status,
                                       void *arg);
static void     gd32_hpdf_worker(void *arg);

static int      gd32_hpdf_rxchannels(struct i2s_dev_s *dev,
                                     uint8_t channels);
static int32_t  gd32_hpdf_rxsamplerate(struct i2s_dev_s *dev,
                                       uint32_t rate);
static int32_t  gd32_hpdf_rxdatawidth(struct i2s_dev_s *dev, int bits);
static int      gd32_hpdf_receive(struct i2s_dev_s *dev,
                                  struct ap_buffer_s *apb,
                                  i2s_callback_t callback, void *arg,
                                  uint32_t timeout);
static int      gd32_hpdf_ioctl(struct i2s_dev_s *dev, int cmd,
                                unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct i2s_ops_s g_hpdfops =
{
  .i2s_rxchannels   = gd32_hpdf_rxchannels,
  .i2s_rxsamplerate = gd32_hpdf_rxsamplerate,
  .i2s_rxdatawidth  = gd32_hpdf_rxdatawidth,
  .i2s_receive      = gd32_hpdf_receive,
  .i2s_ioctl        = gd32_hpdf_ioctl,
};

static struct gd32_hpdf_s g_hpdfdev =
{
  .dev.ops   = &g_hpdfops,
  .lock      = NXMUTEX_INITIALIZER,
};

/* The DMA rings of filter 0 and filter 1, aligned on cache lines */

static int32_t g_hpdf_ring[2][2 * GD32_HPDF_HALF]
  aligned_data(ARCH_DCACHE_LINESIZE);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_hpdf_buf_allocate
 *
 * Description:
 *   Take a buffer container from the free list, waiting for one if all
 *   are queued.
 *
 ****************************************************************************/

static struct gd32_hpdfbuf_s *
gd32_hpdf_buf_allocate(struct gd32_hpdf_s *priv)
{
  struct gd32_hpdfbuf_s *bfcontainer;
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
 * Name: gd32_hpdf_buf_free
 *
 * Description:
 *   Give a buffer container back to the free list.
 *
 ****************************************************************************/

static void gd32_hpdf_buf_free(struct gd32_hpdf_s *priv,
                               struct gd32_hpdfbuf_s *bfcontainer)
{
  irqstate_t flags;

  flags = enter_critical_section();
  bfcontainer->flink = priv->freelist;
  priv->freelist     = bfcontainer;
  leave_critical_section(flags);

  nxsem_post(&priv->bufsem);
}

/****************************************************************************
 * Name: gd32_hpdf_setclock
 *
 * Description:
 *   Choose the CKOUT divider and the sinc oversampling for the sample
 *   rate, and the data right shift for that oversampling.
 *
 * Returned Value:
 *   OK, or -EINVAL if no setting keeps CKOUT in its range.
 *
 ****************************************************************************/

static int gd32_hpdf_setclock(struct gd32_hpdf_s *priv)
{
  uint32_t besterr = UINT32_MAX;
  uint32_t ckout;
  uint32_t actual;
  uint32_t err;
  uint32_t div;
  uint64_t peak;
  int sfor;

  if (priv->samplerate == 0)
    {
      return -EINVAL;
    }

  /* The highest oversampling comes first: it wins the ties */

  for (sfor = GD32_HPDF_MAXSFOR; sfor >= GD32_HPDF_MINSFOR; sfor--)
    {
      ckout = priv->samplerate * sfor;
      div   = (GD32_HPDF_KERCLK + ckout / 2) / ckout;
      if (div < GD32_HPDF_MINDIV || div > GD32_HPDF_MAXDIV)
        {
          continue;
        }

      ckout = GD32_HPDF_KERCLK / div;
      if (ckout < CONFIG_GD32H7_HPDF_CKOUT_MIN ||
          ckout > CONFIG_GD32H7_HPDF_CKOUT_MAX)
        {
          continue;
        }

      actual = ckout / sfor;
      err    = actual > priv->samplerate ? actual - priv->samplerate :
                                           priv->samplerate - actual;
      if (err < besterr)
        {
          besterr      = err;
          priv->sfor   = sfor;
          priv->ckdiv  = div;
          priv->actual = actual;
        }
    }

  if (besterr == UINT32_MAX)
    {
      i2serr("ERROR: HPDF cannot sample at %" PRIu32 " Hz\n",
             priv->samplerate);
      return -EINVAL;
    }

  /* Shift the peak of the filter, SFOR^4, into 24 bits */

  peak = (uint64_t)priv->sfor * priv->sfor * priv->sfor * priv->sfor;
  for (priv->dtrs = 0; (peak >> priv->dtrs) >= (1 << 23); priv->dtrs++)
    {
    }

  i2sinfo("HPDF: %" PRIu32 " Hz: CKOUT %" PRIu32 " / %u, SFOR %u, "
          "DTRS %u\n", priv->actual, (uint32_t)GD32_HPDF_KERCLK,
          priv->ckdiv, priv->sfor, priv->dtrs);
  return OK;
}

/****************************************************************************
 * Name: gd32_hpdf_hwstop
 *
 * Description:
 *   Stop the conversions, the DMA and CKOUT.
 *
 ****************************************************************************/

static void gd32_hpdf_hwstop(struct gd32_hpdf_s *priv)
{
  priv->running = false;

  modifyreg32(GD32H7_HPDF_FLTCTL0(0), HPDF_FLTCTL0_FLTEN, 0);
  modifyreg32(GD32H7_HPDF_FLTCTL0(1), HPDF_FLTCTL0_FLTEN, 0);
  gd32_dma_stop(priv->dma[0]);
  gd32_dma_stop(priv->dma[1]);
  modifyreg32(GD32H7_HPDF_CHCTL(GD32_HPDF_LEFT), HPDF_CHCTL_CHEN, 0);
  modifyreg32(GD32H7_HPDF_CHCTL(GD32_HPDF_RIGHT), HPDF_CHCTL_CHEN, 0);
  modifyreg32(GD32H7_HPDF_CHCTL(0), HPDF_CH0CTL_HPDFEN, 0);
}

/****************************************************************************
 * Name: gd32_hpdf_schedule
 *
 * Description:
 *   Queue the worker.
 *
 ****************************************************************************/

static void gd32_hpdf_schedule(struct gd32_hpdf_s *priv)
{
  int ret;

  if (work_available(&priv->work))
    {
      ret = work_queue(HPWORK, &priv->work, gd32_hpdf_worker, priv, 0);
      if (ret != 0)
        {
          i2serr("ERROR: Failed to queue the HPDF work: %d\n", ret);
        }
    }
}

/****************************************************************************
 * Name: gd32_hpdf_dmastart
 *
 * Description:
 *   Start the circular DMA of a filter into its ring.
 *
 ****************************************************************************/

static int gd32_hpdf_dmastart(struct gd32_hpdf_s *priv, int filter)
{
  struct gd32_dma_config_s cfg;
  int ret;

  cfg.paddr = GD32H7_HPDF_FLTRDATA(filter);
  cfg.maddr = (uintptr_t)g_hpdf_ring[filter];
  cfg.ndata = 2 * GD32_HPDF_HALF;
  cfg.ctl   = DMA_CHCTL_TM_P2M | DMA_CHCTL_CMEN | DMA_CHCTL_MNAGA |
              DMA_CHCTL_PWIDTH_32BIT | DMA_CHCTL_MWIDTH_32BIT |
              DMA_CHCTL_PRIO_HIGH;
  cfg.fctl  = 0;

  ret = gd32_dma_setup(priv->dma[filter], &cfg);
  if (ret < 0)
    {
      return ret;
    }

  /* Only filter 0 reports the halves: filter 1 runs in step with it */

  gd32_dma_start(priv->dma[filter],
                 filter == 0 ? gd32_hpdf_dma_callback : NULL, priv,
                 filter == 0);
  return OK;
}

/****************************************************************************
 * Name: gd32_hpdf_start
 *
 * Description:
 *   Configure the channels and the filters for the current format, and
 *   start the conversions and the DMA.
 *
 ****************************************************************************/

static int gd32_hpdf_start(struct gd32_hpdf_s *priv)
{
  irqstate_t flags;
  uint32_t sfcfg;
  uint32_t fltctl;
  uint32_t ch0ctl;
  uint32_t left;
  uint32_t right;
  bool stereo = priv->channels == 2;
  int ret;

  ret = gd32_hpdf_setclock(priv);
  if (ret < 0)
    {
      return ret;
    }

  flags = enter_critical_section();

  if (priv->running)
    {
      gd32_hpdf_hwstop(priv);
    }

  /* The fields below may only change with the HPDF, the channels and the
   * filters disabled.
   */

  putreg32(0, GD32H7_HPDF_FLTCTL0(0));
  putreg32(0, GD32H7_HPDF_FLTCTL0(1));
  putreg32(0, GD32H7_HPDF_FLTCTL1(0));
  putreg32(0, GD32H7_HPDF_FLTCTL1(1));
  putreg32(0, GD32H7_HPDF_CHCTL(GD32_HPDF_LEFT));
  putreg32(0, GD32H7_HPDF_CHCTL(GD32_HPDF_RIGHT));
  putreg32(0, GD32H7_HPDF_CHCTL(0));

  ch0ctl = HPDF_CH0CTL_CKOUTDIV(priv->ckdiv) | GD32_HPDF_CKOUTSEL;
  left   = HPDF_CHCTL_SITYP_SPIRISING | HPDF_CHCTL_SPICKSS_CKOUT;
  right  = HPDF_CHCTL_SITYP_SPIFALLING | HPDF_CHCTL_SPICKSS_CKOUT |
           HPDF_CHCTL_CHPINSEL;

  /* Channel 0 holds the CKOUT settings, and may also be the right one */

  if (GD32_HPDF_RIGHT == 0)
    {
      right |= ch0ctl;
    }
  else
    {
      putreg32(ch0ctl, GD32H7_HPDF_CHCTL(0));
    }

  putreg32(left, GD32H7_HPDF_CHCTL(GD32_HPDF_LEFT));
  putreg32(HPDF_CHCFG0_DTRS(priv->dtrs), GD32H7_HPDF_CHCFG0(GD32_HPDF_LEFT));
  if (stereo || GD32_HPDF_RIGHT == 0)
    {
      putreg32(right, GD32H7_HPDF_CHCTL(GD32_HPDF_RIGHT));
      putreg32(HPDF_CHCFG0_DTRS(priv->dtrs),
               GD32H7_HPDF_CHCFG0(GD32_HPDF_RIGHT));
    }

  sfcfg  = HPDF_FLTSFCFG_SFO_SINC(GD32_HPDF_ORDER) |
           HPDF_FLTSFCFG_SFOR(priv->sfor);
  fltctl = HPDF_FLTCTL0_RCCM | HPDF_FLTCTL0_FAST | HPDF_FLTCTL0_RCDMAEN;

  putreg32(sfcfg, GD32H7_HPDF_FLTSFCFG(0));
  putreg32(fltctl | HPDF_FLTCTL0_RCS(GD32_HPDF_LEFT),
           GD32H7_HPDF_FLTCTL0(0));
  if (stereo)
    {
      putreg32(sfcfg, GD32H7_HPDF_FLTSFCFG(1));
      putreg32(fltctl | HPDF_FLTCTL0_RCS(GD32_HPDF_RIGHT) |
               HPDF_FLTCTL0_RCSYN, GD32H7_HPDF_FLTCTL0(1));
    }

  putreg32(HPDF_FLTINTC_RCDOFC, GD32H7_HPDF_FLTINTC(0));
  putreg32(HPDF_FLTINTC_RCDOFC, GD32H7_HPDF_FLTINTC(1));

  /* Enable the channels, the filters and the HPDF (which starts CKOUT),
   * then the DMA, then the conversions: filter 1 starts with filter 0.
   */

  modifyreg32(GD32H7_HPDF_CHCTL(GD32_HPDF_LEFT), 0, HPDF_CHCTL_CHEN);
  modifyreg32(GD32H7_HPDF_FLTCTL0(0), 0, HPDF_FLTCTL0_FLTEN);
  if (stereo)
    {
      modifyreg32(GD32H7_HPDF_CHCTL(GD32_HPDF_RIGHT), 0, HPDF_CHCTL_CHEN);
      modifyreg32(GD32H7_HPDF_FLTCTL0(1), 0, HPDF_FLTCTL0_FLTEN);
    }

  modifyreg32(GD32H7_HPDF_CHCTL(0), 0, HPDF_CH0CTL_HPDFEN);

  priv->ready   = 0;
  priv->next    = 0;
  priv->skip    = priv->actual / GD32_HPDF_SETTLE;
#ifdef CONFIG_GD32H7_HPDF_DCBLOCK
  priv->dcprimed[0] = false;
  priv->dcprimed[1] = false;
  priv->dcy[0]      = 0;
  priv->dcy[1]      = 0;
  priv->dcshift     = 1;
  while ((priv->actual >> priv->dcshift) > GD32_HPDF_DCCORNER)
    {
      priv->dcshift++;
    }

#endif
  priv->running = true;

  ret = gd32_hpdf_dmastart(priv, 0);
  if (ret >= 0 && stereo)
    {
      ret = gd32_hpdf_dmastart(priv, 1);
    }

  if (ret < 0)
    {
      gd32_hpdf_hwstop(priv);
      leave_critical_section(flags);
      i2serr("ERROR: HPDF DMA setup failed: %d\n", ret);
      return ret;
    }

  modifyreg32(GD32H7_HPDF_FLTCTL0(0), 0, HPDF_FLTCTL0_SRCS);

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: gd32_hpdf_dma_callback
 *
 * Description:
 *   Half or full transfer of the DMA of filter 0: a half of the rings is
 *   ready for the worker.
 *
 ****************************************************************************/

static void gd32_hpdf_dma_callback(DMA_HANDLE handle, uint8_t status,
                                   void *arg)
{
  struct gd32_hpdf_s *priv = arg;
  uint8_t halves = 0;

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      i2serr("ERROR: HPDF DMA error 0x%02x\n", status);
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
  gd32_hpdf_schedule(priv);
}

/****************************************************************************
 * Name: gd32_hpdf_sample
 *
 * Description:
 *   Scale a sample of channel ch: the 24-bit data, without its DC offset
 *   if CONFIG_GD32H7_HPDF_DCBLOCK, left aligned in 32 bits and multiplied
 *   by 2^CONFIG_GD32H7_HPDF_GAIN with saturation.  Every sample after
 *   the start goes through here, also the ones dropped while paused or
 *   with no buffer, to keep the filter state.
 *
 ****************************************************************************/

static int32_t gd32_hpdf_sample(struct gd32_hpdf_s *priv, int ch,
                                int32_t rdata)
{
  int64_t value;

  value = (rdata & (int32_t)HPDF_FLTRDATA_RDATA_MASK) >> 8;

#ifdef CONFIG_GD32H7_HPDF_DCBLOCK
  if (!priv->dcprimed[ch])
    {
      priv->dcprimed[ch] = true;
      priv->dcx[ch]      = value;
    }

  priv->dcy[ch] += (value - priv->dcx[ch]) * (1 << GD32_HPDF_DCFRAC) -
                   (priv->dcy[ch] >> priv->dcshift);
  priv->dcx[ch]  = value;
  value          = priv->dcy[ch] >> GD32_HPDF_DCFRAC;
#endif

  value *= 1 << (8 + CONFIG_GD32H7_HPDF_GAIN);
  if (value > INT32_MAX)
    {
      return INT32_MAX;
    }
  else if (value < INT32_MIN)
    {
      return INT32_MIN;
    }

  return (int32_t)value;
}

/****************************************************************************
 * Name: gd32_hpdf_track
 *
 * Description:
 *   Run the samples first to last - 1 of a half, which are dropped,
 *   through the DC blocking filter.
 *
 ****************************************************************************/

static void gd32_hpdf_track(struct gd32_hpdf_s *priv,
                            const int32_t *const *ring, uint32_t first,
                            uint32_t last)
{
#ifdef CONFIG_GD32H7_HPDF_DCBLOCK
  int ch;

  for (; first < last; first++)
    {
      for (ch = 0; ch < priv->channels; ch++)
        {
          gd32_hpdf_sample(priv, ch, ring[ch][first]);
        }
    }
#endif
}

/****************************************************************************
 * Name: gd32_hpdf_convert
 *
 * Description:
 *   Copy one half of the rings into the audio buffers being filled, and
 *   move the full buffers to priv->done.
 *
 ****************************************************************************/

static void gd32_hpdf_convert(struct gd32_hpdf_s *priv, int half)
{
  struct gd32_hpdfbuf_s *bfcontainer;
  struct ap_buffer_s *apb;
  const int32_t *ring[2];
  irqstate_t flags;
  uint32_t framebytes;
  uint32_t nframes;
  uint32_t i = 0;
  uint32_t j;
  uint8_t *dest;
  int32_t value;
  int16_t value16;
  int ch;

  ring[0] = &g_hpdf_ring[0][half * GD32_HPDF_HALF];
  ring[1] = &g_hpdf_ring[1][half * GD32_HPDF_HALF];
  up_invalidate_dcache((uintptr_t)ring[0],
                       (uintptr_t)(ring[0] + GD32_HPDF_HALF));
  if (priv->channels == 2)
    {
      up_invalidate_dcache((uintptr_t)ring[1],
                           (uintptr_t)(ring[1] + GD32_HPDF_HALF));
    }

  if (priv->skip > 0)
    {
      i = MIN(priv->skip, GD32_HPDF_HALF);
      priv->skip -= i;
    }

  if (priv->paused)
    {
      gd32_hpdf_track(priv, ring, i, GD32_HPDF_HALF);
      return;
    }

  framebytes = priv->channels * (priv->datalen / 8);

  while (i < GD32_HPDF_HALF)
    {
      flags = enter_critical_section();
      bfcontainer = (struct gd32_hpdfbuf_s *)sq_peek(&priv->pend);
      leave_critical_section(flags);

      if (bfcontainer == NULL)
        {
          priv->dropped += GD32_HPDF_HALF - i;
          gd32_hpdf_track(priv, ring, i, GD32_HPDF_HALF);
          break;
        }

      apb     = bfcontainer->apb;
      nframes = (apb->nmaxbytes - bfcontainer->nbytes) / framebytes;
      nframes = MIN(nframes, GD32_HPDF_HALF - i);
      dest    = &apb->samp[bfcontainer->nbytes];

      for (j = 0; j < nframes; j++, i++)
        {
          for (ch = 0; ch < priv->channels; ch++)
            {
              value = gd32_hpdf_sample(priv, ch, ring[ch][i]);
              if (priv->datalen == 16)
                {
                  value16 = (int16_t)(value >> 16);
                  memcpy(dest, &value16, sizeof(value16));
                  dest += sizeof(value16);
                }
              else
                {
                  memcpy(dest, &value, sizeof(value));
                  dest += sizeof(value);
                }
            }
        }

      bfcontainer->nbytes += nframes * framebytes;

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
}

/****************************************************************************
 * Name: gd32_hpdf_worker
 *
 * Description:
 *   Convert the halves of the rings filled by the DMA, then run the
 *   callbacks of the full buffers and release them.
 *
 ****************************************************************************/

static void gd32_hpdf_worker(void *arg)
{
  struct gd32_hpdf_s *priv = arg;
  struct gd32_hpdfbuf_s *bfcontainer;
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

      gd32_hpdf_convert(priv, half);
    }

  for (; ; )
    {
      flags = enter_critical_section();
      bfcontainer = (struct gd32_hpdfbuf_s *)sq_remfirst(&priv->done);
      leave_critical_section(flags);

      if (bfcontainer == NULL)
        {
          break;
        }

      bfcontainer->callback(&priv->dev, bfcontainer->apb,
                            bfcontainer->arg, bfcontainer->result);
      apb_free(bfcontainer->apb);
      gd32_hpdf_buf_free(priv, bfcontainer);
    }
}

/****************************************************************************
 * Name: gd32_hpdf_cleanup
 *
 * Description:
 *   Return every queued buffer, with the samples received so far, to its
 *   owner.  The last one is marked final.
 *
 ****************************************************************************/

static void gd32_hpdf_cleanup(struct gd32_hpdf_s *priv)
{
  struct gd32_hpdfbuf_s *bfcontainer;
  sq_queue_t all;
  irqstate_t flags;

  sq_init(&all);

  flags = enter_critical_section();
  sq_cat(&priv->done, &all);
  sq_cat(&priv->pend, &all);
  leave_critical_section(flags);

  while ((bfcontainer = (struct gd32_hpdfbuf_s *)sq_remfirst(&all)) !=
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
      gd32_hpdf_buf_free(priv, bfcontainer);
    }

  if (priv->lost != 0 || priv->dropped != 0)
    {
      i2sinfo("HPDF: %" PRIu32 " halves late, %" PRIu32
              " samples without a buffer\n", priv->lost, priv->dropped);
    }
}

/****************************************************************************
 * Name: gd32_hpdf_rxchannels
 ****************************************************************************/

static int gd32_hpdf_rxchannels(struct i2s_dev_s *dev, uint8_t channels)
{
  struct gd32_hpdf_s *priv = (struct gd32_hpdf_s *)dev;

  if (channels != 1 && channels != 2)
    {
      i2serr("ERROR: HPDF: %u channels not supported\n", channels);
      return -EINVAL;
    }

  priv->channels = channels;
  return OK;
}

/****************************************************************************
 * Name: gd32_hpdf_rxsamplerate
 *
 * Returned Value:
 *   The sample rate obtained, or a negated errno value.
 *
 ****************************************************************************/

static int32_t gd32_hpdf_rxsamplerate(struct i2s_dev_s *dev, uint32_t rate)
{
  struct gd32_hpdf_s *priv = (struct gd32_hpdf_s *)dev;
  int ret;

  priv->samplerate = rate;
  ret = gd32_hpdf_setclock(priv);
  if (ret < 0)
    {
      return ret;
    }

  return priv->actual;
}

/****************************************************************************
 * Name: gd32_hpdf_rxdatawidth
 ****************************************************************************/

static int32_t gd32_hpdf_rxdatawidth(struct i2s_dev_s *dev, int bits)
{
  struct gd32_hpdf_s *priv = (struct gd32_hpdf_s *)dev;

  if (bits != 16 && bits != 32)
    {
      i2serr("ERROR: HPDF: %d-bit samples not supported\n", bits);
      return -EINVAL;
    }

  priv->datalen = bits;
  return OK;
}

/****************************************************************************
 * Name: gd32_hpdf_receive
 *
 * Description:
 *   Queue an audio buffer to be filled.  The callback runs on the high
 *   priority work queue once the buffer is full.  The timeout is not
 *   supported.
 *
 ****************************************************************************/

static int gd32_hpdf_receive(struct i2s_dev_s *dev, struct ap_buffer_s *apb,
                             i2s_callback_t callback, void *arg,
                             uint32_t timeout)
{
  struct gd32_hpdf_s *priv = (struct gd32_hpdf_s *)dev;
  struct gd32_hpdfbuf_s *bfcontainer;
  irqstate_t flags;
  int ret;

  DEBUGASSERT(priv != NULL && apb != NULL && callback != NULL);
  i2sinfo("apb=%p nmaxbytes=%" PRIu32 "\n", apb, (uint32_t)apb->nmaxbytes);

  bfcontainer = gd32_hpdf_buf_allocate(priv);
  if (bfcontainer == NULL)
    {
      return -EINTR;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      gd32_hpdf_buf_free(priv, bfcontainer);
      return ret;
    }

  /* audio_i2s.c may send AUDIOIOC_START after the buffers: the first
   * buffer starts the HPDF.
   */

  if (!priv->running)
    {
      ret = gd32_hpdf_start(priv);
      if (ret < 0)
        {
          nxmutex_unlock(&priv->lock);
          gd32_hpdf_buf_free(priv, bfcontainer);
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
 * Name: gd32_hpdf_ioctl
 ****************************************************************************/

static int gd32_hpdf_ioctl(struct i2s_dev_s *dev, int cmd,
                           unsigned long arg)
{
  struct gd32_hpdf_s *priv = (struct gd32_hpdf_s *)dev;
  struct audio_buf_desc_s *bufdesc;
  irqstate_t flags;
  int ret = -ENOTTY;

  switch (cmd)
    {
      case AUDIOIOC_START:
        i2sinfo("HPDF: start\n");
        priv->paused = false;
        ret = priv->running ? OK : gd32_hpdf_start(priv);
        break;

#ifndef CONFIG_AUDIO_EXCLUDE_STOP
      case AUDIOIOC_STOP:
        i2sinfo("HPDF: stop\n");
        flags = enter_critical_section();
        gd32_hpdf_hwstop(priv);
        leave_critical_section(flags);
        work_cancel_sync(HPWORK, &priv->work);
        gd32_hpdf_cleanup(priv);
        ret = OK;
        break;
#endif

#ifndef CONFIG_AUDIO_EXCLUDE_PAUSE_RESUME
      /* While paused the conversions go on and the samples are dropped */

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
        gd32_hpdf_hwstop(priv);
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
 * Name: gd32_hpdf_initialize
 *
 * Description:
 *   Initialize the HPDF as a receive-only I2S device.  See gd32h7_hpdf.h.
 *
 ****************************************************************************/

struct i2s_dev_s *gd32_hpdf_initialize(void)
{
  struct gd32_hpdf_s *priv = &g_hpdfdev;
  int i;

  if (priv->initialized)
    {
      return &priv->dev;
    }

  if (!gd32_dma_capable((uintptr_t)g_hpdf_ring, sizeof(g_hpdf_ring)))
    {
      i2serr("ERROR: HPDF buffers out of reach of the DMA\n");
      return NULL;
    }

  priv->dma[0] = gd32_dma_channel_alloc(DMAMUX_REQ_HPDF_FLT0);
  priv->dma[1] = gd32_dma_channel_alloc(DMAMUX_REQ_HPDF_FLT1);
  if (priv->dma[0] == NULL || priv->dma[1] == NULL)
    {
      i2serr("ERROR: HPDF: no free DMA channel\n");
      if (priv->dma[0] != NULL)
        {
          gd32_dma_channel_free(priv->dma[0]);
        }

      if (priv->dma[1] != NULL)
        {
          gd32_dma_channel_free(priv->dma[1]);
        }

      return NULL;
    }

  /* Select the clocks (CK_APB2 for the HPDF, and the audio clock for CKOUT
   * if the board asks for it), then enable and reset the HPDF.
   */

  modifyreg32(GD32H7_RCU_CFG1, RCU_CFG1_HPDFSEL, 0);
#ifdef BOARD_SAI0_CLKSEL
  modifyreg32(GD32H7_RCU_CFG2, RCU_CFG2_SAI0SEL_MASK,
              BOARD_SAI0_CLKSEL << RCU_CFG2_SAI0SEL_SHIFT);
#endif
  modifyreg32(GD32H7_RCU_APB2EN, 0, RCU_APB2EN_HPDFEN);
  modifyreg32(GD32H7_RCU_APB2RST, 0, RCU_APB2RST_HPDFRST);
  modifyreg32(GD32H7_RCU_APB2RST, RCU_APB2RST_HPDFRST, 0);

  gd32_gpio_config(GPIO_HPDF_CKOUT);
  gd32_gpio_config(GPIO_HPDF_DATAIN);

  sq_init(&priv->pend);
  sq_init(&priv->done);

  priv->freelist = NULL;
  nxsem_init(&priv->bufsem, 0, CONFIG_GD32H7_HPDF_MAXINFLIGHT);
  for (i = 0; i < CONFIG_GD32H7_HPDF_MAXINFLIGHT; i++)
    {
      priv->containers[i].flink = priv->freelist;
      priv->freelist = &priv->containers[i];
    }

  priv->channels   = 2;
  priv->datalen    = 16;
  priv->samplerate = 16000;

  priv->initialized = true;
  return &priv->dev;
}

#endif /* CONFIG_GD32H7_HPDF */
