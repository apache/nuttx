/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_dci.c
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

#include <sys/param.h>
#include <sys/time.h>
#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/video/imgdata.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/gd32h7_dci.h"
#include "hardware/gd32h7_dma.h"
#include "hardware/gd32h7_memorymap.h"
#include "hardware/gd32h7_pinmap.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_dci.h"
#include "gd32h7_dma.h"
#include "gd32h7_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board.h file provides:
 *
 *   BOARD_DCI_POLARITY        DCI_CTL_{CKS,HPS,VPS} bits of the sensor
 *   BOARD_DCI_GPIOS           Comma separated list of the GPIO_DCI_* pins
 */

#define DCI_BPP            2     /* Bytes per pixel, except JPEG */
#define DCI_ALIGN          32    /* D-cache line */

/* Bad frames in a row that are captured again before an error */

#define DCI_MAX_RETRIES    10

/* Words of one DMA transfer.  The memory bursts are of four words. */

#define DCI_DMA_MAXWORDS   (DMA_CHCNT_MASK & ~3)

/* Words of a JPEG frame: one DMA transfer, of whole D-cache lines */

#define DCI_JPEG_MAXWORDS  (DCI_DMA_MAXWORDS & ~(DCI_ALIGN / 4 - 1))

#define DCI_DMA_CTL        (DMA_CHCTL_TM_P2M | DMA_CHCTL_MNAGA | \
                            DMA_CHCTL_PWIDTH_32BIT | \
                            DMA_CHCTL_MWIDTH_32BIT | \
                            DMA_CHCTL_PBURST_SINGLE | \
                            DMA_CHCTL_MBURST_INCR4 | DMA_CHCTL_PRIO_ULTRA)
#define DCI_DMA_FCTL       (DMA_CHFCTL_MDMEN | DMA_CHFCTL_FCCV_4WORD)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_dci_s
{
  struct imgdata_s  data;       /* Must be the first member */
  DMA_HANDLE        dma;
  imgdata_capture_t callback;   /* Called at the end of each frame */
  void             *arg;        /* Argument of the callback */
  uint8_t          *buf;        /* Buffer of the next frame, or NULL */
  uint32_t          bufwords;   /* Size of the buffer in 32-bit words */
  uint32_t          nwords;     /* Size of one frame in 32-bit words */
  uint32_t          chunk;      /* Words of one DMA transfer */
  uint32_t          offset;     /* Words of the frame given to the DMA */
  bool              streaming;  /* Between start_capture and stop_capture */
  bool              dropping;   /* The current frame has no buffer */
  bool              complete;   /* The DMA wrote the whole frame */
  bool              failed;     /* The current frame is lost */
  bool              synced;     /* One frame was complete */
  bool              jpeg;       /* JPEG frames, of any size */
  uint8_t           retries;    /* Bad frames in a row */
  uint32_t          overruns;   /* Number of frames lost by an overrun */
  uint32_t          badframes;  /* Number of frames of another size */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void gd32_dci_dma_callback(DMA_HANDLE handle, uint8_t status,
                                  void *arg);
static int gd32_dci_init(struct imgdata_s *data);
static int gd32_dci_uninit(struct imgdata_s *data);
static int gd32_dci_set_buf(struct imgdata_s *data, uint8_t nr_datafmts,
                            imgdata_format_t *datafmts, uint8_t *addr,
                            uint32_t size);
static int gd32_dci_validate_frame_setting(struct imgdata_s *data,
                                           uint8_t nr_datafmts,
                                           imgdata_format_t *datafmts,
                                           imgdata_interval_t *interval);
static int gd32_dci_start_capture(struct imgdata_s *data,
                                  uint8_t nr_datafmts,
                                  imgdata_format_t *datafmts,
                                  imgdata_interval_t *interval,
                                  imgdata_capture_t callback, void *arg);
static int gd32_dci_stop_capture(struct imgdata_s *data);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const uint32_t g_dci_gpios[] =
{
  BOARD_DCI_GPIOS
};

static const struct imgdata_ops_s g_dci_ops =
{
  .init                   = gd32_dci_init,
  .uninit                 = gd32_dci_uninit,
  .set_buf                = gd32_dci_set_buf,
  .validate_frame_setting = gd32_dci_validate_frame_setting,
  .start_capture          = gd32_dci_start_capture,
  .stop_capture           = gd32_dci_stop_capture,
};

static struct gd32_dci_s g_dci =
{
  .data =
  {
    .ops  = &g_dci_ops,
    .caps = IMGDATA_CAP_DROP_FRAME,
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_dci_halt
 *
 * Description:
 *   Stop the DCI, which also empties its FIFO, and the DMA channel.
 *
 ****************************************************************************/

static void gd32_dci_halt(struct gd32_dci_s *priv)
{
  putreg32(0, GD32H7_DCI_INTEN);
  putreg32(0, GD32H7_DCI_CTL);
  gd32_dma_stop(priv->dma);
  putreg32(DCI_INT_ALL, GD32H7_DCI_INTC);
}

/****************************************************************************
 * Name: gd32_dci_dma_next
 *
 * Description:
 *   Start the DMA transfer of the next lines of the frame.
 *
 ****************************************************************************/

static int gd32_dci_dma_next(struct gd32_dci_s *priv)
{
  struct gd32_dma_config_s cfg;
  int ret;

  cfg.paddr = GD32H7_DCI_DATA;
  cfg.maddr = (uintptr_t)priv->buf + priv->offset * sizeof(uint32_t);
  cfg.ndata = MIN(priv->chunk, priv->nwords - priv->offset);
  cfg.ctl   = DCI_DMA_CTL;
  cfg.fctl  = DCI_DMA_FCTL;

  ret = gd32_dma_setup(priv->dma, &cfg);
  if (ret < 0)
    {
      return ret;
    }

  priv->offset += cfg.ndata;
  gd32_dma_start(priv->dma, gd32_dci_dma_callback, priv, false);
  return OK;
}

/****************************************************************************
 * Name: gd32_dci_arm
 *
 * Description:
 *   Wait for the next frame.  Without a buffer the DCI captures nothing and
 *   only reports the vertical synchronization.
 *
 ****************************************************************************/

static int gd32_dci_arm(struct gd32_dci_s *priv)
{
  uint32_t ctl = BOARD_DCI_POLARITY | DCI_CTL_FR_ALL | DCI_CTL_DCIF_8BIT |
                 DCI_CTL_DCIEN;
  int ret;

  gd32_dci_halt(priv);

  priv->offset   = 0;
  priv->complete = false;
  priv->failed   = false;
  priv->dropping = priv->buf == NULL;

  if (priv->dropping)
    {
      putreg32(ctl, GD32H7_DCI_CTL);
      putreg32(DCI_INT_VS, GD32H7_DCI_INTEN);
      return OK;
    }

  if (priv->jpeg)
    {
      /* The frame ends with VSYNC, at any size that fits the buffer */

      ctl         |= DCI_CTL_JM;
      priv->nwords = MIN(priv->bufwords, DCI_JPEG_MAXWORDS);
      priv->chunk  = priv->nwords;
    }

  /* No dirty line of the D-cache may go over the frame */

  up_clean_dcache((uintptr_t)priv->buf,
                  (uintptr_t)priv->buf + priv->nwords * sizeof(uint32_t));

  ret = gd32_dci_dma_next(priv);
  if (ret < 0)
    {
      return ret;
    }

  putreg32(ctl, GD32H7_DCI_CTL);
  putreg32(DCI_INT_EF | DCI_INT_OVR, GD32H7_DCI_INTEN);
  modifyreg32(GD32H7_DCI_CTL, 0, DCI_CTL_CAP);
  return OK;
}

/****************************************************************************
 * Name: gd32_dci_jpeg_size
 *
 * Description:
 *   Size of the JPEG image in the buffer, from its start marker to its end
 *   marker, or zero if it is not complete.  Padding bytes come after it.
 *
 ****************************************************************************/

static uint32_t gd32_dci_jpeg_size(struct gd32_dci_s *priv)
{
  const uint8_t *buf = priv->buf;
  uint32_t size = (priv->nwords - gd32_dma_residual(priv->dma)) *
                  sizeof(uint32_t);

  if (size < 4 || buf[0] != 0xff || buf[1] != 0xd8)
    {
      return 0;
    }

  for (; size >= 4; size--)
    {
      if (buf[size - 1] == 0xd9 && buf[size - 2] == 0xff)
        {
          return size;
        }
    }

  return 0;
}

/****************************************************************************
 * Name: gd32_dci_frame_end
 *
 * Description:
 *   Give the frame to the capture driver and wait for the next one.  The
 *   callback sets the next buffer or stops the capture.
 *
 *   The first frames may be partial or in the previous format, because the
 *   sensor starts after the DCI: they are captured again, until one is
 *   complete.  A bad JPEG frame is always captured again, and so is the
 *   first good one: the sensor can change its format in the middle of it,
 *   which gives a whole JPEG file with a wrong image.
 *
 ****************************************************************************/

static void gd32_dci_frame_end(struct gd32_dci_s *priv)
{
  uint32_t size = priv->nwords * sizeof(uint32_t);
  uint32_t jpegsize = 0;
  struct timespec ts;
  struct timeval tv;
  uint8_t result = 0;

  if (priv->dropping)
    {
      size = 0;
    }
  else
    {
      /* The interrupt of the last DMA transfer may still be pending */

      if (priv->offset >= priv->nwords && gd32_dma_residual(priv->dma) == 0)
        {
          priv->complete = true;
        }

      /* This also writes the last words, which are still in the DMA */

      gd32_dma_stop(priv->dma);
      up_invalidate_dcache((uintptr_t)priv->buf,
                           (uintptr_t)priv->buf + size);

      if (priv->jpeg && !priv->failed)
        {
          jpegsize       = gd32_dci_jpeg_size(priv);
          priv->complete = jpegsize > 0;
        }

      if (!priv->complete || priv->failed)
        {
          if (!priv->failed)
            {
              priv->badframes++;
            }

          if ((!priv->synced || priv->jpeg) &&
              priv->retries < DCI_MAX_RETRIES)
            {
              priv->retries++;
              gd32_dci_arm(priv);
              return;
            }

          result = EIO;
        }
      else if (priv->jpeg)
        {
          if (!priv->synced)
            {
              priv->synced = true;
              gd32_dci_arm(priv);
              return;
            }

          size = jpegsize;
        }
      else
        {
          priv->synced = true;
        }

      priv->retries = 0;
    }

  clock_systime_timespec(&ts);
  TIMESPEC_TO_TIMEVAL(&tv, &ts);

  priv->callback(result, size, &tv, priv->arg);

  if (priv->streaming)
    {
      gd32_dci_arm(priv);
    }
}

/****************************************************************************
 * Name: gd32_dci_dma_callback
 *
 * Description:
 *   End of a DMA transfer.  A frame of more than 65535 words takes several
 *   transfers of whole lines, so that the next one starts in the horizontal
 *   blanking.
 *
 ****************************************************************************/

static void gd32_dci_dma_callback(DMA_HANDLE handle, uint8_t status,
                                  void *arg)
{
  struct gd32_dci_s *priv = arg;

  if (!priv->streaming)
    {
      return;
    }

  if ((status & DMA_INT_TAEIF) != 0)
    {
      priv->failed = true;
    }
  else if ((status & DMA_INT_FTFIF) != 0)
    {
      if (priv->offset >= priv->nwords)
        {
          priv->complete = true;
        }
      else if (gd32_dci_dma_next(priv) < 0)
        {
          priv->failed = true;
        }
    }
}

/****************************************************************************
 * Name: gd32_dci_interrupt
 *
 * Description:
 *   End of a frame, vertical synchronization without a buffer, and FIFO
 *   overrun.
 *
 ****************************************************************************/

static int gd32_dci_interrupt(int irq, void *context, void *arg)
{
  struct gd32_dci_s *priv = arg;
  uint32_t flags = getreg32(GD32H7_DCI_INTF);

  putreg32(flags, GD32H7_DCI_INTC);

  if (!priv->streaming)
    {
      return OK;
    }

  if ((flags & DCI_INT_OVR) != 0)
    {
      /* The frame is lost: do not interrupt again for each next word */

      modifyreg32(GD32H7_DCI_INTEN, DCI_INT_OVR, 0);
      priv->failed = true;
      priv->overruns++;
    }

  /* In the JPEG mode an overrun stops the DCI, with no end of the frame */

  if ((flags & (DCI_INT_EF | DCI_INT_VS)) != 0 ||
      ((flags & DCI_INT_OVR) != 0 && priv->jpeg))
    {
      gd32_dci_frame_end(priv);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_dci_init
 ****************************************************************************/

static int gd32_dci_init(struct imgdata_s *data)
{
  struct gd32_dci_s *priv = (struct gd32_dci_s *)data;
  int ret;
  int i;

  priv->dma = gd32_dma_channel_alloc(DMAMUX_REQ_DCI);
  if (priv->dma == NULL)
    {
      return -EBUSY;
    }

  ret = irq_attach(GD32H7_IRQ_DCI, gd32_dci_interrupt, priv);
  if (ret < 0)
    {
      gd32_dma_channel_free(priv->dma);
      priv->dma = NULL;
      return ret;
    }

  for (i = 0; i < nitems(g_dci_gpios); i++)
    {
      gd32_gpio_config(g_dci_gpios[i]);
    }

  modifyreg32(GD32H7_RCU_AHB2EN, 0, RCU_AHB2EN_DCIEN);
  modifyreg32(GD32H7_RCU_AHB2RST, 0, RCU_AHB2RST_DCIRST);
  modifyreg32(GD32H7_RCU_AHB2RST, RCU_AHB2RST_DCIRST, 0);

  priv->buf       = NULL;
  priv->streaming = false;

  up_enable_irq(GD32H7_IRQ_DCI);
  return OK;
}

/****************************************************************************
 * Name: gd32_dci_uninit
 ****************************************************************************/

static int gd32_dci_uninit(struct imgdata_s *data)
{
  struct gd32_dci_s *priv = (struct gd32_dci_s *)data;

  up_disable_irq(GD32H7_IRQ_DCI);
  gd32_dci_stop_capture(data);
  irq_detach(GD32H7_IRQ_DCI);

  modifyreg32(GD32H7_RCU_AHB2EN, RCU_AHB2EN_DCIEN, 0);

  gd32_dma_channel_free(priv->dma);
  priv->dma = NULL;

  vinfo("overruns %" PRIu32 " bad frames %" PRIu32 "\n",
        priv->overruns, priv->badframes);
  return OK;
}

/****************************************************************************
 * Name: gd32_dci_set_buf
 *
 * Description:
 *   Set the buffer of the next frame.  It comes before start_capture() and
 *   from the callback at the end of each frame, with NULL to drop a frame.
 *
 ****************************************************************************/

static int gd32_dci_set_buf(struct imgdata_s *data, uint8_t nr_datafmts,
                            imgdata_format_t *datafmts, uint8_t *addr,
                            uint32_t size)
{
  struct gd32_dci_s *priv = (struct gd32_dci_s *)data;
  const imgdata_format_t *fmt = &datafmts[IMGDATA_FMT_MAIN];
  uint32_t minsize = DCI_ALIGN;

  if (fmt->pixelformat != IMGDATA_PIX_FMT_JPEG)
    {
      minsize = (uint32_t)fmt->width * fmt->height * DCI_BPP;
    }

  if (addr != NULL &&
      (((uintptr_t)addr & (DCI_ALIGN - 1)) != 0 || size < minsize ||
       !gd32_dma_capable((uintptr_t)addr, size)))
    {
      priv->buf = NULL;
      return -EINVAL;
    }

  priv->buf      = addr;
  priv->bufwords = (size & ~(DCI_ALIGN - 1)) / sizeof(uint32_t);
  return OK;
}

/****************************************************************************
 * Name: gd32_dci_validate_frame_setting
 *
 * Description:
 *   Any size, in JPEG or in one of the formats of two bytes per pixel.
 *   These must be a whole number of D-cache lines, and two lines of the
 *   image a whole number of DMA bursts.
 *
 ****************************************************************************/

static int gd32_dci_validate_frame_setting(struct imgdata_s *data,
                                           uint8_t nr_datafmts,
                                           imgdata_format_t *datafmts,
                                           imgdata_interval_t *interval)
{
  const imgdata_format_t *fmt = &datafmts[IMGDATA_FMT_MAIN];
  uint32_t size = (uint32_t)fmt->width * fmt->height * DCI_BPP;

  if (nr_datafmts != 1)
    {
      return -ENOTSUP;
    }

  switch (fmt->pixelformat)
    {
      case IMGDATA_PIX_FMT_RGB565:
      case IMGDATA_PIX_FMT_RGB565X:
      case IMGDATA_PIX_FMT_YUYV:
      case IMGDATA_PIX_FMT_UYVY:
        break;

      case IMGDATA_PIX_FMT_JPEG:
        return size == 0 ? -EINVAL : OK;

      default:
        return -EINVAL;
    }

  if (size == 0 || size % DCI_ALIGN != 0 || fmt->width % 4 != 0)
    {
      return -EINVAL;
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_dci_start_capture
 ****************************************************************************/

static int gd32_dci_start_capture(struct imgdata_s *data,
                                  uint8_t nr_datafmts,
                                  imgdata_format_t *datafmts,
                                  imgdata_interval_t *interval,
                                  imgdata_capture_t callback, void *arg)
{
  struct gd32_dci_s *priv = (struct gd32_dci_s *)data;
  uint32_t linewords = datafmts[IMGDATA_FMT_MAIN].width * DCI_BPP /
                       sizeof(uint32_t);
  irqstate_t flags;
  int ret;

  if (priv->buf == NULL)
    {
      return -EINVAL;
    }

  ret = gd32_dci_validate_frame_setting(data, nr_datafmts, datafmts,
                                        interval);
  if (ret < 0)
    {
      return ret;
    }

  flags = enter_critical_section();

  /* One transfer for the frame, or transfers of an even number of lines */

  priv->nwords = linewords * datafmts[IMGDATA_FMT_MAIN].height;
  priv->chunk  = priv->nwords;
  if (priv->nwords > DCI_DMA_MAXWORDS)
    {
      priv->chunk = DCI_DMA_MAXWORDS / (2 * linewords) * (2 * linewords);
    }

  priv->jpeg      = datafmts[IMGDATA_FMT_MAIN].pixelformat ==
                    IMGDATA_PIX_FMT_JPEG;
  priv->callback  = callback;
  priv->arg       = arg;
  priv->retries   = 0;
  priv->synced    = false;
  priv->streaming = true;

  ret = gd32_dci_arm(priv);
  if (ret < 0)
    {
      gd32_dci_stop_capture(data);
    }

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Name: gd32_dci_stop_capture
 *
 * Description:
 *   Stop at once.  It may come from the callback.
 *
 ****************************************************************************/

static int gd32_dci_stop_capture(struct imgdata_s *data)
{
  struct gd32_dci_s *priv = (struct gd32_dci_s *)data;
  irqstate_t flags;

  flags = enter_critical_section();
  priv->streaming = false;
  priv->buf       = NULL;
  gd32_dci_halt(priv);
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_dci_initialize
 ****************************************************************************/

struct imgdata_s *gd32_dci_initialize(void)
{
  return &g_dci.data;
}
