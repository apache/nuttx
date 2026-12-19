/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_i2s.c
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
 * SPI0, SPI1, SPI2 and SPI5 have an I2S mode (SPI_I2SCTL.I2SSEL).  This
 * driver uses it as a master transmitter in the Philips standard, or in
 * the MSB-justified standard with CONFIG_GD32H7_I2Sn_MSB, two channels of
 * 16 or 32 bits, the samples moved from the audio buffers to
 * SPI_TDATA by one DMA channel.  It is the lower half of audio_i2s.c and
 * of i2schar.c.
 *
 * The first buffer sent starts the I2S, as does AUDIOIOC_START.  Each
 * audio buffer is one DMA transfer.  The interrupt at the end of a
 * transfer starts the next queued buffer at once, while the 16-frame
 * TxFIFO still feeds the bus, and leaves the callbacks to the high
 * priority work queue.  Once the buffer marked AUDIO_APB_FINAL is sent,
 * the I2S is disabled and stops the clocks.
 *
 * Clocks: the kernel clock (BOARD_SPIn_CLKSEL, BOARD_SPIn_FREQUENCY) is
 * divided by DIV * 2 + OF (2..511) to give CK at 32 or 64 times the sample
 * rate (channels of 16 or 32 bits, Table 27-10 of the user manual).  16-bit
 * samples use 16-bit channels unless the divider would overflow, then
 * 32-bit channels.  If the board defines GPIO_I2Sn_MCK, the I2S_MCK output
 * is enabled: it runs at 256 times the sample rate, and the divider gives
 * MCK instead of CK (Table 27-10).
 *
 * Not supported: reception, one channel (the I2S has no mono mode, the
 * buffer would play at twice its rate), 8 and 24-bit samples, and the
 * timeout argument of i2s_send.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/cache.h>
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
#include "gd32h7_i2s.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_I2S

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_GD32H7_I2S_MAXINFLIGHT
#  define CONFIG_GD32H7_I2S_MAXINFLIGHT 16
#endif

/* Prescaler range: DIV * 2 + OF with DIV 1..255 */

#define GD32_I2S_MINDIV        2
#define GD32_I2S_MAXDIV        511

/* Longest DMA transfer, in samples */

#define GD32_I2S_MAXDMA        65535

/* Kernel clock of each I2S, shared with the SPI driver: the SPIn field of
 * RCU_CFG5 selects it.  The default is the reset value: CK_PLL0Q for
 * SPI0..SPI2 and CK_APB2 for SPI5.
 */

#define GD32_I2S_PLL0Q_FREQUENCY \
  (BOARD_SYSCLK_FREQUENCY * BOARD_PLL0_P / BOARD_PLL0_Q)

#ifdef CONFIG_GD32H7_I2S0
#  ifndef BOARD_SPI0_CLKSEL
#    define BOARD_SPI0_CLKSEL      0
#    define BOARD_SPI0_FREQUENCY   GD32_I2S_PLL0Q_FREQUENCY
#  endif
#endif

#ifdef CONFIG_GD32H7_I2S1
#  ifndef BOARD_SPI1_CLKSEL
#    define BOARD_SPI1_CLKSEL      0
#    define BOARD_SPI1_FREQUENCY   GD32_I2S_PLL0Q_FREQUENCY
#  endif
#endif

#ifdef CONFIG_GD32H7_I2S2
#  ifndef BOARD_SPI2_CLKSEL
#    define BOARD_SPI2_CLKSEL      0
#    define BOARD_SPI2_FREQUENCY   GD32_I2S_PLL0Q_FREQUENCY
#  endif
#endif

#ifdef CONFIG_GD32H7_I2S5
#  ifndef BOARD_SPI5_CLKSEL
#    define BOARD_SPI5_CLKSEL      0
#    define BOARD_SPI5_FREQUENCY   BOARD_PCLK2_FREQUENCY
#  endif
#endif

/* Optional master clock output and audio standard of each I2S */

#ifndef GPIO_I2S0_MCK
#  define GPIO_I2S0_MCK            0
#endif
#ifndef GPIO_I2S1_MCK
#  define GPIO_I2S1_MCK            0
#endif
#ifndef GPIO_I2S2_MCK
#  define GPIO_I2S2_MCK            0
#endif
#ifndef GPIO_I2S5_MCK
#  define GPIO_I2S5_MCK            0
#endif

#ifdef CONFIG_GD32H7_I2S0_MSB
#  define GD32_I2S0_STD            SPI_I2SCTL_I2SSTD_MSB
#else
#  define GD32_I2S0_STD            SPI_I2SCTL_I2SSTD_PHILIPS
#endif
#ifdef CONFIG_GD32H7_I2S1_MSB
#  define GD32_I2S1_STD            SPI_I2SCTL_I2SSTD_MSB
#else
#  define GD32_I2S1_STD            SPI_I2SCTL_I2SSTD_PHILIPS
#endif
#ifdef CONFIG_GD32H7_I2S2_MSB
#  define GD32_I2S2_STD            SPI_I2SCTL_I2SSTD_MSB
#else
#  define GD32_I2S2_STD            SPI_I2SCTL_I2SSTD_PHILIPS
#endif
#ifdef CONFIG_GD32H7_I2S5_MSB
#  define GD32_I2S5_STD            SPI_I2SCTL_I2SSTD_MSB
#else
#  define GD32_I2S5_STD            SPI_I2SCTL_I2SSTD_PHILIPS
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One queued audio buffer */

struct gd32_i2sbuf_s
{
  struct gd32_i2sbuf_s *flink;  /* Link in a queue or in the free list */
  i2s_callback_t callback;      /* Called when the buffer is sent */
  void *arg;                    /* Argument of the callback */
  struct ap_buffer_s *apb;      /* The audio buffer */
  int result;                   /* Result of the transfer */
};

struct gd32_i2s_s
{
  struct i2s_dev_s dev;         /* Externally visible I2S interface */
  uint32_t base;                /* SPI register base address */
  uint32_t kerclk;              /* Kernel clock frequency */
  uint32_t en_reg;              /* RCU clock enable register */
  uint32_t rst_reg;             /* RCU reset register */
  uint32_t rcu_bit;             /* Bit of the SPI in en_reg and rst_reg */
  uint32_t sel_mask;            /* Kernel clock selection field in CFG5 */
  uint32_t sel_val;             /* Kernel clock selection value */
  uint32_t ck_pin;              /* GPIO configuration of CK */
  uint32_t ws_pin;              /* GPIO configuration of WS */
  uint32_t sd_pin;              /* GPIO configuration of SD */
  uint32_t mck_pin;             /* GPIO configuration of MCK, or 0 */
  uint32_t std;                 /* SPI_I2SCTL audio standard */
  uint8_t  dmareq;              /* DMAMUX request of the transmitter */
  uint8_t  port;                /* I2S number */
  bool     initialized;         /* Clocks, pins and DMA set up */
  volatile bool running;        /* Enabled, DMA requests flowing */
  uint8_t  channels;            /* Number of channels */
  uint8_t  datalen;             /* Bits per sample, 16 or 32 */
  uint32_t samplerate;          /* Requested sample rate */
  uint32_t actual;              /* Sample rate obtained */
  DMA_HANDLE dma;               /* Transmit DMA channel */
  mutex_t  lock;                /* Serializes i2s_send */
  sq_queue_t pend;              /* Buffers waiting for the DMA */
  sq_queue_t act;               /* Buffer being moved by the DMA */
  sq_queue_t done;              /* Buffers sent, waiting for the callback */
  struct work_s work;           /* Runs the callbacks */
  sem_t    bufsem;              /* Counts the free containers */
  struct gd32_i2sbuf_s *freelist;
  struct gd32_i2sbuf_s containers[CONFIG_GD32H7_I2S_MAXINFLIGHT];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void     gd32_i2s_txdma_callback(DMA_HANDLE handle, uint8_t status,
                                        void *arg);
static void     gd32_i2s_worker(void *arg);

static int      gd32_i2s_txchannels(struct i2s_dev_s *dev,
                                    uint8_t channels);
static int32_t  gd32_i2s_txsamplerate(struct i2s_dev_s *dev,
                                      uint32_t rate);
static int32_t  gd32_i2s_txdatawidth(struct i2s_dev_s *dev, int bits);
static int      gd32_i2s_send(struct i2s_dev_s *dev,
                              struct ap_buffer_s *apb,
                              i2s_callback_t callback, void *arg,
                              uint32_t timeout);
static int      gd32_i2s_ioctl(struct i2s_dev_s *dev, int cmd,
                               unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct i2s_ops_s g_i2sops =
{
  .i2s_txchannels   = gd32_i2s_txchannels,
  .i2s_txsamplerate = gd32_i2s_txsamplerate,
  .i2s_txdatawidth  = gd32_i2s_txdatawidth,
  .i2s_send         = gd32_i2s_send,
  .i2s_ioctl        = gd32_i2s_ioctl,
};

#ifdef CONFIG_GD32H7_I2S0
static struct gd32_i2s_s g_i2s0dev =
{
  .dev       =
  {
    .ops     = &g_i2sops,
  },
  .base      = GD32H7_SPI0_BASE,
  .kerclk    = BOARD_SPI0_FREQUENCY,
  .en_reg    = GD32H7_RCU_APB2EN,
  .rst_reg   = GD32H7_RCU_APB2RST,
  .rcu_bit   = RCU_APB2EN_SPI0EN,
  .sel_mask  = RCU_CFG5_SPI0SEL_MASK,
  .sel_val   = BOARD_SPI0_CLKSEL << RCU_CFG5_SPI0SEL_SHIFT,
  .ck_pin    = GPIO_I2S0_CK,
  .ws_pin    = GPIO_I2S0_WS,
  .sd_pin    = GPIO_I2S0_SD,
  .mck_pin   = GPIO_I2S0_MCK,
  .std       = GD32_I2S0_STD,
  .dmareq    = DMAMUX_REQ_SPI0_TX,
  .port      = 0,
  .lock      = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_GD32H7_I2S1
static struct gd32_i2s_s g_i2s1dev =
{
  .dev       =
  {
    .ops     = &g_i2sops,
  },
  .base      = GD32H7_SPI1_BASE,
  .kerclk    = BOARD_SPI1_FREQUENCY,
  .en_reg    = GD32H7_RCU_APB1EN,
  .rst_reg   = GD32H7_RCU_APB1RST,
  .rcu_bit   = RCU_APB1EN_SPI1EN,
  .sel_mask  = RCU_CFG5_SPI1SEL_MASK,
  .sel_val   = BOARD_SPI1_CLKSEL << RCU_CFG5_SPI1SEL_SHIFT,
  .ck_pin    = GPIO_I2S1_CK,
  .ws_pin    = GPIO_I2S1_WS,
  .sd_pin    = GPIO_I2S1_SD,
  .mck_pin   = GPIO_I2S1_MCK,
  .std       = GD32_I2S1_STD,
  .dmareq    = DMAMUX_REQ_SPI1_TX,
  .port      = 1,
  .lock      = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_GD32H7_I2S2
static struct gd32_i2s_s g_i2s2dev =
{
  .dev       =
  {
    .ops     = &g_i2sops,
  },
  .base      = GD32H7_SPI2_BASE,
  .kerclk    = BOARD_SPI2_FREQUENCY,
  .en_reg    = GD32H7_RCU_APB1EN,
  .rst_reg   = GD32H7_RCU_APB1RST,
  .rcu_bit   = RCU_APB1EN_SPI2EN,
  .sel_mask  = RCU_CFG5_SPI2SEL_MASK,
  .sel_val   = BOARD_SPI2_CLKSEL << RCU_CFG5_SPI2SEL_SHIFT,
  .ck_pin    = GPIO_I2S2_CK,
  .ws_pin    = GPIO_I2S2_WS,
  .sd_pin    = GPIO_I2S2_SD,
  .mck_pin   = GPIO_I2S2_MCK,
  .std       = GD32_I2S2_STD,
  .dmareq    = DMAMUX_REQ_SPI2_TX,
  .port      = 2,
  .lock      = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_GD32H7_I2S5
static struct gd32_i2s_s g_i2s5dev =
{
  .dev       =
  {
    .ops     = &g_i2sops,
  },
  .base      = GD32H7_SPI5_BASE,
  .kerclk    = BOARD_SPI5_FREQUENCY,
  .en_reg    = GD32H7_RCU_APB2EN,
  .rst_reg   = GD32H7_RCU_APB2RST,
  .rcu_bit   = RCU_APB2EN_SPI5EN,
  .sel_mask  = RCU_CFG5_SPI5SEL_MASK,
  .sel_val   = BOARD_SPI5_CLKSEL << RCU_CFG5_SPI5SEL_SHIFT,
  .ck_pin    = GPIO_I2S5_CK,
  .ws_pin    = GPIO_I2S5_WS,
  .sd_pin    = GPIO_I2S5_SD,
  .mck_pin   = GPIO_I2S5_MCK,
  .std       = GD32_I2S5_STD,
  .dmareq    = DMAMUX_REQ_SPI5_TX,
  .port      = 5,
  .lock      = NXMUTEX_INITIALIZER,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_i2s_getreg and gd32_i2s_putreg
 ****************************************************************************/

static inline uint32_t gd32_i2s_getreg(struct gd32_i2s_s *priv,
                                       uint32_t offset)
{
  return getreg32(priv->base + offset);
}

static inline void gd32_i2s_putreg(struct gd32_i2s_s *priv,
                                   uint32_t offset, uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: gd32_i2s_buf_allocate
 *
 * Description:
 *   Take a buffer container from the free list, waiting for one if all
 *   are queued.
 *
 ****************************************************************************/

static struct gd32_i2sbuf_s *gd32_i2s_buf_allocate(struct gd32_i2s_s *priv)
{
  struct gd32_i2sbuf_s *bfcontainer;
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
 * Name: gd32_i2s_buf_free
 *
 * Description:
 *   Give a buffer container back to the free list.
 *
 ****************************************************************************/

static void gd32_i2s_buf_free(struct gd32_i2s_s *priv,
                              struct gd32_i2sbuf_s *bfcontainer)
{
  irqstate_t flags;

  flags = enter_critical_section();
  bfcontainer->flink = priv->freelist;
  priv->freelist     = bfcontainer;
  leave_critical_section(flags);

  nxsem_post(&priv->bufsem);
}

/****************************************************************************
 * Name: gd32_i2s_setclock
 *
 * Description:
 *   Compute the clock and frame fields of SPI_I2SCTL for the sample rate
 *   and the sample width, and store the rate obtained in priv->actual.
 *
 * Returned Value:
 *   The SPI_I2SCTL bits, or 0 if the rate cannot be reached.
 *
 ****************************************************************************/

static uint32_t gd32_i2s_setclock(struct gd32_i2s_s *priv)
{
  uint32_t chlen = priv->datalen;
  uint32_t ckrate;
  uint32_t div;
  uint32_t ctl;

  if (priv->samplerate == 0)
    {
      return 0;
    }

  /* CK runs at 2 * chlen * Fs.  A 16-bit sample may use a 32-bit channel
   * to keep the divider in range at low rates.  With the MCK output the
   * divider gives MCK, 256 * Fs, whatever the channel length.
   */

  for (; ; )
    {
      ckrate = priv->mck_pin != 0 ? 256 * priv->samplerate :
                                    2 * chlen * priv->samplerate;
      div    = (priv->kerclk + ckrate / 2) / ckrate;
      if (div <= GD32_I2S_MAXDIV || chlen == 32 || priv->mck_pin != 0)
        {
          break;
        }

      chlen = 32;
    }

  if (div < GD32_I2S_MINDIV || div > GD32_I2S_MAXDIV)
    {
      i2serr("ERROR: I2S%u cannot make %" PRIu32 " Hz from %" PRIu32
             " Hz\n", priv->port, priv->samplerate, priv->kerclk);
      return 0;
    }

  priv->actual = priv->kerclk / (ckrate / priv->samplerate * div);

  ctl = SPI_I2SCTL_DIV(div >> 1) | ((div & 1) != 0 ? SPI_I2SCTL_OF : 0) |
        (priv->mck_pin != 0 ? SPI_I2SCTL_MCKOEN : 0) |
        (chlen == 32 ? SPI_I2SCTL_CHLEN : 0) |
        (priv->datalen == 32 ? SPI_I2SCTL_DTLEN_32BIT :
                               SPI_I2SCTL_DTLEN_16BIT);

  i2sinfo("I2S%u: %" PRIu32 " Hz asked, %" PRIu32 " Hz made, divider %"
          PRIu32 ", %" PRIu32 "-bit channels\n", priv->port,
          priv->samplerate, priv->actual, div, chlen);
  return ctl;
}

/****************************************************************************
 * Name: gd32_i2s_hwstop
 *
 * Description:
 *   Stop the DMA and disable the I2S, which stops the clocks and flushes
 *   the TxFIFO.
 *
 * Assumptions:
 *   Interrupts are disabled.
 *
 ****************************************************************************/

static void gd32_i2s_hwstop(struct gd32_i2s_s *priv)
{
  priv->running = false;

  modifyreg32(priv->base + GD32H7_SPI_CFG0_OFFSET, SPI_CFG0_DMATEN, 0);
  gd32_dma_stop(priv->dma);
  modifyreg32(priv->base + GD32H7_SPI_I2SCTL_OFFSET, SPI_I2SCTL_I2SEN, 0);
  modifyreg32(priv->base + GD32H7_SPI_CTL0_OFFSET, SPI_CTL0_MSTART, 0);
  gd32_i2s_putreg(priv, GD32H7_SPI_STATC_OFFSET, SPI_STATC_ALL);
}

/****************************************************************************
 * Name: gd32_i2s_schedule
 *
 * Description:
 *   Queue the worker that runs the callbacks of the buffers in priv->done.
 *
 ****************************************************************************/

static void gd32_i2s_schedule(struct gd32_i2s_s *priv)
{
  int ret;

  if (work_available(&priv->work))
    {
      ret = work_queue(HPWORK, &priv->work, gd32_i2s_worker, priv, 0);
      if (ret != 0)
        {
          i2serr("ERROR: Failed to queue the I2S work: %d\n", ret);
        }
    }
}

/****************************************************************************
 * Name: gd32_i2s_txdma_setup
 *
 * Description:
 *   Start the DMA on the next pending buffer if the DMA is idle.  Buffers
 *   that cannot be sent go to priv->done with their error.
 *
 * Assumptions:
 *   Interrupts are disabled.
 *
 ****************************************************************************/

static void gd32_i2s_txdma_setup(struct gd32_i2s_s *priv)
{
  struct gd32_i2sbuf_s *bfcontainer;
  struct gd32_dma_config_s cfg;
  struct ap_buffer_s *apb;
  uintptr_t samp;
  uint32_t nbytes;
  uint32_t width = priv->datalen / 8;
  bool late = false;
  int ret;

  if (!priv->running || !sq_empty(&priv->act))
    {
      return;
    }

  while ((bfcontainer = (struct gd32_i2sbuf_s *)
                        sq_remfirst(&priv->pend)) != NULL)
    {
      apb    = bfcontainer->apb;
      samp   = (uintptr_t)&apb->samp[apb->curbyte];
      nbytes = apb->nbytes - apb->curbyte;

      if (nbytes < width)
        {
          ret = OK;           /* Nothing to send */
        }
      else if ((samp & (width - 1)) != 0 ||
               nbytes / width > GD32_I2S_MAXDMA)
        {
          ret = -EINVAL;
        }
      else
        {
          up_clean_dcache(samp, samp + nbytes);

          cfg.paddr = priv->base + GD32H7_SPI_TDATA_OFFSET;
          cfg.maddr = samp;
          cfg.ndata = nbytes / width;
          cfg.ctl   = DMA_CHCTL_TM_M2P | DMA_CHCTL_MNAGA |
                      DMA_CHCTL_PRIO_HIGH |
                      (width == 4 ? DMA_CHCTL_PWIDTH_32BIT |
                                    DMA_CHCTL_MWIDTH_32BIT :
                                    DMA_CHCTL_PWIDTH_16BIT |
                                    DMA_CHCTL_MWIDTH_16BIT);
          cfg.fctl  = 0;

          ret = gd32_dma_setup(priv->dma, &cfg);
          if (ret >= 0)
            {
              sq_addlast((sq_entry_t *)bfcontainer, &priv->act);
              gd32_dma_start(priv->dma, gd32_i2s_txdma_callback, priv,
                             false);
              break;
            }
        }

      if (ret < 0)
        {
          i2serr("ERROR: I2S%u cannot send %p: %d\n", priv->port, apb,
                 ret);
        }

      bfcontainer->result = ret;
      sq_addlast((sq_entry_t *)bfcontainer, &priv->done);
      late = true;
    }

  if (late)
    {
      gd32_i2s_schedule(priv);
    }
}

/****************************************************************************
 * Name: gd32_i2s_txdma_callback
 *
 * Description:
 *   End of a DMA transfer: start the next buffer and leave the callback
 *   of this one to the worker.
 *
 ****************************************************************************/

static void gd32_i2s_txdma_callback(DMA_HANDLE handle, uint8_t status,
                                    void *arg)
{
  struct gd32_i2s_s *priv = arg;
  struct gd32_i2sbuf_s *bfcontainer;

  bfcontainer = (struct gd32_i2sbuf_s *)sq_remfirst(&priv->act);
  if (bfcontainer == NULL)
    {
      return;
    }

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      i2serr("ERROR: I2S%u DMA error 0x%02x\n", priv->port, status);
      bfcontainer->result = -EIO;
    }
  else
    {
      bfcontainer->result = OK;
    }

  sq_addlast((sq_entry_t *)bfcontainer, &priv->done);

  gd32_i2s_txdma_setup(priv);
  gd32_i2s_schedule(priv);
}

/****************************************************************************
 * Name: gd32_i2s_worker
 *
 * Description:
 *   Run the callbacks of the buffers sent and release them.  After the
 *   last buffer of a stream, stop the I2S.
 *
 ****************************************************************************/

static void gd32_i2s_worker(void *arg)
{
  struct gd32_i2s_s *priv = arg;
  struct gd32_i2sbuf_s *bfcontainer;
  irqstate_t flags;
  bool final;

  for (; ; )
    {
      flags = enter_critical_section();
      bfcontainer = (struct gd32_i2sbuf_s *)sq_remfirst(&priv->done);
      if (bfcontainer == NULL)
        {
          leave_critical_section(flags);
          break;
        }

      final = (bfcontainer->apb->flags & AUDIO_APB_FINAL) != 0;
      if (final && sq_empty(&priv->act) && sq_empty(&priv->pend))
        {
          i2sinfo("I2S%u: end of stream\n", priv->port);
          gd32_i2s_hwstop(priv);
        }

      leave_critical_section(flags);

      bfcontainer->callback(&priv->dev, bfcontainer->apb,
                            bfcontainer->arg, bfcontainer->result);
      apb_free(bfcontainer->apb);
      gd32_i2s_buf_free(priv, bfcontainer);
    }
}

/****************************************************************************
 * Name: gd32_i2s_start
 *
 * Description:
 *   Configure the I2S for the current format and start sending the queued
 *   buffers.
 *
 ****************************************************************************/

static int gd32_i2s_start(struct gd32_i2s_s *priv)
{
  irqstate_t flags;
  uint32_t ctl;

  if (priv->channels != 2)
    {
      i2serr("ERROR: I2S%u sends 2 channels, not %u\n", priv->port,
             priv->channels);
      return -EINVAL;
    }

  ctl = gd32_i2s_setclock(priv);
  if (ctl == 0)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();

  if (priv->running)
    {
      gd32_i2s_hwstop(priv);
    }

  /* SPI_I2SCTL is written while I2SEN is clear.  The DMA requests are
   * enabled once the I2S is enabled, then the master starts the clocks.
   */

  gd32_i2s_putreg(priv, GD32H7_SPI_I2SCTL_OFFSET, 0);
  gd32_i2s_putreg(priv, GD32H7_SPI_CTL0_OFFSET, 0);
  gd32_i2s_putreg(priv, GD32H7_SPI_CTL1_OFFSET, 0);
  gd32_i2s_putreg(priv, GD32H7_SPI_CFG0_OFFSET,
                  priv->datalen == 32 ? SPI_CFG0_WORDEN : 0);
  gd32_i2s_putreg(priv, GD32H7_SPI_INT_OFFSET, 0);
  gd32_i2s_putreg(priv, GD32H7_SPI_STATC_OFFSET, SPI_STATC_ALL);
  gd32_i2s_putreg(priv, GD32H7_SPI_I2SCTL_OFFSET,
                  SPI_I2SCTL_I2SSEL | SPI_I2SCTL_I2SOPMOD_MASTERTX |
                  priv->std | ctl);
  modifyreg32(priv->base + GD32H7_SPI_I2SCTL_OFFSET, 0, SPI_I2SCTL_I2SEN);

  priv->running = true;
  gd32_i2s_txdma_setup(priv);
  modifyreg32(priv->base + GD32H7_SPI_CFG0_OFFSET, 0, SPI_CFG0_DMATEN);
  modifyreg32(priv->base + GD32H7_SPI_CTL0_OFFSET, 0, SPI_CTL0_MSTART);

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: gd32_i2s_cleanup
 *
 * Description:
 *   Return every queued buffer to its owner, the last one marked
 *   AUDIO_APB_FINAL.
 *
 ****************************************************************************/

static void gd32_i2s_cleanup(struct gd32_i2s_s *priv)
{
  struct gd32_i2sbuf_s *bfcontainer;
  sq_queue_t all;
  irqstate_t flags;

  sq_init(&all);

  flags = enter_critical_section();
  sq_cat(&priv->done, &all);
  sq_cat(&priv->act, &all);
  sq_cat(&priv->pend, &all);
  leave_critical_section(flags);

  while ((bfcontainer = (struct gd32_i2sbuf_s *)sq_remfirst(&all)) !=
         NULL)
    {
      if (sq_empty(&all))
        {
          bfcontainer->apb->flags |= AUDIO_APB_FINAL;
        }

      bfcontainer->callback(&priv->dev, bfcontainer->apb,
                            bfcontainer->arg, OK);
      apb_free(bfcontainer->apb);
      gd32_i2s_buf_free(priv, bfcontainer);
    }
}

/****************************************************************************
 * Name: gd32_i2s_txchannels
 ****************************************************************************/

static int gd32_i2s_txchannels(struct i2s_dev_s *dev, uint8_t channels)
{
  struct gd32_i2s_s *priv = (struct gd32_i2s_s *)dev;

  if (channels != 2)
    {
      i2serr("ERROR: I2S%u: %u channels not supported\n", priv->port,
             channels);
      return -EINVAL;
    }

  priv->channels = channels;
  return OK;
}

/****************************************************************************
 * Name: gd32_i2s_txsamplerate
 *
 * Returned Value:
 *   The bit rate on CK, or a negated errno value.
 *
 ****************************************************************************/

static int32_t gd32_i2s_txsamplerate(struct i2s_dev_s *dev, uint32_t rate)
{
  struct gd32_i2s_s *priv = (struct gd32_i2s_s *)dev;
  uint32_t ctl;

  priv->samplerate = rate;
  ctl = gd32_i2s_setclock(priv);
  if (ctl == 0)
    {
      return -EINVAL;
    }

  return priv->actual * 2 * ((ctl & SPI_I2SCTL_CHLEN) != 0 ? 32 : 16);
}

/****************************************************************************
 * Name: gd32_i2s_txdatawidth
 ****************************************************************************/

static int32_t gd32_i2s_txdatawidth(struct i2s_dev_s *dev, int bits)
{
  struct gd32_i2s_s *priv = (struct gd32_i2s_s *)dev;

  if (bits != 16 && bits != 32)
    {
      i2serr("ERROR: I2S%u: %d-bit samples not supported\n", priv->port,
             bits);
      return -EINVAL;
    }

  priv->datalen = bits;
  return OK;
}

/****************************************************************************
 * Name: gd32_i2s_send
 *
 * Description:
 *   Queue an audio buffer.  The callback runs on the high priority work
 *   queue once the buffer is sent.  The timeout is not supported.
 *
 ****************************************************************************/

static int gd32_i2s_send(struct i2s_dev_s *dev, struct ap_buffer_s *apb,
                         i2s_callback_t callback, void *arg,
                         uint32_t timeout)
{
  struct gd32_i2s_s *priv = (struct gd32_i2s_s *)dev;
  struct gd32_i2sbuf_s *bfcontainer;
  irqstate_t flags;
  int ret;

  DEBUGASSERT(priv != NULL && apb != NULL && callback != NULL);
  i2sinfo("apb=%p nbytes=%d\n", apb, apb->nbytes - apb->curbyte);

  bfcontainer = gd32_i2s_buf_allocate(priv);
  if (bfcontainer == NULL)
    {
      return -EINTR;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      gd32_i2s_buf_free(priv, bfcontainer);
      return ret;
    }

  /* Clients such as cs4344.c and i2schar.c never send AUDIOIOC_START: the
   * first buffer starts the I2S, and the end of the stream stops it.
   */

  if (!priv->running)
    {
      ret = gd32_i2s_start(priv);
      if (ret < 0)
        {
          nxmutex_unlock(&priv->lock);
          gd32_i2s_buf_free(priv, bfcontainer);
          return ret;
        }
    }

  apb_reference(apb);

  bfcontainer->callback = callback;
  bfcontainer->arg      = arg;
  bfcontainer->apb      = apb;
  bfcontainer->result   = -EBUSY;

  flags = enter_critical_section();
  sq_addlast((sq_entry_t *)bfcontainer, &priv->pend);
  gd32_i2s_txdma_setup(priv);
  leave_critical_section(flags);

  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: gd32_i2s_ioctl
 ****************************************************************************/

static int gd32_i2s_ioctl(struct i2s_dev_s *dev, int cmd, unsigned long arg)
{
  struct gd32_i2s_s *priv = (struct gd32_i2s_s *)dev;
  struct audio_buf_desc_s *bufdesc;
  irqstate_t flags;
  int ret = -ENOTTY;

  switch (cmd)
    {
      case AUDIOIOC_START:
        i2sinfo("I2S%u: start\n", priv->port);
        ret = priv->running ? OK : gd32_i2s_start(priv);
        break;

#ifndef CONFIG_AUDIO_EXCLUDE_STOP
      case AUDIOIOC_STOP:
        i2sinfo("I2S%u: stop\n", priv->port);
        flags = enter_critical_section();
        gd32_i2s_hwstop(priv);
        leave_critical_section(flags);
        gd32_i2s_cleanup(priv);
        ret = OK;
        break;
#endif

#ifndef CONFIG_AUDIO_EXCLUDE_PAUSE_RESUME
      /* While paused the DMA requests are off: the I2S repeats the last
       * sample, which the amplifier hears as silence.
       */

      case AUDIOIOC_PAUSE:
        modifyreg32(priv->base + GD32H7_SPI_CFG0_OFFSET, SPI_CFG0_DMATEN,
                    0);
        ret = OK;
        break;

      case AUDIOIOC_RESUME:
        if (priv->running)
          {
            modifyreg32(priv->base + GD32H7_SPI_CFG0_OFFSET, 0,
                        SPI_CFG0_DMATEN);
          }

        ret = OK;
        break;
#endif

      case AUDIOIOC_SHUTDOWN:
        flags = enter_critical_section();
        gd32_i2s_hwstop(priv);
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
 * Name: gd32_i2sbus_initialize
 *
 * Description:
 *   Initialize an I2S as a master transmitter.  See gd32h7_i2s.h.
 *
 ****************************************************************************/

struct i2s_dev_s *gd32_i2sbus_initialize(int port)
{
  struct gd32_i2s_s *priv;
  int i;

  switch (port)
    {
#ifdef CONFIG_GD32H7_I2S0
      case 0:
        priv = &g_i2s0dev;
        break;
#endif
#ifdef CONFIG_GD32H7_I2S1
      case 1:
        priv = &g_i2s1dev;
        break;
#endif
#ifdef CONFIG_GD32H7_I2S2
      case 2:
        priv = &g_i2s2dev;
        break;
#endif
#ifdef CONFIG_GD32H7_I2S5
      case 5:
        priv = &g_i2s5dev;
        break;
#endif
      default:
        i2serr("ERROR: I2S%d not enabled\n", port);
        return NULL;
    }

  if (priv->initialized)
    {
      return &priv->dev;
    }

  priv->dma = gd32_dma_channel_alloc(priv->dmareq);
  if (priv->dma == NULL)
    {
      i2serr("ERROR: I2S%d: no free DMA channel\n", port);
      return NULL;
    }

  /* Select the kernel clock, then enable and reset the SPI */

  modifyreg32(GD32H7_RCU_CFG5, priv->sel_mask, priv->sel_val);
  modifyreg32(priv->en_reg, 0, priv->rcu_bit);
  modifyreg32(priv->rst_reg, 0, priv->rcu_bit);
  modifyreg32(priv->rst_reg, priv->rcu_bit, 0);

  gd32_gpio_config(priv->ck_pin);
  gd32_gpio_config(priv->ws_pin);
  gd32_gpio_config(priv->sd_pin);
  if (priv->mck_pin != 0)
    {
      gd32_gpio_config(priv->mck_pin);
    }

  sq_init(&priv->pend);
  sq_init(&priv->act);
  sq_init(&priv->done);

  priv->freelist = NULL;
  nxsem_init(&priv->bufsem, 0, CONFIG_GD32H7_I2S_MAXINFLIGHT);
  for (i = 0; i < CONFIG_GD32H7_I2S_MAXINFLIGHT; i++)
    {
      priv->containers[i].flink = priv->freelist;
      priv->freelist = &priv->containers[i];
    }

  priv->channels   = 2;
  priv->datalen    = 16;
  priv->samplerate = 44100;

  priv->initialized = true;
  return &priv->dev;
}

#endif /* CONFIG_GD32H7_I2S */
