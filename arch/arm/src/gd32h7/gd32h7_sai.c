/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_sai.c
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
 * One audio block of SAI0, SAI1 or SAI2 as a master transmitter of
 * two-slot frames: the Philips I2S standard, or the MSB-justified standard
 * with CONFIG_GD32H7_SAIn_MSB.  The samples, 16 or 32 bits, one or two
 * channels, are moved from the audio buffers to SAI_BxDATA by one DMA
 * channel.  It is a lower half of audio_i2s.c and of i2schar.c, like
 * gd32h7_i2s.c, whose queueing it follows.
 *
 * The first buffer sent starts the block, as does AUDIOIOC_START.  Each
 * audio buffer is one DMA transfer.  The interrupt at the end of a
 * transfer starts the next queued buffer at once, while the FIFO still
 * feeds the bus, and leaves the callbacks to the high priority work queue.
 * Once the buffer marked AUDIO_APB_FINAL is sent, the block is disabled.
 *
 * Frame: two slots as wide as the samples, FS low during the first (left)
 * slot.  In mono mode the block sends each sample in both slots.
 *
 * Clocks: the kernel clock (BOARD_SAIn_CLKSEL, BOARD_SAIn_FREQUENCY) is
 * divided by MDIV (1..63) to give MCLK at 256 times the sample rate, or
 * at 512 times when MDIV would be over 63 (user manual, formulas 34-1 to
 * 34-3).  MCLK goes out on GPIO_SAIn_MCLK if the board defines it.
 *
 * Not supported: reception, the SPDIF and AC'97 protocols, TDM, 8 and
 * 24-bit samples, SAI3 of the GD32H77x/78x, and the timeout argument of
 * i2s_send.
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
#include "gd32h7_sai.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_SAI

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_GD32H7_SAI_MAXINFLIGHT
#  define CONFIG_GD32H7_SAI_MAXINFLIGHT 16
#endif

/* Largest master clock divider (SAI_BxCFG0.MDIV) */

#define GD32_SAI_MAXDIV        63

/* Longest DMA transfer, in samples */

#define GD32_SAI_MAXDMA        65535

/* A disabled block stops at the end of the current frame: wait for it at
 * most this long, in microseconds (one frame at 8 kHz is 125 us).
 */

#define GD32_SAI_STOPWAIT      1000

/* SAI1 shares its clock selection with SAI3 on the GD32H77x/78x, where the
 * field has another name.
 */

#ifdef RCU_CFG2_SAI1_3SEL_SHIFT
#  define GD32_RCU_SAI1SEL_SHIFT RCU_CFG2_SAI1_3SEL_SHIFT
#  define GD32_RCU_SAI1SEL_MASK  RCU_CFG2_SAI1_3SEL_MASK
#else
#  define GD32_RCU_SAI1SEL_SHIFT RCU_CFG2_SAI1SEL_SHIFT
#  define GD32_RCU_SAI1SEL_MASK  RCU_CFG2_SAI1SEL_MASK
#endif

/* Kernel clock of each SAI: the SAInSEL field of RCU_CFG2 selects it.  The
 * default is the reset value, CK_PLL0Q.
 */

#define GD32_SAI_PLL0Q_FREQUENCY \
  (BOARD_SYSCLK_FREQUENCY * BOARD_PLL0_P / BOARD_PLL0_Q)

#ifdef CONFIG_GD32H7_SAI0
#  ifdef BOARD_SAI0_CLKSEL
#    define GD32_SAI0_CLKSEL       BOARD_SAI0_CLKSEL
#    define GD32_SAI0_FREQUENCY    BOARD_SAI0_FREQUENCY
#  else
#    define GD32_SAI0_CLKSEL       0
#    define GD32_SAI0_FREQUENCY    GD32_SAI_PLL0Q_FREQUENCY
#  endif
#  ifdef BOARD_SAI0_BLOCK
#    define GD32_SAI0_BLOCK        BOARD_SAI0_BLOCK
#  else
#    define GD32_SAI0_BLOCK        0
#  endif
#  ifndef GPIO_SAI0_MCLK
#    define GPIO_SAI0_MCLK         0
#  endif
#  ifdef CONFIG_GD32H7_SAI0_MSB
#    define GD32_SAI0_FSOST        0
#  else
#    define GD32_SAI0_FSOST        SAI_FCFG_FSOST
#  endif
#endif

#ifdef CONFIG_GD32H7_SAI1
#  ifdef BOARD_SAI1_CLKSEL
#    define GD32_SAI1_CLKSEL       BOARD_SAI1_CLKSEL
#    define GD32_SAI1_FREQUENCY    BOARD_SAI1_FREQUENCY
#  else
#    define GD32_SAI1_CLKSEL       0
#    define GD32_SAI1_FREQUENCY    GD32_SAI_PLL0Q_FREQUENCY
#  endif
#  ifdef BOARD_SAI1_BLOCK
#    define GD32_SAI1_BLOCK        BOARD_SAI1_BLOCK
#  else
#    define GD32_SAI1_BLOCK        0
#  endif
#  ifndef GPIO_SAI1_MCLK
#    define GPIO_SAI1_MCLK         0
#  endif
#  ifdef CONFIG_GD32H7_SAI1_MSB
#    define GD32_SAI1_FSOST        0
#  else
#    define GD32_SAI1_FSOST        SAI_FCFG_FSOST
#  endif
#endif

/* SAI2 has one clock selection per block */

#ifdef CONFIG_GD32H7_SAI2
#  ifdef BOARD_SAI2_CLKSEL
#    define GD32_SAI2_CLKSEL       BOARD_SAI2_CLKSEL
#    define GD32_SAI2_FREQUENCY    BOARD_SAI2_FREQUENCY
#  else
#    define GD32_SAI2_CLKSEL       0
#    define GD32_SAI2_FREQUENCY    GD32_SAI_PLL0Q_FREQUENCY
#  endif
#  ifdef BOARD_SAI2_BLOCK
#    define GD32_SAI2_BLOCK        BOARD_SAI2_BLOCK
#  else
#    define GD32_SAI2_BLOCK        0
#  endif
#  if GD32_SAI2_BLOCK == 0
#    define GD32_RCU_SAI2SEL_SHIFT RCU_CFG2_SAI2B0SEL_SHIFT
#    define GD32_RCU_SAI2SEL_MASK  RCU_CFG2_SAI2B0SEL_MASK
#  else
#    define GD32_RCU_SAI2SEL_SHIFT RCU_CFG2_SAI2B1SEL_SHIFT
#    define GD32_RCU_SAI2SEL_MASK  RCU_CFG2_SAI2B1SEL_MASK
#  endif
#  ifndef GPIO_SAI2_MCLK
#    define GPIO_SAI2_MCLK         0
#  endif
#  ifdef CONFIG_GD32H7_SAI2_MSB
#    define GD32_SAI2_FSOST        0
#  else
#    define GD32_SAI2_FSOST        SAI_FCFG_FSOST
#  endif
#endif

/* SAI3, on the GD32H77x/78x only, uses the clock selection of SAI1 */

#ifdef CONFIG_GD32H7_SAI3
#  ifdef BOARD_SAI3_CLKSEL
#    define GD32_SAI3_CLKSEL       BOARD_SAI3_CLKSEL
#    define GD32_SAI3_FREQUENCY    BOARD_SAI3_FREQUENCY
#  else
#    define GD32_SAI3_CLKSEL       0
#    define GD32_SAI3_FREQUENCY    GD32_SAI_PLL0Q_FREQUENCY
#  endif
#  ifdef BOARD_SAI3_BLOCK
#    define GD32_SAI3_BLOCK        BOARD_SAI3_BLOCK
#  else
#    define GD32_SAI3_BLOCK        0
#  endif
#  ifndef GPIO_SAI3_MCLK
#    define GPIO_SAI3_MCLK         0
#  endif
#  ifdef CONFIG_GD32H7_SAI3_MSB
#    define GD32_SAI3_FSOST        0
#  else
#    define GD32_SAI3_FSOST        SAI_FCFG_FSOST
#  endif
#  if defined(CONFIG_GD32H7_SAI1) && GD32_SAI1_CLKSEL != GD32_SAI3_CLKSEL
#    error "SAI1 and SAI3 share their kernel clock selection"
#  endif
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One queued audio buffer */

struct gd32_saibuf_s
{
  struct gd32_saibuf_s *flink;  /* Link in a queue or in the free list */
  i2s_callback_t callback;      /* Called when the buffer is sent */
  void *arg;                    /* Argument of the callback */
  struct ap_buffer_s *apb;      /* The audio buffer */
  int result;                   /* Result of the transfer */
};

struct gd32_sai_s
{
  struct i2s_dev_s dev;         /* Externally visible I2S interface */
  uint32_t base;                /* SAI register base address */
  uint32_t kerclk;              /* Kernel clock frequency */
  uint32_t rcu_bit;             /* Bit of the SAI in APB2EN and APB2RST */
  uint32_t sel_mask;            /* Kernel clock selection field in CFG2 */
  uint32_t sel_val;             /* Kernel clock selection value */
  uint32_t sck_pin;             /* GPIO configuration of SCK */
  uint32_t fs_pin;              /* GPIO configuration of FS */
  uint32_t sd_pin;              /* GPIO configuration of SD */
  uint32_t mclk_pin;            /* GPIO configuration of MCLK, or 0 */
  uint32_t fsost;               /* SAI_FCFG_FSOST for I2S, 0 for MSB */
  uint8_t  block;               /* Audio block, 0 or 1 */
  uint8_t  dmareq;              /* DMAMUX request of the block */
  uint8_t  port;                /* SAI number */
  bool     initialized;         /* Clocks, pins and DMA set up */
  volatile bool running;        /* Enabled, DMA requests flowing */
  uint8_t  channels;            /* Number of channels, 1 or 2 */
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
  struct gd32_saibuf_s *freelist;
  struct gd32_saibuf_s containers[CONFIG_GD32H7_SAI_MAXINFLIGHT];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void     gd32_sai_txdma_callback(DMA_HANDLE handle, uint8_t status,
                                        void *arg);
static void     gd32_sai_worker(void *arg);

static int      gd32_sai_txchannels(struct i2s_dev_s *dev,
                                    uint8_t channels);
static int32_t  gd32_sai_txsamplerate(struct i2s_dev_s *dev,
                                      uint32_t rate);
static int32_t  gd32_sai_txdatawidth(struct i2s_dev_s *dev, int bits);
static int      gd32_sai_send(struct i2s_dev_s *dev,
                              struct ap_buffer_s *apb,
                              i2s_callback_t callback, void *arg,
                              uint32_t timeout);
static int      gd32_sai_ioctl(struct i2s_dev_s *dev, int cmd,
                               unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct i2s_ops_s g_saiops =
{
  .i2s_txchannels   = gd32_sai_txchannels,
  .i2s_txsamplerate = gd32_sai_txsamplerate,
  .i2s_txdatawidth  = gd32_sai_txdatawidth,
  .i2s_send         = gd32_sai_send,
  .i2s_ioctl        = gd32_sai_ioctl,
};

#ifdef CONFIG_GD32H7_SAI0
static struct gd32_sai_s g_sai0dev =
{
  .dev       =
  {
    .ops     = &g_saiops,
  },
  .base      = GD32H7_SAI0_BASE,
  .kerclk    = GD32_SAI0_FREQUENCY,
  .rcu_bit   = RCU_APB2EN_SAI0EN,
  .sel_mask  = RCU_CFG2_SAI0SEL_MASK,
  .sel_val   = GD32_SAI0_CLKSEL << RCU_CFG2_SAI0SEL_SHIFT,
  .sck_pin   = GPIO_SAI0_SCK,
  .fs_pin    = GPIO_SAI0_FS,
  .sd_pin    = GPIO_SAI0_SD,
  .mclk_pin  = GPIO_SAI0_MCLK,
  .fsost     = GD32_SAI0_FSOST,
  .block     = GD32_SAI0_BLOCK,
  .dmareq    = DMAMUX_REQ_SAI0_B0 + GD32_SAI0_BLOCK,
  .port      = 0,
  .lock      = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_GD32H7_SAI1
static struct gd32_sai_s g_sai1dev =
{
  .dev       =
  {
    .ops     = &g_saiops,
  },
  .base      = GD32H7_SAI1_BASE,
  .kerclk    = GD32_SAI1_FREQUENCY,
  .rcu_bit   = RCU_APB2EN_SAI1EN,
  .sel_mask  = GD32_RCU_SAI1SEL_MASK,
  .sel_val   = GD32_SAI1_CLKSEL << GD32_RCU_SAI1SEL_SHIFT,
  .sck_pin   = GPIO_SAI1_SCK,
  .fs_pin    = GPIO_SAI1_FS,
  .sd_pin    = GPIO_SAI1_SD,
  .mclk_pin  = GPIO_SAI1_MCLK,
  .fsost     = GD32_SAI1_FSOST,
  .block     = GD32_SAI1_BLOCK,
  .dmareq    = DMAMUX_REQ_SAI1_B0 + GD32_SAI1_BLOCK,
  .port      = 1,
  .lock      = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_GD32H7_SAI2
static struct gd32_sai_s g_sai2dev =
{
  .dev       =
  {
    .ops     = &g_saiops,
  },
  .base      = GD32H7_SAI2_BASE,
  .kerclk    = GD32_SAI2_FREQUENCY,
  .rcu_bit   = RCU_APB2EN_SAI2EN,
  .sel_mask  = GD32_RCU_SAI2SEL_MASK,
  .sel_val   = GD32_SAI2_CLKSEL << GD32_RCU_SAI2SEL_SHIFT,
  .sck_pin   = GPIO_SAI2_SCK,
  .fs_pin    = GPIO_SAI2_FS,
  .sd_pin    = GPIO_SAI2_SD,
  .mclk_pin  = GPIO_SAI2_MCLK,
  .fsost     = GD32_SAI2_FSOST,
  .block     = GD32_SAI2_BLOCK,
  .dmareq    = DMAMUX_REQ_SAI2_B0 + GD32_SAI2_BLOCK,
  .port      = 2,
  .lock      = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_GD32H7_SAI3
static struct gd32_sai_s g_sai3dev =
{
  .dev       =
  {
    .ops     = &g_saiops,
  },
  .base      = GD32H7_SAI3_BASE,
  .kerclk    = GD32_SAI3_FREQUENCY,
  .rcu_bit   = RCU_APB2EN_SAI3EN,
  .sel_mask  = GD32_RCU_SAI1SEL_MASK,
  .sel_val   = GD32_SAI3_CLKSEL << GD32_RCU_SAI1SEL_SHIFT,
  .sck_pin   = GPIO_SAI3_SCK,
  .fs_pin    = GPIO_SAI3_FS,
  .sd_pin    = GPIO_SAI3_SD,
  .mclk_pin  = GPIO_SAI3_MCLK,
  .fsost     = GD32_SAI3_FSOST,
  .block     = GD32_SAI3_BLOCK,
  .dmareq    = DMAMUX_REQ_SAI3_B0 + GD32_SAI3_BLOCK,
  .port      = 3,
  .lock      = NXMUTEX_INITIALIZER,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_sai_getreg and gd32_sai_putreg
 *
 * Description:
 *   Access a register of the audio block (the offset macros take the
 *   block number).
 *
 ****************************************************************************/

static inline uint32_t gd32_sai_getreg(struct gd32_sai_s *priv,
                                       uint32_t offset)
{
  return getreg32(priv->base + offset);
}

static inline void gd32_sai_putreg(struct gd32_sai_s *priv,
                                   uint32_t offset, uint32_t value)
{
  putreg32(value, priv->base + offset);
}

static inline void gd32_sai_modifyreg(struct gd32_sai_s *priv,
                                      uint32_t offset, uint32_t clearbits,
                                      uint32_t setbits)
{
  modifyreg32(priv->base + offset, clearbits, setbits);
}

/****************************************************************************
 * Name: gd32_sai_buf_allocate
 *
 * Description:
 *   Take a buffer container from the free list, waiting for one if all
 *   are queued.
 *
 ****************************************************************************/

static struct gd32_saibuf_s *gd32_sai_buf_allocate(struct gd32_sai_s *priv)
{
  struct gd32_saibuf_s *bfcontainer;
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
 * Name: gd32_sai_buf_free
 *
 * Description:
 *   Give a buffer container back to the free list.
 *
 ****************************************************************************/

static void gd32_sai_buf_free(struct gd32_sai_s *priv,
                              struct gd32_saibuf_s *bfcontainer)
{
  irqstate_t flags;

  flags = enter_critical_section();
  bfcontainer->flink = priv->freelist;
  priv->freelist     = bfcontainer;
  leave_critical_section(flags);

  nxsem_post(&priv->bufsem);
}

/****************************************************************************
 * Name: gd32_sai_setclock
 *
 * Description:
 *   Compute the MDIV and MOSPR fields of SAI_BxCFG0 for the sample rate,
 *   and store the rate obtained in priv->actual.
 *
 * Returned Value:
 *   OK, or -EINVAL if the rate cannot be reached.
 *
 ****************************************************************************/

static int gd32_sai_setclock(struct gd32_sai_s *priv, uint32_t *clkbits)
{
  uint32_t ratio = 256;
  uint32_t div;

  if (priv->samplerate == 0)
    {
      return -EINVAL;
    }

  /* Ffs = kernel clock / (MDIV * 256), or / (MDIV * 512) with MOSPR.  The
   * frame of two slots of 16 or 32 bits is a power of two long, as the
   * clock divider requires, whatever the rate.
   */

  div = (priv->kerclk + ratio * priv->samplerate / 2) /
        (ratio * priv->samplerate);
  if (div > GD32_SAI_MAXDIV)
    {
      ratio = 512;
      div   = (priv->kerclk + ratio * priv->samplerate / 2) /
              (ratio * priv->samplerate);
    }

  if (div < 1 || div > GD32_SAI_MAXDIV)
    {
      i2serr("ERROR: SAI%u cannot make %" PRIu32 " Hz from %" PRIu32
             " Hz\n", priv->port, priv->samplerate, priv->kerclk);
      return -EINVAL;
    }

  priv->actual = priv->kerclk / (ratio * div);

  /* MDIV 0 bypasses the divider: it divides by 1 */

  *clkbits = SAI_CFG0_MDIV(div > 1 ? div : 0) |
             (ratio == 512 ? SAI_CFG0_MOSPR : 0);

  i2sinfo("SAI%u: %" PRIu32 " Hz asked, %" PRIu32 " Hz made, MDIV %"
          PRIu32 ", MCLK %" PRIu32 " x Fs\n", priv->port,
          priv->samplerate, priv->actual, div, ratio);
  return OK;
}

/****************************************************************************
 * Name: gd32_sai_hwstop
 *
 * Description:
 *   Stop the DMA, disable the audio block, which stops the clocks at the
 *   end of the frame, and flush the FIFO.
 *
 * Assumptions:
 *   Interrupts are disabled.
 *
 ****************************************************************************/

static void gd32_sai_hwstop(struct gd32_sai_s *priv)
{
  uint32_t cfg0 = GD32H7_SAI_CFG0_OFFSET(priv->block);
  int i;

  priv->running = false;

  gd32_sai_modifyreg(priv, cfg0, SAI_CFG0_DMAEN, 0);
  gd32_dma_stop(priv->dma);
  gd32_sai_modifyreg(priv, cfg0, SAI_CFG0_SAIEN, 0);

  for (i = 0; i < GD32_SAI_STOPWAIT &&
              (gd32_sai_getreg(priv, cfg0) & SAI_CFG0_SAIEN) != 0; i++)
    {
      up_udelay(1);
    }

  gd32_sai_modifyreg(priv, cfg0, SAI_CFG0_MCLKEN, 0);
  gd32_sai_modifyreg(priv, GD32H7_SAI_CFG1_OFFSET(priv->block), 0,
                     SAI_CFG1_FLUSH);
  gd32_sai_putreg(priv, GD32H7_SAI_INTC_OFFSET(priv->block),
                  SAI_INTC_ALL);
}

/****************************************************************************
 * Name: gd32_sai_schedule
 *
 * Description:
 *   Queue the worker that runs the callbacks of the buffers in priv->done.
 *
 ****************************************************************************/

static void gd32_sai_schedule(struct gd32_sai_s *priv)
{
  int ret;

  if (work_available(&priv->work))
    {
      ret = work_queue(HPWORK, &priv->work, gd32_sai_worker, priv, 0);
      if (ret != 0)
        {
          i2serr("ERROR: Failed to queue the SAI work: %d\n", ret);
        }
    }
}

/****************************************************************************
 * Name: gd32_sai_txdma_setup
 *
 * Description:
 *   Start the DMA on the next pending buffer if the DMA is idle.  Buffers
 *   that cannot be sent go to priv->done with their error.
 *
 * Assumptions:
 *   Interrupts are disabled.
 *
 ****************************************************************************/

static void gd32_sai_txdma_setup(struct gd32_sai_s *priv)
{
  struct gd32_saibuf_s *bfcontainer;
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

  while ((bfcontainer = (struct gd32_saibuf_s *)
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
               nbytes / width > GD32_SAI_MAXDMA)
        {
          ret = -EINVAL;
        }
      else
        {
          up_clean_dcache(samp, samp + nbytes);

          cfg.paddr = priv->base + GD32H7_SAI_DATA_OFFSET(priv->block);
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
              gd32_dma_start(priv->dma, gd32_sai_txdma_callback, priv,
                             false);
              break;
            }
        }

      if (ret < 0)
        {
          i2serr("ERROR: SAI%u cannot send %p: %d\n", priv->port, apb,
                 ret);
        }

      bfcontainer->result = ret;
      sq_addlast((sq_entry_t *)bfcontainer, &priv->done);
      late = true;
    }

  if (late)
    {
      gd32_sai_schedule(priv);
    }
}

/****************************************************************************
 * Name: gd32_sai_txdma_callback
 *
 * Description:
 *   End of a DMA transfer: start the next buffer and leave the callback
 *   of this one to the worker.
 *
 ****************************************************************************/

static void gd32_sai_txdma_callback(DMA_HANDLE handle, uint8_t status,
                                    void *arg)
{
  struct gd32_sai_s *priv = arg;
  struct gd32_saibuf_s *bfcontainer;

  bfcontainer = (struct gd32_saibuf_s *)sq_remfirst(&priv->act);
  if (bfcontainer == NULL)
    {
      return;
    }

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      i2serr("ERROR: SAI%u DMA error 0x%02x\n", priv->port, status);
      bfcontainer->result = -EIO;
    }
  else
    {
      bfcontainer->result = OK;
    }

  sq_addlast((sq_entry_t *)bfcontainer, &priv->done);

  gd32_sai_txdma_setup(priv);
  gd32_sai_schedule(priv);
}

/****************************************************************************
 * Name: gd32_sai_worker
 *
 * Description:
 *   Run the callbacks of the buffers sent and release them.  After the
 *   last buffer of a stream, stop the audio block.
 *
 ****************************************************************************/

static void gd32_sai_worker(void *arg)
{
  struct gd32_sai_s *priv = arg;
  struct gd32_saibuf_s *bfcontainer;
  irqstate_t flags;
  bool final;

  for (; ; )
    {
      flags = enter_critical_section();
      bfcontainer = (struct gd32_saibuf_s *)sq_remfirst(&priv->done);
      if (bfcontainer == NULL)
        {
          leave_critical_section(flags);
          break;
        }

      final = (bfcontainer->apb->flags & AUDIO_APB_FINAL) != 0;
      if (final && sq_empty(&priv->act) && sq_empty(&priv->pend))
        {
          i2sinfo("SAI%u: end of stream\n", priv->port);
          gd32_sai_hwstop(priv);
        }

      leave_critical_section(flags);

      bfcontainer->callback(&priv->dev, bfcontainer->apb,
                            bfcontainer->arg, bfcontainer->result);
      apb_free(bfcontainer->apb);
      gd32_sai_buf_free(priv, bfcontainer);
    }
}

/****************************************************************************
 * Name: gd32_sai_start
 *
 * Description:
 *   Configure the audio block for the current format and start sending
 *   the queued buffers.
 *
 ****************************************************************************/

static int gd32_sai_start(struct gd32_sai_s *priv)
{
  irqstate_t flags;
  uint32_t clkbits;
  uint32_t cfg0;
  int ret;

  ret = gd32_sai_setclock(priv, &clkbits);
  if (ret < 0)
    {
      return ret;
    }

  /* Master transmitter, polymorphic protocol, MSB first, the receiver
   * sampling on the rising edge of SCK (SAMPEDGE), as in the SAI example
   * of the GD32H77x/78x firmware library.  MCLK, when wired, runs from
   * here on, before FS and SCK.
   */

  cfg0 = SAI_CFG0_OPTMOD_MASTERTX | SAI_CFG0_PROT_POLYMORPHIC |
         SAI_CFG0_SAMPEDGE | SAI_CFG0_SYNCMOD_ASYNC | clkbits |
         (priv->datalen == 32 ? SAI_CFG0_DATAWD_32BIT :
                                SAI_CFG0_DATAWD_16BIT) |
         (priv->channels == 1 ? SAI_CFG0_MONO : 0) |
         (priv->mclk_pin != 0 ? SAI_CFG0_MCLKEN : 0);

  flags = enter_critical_section();

  if (priv->running)
    {
      gd32_sai_hwstop(priv);
    }

  /* The block is configured while SAIEN is clear.  The DMA channel is
   * started after the configuration, then the block is enabled.
   */

  gd32_sai_putreg(priv, GD32H7_SAI_CFG0_OFFSET(priv->block), cfg0);
  gd32_sai_putreg(priv, GD32H7_SAI_CFG1_OFFSET(priv->block),
                  SAI_CFG1_FFTH_HALF | SAI_CFG1_FLUSH);
  gd32_sai_putreg(priv, GD32H7_SAI_FCFG_OFFSET(priv->block),
                  SAI_FCFG_FWD(2 * priv->datalen) |
                  SAI_FCFG_FSAWD(priv->datalen) | SAI_FCFG_FSFUNC |
                  priv->fsost);
  gd32_sai_putreg(priv, GD32H7_SAI_SCFG_OFFSET(priv->block),
                  SAI_SCFG_SLOTWD_DATA | SAI_SCFG_SLOTNUM(2) |
                  SAI_SCFG_SLOTAV(3));
  gd32_sai_putreg(priv, GD32H7_SAI_INTEN_OFFSET(priv->block), 0);
  gd32_sai_putreg(priv, GD32H7_SAI_INTC_OFFSET(priv->block),
                  SAI_INTC_ALL);

  priv->running = true;
  gd32_sai_txdma_setup(priv);
  gd32_sai_modifyreg(priv, GD32H7_SAI_CFG0_OFFSET(priv->block), 0,
                     SAI_CFG0_DMAEN);
  gd32_sai_modifyreg(priv, GD32H7_SAI_CFG0_OFFSET(priv->block), 0,
                     SAI_CFG0_SAIEN);

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: gd32_sai_cleanup
 *
 * Description:
 *   Return every queued buffer to its owner, the last one marked
 *   AUDIO_APB_FINAL.
 *
 ****************************************************************************/

static void gd32_sai_cleanup(struct gd32_sai_s *priv)
{
  struct gd32_saibuf_s *bfcontainer;
  sq_queue_t all;
  irqstate_t flags;

  sq_init(&all);

  flags = enter_critical_section();
  sq_cat(&priv->done, &all);
  sq_cat(&priv->act, &all);
  sq_cat(&priv->pend, &all);
  leave_critical_section(flags);

  while ((bfcontainer = (struct gd32_saibuf_s *)sq_remfirst(&all)) !=
         NULL)
    {
      if (sq_empty(&all))
        {
          bfcontainer->apb->flags |= AUDIO_APB_FINAL;
        }

      bfcontainer->callback(&priv->dev, bfcontainer->apb,
                            bfcontainer->arg, OK);
      apb_free(bfcontainer->apb);
      gd32_sai_buf_free(priv, bfcontainer);
    }
}

/****************************************************************************
 * Name: gd32_sai_txchannels
 ****************************************************************************/

static int gd32_sai_txchannels(struct i2s_dev_s *dev, uint8_t channels)
{
  struct gd32_sai_s *priv = (struct gd32_sai_s *)dev;

  if (channels != 1 && channels != 2)
    {
      i2serr("ERROR: SAI%u: %u channels not supported\n", priv->port,
             channels);
      return -EINVAL;
    }

  priv->channels = channels;
  return OK;
}

/****************************************************************************
 * Name: gd32_sai_txsamplerate
 *
 * Returned Value:
 *   The bit rate on SCK, or a negated errno value.
 *
 ****************************************************************************/

static int32_t gd32_sai_txsamplerate(struct i2s_dev_s *dev, uint32_t rate)
{
  struct gd32_sai_s *priv = (struct gd32_sai_s *)dev;
  uint32_t clkbits;
  int ret;

  priv->samplerate = rate;
  ret = gd32_sai_setclock(priv, &clkbits);
  if (ret < 0)
    {
      return ret;
    }

  return priv->actual * 2 * priv->datalen;
}

/****************************************************************************
 * Name: gd32_sai_txdatawidth
 ****************************************************************************/

static int32_t gd32_sai_txdatawidth(struct i2s_dev_s *dev, int bits)
{
  struct gd32_sai_s *priv = (struct gd32_sai_s *)dev;

  if (bits != 16 && bits != 32)
    {
      i2serr("ERROR: SAI%u: %d-bit samples not supported\n", priv->port,
             bits);
      return -EINVAL;
    }

  priv->datalen = bits;
  return OK;
}

/****************************************************************************
 * Name: gd32_sai_send
 *
 * Description:
 *   Queue an audio buffer.  The callback runs on the high priority work
 *   queue once the buffer is sent.  The timeout is not supported.
 *
 ****************************************************************************/

static int gd32_sai_send(struct i2s_dev_s *dev, struct ap_buffer_s *apb,
                         i2s_callback_t callback, void *arg,
                         uint32_t timeout)
{
  struct gd32_sai_s *priv = (struct gd32_sai_s *)dev;
  struct gd32_saibuf_s *bfcontainer;
  irqstate_t flags;
  int ret;

  DEBUGASSERT(priv != NULL && apb != NULL && callback != NULL);
  i2sinfo("apb=%p nbytes=%d\n", apb, apb->nbytes - apb->curbyte);

  bfcontainer = gd32_sai_buf_allocate(priv);
  if (bfcontainer == NULL)
    {
      return -EINTR;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      gd32_sai_buf_free(priv, bfcontainer);
      return ret;
    }

  /* Clients such as cs4344.c and i2schar.c never send AUDIOIOC_START: the
   * first buffer starts the block, and the end of the stream stops it.
   */

  if (!priv->running)
    {
      ret = gd32_sai_start(priv);
      if (ret < 0)
        {
          nxmutex_unlock(&priv->lock);
          gd32_sai_buf_free(priv, bfcontainer);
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
  gd32_sai_txdma_setup(priv);
  leave_critical_section(flags);

  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: gd32_sai_ioctl
 ****************************************************************************/

static int gd32_sai_ioctl(struct i2s_dev_s *dev, int cmd, unsigned long arg)
{
  struct gd32_sai_s *priv = (struct gd32_sai_s *)dev;
  struct audio_buf_desc_s *bufdesc;
  irqstate_t flags;
  int ret = -ENOTTY;

  switch (cmd)
    {
      case AUDIOIOC_START:
        i2sinfo("SAI%u: start\n", priv->port);
        ret = priv->running ? OK : gd32_sai_start(priv);
        break;

#ifndef CONFIG_AUDIO_EXCLUDE_STOP
      case AUDIOIOC_STOP:
        i2sinfo("SAI%u: stop\n", priv->port);
        flags = enter_critical_section();
        gd32_sai_hwstop(priv);
        leave_critical_section(flags);
        gd32_sai_cleanup(priv);
        ret = OK;
        break;
#endif

#ifndef CONFIG_AUDIO_EXCLUDE_PAUSE_RESUME
      /* While paused the DMA requests are off and the block sends zeros
       * (mute mode) instead of the FIFO underrun.
       */

      case AUDIOIOC_PAUSE:
        flags = enter_critical_section();
        gd32_sai_modifyreg(priv, GD32H7_SAI_CFG1_OFFSET(priv->block), 0,
                           SAI_CFG1_MT);
        gd32_sai_modifyreg(priv, GD32H7_SAI_CFG0_OFFSET(priv->block),
                           SAI_CFG0_DMAEN, 0);
        leave_critical_section(flags);
        ret = OK;
        break;

      case AUDIOIOC_RESUME:
        flags = enter_critical_section();
        if (priv->running)
          {
            gd32_sai_modifyreg(priv, GD32H7_SAI_CFG0_OFFSET(priv->block),
                               0, SAI_CFG0_DMAEN);
          }

        gd32_sai_modifyreg(priv, GD32H7_SAI_CFG1_OFFSET(priv->block),
                           SAI_CFG1_MT, 0);
        leave_critical_section(flags);
        ret = OK;
        break;
#endif

      case AUDIOIOC_SHUTDOWN:
        flags = enter_critical_section();
        gd32_sai_hwstop(priv);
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
 * Name: gd32_saibus_initialize
 *
 * Description:
 *   Initialize an audio block of a SAI as a master transmitter.  See
 *   gd32h7_sai.h.
 *
 ****************************************************************************/

struct i2s_dev_s *gd32_saibus_initialize(int port)
{
  struct gd32_sai_s *priv;
  int i;

  switch (port)
    {
#ifdef CONFIG_GD32H7_SAI0
      case 0:
        priv = &g_sai0dev;
        break;
#endif
#ifdef CONFIG_GD32H7_SAI1
      case 1:
        priv = &g_sai1dev;
        break;
#endif
#ifdef CONFIG_GD32H7_SAI2
      case 2:
        priv = &g_sai2dev;
        break;
#endif
#ifdef CONFIG_GD32H7_SAI3
      case 3:
        priv = &g_sai3dev;
        break;
#endif
      default:
        i2serr("ERROR: SAI%d not enabled\n", port);
        return NULL;
    }

  if (priv->initialized)
    {
      return &priv->dev;
    }

  priv->dma = gd32_dma_channel_alloc(priv->dmareq);
  if (priv->dma == NULL)
    {
      i2serr("ERROR: SAI%d: no free DMA channel\n", port);
      return NULL;
    }

  /* Select the kernel clock, then enable and reset the SAI */

  modifyreg32(GD32H7_RCU_CFG2, priv->sel_mask, priv->sel_val);
  modifyreg32(GD32H7_RCU_APB2EN, 0, priv->rcu_bit);
  modifyreg32(GD32H7_RCU_APB2RST, 0, priv->rcu_bit);
  modifyreg32(GD32H7_RCU_APB2RST, priv->rcu_bit, 0);

  gd32_gpio_config(priv->sck_pin);
  gd32_gpio_config(priv->fs_pin);
  gd32_gpio_config(priv->sd_pin);
  if (priv->mclk_pin != 0)
    {
      gd32_gpio_config(priv->mclk_pin);
    }

  sq_init(&priv->pend);
  sq_init(&priv->act);
  sq_init(&priv->done);

  priv->freelist = NULL;
  nxsem_init(&priv->bufsem, 0, CONFIG_GD32H7_SAI_MAXINFLIGHT);
  for (i = 0; i < CONFIG_GD32H7_SAI_MAXINFLIGHT; i++)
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

#endif /* CONFIG_GD32H7_SAI */
