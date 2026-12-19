/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_adc.c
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

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/analog/adc.h>
#include <nuttx/analog/ioctl.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_adc.h"
#include "gd32h7_dma.h"
#include "gd32h7_trigsel.h"
#include "hardware/gd32h7_adc.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_ADC

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The ADC kernel clock is the AHB clock divided by CONFIG_GD32H7_ADC_CLKDIV
 * (synchronous clock mode).  ADC0 and ADC1 run at most at 72 MHz and ADC2
 * at 80 MHz.
 */

#define GD32_ADC_CLOCK  (BOARD_HCLK_FREQUENCY / CONFIG_GD32H7_ADC_CLKDIV)

#if (CONFIG_GD32H7_ADC_CLKDIV & 1) != 0
#  error "CONFIG_GD32H7_ADC_CLKDIV must be even (2, 4, ... 16)"
#endif

#if (defined(CONFIG_GD32H7_ADC0) || defined(CONFIG_GD32H7_ADC1)) && \
    GD32_ADC_CLOCK > 72000000
#  error "ADC0/ADC1 clock above 72 MHz: increase CONFIG_GD32H7_ADC_CLKDIV"
#endif

#if defined(CONFIG_GD32H7_ADC2) && GD32_ADC_CLOCK > 80000000
#  error "ADC2 clock above 80 MHz: increase CONFIG_GD32H7_ADC_CLKDIV"
#endif

/* Data resolution.  DRES counts down from 14 bits on ADC0/ADC1 and from
 * 12 bits on ADC2, two bits per step.
 */

#if defined(CONFIG_GD32H7_ADC_RES_14BIT)
#  define GD32_ADC_RESOLUTION  14
#elif defined(CONFIG_GD32H7_ADC_RES_10BIT)
#  define GD32_ADC_RESOLUTION  10
#elif defined(CONFIG_GD32H7_ADC_RES_8BIT)
#  define GD32_ADC_RESOLUTION  8
#elif defined(CONFIG_GD32H7_ADC_RES_6BIT)
#  define GD32_ADC_RESOLUTION  6
#else
#  define GD32_ADC_RESOLUTION  12
#endif

#define GD32_ADC01_DRES  ADC_CTL0_DRES((14 - GD32_ADC_RESOLUTION) / 2)
#define GD32_ADC2_DRES   ADC_CTL0_DRES((12 - GD32_ADC_RESOLUTION) / 2)

/* Sample time of every entry of the sequence, in ADC clock cycles minus
 * 3.5 (ADC0/ADC1) or 2.5 (ADC2).
 */

#if CONFIG_GD32H7_ADC_SAMPLETIME > ADC_RSMP_MAX_ADC2
#  error "CONFIG_GD32H7_ADC_SAMPLETIME is out of range"
#endif

/* The calibration takes 1082 ADC clock cycles on ADC0/ADC1 and 46 on ADC2
 * (about 22 us at 50 MHz).  Give it up to 10 ms.
 */

#define GD32_ADC_CAL_TIMEOUT_US  10000

/* Settling time after ADCON is set: the user manual asks for 14 ADC clock
 * cycles, the datasheet gives tSTAB = 1 us.
 */

#define GD32_ADC_STAB_US  10

/* Without DMA the sequence is converted one channel per trigger
 * (discontinuous mode, DISNUM = 0).  A whole sequence converted by one
 * trigger would need the interrupt to read every result within one
 * conversion time (about 5 us with the defaults), which the interrupt
 * latency does not guarantee: the results would be lost to an overrun.
 *
 * With the software trigger the interrupt reads each result and then
 * starts the next conversion.  With the timer trigger every timer period
 * converts the next channel; the trigger source is either TRIGSEL or
 * SWRCST, never both (ETMRC, user manual table 20-4).
 *
 * With DMA every trigger converts the whole sequence and a circular DMA
 * channel moves each result to a buffer that holds 2 * NSEQ sequences.
 * The half and full transfer interrupts pass one half of the buffer to the
 * upper half driver while the DMA fills the other.
 */

#ifdef CONFIG_GD32H7_ADC_DMA
#  define GD32_ADC_DMA_NSEQ    CONFIG_GD32H7_ADC_DMA_NSEQ
#  define GD32_ADC_DMA_BUFLEN  (2 * GD32_ADC_DMA_NSEQ * GD32H7_ADC_MAX_SAMPLES)
#  define GD32_ADC_INTS        ADC_CTL0_ROVFIE
#  define GD32_ADC_CTL0_MODE   ADC_CTL0_SM
#else
#  define GD32_ADC_INTS        (ADC_CTL0_EOCIE | ADC_CTL0_ROVFIE)
#  define GD32_ADC_CTL0_MODE   (ADC_CTL0_SM | ADC_CTL0_DISRC)
#endif

#ifdef CONFIG_GD32H7_ADC_TIMTRIG
#  ifdef CONFIG_GD32H7_ADC_TIMTRIG_TIMER6
#    define GD32_ADC_TIMER  6
#    define GD32_ADC_TRGO   TRIGSEL_INPUT_TIMER6_TRGO0
#  else
#    define GD32_ADC_TIMER  5
#    define GD32_ADC_TRGO   TRIGSEL_INPUT_TIMER5_TRGO0
#  endif
#endif

/* ADC0 and ADC1 share one interrupt line */

#if defined(CONFIG_GD32H7_ADC0) || defined(CONFIG_GD32H7_ADC1)
#  define GD32_ADC_HAVE_ADC01
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_adc_s
{
  const struct adc_callback_s *cb;  /* Upper half callback */
  uint32_t base;                    /* ADC base address */
  uint32_t clkbase;                 /* Base of the ADC owning SYNCCTL */
  uint32_t rcu_en;                  /* APB2EN bits to enable */
  uint32_t rcu_rst;                 /* APB2RST bit of this ADC */
  uint32_t dres;                    /* CTL0.DRES value */
  int      irq;                     /* Interrupt number */
  uint8_t  trgtarget;               /* TRIGSEL target of the sequence */
  bool     calmod;                  /* Offset-only calibration available */
  bool     enabled;                 /* The ADC is powered up */
  uint8_t  intf;                    /* ADC number */
  uint8_t  nchannels;               /* Length of the routine sequence */
  uint8_t  current;                 /* Rank of the running conversion */
  bool     busy;                    /* A sequence is being converted */
  bool     timtrig;                 /* Counted as a user of the timer */
  uint8_t  chanlist[GD32H7_ADC_MAX_SAMPLES];
#ifdef CONFIG_GD32H7_ADC_DMA
  uint8_t  dmareq;                  /* DMAMUX request of this ADC */
  DMA_HANDLE dma;                   /* DMA channel, NULL when closed */
  uint32_t *dmabuf;                 /* Circular buffer of results */
  uint32_t  ndata;                  /* Results in the whole buffer */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Helpers */

static void adc_set_rank(struct gd32_adc_s *priv, uint8_t rank,
                         uint8_t channel);
static int  adc_calibrate(struct gd32_adc_s *priv);
static void adc_process(struct adc_dev_s *dev);
static int  adc_interrupt(int irq, void *context, void *arg);
#ifdef CONFIG_GD32H7_ADC_DMA
static void adc_dma_callback(DMA_HANDLE handle, uint8_t status, void *arg);
static int  adc_dma_start(struct adc_dev_s *dev);
static void adc_dma_stop(struct gd32_adc_s *priv);
#endif

/* ADC driver methods */

static int  adc_bind(struct adc_dev_s *dev,
                     const struct adc_callback_s *callback);
static void adc_reset(struct adc_dev_s *dev);
static int  adc_setup(struct adc_dev_s *dev);
static void adc_shutdown(struct adc_dev_s *dev);
static void adc_rxint(struct adc_dev_s *dev, bool enable);
static int  adc_ioctl(struct adc_dev_s *dev, int cmd, unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct adc_ops_s g_adcops =
{
  .ao_bind       = adc_bind,
  .ao_reset      = adc_reset,
  .ao_setup      = adc_setup,
  .ao_shutdown   = adc_shutdown,
  .ao_rxint      = adc_rxint,
  .ao_ioctl      = adc_ioctl,
};

/* DMA buffers.  The DMA reaches neither the ITCM nor the DTCM, so they
 * stay in .bss (AXI SRAM).  Lines are 32 bytes: aligning the buffer keeps
 * the cache maintenance off other data.
 */

#ifdef CONFIG_GD32H7_ADC_DMA
#  ifdef CONFIG_GD32H7_ADC0
static uint32_t g_adc0dmabuf[GD32_ADC_DMA_BUFLEN] aligned_data(32);
#  endif
#  ifdef CONFIG_GD32H7_ADC1
static uint32_t g_adc1dmabuf[GD32_ADC_DMA_BUFLEN] aligned_data(32);
#  endif
#  ifdef CONFIG_GD32H7_ADC2
static uint32_t g_adc2dmabuf[GD32_ADC_DMA_BUFLEN] aligned_data(32);
#  endif
#endif

#ifdef CONFIG_GD32H7_ADC0
static struct gd32_adc_s g_adc0priv =
{
  .base          = GD32H7_ADC0_BASE,
  .clkbase       = GD32H7_ADC0_BASE,
  .rcu_en        = RCU_APB2EN_ADC0EN,
  .rcu_rst       = RCU_APB2RST_ADC0RST,
  .dres          = GD32_ADC01_DRES,
  .irq           = GD32H7_IRQ_ADC0_1,
  .trgtarget     = TRIGSEL_OUTPUT_ADC0_ROUTRG,
  .calmod        = true,
  .intf          = 0,
#ifdef CONFIG_GD32H7_ADC_DMA
  .dmareq        = DMAMUX_REQ_ADC0,
  .dmabuf        = g_adc0dmabuf,
#endif
};

static struct adc_dev_s g_adc0dev =
{
  .ad_ops        = &g_adcops,
  .ad_priv       = &g_adc0priv,
};
#endif

#ifdef CONFIG_GD32H7_ADC1

/* The clock of ADC1 is the clock of ADC0: both must be enabled and the
 * prescaler is the one of ADC0.
 */

static struct gd32_adc_s g_adc1priv =
{
  .base          = GD32H7_ADC1_BASE,
  .clkbase       = GD32H7_ADC0_BASE,
  .rcu_en        = RCU_APB2EN_ADC0EN | RCU_APB2EN_ADC1EN,
  .rcu_rst       = RCU_APB2RST_ADC1RST,
  .dres          = GD32_ADC01_DRES,
  .irq           = GD32H7_IRQ_ADC0_1,
  .trgtarget     = TRIGSEL_OUTPUT_ADC1_ROUTRG,
  .calmod        = true,
  .intf          = 1,
#ifdef CONFIG_GD32H7_ADC_DMA
  .dmareq        = DMAMUX_REQ_ADC1,
  .dmabuf        = g_adc1dmabuf,
#endif
};

static struct adc_dev_s g_adc1dev =
{
  .ad_ops        = &g_adcops,
  .ad_priv       = &g_adc1priv,
};
#endif

#ifdef CONFIG_GD32H7_ADC2
static struct gd32_adc_s g_adc2priv =
{
  .base          = GD32H7_ADC2_BASE,
  .clkbase       = GD32H7_ADC2_BASE,
  .rcu_en        = RCU_APB2EN_ADC2EN,
  .rcu_rst       = RCU_APB2RST_ADC2RST,
  .dres          = GD32_ADC2_DRES,
  .irq           = GD32H7_IRQ_ADC2,
  .trgtarget     = TRIGSEL_OUTPUT_ADC2_ROUTRG,
  .calmod        = false,
  .intf          = 2,
#ifdef CONFIG_GD32H7_ADC_DMA
  .dmareq        = DMAMUX_REQ_ADC2,
  .dmabuf        = g_adc2dmabuf,
#endif
};

static struct adc_dev_s g_adc2dev =
{
  .ad_ops        = &g_adcops,
  .ad_priv       = &g_adc2priv,
};
#endif

/* Number of open devices on the shared ADC0/ADC1 interrupt */

#ifdef GD32_ADC_HAVE_ADC01
static uint8_t g_adc01_nopen;
#endif

/* Number of open devices paced by the trigger timer */

#ifdef CONFIG_GD32H7_ADC_TIMTRIG
static uint8_t g_adc_timer_nopen;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: adc_set_rank
 *
 * Description:
 *   Put one channel at the given rank of the routine sequence, with the
 *   configured sample time.  Rank 0 is in the low half of RSQ8; from rank 1
 *   on there are two entries per register: ranks 1 and 2 in RSQ7, ... and
 *   rank 15 in the low half of RSQ0.
 *
 ****************************************************************************/

static void adc_set_rank(struct gd32_adc_s *priv, uint8_t rank,
                         uint8_t channel)
{
  uint32_t regaddr;
  uint32_t shift;
  uint32_t entry;

  if (rank == 0)
    {
      regaddr = GD32H7_ADC_RSQ(priv->base, 8);
      shift   = 0;
    }
  else
    {
      regaddr = GD32H7_ADC_RSQ(priv->base, 8 - (rank + 1) / 2);
      shift   = ((rank - 1) & 1) * ADC_RSQ_ENTRY_SHIFT;
    }

  entry = (channel << ADC_RSQX_RSQN_SHIFT) |
          (CONFIG_GD32H7_ADC_SAMPLETIME << ADC_RSQX_RSMPN_SHIFT);

  modifyreg32(regaddr, (ADC_RSQX_RSQN_MASK | ADC_RSQX_RSMPN_MASK) << shift,
              entry << shift);
}

/****************************************************************************
 * Name: adc_calibrate
 *
 * Description:
 *   Run the foreground calibration.  The ADC must be on (ADCON = 1).  The
 *   calibration factor is kept until the ADC is powered off, so this runs
 *   on every open.
 *
 ****************************************************************************/

static int adc_calibrate(struct gd32_adc_s *priv)
{
  uint32_t ctl1 = GD32H7_ADC_CTL1(priv->base);
  int timeout;

  /* One calibration pass.  ADC0/ADC1 of the GD32H73x/75x support the
   * offset-only mode that the user manual recommends; ADC2 only has the
   * offset + mismatch mode.  The GD32H77x/78x has no mode selection.
   */

#ifdef ADC_CTL1_CALMOD
  modifyreg32(ctl1, ADC_CTL1_CALNUM_MASK | ADC_CTL1_CALMOD,
              ADC_CTL1_CALNUM(0) | (priv->calmod ? ADC_CTL1_CALMOD : 0));
#else
  modifyreg32(ctl1, ADC_CTL1_CALNUM_MASK, ADC_CTL1_CALNUM(0));
#endif

  /* Reset the calibration, then calibrate */

  modifyreg32(ctl1, 0, ADC_CTL1_RSTCLB);
  for (timeout = GD32_ADC_CAL_TIMEOUT_US;
       (getreg32(ctl1) & ADC_CTL1_RSTCLB) != 0; timeout--)
    {
      if (timeout <= 0)
        {
          return -ETIMEDOUT;
        }

      up_udelay(1);
    }

  modifyreg32(ctl1, 0, ADC_CTL1_CLB);
  for (timeout = GD32_ADC_CAL_TIMEOUT_US;
       (getreg32(ctl1) & ADC_CTL1_CLB) != 0; timeout--)
    {
      if (timeout <= 0)
        {
          return -ETIMEDOUT;
        }

      up_udelay(1);
    }

  return OK;
}

/****************************************************************************
 * Name: adc_process
 *
 * Description:
 *   Handle the pending events of one ADC.  EOC is set at the end of every
 *   conversion (EOCM = 1) and is cleared by reading ADC_RDATA.  The value
 *   is passed to the upper half driver and, with the software trigger, the
 *   conversion of the next channel of the sequence is started.
 *
 ****************************************************************************/

static void adc_process(struct adc_dev_s *dev)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  uint32_t stat;
#ifndef CONFIG_GD32H7_ADC_DMA
  int32_t  data;
#endif

  if (!priv->enabled)
    {
      return;
    }

  stat = getreg32(GD32H7_ADC_STAT(priv->base));

#ifdef CONFIG_GD32H7_ADC_DMA
  /* The DMA reads the results.  Only an overrun interrupts: the DMA did
   * not read a result in time.  The ADC is stalled with its sequencer back
   * at rank 0, so the DMA restarts at the beginning of the buffer before
   * ROVF is cleared, and the results of the unfinished half are dropped.
   */

  if ((stat & ADC_STAT_ROVF) != 0)
    {
      adc_dma_stop(priv);
      getreg32(GD32H7_ADC_RDATA(priv->base));
      adc_dma_start(dev);
      putreg32(~(ADC_STAT_ROVF | ADC_STAT_EOC), GD32H7_ADC_STAT(priv->base));
      awarn("WARNING: ADC%u overrun\n", priv->intf);
    }
#else
  if ((stat & (ADC_STAT_EOC | ADC_STAT_ROVF)) == ADC_STAT_EOC)
    {
      data = getreg32(GD32H7_ADC_RDATA(priv->base)) & ADC_RDATA_MASK;

      /* A conversion that ends between the read of STAT and the read of
       * RDATA replaces the data and sets ROVF: the value read is then the
       * one of the next channel.  Reading RDATA clears EOC, so a later
       * conversion cannot set ROVF: check it again now.
       */

      stat = getreg32(GD32H7_ADC_STAT(priv->base));
      if ((stat & ADC_STAT_ROVF) == 0)
        {
          if (priv->cb != NULL && priv->cb->au_receive != NULL)
            {
              priv->cb->au_receive(dev, priv->chanlist[priv->current],
                                   data);
            }

          if (++priv->current >= priv->nchannels)
            {
              priv->current = 0;
              priv->busy    = false;
            }
#ifndef CONFIG_GD32H7_ADC_TIMTRIG
          else
            {
              modifyreg32(GD32H7_ADC_CTL1(priv->base), 0, ADC_CTL1_SWRCST);
            }
#endif
        }
    }

  /* Routine data register overflow: a conversion finished before the
   * previous one was read.  The ADC resets its sequencer to the first
   * channel and stalls until ROVF is cleared (user manual 20.4.12), so the
   * pending result, whose channel is unknown, is dropped and the sequence
   * starts over.  The flags are cleared by writing 0.
   */

  if ((stat & ADC_STAT_ROVF) != 0)
    {
      getreg32(GD32H7_ADC_RDATA(priv->base));
      putreg32(~(ADC_STAT_ROVF | ADC_STAT_EOC), GD32H7_ADC_STAT(priv->base));
      priv->current = 0;
      priv->busy    = false;
      awarn("WARNING: ADC%u overrun\n", priv->intf);
    }
#endif
}

#ifdef CONFIG_GD32H7_ADC_DMA
/****************************************************************************
 * Name: adc_dma_callback
 *
 * Description:
 *   DMA interrupt: pass the half of the buffer that the DMA just filled to
 *   the upper half driver.  The buffer holds whole sequences, so the
 *   position of a result gives its channel.
 *
 ****************************************************************************/

static void adc_dma_callback(DMA_HANDLE handle, uint8_t status, void *arg)
{
  struct adc_dev_s *dev = (struct adc_dev_s *)arg;
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  uint32_t half = priv->ndata / 2;
  uint32_t first;
  uint32_t i;
  int pass;

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      awarn("WARNING: ADC%u DMA error 0x%02x\n", priv->intf, status);
      return;
    }

  /* Both flags set: the handler is late and the first half is already
   * being overwritten.  Pass both halves, in order.
   */

  for (pass = 0; pass < 2; pass++)
    {
      if (pass == 0 && (status & DMA_STATUS_HALF) != 0)
        {
          first = 0;
        }
      else if (pass == 1 && (status & DMA_STATUS_FULL) != 0)
        {
          first = half;
        }
      else
        {
          continue;
        }

      up_invalidate_dcache((uintptr_t)&priv->dmabuf[first],
                           (uintptr_t)&priv->dmabuf[first + half]);

      if (priv->cb == NULL || priv->cb->au_receive == NULL)
        {
          continue;
        }

      for (i = 0; i < half; i++)
        {
          priv->cb->au_receive(dev, priv->chanlist[i % priv->nchannels],
                               priv->dmabuf[first + i] & ADC_RDATA_MASK);
        }
    }
}

/****************************************************************************
 * Name: adc_dma_start
 *
 * Description:
 *   Start the circular DMA transfer at the beginning of the buffer and
 *   enable the DMA requests of the ADC.
 *
 ****************************************************************************/

static int adc_dma_start(struct adc_dev_s *dev)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  struct gd32_dma_config_s cfg;
  int ret;

  cfg.paddr = GD32H7_ADC_RDATA(priv->base);
  cfg.maddr = (uintptr_t)priv->dmabuf;
  cfg.ndata = priv->ndata;
  cfg.ctl   = DMA_CHCTL_TM_P2M | DMA_CHCTL_CMEN | DMA_CHCTL_MNAGA |
              DMA_CHCTL_PWIDTH_32BIT | DMA_CHCTL_MWIDTH_32BIT |
              DMA_CHCTL_PRIO_HIGH;
  cfg.fctl  = 0;

  ret = gd32_dma_setup(priv->dma, &cfg);
  if (ret < 0)
    {
      return ret;
    }

  gd32_dma_start(priv->dma, adc_dma_callback, dev, true);

  /* DDM: keep requesting after the last transfer of the buffer, which a
   * circular transfer needs.
   */

  modifyreg32(GD32H7_ADC_CTL1(priv->base), 0, ADC_CTL1_DMA | ADC_CTL1_DDM);
  return OK;
}

/****************************************************************************
 * Name: adc_dma_stop
 ****************************************************************************/

static void adc_dma_stop(struct gd32_adc_s *priv)
{
  modifyreg32(GD32H7_ADC_CTL1(priv->base), ADC_CTL1_DMA | ADC_CTL1_DDM, 0);
  gd32_dma_stop(priv->dma);
}
#endif

/****************************************************************************
 * Name: adc_interrupt
 *
 * Description:
 *   ADC interrupt handler.  The ADC0/ADC1 line serves both converters.
 *
 ****************************************************************************/

static int adc_interrupt(int irq, void *context, void *arg)
{
#ifdef GD32_ADC_HAVE_ADC01
  if (irq == GD32H7_IRQ_ADC0_1)
    {
#  ifdef CONFIG_GD32H7_ADC0
      adc_process(&g_adc0dev);
#  endif
#  ifdef CONFIG_GD32H7_ADC1
      adc_process(&g_adc1dev);
#  endif
      return OK;
    }
#endif

#ifdef CONFIG_GD32H7_ADC2
  if (irq == GD32H7_IRQ_ADC2)
    {
      adc_process(&g_adc2dev);
    }
#endif

  return OK;
}

/****************************************************************************
 * Name: adc_bind
 *
 * Description:
 *   Bind the upper half driver callbacks to the lower half implementation.
 *
 ****************************************************************************/

static int adc_bind(struct adc_dev_s *dev,
                    const struct adc_callback_s *callback)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;

  DEBUGASSERT(priv != NULL);
  priv->cb = callback;

  return OK;
}

/****************************************************************************
 * Name: adc_reset
 *
 * Description:
 *   Reset and configure the ADC.  The upper half calls this once, when the
 *   device is registered.  The ADC is left powered off.
 *
 ****************************************************************************/

static void adc_reset(struct adc_dev_s *dev)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  irqstate_t flags;
  int i;

  flags = enter_critical_section();

  /* Enable the bus clock and reset the converter.  ADC1 also needs the
   * clock of ADC0.  Resetting ADC0 also resets the clock setting of ADC1,
   * so ADC1 only resets itself.
   */

  modifyreg32(GD32H7_RCU_APB2EN, 0, priv->rcu_en);
  modifyreg32(GD32H7_RCU_APB2RST, 0, priv->rcu_rst);
  modifyreg32(GD32H7_RCU_APB2RST, priv->rcu_rst, 0);

  priv->enabled = false;
  priv->busy    = false;
  priv->current = 0;

  /* Synchronous clock: CK_ADC = HCLK / CONFIG_GD32H7_ADC_CLKDIV */

  modifyreg32(GD32H7_ADC_SYNCCTL(priv->clkbase),
              ADC_SYNCCTL_ADCSCK_MASK | ADC_SYNCCTL_ADCCK_MASK,
              ADC_SYNCCTL_ADCSCK_DIV(CONFIG_GD32H7_ADC_CLKDIV));

  /* Scan mode, one conversion per trigger (the whole sequence with DMA),
   * and the resolution
   */

  putreg32(GD32_ADC_CTL0_MODE | priv->dres, GD32H7_ADC_CTL0(priv->base));

  /* Right aligned data, EOC after each conversion of the sequence and no
   * DMA.  The external trigger is enabled when the device is opened.
   */

  putreg32(ADC_CTL1_EOCM, GD32H7_ADC_CTL1(priv->base));

  /* Single-ended inputs and no oversampling */

  putreg32(0, GD32H7_ADC_DIFCTL(priv->base));
  putreg32(0, GD32H7_ADC_OVSAMPCTL(priv->base));

  /* The routine sequence */

  for (i = 0; i < priv->nchannels; i++)
    {
      adc_set_rank(priv, i, priv->chanlist[i]);
    }

  modifyreg32(GD32H7_ADC_RSQ(priv->base, 0), ADC_RSQ0_RL_MASK,
              ADC_RSQ0_RL(priv->nchannels));

  leave_critical_section(flags);

  ainfo("ADC%u: CK_ADC %lu Hz, %d bits, %u channels\n", priv->intf,
        (unsigned long)GD32_ADC_CLOCK, GD32_ADC_RESOLUTION,
        priv->nchannels);
}

/****************************************************************************
 * Name: adc_setup
 *
 * Description:
 *   Power up and calibrate the ADC and attach its interrupt.  Called when
 *   the device is opened.  The interrupts of the ADC are left disabled.
 *
 ****************************************************************************/

static int adc_setup(struct adc_dev_s *dev)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  uint32_t ctl0 = GD32H7_ADC_CTL0(priv->base);
  irqstate_t flags;
  int ret;

  modifyreg32(ctl0, ADC_CTL0_EOCIE | ADC_CTL0_ROVFIE | ADC_CTL0_WDE0IE |
              ADC_CTL0_EOICIE | ADC_CTL0_WDE1IE | ADC_CTL0_WDE2IE, 0);

  /* Power up the ADC and wait for it to settle (tSTAB = 1 us; the user
   * manual asks for 14 ADC clock cycles).
   */

  modifyreg32(GD32H7_ADC_CTL1(priv->base), 0, ADC_CTL1_ADCON);
  up_udelay(GD32_ADC_STAB_US);

  ret = adc_calibrate(priv);
  if (ret < 0)
    {
      aerr("ERROR: ADC%u calibration timed out\n", priv->intf);
      modifyreg32(GD32H7_ADC_CTL1(priv->base), ADC_CTL1_ADCON, 0);
      return ret;
    }

  /* The calibration leaves RDATA unread: without this read the first
   * conversion overruns.  Then discard any stale flag.
   */

  getreg32(GD32H7_ADC_RDATA(priv->base));
  putreg32(0, GD32H7_ADC_STAT(priv->base));

  flags = enter_critical_section();

#ifdef GD32_ADC_HAVE_ADC01
  if (priv->irq == GD32H7_IRQ_ADC0_1 && g_adc01_nopen++ > 0)
    {
      /* Already attached by the other converter */

      ret = OK;
    }
  else
#endif
    {
      ret = irq_attach(priv->irq, adc_interrupt, NULL);
      if (ret < 0)
        {
#ifdef GD32_ADC_HAVE_ADC01
          if (priv->irq == GD32H7_IRQ_ADC0_1)
            {
              g_adc01_nopen--;
            }
#endif

          leave_critical_section(flags);
          aerr("ERROR: Failed to attach IRQ %d: %d\n", priv->irq, ret);
          modifyreg32(GD32H7_ADC_CTL1(priv->base), ADC_CTL1_ADCON, 0);
          return ret;
        }

      up_enable_irq(priv->irq);
    }

  priv->enabled = true;
  priv->busy    = false;
  priv->current = 0;

#ifdef CONFIG_GD32H7_ADC_DMA
  /* The DMA must run before the first trigger: the buffer position of a
   * result gives its channel.
   */

  priv->ndata = 2 * GD32_ADC_DMA_NSEQ * priv->nchannels;
  priv->dma   = gd32_dma_channel_alloc(priv->dmareq);
  ret = priv->dma != NULL ? adc_dma_start(dev) : -EBUSY;
  if (ret < 0)
    {
      leave_critical_section(flags);
      aerr("ERROR: ADC%u: DMA not started: %d\n", priv->intf, ret);
      adc_shutdown(dev);
      return ret;
    }
#endif

#ifdef CONFIG_GD32H7_ADC_TIMTRIG
  /* Convert one channel on every rising edge of the timer output.  The
   * first device opened starts the timer.
   */

  modifyreg32(GD32H7_ADC_CTL1(priv->base), ADC_CTL1_ETMRC_MASK,
              ADC_CTL1_ETMRC_RISING);

  ret = gd32_trigsel_connect(priv->trgtarget, GD32_ADC_TRGO);
  if (ret >= 0 && g_adc_timer_nopen == 0)
    {
      ret = gd32_trgtimer_setup(GD32_ADC_TIMER,
                                CONFIG_GD32H7_ADC_TIMTRIG_RATE);
      if (ret >= 0)
        {
          gd32_trgtimer_start(GD32_ADC_TIMER);
        }
    }

  if (ret >= 0)
    {
      g_adc_timer_nopen++;
      priv->timtrig = true;
    }

  leave_critical_section(flags);

  if (ret < 0)
    {
      aerr("ERROR: ADC%u trigger timer: %d\n", priv->intf, ret);
      adc_shutdown(dev);
      return ret;
    }

  return OK;
#else
  leave_critical_section(flags);
  return OK;
#endif
}

/****************************************************************************
 * Name: adc_shutdown
 *
 * Description:
 *   Power the ADC down.  Called when the device is closed.  The bus clock
 *   stays on: the clock of ADC0 also feeds ADC1.
 *
 ****************************************************************************/

static void adc_shutdown(struct adc_dev_s *dev)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  irqstate_t flags;
  bool last = true;

  flags = enter_critical_section();

  modifyreg32(GD32H7_ADC_CTL0(priv->base),
              ADC_CTL0_EOCIE | ADC_CTL0_ROVFIE, 0);

#ifdef CONFIG_GD32H7_ADC_DMA
  if (priv->dma != NULL)
    {
      adc_dma_stop(priv);
      gd32_dma_channel_free(priv->dma);
      priv->dma = NULL;
    }
#endif

  modifyreg32(GD32H7_ADC_CTL1(priv->base),
              ADC_CTL1_ADCON | ADC_CTL1_SWRCST | ADC_CTL1_ETMRC_MASK, 0);
  priv->enabled = false;
  priv->busy    = false;
  priv->current = 0;

#ifdef CONFIG_GD32H7_ADC_TIMTRIG
  /* The last device closed stops the timer */

  if (priv->timtrig)
    {
      priv->timtrig = false;
      if (--g_adc_timer_nopen == 0)
        {
          gd32_trgtimer_stop(GD32_ADC_TIMER);
        }
    }
#endif

#ifdef GD32_ADC_HAVE_ADC01
  if (priv->irq == GD32H7_IRQ_ADC0_1)
    {
      last = (--g_adc01_nopen == 0);
    }
#endif

  if (last)
    {
      up_disable_irq(priv->irq);
      irq_detach(priv->irq);
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: adc_rxint
 *
 * Description:
 *   Enable or disable the end of conversion interrupt (without DMA) or the
 *   overrun interrupt (with DMA, whose interrupt delivers the results).
 *
 ****************************************************************************/

static void adc_rxint(struct adc_dev_s *dev, bool enable)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;

  if (enable)
    {
      modifyreg32(GD32H7_ADC_CTL0(priv->base), 0, GD32_ADC_INTS);
    }
  else
    {
      modifyreg32(GD32H7_ADC_CTL0(priv->base), GD32_ADC_INTS, 0);
    }
}

/****************************************************************************
 * Name: adc_ioctl
 *
 * Description:
 *   All ioctl calls are routed through this method.
 *
 ****************************************************************************/

static int adc_ioctl(struct adc_dev_s *dev, int cmd, unsigned long arg)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  irqstate_t flags;
  int ret = OK;

  switch (cmd)
    {
      case ANIOC_TRIGGER:
#ifdef CONFIG_GD32H7_ADC_TIMTRIG
        /* The timer triggers the conversions */

        UNUSED(flags);
        ret = -ENOTSUP;
#elif defined(CONFIG_GD32H7_ADC_DMA)
        /* Convert the whole routine sequence once; the DMA moves the
         * results.  They reach the upper half when half of the buffer is
         * full: after CONFIG_GD32H7_ADC_DMA_NSEQ triggers.
         */

        UNUSED(flags);
        modifyreg32(GD32H7_ADC_CTL1(priv->base), 0, ADC_CTL1_SWRCST);
#else
        /* Convert the whole routine sequence once.  The first channel is
         * started here, the others by the interrupt handler.  Powering
         * the ADC off (close) restarts the sequence at rank 0.
         */

        flags = enter_critical_section();
        if (priv->busy)
          {
            ret = -EBUSY;
          }
        else
          {
            priv->busy    = true;
            priv->current = 0;
            modifyreg32(GD32H7_ADC_CTL1(priv->base), 0, ADC_CTL1_SWRCST);
          }

        leave_critical_section(flags);
#endif
        break;

      case ANIOC_GET_NCHANNELS:
        ret = priv->nchannels;
        break;

      default:
        aerr("ERROR: Unknown cmd: %d\n", cmd);
        ret = -ENOTTY;
        break;
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_adc_initialize
 *
 * Description:
 *   Initialize one ADC for the routine sequence given by chanlist.
 *
 * Input Parameters:
 *   intf      - The ADC number: 0, 1 or 2
 *   chanlist  - The channels (0..20, or 0..21 on the GD32H77x/78x) to
 *               convert, in sequence order
 *   nchannels - Number of entries of chanlist (1..16)
 *
 * Returned Value:
 *   A valid ADC device structure reference on success; NULL on failure.
 *
 ****************************************************************************/

struct adc_dev_s *gd32_adc_initialize(int intf, const uint8_t *chanlist,
                                      int nchannels)
{
  struct adc_dev_s  *dev;
  struct gd32_adc_s *priv;
  int i;

  ainfo("intf: %d nchannels: %d\n", intf, nchannels);

  switch (intf)
    {
#ifdef CONFIG_GD32H7_ADC0
      case 0:
        dev = &g_adc0dev;
        break;
#endif
#ifdef CONFIG_GD32H7_ADC1
      case 1:
        dev = &g_adc1dev;
        break;
#endif
#ifdef CONFIG_GD32H7_ADC2
      case 2:
        dev = &g_adc2dev;
        break;
#endif
      default:
        aerr("ERROR: No such ADC interface: %d\n", intf);
        return NULL;
    }

  if (chanlist == NULL || nchannels < 1 ||
      nchannels > GD32H7_ADC_MAX_SAMPLES)
    {
      aerr("ERROR: Invalid channel list of %d channels\n", nchannels);
      return NULL;
    }

  for (i = 0; i < nchannels; i++)
    {
      if (chanlist[i] >= GD32H7_ADC_NCHANNELS)
        {
          aerr("ERROR: No such ADC channel: %u\n", chanlist[i]);
          return NULL;
        }
    }

  priv = (struct gd32_adc_s *)dev->ad_priv;
  memcpy(priv->chanlist, chanlist, nchannels);
  priv->nchannels = nchannels;
  priv->current   = 0;

  return dev;
}

#endif /* CONFIG_GD32H7_ADC */
