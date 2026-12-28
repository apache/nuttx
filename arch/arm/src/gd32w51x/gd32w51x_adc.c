/****************************************************************************
 * arch/arm/src/gd32w51x/gd32w51x_adc.c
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
#include <nuttx/analog/adc.h>
#include <nuttx/analog/ioctl.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32w51x_gpio.h"
#include "gd32w51x_adc.h"
#include "gd32w51x_clockconfig.h"
#include "gd32w51x_dma.h"
#include "hardware/gd32w51x_adc.h"
#include "hardware/gd32w51x_rcu.h"

#ifdef CONFIG_GD32W51X_ADC

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Select the smallest PCLK2 divider that keeps the ADC clock at or below
 * CONFIG_GD32W51X_ADC_CLOCK (Hz).
 */

#if GD32W51X_PCLK2_FREQ / 2 <= CONFIG_GD32W51X_ADC_CLOCK
#  define GD32_ADC_CLKDIV            ADC_CCTL_ADCCK_PCLK2_DIV2
#elif GD32W51X_PCLK2_FREQ / 4 <= CONFIG_GD32W51X_ADC_CLOCK
#  define GD32_ADC_CLKDIV            ADC_CCTL_ADCCK_PCLK2_DIV4
#elif GD32W51X_PCLK2_FREQ / 6 <= CONFIG_GD32W51X_ADC_CLOCK
#  define GD32_ADC_CLKDIV            ADC_CCTL_ADCCK_PCLK2_DIV6
#else
#  define GD32_ADC_CLKDIV            ADC_CCTL_ADCCK_PCLK2_DIV8
#endif

/* Longest wait for the end of a running sequence before a new trigger */

#define ADC_TRIGGER_WAIT_US          1000

/* Without DMA the interrupt handler reads every conversion.  With DMA each
 * trigger converts the whole sequence and a circular DMA channel moves the
 * results to a buffer that holds 2 * NSEQ sequences.  The half and full
 * transfer interrupts pass one half of the buffer to the upper half driver
 * while the DMA fills the other.  Only an overflow interrupts then.
 */

#ifdef CONFIG_GD32W51X_ADC_DMA
#  define ADC_DMA_BUFLEN             (2 * CONFIG_GD32W51X_ADC_DMA_NSEQ * \
                                      GD32W51X_ADC_MAX_SAMPLES)
#  define ADC_INTS                   ADC_CTL0_ROVFIE
#else
#  define ADC_INTS                   (ADC_CTL0_EOCIE | ADC_CTL0_ROVFIE)
#endif

/* Stabilization time of the ADC after ADCON is set */

#define ADC_STAB_US                  10

/* Sampling time used for the external channels */

#ifndef CONFIG_GD32W51X_ADC_SAMPLETIME
#  define CONFIG_GD32W51X_ADC_SAMPLETIME  ADC_SAMPLETIME_55POINT5
#endif

/* Board pin configurations of the external analog inputs */

#ifndef GPIO_ADC_IN0
#  define GPIO_ADC_IN0  0
#endif
#ifndef GPIO_ADC_IN1
#  define GPIO_ADC_IN1  0
#endif
#ifndef GPIO_ADC_IN2
#  define GPIO_ADC_IN2  0
#endif
#ifndef GPIO_ADC_IN3
#  define GPIO_ADC_IN3  0
#endif
#ifndef GPIO_ADC_IN4
#  define GPIO_ADC_IN4  0
#endif
#ifndef GPIO_ADC_IN5
#  define GPIO_ADC_IN5  0
#endif
#ifndef GPIO_ADC_IN6
#  define GPIO_ADC_IN6  0
#endif
#ifndef GPIO_ADC_IN7
#  define GPIO_ADC_IN7  0
#endif
#ifndef GPIO_ADC_IN8
#  define GPIO_ADC_IN8  0
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_adc_s
{
  const struct adc_callback_s *cb;  /* Upper half callback */
  uint8_t  irq;                     /* ADC interrupt number */
  uint8_t  nchannels;               /* Number of channels of the sequence */
  uint8_t  current;                 /* Rank of the running conversion */
  bool     enabled;                 /* The ADC is powered up */
  volatile bool busy;               /* A triggered sequence is running */
  uint8_t  chanlist[GD32W51X_ADC_MAX_SAMPLES];
#ifdef CONFIG_GD32W51X_ADC_DMA
  DMA_HANDLE dma;                   /* DMA channel, NULL when closed */
  uint16_t ndata;                   /* Results in the whole DMA buffer */
  uint16_t target;                  /* Buffer position at the end of the
                                     * running sequence */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Helpers */

static void adc_set_sampletime(uint8_t channel, uint32_t sampletime);
static void adc_set_rank(uint8_t rank, uint8_t channel);
static void adc_configure_pin(uint8_t channel);
static bool adc_running(struct gd32_adc_s *priv);
#ifdef CONFIG_GD32W51X_ADC_DMA
static void adc_dma_callback(DMA_HANDLE handle, uint16_t status, void *arg);
static void adc_dma_start(struct adc_dev_s *dev);
static void adc_dma_stop(struct gd32_adc_s *priv);
#endif
static int  adc_interrupt(int irq, void *context, void *arg);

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

static struct gd32_adc_s g_adcpriv =
{
  .irq           = GD32W51X_IRQ_ADC,
};

static struct adc_dev_s g_adcdev =
{
  .ad_ops        = &g_adcops,
  .ad_priv       = &g_adcpriv,
};

#ifdef CONFIG_GD32W51X_ADC_DMA
static uint32_t g_adcdmabuf[ADC_DMA_BUFLEN];
#endif

/* The GPIO configuration of every external analog input.  Channel 9 is the
 * temperature sensor and channel 10 is the internal reference voltage; they
 * have no pin.
 */

static const uint32_t g_adcpins[GD32W51X_ADC_NCHANNELS] =
{
  GPIO_ADC_IN0, GPIO_ADC_IN1, GPIO_ADC_IN2, GPIO_ADC_IN3, GPIO_ADC_IN4,
  GPIO_ADC_IN5, GPIO_ADC_IN6, GPIO_ADC_IN7, GPIO_ADC_IN8, 0, 0, 0
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: adc_set_sampletime
 *
 * Description:
 *   Set the sampling time of one channel.  Each channel owns a 3-bit field:
 *   channels 0..9 are in SAMPT1 and channels 10 and 11 are in SAMPT0.
 *
 ****************************************************************************/

static void adc_set_sampletime(uint8_t channel, uint32_t sampletime)
{
  uint32_t regaddr;
  uint32_t shift;

  if (channel < ADC_SAMPT1_NCHANNELS)
    {
      regaddr = GD32W51X_ADC_SAMPT1;
      shift   = channel * ADC_SAMPT_LENGTH;
    }
  else
    {
      regaddr = GD32W51X_ADC_SAMPT0;
      shift   = (channel - ADC_SAMPT1_NCHANNELS) * ADC_SAMPT_LENGTH;
    }

  modifyreg32(regaddr, ADC_SAMPT_MASK << shift, sampletime << shift);
}

/****************************************************************************
 * Name: adc_set_rank
 *
 * Description:
 *   Put one channel at the given rank of the routine sequence.  Ranks 0..5
 *   are in RSQ2 and ranks 6..8 are in RSQ1.
 *
 ****************************************************************************/

static void adc_set_rank(uint8_t rank, uint8_t channel)
{
  uint32_t regaddr;
  uint32_t shift;

  if (rank < 6)
    {
      regaddr = GD32W51X_ADC_RSQ2;
      shift   = rank * ADC_RSQ_LENGTH;
    }
  else
    {
      regaddr = GD32W51X_ADC_RSQ1;
      shift   = (rank - 6) * ADC_RSQ_LENGTH;
    }

  modifyreg32(regaddr, ADC_RSQ_MASK << shift, channel << shift);
}

/****************************************************************************
 * Name: adc_configure_pin
 *
 * Description:
 *   Configure the pin of one channel as an analog input.  The internal
 *   channels are enabled instead.
 *
 ****************************************************************************/

static void adc_configure_pin(uint8_t channel)
{
  if (channel >= GD32W51X_ADC_NCHANNELS)
    {
      return;
    }

  /* Channel 9 (temperature sensor), channel 10 (VREFINT) and channel 11
   * (VBAT / 4) are internal.
   */

  if (channel == ADC_CHANNEL_VBAT)
    {
      modifyreg32(GD32W51X_ADC_CCTL, 0, ADC_CCTL_VBATEN);
    }
  else if (channel >= ADC_CHANNEL_TEMPSENSOR)
    {
      modifyreg32(GD32W51X_ADC_CCTL, 0, ADC_CCTL_TSVREN);
    }
  else if (g_adcpins[channel] != 0)
    {
      gd32_gpio_config(g_adcpins[channel]);
    }
}

/****************************************************************************
 * Name: adc_running
 *
 * Description:
 *   Return true while a triggered sequence is running.
 *
 ****************************************************************************/

static bool adc_running(struct gd32_adc_s *priv)
{
#ifdef CONFIG_GD32W51X_ADC_DMA
  /* The sequence ends when the DMA has moved its last result */

  if (priv->busy &&
      (priv->ndata - gd32_dma_tansnum_get(priv->dma)) % priv->ndata ==
      priv->target)
    {
      priv->busy = false;
    }
#endif

  return priv->busy;
}

#ifdef CONFIG_GD32W51X_ADC_DMA
/****************************************************************************
 * Name: adc_dma_callback
 *
 * Description:
 *   DMA interrupt: pass the half of the buffer that the DMA just filled to
 *   the upper half driver.  The buffer holds whole sequences, so the
 *   position of a result gives its channel.
 *
 ****************************************************************************/

static void adc_dma_callback(DMA_HANDLE handle, uint16_t status, void *arg)
{
  struct adc_dev_s  *dev  = arg;
  struct gd32_adc_s *priv = dev->ad_priv;
  int half = priv->ndata / 2;
  int first;
  int last;
  int i;

  /* After a transfer error the DMA channel is off: the ADC overflows and
   * its interrupt starts both again.
   */

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      awarn("WARNING: DMA status 0x%02x\n", status);
    }

  if (priv->cb == NULL || priv->cb->au_receive == NULL)
    {
      return;
    }

  /* With both flags set the handler is late: pass both halves, in order */

  first = (status & DMA_INTF_HTFIF) != 0 ? 0 : half;
  last  = (status & DMA_INTF_FTFIF) != 0 ? priv->ndata : half;

  for (i = first; i < last; i++)
    {
      priv->cb->au_receive(dev, priv->chanlist[i % priv->nchannels],
                           g_adcdmabuf[i] & ADC_RDATA_MASK);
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

static void adc_dma_start(struct adc_dev_s *dev)
{
  struct gd32_adc_s *priv = dev->ad_priv;
  struct gd32_dma_config_s cfg;

  memset(&cfg, 0, sizeof(cfg));
  cfg.periph_addr         = GD32W51X_ADC_RDATA;
  cfg.memory0_addr        = (uintptr_t)g_adcdmabuf;
  cfg.number              = priv->ndata;
  cfg.periph_inc          = DMA_PERIPH_INCREASE_DISABLE;
  cfg.memory_inc          = DMA_MEMORY_INCREASE_ENABLE;
  cfg.periph_memory_width = DMA_WIDTH_32BITS_SELECT;
  cfg.circular_mode       = DMA_CIRCULAR_MODE_ENABLE;
  cfg.direction           = DMA_PERIPH_TO_MEMORY;
  cfg.priority            = DMA_PRIO_HIGH_SELECT;

  gd32_dma_setup(priv->dma, &cfg, GD32_DMA_SINGLE_DATA_MODE);
  gd32_dma_start(priv->dma, adc_dma_callback, dev,
                 DMA_CHXCTL_HTFIE | DMA_CHXCTL_FTFIE | DMA_CHXCTL_TAEIE);

  /* DDM: keep the requests after the last transfer of the buffer, which a
   * circular transfer needs.
   */

  modifyreg32(GD32W51X_ADC_CTL1, 0, ADC_CTL1_DMA | ADC_CTL1_DDM);
}

/****************************************************************************
 * Name: adc_dma_stop
 *
 * Description:
 *   Disable the DMA requests of the ADC and stop the DMA channel.
 *
 ****************************************************************************/

static void adc_dma_stop(struct gd32_adc_s *priv)
{
  modifyreg32(GD32W51X_ADC_CTL1, ADC_CTL1_DMA | ADC_CTL1_DDM, 0);
  gd32_dma_stop(priv->dma);
}

/****************************************************************************
 * Name: adc_interrupt
 *
 * Description:
 *   ADC interrupt handler: a conversion ended before the DMA had read the
 *   previous one.  The ADC is stalled until ROVF is cleared.  Start again
 *   from the beginning of the buffer, in the order of the user manual; the
 *   results of the unfinished half are dropped.
 *
 ****************************************************************************/

static int adc_interrupt(int irq, void *context, void *arg)
{
  struct adc_dev_s  *dev  = arg;
  struct gd32_adc_s *priv = dev->ad_priv;

  if ((getreg32(GD32W51X_ADC_STAT) & ADC_STAT_ROVF) == 0)
    {
      return OK;
    }

  awarn("WARNING: ADC overflow\n");

  modifyreg32(GD32W51X_ADC_CTL1, ADC_CTL1_DMA | ADC_CTL1_DDM, 0);
  modifyreg32(GD32W51X_ADC_CTL1, ADC_CTL1_ADCON, 0);
  gd32_dma_stop(priv->dma);
  modifyreg32(GD32W51X_ADC_STAT, ADC_STAT_ROVF | ADC_STAT_EOC, 0);
  adc_dma_start(dev);
  modifyreg32(GD32W51X_ADC_CTL1, 0, ADC_CTL1_ADCON);

#ifdef CONFIG_GD32W51X_ADC_CONTINUOUS
  if (priv->busy)
    {
      up_udelay(ADC_STAB_US);
      modifyreg32(GD32W51X_ADC_CTL1, 0, ADC_CTL1_SWRCST);
    }
#else
  priv->busy = false;
#endif

  return OK;
}
#else
/****************************************************************************
 * Name: adc_interrupt
 *
 * Description:
 *   ADC interrupt handler.  The EOC flag is set at the end of every routine
 *   conversion; the converted value is passed to the upper half driver.
 *
 ****************************************************************************/

static int adc_interrupt(int irq, void *context, void *arg)
{
  struct adc_dev_s  *dev  = (struct adc_dev_s *)arg;
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  uint32_t stat;
  int32_t  data;

  stat = getreg32(GD32W51X_ADC_STAT);

  /* Routine data register overflow: a conversion was lost, so the rank
   * of the next ones is not known any more.  Drop the rest of the sequence
   * until the next trigger.
   */

  if ((stat & ADC_STAT_ROVF) != 0)
    {
      modifyreg32(GD32W51X_ADC_STAT, ADC_STAT_ROVF, 0);
      priv->current = 0;
      priv->busy    = false;
    }

  if ((stat & ADC_STAT_EOC) != 0)
    {
      /* Reading the data register clears the EOC flag */

      data = getreg32(GD32W51X_ADC_RDATA) & ADC_RDATA_MASK;
      if (!priv->busy)
        {
          return OK;
        }

      if (priv->cb != NULL && priv->cb->au_receive != NULL)
        {
          priv->cb->au_receive(dev, priv->chanlist[priv->current], data);
        }

      /* Move to the next rank of the sequence */

      if (++priv->current >= priv->nchannels)
        {
          priv->current = 0;
          priv->busy    = false;
        }
    }

  return OK;
}
#endif /* CONFIG_GD32W51X_ADC_DMA */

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
 *   Reset the ADC device.  Called early to initialize the hardware.  This
 *   is called before adc_setup() and on error conditions.
 *
 ****************************************************************************/

static void adc_reset(struct adc_dev_s *dev)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  irqstate_t flags;
  uint32_t regval;
  int i;

  flags = enter_critical_section();

  /* Enable the ADC clock and reset the peripheral */

  modifyreg32(GD32W51X_RCU_APB2EN, 0, RCU_APB2EN_ADCEN);

  modifyreg32(GD32W51X_RCU_APB2RST, 0, RCU_APB2RST_ADCRST);
  modifyreg32(GD32W51X_RCU_APB2RST, RCU_APB2RST_ADCRST, 0);

  priv->enabled = false;
  priv->current = 0;
  priv->busy    = false;

  /* ADC clock */

  modifyreg32(GD32W51X_ADC_CCTL, ADC_CCTL_ADCCK_MASK, GD32_ADC_CLKDIV);

  /* Scan mode (the conversions are always 12-bit wide).  The EOC flag is
   * raised at the end of each conversion of the sequence, not only at the
   * end of the sequence.
   */

  regval = ADC_CTL0_SM;
  putreg32(regval, GD32W51X_ADC_CTL0);

  /* Right aligned data, EOC set after each conversion and no external
   * trigger: the conversions are started by software.  In continuous mode
   * the sequence starts again by itself.  adc_setup() enables the DMA.
   */

#ifdef CONFIG_GD32W51X_ADC_CONTINUOUS
  putreg32(ADC_CTL1_EOCM | ADC_CTL1_CTN, GD32W51X_ADC_CTL1);
#else
  putreg32(ADC_CTL1_EOCM, GD32W51X_ADC_CTL1);
#endif

  /* No oversampling */

  putreg32(0, GD32W51X_ADC_OVSAMPCTL);

  /* Configure the conversion sequence */

  for (i = 0; i < priv->nchannels; i++)
    {
      adc_configure_pin(priv->chanlist[i]);

      /* The internal channels (temperature sensor, VREFINT and VBAT) need
       * a long sampling time: use the longest one.
       */

      adc_set_sampletime(priv->chanlist[i],
                         priv->chanlist[i] >= ADC_CHANNEL_TEMPSENSOR ?
                         ADC_SAMPLETIME_479POINT5 :
                         CONFIG_GD32W51X_ADC_SAMPLETIME);
      adc_set_rank(i, priv->chanlist[i]);
    }

  modifyreg32(GD32W51X_ADC_RSQ0, ADC_RSQ0_RL_MASK,
              ADC_RSQ0_RL(priv->nchannels));

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: adc_setup
 *
 * Description:
 *   Configure the ADC.  This method is called the first time that the ADC
 *   device is opened.  This setup includes configuring and attaching the
 *   ADC interrupt.  Interrupts are all disabled upon return.
 *
 ****************************************************************************/

static int adc_setup(struct adc_dev_s *dev)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;
  int ret;

  /* Attach the ADC interrupt */

  ret = irq_attach(priv->irq, adc_interrupt, dev);
  if (ret < 0)
    {
      aerr("ERROR: Failed to attach IRQ %u: %d\n", priv->irq, ret);
      return ret;
    }

  /* Re-enable the ADC clock.  adc_shutdown() gates it on close, and the
   * one-shot adc_reset() that first turned it on only runs at registration;
   * without this a second open would drive a clock-gated peripheral and its
   * conversions would never complete.  Clock gating preserves the register
   * configuration set up by adc_reset(), so nothing has to be re-programmed.
   */

  modifyreg32(GD32W51X_RCU_APB2EN, 0, RCU_APB2EN_ADCEN);

  /* Make sure that the interrupts are disabled and power up the ADC */

  modifyreg32(GD32W51X_ADC_CTL0,
              ADC_CTL0_EOCIE | ADC_CTL0_ROVFIE | ADC_CTL0_WDEIE |
              ADC_CTL0_EOICIE, 0);

#ifdef CONFIG_GD32W51X_ADC_DMA
  /* The DMA must run before the first trigger: the buffer position of a
   * result gives its channel.
   */

  priv->ndata = 2 * CONFIG_GD32W51X_ADC_DMA_NSEQ * priv->nchannels;
  priv->dma   = gd32_dma_channel_alloc(DMA_REQ_ADC);

  modifyreg32(GD32W51X_ADC_STAT, ADC_STAT_ROVF | ADC_STAT_EOC, 0);
  adc_dma_start(dev);
#endif

  modifyreg32(GD32W51X_ADC_CTL1, 0, ADC_CTL1_ADCON);
  up_udelay(ADC_STAB_US);

  priv->enabled = true;
  priv->current = 0;
  priv->busy    = false;

  up_enable_irq(priv->irq);

  return OK;
}

/****************************************************************************
 * Name: adc_shutdown
 *
 * Description:
 *   Disable the ADC.  This method is called when the ADC device is closed.
 *
 ****************************************************************************/

static void adc_shutdown(struct adc_dev_s *dev)
{
  struct gd32_adc_s *priv = (struct gd32_adc_s *)dev->ad_priv;

  /* Disable the ADC interrupts */

  up_disable_irq(priv->irq);
  irq_detach(priv->irq);

  modifyreg32(GD32W51X_ADC_CTL0,
              ADC_CTL0_EOCIE | ADC_CTL0_ROVFIE, 0);

  /* Power down the ADC and turn its clock off */

  modifyreg32(GD32W51X_ADC_CTL1, ADC_CTL1_ADCON, 0);

#ifdef CONFIG_GD32W51X_ADC_DMA
  adc_dma_stop(priv);
  gd32_dma_channel_free(priv->dma);
  priv->dma = NULL;
#endif

  modifyreg32(GD32W51X_RCU_APB2EN, RCU_APB2EN_ADCEN, 0);

  priv->enabled = false;
}

/****************************************************************************
 * Name: adc_rxint
 *
 * Description:
 *   Call to enable or disable the end of conversion interrupt (without
 *   DMA) and the overflow interrupt.
 *
 ****************************************************************************/

static void adc_rxint(struct adc_dev_s *dev, bool enable)
{
  if (enable)
    {
      modifyreg32(GD32W51X_ADC_CTL0, 0, ADC_INTS);
    }
  else
    {
      modifyreg32(GD32W51X_ADC_CTL0, ADC_INTS, 0);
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
  int ret = OK;

  switch (cmd)
    {
      case ANIOC_TRIGGER:
        {
          irqstate_t flags;
          int i;

#ifdef CONFIG_GD32W51X_ADC_CONTINUOUS
          /* The first trigger starts the conversions, the close stops them */

          if (priv->busy)
            {
              break;
            }
#endif

          /* Restarting a running sequence would lose its remaining
           * conversions and give the next ones the channel of the wrong
           * rank.  Wait for its end: at most 9 channels of 492 ADC clock
           * cycles (the internal channels), about 400 us.
           */

          for (i = 0; adc_running(priv) && i < ADC_TRIGGER_WAIT_US / 10; i++)
            {
              up_udelay(10);
            }

          if (adc_running(priv))
            {
              ret = -EBUSY;
              break;
            }

          /* Start the conversion of the whole routine sequence */

          flags = enter_critical_section();

#ifdef CONFIG_GD32W51X_ADC_DMA
          priv->target  = (priv->ndata - gd32_dma_tansnum_get(priv->dma) +
                           priv->nchannels) % priv->ndata;
#endif
          priv->current = 0;
          priv->busy    = true;
          modifyreg32(GD32W51X_ADC_CTL1, 0, ADC_CTL1_SWRCST);

          leave_critical_section(flags);
        }
        break;

      case ANIOC_GET_NCHANNELS:
        {
          ret = priv->nchannels;
        }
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
 *   Initialize the ADC.  The GD32W51x has a single ADC, so 'intf' must be
 *   zero.
 *
 * Input Parameters:
 *   intf       - Must be 0
 *   chanlist   - The list of channels (0..11) to convert, in the order of
 *                the conversion sequence
 *   nchannels  - Number of channels of chanlist, at most 9
 *
 * Returned Value:
 *   On success, a pointer to the ADC device structure is returned.  NULL is
 *   returned on any failure.
 *
 ****************************************************************************/

struct adc_dev_s *gd32_adc_initialize(int intf, const uint8_t *chanlist,
                                      int nchannels)
{
  struct gd32_adc_s *priv = &g_adcpriv;
  int i;

  ainfo("intf: %d nchannels: %d\n", intf, nchannels);

  if (intf != 0)
    {
      aerr("ERROR: No such ADC interface: %d\n", intf);
      return NULL;
    }

  if (chanlist == NULL || nchannels < 1 ||
      nchannels > GD32W51X_ADC_MAX_SAMPLES)
    {
      aerr("ERROR: Invalid channel list of %d channels\n", nchannels);
      return NULL;
    }

  for (i = 0; i < nchannels; i++)
    {
      if (chanlist[i] >= GD32W51X_ADC_NCHANNELS)
        {
          aerr("ERROR: No such ADC channel: %u\n", chanlist[i]);
          return NULL;
        }
    }

  memcpy(priv->chanlist, chanlist, nchannels);
  priv->nchannels = nchannels;
  priv->current   = 0;

  return &g_adcdev;
}

#endif /* CONFIG_GD32W51X_ADC */
