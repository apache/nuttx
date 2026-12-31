/****************************************************************************
 * arch/arm/src/stm32h7/stm32_adc.c
 *
 * SPDX-License-Identifier: BSD-3-Clause
 * SPDX-FileCopyrightText: 2017, 2019 Gregory Nutt.
 * SPDX-FileCopyrightText: 2015 Motorola Mobility, LLC.
 * SPDX-FileCopyrightText: 2015 Omni Hoverboards Inc.
 * SPDX-FileContributor: Gregory Nutt <gnutt@nuttx.org>
 * SPDX-FileContributor: Diego Sanchez <dsanchez@nx-engineering.com>
 * SPDX-FileContributor: Paul Alexander Patience <paul-a.patience@polymtl.ca>
 * SPDX-FileContributor: Mateusz Szafoni <raiden00@railab.me>
 * SPDX-FileContributor: Juha Niskanen <juha.niskanen@haltian.com>
 * SPDX-FileContributor: David Sidrane <david_s5@nscdg.com>
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name NuttX nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <sys/ioctl.h>

#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <string.h>

#include <arch/board/board.h>
#include <nuttx/nuttx.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/power/pm.h>
#include <nuttx/analog/adc.h>
#include <nuttx/analog/ioctl.h>

#include "chip.h"
#include "stm32_rcc.h"
#include "stm32_tim.h"
#include "stm32_dma.h"
#include "stm32_adc.h"
#include "stm32_dbgmcu.h"

/* ADC "upper half" support must be enabled */

#ifdef CONFIG_ADC

/* Some ADC peripheral must be enabled */

#if defined(CONFIG_STM32_ADC1) || defined(CONFIG_STM32_ADC2) || \
    defined(CONFIG_STM32_ADC3)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef container_of
#  define container_of(ptr, type, member) \
          ((type *)((intptr_t)(ptr) - offsetof(type, member)))
#endif

/* ADC Channels/DMA *********************************************************/

#ifdef ADC_HAVE_DMA
#  if !defined(CONFIG_STM32_DMA1) && !defined(CONFIG_STM32_DMA2)
#    /* REVISIT: check accordingly to which one is configured in board.h */
#    error "STM32H7 ADC DMA support requires CONFIG_STM32_DMA1 or CONFIG_STM32_DMA2"
#  endif

/* Select the DMA channel for each ADC.  The board logic may override these
 * definitions in board.h.
 */

#  ifdef CONFIG_STM32_ADC1
#    ifndef ADC1_DMA_CHAN
#      if defined(CONFIG_STM32_DMA1)
#        define ADC1_DMA_CHAN DMAMAP_DMA12_ADC1_0
#      elif defined(CONFIG_STM32_DMA2)
#        define ADC1_DMA_CHAN DMAMAP_DMA12_ADC1_1
#      else
#        error "No DMA channel for ADC1"
#      endif
#    endif
#  endif

#  ifdef CONFIG_STM32_ADC2
#    ifndef ADC2_DMA_CHAN
#      if defined(CONFIG_STM32_DMA1)
#        define ADC2_DMA_CHAN DMAMAP_DMA12_ADC2_0
#      elif defined(CONFIG_STM32_DMA2)
#        define ADC2_DMA_CHAN DMAMAP_DMA12_ADC2_1
#      else
#        error "No DMA channel for ADC2"
#      endif
#    endif
#  endif

#  ifdef CONFIG_STM32_ADC3
#    ifndef ADC3_DMA_CHAN
#      if defined(CONFIG_STM32_DMA1)
#        define ADC3_DMA_CHAN DMAMAP_DMA12_ADC3_0
#      elif defined(CONFIG_STM32_DMA2)
#        define ADC3_DMA_CHAN DMAMAP_DMA12_ADC3_1
#      else
#        error "No DMA channel for ADC3"
#      endif
#    endif
#  endif

/* Circular DMA buffer size in samples.  Each ADC uses its dedicated Kconfig
 * option; the fallback keeps the legacy batch-based sizing when the option
 * is not defined (DMA disabled for that ADC).
 */

#  ifdef CONFIG_STM32_ADC1_DMA_BUFFER_SIZE
#    define ADC1_DMA_BUFFER_SIZE CONFIG_STM32_ADC1_DMA_BUFFER_SIZE
#  else
#    define ADC1_DMA_BUFFER_SIZE (CONFIG_STM32_ADC_MAX_SAMPLES * \
                                  CONFIG_STM32_ADC1_DMA_BATCH)
#  endif

#  ifdef CONFIG_STM32_ADC2_DMA_BUFFER_SIZE
#    define ADC2_DMA_BUFFER_SIZE CONFIG_STM32_ADC2_DMA_BUFFER_SIZE
#  else
#    define ADC2_DMA_BUFFER_SIZE (CONFIG_STM32_ADC_MAX_SAMPLES * \
                                  CONFIG_STM32_ADC2_DMA_BATCH)
#  endif

#  ifdef CONFIG_STM32_ADC3_DMA_BUFFER_SIZE
#    define ADC3_DMA_BUFFER_SIZE CONFIG_STM32_ADC3_DMA_BUFFER_SIZE
#  else
#    define ADC3_DMA_BUFFER_SIZE (CONFIG_STM32_ADC_MAX_SAMPLES * \
                                  CONFIG_STM32_ADC3_DMA_BATCH)
#  endif
#endif

/* DMA control word: circular stream, peripheral-to-memory, 16-bit data */

#define ADC_DMA_CONTROL_WORD (DMA_SCR_MSIZE_16BITS | \
                              DMA_SCR_PSIZE_16BITS | \
                              DMA_SCR_MINC | \
                              DMA_SCR_CIRC | \
                              DMA_SCR_DIR_P2M)

/* Sample time and resolution configuration */

/* Sample time code applied to every channel of SMPR1/SMPR2.  The code is
 * the hardware encoding (RM0433, ADC_SMPR1/ADC_SMPR2): 0 = 1.5 ... 7 =
 * 810.5 ADC clock cycles.
 */

#define ADC_SMPR1_CODE(code) \
  (((code) << ADC_SMPR1_SMP0_SHIFT) | \
   ((code) << ADC_SMPR1_SMP1_SHIFT) | \
   ((code) << ADC_SMPR1_SMP2_SHIFT) | \
   ((code) << ADC_SMPR1_SMP3_SHIFT) | \
   ((code) << ADC_SMPR1_SMP4_SHIFT) | \
   ((code) << ADC_SMPR1_SMP5_SHIFT) | \
   ((code) << ADC_SMPR1_SMP6_SHIFT) | \
   ((code) << ADC_SMPR1_SMP7_SHIFT) | \
   ((code) << ADC_SMPR1_SMP8_SHIFT) | \
   ((code) << ADC_SMPR1_SMP9_SHIFT))

#define ADC_SMPR2_CODE(code) \
  (((code) << ADC_SMPR2_SMP10_SHIFT) | \
   ((code) << ADC_SMPR2_SMP11_SHIFT) | \
   ((code) << ADC_SMPR2_SMP12_SHIFT) | \
   ((code) << ADC_SMPR2_SMP13_SHIFT) | \
   ((code) << ADC_SMPR2_SMP14_SHIFT) | \
   ((code) << ADC_SMPR2_SMP15_SHIFT) | \
   ((code) << ADC_SMPR2_SMP16_SHIFT) | \
   ((code) << ADC_SMPR2_SMP17_SHIFT) | \
   ((code) << ADC_SMPR2_SMP18_SHIFT) | \
   ((code) << ADC_SMPR2_SMP19_SHIFT))

/* STM32H7 resolution code (Kconfig STM32_ADCx_RESOLUTION) to bits:
 * 0 - 16 bit, 1 - 14 bit, 2 - 12 bit, 3 - 10 bit, 4 - 8 bit.  Invalid
 * codes fall back to 16 bit (driver convention).
 */

#define ADC_RES_CODE_BITS(code) \
  ((code) == 1 ? 14 : \
   (code) == 2 ? 12 : \
   (code) == 3 ? 10 : \
   (code) == 4 ? 8 : 16)

/* Startup sample time code and resolution of each ADC.  The Kconfig
 * options (STM32_ADCx_SMPR / STM32_ADCx_RESOLUTION) set them at
 * startup; ANIOC_STM32_ADC_SET_CONFIG changes them at runtime.
 */

#ifdef CONFIG_STM32_ADC1_SMPR
#  define ADC1_SMPR_DEFAULT CONFIG_STM32_ADC1_SMPR
#else
#  define ADC1_SMPR_DEFAULT ADC_SMPR_810p5
#endif

#ifdef CONFIG_STM32_ADC2_SMPR
#  define ADC2_SMPR_DEFAULT CONFIG_STM32_ADC2_SMPR
#else
#  define ADC2_SMPR_DEFAULT ADC_SMPR_810p5
#endif

#ifdef CONFIG_STM32_ADC3_SMPR
#  define ADC3_SMPR_DEFAULT CONFIG_STM32_ADC3_SMPR
#else
#  define ADC3_SMPR_DEFAULT ADC_SMPR_810p5
#endif

/* The channels not in this range are internal channels for reading
 * Vbat ADC3:17, VSense (temperature) ADC3:18 and Vrefint ADC3:19
 *
 * N.B. DAC channels on ADC2 are not supported
 */

#define ADC_EXTERNAL_CHAN_MAX  16

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This structure describes the state of one ADC block */

struct stm32_dev_s
{
  const struct adc_callback_s *cb;
  uint8_t irq;          /* Interrupt generated by this ADC block */
  uint8_t rnchannels;   /* Number of channels */
  uint8_t cchannels;    /* Number of configured channels */
  uint8_t intf;         /* ADC interface number */
  uint8_t current;      /* Current ADC channel being converted */
  uint8_t smpr;         /* Sample time code for all channels (0-7) */
  uint8_t resolution;   /* Conversion resolution in bits (8/10/12/14/16) */
#ifdef ADC_HAVE_DMA
  uint16_t dmachan;     /* DMA channel needed by this ADC (DMAMAP_*) */
  bool    hasdma;       /* True: This ADC supports DMA */
  uint16_t dmabatch;    /* Number of conversions for DMA batch */
  bool    dma_active;   /* True: circular DMA capture is running */
  bool    halfint;      /* True: half-buffer events are enabled */
  uint32_t buffer_len;  /* Circular DMA buffer length in samples */
  sem_t   dma_halfsem;  /* Counting semaphore for half-buffer events */

  /* Ring of completed half indices */

  uint8_t dma_half_q[16];
  uint8_t dma_half_q_head;
  uint8_t dma_half_q_tail;
  uint32_t lost_halves; /* Lost/overflowed half events counter */
#endif
#ifdef ADC_HAVE_DFSDM
  bool    hasdfsdm;     /* True: This ADC routes its output to DFSDM */
#endif
#ifdef ADC_HAVE_TIMER
  uint8_t trigger;      /* Timer trigger channel: 0=CC1, 1=CC2, 2=CC3,
                         * 3=CC4, 4=TRGO, 5=TRGO2
                         */
#endif
  xcpt_t   isr;         /* Interrupt handler for this ADC block */
  uint32_t base;        /* Base address of registers unique to this ADC
                         * block */
  uint32_t mbase;       /* Base address of master ADC (allows for access to
                         * shared common registers) */
  bool     initialized; /* Keeps track of the initialization status of the ADC */
#ifdef ADC_HAVE_TIMER
  uint32_t tbase;       /* Base address of timer used by this ADC block */
  uint32_t trcc_enr;    /* RCC ENR Register */
  uint32_t trcc_en;     /* RCC EN Bit in ENR Register */
  uint32_t extsel;      /* EXTSEL value used by this ADC block */
  uint32_t pclck;       /* The PCLK frequency that drives this timer */
  uint32_t freq;        /* The desired frequency of conversions */
#endif

#ifdef CONFIG_PM
  struct pm_callback_s pm_callback;
#endif

#ifdef ADC_HAVE_DMA
  DMA_HANDLE dma;       /* Allocated DMA channel */

  /* DMA transfer buffer */

  uint16_t *r_dmabuffer;
#endif

  /* List of selected ADC channels to sample */

  uint8_t  chanlist[CONFIG_STM32_ADC_MAX_SAMPLES];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* ADC Register access */

static uint32_t adc_getreg(struct stm32_dev_s *priv, int offset);
static void     adc_putreg(struct stm32_dev_s *priv, int offset,
                           uint32_t value);
static void     adc_modifyreg(struct stm32_dev_s *priv, int offset,
                              uint32_t clrbits, uint32_t setbits);

#ifdef ADC_HAVE_TIMER
static uint16_t tim_getreg(struct stm32_dev_s *priv, int offset);
static void     tim_putreg(struct stm32_dev_s *priv, int offset,
                           uint16_t value);
static void     tim_modifyreg(struct stm32_dev_s *priv, int offset,
                              uint16_t clrbits, uint16_t setbits);
static void     tim_modifyreg32(struct stm32_dev_s *priv, int offset,
                                uint32_t clrbits, uint32_t setbits);
static void     tim_dumpregs(struct stm32_dev_s *priv,
                             const char *msg);
#endif

/* ADC Miscellaneous Helpers */

static void adc_rccreset(struct stm32_dev_s *priv, bool reset);
static void adc_setupclock(struct stm32_dev_s *priv);
static void adc_enable(struct stm32_dev_s *priv);
static uint32_t adc_sqrbits(struct stm32_dev_s *priv, int first,
                            int last, int offset);
static int      adc_set_ch(struct adc_dev_s *dev, uint8_t ch);
static bool     adc_internal(struct stm32_dev_s * priv,
                             uint32_t *adc_ccr);
static bool     adc_res_valid(uint8_t resolution);
static uint32_t adc_res_field(uint8_t resolution);
static int      adc_apply_config(struct stm32_dev_s *priv, uint8_t smpr,
                                 uint8_t resolution);

#ifdef ADC_HAVE_TIMER
static void adc_timstart(struct stm32_dev_s *priv, bool enable);
static int  adc_timinit(struct stm32_dev_s *priv);
#endif

#ifdef ADC_HAVE_DMA
static void adc_dmaconvcallback(DMA_HANDLE handle, uint8_t isr,
                                void *arg);
static int  adc_dma_start(struct stm32_dev_s *priv, bool halfint);
static void adc_dma_stop(struct stm32_dev_s *priv);
#endif

#ifdef ADC_HAVE_DFSDM
static int adc_setoffset(struct stm32_dev_s *priv, uint8_t ch, uint8_t i,
                         uint16_t offset);
#endif

static void adc_startconv(struct stm32_dev_s *priv, bool enable);

#ifdef CONFIG_PM
static int adc_pm_prepare(struct pm_callback_s *cb, int domain,
                          enum pm_state_e state);
#endif

/* ADC Interrupt Handler */

static int adc_interrupt(struct adc_dev_s *dev, uint32_t regval);
#if defined(CONFIG_STM32_ADC1) || defined(CONFIG_STM32_ADC2)
static int adc12_interrupt(int irq, void *context, void *arg);
#endif
#if defined(CONFIG_STM32_ADC3)
static int adc3_interrupt(int irq, void *context, void *arg);
#endif

/* ADC Driver Methods */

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

/* ADC interface operations */

static const struct adc_ops_s g_adcops =
{
  .ao_bind        = adc_bind,
  .ao_reset       = adc_reset,
  .ao_setup       = adc_setup,
  .ao_shutdown    = adc_shutdown,
  .ao_rxint       = adc_rxint,
  .ao_ioctl       = adc_ioctl,
};

/* ADC1 state */

#ifdef CONFIG_STM32_ADC1

#ifdef ADC1_HAVE_DMA
static uint16_t g_adc1_dmabuffer[ADC1_DMA_BUFFER_SIZE];
#endif

static struct stm32_dev_s g_adcpriv1 =
{
  .irq         = STM32_IRQ_ADC12,
  .isr         = adc12_interrupt,
  .intf        = 1,
  .base        = STM32_ADC1_BASE,
  .mbase       = STM32_ADC1_BASE,
  .initialized = false,
  .smpr        = ADC1_SMPR_DEFAULT,
  .resolution  = ADC_RES_CODE_BITS(CONFIG_STM32_ADC1_RESOLUTION),
#ifdef ADC1_HAVE_TIMER
  .trigger     = CONFIG_STM32_ADC1_TIMTRIG,
  .tbase       = ADC1_TIMER_BASE,
  .trcc_enr    = ADC1_TIMER_RCC_ENR,
  .trcc_en     = ADC1_TIMER_RCC_EN,
  .extsel      = ADC1_EXTSEL_VALUE,
  .pclck       = ADC1_TIMER_PCLK_FREQUENCY,
  .freq        = CONFIG_STM32_ADC1_SAMPLE_FREQUENCY,
#endif
#ifdef ADC1_HAVE_DMA
  .dmachan     = ADC1_DMA_CHAN,
  .hasdma      = true,
  .r_dmabuffer = g_adc1_dmabuffer,
  .dmabatch    = CONFIG_STM32_ADC1_DMA_BATCH,
  .buffer_len  = ADC1_DMA_BUFFER_SIZE,
#endif
#ifdef ADC1_HAVE_DFSDM
  .hasdfsdm    = true,
#endif
#ifdef CONFIG_PM
  .pm_callback =
    {
      .prepare = adc_pm_prepare,
    }
#endif
};

static struct adc_dev_s g_adcdev1 =
{
  .ad_ops      = &g_adcops,
  .ad_priv     = &g_adcpriv1,
};
#endif

/* ADC2 state */

#ifdef CONFIG_STM32_ADC2

#ifdef ADC2_HAVE_DMA
static uint16_t g_adc2_dmabuffer[ADC2_DMA_BUFFER_SIZE];
#endif

static struct stm32_dev_s g_adcpriv2 =
{
  .irq         = STM32_IRQ_ADC12,
  .isr         = adc12_interrupt,
  .intf        = 2,
  .base        = STM32_ADC2_BASE,
  .mbase       = STM32_ADC1_BASE,
  .initialized = false,
  .smpr        = ADC2_SMPR_DEFAULT,
  .resolution  = ADC_RES_CODE_BITS(CONFIG_STM32_ADC2_RESOLUTION),
#ifdef ADC2_HAVE_TIMER
  .trigger     = CONFIG_STM32_ADC2_TIMTRIG,
  .tbase       = ADC2_TIMER_BASE,
  .trcc_enr    = ADC2_TIMER_RCC_ENR,
  .trcc_en     = ADC2_TIMER_RCC_EN,
  .extsel      = ADC2_EXTSEL_VALUE,
  .pclck       = ADC2_TIMER_PCLK_FREQUENCY,
  .freq        = CONFIG_STM32_ADC2_SAMPLE_FREQUENCY,
#endif
#ifdef ADC2_HAVE_DMA
  .dmachan     = ADC2_DMA_CHAN,
  .hasdma      = true,
  .r_dmabuffer = g_adc2_dmabuffer,
  .dmabatch    = CONFIG_STM32_ADC2_DMA_BATCH,
  .buffer_len  = ADC2_DMA_BUFFER_SIZE,
#endif
#ifdef ADC2_HAVE_DFSDM
  .hasdfsdm    = true,
#endif
#ifdef CONFIG_PM
  .pm_callback =
    {
      .prepare = adc_pm_prepare,
    }
#endif
};

static struct adc_dev_s g_adcdev2 =
{
  .ad_ops      = &g_adcops,
  .ad_priv     = &g_adcpriv2,
};
#endif

/* ADC3 state */

#ifdef CONFIG_STM32_ADC3

#ifdef ADC3_HAVE_DMA
static uint16_t g_adc3_dmabuffer[ADC3_DMA_BUFFER_SIZE];
#endif

static struct stm32_dev_s g_adcpriv3 =
{
  .irq         = STM32_IRQ_ADC3,
  .isr         = adc3_interrupt,
  .intf        = 3,
  .base        = STM32_ADC3_BASE,
  .mbase       = STM32_ADC3_BASE,
  .initialized = false,
  .smpr        = ADC3_SMPR_DEFAULT,
  .resolution  = ADC_RES_CODE_BITS(CONFIG_STM32_ADC3_RESOLUTION),
#ifdef ADC3_HAVE_TIMER
  .trigger     = CONFIG_STM32_ADC3_TIMTRIG,
  .tbase       = ADC3_TIMER_BASE,
  .trcc_enr    = ADC3_TIMER_RCC_ENR,
  .trcc_en     = ADC3_TIMER_RCC_EN,
  .extsel      = ADC3_EXTSEL_VALUE,
  .pclck       = ADC3_TIMER_PCLK_FREQUENCY,
  .freq        = CONFIG_STM32_ADC3_SAMPLE_FREQUENCY,
#endif
#ifdef ADC3_HAVE_DMA
  .dmachan     = ADC3_DMA_CHAN,
  .hasdma      = true,
  .r_dmabuffer = g_adc3_dmabuffer,
  .dmabatch    = CONFIG_STM32_ADC3_DMA_BATCH,
  .buffer_len  = ADC3_DMA_BUFFER_SIZE,
#endif
#ifdef ADC3_HAVE_DFSDM
  .hasdfsdm    = true,
#endif
#ifdef CONFIG_PM
  .pm_callback =
    {
      .prepare = adc_pm_prepare,
    }
#endif
};

static struct adc_dev_s g_adcdev3 =
{
  .ad_ops      = &g_adcops,
  .ad_priv     = &g_adcpriv3,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: adc_getreg
 *
 * Description:
 *   Read the value of an ADC register.
 *
 * Input Parameters:
 *   priv   - A reference to the ADC block status
 *   offset - The offset to the register to read
 *
 * Returned Value:
 *   The current contents of the specified register
 *
 ****************************************************************************/

static uint32_t adc_getreg(struct stm32_dev_s *priv, int offset)
{
  return getreg32(priv->base + offset);
}

/****************************************************************************
 * Name: adc_putreg
 *
 * Description:
 *   Write a value to an ADC register.
 *
 * Input Parameters:
 *   priv   - A reference to the ADC block status
 *   offset - The offset to the register to write to
 *   value  - The value to write to the register
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void adc_putreg(struct stm32_dev_s *priv, int offset,
                       uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: adc_modifyreg
 *
 * Description:
 *   Modify the value of an ADC register (not atomic).
 *
 * Input Parameters:
 *   priv    - A reference to the ADC block status
 *   offset  - The offset to the register to modify
 *   clrbits - The bits to clear
 *   setbits - The bits to set
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void adc_modifyreg(struct stm32_dev_s *priv, int offset,
                          uint32_t clrbits, uint32_t setbits)
{
  adc_putreg(priv, offset, (adc_getreg(priv, offset) & ~clrbits) | setbits);
}

/****************************************************************************
 * Name: adc_getregm
 *
 * Description:
 *   Read the value of an ADC register from the associated ADC master.
 *
 * Input Parameters:
 *   priv   - A reference to the ADC block status
 *   offset - The offset to the register to read
 *
 * Returned Value:
 *   The current contents of the specified register in the ADC master.
 *
 ****************************************************************************/

static uint32_t adc_getregm(struct stm32_dev_s *priv, int offset)
{
  return getreg32(priv->mbase + offset);
}

/****************************************************************************
 * Name: adc_putregm
 *
 * Description:
 *   Write a value to an ADC register in the associated ADC master.
 *
 * Input Parameters:
 *   priv   - A reference to the ADC block status
 *   offset - The offset to the register to write to
 *   value  - The value to write to the register
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void adc_putregm(struct stm32_dev_s *priv, int offset,
                        uint32_t value)
{
  putreg32(value, priv->mbase + offset);
}

/****************************************************************************
 * Name: adc_modifyregm
 *
 * Description:
 *   Modify the value of an ADC register in the associated ADC master
 *  (not atomic).
 *
 * Input Parameters:
 *   priv    - A reference to the ADC block status
 *   offset  - The offset to the register to modify
 *   clrbits - The bits to clear
 *   setbits - The bits to set
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void adc_modifyregm(struct stm32_dev_s *priv, int offset,
                           uint32_t clrbits, uint32_t setbits)
{
  adc_putregm(priv, offset,
              (adc_getregm(priv, offset) & ~clrbits) | setbits);
}

#ifdef ADC_HAVE_TIMER
/****************************************************************************
 * Name: tim_getreg
 *
 * Description:
 *   Read the value of an ADC timer register.
 *
 * Input Parameters:
 *   priv   - A reference to the ADC block status
 *   offset - The offset to the register to read
 *
 * Returned Value:
 *   The current contents of the specified register
 *
 ****************************************************************************/

static uint16_t tim_getreg(struct stm32_dev_s *priv, int offset)
{
  return getreg16(priv->tbase + offset);
}

/****************************************************************************
 * Name: tim_putreg
 *
 * Description:
 *   Write a value to an ADC timer register.
 *
 * Input Parameters:
 *   priv   - A reference to the ADC block status
 *   offset - The offset to the register to write to
 *   value  - The value to write to the register
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void tim_putreg(struct stm32_dev_s *priv, int offset,
                       uint16_t value)
{
  putreg16(value, priv->tbase + offset);
}

/****************************************************************************
 * Name: tim_modifyreg
 *
 * Description:
 *   Modify the value of an ADC timer register (not atomic).
 *
 * Input Parameters:
 *   priv    - A reference to the ADC block status
 *   offset  - The offset to the register to modify
 *   clrbits - The bits to clear
 *   setbits - The bits to set
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void tim_modifyreg(struct stm32_dev_s *priv, int offset,
                          uint16_t clrbits, uint16_t setbits)
{
  tim_putreg(priv, offset, (tim_getreg(priv, offset) & ~clrbits) | setbits);
}

/****************************************************************************
 * Name: tim_modifyreg32
 *
 * Description:
 *   Modify the value of an ADC timer register (not atomic).
 *
 * Input Parameters:
 *   priv    - A reference to the ADC block status
 *   offset  - The offset to the register to modify
 *   clrbits - The bits to clear
 *   setbits - The bits to set
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void tim_modifyreg32(struct stm32_dev_s *priv, int offset,
                            uint32_t clrbits, uint32_t setbits)
{
  uint32_t addr = priv->tbase + offset;

  putreg32((getreg32(addr) & ~clrbits) | setbits, addr);
}

/****************************************************************************
 * Name: tim_dumpregs
 *
 * Description:
 *   Dump all timer registers.
 *
 * Input Parameters:
 *   priv - A reference to the ADC block status
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void tim_dumpregs(struct stm32_dev_s *priv, const char *msg)
{
  ainfo("%s:\n", msg);
  ainfo("  CR1: %04x CR2:  %04x SMCR:  %04x DIER:  %04x\n",
        tim_getreg(priv, STM32_GTIM_CR1_OFFSET),
        tim_getreg(priv, STM32_GTIM_CR2_OFFSET),
        tim_getreg(priv, STM32_GTIM_SMCR_OFFSET),
        tim_getreg(priv, STM32_GTIM_DIER_OFFSET));
  ainfo("   SR: %04x EGR:  0000 CCMR1: %04x CCMR2: %04x\n",
        tim_getreg(priv, STM32_GTIM_SR_OFFSET),
        tim_getreg(priv, STM32_GTIM_CCMR1_OFFSET),
        tim_getreg(priv, STM32_GTIM_CCMR2_OFFSET));
  ainfo(" CCER: %04x CNT:  %04x PSC:   %04x ARR:   %04x\n",
        tim_getreg(priv, STM32_GTIM_CCER_OFFSET),
        tim_getreg(priv, STM32_GTIM_CNT_OFFSET),
        tim_getreg(priv, STM32_GTIM_PSC_OFFSET),
        tim_getreg(priv, STM32_GTIM_ARR_OFFSET));
  ainfo(" CCR1: %04x CCR2: %04x CCR3:  %04x CCR4:  %04x\n",
        tim_getreg(priv, STM32_GTIM_CCR1_OFFSET),
        tim_getreg(priv, STM32_GTIM_CCR2_OFFSET),
        tim_getreg(priv, STM32_GTIM_CCR3_OFFSET),
        tim_getreg(priv, STM32_GTIM_CCR4_OFFSET));

  if (priv->tbase == STM32_TIM1_BASE || priv->tbase == STM32_TIM8_BASE)
    {
      ainfo("  RCR: %04x BDTR: %04x DCR:   %04x DMAR:  %04x\n",
            tim_getreg(priv, STM32_ATIM_RCR_OFFSET),
            tim_getreg(priv, STM32_ATIM_BDTR_OFFSET),
            tim_getreg(priv, STM32_ATIM_DCR_OFFSET),
            tim_getreg(priv, STM32_ATIM_DMAR_OFFSET));
    }
  else
    {
      ainfo("  DCR: %04x DMAR: %04x\n",
            tim_getreg(priv, STM32_GTIM_DCR_OFFSET),
            tim_getreg(priv, STM32_GTIM_DMAR_OFFSET));
    }
}

/****************************************************************************
 * Name: adc_timstart
 *
 * Description:
 *   Start (or stop) the timer counter
 *
 * Input Parameters:
 *   priv - A reference to the ADC block status
 *   enable - True: Start conversion
 *
 * Returned Value:
 *
 ****************************************************************************/

static void adc_timstart(struct stm32_dev_s *priv, bool enable)
{
  ainfo("enable: %d\n", enable ? 1 : 0);

  if (enable)
    {
      /* Start the counter */

      tim_modifyreg(priv, STM32_GTIM_CR1_OFFSET, 0, GTIM_CR1_CEN);
    }
  else
    {
      /* Disable the counter */

      tim_modifyreg(priv, STM32_GTIM_CR1_OFFSET, GTIM_CR1_CEN, 0);
    }
}

/****************************************************************************
 * Name: adc_timinit
 *
 * Description:
 *   Initialize the timer that drivers the ADC sampling for this channel
 *   using the pre-calculated timer divider definitions.
 *
 * Input Parameters:
 *   priv - A reference to the ADC block status
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int adc_timinit(struct stm32_dev_s *priv)
{
  uint32_t prescaler;
  uint32_t reload;
  uint32_t timclk;

  uint16_t clrbits = 0;
  uint16_t setbits = 0;
  uint16_t cr2;
  uint16_t ccmr1;
  uint16_t ccmr2;
  uint16_t ocmode1;
  uint16_t ocmode2;
  uint16_t ccenable;
  uint16_t ccer;
  uint16_t egr;

  /* If the timer base address is zero, then this ADC was not configured to
   * use a timer.
   */

  if (priv->tbase == 0)
    {
      return ERROR;
    }

  /* EXTSEL selection: These bits select the external event used to trigger
   * the start of conversion of a regular group.  NOTE:
   *
   * - The position with of the EXTSEL field varies from one STM32 MCU
   *   to another.
   * - The width of the EXTSEL field varies from one STM32 MCU to another.
   * - The value in priv->extsel is already shifted into the correct bit
   *   position.
   */

  ainfo("Initializing timers extsel = 0x%08" PRIx32 "\n", priv->extsel);

  adc_modifyreg(priv, STM32_ADC_CFGR_OFFSET,
                ADC_CFGR_EXTEN_MASK | ADC_CFGR_EXTSEL_MASK,
                ADC_CFGR_EXTEN_RISING | priv->extsel);

  /* Configure the timer channel to drive the ADC */

  /* Enable Timer clocking */

  modifyreg32(priv->trcc_enr, 0, priv->trcc_en);

  /* Calculate optimal values for the timer prescaler and for the timer
   * reload register.  If freq is the desired frequency, then
   *
   *   reload = timclk / freq
   *   reload = (pclck / prescaler) / freq
   *
   * There are many solutions to do this, but the best solution will be the
   * one that has the largest reload value and the smallest prescaler value.
   * That is the solution that should give us the most accuracy in the timer
   * control.  Subject to:
   *
   *   0 <= prescaler  <= 65536
   *   1 <= reload <= 65535
   *
   * So ( prescaler = pclck / 65535 / freq ) would be optimal.
   */

  prescaler = (priv->pclck / priv->freq + 65534) / 65535;

  /* We need to decrement the prescaler value by one, but only, the value
   * does not underflow.
   */

  if (prescaler < 1)
    {
      awarn("WARNING: Prescaler underflowed.\n");
      prescaler = 1;
    }

  /* Check for overflow */

  else if (prescaler > 65536)
    {
      awarn("WARNING: Prescaler overflowed.\n");
      prescaler = 65536;
    }

  timclk = priv->pclck / prescaler;

  reload = timclk / priv->freq;
  if (reload < 1)
    {
      awarn("WARNING: Reload value underflowed.\n");
      reload = 1;
    }

  else if (reload > 65535)
    {
      awarn("WARNING: Reload value overflowed.\n");
      reload = 65535;
    }

  /* Disable the timer until we get it configured */

  adc_timstart(priv, false);

  /* Set up the timer CR1 register.
   *
   * Select the Counter Mode == count up:
   *
   * ATIM_CR1_EDGE: The counter counts up or down depending on the
   *                direction bit(DIR).
   * ATIM_CR1_DIR: 0: count up, 1: count down
   *
   * Set the clock division to zero for all
   */

  clrbits = GTIM_CR1_DIR | GTIM_CR1_CMS_MASK | GTIM_CR1_CKD_MASK;
  setbits = GTIM_CR1_EDGE;
  tim_modifyreg(priv, STM32_GTIM_CR1_OFFSET, clrbits, setbits);

  /* Set the reload and prescaler values */

  tim_putreg(priv, STM32_GTIM_PSC_OFFSET, prescaler - 1);
  tim_putreg(priv, STM32_GTIM_ARR_OFFSET, reload);

  /* Clear the advanced timers repetition counter in TIM1 */

  if (priv->tbase == STM32_TIM1_BASE || priv->tbase == STM32_TIM8_BASE)
    {
      tim_putreg(priv, STM32_ATIM_RCR_OFFSET, 0);
      tim_putreg(priv, STM32_ATIM_BDTR_OFFSET, ATIM_BDTR_MOE); /* Check me */
    }

  /* TIMx event generation: Bit 0 UG: Update generation */

  tim_putreg(priv, STM32_GTIM_EGR_OFFSET, GTIM_EGR_UG);

  /* Handle channel specific setup */

  ocmode1 = 0;
  ocmode2 = 0;

  switch (priv->trigger)
    {
      case 0: /* TimerX CC1 event */
        {
          ccenable = ATIM_CCER_CC1E;
          ocmode1  = (ATIM_CCMR_CCS_CCOUT << ATIM_CCMR1_CC1S_SHIFT) |
                     (ATIM_CCMR_MODE_PWM1 << ATIM_CCMR1_OC1M_SHIFT) |
                     ATIM_CCMR1_OC1PE;

          /* Set the event CC1 */

          egr      = ATIM_EGR_CC1G;

          /* Set the duty cycle by writing to the CCR register for this
           * channel
           */

          tim_putreg(priv, STM32_GTIM_CCR1_OFFSET, (uint16_t)(reload >> 1));
        }
        break;

      case 1: /* TimerX CC2 event */
        {
          ccenable = ATIM_CCER_CC2E;
          ocmode1  = (ATIM_CCMR_CCS_CCOUT << ATIM_CCMR1_CC2S_SHIFT) |
                     (ATIM_CCMR_MODE_PWM1 << ATIM_CCMR1_OC2M_SHIFT) |
                     ATIM_CCMR1_OC2PE;

          /* Set the event CC2 */

          egr      = ATIM_EGR_CC2G;

          /* Set the duty cycle by writing to the CCR register for this
           * channel
           */

          tim_putreg(priv, STM32_GTIM_CCR2_OFFSET, (uint16_t)(reload >> 1));
        }
        break;

      case 2: /* TimerX CC3 event */
        {
          ccenable = ATIM_CCER_CC3E;
          ocmode2  = (ATIM_CCMR_CCS_CCOUT << ATIM_CCMR2_CC3S_SHIFT) |
                     (ATIM_CCMR_MODE_PWM1 << ATIM_CCMR2_OC3M_SHIFT) |
                     ATIM_CCMR2_OC3PE;

          /* Set the event CC3 */

          egr      = ATIM_EGR_CC3G;

          /* Set the duty cycle by writing to the CCR register for this
           * channel
           */

          tim_putreg(priv, STM32_GTIM_CCR3_OFFSET, (uint16_t)(reload >> 1));
        }
        break;

      case 3: /* TimerX CC4 event */
        {
          ccenable = ATIM_CCER_CC4E;
          ocmode2  = (ATIM_CCMR_CCS_CCOUT << ATIM_CCMR2_CC4S_SHIFT) |
                     (ATIM_CCMR_MODE_PWM1 << ATIM_CCMR2_OC4M_SHIFT) |
                     ATIM_CCMR2_OC4PE;

          /* Set the event CC4 */

          egr      = ATIM_EGR_CC4G;

          /* Set the duty cycle by writing to the CCR register for this
           * channel
           */

          tim_putreg(priv, STM32_GTIM_CCR4_OFFSET, (uint16_t)(reload >> 1));
        }
        break;

      case 4: /* TimerX TRGO event */
        {
          /* Set the event TRGO */

          ccenable = 0;
          egr      = GTIM_EGR_TG;

          tim_modifyreg(priv, STM32_GTIM_CR2_OFFSET, clrbits,
                        GTIM_CR2_MMS_UPDATE);
        }
        break;

      case 5: /* TimerX TRGO2 event */
        {
          /* Set the event TRGO2 */

          ccenable = 0;
          egr      = GTIM_EGR_TG;

          tim_modifyreg32(priv, STM32_GTIM_CR2_OFFSET, clrbits,
                          ATIM_CR2_MMS2_UPDATE);
        }
        break;

      default:
        aerr("ERROR: No such trigger: %d\n", priv->trigger);
        return -EINVAL;
    }

  /* Disable the Channel by resetting the CCxE Bit in the CCER register */

  ccer = tim_getreg(priv, STM32_GTIM_CCER_OFFSET);
  ccer &= ~ccenable;
  tim_putreg(priv, STM32_GTIM_CCER_OFFSET, ccer);

  /* Fetch the CR2, CCMR1, and CCMR2 register (already have ccer) */

  cr2   = tim_getreg(priv, STM32_GTIM_CR2_OFFSET);
  ccmr1 = tim_getreg(priv, STM32_GTIM_CCMR1_OFFSET);
  ccmr2 = tim_getreg(priv, STM32_GTIM_CCMR2_OFFSET);

  /* Reset the Output Compare Mode Bits and set the select output compare
   * mode
   */

  ccmr1 &= ~(ATIM_CCMR1_CC1S_MASK | ATIM_CCMR1_OC1M_MASK | ATIM_CCMR1_OC1PE |
             ATIM_CCMR1_CC2S_MASK | ATIM_CCMR1_OC2M_MASK | ATIM_CCMR1_OC2PE);
  ccmr2 &= ~(ATIM_CCMR2_CC3S_MASK | ATIM_CCMR2_OC3M_MASK | ATIM_CCMR2_OC3PE |
             ATIM_CCMR2_CC4S_MASK | ATIM_CCMR2_OC4M_MASK | ATIM_CCMR2_OC4PE);
  ccmr1 |= ocmode1;
  ccmr2 |= ocmode2;

  /* Reset the output polarity level of all channels (selects high
   * polarity)
   */

  ccer &= ~(ATIM_CCER_CC1P | ATIM_CCER_CC2P |
            ATIM_CCER_CC3P | ATIM_CCER_CC4P);

  /* Enable the output state of the selected channel (only) */

  ccer &= ~(ATIM_CCER_CC1E | ATIM_CCER_CC2E |
            ATIM_CCER_CC3E | ATIM_CCER_CC4E);
  ccer |= ccenable;

  if (priv->tbase == STM32_TIM1_BASE || priv->tbase == STM32_TIM8_BASE)
    {
      /* Reset output N polarity level, output N state, output compare state,
       * output compare N idle state.
       */

      ccer &= ~(ATIM_CCER_CC1NE | ATIM_CCER_CC1NP |
                ATIM_CCER_CC2NE | ATIM_CCER_CC2NP |
                ATIM_CCER_CC3NE | ATIM_CCER_CC3NP |
                ATIM_CCER_CC4NP);

      /* Reset the output compare and output compare N IDLE State */

      cr2 &= ~(ATIM_CR2_OIS1 | ATIM_CR2_OIS1N |
               ATIM_CR2_OIS2 | ATIM_CR2_OIS2N |
               ATIM_CR2_OIS3 | ATIM_CR2_OIS3N |
               ATIM_CR2_OIS4);
    }
  else
    {
      ccer &= ~(GTIM_CCER_CC1NP | GTIM_CCER_CC2NP | GTIM_CCER_CC3NP);
    }

  /* Save the modified register values */

  tim_putreg(priv, STM32_GTIM_CR2_OFFSET, cr2);
  tim_putreg(priv, STM32_GTIM_CCMR1_OFFSET, ccmr1);
  tim_putreg(priv, STM32_GTIM_CCMR2_OFFSET, ccmr2);
  tim_putreg(priv, STM32_GTIM_CCER_OFFSET, ccer);
  tim_putreg(priv, STM32_GTIM_EGR_OFFSET, egr);

  /* Set the ARR Preload Bit */

  tim_modifyreg(priv, STM32_GTIM_CR1_OFFSET, 0, GTIM_CR1_ARPE);

  /* Enable the timer counter.  With circular DMA capture configured, the
   * counter is started later by ANIOC_STM32_ADC_DMA_START so that no
   * conversion is triggered before the DMA stream is ready.
   */

#ifdef ADC_HAVE_DMA
  if (!priv->hasdma)
#endif
    {
      adc_timstart(priv, true);
    }

  tim_dumpregs(priv, "After starting timers");

  return OK;
}
#endif

/****************************************************************************
 * Name: adc_pm_prepare
 *
 * Description:
 *   Called by power management framework when it wants to enter low power
 *   states. Check if ADC is in progress and if so prevent from entering
 *   STOP.
 *
 ****************************************************************************/

#ifdef CONFIG_PM
static int adc_pm_prepare(struct pm_callback_s *cb, int domain,
                          enum pm_state_e state)
{
  struct stm32_dev_s *priv =
      container_of(cb, struct stm32_dev_s, pm_callback);
  uint32_t regval;

  regval = adc_getreg(priv, STM32_ADC_CR_OFFSET);
  if ((state >= PM_IDLE) && (regval & ADC_CR_ADSTART))
    {
      return -EBUSY;
    }

  return OK;
}
#endif

/****************************************************************************
 * Name: adc_wdog_enable
 *
 * Description:
 *   Enable the analog watchdog.
 *
 ****************************************************************************/

static void adc_wdog_enable(struct stm32_dev_s *priv)
{
  uint32_t regval;

  /* Initialize the Analog watchdog enable */

  regval  = adc_getreg(priv, STM32_ADC_CFGR_OFFSET);
  regval |= ADC_CFGR_AWD1EN | ADC_CFGR_CONT | ADC_CFGR_OVRMOD;
  adc_putreg(priv, STM32_ADC_CFGR_OFFSET, regval);

  /* Switch to analog watchdog interrupt */

  regval = adc_getreg(priv, STM32_ADC_IER_OFFSET);
  regval |= ADC_INT_AWD1;
  regval &= ~ADC_INT_EOC;
  adc_putreg(priv, STM32_ADC_IER_OFFSET, regval);
}

/****************************************************************************
 * Name: adc_startconv
 *
 * Description:
 *   Start (or stop) the ADC conversion process
 *
 * Input Parameters:
 *   priv - A reference to the ADC block status
 *   enable - True: Start conversion
 *
 * Returned Value:
 *
 ****************************************************************************/

static void adc_startconv(struct stm32_dev_s *priv, bool enable)
{
  uint32_t regval;

  ainfo("enable: %d\n", enable ? 1 : 0);

  regval = adc_getreg(priv, STM32_ADC_CR_OFFSET);
  if (enable)
    {
      /* Start conversion of regular channels */

      regval |= ADC_CR_ADSTART;
    }
  else
    {
      /* Disable the conversion of regular channels */

      regval |= ADC_CR_ADSTP;
    }

  adc_putreg(priv, STM32_ADC_CR_OFFSET, regval);
}

/****************************************************************************
 * Name: adc_rccreset
 *
 * Description:
 *   Deinitializes the ADCx peripheral registers to their default
 *   reset values. It could set all the ADCs configured.
 *
 * Input Parameters:
 *   priv - A reference to the ADC block status
 *   reset - Condition, set or reset
 *
 * Returned Value:
 *
 ****************************************************************************/

static void adc_rccreset(struct stm32_dev_s *priv, bool reset)
{
  irqstate_t flags;
  uint32_t regval;
  uint32_t reg = STM32_RCC_AHB4RSTR;
  uint32_t bit = RCC_AHB4RSTR_ADC3RST;

  /* Pick the appropriate bit in the AHBx reset register. */

  if (priv->intf != 3)
    {
      reg = STM32_RCC_AHB1RSTR;
      bit = RCC_AHB1RSTR_ADC12RST;
    }

  /* First must disable interrupts because the AHB2RSTR register is used by
   * several different drivers.
   */

  flags = enter_critical_section();

  /* Set or clear the selected bit in the AHB2 reset register */

  regval = getreg32(reg);
  if (reset)
    {
      regval |= bit;
    }
  else
    {
      regval &= ~bit;
    }

  putreg32(regval, reg);
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: adc_enable
 *
 * Description:
 *   Enables the specified ADC peripheral.
 *
 * Input Parameters:
 *   priv - A reference to the ADC block status
 *
 * Returned Value:
 *
 ****************************************************************************/

static void adc_enable(struct stm32_dev_s *priv)
{
  uint32_t regval;

  regval = adc_getreg(priv, STM32_ADC_CR_OFFSET);

  /* Exit deep power down mode and enable voltage regulator */

  regval &= ~ADC_CR_DEEPPWD;
  regval |= ADC_CR_ADVREGEN;
  adc_putreg(priv, STM32_ADC_CR_OFFSET, regval);

  /* Wait for voltage regulator to power up */

  up_udelay(20);

  /* Enable ADC calibration. ADCALDIF == 0 so this is only for
   * single-ended conversions, not for differential ones.
   */

  regval |= ADC_CR_ADCAL;
  adc_putreg(priv, STM32_ADC_CR_OFFSET, regval);

  /* Wait for calibration to complete */

  while (adc_getreg(priv, STM32_ADC_CR_OFFSET) & ADC_CR_ADCAL);

  /* Enable ADC
   * Note: ADEN bit cannot be set during ADCAL=1 and 4 ADC clock cycle
   * after the ADCAL bit is cleared by hardware. If we are using SYSCLK
   * as ADC clock source, this is the same as time taken to execute 4
   * ARM instructions.
   */

  regval  = adc_getreg(priv, STM32_ADC_CR_OFFSET);
  regval |= ADC_CR_ADEN;
  adc_putreg(priv, STM32_ADC_CR_OFFSET, regval);

  /* Wait for hardware to be ready for conversions */

  while (!(adc_getreg(priv, STM32_ADC_ISR_OFFSET) & ADC_INT_ADRDY));

  adc_modifyreg(priv, STM32_ADC_ISR_OFFSET, 0, ADC_INT_ADRDY);
}

/****************************************************************************
 * Name: adc_bind
 *
 * Description:
 *   Bind the upper-half driver callbacks to the lower-half implementation.
 *   This must be called early in order to receive ADC event notifications.
 *
 ****************************************************************************/

static int adc_bind(struct adc_dev_s *dev,
                    const struct adc_callback_s *callback)
{
  struct stm32_dev_s *priv = (struct stm32_dev_s *)dev->ad_priv;

  DEBUGASSERT(priv != NULL);
  priv->cb = callback;
  return OK;
}

/****************************************************************************
 * Name: adc_reset
 *
 * Description:
 *   Reset the ADC device.  Called early to initialize the hardware. This
 *   is called, before adc_setup() and on error conditions.
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

static void adc_reset(struct adc_dev_s *dev)
{
  struct stm32_dev_s *priv = (struct stm32_dev_s *)dev->ad_priv;

  ainfo("intf: ADC%d\n", priv->intf);

  /* Enable ADC reset state */

  adc_rccreset(priv, true);

  /* Release ADC from reset state */

  adc_rccreset(priv, false);
}

/****************************************************************************
 * Name: adc_res_valid
 *
 * Description:
 *   Check whether a resolution in bits is supported by the ADC (RM0433,
 *   ADC_CFGR RES[2:0]: 16/14/12/10/8 bit).
 *
 * Input Parameters:
 *   resolution - Resolution in bits to check
 *
 * Returned Value:
 *   True if the resolution is supported; false otherwise.
 *
 ****************************************************************************/

static bool adc_res_valid(uint8_t resolution)
{
  switch (resolution)
    {
      case 8:
      case 10:
      case 12:
      case 14:
      case 16:
        return true;

      default:
        return false;
    }
}

/****************************************************************************
 * Name: adc_res_field
 *
 * Description:
 *   Encode a resolution in bits into the ADC_CFGR RES field.  The 8-bit
 *   encoding differs between device revisions (RM0433, ADC_CFGR RES[2:0]):
 *   rev V uses 111 and rev Y uses 100; the revision is read from
 *   DBGMCU_IDCODE at runtime.  For 14/12 bit the rev Y encoding (001/010)
 *   is used: on rev V devices this selects the standard mode (not power
 *   optimized), which is functionally equivalent.
 *
 * Input Parameters:
 *   resolution - Resolution in bits (validated by adc_res_valid())
 *
 * Returned Value:
 *   The RES field value; ADC_CFGR_RES_16BIT for an invalid input.
 *
 ****************************************************************************/

static uint32_t adc_res_field(uint8_t resolution)
{
  switch (resolution)
    {
      case 16:
        return ADC_CFGR_RES_16BIT;

      case 14:
        return ADC_CFGR_RES_14BIT;

      case 12:
        return ADC_CFGR_RES_12BIT;

      case 10:
        return ADC_CFGR_RES_10BIT;

      case 8:
        if ((getreg32(STM32_DEBUGMCU_BASE) & DBGMCU_IDCODE_REVID_MASK) ==
            STM32_IDCODE_REVID_V)
          {
            return 7 << ADC_CFGR_RES_SHIFT;
          }

        return 4 << ADC_CFGR_RES_SHIFT;

      default:
        return ADC_CFGR_RES_16BIT;
    }
}

/****************************************************************************
 * Name: adc_apply_config
 *
 * Description:
 *   Apply the sample time code to SMPR1/SMPR2 (all channels) and the
 *   resolution to ADC_CFGR RES.  RM0433 allows writing these registers
 *   only when no conversion is armed or running (ADSTART = 0 and
 *   JADSTART = 0); the caller must guarantee the quiescent state.
 *
 * Input Parameters:
 *   priv       - A reference to the ADC block status
 *   smpr       - Sample time code (0-7) applied to every channel
 *   resolution - Conversion resolution in bits (8/10/12/14/16)
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int adc_apply_config(struct stm32_dev_s *priv, uint8_t smpr,
                            uint8_t resolution)
{
  if (smpr > ADC_SMPR_810p5 || !adc_res_valid(resolution))
    {
      return -EINVAL;
    }

  /* RM0433: SMPR and CFGR RES may only be written when ADSTART = 0 and
   * JADSTART = 0 (no conversion armed or running).
   */

  if ((adc_getreg(priv, STM32_ADC_CR_OFFSET) &
       (ADC_CR_ADSTART | ADC_CR_JADSTART)) != 0)
    {
      return -EBUSY;
    }

  priv->smpr       = smpr;
  priv->resolution = resolution;

  adc_putreg(priv, STM32_ADC_SMPR1_OFFSET, ADC_SMPR1_CODE(smpr));
  adc_putreg(priv, STM32_ADC_SMPR2_OFFSET, ADC_SMPR2_CODE(smpr));
  adc_modifyreg(priv, STM32_ADC_CFGR_OFFSET, ADC_CFGR_RES_MASK,
                adc_res_field(resolution));

  return OK;
}

/****************************************************************************
 * Name: adc_setup
 *
 * Description:
 *   Configure the ADC. This method is called the first time that the ADC
 *   device is opened.  This will occur when the port is first opened.
 *   This setup includes configuring and attaching ADC interrupts.
 *   Interrupts are all disabled upon return.
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

static int adc_setup(struct adc_dev_s *dev)
{
  struct stm32_dev_s *priv = (struct stm32_dev_s *)dev->ad_priv;
  int ret;
  int i;
  irqstate_t flags;
  uint32_t clrbits;
  uint32_t setbits;

  /* Attach the ADC interrupt */

  ret = irq_attach(priv->irq, priv->isr, NULL);
  if (ret < 0)
    {
      ainfo("irq_attach failed: %d\n", ret);
      return ret;
    }

  flags = enter_critical_section();

  /* Make sure that the ADC device is in the powered up, reset state.
   * Since reset is shared between ADC1 and ADC2, don't reset one if the
   * other has already been reset. (We only need to worry about this if both
   * ADC1 and ADC2 are enabled.)
   */

#if defined(CONFIG_STM32_ADC1) && defined(CONFIG_STM32_ADC2)
  if ((dev == &g_adcdev1 &&
      !((struct stm32_dev_s *)g_adcdev2.ad_priv)->initialized) ||
     (dev == &g_adcdev2 &&
      !((struct stm32_dev_s *)g_adcdev1.ad_priv)->initialized))
#endif
    {
      adc_reset(dev);
    }

  /* Validate the startup configuration values (Kconfig defaults) */

  if (priv->smpr > ADC_SMPR_810p5)
    {
      awarn("WARNING: invalid SMPR code %u, using %d\n",
            (unsigned)priv->smpr, (int)ADC_SMPR_810p5);
      priv->smpr = ADC_SMPR_810p5;
    }

  if (!adc_res_valid(priv->resolution))
    {
      awarn("WARNING: invalid resolution %u bits, using 16\n",
            (unsigned)priv->resolution);
      priv->resolution = 16;
    }

  /* Initialize the same sample time for each ADC.
   * During sample cycles channel selection bits must remain unchanged.
   */

  adc_putreg(priv, STM32_ADC_SMPR1_OFFSET, ADC_SMPR1_CODE(priv->smpr));
  adc_putreg(priv, STM32_ADC_SMPR2_OFFSET, ADC_SMPR2_CODE(priv->smpr));

  /* Set the resolution of the conversion. */

  clrbits = ADC_CFGR_RES_MASK | ADC_CFGR_DMNGT_MASK;
  setbits = adc_res_field(priv->resolution);

#ifdef ADC_HAVE_DMA
  if (priv->hasdma)
    {
      /* Enable circular DMA mode: the ADC generates a DMA request for
       * every conversion and the circular stream wraps around the whole
       * buffer (RM0433, DMNGT=11).
       */

      setbits |= ADC_CFGR_DMNGT_DMA_CIR;
    }
#endif

#ifdef ADC_HAVE_DFSDM
  if (priv->hasdfsdm)
    {
      /* Enable routing to DFSDM */

      setbits |= ADC_CFGR_DMNGT_DFSDM;
    }
#endif

  /* Disable continuous mode */

  clrbits |= ADC_CFGR_CONT;

  /* Disable external trigger for regular channels */

  clrbits |= ADC_CFGR_EXTEN_MASK;
  setbits |= ADC_CFGR_EXTEN_NONE;

  /* Set overrun mode to preserve the data register */

  clrbits |= ADC_CFGR_OVRMOD;

  /* Set CFGR configuration */

  adc_modifyreg(priv, STM32_ADC_CFGR_OFFSET, clrbits, setbits);

  /* Set CFGR2 configuration to align right no oversample */

  clrbits = ADC_CFGR2_ROVSE | ADC_CFGR2_JOVSE | ADC_CFGR2_OVSS_MASK \
          | ADC_CFGR2_OVSR_MASK | ADC_CFGR2_LSHIFT_MASK;
  setbits = 0;

  adc_modifyreg(priv, STM32_ADC_CFGR2_OFFSET, clrbits, setbits);

  /* Configuration of the channel conversions */

  adc_set_ch(dev, 0);

  /* ADC CCR configuration */

  clrbits = ADC_CCR_PRESC_MASK | ADC_CCR_VREFEN |
            ADC_CCR_VSENSEEN | ADC_CCR_VBATEN;
  setbits = ADC_CCR_CKMODE_ASYCH;

  adc_internal(priv, &setbits);

  adc_modifyregm(priv, STM32_ADC_CCR_OFFSET, clrbits, setbits);

  adc_setupclock(priv);

#ifdef ADC_HAVE_DMA

  /* Allocate the DMA channel.  The circular capture itself is started
   * later by ANIOC_STM32_ADC_DMA_START (zero-copy API).
   */

  if (priv->hasdma)
    {
      /* Stop and free DMA if it was started before */

      if (priv->dma != NULL)
        {
          stm32_dmastop(priv->dma);
          stm32_dmafree(priv->dma);
        }

      priv->dma = stm32_dmachannel(priv->dmachan);
      if (priv->dma == NULL)
        {
          aerr("ERROR: Failed to allocate DMA channel\n");
          leave_critical_section(flags);
          return -EINVAL;
        }

      /* Initialize the half-event queue and semaphore */

      priv->dma_active     = false;
      priv->halfint        = false;
      priv->lost_halves    = 0;
      nxsem_init(&priv->dma_halfsem, 0, 0);
      priv->dma_half_q_head = 0;
      priv->dma_half_q_tail = 0;
    }

#endif

  /* Set up the PCSEL bits. */

  setbits = 0;
  clrbits = ADC_PCSEL_PCSEL_ALL;
  for (i = 0; i < priv->cchannels; i++)
    {
      setbits |= 1 << priv->chanlist[i];
    }

  setbits &= ADC_PCSEL_PCSEL_ALL;

  adc_modifyreg(priv, STM32_ADC_PCSEL_OFFSET, clrbits, setbits);

  /* Set ADEN to wake up the ADC from Power Down. */

  adc_enable(priv);

#ifdef ADC_HAVE_TIMER
  if (priv->tbase != 0)
    {
      ret = adc_timinit(priv);
      if (ret < 0)
        {
          aerr("ERROR: adc_timinit failed: %d\n", ret);
        }

      /* With circular DMA capture configured, the trigger timer and the
       * regular group are armed later by ANIOC_STM32_ADC_DMA_START so that
       * no conversion runs before the DMA stream is ready.
       */

#ifdef ADC_HAVE_DMA
      if (!priv->hasdma)
#endif
        {
          adc_startconv(priv, ret < 0 ? false : true);
        }
    }
#endif

  leave_critical_section(flags);

  ainfo("ISR:   0x%08" PRIx32 " CR:    0x%08" PRIx32 " "
        "CFGR:  0x%08" PRIx32 " CFGR2: 0x%08" PRIx32 "\n",
        adc_getreg(priv, STM32_ADC_ISR_OFFSET),
        adc_getreg(priv, STM32_ADC_CR_OFFSET),
        adc_getreg(priv, STM32_ADC_CFGR_OFFSET),
        adc_getreg(priv, STM32_ADC_CFGR2_OFFSET));
  ainfo("SQR1:  0x%08" PRIx32 " SQR2:  0x%08" PRIx32 " "
        "SQR3:  0x%08" PRIx32 " SQR4:  0x%08" PRIx32 "\n",
        adc_getreg(priv, STM32_ADC_SQR1_OFFSET),
        adc_getreg(priv, STM32_ADC_SQR2_OFFSET),
        adc_getreg(priv, STM32_ADC_SQR3_OFFSET),
        adc_getreg(priv, STM32_ADC_SQR4_OFFSET));
  ainfo("CCR:   0x%08" PRIx32 "\n", adc_getregm(priv, STM32_ADC_CCR_OFFSET));

  /* Enable the ADC interrupt */

  ainfo("Enable the ADC interrupt: irq=%d\n", priv->irq);
  up_enable_irq(priv->irq);

  priv->initialized = true;

  return ret;
}

/****************************************************************************
 * Name: adc_shutdown
 *
 * Description:
 *   Disable the ADC.  This method is called when the ADC device is closed.
 *   This method reverses the operation the setup method.
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

static void adc_shutdown(struct adc_dev_s *dev)
{
  struct stm32_dev_s *priv = (struct stm32_dev_s *)dev->ad_priv;

#ifdef ADC_HAVE_DMA
  /* Stop the circular DMA capture and release the resources */

  if (priv->hasdma)
    {
      adc_dma_stop(priv);

      if (priv->dma != NULL)
        {
          stm32_dmafree(priv->dma);
          priv->dma = NULL;
        }

      nxsem_destroy(&priv->dma_halfsem);
    }
#endif

  /* Stop the ADC */

  adc_startconv(priv, false);

  /* Disable ADC interrupts and detach the ADC interrupt handler */

  up_disable_irq(priv->irq);
  irq_detach(priv->irq);

  /* Disable and reset the ADC module */

  adc_reset(dev);

  priv->initialized = false;
}

/****************************************************************************
 * Name: adc_rxint
 *
 * Description:
 *   Call to enable or disable RX interrupts.
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

static void adc_rxint(struct adc_dev_s *dev, bool enable)
{
  struct stm32_dev_s *priv = (struct stm32_dev_s *)dev->ad_priv;
  uint32_t regval;

  ainfo("intf: %d enable: %d\n", priv->intf, enable ? 1 : 0);

#ifdef ADC_HAVE_DMA
  if (priv->hasdma)
    {
      /* Circular DMA capture delivers data through the DMA buffer and
       * ANIOC_STM32_ADC_DMA_GET_EVENT.  Per-conversion interrupts would
       * fire at the sampling rate and are not used in this mode.
       */

      return;
    }
#endif

  regval = adc_getreg(priv, STM32_ADC_IER_OFFSET);
  if (enable)
    {
      /* Enable end of conversion and overrun interrupts */

      regval |= ADC_INT_EOC | ADC_INT_OVR;
    }
  else
    {
      /* Disable all interrupts */

      regval &= ~ADC_INT_MASK;
    }

  adc_putreg(priv, STM32_ADC_IER_OFFSET, regval);
}

/****************************************************************************
 * Name: adc_setupclock
 ****************************************************************************/

static void adc_setupclock(struct stm32_dev_s *priv)
{
  uint32_t max_clock = 36000000;
  uint32_t src_clock;
  uint32_t adc_clock;
  uint32_t setbits = 0;

  /* The maximum clock is different for rev Y devices and rev V devices.
   * rev V can support an ADC clock of up to 50MHz. rev Y only supports
   * up to 36MHz.  Later revisions (REV_ID 0x2007, marked T, 4, 5 or 6)
   * share the rev V ADC.
   */

  if ((getreg32(STM32_DEBUGMCU_BASE) & DBGMCU_IDCODE_REVID_MASK) >=
      STM32_IDCODE_REVID_V)
    {
      /* The max fadc is 50MHz, but there is an always-present /2 divider
       * after the configurable prescaler.  Therefore, the max clock out of
       * the prescaler block is 2*50=100MHz
       */

      max_clock = 100000000;
    }

#if STM32_RCC_D3CCIPR_ADCSRC == RCC_D3CCIPR_ADCSEL_PLL2
  src_clock = STM32_PLL2P_FREQUENCY;
#elif STM32_RCC_D3CCIPR_ADCSRC == RCC_D3CCIPR_ADCSEL_PLL3
  src_clock = STM32_PLL3R_FREQUENCY;
#elif STM32_RCC_D3CCIPR_ADCSRC == RCC_D3CCIPR_ADCSEL_PER
#  error ADCSEL_PER not supported
#else
  src_clock = STM32_PLL2P_FREQUENCY;
#endif

  if (src_clock <= max_clock)
    {
      setbits = ADC_CCR_PRESC_NOT_DIV;
      adc_clock = src_clock;
    }
  else if (src_clock / 2 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV2;
      adc_clock = src_clock / 2;
    }
  else if (src_clock / 4 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV4;
      adc_clock = src_clock / 4;
    }
  else if (src_clock / 6 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV6;
      adc_clock = src_clock / 6;
    }
  else if (src_clock / 8 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV8;
      adc_clock = src_clock / 8;
    }
  else if (src_clock / 10 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV10;
      adc_clock = src_clock / 10;
    }
  else if (src_clock / 12 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV12;
      adc_clock = src_clock / 12;
    }
  else if (src_clock / 16 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV16;
      adc_clock = src_clock / 16;
    }
  else if (src_clock / 32 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV32;
      adc_clock = src_clock / 32;
    }
  else if (src_clock / 64 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV64;
      adc_clock = src_clock / 64;
    }
  else if (src_clock / 128 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV128;
      adc_clock = src_clock / 128;
    }
  else if (src_clock / 256 <= max_clock)
    {
      setbits = ADC_CCR_PRESC_DIV256;
      adc_clock = src_clock / 256;
    }
  else
    {
      aerr("ERROR: source clock too high\n");
    }

  /* Write the prescaler to the CCR register */

  adc_modifyregm(priv, STM32_ADC_CCR_OFFSET, ADC_CCR_PRESC_MASK, setbits);

  if ((getreg32(STM32_DEBUGMCU_BASE) & DBGMCU_IDCODE_REVID_MASK) >=
      STM32_IDCODE_REVID_V)
    {
      if (adc_clock >= 25000000)
        {
          setbits = ADC_CR_BOOST_50_MHZ;
        }
      else if (adc_clock >= 12500000)
        {
          setbits = ADC_CR_BOOST_25_MHZ;
        }
      else if (adc_clock >=  6250000)
        {
          setbits = ADC_CR_BOOST_12p5_MHZ;
        }
      else
        {
          setbits = ADC_CR_BOOST_6p25_MHZ;
        }
    }
  else
    {
      if (adc_clock >= 20000000)
        {
          setbits = ADC_CR_BOOST;
        }
      else
        {
          setbits = 0;
        }
    }

  adc_modifyregm(priv, STM32_ADC_CR_OFFSET, ADC_CR_BOOST_MASK, setbits);
}

/****************************************************************************
 * Name: adc_sqrbits
 ****************************************************************************/

static uint32_t adc_sqrbits(struct stm32_dev_s *priv, int first,
                            int last, int offset)
{
  uint32_t bits = 0;
  int i;

  for (i = first - 1;
       i < priv->rnchannels && i < last;
       i++, offset += ADC_SQ_OFFSET)
    {
      bits |= (uint32_t)priv->chanlist[i] << offset;
    }

  return bits;
}

/****************************************************************************
 * Name: adc_internal
 ****************************************************************************/

static bool adc_internal(struct stm32_dev_s * priv, uint32_t *adc_ccr)
{
  int i;
  bool internal = false;

  if (priv->intf == 3)
    {
      for (i = 0; i < priv->rnchannels; i++)
        {
          if (priv->chanlist[i] > ADC_EXTERNAL_CHAN_MAX)
            {
              internal = true;
              switch (priv->chanlist[i])
                {
                  case 17:
                    *adc_ccr |= ADC_CCR_VBATEN;
                    break;

                  case 18:
                    *adc_ccr |= ADC_CCR_VSENSEEN;
                    break;

                  case 19:
                    *adc_ccr |= ADC_CCR_VREFEN;
                    break;
                }
            }
        }
    }

  return internal;
}

/****************************************************************************
 * Name: adc_set_offset
 ****************************************************************************/

#ifdef ADC_HAVE_DFSDM
static int adc_setoffset(struct stm32_dev_s *priv, uint8_t ch, uint8_t i,
                         uint16_t offset)
{
  uint32_t reg;
  uint32_t regval;

  if (i >= 4)
    {
      /* There are only four offset registers. */

      return -E2BIG;
    }

  reg = STM32_ADC_OFR1_OFFSET + i * 4;

  regval = ADC_OFR_OFFSETY_EN;
  adc_putreg(priv, reg, regval);

  regval |= ADC_OFR_OFFSETY_CH(ch) | ADC_OFR_OFFSETY(offset);
  adc_putreg(priv, reg, regval);
  return OK;
}
#endif

/****************************************************************************
 * Name: adc_set_ch
 *
 * Description:
 *   Sets the ADC channel.
 *
 * Input Parameters:
 *   dev - pointer to device structure used by the driver
 *   ch  - ADC channel number + 1. 0 reserved for all configured channels
 *
 * Returned Value:
 *   int - errno
 *
 ****************************************************************************/

static int adc_set_ch(struct adc_dev_s *dev, uint8_t ch)
{
  struct stm32_dev_s *priv = (struct stm32_dev_s *)dev->ad_priv;
  uint32_t bits;
  int i;

  if (ch == 0)
    {
      priv->current   = 0;
      priv->rnchannels = priv->cchannels;
    }
  else
    {
      for (i = 0; i < priv->cchannels && priv->chanlist[i] != ch - 1; i++);

      if (i >= priv->cchannels)
        {
          return -ENODEV;
        }

      priv->current   = i;
      priv->rnchannels = 1;
    }

  DEBUGASSERT(priv->rnchannels <= CONFIG_STM32_ADC_MAX_SAMPLES);

  bits = adc_sqrbits(priv, ADC_SQR4_FIRST, ADC_SQR4_LAST,
                     ADC_SQR4_SQ_OFFSET);
  adc_modifyreg(priv, STM32_ADC_SQR4_OFFSET, ~ADC_SQR4_RESERVED, bits);

  bits = adc_sqrbits(priv, ADC_SQR3_FIRST, ADC_SQR3_LAST,
                     ADC_SQR3_SQ_OFFSET);
  adc_modifyreg(priv, STM32_ADC_SQR3_OFFSET, ~ADC_SQR3_RESERVED, bits);

  bits = adc_sqrbits(priv, ADC_SQR2_FIRST, ADC_SQR2_LAST,
                     ADC_SQR2_SQ_OFFSET);
  adc_modifyreg(priv, STM32_ADC_SQR2_OFFSET, ~ADC_SQR2_RESERVED, bits);

  bits = ((uint32_t)priv->rnchannels - 1) << ADC_SQR1_L_SHIFT |
         adc_sqrbits(priv, ADC_SQR1_FIRST, ADC_SQR1_LAST,
                     ADC_SQR1_SQ_OFFSET);
  adc_modifyreg(priv, STM32_ADC_SQR1_OFFSET, ~ADC_SQR1_RESERVED, bits);

#ifdef ADC_HAVE_DFSDM
  if (priv->hasdfsdm)
    {
      /* Convert 12-bit ADC result to signed 16-bit. */

      if (ch == 0)
        {
          for (i = 0; i < priv->cchannels; i++)
            {
              adc_setoffset(priv, priv->chanlist[i], i, 0x800);
            }
        }
      else
        {
          adc_setoffset(priv, priv->current, 0, 0x800);
        }
    }
#endif

  return OK;
}

/****************************************************************************
 * Name: adc_ioctl
 *
 * Description:
 *   All ioctl calls will be routed through this method.
 *
 * Input Parameters:
 *   dev - pointer to device structure used by the driver
 *   cmd - command
 *   arg - arguments passed with command
 *
 * Returned Value:
 *
 ****************************************************************************/

static int adc_ioctl(struct adc_dev_s *dev, int cmd, unsigned long arg)
{
  struct stm32_dev_s *priv = (struct stm32_dev_s *)dev->ad_priv;
  uint32_t regval;
  uint32_t tmp;
  int ret = OK;

  switch (cmd)
    {
      case ANIOC_TRIGGER:
        {
          priv->current = 0;
          adc_startconv(priv, true);
        }
        break;

      case ANIOC_GET_NCHANNELS:
        {
          /* Return the number of configured channels */

          ret = priv->cchannels;
        }
        break;

      case ANIOC_STM32_ADC_SET_CONFIG:
        {
          struct adc_stm32_config_s *req = (struct adc_stm32_config_s *)arg;

#         ifdef ADC_HAVE_DMA
          if (priv->dma_active)
            {
              /* Sample time and resolution must not change while a
               * capture is running.
               */

              ret = -EBUSY;
              break;
            }
#         endif

          ret = adc_apply_config(priv, req->smpr, req->resolution);
        }
        break;

      case ANIOC_WDOG_UPPER: /* Set watchdog upper threshold */
        {
          regval = adc_getreg(priv, STM32_ADC_LTR1_OFFSET);

          /* Verify new upper threshold greater than lower threshold */

          tmp = (regval & ADC_LTR1_LT_MASK) >> ADC_LTR1_LT_SHIFT;
          if (arg < tmp)
            {
              ret = -EINVAL;
              break;
            }

          /* Set the watchdog threshold register */

          regval = ((arg << ADC_HTR1_HT_SHIFT) & ADC_HTR1_HT_MASK);
          adc_putreg(priv, STM32_ADC_HTR1_OFFSET, regval);

          /* Ensure analog watchdog is enabled */

          adc_wdog_enable(priv);
        }
        break;

      case ANIOC_WDOG_LOWER: /* Set watchdog lower threshold */
        {
          regval = adc_getreg(priv, STM32_ADC_HTR1_OFFSET);

          /* Verify new lower threshold less than upper threshold */

          tmp = (regval & ADC_HTR1_HT_MASK) >> ADC_HTR1_HT_SHIFT;
          if (arg > tmp)
            {
              ret = -EINVAL;
              break;
            }

          /* Set the watchdog threshold register */

          regval = ((arg << ADC_LTR1_LT_SHIFT) & ADC_LTR1_LT_MASK);
          adc_putreg(priv, STM32_ADC_LTR1_OFFSET, regval);

          /* Ensure analog watchdog is enabled */

          adc_wdog_enable(priv);
        }
        break;

#ifdef ADC_HAVE_DMA
      case ANIOC_STM32_ADC_DMA_START:
        {
          struct adc_stm32_dma_start_s *req =
            (struct adc_stm32_dma_start_s *)arg;

          ret = adc_dma_start(priv, req->halfint);
        }
        break;

      case ANIOC_STM32_ADC_DMA_STOP:
        adc_dma_stop(priv);
        ret = OK;
        break;

      case ANIOC_STM32_ADC_DMA_GET_EVENT:
        {
          struct adc_stm32_dma_event_s *req =
            (struct adc_stm32_dma_event_s *)arg;
          uint32_t half_len = priv->buffer_len / 2;
          FAR uint16_t *buf;

          ret = nxsem_wait(&priv->dma_halfsem);
          if (ret == OK)
            {
              uint8_t h = priv->dma_half_q[priv->dma_half_q_tail];

              priv->dma_half_q_tail =
                (priv->dma_half_q_tail + 1) & 15;

              buf = priv->r_dmabuffer + h * half_len;

              /* Invalidate the D-cache for this half before handing the
               * pointer to the application: the DMA wrote it behind the
               * cache.
               */

#             ifdef CONFIG_ARMV7M_DCACHE
              up_invalidate_dcache((uintptr_t)buf,
                                   (uintptr_t)buf +
                                   half_len * sizeof(uint16_t));
#             endif

              req->half   = h;
              req->buffer = buf;
            }
        }
        break;

      case ANIOC_STM32_ADC_INFO:
        {
          struct adc_stm32_info_s *info = (struct adc_stm32_info_s *)arg;

          /* The actual resolution and sample time programmed into the
           * ADC (CFGR RES / SMPR1-SMPR2)
           */

          info->sample_bits         = priv->resolution;
          info->smpr                = priv->smpr;
          info->dma_enabled         = priv->dma_active;
          info->halfint_enabled     = priv->halfint;
          info->dma_buffer_size     = priv->buffer_len;
#         ifdef ADC_HAVE_TIMER
          info->dma_timer_frequency = priv->freq;
#         else
          info->dma_timer_frequency = 0;
#         endif
          info->lost_halves         = priv->lost_halves;
          info->dma_buffer          = priv->r_dmabuffer;
          ret = OK;
        }
        break;
#endif

      default:
        aerr("ERROR: Unknown cmd: %d\n", cmd);
        ret = -ENOTTY;
        break;
    }

  return ret;
}

/****************************************************************************
 * Name: adc_interrupt
 *
 * Description:
 *   Common ADC interrupt handler.
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

static int adc_interrupt(struct adc_dev_s *dev, uint32_t adcisr)
{
  struct stm32_dev_s *priv = (struct stm32_dev_s *)dev->ad_priv;
  int32_t value;

  /* Identifies the AWD interrupt */

  if ((adcisr & ADC_INT_AWD1) != 0)
    {
      value  = adc_getreg(priv, STM32_ADC_DR_OFFSET);
      value &= ADC_DR_MASK;

      awarn("WARNING: Analog Watchdog, Value (0x%03" PRIx32 ") "
            "out of range!\n", value);

      /* Stop ADC conversions to avoid continuous interrupts */

      adc_startconv(priv, false);

      /* Clear the interrupt. This register only accepts write 1's so its
       * safe to only set the 1 bit without regard for the rest of the
       * register
       */

      adc_putreg(priv, STM32_ADC_ISR_OFFSET, ADC_INT_AWD1);
    }

  /* OVR: Overrun */

  if ((adcisr & ADC_INT_OVR) != 0)
    {
      /* In case of a missed ISR - due to interrupt saturation -
       * the upper half needs to be informed to terminate properly.
       */

      awarn("WARNING: Overrun has occurred!\n");

      /* To make use of already sampled data the conversion needs to be
       * stopped first before reading out the data register.
       */

      adc_startconv(priv, false);

      while ((adc_getreg(priv, STM32_ADC_CR_OFFSET) & ADC_CR_ADSTART) != 0);

      /* Verify that the upper-half driver has bound its callback functions */

      if ((priv->cb != NULL) && (priv->cb->au_reset != NULL))
        {
          /* Notify upper-half driver about the overrun */

          priv->cb->au_reset(dev);
        }

      /* Clear the interrupt. This register only accepts write 1's so its
       * safe to only set the 1 bit without regard for the rest of the
       * register
       */

      adc_putreg(priv, STM32_ADC_ISR_OFFSET, ADC_INT_OVR);
    }

  /* EOC: End of conversion */

  if ((adcisr & ADC_INT_EOC) != 0)
    {
      /* Read from the ADC_DR register until 8 stage FIFO is empty.
       * The FIFO is first mentioned in STM32H7 Reference Manual
       * rev. 7, though, not yet indicated in the block diagram!
       */

      do
        {
          /* Read the converted value and clear EOC bit
           * (It is cleared by reading the ADC_DR)
           */

          value  = adc_getreg(priv, STM32_ADC_DR_OFFSET);
          value &= ADC_DR_MASK;

          /* Verify that the upper-half driver has bound its
           * callback functions
           */

          if (priv->cb != NULL)
            {
              /* Hand the ADC data to the ADC driver.  The ADC receive()
               * method accepts 3 parameters:
               *
               * 1) The first is the ADC device instance for this ADC block.
               * 2) The second is the channel number for the data, and
               * 3) The third is the converted data for the channel.
               */

              DEBUGASSERT(priv->cb->au_receive != NULL);
              priv->cb->au_receive(dev, priv->chanlist[priv->current],
                                   value);
            }

          /* Set the channel number of the next channel that will
           * complete conversion
           */

          priv->current++;

          if (priv->current >= priv->rnchannels)
            {
              /* Restart the conversion sequence from the beginning */

              priv->current = 0;
            }
        }
      while ((adc_getreg(priv, STM32_ADC_ISR_OFFSET) & ADC_INT_EOC) != 0);

      /* We don't add EOC to the bits to clear. It will cause a race
       * condition.  EOC should only be cleared by reading the ADC_DR
       */
    }

  return OK;
}

/****************************************************************************
 * Name: adc12_interrupt
 *
 * Description:
 *   ADC1/2 interrupt handler
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

#if defined(CONFIG_STM32_ADC1) || defined(CONFIG_STM32_ADC2)
static int adc12_interrupt(int irq, void *context, void *arg)
{
  uint32_t regval;
  uint32_t pending;

#ifdef CONFIG_STM32_ADC1
  regval  = getreg32(STM32_ADC1_ISR);
  pending = regval & ADC_INT_MASK;
  if (pending != 0)
    {
      adc_interrupt(&g_adcdev1, regval);
    }
#endif

#ifdef CONFIG_STM32_ADC2
  regval  = getreg32(STM32_ADC2_ISR);
  pending = regval & ADC_INT_MASK;
  if (pending != 0)
    {
      adc_interrupt(&g_adcdev2, regval);
    }
#endif

  return OK;
}
#endif

/****************************************************************************
 * Name: adc3_interrupt
 *
 * Description:
 *   ADC3 interrupt handler
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

#ifdef CONFIG_STM32_ADC3
static int adc3_interrupt(int irq, void *context, void *arg)
{
  uint32_t regval;
  uint32_t pending;

  regval  = getreg32(STM32_ADC3_ISR);
  pending = regval & ADC_INT_MASK;
  if (pending != 0)
    {
      adc_interrupt(&g_adcdev3, regval);
    }

  return OK;
}
#endif

#ifdef ADC_HAVE_DMA
/****************************************************************************
 * Name: adc_dma_start
 *
 * Description:
 *   Start the circular DMA capture.  The DMA stream is configured for
 *   circular peripheral-to-memory transfers from ADC_DR into the static
 *   buffer; then the regular group is armed and the trigger timer is
 *   started so that every timer TRGO event produces one conversion.
 *
 * Input Parameters:
 *   priv    - A reference to the ADC block status
 *   halfint - True: queue half-buffer events (stream mode)
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int adc_dma_start(struct stm32_dev_s *priv, bool halfint)
{
  struct stm32_dma_config_s dmacfg;

  if (!priv->hasdma || priv->dma == NULL)
    {
      return -EINVAL;
    }

  if (priv->dma_active)
    {
      return -EBUSY;
    }

  /* Reset the half-event queue */

  priv->dma_half_q_head = 0;
  priv->dma_half_q_tail = 0;
  priv->lost_halves     = 0;
  priv->halfint         = halfint;

  /* Configure the circular stream: ADC_DR -> buffer */

  dmacfg.paddr = priv->base + STM32_ADC_DR_OFFSET;
  dmacfg.maddr = (uint32_t)priv->r_dmabuffer;
  dmacfg.ndata = priv->buffer_len;
  dmacfg.cfg1  = ADC_DMA_CONTROL_WORD;
  dmacfg.cfg2  = 0;
  stm32_dmasetup(priv->dma, &dmacfg);

  /* Start the stream.  In circular mode the transfer-complete interrupt
   * always fires on buffer wrap and the half-transfer interrupt fires
   * when halfint is set.
   */

  stm32_dmastart(priv->dma, adc_dmaconvcallback, priv, halfint);

  /* Arm the regular group: ADSTART must be set before the external
   * trigger events arrive (RM0433).
   */

  adc_startconv(priv, true);

# ifdef ADC_HAVE_TIMER
  if (priv->tbase != 0)
    {
      adc_timstart(priv, true);
    }
# endif

  priv->dma_active = true;
  return OK;
}

/****************************************************************************
 * Name: adc_dma_stop
 *
 * Description:
 *   Stop the circular DMA capture.
 *
 * Input Parameters:
 *   priv - A reference to the ADC block status
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void adc_dma_stop(struct stm32_dev_s *priv)
{
  if (!priv->dma_active)
    {
      return;
    }

# ifdef ADC_HAVE_TIMER

  /* Stop the trigger timer first so that no new conversion is started */

  if (priv->tbase != 0)
    {
      adc_timstart(priv, false);
    }
# endif

  stm32_dmastop(priv->dma);

  /* Disarm the regular group: RM0433 allows rewriting SMPR/CFGR RES
   * only when ADSTART = 0, so the safe configuration window must
   * exist after the capture stopped.  ADSTP takes effect when the
   * running conversion completes; wait for ADSTART to clear (same
   * pattern as in the overrun handler).
   */

  adc_startconv(priv, false);
  while ((adc_getreg(priv, STM32_ADC_CR_OFFSET) & ADC_CR_ADSTART) != 0);

  priv->dma_active = false;
  priv->halfint    = false;
}

/****************************************************************************
 * Name: adc_dmaconvcallback
 *
 * Description:
 *   Callback for the circular DMA stream.  Called from the DMA interrupt
 *   on buffer wrap (transfer complete) and, when halfint is set, on half
 *   transfer.  Each event queues the index of the completed half for
 *   ANIOC_STM32_ADC_DMA_GET_EVENT; overflowed events are counted as lost.
 *
 * Input Parameters:
 *
 *   handle - handle to DMA
 *   isr    - stream interrupt status bits (DMA_STREAM_*_BIT)
 *   arg    - ADC block status (struct stm32_dev_s *)
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void adc_dmaconvcallback(DMA_HANDLE handle, uint8_t isr,
                                void *arg)
{
  struct stm32_dev_s *priv = (struct stm32_dev_s *)arg;

  if (isr & DMA_STREAM_TEIF_BIT)
    {
      /* Transfer error: count the half as lost */

      priv->lost_halves++;
      return;
    }

  if (!priv->halfint)
    {
      /* Circular mode over the whole buffer: no half events are queued */

      return;
    }

  {
    uint8_t h    = (isr & DMA_STREAM_HTIF_BIT) ? 0 : 1;
    uint8_t head = priv->dma_half_q_head;
    uint8_t next = (head + 1) & 15;

    if (next == priv->dma_half_q_tail)
      {
        /* Queue overflow: drop the event and count it as lost */

        priv->lost_halves++;
      }
    else
      {
        priv->dma_half_q[head] = h;
        priv->dma_half_q_head  = next;
        nxsem_post(&priv->dma_halfsem);
      }
  }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_adc_initialize
 *
 * Description:
 *   Initialize the ADC.
 *
 *   The logic is, save nchannels : # of channels (conversions) in ADC_SQR1_L
 *   Then, take the chanlist array and store it in the SQR Regs,
 *     chanlist[0] -> ADC_SQR3_SQ1
 *     chanlist[1] -> ADC_SQR3_SQ2
 *     ...
 *     chanlist[15]-> ADC_SQR1_SQ16
 *
 *   up to
 *     chanlist[rnchannels]
 *
 * Input Parameters:
 *   intf      - Could be {1,2,3} for ADC1, ADC2, or ADC3
 *   chanlist  - The list of channels
 *   cchannels - Number of channels
 *
 * Returned Value:
 *   Valid ADC device structure reference on success; a NULL on failure
 *
 ****************************************************************************/

struct adc_dev_s *stm32_adc_initialize(int intf, const uint8_t *chanlist,
                                       int cchannels)
{
  struct adc_dev_s   *dev;
  struct stm32_dev_s *priv;

  ainfo("intf: %d cchannels: %d\n", intf, cchannels);

  switch (intf)
    {
#ifdef CONFIG_STM32_ADC1
      case 1:
        ainfo("ADC1 selected\n");
        dev = &g_adcdev1;
        break;
#endif
#ifdef CONFIG_STM32_ADC2
      case 2:
        ainfo("ADC2 selected\n");
        dev = &g_adcdev2;
        break;
#endif
#ifdef CONFIG_STM32_ADC3
      case 3:
        ainfo("ADC3 selected\n");
        dev = &g_adcdev3;
        break;
#endif
      default:
        aerr("ERROR: No ADC interface defined\n");
        return NULL;
    }

  /* Configure the selected ADC */

  priv = (struct stm32_dev_s *)dev->ad_priv;
  priv->cb = NULL;

  DEBUGASSERT(cchannels <= CONFIG_STM32_ADC_MAX_SAMPLES);
  if (cchannels > CONFIG_STM32_ADC_MAX_SAMPLES)
    {
      cchannels = CONFIG_STM32_ADC_MAX_SAMPLES;
    }

  priv->cchannels = cchannels;
  memcpy(priv->chanlist, chanlist, cchannels);

#ifdef CONFIG_PM
  if (pm_register(&priv->pm_callback) != OK)
    {
      aerr("Power management registration failed\n");
      return NULL;
    }
#endif

  return dev;
}

#endif /* CONFIG_STM32_ADC1 || CONFIG_STM32_ADC2 || CONFIG_STM32_ADC3 */
#endif /* CONFIG_ADC */
