/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_dac.c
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
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/semaphore.h>
#include <nuttx/analog/dac.h>
#include <nuttx/analog/ioctl.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_gpio.h"
#include "gd32h7_dac.h"
#include "gd32h7_dma.h"
#include "gd32h7_trigsel.h"
#include "hardware/gd32h7_dac.h"
#include "hardware/gd32h7_pinmap.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_timer.h"

#ifdef CONFIG_GD32H7_DAC0

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if !defined(CONFIG_GD32H7_DAC0_OUT0) && !defined(CONFIG_GD32H7_DAC0_OUT1)
#  error "Enable CONFIG_GD32H7_DAC0_OUT0 and/or CONFIG_GD32H7_DAC0_OUT1"
#endif

/* Output mode: pin only, with or without the output buffer */

#ifdef CONFIG_GD32H7_DAC_OUTPUT_BUFFER
#  ifdef CONFIG_GD32H7_DAC_PERIPH
#    define GD32_DAC_MODE  DAC_MODE_NORMAL_PIN_PERIPH
#  else
#    define GD32_DAC_MODE  DAC_MODE_NORMAL_PIN_BUFFON
#  endif
#else
#  define GD32_DAC_MODE  DAC_MODE_NORMAL_PIN_BUFFOFF
#endif

/* The enabled outputs */

#ifdef CONFIG_GD32H7_DAC0_OUT0
#  define GD32_DAC_OUT0_DEN   DAC_CTL0_DEN0
#  define GD32_DAC_OUT0_MODE  (GD32_DAC_MODE << DAC_MDCR_MODE0_SHIFT)
#else
#  define GD32_DAC_OUT0_DEN   0
#  define GD32_DAC_OUT0_MODE  0
#endif

#ifdef CONFIG_GD32H7_DAC0_OUT1
#  define GD32_DAC_OUT1_DEN   DAC_CTL0_DEN1
#  define GD32_DAC_OUT1_MODE  (GD32_DAC_MODE << DAC_MDCR_MODE1_SHIFT)
#else
#  define GD32_DAC_OUT1_DEN   0
#  define GD32_DAC_OUT1_MODE  0
#endif

#define GD32_DAC_DEN   (GD32_DAC_OUT0_DEN | GD32_DAC_OUT1_DEN)
#define GD32_DAC_MODE_MASK  (DAC_MDCR_MODE0_MASK | DAC_MDCR_MODE1_MASK)

/* Timer trigger: the outputs load the written value on the TRGO0 output of
 * a basic timer, routed through TRIGSEL (DTSEL = 0), and may add a wave to
 * it.  The fields of OUT1 in CTL0 are those of OUT0 shifted left by 16.
 */

#ifdef CONFIG_GD32H7_DAC_TIMTRIG
#  ifdef CONFIG_GD32H7_DAC_TIMTRIG_TIMER5
#    define GD32_DAC_TIMER  5
#    define GD32_DAC_TRGO   TRIGSEL_INPUT_TIMER5_TRGO0
#  else
#    define GD32_DAC_TIMER  6
#    define GD32_DAC_TRGO   TRIGSEL_INPUT_TIMER6_TRGO0
#  endif

#  if defined(CONFIG_GD32H7_DAC_WAVE_TRIANGLE)
#    define GD32_DAC_DWM    2
#  elif defined(CONFIG_GD32H7_DAC_WAVE_NOISE)
#    define GD32_DAC_DWM    1
#  else
#    define GD32_DAC_DWM    0
#  endif

#  ifdef CONFIG_GD32H7_DAC_WAVE_BITS
#    define GD32_DAC_DWBW   (CONFIG_GD32H7_DAC_WAVE_BITS - 1)
#  else
#    define GD32_DAC_DWBW   0
#  endif

#  define GD32_DAC_TRIG   (DAC_CTL0_DTEN0 | \
                           (GD32_DAC_DWM << DAC_CTL0_DWM0_SHIFT) | \
                           (GD32_DAC_DWBW << DAC_CTL0_DWBW0_SHIFT))
#else
#  define GD32_DAC_TRIG   0
#endif

#ifdef CONFIG_GD32H7_DAC0_OUT0
#  define GD32_DAC_OUT0_TRIG  GD32_DAC_TRIG
#else
#  define GD32_DAC_OUT0_TRIG  0
#endif

#ifdef CONFIG_GD32H7_DAC0_OUT1
#  define GD32_DAC_OUT1_TRIG  (GD32_DAC_TRIG << 16)
#else
#  define GD32_DAC_OUT1_TRIG  0
#endif

#define GD32_DAC_MAXVAL  0x0fff

/* DMA: on every trigger the DAC asks the DMA for the next sample.  With one
 * output the DMA writes 16-bit samples to its data register.  With both,
 * it writes 32-bit pairs from the interleaved buffer to the concurrent
 * data register (OUT0 in bits 0..11, OUT1 in bits 16..27), on the request
 * of OUT0 only.
 */

#ifdef CONFIG_GD32H7_DAC_DMA
#  define GD32_DAC_DMA_BUFSIZE  CONFIG_GD32H7_DAC_DMA_BUFSIZE

#  if defined(CONFIG_GD32H7_DAC0_OUT0) && defined(CONFIG_GD32H7_DAC0_OUT1)
#    define GD32_DAC_DMA_PADDR  GD32H7_DACC_R12DH
#    define GD32_DAC_DMA_WIDTH  (DMA_CHCTL_PWIDTH_32BIT | \
                                 DMA_CHCTL_MWIDTH_32BIT)
#    define GD32_DAC_DMA_NDATA  (GD32_DAC_DMA_BUFSIZE / 2)
#    define GD32_DAC_DMA_REQ    DMAMUX_REQ_DAC_CH0
#    define GD32_DAC_DDMAEN     DAC_CTL0_DDMAEN0
#    define GD32_DAC_DDUDR      DAC_STAT0_DDUDR0
#    if (GD32_DAC_DMA_BUFSIZE & 3) != 0
#      error "CONFIG_GD32H7_DAC_DMA_BUFSIZE must be a multiple of 4"
#    endif
#  elif defined(CONFIG_GD32H7_DAC0_OUT0)
#    define GD32_DAC_DMA_PADDR  GD32H7_DAC_OUT0_R12DH
#    define GD32_DAC_DMA_WIDTH  (DMA_CHCTL_PWIDTH_16BIT | \
                                 DMA_CHCTL_MWIDTH_16BIT)
#    define GD32_DAC_DMA_NDATA  GD32_DAC_DMA_BUFSIZE
#    define GD32_DAC_DMA_REQ    DMAMUX_REQ_DAC_CH0
#    define GD32_DAC_DDMAEN     DAC_CTL0_DDMAEN0
#    define GD32_DAC_DDUDR      DAC_STAT0_DDUDR0
#  else
#    define GD32_DAC_DMA_PADDR  GD32H7_DAC_OUT1_R12DH
#    define GD32_DAC_DMA_WIDTH  (DMA_CHCTL_PWIDTH_16BIT | \
                                 DMA_CHCTL_MWIDTH_16BIT)
#    define GD32_DAC_DMA_NDATA  GD32_DAC_DMA_BUFSIZE
#    define GD32_DAC_DMA_REQ    DMAMUX_REQ_DAC_CH1
#    define GD32_DAC_DDMAEN     DAC_CTL0_DDMAEN1
#    define GD32_DAC_DDUDR      DAC_STAT0_DDUDR1
#  endif

#  if (GD32_DAC_DMA_BUFSIZE & 1) != 0
#    error "CONFIG_GD32H7_DAC_DMA_BUFSIZE must be even"
#  endif

/* The buffer takes whole cache lines (32 bytes = 16 samples), so that the
 * cache cleaning does not touch other data.
 */

#  define GD32_DAC_DMA_BUFALLOC  ((GD32_DAC_DMA_BUFSIZE + 15) & ~15)

/* Completed halves waiting for ANIOC_DAC_DMA_GET_EVENT */

#  define GD32_DAC_NQ  16
#endif

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* DAC driver methods */

static void dac_reset(struct dac_dev_s *dev);
static int  dac_setup(struct dac_dev_s *dev);
static void dac_shutdown(struct dac_dev_s *dev);
static void dac_txint(struct dac_dev_s *dev, bool enable);
static int  dac_send(struct dac_dev_s *dev, struct dac_msg_s *msg);
static int  dac_ioctl(struct dac_dev_s *dev, int cmd, unsigned long arg);

#ifdef CONFIG_GD32H7_DAC_TIMTRIG
static int  dac_timer_interrupt(int irq, void *context, void *arg);
#endif

#ifdef CONFIG_GD32H7_DAC_DMA
static void dac_dma_callback(DMA_HANDLE handle, uint8_t status, void *arg);
static void dac_dma_copy(uint16_t *dst, const uint16_t *src, size_t n);
static int  dac_dma_start(bool halfint);
static void dac_dma_stop(void);
static int  dac_dma_ioctl(int cmd, unsigned long arg);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct dac_ops_s g_dacops =
{
  .ao_reset      = dac_reset,
  .ao_setup      = dac_setup,
  .ao_shutdown   = dac_shutdown,
  .ao_txint      = dac_txint,
  .ao_send       = dac_send,
  .ao_ioctl      = dac_ioctl,
};

static struct dac_dev_s g_dacdev =
{
  .ad_ops        = &g_dacops,
};

/* A value was written and waits for the next trigger */

#ifdef CONFIG_GD32H7_DAC_TIMTRIG
static volatile bool g_dac_pending;
#endif

#ifdef CONFIG_GD32H7_DAC_DMA
struct gd32_dac_dma_s
{
  DMA_HANDLE handle;                /* DMA channel, NULL when closed */
  sem_t      sem;                   /* Counts the events to read */
  int        result;                /* Error to report when not OK */
  bool       active;                /* The DMA is running */
  bool       halfint;               /* Report the half transfers */
  uint8_t    head;                  /* Next entry written by the ISR */
  uint8_t    tail;                  /* Next entry read by the ioctl */
  uint8_t    count;                 /* Entries in the queue */
  uint8_t    queue[GD32_DAC_NQ];    /* Completed halves, 0 or 1 */
};

static struct gd32_dac_dma_s g_dacdma =
{
  .sem = SEM_INITIALIZER(0),
};

/* The DMA reaches neither the ITCM nor the DTCM: .bss is in AXI SRAM */

static uint16_t g_dacdmabuf[GD32_DAC_DMA_BUFALLOC] aligned_data(32);
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dac_reset
 *
 * Description:
 *   Reset and configure the DAC.  The upper half calls this once, when the
 *   device is registered.  The outputs are left disabled.
 *
 ****************************************************************************/

static void dac_reset(struct dac_dev_s *dev)
{
  irqstate_t flags;

  flags = enter_critical_section();

  modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_DACEN);
  modifyreg32(GD32H7_RCU_APB1RST, 0, RCU_APB1RST_DACRST);
  modifyreg32(GD32H7_RCU_APB1RST, RCU_APB1RST_DACRST, 0);

  /* No DMA.  Without the timer trigger the output follows the data
   * holding register.  The mode can only be changed while the output is
   * disabled.
   */

  putreg32(GD32_DAC_OUT0_TRIG | GD32_DAC_OUT1_TRIG, GD32H7_DAC_CTL0);
  modifyreg32(GD32H7_DAC_MDCR, GD32_DAC_MODE_MASK,
              GD32_DAC_OUT0_MODE | GD32_DAC_OUT1_MODE);

#ifdef CONFIG_GD32H7_DAC0_OUT0
  putreg32(0, GD32H7_DAC_OUT0_R12DH);
  gd32_gpio_config(GPIO_DAC0_OUT0);
#endif
#ifdef CONFIG_GD32H7_DAC0_OUT1
  putreg32(0, GD32H7_DAC_OUT1_R12DH);
  gd32_gpio_config(GPIO_DAC0_OUT1);
#endif

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: dac_setup
 *
 * Description:
 *   Enable the outputs and start the trigger timer.  Called when the device
 *   is opened.
 *
 ****************************************************************************/

static int dac_setup(struct dac_dev_s *dev)
{
#ifdef CONFIG_GD32H7_DAC_TIMTRIG
  int irq = gd32_trgtimer_irq(GD32_DAC_TIMER);
  int ret;

  ret = gd32_trgtimer_setup(GD32_DAC_TIMER, CONFIG_GD32H7_DAC_TIMTRIG_RATE);
#  ifdef CONFIG_GD32H7_DAC0_OUT0
  if (ret >= 0)
    {
      ret = gd32_trigsel_connect(TRIGSEL_OUTPUT_DAC0_OUT0_EXTRG,
                                 GD32_DAC_TRGO);
    }
#  endif

#  ifdef CONFIG_GD32H7_DAC0_OUT1
  if (ret >= 0)
    {
      ret = gd32_trigsel_connect(TRIGSEL_OUTPUT_DAC0_OUT1_EXTRG,
                                 GD32_DAC_TRGO);
    }
#  endif

  if (ret >= 0)
    {
      ret = irq_attach(irq, dac_timer_interrupt, dev);
    }

  if (ret < 0)
    {
      aerr("ERROR: DAC0 trigger timer: %d\n", ret);
      return ret;
    }

#  ifdef CONFIG_GD32H7_DAC_DMA
  g_dacdma.handle = gd32_dma_channel_alloc(GD32_DAC_DMA_REQ);
  if (g_dacdma.handle == NULL)
    {
      aerr("ERROR: DAC0: no free DMA channel\n");
      irq_detach(irq);
      return -EBUSY;
    }
#  endif

  g_dac_pending = false;
  up_enable_irq(irq);
  modifyreg32(GD32H7_DAC_CTL0, 0, GD32_DAC_DEN);
  gd32_trgtimer_start(GD32_DAC_TIMER);
#else
  modifyreg32(GD32H7_DAC_CTL0, 0, GD32_DAC_DEN);
#endif

  return OK;
}

/****************************************************************************
 * Name: dac_shutdown
 *
 * Description:
 *   Disable the outputs.  Called when the device is closed.
 *
 ****************************************************************************/

static void dac_shutdown(struct dac_dev_s *dev)
{
#ifdef CONFIG_GD32H7_DAC_TIMTRIG
  int irq = gd32_trgtimer_irq(GD32_DAC_TIMER);

  gd32_trgtimer_stop(GD32_DAC_TIMER);
  dac_txint(dev, false);
  up_disable_irq(irq);
  irq_detach(irq);
  g_dac_pending = false;
#endif

#ifdef CONFIG_GD32H7_DAC_DMA
  dac_dma_stop();
  if (g_dacdma.handle != NULL)
    {
      gd32_dma_channel_free(g_dacdma.handle);
      g_dacdma.handle = NULL;
    }
#endif

  modifyreg32(GD32H7_DAC_CTL0, GD32_DAC_DEN, 0);
}

/****************************************************************************
 * Name: dac_txint
 *
 * Description:
 *   Without the timer trigger the conversion completes on the write: there
 *   is no interrupt to enable.  With it, the update interrupt of the timer
 *   tells that the written value went to the output.
 *
 ****************************************************************************/

static void dac_txint(struct dac_dev_s *dev, bool enable)
{
#ifdef CONFIG_GD32H7_DAC_TIMTRIG
  uint32_t regaddr = gd32_trgtimer_base(GD32_DAC_TIMER) +
                     GD32H7_TIMER_DMAINTEN_OFFSET;

  if (enable)
    {
      modifyreg32(regaddr, 0, TIMER_DMAINTEN_UPIE);
    }
  else
    {
      modifyreg32(regaddr, TIMER_DMAINTEN_UPIE, 0);
    }
#endif
}

/****************************************************************************
 * Name: dac_send
 *
 * Description:
 *   Write one 12-bit value to the output selected by the channel of the
 *   message.  A message for an output that is not enabled is dropped: an
 *   error here would leave it at the head of the upper half FIFO forever.
 *   With the timer trigger the value goes out on the next trigger and the
 *   update interrupt completes the message.
 *
 ****************************************************************************/

static int dac_send(struct dac_dev_s *dev, struct dac_msg_s *msg)
{
#ifdef CONFIG_GD32H7_DAC_TIMTRIG
  uint32_t intf = gd32_trgtimer_base(GD32_DAC_TIMER) +
                  GD32H7_TIMER_INTF_OFFSET;
#endif
  uint32_t data;

#ifdef CONFIG_GD32H7_DAC_DMA
  /* The DMA owns the data registers */

  if (g_dacdma.active)
    {
      awarn("WARNING: DAC0 write dropped: the DMA is running\n");
      dac_txdone(dev);
      return OK;
    }
#endif

  data = msg->am_data < 0 ? 0 :
         msg->am_data > GD32_DAC_MAXVAL ? GD32_DAC_MAXVAL : msg->am_data;

  switch (msg->am_channel)
    {
#ifdef CONFIG_GD32H7_DAC0_OUT0
      case 0:
        putreg32(data, GD32H7_DAC_OUT0_R12DH);
        break;
#endif
#ifdef CONFIG_GD32H7_DAC0_OUT1
      case 1:
        putreg32(data, GD32H7_DAC_OUT1_R12DH);
        break;
#endif
      default:
        awarn("WARNING: DAC0 has no output %u\n", msg->am_channel);
        break;
    }

#ifdef CONFIG_GD32H7_DAC_TIMTRIG
  /* Wait for the update event that follows this write.  Its flag is
   * cleared by writing 0.
   */

  putreg32(~TIMER_INTF_UPIF, intf);
  g_dac_pending = true;
#else
  dac_txdone(dev);
#endif

  return OK;
}

/****************************************************************************
 * Name: dac_ioctl
 *
 * Description:
 *   With CONFIG_GD32H7_DAC_DMA, the DMA commands.  No others.
 *
 ****************************************************************************/

static int dac_ioctl(struct dac_dev_s *dev, int cmd, unsigned long arg)
{
#ifdef CONFIG_GD32H7_DAC_DMA
  return dac_dma_ioctl(cmd, arg);
#else
  return -ENOTTY;
#endif
}

#ifdef CONFIG_GD32H7_DAC_DMA
/****************************************************************************
 * Name: dac_dma_callback
 *
 * Description:
 *   DMA interrupt: queue the half of the buffer that was just played, so
 *   that the application can refill it.
 *
 ****************************************************************************/

static void dac_dma_callback(DMA_HANDLE handle, uint8_t status, void *arg)
{
  struct gd32_dac_dma_s *priv = &g_dacdma;
  int pass;

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      priv->result = -EIO;
      nxsem_post(&priv->sem);
      return;
    }

  for (pass = 0; pass < 2; pass++)
    {
      if (pass == 0 && (!priv->halfint || (status & DMA_STATUS_HALF) == 0))
        {
          continue;
        }

      if (pass == 1 && (status & DMA_STATUS_FULL) == 0)
        {
          continue;
        }

      /* A full queue means that the application does not keep up: the
       * event is dropped.
       */

      if (priv->count < GD32_DAC_NQ)
        {
          priv->queue[priv->head] = pass;
          priv->head = (priv->head + 1) % GD32_DAC_NQ;
          priv->count++;
          nxsem_post(&priv->sem);
        }
    }
}

/****************************************************************************
 * Name: dac_dma_copy
 *
 * Description:
 *   Copy samples to the DMA buffer, limited to 12 bits so that an
 *   out-of-range value does not reach the other output of a pair, and
 *   write them back to memory for the DMA.
 *
 ****************************************************************************/

static void dac_dma_copy(uint16_t *dst, const uint16_t *src, size_t n)
{
  size_t i;

  for (i = 0; i < n; i++)
    {
      dst[i] = src[i] > GD32_DAC_MAXVAL ? GD32_DAC_MAXVAL : src[i];
    }

  up_clean_dcache((uintptr_t)dst, (uintptr_t)&dst[n]);
}

/****************************************************************************
 * Name: dac_dma_start
 *
 * Description:
 *   Play the buffer in a loop, one sample (or pair) per trigger.  The
 *   trigger timer runs from open to close.
 *
 ****************************************************************************/

static int dac_dma_start(bool halfint)
{
  struct gd32_dac_dma_s *priv = &g_dacdma;
  struct gd32_dma_config_s cfg;
  irqstate_t flags;
  int ret;

  if (priv->handle == NULL)
    {
      return -ENODEV;
    }

  if (priv->active)
    {
      return -EBUSY;
    }

  /* Forget the events of a previous run */

  while (nxsem_trywait(&priv->sem) == OK)
    {
    }

  flags = enter_critical_section();
  priv->head    = 0;
  priv->tail    = 0;
  priv->count   = 0;
  priv->result  = OK;
  priv->halfint = halfint;
  leave_critical_section(flags);

  cfg.paddr = GD32_DAC_DMA_PADDR;
  cfg.maddr = (uintptr_t)g_dacdmabuf;
  cfg.ndata = GD32_DAC_DMA_NDATA;
  cfg.ctl   = DMA_CHCTL_TM_M2P | DMA_CHCTL_CMEN | DMA_CHCTL_MNAGA |
              GD32_DAC_DMA_WIDTH | DMA_CHCTL_PRIO_HIGH;
  cfg.fctl  = 0;

  ret = gd32_dma_setup(priv->handle, &cfg);
  if (ret < 0)
    {
      return ret;
    }

  putreg32(DAC_STAT0_DDUDR0 | DAC_STAT0_DDUDR1, GD32H7_DAC_STAT0);
  gd32_dma_start(priv->handle, dac_dma_callback, NULL, true);
  priv->active = true;
  modifyreg32(GD32H7_DAC_CTL0, 0, GD32_DAC_DDMAEN);

  return OK;
}

/****************************************************************************
 * Name: dac_dma_stop
 *
 * Description:
 *   Stop the DMA.  The outputs keep the last sample.  A thread waiting in
 *   ANIOC_DAC_DMA_GET_EVENT returns -ECANCELED.
 *
 ****************************************************************************/

static void dac_dma_stop(void)
{
  struct gd32_dac_dma_s *priv = &g_dacdma;

  if (!priv->active)
    {
      return;
    }

  modifyreg32(GD32H7_DAC_CTL0, GD32_DAC_DDMAEN, 0);
  gd32_dma_stop(priv->handle);
  priv->active = false;
  priv->result = -ECANCELED;
  nxsem_post(&priv->sem);
}

/****************************************************************************
 * Name: dac_dma_ioctl
 *
 * Description:
 *   The DMA commands of include/nuttx/analog/ioctl.h.
 *
 ****************************************************************************/

static int dac_dma_ioctl(int cmd, unsigned long arg)
{
  struct gd32_dac_dma_s *priv = &g_dacdma;
  irqstate_t flags;
  int ret = OK;

  switch (cmd)
    {
      case ANIOC_DAC_DMABUFF_INIT:
        {
          /* A buffer of CONFIG_GD32H7_DAC_DMA_BUFSIZE samples */

          const uint16_t *buffer = (const uint16_t *)arg;

          if (buffer == NULL)
            {
              return -EINVAL;
            }

          dac_dma_copy(g_dacdmabuf, buffer, GD32_DAC_DMA_BUFSIZE);
        }
        break;

      case ANIOC_DAC_DMA_START:
        {
          const struct dac_dma_start_s *req =
            (const struct dac_dma_start_s *)arg;

          if (req == NULL)
            {
              return -EINVAL;
            }

          ret = dac_dma_start(req->halfint != 0);
        }
        break;

      case ANIOC_DAC_DMA_STOP:
        dac_dma_stop();
        break;

      case ANIOC_DAC_DMA_GET_EVENT:
        {
          /* Wait for a played half: 0 = first, 1 = second */

          struct dac_dma_event_s *req = (struct dac_dma_event_s *)arg;

          if (req == NULL)
            {
              return -EINVAL;
            }

          ret = nxsem_wait(&priv->sem);
          if (ret < 0)
            {
              return ret;
            }

          flags = enter_critical_section();
          if (priv->count > 0)
            {
              req->half  = priv->queue[priv->tail];
              priv->tail = (priv->tail + 1) % GD32_DAC_NQ;
              priv->count--;
            }
          else
            {
              ret = priv->result != OK ? priv->result : -EAGAIN;
            }

          leave_critical_section(flags);

          /* An underrun stops the DMA requests of the DAC */

          if (ret == OK &&
              (getreg32(GD32H7_DAC_STAT0) & GD32_DAC_DDUDR) != 0)
            {
              ret = -EIO;
            }
        }
        break;

      case ANIOC_DAC_DMAHBUF_WRITE:
        {
          const struct dac_dma_event_s *req =
            (const struct dac_dma_event_s *)arg;

          if (req == NULL || req->buffer == NULL ||
              (req->half != 0 && req->half != 1))
            {
              return -EINVAL;
            }

          dac_dma_copy(&g_dacdmabuf[req->half * GD32_DAC_DMA_BUFSIZE / 2],
                       req->buffer, GD32_DAC_DMA_BUFSIZE / 2);
        }
        break;

      case ANIOC_DAC_INFO:
        {
          struct dac_info_s *info = (struct dac_info_s *)arg;

          if (info == NULL)
            {
              return -EINVAL;
            }

          info->sample_bits         = 12;
          info->dma_enabled         = priv->active;
          info->halfint_enabled     = priv->halfint;
          info->dma_buffer_size     = GD32_DAC_DMA_BUFSIZE;
          info->dma_timer_frequency = CONFIG_GD32H7_DAC_TIMTRIG_RATE;
        }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}
#endif

/****************************************************************************
 * Name: dac_timer_interrupt
 *
 * Description:
 *   Update interrupt of the trigger timer: the value written by dac_send()
 *   is on the output, so the next message of the FIFO can be sent.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_DAC_TIMTRIG
static int dac_timer_interrupt(int irq, void *context, void *arg)
{
  struct dac_dev_s *dev = (struct dac_dev_s *)arg;
  uint32_t intf = gd32_trgtimer_base(GD32_DAC_TIMER) +
                  GD32H7_TIMER_INTF_OFFSET;

  if ((getreg32(intf) & TIMER_INTF_UPIF) == 0)
    {
      return OK;
    }

  putreg32(~TIMER_INTF_UPIF, intf);

  if (g_dac_pending)
    {
      g_dac_pending = false;
      dac_txdone(dev);
    }

  return OK;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_dac_initialize
 *
 * Description:
 *   Initialize DAC0.
 *
 * Returned Value:
 *   A valid DAC device structure reference.
 *
 ****************************************************************************/

struct dac_dev_s *gd32_dac_initialize(void)
{
  return &g_dacdev;
}

#endif /* CONFIG_GD32H7_DAC0 */
