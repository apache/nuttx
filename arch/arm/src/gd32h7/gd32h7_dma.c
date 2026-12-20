/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_dma.c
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

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_dma.h"
#include "gd32h7_mdma.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_DMA

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define GD32_DMA_NCHANNELS  (2 * GD32H7_DMA_NCHANNELS)

/* A channel stopped by software stays enabled until its FIFO is drained:
 * a few bus cycles.  Give it up to 1 ms.
 */

#define GD32_DMA_STOP_TIMEOUT_US  1000

/* Address windows of the ITCM and the DTCM, which DMA0/DMA1 cannot reach */

#define GD32_ITCM_END  (GD32H7_ITCM_BASE + 0x00100000)
#define GD32_DTCM_END  (GD32H7_DTCM_BASE + 0x00100000)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_dmach_s
{
  uint32_t       base;      /* DMA controller base address */
  uint8_t        chan;      /* Channel of the controller, 0..7 */
  uint8_t        mux;       /* DMAMUX channel, 0..15 */
  uint8_t        irq;       /* Channel interrupt */
  bool           inuse;     /* Allocated */
  dma_callback_t callback;  /* Completion callback */
  void          *arg;       /* Argument of the callback */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

#define DMACH(b, c, m, i) \
  { .base = (b), .chan = (c), .mux = (m), .irq = (i) }

static struct gd32_dmach_s g_dmach[GD32_DMA_NCHANNELS] =
{
  DMACH(GD32H7_DMA0_BASE, 0, 0,  GD32H7_IRQ_DMA0_CH0),
  DMACH(GD32H7_DMA0_BASE, 1, 1,  GD32H7_IRQ_DMA0_CH1),
  DMACH(GD32H7_DMA0_BASE, 2, 2,  GD32H7_IRQ_DMA0_CH2),
  DMACH(GD32H7_DMA0_BASE, 3, 3,  GD32H7_IRQ_DMA0_CH3),
  DMACH(GD32H7_DMA0_BASE, 4, 4,  GD32H7_IRQ_DMA0_CH4),
  DMACH(GD32H7_DMA0_BASE, 5, 5,  GD32H7_IRQ_DMA0_CH5),
  DMACH(GD32H7_DMA0_BASE, 6, 6,  GD32H7_IRQ_DMA0_CH6),
  DMACH(GD32H7_DMA0_BASE, 7, 7,  GD32H7_IRQ_DMA0_CH7),
  DMACH(GD32H7_DMA1_BASE, 0, 8,  GD32H7_IRQ_DMA1_CH0),
  DMACH(GD32H7_DMA1_BASE, 1, 9,  GD32H7_IRQ_DMA1_CH1),
  DMACH(GD32H7_DMA1_BASE, 2, 10, GD32H7_IRQ_DMA1_CH2),
  DMACH(GD32H7_DMA1_BASE, 3, 11, GD32H7_IRQ_DMA1_CH3),
  DMACH(GD32H7_DMA1_BASE, 4, 12, GD32H7_IRQ_DMA1_CH4),
  DMACH(GD32H7_DMA1_BASE, 5, 13, GD32H7_IRQ_DMA1_CH5),
  DMACH(GD32H7_DMA1_BASE, 6, 14, GD32H7_IRQ_DMA1_CH6),
  DMACH(GD32H7_DMA1_BASE, 7, 15, GD32H7_IRQ_DMA1_CH7),
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline uint32_t gd32_dmach_reg(struct gd32_dmach_s *dmach,
                                      uint32_t offset)
{
  return dmach->base + GD32H7_DMA_CH_OFFSET(dmach->chan) + offset;
}

/****************************************************************************
 * Name: gd32_dma_getflags / gd32_dma_clrflags
 *
 * Description:
 *   Read or clear (write 1) the interrupt flags of one channel.
 *
 ****************************************************************************/

static uint32_t gd32_dma_getflags(struct gd32_dmach_s *dmach)
{
  uint32_t regaddr = dmach->chan < 4 ? GD32H7_DMA_INTF0(dmach->base) :
                                       GD32H7_DMA_INTF1(dmach->base);

  return (getreg32(regaddr) >> DMA_INT_SHIFT(dmach->chan)) & DMA_INT_MASK;
}

static void gd32_dma_clrflags(struct gd32_dmach_s *dmach, uint32_t flags)
{
  uint32_t regaddr = dmach->chan < 4 ? GD32H7_DMA_INTC0(dmach->base) :
                                       GD32H7_DMA_INTC1(dmach->base);

  putreg32(flags << DMA_INT_SHIFT(dmach->chan), regaddr);
}

/****************************************************************************
 * Name: gd32_dma_disable
 *
 * Description:
 *   Disable a channel and its interrupts, wait until it is idle and clear
 *   its flags.
 *
 ****************************************************************************/

static void gd32_dma_disable(struct gd32_dmach_s *dmach)
{
  uint32_t ctl = gd32_dmach_reg(dmach, GD32H7_DMA_CHCTL_OFFSET);
  int timeout;

  modifyreg32(ctl, DMA_CHCTL_CHEN | DMA_CHCTL_INT_MASK, 0);
  modifyreg32(gd32_dmach_reg(dmach, GD32H7_DMA_CHFCTL_OFFSET),
              DMA_CHFCTL_FEEIE, 0);

  for (timeout = GD32_DMA_STOP_TIMEOUT_US;
       (getreg32(ctl) & DMA_CHCTL_CHEN) != 0 && timeout > 0; timeout--)
    {
      up_udelay(1);
    }

  if (timeout <= 0)
    {
      dmaerr("ERROR: DMA%d channel %u does not stop\n",
             dmach->mux / GD32H7_DMA_NCHANNELS, dmach->chan);
    }

  gd32_dma_clrflags(dmach, DMA_INT_MASK);
}

/****************************************************************************
 * Name: gd32_dma_interrupt
 *
 * Description:
 *   Interrupt of one channel: pass its flags to the callback.
 *
 ****************************************************************************/

static int gd32_dma_interrupt(int irq, void *context, void *arg)
{
  struct gd32_dmach_s *dmach = (struct gd32_dmach_s *)arg;
  uint32_t status;

  status = gd32_dma_getflags(dmach);
  gd32_dma_clrflags(dmach, status);

  /* Without the FIFO (single-data mode) FEEIF only reports a FIFO
   * exception, which does not harm the data (UM 16.4.2): an SPI exchange
   * raised it on every message.
   */

  if ((getreg32(gd32_dmach_reg(dmach, GD32H7_DMA_CHFCTL_OFFSET)) &
       DMA_CHFCTL_MDMEN) == 0)
    {
      status &= ~DMA_INT_FEEIF;
    }

  if (status != 0 && dmach->callback != NULL)
    {
      dmach->callback(dmach, (uint8_t)status, dmach->arg);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm_dma_initialize
 *
 * Description:
 *   Enable DMA0, DMA1 and the DMAMUX and attach the channel interrupts,
 *   and initialize the MDMA when it is selected.  Called early by
 *   arm_initialize().
 *
 ****************************************************************************/

void weak_function arm_dma_initialize(void)
{
  struct gd32_dmach_s *dmach;
  int i;

  modifyreg32(GD32H7_RCU_AHB1EN, 0, RCU_AHB1EN_DMA0EN |
              RCU_AHB1EN_DMA1EN | RCU_AHB1EN_DMAMUXEN);

  for (i = 0; i < GD32_DMA_NCHANNELS; i++)
    {
      dmach = &g_dmach[i];

      gd32_dma_disable(dmach);
      putreg32(0, GD32H7_DMAMUX_RM_CHCFG(dmach->mux));

      irq_attach(dmach->irq, gd32_dma_interrupt, dmach);
      up_enable_irq(dmach->irq);
    }

#ifdef CONFIG_GD32H7_MDMA
  gd32_mdma_initialize();
#endif
}

/****************************************************************************
 * Name: gd32_dma_channel_alloc
 ****************************************************************************/

DMA_HANDLE gd32_dma_channel_alloc(uint8_t request)
{
  struct gd32_dmach_s *dmach = NULL;
  irqstate_t flags;
  int i;

  flags = enter_critical_section();

  for (i = 0; i < GD32_DMA_NCHANNELS; i++)
    {
      if (!g_dmach[i].inuse)
        {
          dmach        = &g_dmach[i];
          dmach->inuse = true;
          break;
        }
    }

  leave_critical_section(flags);

  if (dmach == NULL)
    {
      dmaerr("ERROR: No free DMA channel for request %u\n", request);
      return NULL;
    }

  gd32_dma_disable(dmach);
  putreg32((uint32_t)request << DMAMUX_RM_CHCFG_MUXID_SHIFT,
           GD32H7_DMAMUX_RM_CHCFG(dmach->mux));

  dmainfo("DMA%d channel %u: request %u\n",
          dmach->mux / GD32H7_DMA_NCHANNELS, dmach->chan, request);

  return (DMA_HANDLE)dmach;
}

/****************************************************************************
 * Name: gd32_dma_channel_free
 ****************************************************************************/

void gd32_dma_channel_free(DMA_HANDLE handle)
{
  struct gd32_dmach_s *dmach = (struct gd32_dmach_s *)handle;

  DEBUGASSERT(dmach != NULL && dmach->inuse);

  gd32_dma_disable(dmach);
  putreg32(0, GD32H7_DMAMUX_RM_CHCFG(dmach->mux));

  dmach->callback = NULL;
  dmach->arg      = NULL;
  dmach->inuse    = false;
}

/****************************************************************************
 * Name: gd32_dma_setup
 ****************************************************************************/

int gd32_dma_setup(DMA_HANDLE handle, const struct gd32_dma_config_s *cfg)
{
  struct gd32_dmach_s *dmach = (struct gd32_dmach_s *)handle;
  uint32_t ctlmask;
  size_t nbytes;

  DEBUGASSERT(dmach != NULL && dmach->inuse && cfg != NULL);

  if (cfg->ndata == 0 || cfg->ndata > DMA_CHCNT_MASK)
    {
      return -EINVAL;
    }

  /* The size of the memory range, from the peripheral width */

  nbytes = cfg->ndata << ((cfg->ctl & DMA_CHCTL_PWIDTH_MASK) >>
                          DMA_CHCTL_PWIDTH_SHIFT);

  if (!gd32_dma_capable(cfg->maddr, nbytes) ||
      ((cfg->ctl & DMA_CHCTL_TM_MASK) == DMA_CHCTL_TM_M2M &&
       !gd32_dma_capable(cfg->paddr, nbytes)))
    {
      return -EFAULT;
    }

  gd32_dma_disable(dmach);

  ctlmask = DMA_CHCTL_TM_MASK | DMA_CHCTL_CMEN | DMA_CHCTL_PNAGA |
            DMA_CHCTL_MNAGA | DMA_CHCTL_PWIDTH_MASK |
            DMA_CHCTL_MWIDTH_MASK | DMA_CHCTL_PAIF | DMA_CHCTL_PRIO_MASK |
            DMA_CHCTL_PBURST_MASK | DMA_CHCTL_MBURST_MASK;

  putreg32(cfg->ctl & ctlmask,
           gd32_dmach_reg(dmach, GD32H7_DMA_CHCTL_OFFSET));
  putreg32(cfg->fctl & (DMA_CHFCTL_MDMEN | DMA_CHFCTL_FCCV_MASK),
           gd32_dmach_reg(dmach, GD32H7_DMA_CHFCTL_OFFSET));
  putreg32(cfg->paddr, gd32_dmach_reg(dmach, GD32H7_DMA_CHPADDR_OFFSET));
  putreg32(cfg->maddr, gd32_dmach_reg(dmach, GD32H7_DMA_CHM0ADDR_OFFSET));
  putreg32(cfg->ndata, gd32_dmach_reg(dmach, GD32H7_DMA_CHCNT_OFFSET));

  return OK;
}

/****************************************************************************
 * Name: gd32_dma_start
 ****************************************************************************/

void gd32_dma_start(DMA_HANDLE handle, dma_callback_t callback, void *arg,
                    bool half)
{
  struct gd32_dmach_s *dmach = (struct gd32_dmach_s *)handle;
  uint32_t ctl = gd32_dmach_reg(dmach, GD32H7_DMA_CHCTL_OFFSET);
  uint32_t fctl = gd32_dmach_reg(dmach, GD32H7_DMA_CHFCTL_OFFSET);
  uint32_t inten;

  DEBUGASSERT(dmach != NULL && dmach->inuse);

  dmach->callback = callback;
  dmach->arg      = arg;

  /* The single-data mode exception only means something without the
   * FIFO, the FIFO exception only with it.
   */

  inten = DMA_CHCTL_TAEIE | DMA_CHCTL_FTFIE | (half ? DMA_CHCTL_HTFIE : 0);
  if ((getreg32(fctl) & DMA_CHFCTL_MDMEN) != 0)
    {
      modifyreg32(fctl, 0, DMA_CHFCTL_FEEIE);
    }
  else
    {
      inten |= DMA_CHCTL_SDEIE;
    }

  gd32_dma_clrflags(dmach, DMA_INT_MASK);
  modifyreg32(ctl, 0, inten);
  modifyreg32(ctl, 0, DMA_CHCTL_CHEN);
}

/****************************************************************************
 * Name: gd32_dma_stop
 ****************************************************************************/

void gd32_dma_stop(DMA_HANDLE handle)
{
  struct gd32_dmach_s *dmach = (struct gd32_dmach_s *)handle;

  DEBUGASSERT(dmach != NULL && dmach->inuse);

  gd32_dma_disable(dmach);
}

/****************************************************************************
 * Name: gd32_dma_residual
 ****************************************************************************/

size_t gd32_dma_residual(DMA_HANDLE handle)
{
  struct gd32_dmach_s *dmach = (struct gd32_dmach_s *)handle;

  DEBUGASSERT(dmach != NULL && dmach->inuse);

  return getreg32(gd32_dmach_reg(dmach, GD32H7_DMA_CHCNT_OFFSET)) &
         DMA_CHCNT_MASK;
}

/****************************************************************************
 * Name: gd32_dma_capable
 ****************************************************************************/

bool gd32_dma_capable(uintptr_t addr, size_t size)
{
  uintptr_t end = addr + size;

  if (size == 0 || end < addr)
    {
      return false;
    }

  return !(addr < GD32_ITCM_END ||
           (end > GD32H7_DTCM_BASE && addr < GD32_DTCM_END));
}

/****************************************************************************
 * Name: gd32_dma_narrow_read_ok
 ****************************************************************************/

bool gd32_dma_narrow_read_ok(uintptr_t addr, size_t size)
{
  uintptr_t end = addr + size;

  /* The two SDRAM devices of the EXMC span 0xc0000000 to 0xdfffffff */

  return !(end > GD32H7_SDRAM0_BASE &&
           addr < GD32H7_SDRAM1_BASE + 0x10000000);
}

#endif /* CONFIG_GD32H7_DMA */
