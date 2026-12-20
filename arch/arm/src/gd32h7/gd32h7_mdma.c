/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_mdma.c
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

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_mdma.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_MDMA

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* A channel disabled by software sets CHTCF once the data in the FIFO is
 * written: at most 256 bytes.  Give it up to 1 ms.
 */

#define GD32_MDMA_STOP_TIMEOUT_US  1000

/* Address windows of the TCMs, reached through the AHB (TCM) port.  The
 * rest of their 128 MB and 64 MB spaces is reserved.
 */

#define GD32_ITCM_END     (GD32H7_ITCM_BASE + GD32H7_ITCM_SIZE)
#define GD32_DTCM_END     (GD32H7_DTCM_BASE + GD32H7_DTCM_SIZE)
#define GD32_ITCM_SPACE   GD32H7_FLASH_BASE
#define GD32_DTCM_SPACE   GD32H7_AXISRAM_BASE

/* CHxCFG bits that gd32_mdma_setup() takes from the caller */

#define GD32_MDMA_CFG_MASK \
  (MDMA_CHCFG_SIMOD_MASK | MDMA_CHCFG_DIMOD_MASK | MDMA_CHCFG_SWIDTH_MASK | \
   MDMA_CHCFG_DWIDTH_MASK | MDMA_CHCFG_SIOS_MASK | MDMA_CHCFG_DIOS_MASK | \
   MDMA_CHCFG_SBURST_MASK | MDMA_CHCFG_DBURST_MASK | \
   MDMA_CHCFG_BTLEN_MASK | MDMA_CHCFG_PKEN | MDMA_CHCFG_PAMOD_MASK | \
   MDMA_CHCFG_TRIGMOD_MASK | MDMA_CHCFG_BWMOD)

#define GD32_MDMA_CTL0_MASK \
  (MDMA_CHCTL0_PRIO_MASK | MDMA_CHCTL0_BES | MDMA_CHCTL0_HWES | \
   MDMA_CHCTL0_WES)

/* Events of a callback that end the transfer */

#define GD32_MDMA_END     (MDMA_STATUS_ERROR | MDMA_STATUS_DONE)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_mdmach_s
{
  uint8_t         chan;      /* Channel, 0..15 */
  uint8_t         trigger;   /* MDMA_TRIG_* or MDMA_TRIG_SOFTWARE */
  bool            inuse;     /* Allocated */
  bool            stuck;     /* Did not stop: never handed out again */
  uint32_t        nbytes;    /* Bytes in a block, for the residual */
  uint32_t        errstat;   /* CHxSTAT1 at the last error */
  mdma_callback_t callback;  /* Completion callback */
  void           *arg;       /* Argument of the callback */
};

/* One side (source or destination) of a transfer, from the configuration */

struct gd32_mdma_side_s
{
  uint32_t addr;   /* Start address */
  uint32_t mode;   /* MDMA_CHCFG_SIMOD_* value, shifted down */
  uint32_t width;  /* Data size in bytes */
  uint32_t step;   /* Address increment in bytes */
  uint32_t burst;  /* Beats of a burst */
  int32_t  gap;    /* Address change between blocks */
};

/* A window of external memory and the clock its controller needs */

struct gd32_mdma_window_s
{
  uint32_t base;   /* First address */
  uint32_t end;    /* Address after the last one */
  uint32_t clken;  /* RCU_AHB3EN bit */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gd32_mdmach_s g_mdmach[GD32H7_MDMA_NCHANNELS];

/* An access to one of these windows while the clock of its controller is
 * off gets no bus error: it waits for ever and the channel never stops
 * (measured on the GD32H759 and the GD32H779 with the EXMC).
 */

static const struct gd32_mdma_window_s g_mdma_windows[] =
{
  { GD32H7_EXMC_BANK0_BASE, GD32H7_OSPI1_MEM_BASE,  RCU_AHB3EN_EXMCEN  },
  { GD32H7_OSPI1_MEM_BASE,  GD32H7_EXMC_BANK2_BASE, RCU_AHB3EN_OSPI1EN },
  { GD32H7_EXMC_BANK2_BASE, GD32H7_OSPI0_MEM_BASE,  RCU_AHB3EN_EXMCEN  },
  { GD32H7_OSPI0_MEM_BASE,  0xa0000000,             RCU_AHB3EN_OSPI0EN },
  { GD32H7_SDRAM0_BASE,     0xe0000000,             RCU_AHB3EN_EXMCEN  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline uint32_t gd32_mdmach_reg(struct gd32_mdmach_s *mdmach,
                                       uint32_t offset)
{
  return GD32H7_MDMA_CHREG(mdmach->chan, offset);
}

/****************************************************************************
 * Name: gd32_mdma_in_tcm
 *
 * Description:
 *   Tell whether a range lies in the ITCM or in the DTCM.
 *
 ****************************************************************************/

static bool gd32_mdma_in_tcm(uintptr_t addr, uintptr_t end)
{
  /* The ITCM starts at address 0 */

  return end <= GD32_ITCM_END ||
         (addr >= GD32H7_DTCM_BASE && end <= GD32_DTCM_END);
}

/****************************************************************************
 * Name: gd32_mdma_clocked
 *
 * Description:
 *   Tell whether the controllers of the external memory windows that a
 *   range touches have their clock on.
 *
 ****************************************************************************/

static bool gd32_mdma_clocked(uintptr_t lo, uintptr_t hi)
{
  uint32_t clken = getreg32(GD32H7_RCU_AHB3EN);
  int i;

  for (i = 0; i < nitems(g_mdma_windows); i++)
    {
      if (lo < g_mdma_windows[i].end && hi > g_mdma_windows[i].base &&
          (clken & g_mdma_windows[i].clken) == 0)
        {
          return false;
        }
    }

  return true;
}

/****************************************************************************
 * Name: gd32_mdma_side_check
 *
 * Description:
 *   Check the address range and the burst of one side of a transfer and
 *   tell whether it is on the TCM port.
 *
 * Returned Value:
 *   0 for the AXI port, 1 for the TCM port, or a negated errno.
 *
 ****************************************************************************/

static int gd32_mdma_side_check(const struct gd32_mdma_side_s *side,
                                uint32_t nbytes, uint32_t nblocks)
{
  int64_t beats = nbytes / side->width;
  int64_t first;
  int64_t last;
  int64_t delta;
  int64_t lo;
  int64_t hi;
  bool tcm;

  /* The bytes touched by the first block, and the move from one block to
   * the next one.
   */

  first = side->addr;
  if (side->mode == 2)
    {
      lo    = first;
      hi    = first + (beats - 1) * side->step + side->width;
      delta = beats * side->step;
    }
  else if (side->mode == 3)
    {
      lo    = first - (beats - 1) * side->step;
      hi    = first + side->width;
      delta = -beats * side->step;
    }
  else
    {
      lo    = first;
      hi    = first + side->width;
      delta = 0;
    }

  /* The blocks move by the same amount each time: the first and the last
   * ones bound the range.
   */

  delta += side->gap;
  last   = (int64_t)(nblocks - 1) * delta;
  lo    += last < 0 ? last : 0;
  hi    += last > 0 ? last : 0;

  if (lo < 0 || hi > UINT32_MAX ||
      !gd32_mdma_capable((uintptr_t)lo, (size_t)(hi - lo)))
    {
      return -EFAULT;
    }

  if (!gd32_mdma_clocked((uintptr_t)lo, (uintptr_t)hi))
    {
      return -ENXIO;
    }

  /* On the TCM port a burst needs a data size of 32 bits or less and an
   * increment equal to it.
   */

  tcm = gd32_mdma_in_tcm((uintptr_t)lo, (uintptr_t)hi);
  if (tcm && side->burst > 1 && (side->width > 4 || side->mode == 0 ||
                                 side->step != side->width))
    {
      return -EINVAL;
    }

  return tcm ? 1 : 0;
}

/****************************************************************************
 * Name: gd32_mdma_disable
 *
 * Description:
 *   Disable a channel and its interrupts, wait until the data in the FIFO
 *   is written and clear its flags.  A channel that does not stop is
 *   marked stuck: its transfer waits on the bus and the next one would
 *   never start.
 *
 ****************************************************************************/

static void gd32_mdma_disable(struct gd32_mdmach_s *mdmach)
{
  uint32_t ctl0 = gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHCTL0_OFFSET);
  uint32_t stat0 = gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHSTAT0_OFFSET);
  bool enabled;
  int timeout;

  /* Masking the interrupts and clearing CHEN in one write: no callback
   * comes after this point.
   */

  enabled = (getreg32(ctl0) & MDMA_CHCTL0_CHEN) != 0;
  modifyreg32(ctl0, MDMA_CHCTL0_CHEN | MDMA_CHCTL0_INT_MASK, 0);

  /* A channel disabled during a transfer sets CHTCF once the FIFO is
   * empty (user manual 17.3.4).
   */

  if (enabled)
    {
      for (timeout = GD32_MDMA_STOP_TIMEOUT_US;
           (getreg32(stat0) & MDMA_CHSTAT0_CHTCF) == 0 && timeout > 0;
           timeout--)
        {
          up_udelay(1);
        }

      if (timeout <= 0)
        {
          dmaerr("ERROR: MDMA channel %u does not stop, left out until "
                 "reset\n", mdmach->chan);
          mdmach->stuck = true;
        }
    }

  putreg32(MDMA_CHSTAT0_MASK,
           gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHSTATC_OFFSET));
}

/****************************************************************************
 * Name: gd32_mdma_interrupt
 *
 * Description:
 *   MDMA interrupt, shared by the 16 channels: pass the enabled events of
 *   each flagged channel to its callback.
 *
 ****************************************************************************/

static int gd32_mdma_interrupt(int irq, void *context, void *arg)
{
  struct gd32_mdmach_s *mdmach;
  uint32_t pending;
  uint32_t enabled;
  uint32_t status;
  uint32_t ctl0;
  int chan;

  pending = getreg32(GD32H7_MDMA_GINTF) & 0xffff;

  while (pending != 0)
    {
      chan     = __builtin_ctz(pending);
      pending &= ~MDMA_GINTF_GIF(chan);
      mdmach   = &g_mdmach[chan];

      /* The enable bits of CHxCTL0 are one bit above the flags of
       * CHxSTAT0.
       */

      ctl0    = gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHCTL0_OFFSET);
      enabled = (getreg32(ctl0) & MDMA_CHCTL0_INT_MASK) >> 1;
      status  = getreg32(gd32_mdmach_reg(mdmach,
                                         GD32H7_MDMA_CHSTAT0_OFFSET)) &
                enabled;

      /* CHxSTAT1 is cleared together with ERR: keep it first */

      if ((status & MDMA_STATUS_ERROR) != 0)
        {
          mdmach->errstat =
            getreg32(gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHSTAT1_OFFSET));
          dmaerr("ERROR: MDMA channel %d: STAT1 %08" PRIx32 "\n",
                 chan, mdmach->errstat);
        }

      putreg32(status, gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHSTATC_OFFSET));

      /* The hardware has disabled the channel at the end of the transfer:
       * mask its interrupts until the next start.
       */

      if ((status & GD32_MDMA_END) != 0)
        {
          modifyreg32(ctl0, MDMA_CHCTL0_INT_MASK, 0);
        }

      if (status != 0 && mdmach->callback != NULL)
        {
          mdmach->callback(mdmach, (uint8_t)status, mdmach->arg);
        }
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_mdma_initialize
 ****************************************************************************/

void gd32_mdma_initialize(void)
{
  struct gd32_mdmach_s *mdmach;
  int i;

  modifyreg32(GD32H7_RCU_AHB3EN, 0, RCU_AHB3EN_MDMAEN);
  modifyreg32(GD32H7_RCU_AHB3RST, 0, RCU_AHB3RST_MDMARST);
  modifyreg32(GD32H7_RCU_AHB3RST, RCU_AHB3RST_MDMARST, 0);

  for (i = 0; i < GD32H7_MDMA_NCHANNELS; i++)
    {
      mdmach       = &g_mdmach[i];
      mdmach->chan = i;

      putreg32(MDMA_CHSTAT0_MASK,
               gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHSTATC_OFFSET));
    }

  irq_attach(GD32H7_IRQ_MDMA, gd32_mdma_interrupt, NULL);
  up_enable_irq(GD32H7_IRQ_MDMA);
}

#ifndef CONFIG_GD32H7_DMA
/****************************************************************************
 * Name: arm_dma_initialize
 *
 * Description:
 *   Without the DMA0/1 driver, which calls gd32_mdma_initialize() itself.
 *
 ****************************************************************************/

void weak_function arm_dma_initialize(void)
{
  gd32_mdma_initialize();
}
#endif

/****************************************************************************
 * Name: gd32_mdma_channel_alloc
 ****************************************************************************/

MDMA_HANDLE gd32_mdma_channel_alloc(uint8_t trigger)
{
  struct gd32_mdmach_s *mdmach = NULL;
  irqstate_t flags;
  int i;

  if (trigger != MDMA_TRIG_SOFTWARE &&
      trigger > (MDMA_CHCTL1_TRIGSEL_MASK >> MDMA_CHCTL1_TRIGSEL_SHIFT))
    {
      return NULL;
    }

  flags = enter_critical_section();

  for (i = 0; i < GD32H7_MDMA_NCHANNELS; i++)
    {
      if (!g_mdmach[i].inuse && !g_mdmach[i].stuck)
        {
          mdmach        = &g_mdmach[i];
          mdmach->inuse = true;
          break;
        }
    }

  leave_critical_section(flags);

  if (mdmach == NULL)
    {
      dmaerr("ERROR: No free MDMA channel for request %u\n", trigger);
      return NULL;
    }

  mdmach->trigger = trigger;
  gd32_mdma_disable(mdmach);

  dmainfo("MDMA channel %u: request %u\n", mdmach->chan, trigger);

  return (MDMA_HANDLE)mdmach;
}

/****************************************************************************
 * Name: gd32_mdma_channel_free
 ****************************************************************************/

void gd32_mdma_channel_free(MDMA_HANDLE handle)
{
  struct gd32_mdmach_s *mdmach = (struct gd32_mdmach_s *)handle;

  DEBUGASSERT(mdmach != NULL && mdmach->inuse);

  gd32_mdma_disable(mdmach);

  mdmach->callback = NULL;
  mdmach->arg      = NULL;
  mdmach->inuse    = false;
}

/****************************************************************************
 * Name: gd32_mdma_setup
 ****************************************************************************/

int gd32_mdma_setup(MDMA_HANDLE handle,
                    const struct gd32_mdma_config_s *cfg)
{
  struct gd32_mdmach_s *mdmach = (struct gd32_mdmach_s *)handle;
  struct gd32_mdma_side_s src;
  struct gd32_mdma_side_s dst;
  uint32_t btcfg;
  uint32_t ctl1;
  uint32_t regval;
  uint32_t buflen;
  int sbus;
  int dbus;

  DEBUGASSERT(mdmach != NULL && mdmach->inuse && cfg != NULL);

  if (mdmach->stuck)
    {
      return -EIO;
    }

  regval = cfg->cfg;

  src.addr  = cfg->saddr;
  src.mode  = (regval & MDMA_CHCFG_SIMOD_MASK) >> MDMA_CHCFG_SIMOD_SHIFT;
  src.width = 1 << ((regval & MDMA_CHCFG_SWIDTH_MASK) >>
                    MDMA_CHCFG_SWIDTH_SHIFT);
  src.step  = 1 << ((regval & MDMA_CHCFG_SIOS_MASK) >>
                    MDMA_CHCFG_SIOS_SHIFT);
  src.burst = 1 << ((regval & MDMA_CHCFG_SBURST_MASK) >>
                    MDMA_CHCFG_SBURST_SHIFT);
  src.gap   = cfg->sgap;

  dst.addr  = cfg->daddr;
  dst.mode  = (regval & MDMA_CHCFG_DIMOD_MASK) >> MDMA_CHCFG_DIMOD_SHIFT;
  dst.width = 1 << ((regval & MDMA_CHCFG_DWIDTH_MASK) >>
                    MDMA_CHCFG_DWIDTH_SHIFT);
  dst.step  = 1 << ((regval & MDMA_CHCFG_DIOS_MASK) >>
                    MDMA_CHCFG_DIOS_SHIFT);
  dst.burst = 1 << ((regval & MDMA_CHCFG_DBURST_MASK) >>
                    MDMA_CHCFG_DBURST_SHIFT);
  dst.gap   = cfg->dgap;

  buflen = ((regval & MDMA_CHCFG_BTLEN_MASK) >> MDMA_CHCFG_BTLEN_SHIFT) + 1;

  /* The counts, and the sizes the hardware would flag as BZERR or ASERR
   * (user manual 17.4.4) or that give unpredictable results (17.3.1).
   */

  if (cfg->nbytes == 0 || cfg->nbytes > MDMA_CHBTCFG_TBNUM_MAX ||
      cfg->nblocks == 0 || cfg->nblocks > MDMA_CHBTCFG_BRNUM_MAX + 1 ||
      src.mode == 1 || dst.mode == 1 ||
      (src.mode != 0 && src.step < src.width) ||
      (dst.mode != 0 && dst.step < dst.width) ||
      cfg->nbytes % src.width != 0 || cfg->nbytes % dst.width != 0 ||
      buflen % src.width != 0 || buflen % dst.width != 0 ||
      src.burst * src.width > buflen || dst.burst * dst.width > buflen ||
      src.addr % src.width != 0 || dst.addr % dst.width != 0 ||
      src.gap % (int32_t)src.width != 0 ||
      dst.gap % (int32_t)dst.width != 0 ||
      src.gap < -65535 || src.gap > 65535 ||
      dst.gap < -65535 || dst.gap > 65535)
    {
      return -EINVAL;
    }

  sbus = gd32_mdma_side_check(&src, cfg->nbytes, cfg->nblocks);
  dbus = gd32_mdma_side_check(&dst, cfg->nbytes, cfg->nblocks);
  if (sbus < 0 || dbus < 0)
    {
      return sbus < 0 ? sbus : dbus;
    }

  /* With both sides on the TCM port the GD32H779 stops after the first
   * buffer (CHxSTAT0 keeps TCF and REQAF, CHEN stays set), and even a
   * single buffer gets stuck when other channels run at the same time.
   * The MDMA then moves nothing more, on any channel, until it is reset.
   * TCM-to-TCM transfers are refused.
   */

  if (sbus && dbus)
    {
      return -EINVAL;
    }

  gd32_mdma_disable(mdmach);

  /* Block count and size, and the address update between blocks */

  btcfg = (cfg->nbytes << MDMA_CHBTCFG_TBNUM_SHIFT) |
          ((cfg->nblocks - 1) << MDMA_CHBTCFG_BRNUM_SHIFT);
  if (src.gap < 0)
    {
      btcfg |= MDMA_CHBTCFG_SADDRUM;
    }

  if (dst.gap < 0)
    {
      btcfg |= MDMA_CHBTCFG_DADDRUM;
    }

  ctl1 = sbus ? MDMA_CHCTL1_SBSEL : 0;
  ctl1 |= dbus ? MDMA_CHCTL1_DBSEL : 0;

  regval &= GD32_MDMA_CFG_MASK;
  if (mdmach->trigger == MDMA_TRIG_SOFTWARE)
    {
      regval |= MDMA_CHCFG_SWREQMOD;
    }
  else
    {
      ctl1 |= (uint32_t)mdmach->trigger << MDMA_CHCTL1_TRIGSEL_SHIFT;
    }

  putreg32(cfg->ctl0 & GD32_MDMA_CTL0_MASK,
           gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHCTL0_OFFSET));
  putreg32(regval, gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHCFG_OFFSET));
  putreg32(btcfg, gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHBTCFG_OFFSET));
  putreg32(cfg->saddr, gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHSADDR_OFFSET));
  putreg32(cfg->daddr, gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHDADDR_OFFSET));
  putreg32(((uint32_t)(src.gap < 0 ? -src.gap : src.gap) <<
            MDMA_CHMBADDRU_SADDRUV_SHIFT) |
           ((uint32_t)(dst.gap < 0 ? -dst.gap : dst.gap) <<
            MDMA_CHMBADDRU_DADDRUV_SHIFT),
           gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHMBADDRU_OFFSET));
  putreg32(0, gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHLADDR_OFFSET));
  putreg32(ctl1, gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHCTL1_OFFSET));
  putreg32(cfg->maddr, gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHMADDR_OFFSET));
  putreg32(cfg->mdata, gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHMDATA_OFFSET));

  mdmach->nbytes = cfg->nbytes;
  return OK;
}

/****************************************************************************
 * Name: gd32_mdma_start
 ****************************************************************************/

void gd32_mdma_start(MDMA_HANDLE handle, mdma_callback_t callback,
                     void *arg, uint8_t events)
{
  struct gd32_mdmach_s *mdmach = (struct gd32_mdmach_s *)handle;
  uint32_t ctl0 = gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHCTL0_OFFSET);
  uint32_t inten;

  DEBUGASSERT(mdmach != NULL && mdmach->inuse);

  /* A finished transfer leaves TBNUM at zero: without a new
   * gd32_mdma_setup() the channel would wait forever.
   */

  DEBUGASSERT((getreg32(gd32_mdmach_reg(mdmach,
                                        GD32H7_MDMA_CHBTCFG_OFFSET)) &
               MDMA_CHBTCFG_TBNUM_MASK) != 0);

  mdmach->callback = callback;
  mdmach->arg      = arg;
  mdmach->errstat  = 0;

  /* The end of the transfer and the errors always reach the callback */

  inten = (uint32_t)((events | GD32_MDMA_END) & MDMA_CHSTAT0_MASK) << 1;

  putreg32(MDMA_CHSTAT0_MASK,
           gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHSTATC_OFFSET));
  modifyreg32(ctl0, MDMA_CHCTL0_INT_MASK, inten | MDMA_CHCTL0_CHEN);

  /* SWREQ only acts on an enabled channel */

  if (mdmach->trigger == MDMA_TRIG_SOFTWARE)
    {
      modifyreg32(ctl0, 0, MDMA_CHCTL0_SWREQ);
    }
}

/****************************************************************************
 * Name: gd32_mdma_stop
 ****************************************************************************/

void gd32_mdma_stop(MDMA_HANDLE handle)
{
  struct gd32_mdmach_s *mdmach = (struct gd32_mdmach_s *)handle;

  DEBUGASSERT(mdmach != NULL && mdmach->inuse);

  gd32_mdma_disable(mdmach);
}

/****************************************************************************
 * Name: gd32_mdma_residual
 ****************************************************************************/

size_t gd32_mdma_residual(MDMA_HANDLE handle)
{
  struct gd32_mdmach_s *mdmach = (struct gd32_mdmach_s *)handle;
  uint32_t regval;

  DEBUGASSERT(mdmach != NULL && mdmach->inuse);

  regval = getreg32(gd32_mdmach_reg(mdmach, GD32H7_MDMA_CHBTCFG_OFFSET));

  return ((regval & MDMA_CHBTCFG_TBNUM_MASK) >> MDMA_CHBTCFG_TBNUM_SHIFT) +
         (size_t)((regval & MDMA_CHBTCFG_BRNUM_MASK) >>
                  MDMA_CHBTCFG_BRNUM_SHIFT) * mdmach->nbytes;
}

/****************************************************************************
 * Name: gd32_mdma_errstat
 ****************************************************************************/

uint32_t gd32_mdma_errstat(MDMA_HANDLE handle)
{
  struct gd32_mdmach_s *mdmach = (struct gd32_mdmach_s *)handle;

  DEBUGASSERT(mdmach != NULL && mdmach->inuse);

  return mdmach->errstat;
}

/****************************************************************************
 * Name: gd32_mdma_capable
 ****************************************************************************/

bool gd32_mdma_capable(uintptr_t addr, size_t size)
{
  uintptr_t end = addr + size;

  if (size == 0 || end < addr)
    {
      return false;
    }

  /* Inside a TCM, or clear of the TCMs and of the reserved space after
   * each of them (the ITCM space starts at address 0).
   */

  return gd32_mdma_in_tcm(addr, end) ||
         (addr >= GD32_ITCM_SPACE &&
          (end <= GD32H7_DTCM_BASE || addr >= GD32_DTCM_SPACE));
}

#endif /* CONFIG_GD32H7_MDMA */
