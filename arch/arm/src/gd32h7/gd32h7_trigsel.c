/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_trigsel.c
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
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_trigsel.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_timer.h"

#ifdef CONFIG_GD32H7_TRIGSEL

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* One basic timer paces one converter: the DAC driver uses the update
 * interrupt of its timer.
 */

#if defined(CONFIG_GD32H7_ADC_TIMTRIG) && defined(CONFIG_GD32H7_DAC_TIMTRIG)
#  if (defined(CONFIG_GD32H7_ADC_TIMTRIG_TIMER5) && \
       defined(CONFIG_GD32H7_DAC_TIMTRIG_TIMER5)) || \
      (defined(CONFIG_GD32H7_ADC_TIMTRIG_TIMER6) && \
       defined(CONFIG_GD32H7_DAC_TIMTRIG_TIMER6))
#    error "The ADC and the DAC need different trigger timers"
#  endif
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_trgtimer_s
{
  uint32_t base;      /* Register base address */
  uint32_t rcu_en;    /* APB1EN bit */
  uint32_t rcu_rst;   /* APB1RST bit */
  uint32_t clock;     /* Counter clock (CK_TIMER) */
  int      irq;       /* Update interrupt */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct gd32_trgtimer_s g_trgtimer[] =
{
  {
    .base    = GD32H7_TIMER5_BASE,
    .rcu_en  = RCU_APB1EN_TIMER5EN,
    .rcu_rst = RCU_APB1RST_TIMER5RST,
    .clock   = BOARD_TIMER5_FREQUENCY,
    .irq     = GD32H7_IRQ_TIMER5_DAC_UDR,
  },
  {
    .base    = GD32H7_TIMER6_BASE,
    .rcu_en  = RCU_APB1EN_TIMER6EN,
    .rcu_rst = RCU_APB1RST_TIMER6RST,
    .clock   = BOARD_TIMER6_FREQUENCY,
    .irq     = GD32H7_IRQ_TIMER6,
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static const struct gd32_trgtimer_s *gd32_trgtimer_get(int timer)
{
  if (timer < 5 || timer > 6)
    {
      return NULL;
    }

  return &g_trgtimer[timer - 5];
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_trigsel_connect
 *
 * Description:
 *   Route a trigger source to a trigger target.
 *
 ****************************************************************************/

int gd32_trigsel_connect(uint8_t target, uint8_t source)
{
  uint32_t regaddr = GD32H7_TRIGSEL_REG(target);
  irqstate_t flags;
  int ret = OK;

  flags = enter_critical_section();

  modifyreg32(GD32H7_RCU_APB2EN, 0, RCU_APB2EN_TRGSELEN);

  if ((getreg32(regaddr) & TRIGSEL_TARGET_LK) != 0)
    {
      ret = -EPERM;
    }
  else
    {
      modifyreg32(regaddr, TRIGSEL_INSEL_MASK(target),
                  (uint32_t)source << TRIGSEL_INSEL_SHIFT(target));
    }

  leave_critical_section(flags);

  if (ret < 0)
    {
      aerr("ERROR: TRIGSEL target 0x%02x is locked\n", target);
    }

  return ret;
}

/****************************************************************************
 * Name: gd32_trgtimer_setup
 *
 * Description:
 *   Reset a basic timer and program it to pulse TRGO0 on every update
 *   event.  The counters of TIMER5 and TIMER6 are 32-bit wide, so the
 *   prescaler stays at 1 and the reload value alone sets the rate.
 *
 ****************************************************************************/

int gd32_trgtimer_setup(int timer, uint32_t freq)
{
  const struct gd32_trgtimer_s *tim = gd32_trgtimer_get(timer);
  irqstate_t flags;
  uint32_t reload;

  if (tim == NULL || freq == 0 || freq > tim->clock / 2)
    {
      return -EINVAL;
    }

  reload = (tim->clock + freq / 2) / freq;

  flags = enter_critical_section();

  modifyreg32(GD32H7_RCU_APB1EN, 0, tim->rcu_en);
  modifyreg32(GD32H7_RCU_APB1RST, 0, tim->rcu_rst);
  modifyreg32(GD32H7_RCU_APB1RST, tim->rcu_rst, 0);

  /* After the reset the prescaler is 1 (PSC = 0) and the reload value is
   * not buffered (ARSE = 0), so no update event has to be generated to
   * load them: an update event would also pulse TRGO0.
   */

  putreg32(0, tim->base + GD32H7_TIMER_PSC_OFFSET);
  putreg32(reload - 1, tim->base + GD32H7_TIMER_CAR_OFFSET);
  putreg32(TIMER_CTL1_MMC0_UPDATE, tim->base + GD32H7_TIMER_CTL1_OFFSET);
  putreg32(0, tim->base + GD32H7_TIMER_INTF_OFFSET);

  leave_critical_section(flags);

  ainfo("TIMER%d: %lu Hz requested, %lu Hz\n", timer, (unsigned long)freq,
        (unsigned long)(tim->clock / reload));

  return OK;
}

/****************************************************************************
 * Name: gd32_trgtimer_start / gd32_trgtimer_stop
 ****************************************************************************/

void gd32_trgtimer_start(int timer)
{
  const struct gd32_trgtimer_s *tim = gd32_trgtimer_get(timer);

  if (tim != NULL)
    {
      modifyreg32(tim->base + GD32H7_TIMER_CTL0_OFFSET, 0, TIMER_CTL0_CEN);
    }
}

void gd32_trgtimer_stop(int timer)
{
  const struct gd32_trgtimer_s *tim = gd32_trgtimer_get(timer);

  if (tim != NULL)
    {
      modifyreg32(tim->base + GD32H7_TIMER_CTL0_OFFSET, TIMER_CTL0_CEN, 0);
    }
}

/****************************************************************************
 * Name: gd32_trgtimer_base / gd32_trgtimer_irq
 ****************************************************************************/

uint32_t gd32_trgtimer_base(int timer)
{
  const struct gd32_trgtimer_s *tim = gd32_trgtimer_get(timer);

  return tim != NULL ? tim->base : 0;
}

int gd32_trgtimer_irq(int timer)
{
  const struct gd32_trgtimer_s *tim = gd32_trgtimer_get(timer);

  return tim != NULL ? tim->irq : -EINVAL;
}

#endif /* CONFIG_GD32H7_TRIGSEL */
