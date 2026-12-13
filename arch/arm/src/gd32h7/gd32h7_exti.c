/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_exti.c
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

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <arch/irq.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_gpio.h"
#include "hardware/gd32h7_exti.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_syscfg.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Number of EXTI lines connected to GPIO pins, all in bank 0 */

#define GD32H7_NEXTI_GPIO   16

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_gpio_irq_s
{
  xcpt_t handler;
  void  *arg;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The NVIC interrupt of each GPIO EXTI line.  Lines 5-9 and lines 10-15
 * share one interrupt each.
 */

static const uint8_t g_exti_gpio_irqs[GD32H7_NEXTI_GPIO] =
{
  GD32H7_IRQ_EXTI0,     GD32H7_IRQ_EXTI1,     GD32H7_IRQ_EXTI2,
  GD32H7_IRQ_EXTI3,     GD32H7_IRQ_EXTI4,     GD32H7_IRQ_EXTI5_9,
  GD32H7_IRQ_EXTI5_9,   GD32H7_IRQ_EXTI5_9,   GD32H7_IRQ_EXTI5_9,
  GD32H7_IRQ_EXTI5_9,   GD32H7_IRQ_EXTI10_15, GD32H7_IRQ_EXTI10_15,
  GD32H7_IRQ_EXTI10_15, GD32H7_IRQ_EXTI10_15, GD32H7_IRQ_EXTI10_15,
  GD32H7_IRQ_EXTI10_15
};

static struct gd32_gpio_irq_s g_gpio_irq[GD32H7_NEXTI_GPIO];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_exti_interrupt
 *
 * Description:
 *   Common handler of the GPIO EXTI interrupts.  It serves every pending
 *   line that is enabled and maps to this NVIC interrupt, so the same
 *   function handles the dedicated lines 0-4 and the shared groups 5-9
 *   and 10-15.
 *
 ****************************************************************************/

static int gd32_exti_interrupt(int irq, void *context, void *arg)
{
  uint32_t pending;
  int line;
  int ret = OK;
  int tmp;

  pending = getreg32(GD32H7_EXTI_PD(0)) & getreg32(GD32H7_EXTI_INTEN(0)) &
            EXTI_GPIO_LINE_MASK;

  for (line = 0; line < GD32H7_NEXTI_GPIO; line++)
    {
      if ((pending & EXTI_LINE(line)) == 0 || g_exti_gpio_irqs[line] != irq)
        {
          continue;
        }

      /* Clear the flag first, so that an edge that arrives while the
       * handler runs is not lost.
       */

      putreg32(EXTI_LINE(line), GD32H7_EXTI_PD(0));

      if (g_gpio_irq[line].handler != NULL)
        {
          tmp = g_gpio_irq[line].handler(irq, context,
                                         g_gpio_irq[line].arg);
          if (tmp < 0)
            {
              ret = tmp;
            }
        }
    }

  return ret;
}

/****************************************************************************
 * Name: gd32_exti_irq_inuse
 *
 * Description:
 *   Return true if a GPIO EXTI line that uses this NVIC interrupt still has
 *   a handler.
 *
 ****************************************************************************/

static bool gd32_exti_irq_inuse(int irq)
{
  int line;

  for (line = 0; line < GD32H7_NEXTI_GPIO; line++)
    {
      if (g_exti_gpio_irqs[line] == irq && g_gpio_irq[line].handler != NULL)
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_gpio_setevent
 *
 * Description:
 *   Set the edges that trigger the EXTI line of a GPIO pin, attach the
 *   handler and enable the interrupt.  A NULL func with event false
 *   disables the line.
 *
 ****************************************************************************/

int gd32_gpio_setevent(uint32_t pinset, bool risingedge, bool fallingedge,
                       bool event, xcpt_t func, void *arg)
{
  irqstate_t flags;
  uint32_t linex;
  uint32_t port;
  uint32_t pin;
  int irq;

  port = (pinset & GPIO_CFG_PORT_MASK) >> GPIO_CFG_PORT_SHIFT;
  if (port >= GD32H7_NGPIO_PORTS || port == 8)
    {
      return -EINVAL;
    }

  pin   = (pinset & GPIO_CFG_PIN_MASK) >> GPIO_CFG_PIN_SHIFT;
  linex = EXTI_LINE(pin);
  irq   = g_exti_gpio_irqs[pin];

  flags = enter_critical_section();

  /* Disable the line while it is reconfigured */

  modifyreg32(GD32H7_EXTI_INTEN(0), linex, 0);
  modifyreg32(GD32H7_EXTI_EVEN(0), linex, 0);
  modifyreg32(GD32H7_EXTI_RTEN(0), linex, risingedge ? linex : 0);
  modifyreg32(GD32H7_EXTI_FTEN(0), linex, fallingedge ? linex : 0);
  putreg32(linex, GD32H7_EXTI_PD(0));

  g_gpio_irq[pin].handler = func;
  g_gpio_irq[pin].arg     = arg;

  if (func == NULL && !event)
    {
      /* Lines 5-9 and 10-15 share an interrupt: release it only when no
       * other line of the group uses it.
       */

      if (!gd32_exti_irq_inuse(irq))
        {
          up_disable_irq(irq);
          irq_detach(irq);
        }

      leave_critical_section(flags);
      return OK;
    }

  /* Route the EXTI line to the port of the pin.  SYSCFG holds the source
   * selection, so its clock must run.
   */

  modifyreg32(GD32H7_RCU_APB4EN, 0, RCU_APB4EN_SYSCFGEN);
  modifyreg32(GD32H7_SYSCFG_EXTISS(SYSCFG_EXTISS_REG(pin)),
              SYSCFG_EXTISS_MASK(pin), port << SYSCFG_EXTISS_SHIFT(pin));

  if (event)
    {
      modifyreg32(GD32H7_EXTI_EVEN(0), 0, linex);
    }

  if (func != NULL)
    {
      irq_attach(irq, gd32_exti_interrupt, NULL);
      modifyreg32(GD32H7_EXTI_INTEN(0), 0, linex);
      up_enable_irq(irq);
    }

  leave_critical_section(flags);
  return OK;
}
