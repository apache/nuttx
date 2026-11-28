/****************************************************************************
 * arch/arm/src/pp502x/pp502x_gpio.c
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

#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "arm_internal.h"
#include "chip.h"
#include "pp502x_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define GPIO_PORT(pin)      ((pin) / PP502X_GPIO_NPORTPINS)
#define GPIO_MASK(pin)      (1u << ((pin) % PP502X_GPIO_NPORTPINS))

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pp502x_gpio_irq_s
{
  xcpt_t    isr;
  void     *arg;
  uint8_t   intrmode;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct pp502x_gpio_irq_s g_gpio_irq[PP502X_GPIO_NPINS];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_gpio_bitwise
 *
 * Description:
 *   Change one pin of an enable, direction or value register in one write.
 *
 ****************************************************************************/

static void pp502x_gpio_bitwise(uint32_t pin, uintptr_t regaddr, bool value)
{
  uint32_t mask = GPIO_MASK(pin);

  putreg32(PP502X_GPIO_BITWISE_WORD(mask, value ? mask : 0),
           regaddr + PP502X_GPIO_BITWISE_OFFSET);
}

/****************************************************************************
 * Name: pp502x_gpio_setlevel
 *
 * Description:
 *   Select the level that interrupts.  Called with interrupts disabled.
 *
 ****************************************************************************/

static void pp502x_gpio_setlevel(uint32_t pin)
{
  uint32_t port = GPIO_PORT(pin);
  uint32_t mask = GPIO_MASK(pin);
  bool high;

  if (g_gpio_irq[pin].intrmode == PP502X_GPIO_INTR_CHANGE)
    {
      high = (getreg32(PP502X_GPIO_INPUT_VAL(port)) & mask) == 0;
    }
  else
    {
      high = g_gpio_irq[pin].intrmode == PP502X_GPIO_INTR_LEVEL_HIGH;
    }

  if (high)
    {
      modifyreg32(PP502X_GPIO_INT_LEV(port), 0, mask);
    }
  else
    {
      modifyreg32(PP502X_GPIO_INT_LEV(port), mask, 0);
    }
}

/****************************************************************************
 * Name: pp502x_gpio_interrupt
 *
 * Description:
 *   Interrupt of one module.  The argument is the first port of the module.
 *
 ****************************************************************************/

static int pp502x_gpio_interrupt(int irq, void *context, void *arg)
{
  uint32_t first = (uintptr_t)arg;
  uint32_t status;
  uint32_t port;
  uint32_t pin;
  uint32_t bit;

  for (port = first; port < first + PP502X_GPIO_MODULE_NPORTS; port++)
    {
      status = getreg32(PP502X_GPIO_INT_STAT(port));

      for (bit = 0; bit < PP502X_GPIO_NPORTPINS; bit++)
        {
          /* A handler of this port may have disabled the pin */

          if ((status & (1u << bit)) == 0 ||
              (getreg32(PP502X_GPIO_INT_EN(port)) & (1u << bit)) == 0)
            {
              continue;
            }

          pin = PP502X_GPIO_PIN(port, bit);

          if (g_gpio_irq[pin].isr == NULL)
            {
              modifyreg32(PP502X_GPIO_INT_EN(port), 1u << bit, 0);
              continue;
            }

          if (g_gpio_irq[pin].intrmode == PP502X_GPIO_INTR_CHANGE)
            {
              pp502x_gpio_setlevel(pin);
            }
          else
            {
              /* An active level latches the status again while enabled */

              modifyreg32(PP502X_GPIO_INT_EN(port), 1u << bit, 0);
            }

          putreg32(1u << bit, PP502X_GPIO_INT_CLR(port));

          g_gpio_irq[pin].isr(pin, context, g_gpio_irq[pin].arg);
        }
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_gpio_initialize
 ****************************************************************************/

void pp502x_gpio_initialize(void)
{
  irq_attach(PP502X_IRQ_GPIO0, pp502x_gpio_interrupt,
             (void *)(uintptr_t)PP502X_GPIO_PORTA);
  irq_attach(PP502X_IRQ_GPIO1, pp502x_gpio_interrupt,
             (void *)(uintptr_t)PP502X_GPIO_PORTE);
  irq_attach(PP502X_IRQ_GPIO2, pp502x_gpio_interrupt,
             (void *)(uintptr_t)PP502X_GPIO_PORTI);
}

/****************************************************************************
 * Name: pp502x_gpio_set_function
 ****************************************************************************/

void pp502x_gpio_set_function(uint32_t pin, bool gpio)
{
  DEBUGASSERT(pin < PP502X_GPIO_NPINS);

  pp502x_gpio_bitwise(pin, PP502X_GPIO_ENABLE(GPIO_PORT(pin)), gpio);
}

/****************************************************************************
 * Name: pp502x_gpio_setdir
 ****************************************************************************/

void pp502x_gpio_setdir(uint32_t pin, bool out)
{
  DEBUGASSERT(pin < PP502X_GPIO_NPINS);

  pp502x_gpio_bitwise(pin, PP502X_GPIO_OUTPUT_EN(GPIO_PORT(pin)), out);
}

/****************************************************************************
 * Name: pp502x_gpio_put
 ****************************************************************************/

void pp502x_gpio_put(uint32_t pin, bool value)
{
  DEBUGASSERT(pin < PP502X_GPIO_NPINS);

  pp502x_gpio_bitwise(pin, PP502X_GPIO_OUTPUT_VAL(GPIO_PORT(pin)), value);
}

/****************************************************************************
 * Name: pp502x_gpio_get
 ****************************************************************************/

bool pp502x_gpio_get(uint32_t pin)
{
  DEBUGASSERT(pin < PP502X_GPIO_NPINS);

  return (getreg32(PP502X_GPIO_INPUT_VAL(GPIO_PORT(pin))) &
          GPIO_MASK(pin)) != 0;
}

/****************************************************************************
 * Name: pp502x_gpio_irq_attach
 ****************************************************************************/

int pp502x_gpio_irq_attach(uint32_t pin, uint32_t intrmode, xcpt_t isr,
                           void *arg)
{
  irqstate_t flags;

  if (pin >= PP502X_GPIO_NPINS || intrmode > PP502X_GPIO_INTR_CHANGE)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();

  modifyreg32(PP502X_GPIO_INT_EN(GPIO_PORT(pin)), GPIO_MASK(pin), 0);

  g_gpio_irq[pin].isr      = isr;
  g_gpio_irq[pin].arg      = arg;
  g_gpio_irq[pin].intrmode = intrmode;

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: pp502x_gpio_enable_irq
 ****************************************************************************/

void pp502x_gpio_enable_irq(uint32_t pin)
{
  uint32_t port = GPIO_PORT(pin);
  uint32_t mask = GPIO_MASK(pin);
  irqstate_t flags;

  DEBUGASSERT(pin < PP502X_GPIO_NPINS);

  flags = enter_critical_section();

  if (g_gpio_irq[pin].isr != NULL)
    {
      modifyreg32(PP502X_GPIO_INT_EN(port), mask, 0);
      pp502x_gpio_setlevel(pin);
      putreg32(mask, PP502X_GPIO_INT_CLR(port));
      modifyreg32(PP502X_GPIO_INT_EN(port), 0, mask);
      up_enable_irq(PP502X_IRQ_GPIO0 + port / PP502X_GPIO_MODULE_NPORTS);
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: pp502x_gpio_disable_irq
 ****************************************************************************/

void pp502x_gpio_disable_irq(uint32_t pin)
{
  DEBUGASSERT(pin < PP502X_GPIO_NPINS);

  modifyreg32(PP502X_GPIO_INT_EN(GPIO_PORT(pin)), GPIO_MASK(pin), 0);
}
