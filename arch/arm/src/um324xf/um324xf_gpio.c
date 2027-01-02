/****************************************************************************
 * arch/arm/src/um324xf/um324xf_gpio.c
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

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>

#include "arm_internal.h"
#include "hardware/um324xf_rcm.h"
#include "um324xf_gpio.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gpio_callback_s
{
  xcpt_t   callback;
  FAR void *arg;
  uint8_t  port;
  bool     active;
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

const uintptr_t g_um324xf_gpiobase[6] =
{
  UM324XF_GPIOA_BASE,
  UM324XF_GPIOB_BASE,
  UM324XF_GPIOC_BASE,
  UM324XF_GPIOD_BASE,
  UM324XF_GPIOE_BASE,
  UM324XF_GPIOH_BASE
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gpio_callback_s g_gpio_callbacks[16];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: um324xf_exti_irqnum
 ****************************************************************************/

static int um324xf_exti_irqnum(unsigned int pin)
{
  switch (pin)
    {
      case 0:
        return UM324XF_IRQ_EXTI0;
      case 1:
        return UM324XF_IRQ_EXTI1;
      case 2:
        return UM324XF_IRQ_EXTI2;
      case 3:
        return UM324XF_IRQ_EXTI3;
      case 4:
        return UM324XF_IRQ_EXTI4;
      default:
        return (pin < 10) ? UM324XF_IRQ_EXTI9_5 : UM324XF_IRQ_EXTI15_10;
    }
}

/****************************************************************************
 * Name: um324xf_exti_isr
 *
 * Description:
 *   Shared EXTI interrupt dispatcher.  On UM324xF, SYSCFG->EXTICR[0..3]
 *   routes one GPIO port to each EXTI line 0..15, while masked interrupt
 *   status (MIS) and write-only clear (IC) live inside each GPIOx port.
 *
 ****************************************************************************/

static int um324xf_exti_isr(int irq, FAR void *context, FAR void *arg)
{
  unsigned int first;
  unsigned int last;
  unsigned int pin;

  UNUSED(arg);

  if (irq >= UM324XF_IRQ_EXTI0 && irq <= UM324XF_IRQ_EXTI4)
    {
      first = (unsigned int)(irq - UM324XF_IRQ_EXTI0);
      last  = first;
    }
  else if (irq == UM324XF_IRQ_EXTI9_5)
    {
      first = 5;
      last  = 9;
    }
  else
    {
      first = 10;
      last  = 15;
    }

  for (pin = first; pin <= last; pin++)
    {
      if (g_gpio_callbacks[pin].active)
        {
          uintptr_t base = g_um324xf_gpiobase[g_gpio_callbacks[pin].port];
          uint32_t mask  = 1ul << pin;

          if ((getreg32(base + UM324XF_GPIO_MIS_OFFSET) & mask) != 0)
            {
              /* GPIOx->IC is strictly write-only; never RMW */

              putreg32(mask, base + UM324XF_GPIO_IC_OFFSET);

              if (g_gpio_callbacks[pin].callback != NULL)
                {
                  g_gpio_callbacks[pin].callback(irq, context,
                                                 g_gpio_callbacks[pin].arg);
                }
            }
        }
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: um324xf_gpioinit
 *
 * Description:
 *   Enable AHB1 clocks for all populated GPIO ports (PA..PE, PH).
 *
 ****************************************************************************/

void um324xf_gpioinit(void)
{
  modifyreg32(UM324XF_RCM_AHB1CKENR, 0,
              RCM_AHB1_GPIOA | RCM_AHB1_GPIOB | RCM_AHB1_GPIOC |
              RCM_AHB1_GPIOD | RCM_AHB1_GPIOE | RCM_AHB1_GPIOH);
}

/****************************************************************************
 * Name: um324xf_configgpio
 *
 * Description:
 *   Configure a GPIO pin from a 32-bit encoded pin descriptor.
 *
 ****************************************************************************/

int um324xf_configgpio(uint32_t cfgset)
{
  uintptr_t base;
  irqstate_t flags;
  unsigned int port;
  unsigned int pin;
  uint32_t pinmask;
  uint32_t hwmode;
  uint32_t regval;
  uint32_t pupd;
  uint32_t af;
  uint32_t drv;

  port = (cfgset & GPIO_PORT_MASK) >> GPIO_PORT_SHIFT;
  if (port >= 6)
    {
      return -EINVAL;
    }

  pin     = (cfgset & GPIO_PIN_MASK) >> GPIO_PIN_SHIFT;
  pinmask = 1ul << pin;
  base    = g_um324xf_gpiobase[port];

  switch (cfgset & GPIO_MODE_MASK)
    {
      case GPIO_INPUT:
        hwmode = UM324XF_GPIO_HWMODE_INPUT;
        break;
      case GPIO_OUTPUT:
        hwmode = UM324XF_GPIO_HWMODE_OUTPUT;
        break;
      case GPIO_ALT:
        hwmode = UM324XF_GPIO_HWMODE_AF;
        break;
      case GPIO_ANALOG:
      default:
        hwmode = UM324XF_GPIO_HWMODE_ANALOG;
        break;
    }

  flags = enter_critical_section();

  /* Disable pin interrupt while reconfiguring */

  regval  = getreg32(base + UM324XF_GPIO_IEN_OFFSET);
  regval &= ~pinmask;
  putreg32(regval, base + UM324XF_GPIO_IEN_OFFSET);

  /* Pre-load initial output level before switching direction to output
   * so the pad never glitches. GPIO_SET and GPIO_CLR are write-only.
   */

  if (hwmode == UM324XF_GPIO_HWMODE_OUTPUT)
    {
      if ((cfgset & GPIO_OUTPUT_SET) != 0)
        {
          putreg32(pinmask, base + UM324XF_GPIO_SET_OFFSET);
        }
      else
        {
          putreg32(pinmask, base + UM324XF_GPIO_CLR_OFFSET);
        }
    }

  /* Configure alternate function mux (AFL for pins 0..7, AFH for 8..15) */

  af = (cfgset & GPIO_AF_MASK) >> GPIO_AF_SHIFT;
  if (pin < 8)
    {
      unsigned int shift = pin * 4;

      regval  = getreg32(base + UM324XF_GPIO_AFL_OFFSET);
      regval &= ~(0xful << shift);
      if (hwmode == UM324XF_GPIO_HWMODE_AF)
        {
          regval |= (af << shift);
        }

      putreg32(regval, base + UM324XF_GPIO_AFL_OFFSET);
    }
  else
    {
      unsigned int shift = (pin - 8) * 4;

      regval  = getreg32(base + UM324XF_GPIO_AFH_OFFSET);
      regval &= ~(0xful << shift);
      if (hwmode == UM324XF_GPIO_HWMODE_AF)
        {
          regval |= (af << shift);
        }

      putreg32(regval, base + UM324XF_GPIO_AFH_OFFSET);
    }

  /* Configure drive strength (2 bits per pin) */

  drv     = (cfgset & GPIO_DRIVE_MASK) >> GPIO_DRIVE_SHIFT;
  regval  = getreg32(base + UM324XF_GPIO_DS_OFFSET);
  regval &= ~(3ul << (pin * 2));
  regval |= (drv << (pin * 2));
  putreg32(regval, base + UM324XF_GPIO_DS_OFFSET);

  /* Configure slew rate (1 = low slew, 0 = high speed) */

  regval = getreg32(base + UM324XF_GPIO_SR_OFFSET);
  if ((cfgset & GPIO_SLEW_LOW) != 0)
    {
      regval |= pinmask;
    }
  else
    {
      regval &= ~pinmask;
    }

  putreg32(regval, base + UM324XF_GPIO_SR_OFFSET);

  /* Configure input buffer mode (1 = Schmitt trigger, 0 = CMOS) */

  regval = getreg32(base + UM324XF_GPIO_IM_OFFSET);
  if ((cfgset & GPIO_SCHMITT) != 0)
    {
      regval |= pinmask;
    }
  else
    {
      regval &= ~pinmask;
    }

  putreg32(regval, base + UM324XF_GPIO_IM_OFFSET);

  /* Configure pull-up / pull-down:
   *   PE (pull enable) is bit (pin + 16)
   *   PS (pull select: 1 = pull-up, 0 = pull-down) is bit pin
   */

  pupd    = cfgset & GPIO_PUPD_MASK;
  regval  = getreg32(base + UM324XF_GPIO_PULL_OFFSET);
  regval &= ~((pinmask << 16) | pinmask);
  if (pupd == GPIO_PULLUP && hwmode != UM324XF_GPIO_HWMODE_ANALOG)
    {
      regval |= (pinmask << 16) | pinmask;
    }
  else if (pupd == GPIO_PULLDOWN && hwmode != UM324XF_GPIO_HWMODE_ANALOG)
    {
      regval |= (pinmask << 16);
    }

  putreg32(regval, base + UM324XF_GPIO_PULL_OFFSET);

  /* Finally apply 2-bit pin mode */

  regval  = getreg32(base + UM324XF_GPIO_MODE_OFFSET);
  regval &= ~(3ul << (pin * 2));
  regval |= (hwmode << (pin * 2));
  putreg32(regval, base + UM324XF_GPIO_MODE_OFFSET);

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: um324xf_unconfiggpio
 ****************************************************************************/

int um324xf_unconfiggpio(uint32_t cfgset)
{
  cfgset &= (GPIO_PORT_MASK | GPIO_PIN_MASK);
  return um324xf_configgpio(cfgset | GPIO_ANALOG | GPIO_FLOAT);
}

/****************************************************************************
 * Name: um324xf_gpiowrite
 ****************************************************************************/

void um324xf_gpiowrite(uint32_t pinset, bool value)
{
  unsigned int port;
  unsigned int pin;
  uintptr_t base;

  port = (pinset & GPIO_PORT_MASK) >> GPIO_PORT_SHIFT;
  if (port >= 6)
    {
      return;
    }

  pin  = (pinset & GPIO_PIN_MASK) >> GPIO_PIN_SHIFT;
  base = g_um324xf_gpiobase[port];

  if (value)
    {
      putreg32(1ul << pin, base + UM324XF_GPIO_SET_OFFSET);
    }
  else
    {
      putreg32(1ul << pin, base + UM324XF_GPIO_CLR_OFFSET);
    }
}

/****************************************************************************
 * Name: um324xf_gpioread
 ****************************************************************************/

bool um324xf_gpioread(uint32_t pinset)
{
  unsigned int port;
  unsigned int pin;
  uintptr_t base;
  uint32_t hwmode;

  port = (pinset & GPIO_PORT_MASK) >> GPIO_PORT_SHIFT;
  if (port >= 6)
    {
      return false;
    }

  pin    = (pinset & GPIO_PIN_MASK) >> GPIO_PIN_SHIFT;
  base   = g_um324xf_gpiobase[port];
  hwmode = (getreg32(base + UM324XF_GPIO_MODE_OFFSET) >> (pin * 2)) & 3ul;

  if (hwmode == UM324XF_GPIO_HWMODE_OUTPUT)
    {
      return (getreg32(base + UM324XF_GPIO_ODATA_OFFSET) &
              (1ul << pin)) != 0;
    }

  return (getreg32(base + UM324XF_GPIO_IDATA_OFFSET) & (1ul << pin)) != 0;
}

/****************************************************************************
 * Name: um324xf_gpiosetevent
 *
 * Description:
 *   Configure rising/falling edge external interrupt on a GPIO line.
 *
 ****************************************************************************/

int um324xf_gpiosetevent(uint32_t pinset, bool risingedge, bool fallingedge,
                         bool event, xcpt_t func, FAR void *arg)
{
  unsigned int port;
  unsigned int pin;
  unsigned int p;
  uintptr_t base;
  uint32_t pinmask;
  uint32_t exti_port_code;
  uint32_t regval;
  bool already_attached = false;
  irqstate_t flags;
  int irq;

  UNUSED(event);

  port = (pinset & GPIO_PORT_MASK) >> GPIO_PORT_SHIFT;
  if (port >= 6)
    {
      return -EINVAL;
    }

  pin     = (pinset & GPIO_PIN_MASK) >> GPIO_PIN_SHIFT;
  pinmask = 1ul << pin;
  base    = g_um324xf_gpiobase[port];
  irq     = um324xf_exti_irqnum(pin);

  flags = enter_critical_section();

  /* Disable this pin interrupt across all GPIO ports first */

  for (p = 0; p < 6; p++)
    {
      regval  = getreg32(g_um324xf_gpiobase[p] + UM324XF_GPIO_IEN_OFFSET);
      regval &= ~pinmask;
      putreg32(regval, g_um324xf_gpiobase[p] + UM324XF_GPIO_IEN_OFFSET);
    }

  if (func == NULL || (!risingedge && !fallingedge))
    {
      bool any_shared = false;

      g_gpio_callbacks[pin].callback = NULL;
      g_gpio_callbacks[pin].arg      = NULL;
      g_gpio_callbacks[pin].active   = false;

      putreg32(pinmask, base + UM324XF_GPIO_IC_OFFSET);

      /* Disable NVIC line only if no sibling EXTI line shares it */

      for (p = 0; p < 16; p++)
        {
          if (g_gpio_callbacks[p].active && um324xf_exti_irqnum(p) == irq)
            {
              any_shared = true;
              break;
            }
        }

      if (!any_shared)
        {
          up_disable_irq(irq);
          irq_detach(irq);
        }

      leave_critical_section(flags);
      return OK;
    }

  /* Route SYSCFG->EXTICR[pin / 4] nibble to this GPIO port
   * (PA..PE = 0..4, PH = 7).
   */

  exti_port_code = (port == UM324XF_GPIO_PORTH) ?
                   SYSCFG_EXTI_PORTH : (uint32_t)port;
  regval  = getreg32(UM324XF_SYSCFG_EXTICR(pin >> 2));
  regval &= ~(0xful << ((pin & 3u) * 4u));
  regval |= (exti_port_code << ((pin & 3u) * 4u));
  putreg32(regval, UM324XF_SYSCFG_EXTICR(pin >> 2));

  /* Configure edge trigger in GPIOx: IS=0 (edge), IBE, IEV */

  regval  = getreg32(base + UM324XF_GPIO_IS_OFFSET);
  regval &= ~pinmask;
  putreg32(regval, base + UM324XF_GPIO_IS_OFFSET);

  regval = getreg32(base + UM324XF_GPIO_IBE_OFFSET);
  if (risingedge && fallingedge)
    {
      regval |= pinmask;
    }
  else
    {
      regval &= ~pinmask;
    }

  putreg32(regval, base + UM324XF_GPIO_IBE_OFFSET);

  regval = getreg32(base + UM324XF_GPIO_IEV_OFFSET);
  if (risingedge)
    {
      regval |= pinmask;
    }
  else
    {
      regval &= ~pinmask;
    }

  putreg32(regval, base + UM324XF_GPIO_IEV_OFFSET);

  /* Clear pending edge via write-only GPIOx->IC */

  putreg32(pinmask, base + UM324XF_GPIO_IC_OFFSET);

  /* Register callback and attach shared EXTI dispatcher once per vector */

  for (p = 0; p < 16; p++)
    {
      if (p != pin && g_gpio_callbacks[p].active &&
          um324xf_exti_irqnum(p) == irq)
        {
          already_attached = true;
          break;
        }
    }

  g_gpio_callbacks[pin].callback = func;
  g_gpio_callbacks[pin].arg      = arg;
  g_gpio_callbacks[pin].port     = (uint8_t)port;
  g_gpio_callbacks[pin].active   = true;

  if (!already_attached)
    {
      irq_attach(irq, um324xf_exti_isr, NULL);
    }

  /* Unmask GPIO pin interrupt and NVIC vector */

  regval  = getreg32(base + UM324XF_GPIO_IEN_OFFSET);
  regval |= pinmask;
  putreg32(regval, base + UM324XF_GPIO_IEN_OFFSET);

  up_enable_irq(irq);

  leave_critical_section(flags);
  return OK;
}
