/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_gpio.c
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

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <arch/irq.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_gpio.h"
#include "hardware/gd32h7_gpio.h"
#include "hardware/gd32h7_rcu.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_gpio_port_valid
 *
 * Description:
 *   Return true if the port index names a port of the GD32H7 (A-H, J, K).
 *
 ****************************************************************************/

static inline bool gd32_gpio_port_valid(uint32_t port)
{
  return port < GD32H7_NGPIO_PORTS && port != 8;
}

/****************************************************************************
 * Name: gd32_gpio_af_config
 *
 * Description:
 *   Select the alternate function of a GPIO pin.  AF16-AF18 of the
 *   GD32H77x/78x put bit 4 of the AF number in AFSEL2.
 *
 ****************************************************************************/

static void gd32_gpio_af_config(uint32_t port_base, uint32_t pin,
                                uint32_t af)
{
  uintptr_t regaddr;

  regaddr = pin < 8 ? GD32H7_GPIO_AFSEL0(port_base) :
                      GD32H7_GPIO_AFSEL1(port_base);

  modifyreg32(regaddr, GPIO_AF_MASK(pin),
              (af & 15) << GPIO_AF_SHIFT(pin));

#ifdef CONFIG_GD32H7_HAVE_GPIO_AFSEL2
  if (port_base >= GD32H7_GPIOB_BASE && port_base <= GD32H7_GPIOE_BASE)
    {
      modifyreg32(GD32H7_GPIO_AFSEL2(port_base), GPIO_PIN(pin),
                  (af & 16) != 0 ? GPIO_PIN(pin) : 0);
    }
#else
  DEBUGASSERT(af < 16);
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_gpio_clock_enable
 *
 * Description:
 *   Enable the clock of a GPIO port, given its index (GD32H7_GPIO_PORTx).
 *   The AHB4EN bits are GPIOA-H = 0-7, GPIOJ = 8 and GPIOK = 9.
 *
 ****************************************************************************/

void gd32_gpio_clock_enable(uint32_t port)
{
  uint32_t bit;

  if (!gd32_gpio_port_valid(port))
    {
      return;
    }

  bit = 1 << (port <= GD32H7_GPIO_PORTH ? port : port - 1);

  if ((getreg32(GD32H7_RCU_AHB4EN) & bit) == 0)
    {
      modifyreg32(GD32H7_RCU_AHB4EN, 0, bit);
    }
}

/****************************************************************************
 * Name: gd32_gpio_config
 *
 * Description:
 *   Configure a GPIO pin based on bit-encoded description of the pin.
 *
 ****************************************************************************/

int gd32_gpio_config(uint32_t cfgset)
{
  uintptr_t port_base;
  uint32_t setting;
  uint32_t port;
  uint32_t pin;
  uint32_t pinmode;
  bool outpin;
  irqstate_t flags;

  port = (cfgset & GPIO_CFG_PORT_MASK) >> GPIO_CFG_PORT_SHIFT;
  if (!gd32_gpio_port_valid(port))
    {
      return -EINVAL;
    }

  port_base = GD32H7_GPIO_PORTBASE(port);
  pin       = (cfgset & GPIO_CFG_PIN_MASK) >> GPIO_CFG_PIN_SHIFT;

  switch (cfgset & GPIO_CFG_MODE_MASK)
    {
      case GPIO_CFG_MODE_INPUT:
        pinmode = GPIO_MODE_INPUT;
        break;

      case GPIO_CFG_MODE_OUTPUT:
        pinmode = GPIO_MODE_OUTPUT;
        break;

      case GPIO_CFG_MODE_AF:
        pinmode = GPIO_MODE_AF;
        break;

      default:
        pinmode = GPIO_MODE_ANALOG;
        break;
    }

  outpin = pinmode == GPIO_MODE_OUTPUT || pinmode == GPIO_MODE_AF;

  flags = enter_critical_section();

  gd32_gpio_clock_enable(port);

  /* Set the initial value of an output before the pin is driven */

  if (pinmode == GPIO_MODE_OUTPUT)
    {
      putreg32((cfgset & GPIO_CFG_OUTPUT_SET) != 0 ?
               GPIO_BOP_SET(pin) : GPIO_BOP_CLEAR(pin),
               GD32H7_GPIO_BOP(port_base));
    }

  /* Alternate function, or AF0 for any other mode */

  gd32_gpio_af_config(port_base, pin, pinmode == GPIO_MODE_AF ?
                      (cfgset & GPIO_CFG_AF_MASK) >> GPIO_CFG_AF_SHIFT : 0);

  /* Push-pull or open-drain */

  modifyreg32(GD32H7_GPIO_OMODE(port_base), GPIO_OMODE_OD(pin),
              outpin && (cfgset & GPIO_CFG_ODPP_MASK) == GPIO_CFG_OD ?
              GPIO_OMODE_OD(pin) : 0);

  /* Output speed */

  setting = outpin ? (cfgset & GPIO_CFG_SPEED_MASK) >>
                     GPIO_CFG_SPEED_SHIFT : 0;
  modifyreg32(GD32H7_GPIO_OSPD(port_base), GPIO_OSPEED_MASK(pin),
              setting << GPIO_OSPEED_SHIFT(pin));

  /* Pull-up and pull-down */

  setting = (cfgset & GPIO_CFG_PUPD_MASK) >> GPIO_CFG_PUPD_SHIFT;
  modifyreg32(GD32H7_GPIO_PUD(port_base), GPIO_PUPD_MASK(pin),
              setting << GPIO_PUPD_SHIFT(pin));

  /* The mode goes last, so that the pin is driven only once the rest of
   * its configuration is in place.
   */

  modifyreg32(GD32H7_GPIO_CTL(port_base), GPIO_MODE_MASK(pin),
              pinmode << GPIO_MODE_SHIFT(pin));

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: gd32_gpio_unconfig
 *
 * Description:
 *   Return a GPIO pin to the floating input state.
 *
 ****************************************************************************/

int gd32_gpio_unconfig(uint32_t cfgset)
{
  cfgset &= GPIO_CFG_PORT_MASK | GPIO_CFG_PIN_MASK;
  cfgset |= GPIO_CFG_MODE_INPUT | GPIO_CFG_PUPD_NONE;

  return gd32_gpio_config(cfgset);
}

/****************************************************************************
 * Name: gd32_gpio_write
 *
 * Description:
 *   Write one or zero to the selected GPIO pin.  BOP sets or clears the pin
 *   atomically, so no critical section is needed.
 *
 ****************************************************************************/

void gd32_gpio_write(uint32_t pinset, bool value)
{
  uint32_t port;
  uint32_t pin;

  port = (pinset & GPIO_CFG_PORT_MASK) >> GPIO_CFG_PORT_SHIFT;
  if (gd32_gpio_port_valid(port))
    {
      pin = (pinset & GPIO_CFG_PIN_MASK) >> GPIO_CFG_PIN_SHIFT;
      putreg32(value ? GPIO_BOP_SET(pin) : GPIO_BOP_CLEAR(pin),
               GD32H7_GPIO_BOP(GD32H7_GPIO_PORTBASE(port)));
    }
}

/****************************************************************************
 * Name: gd32_gpio_read
 *
 * Description:
 *   Read one or zero from the selected GPIO pin
 *
 ****************************************************************************/

bool gd32_gpio_read(uint32_t pinset)
{
  uint32_t port;
  uint32_t pin;

  port = (pinset & GPIO_CFG_PORT_MASK) >> GPIO_CFG_PORT_SHIFT;
  if (!gd32_gpio_port_valid(port))
    {
      return false;
    }

  pin = (pinset & GPIO_CFG_PIN_MASK) >> GPIO_CFG_PIN_SHIFT;
  return (getreg32(GD32H7_GPIO_ISTAT(GD32H7_GPIO_PORTBASE(port))) &
          GPIO_PIN(pin)) != 0;
}

/****************************************************************************
 * Name: gd32_dump_gpio
 *
 * Description:
 *   Dump all GPIO registers of the port of the given pinset.
 *
 ****************************************************************************/

#ifdef CONFIG_DEBUG_GPIO_INFO
int gd32_dump_gpio(uint32_t pinset, const char *msg)
{
  uintptr_t port_base;
  uint32_t port;

  port = (pinset & GPIO_CFG_PORT_MASK) >> GPIO_CFG_PORT_SHIFT;
  if (!gd32_gpio_port_valid(port))
    {
      return -EINVAL;
    }

  port_base = GD32H7_GPIO_PORTBASE(port);

  gpioinfo("GPIO%c pin%" PRIu32 ": %s\n", 'A' + port,
           (pinset & GPIO_CFG_PIN_MASK) >> GPIO_CFG_PIN_SHIFT, msg);
  gpioinfo("  CTL: 0x%08" PRIx32 "  OMODE: 0x%08" PRIx32
           "  OSPD: 0x%08" PRIx32 "  PUD: 0x%08" PRIx32 "\n",
           getreg32(GD32H7_GPIO_CTL(port_base)),
           getreg32(GD32H7_GPIO_OMODE(port_base)),
           getreg32(GD32H7_GPIO_OSPD(port_base)),
           getreg32(GD32H7_GPIO_PUD(port_base)));
  gpioinfo("  ISTAT: 0x%08" PRIx32 "  OCTL: 0x%08" PRIx32
           "  AFSEL0: 0x%08" PRIx32 "  AFSEL1: 0x%08" PRIx32 "\n",
           getreg32(GD32H7_GPIO_ISTAT(port_base)),
           getreg32(GD32H7_GPIO_OCTL(port_base)),
           getreg32(GD32H7_GPIO_AFSEL0(port_base)),
           getreg32(GD32H7_GPIO_AFSEL1(port_base)));
  return OK;
}
#endif
