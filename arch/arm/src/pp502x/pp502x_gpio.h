/****************************************************************************
 * arch/arm/src/pp502x/pp502x_gpio.h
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

#ifndef __ARCH_ARM_SRC_PP502X_PP502X_GPIO_H
#define __ARCH_ARM_SRC_PP502X_PP502X_GPIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/irq.h>

#include "hardware/pp502x_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* A pin number is the port times eight plus the bit in the port */

#define PP502X_GPIO_PORTA       0
#define PP502X_GPIO_PORTB       1
#define PP502X_GPIO_PORTC       2
#define PP502X_GPIO_PORTD       3
#define PP502X_GPIO_PORTE       4
#define PP502X_GPIO_PORTF       5
#define PP502X_GPIO_PORTG       6
#define PP502X_GPIO_PORTH       7
#define PP502X_GPIO_PORTI       8
#define PP502X_GPIO_PORTJ       9
#define PP502X_GPIO_PORTK       10
#define PP502X_GPIO_PORTL       11

#define PP502X_GPIO_PIN(port, bit) \
  ((port) * PP502X_GPIO_NPORTPINS + (bit))

#define PP502X_GPIO_NPINS \
  (PP502X_GPIO_NPORTS * PP502X_GPIO_NPORTPINS)

/* Interrupt modes.  A pin in a level mode is disabled when it interrupts */

#define PP502X_GPIO_INTR_LEVEL_LOW    0
#define PP502X_GPIO_INTR_LEVEL_HIGH   1
#define PP502X_GPIO_INTR_CHANGE       2

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: pp502x_gpio_initialize
 *
 * Description:
 *   Attach the three module interrupts.  A module interrupt is enabled
 *   when the first of its pins is enabled.  Called from up_irqinitialize()
 *   after the interrupt of every pin is disabled.
 *
 ****************************************************************************/

void pp502x_gpio_initialize(void);

/****************************************************************************
 * Name: pp502x_gpio_set_function
 *
 * Description:
 *   Make the pin a GPIO (gpio true) or give it to its peripheral.  The
 *   direction and the output value do not change.
 *
 ****************************************************************************/

void pp502x_gpio_set_function(uint32_t pin, bool gpio);

/****************************************************************************
 * Name: pp502x_gpio_setdir
 *
 * Description:
 *   Make the pin an output (out true) or an input.
 *
 ****************************************************************************/

void pp502x_gpio_setdir(uint32_t pin, bool out);

/****************************************************************************
 * Name: pp502x_gpio_put
 *
 * Description:
 *   Set the output value of the pin.
 *
 ****************************************************************************/

void pp502x_gpio_put(uint32_t pin, bool value);

/****************************************************************************
 * Name: pp502x_gpio_get
 *
 * Description:
 *   Read the level of the pin.
 *
 ****************************************************************************/

bool pp502x_gpio_get(uint32_t pin);

/****************************************************************************
 * Name: pp502x_gpio_irq_attach
 *
 * Description:
 *   Set the handler and the interrupt mode of a pin and leave its interrupt
 *   disabled.  A NULL handler detaches.  The handler is called with the
 *   pin number in place of the IRQ number.
 *
 ****************************************************************************/

int pp502x_gpio_irq_attach(uint32_t pin, uint32_t intrmode, xcpt_t isr,
                           void *arg);

/****************************************************************************
 * Name: pp502x_gpio_enable_irq
 *
 * Description:
 *   Set the interrupt level of the pin from its mode, clear its latched
 *   status and enable its interrupt.
 *
 ****************************************************************************/

void pp502x_gpio_enable_irq(uint32_t pin);

/****************************************************************************
 * Name: pp502x_gpio_disable_irq
 *
 * Description:
 *   Disable the interrupt of the pin.
 *
 ****************************************************************************/

void pp502x_gpio_disable_irq(uint32_t pin);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */

#endif /* __ARCH_ARM_SRC_PP502X_PP502X_GPIO_H */
