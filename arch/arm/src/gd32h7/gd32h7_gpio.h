/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_gpio.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_GPIO_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_GPIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <stdint.h>
#  include <stdbool.h>
#endif

#include <nuttx/irq.h>

#include "chip.h"
#include "hardware/gd32h7_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Bit-encoded input to gd32_gpio_config().  It is the encoding of the
 * GD32W51x port, widened for the GD32H7: 5 bits of alternate function
 * (AF0-AF18 on the GD32H77x/78x) and port indexes up to 10 (GPIOK).
 *
 * 21-bit encoding:       2 1111 1111 1100 0000 0000
 *                        0 9876 5432 1098 7654 3210
 * ENCODING               M MUUO VSSA AAAA PPPP BBBB
 * GPIO_CFG_MODE_INPUT:   0 0UU. X... .... PPPP BBBB
 * GPIO_CFG_MODE_OUTPUT:  0 1UUO VSS. .... PPPP BBBB
 * GPIO_CFG_MODE_AF:      1 0UUO .SSA AAAA PPPP BBBB
 * GPIO_CFG_MODE_ANALOG:  1 1UU. .... .... PPPP BBBB
 */

/* Bits 19-20: GPIO pin mode */

#define GPIO_CFG_MODE_SHIFT      (19)
#define GPIO_CFG_MODE_MASK       (3 << GPIO_CFG_MODE_SHIFT)
#  define GPIO_CFG_MODE_INPUT    (0 << GPIO_CFG_MODE_SHIFT) /* Input */
#  define GPIO_CFG_MODE_OUTPUT   (1 << GPIO_CFG_MODE_SHIFT) /* Output */
#  define GPIO_CFG_MODE_AF       (2 << GPIO_CFG_MODE_SHIFT) /* Alt function */
#  define GPIO_CFG_MODE_ANALOG   (3 << GPIO_CFG_MODE_SHIFT) /* Analog */

/* Bits 17-18: Pull-up and pull-down resistors */

#define GPIO_CFG_PUPD_SHIFT      (17)
#define GPIO_CFG_PUPD_MASK       (3 << GPIO_CFG_PUPD_SHIFT)
#  define GPIO_CFG_PUPD_NONE     (0 << GPIO_CFG_PUPD_SHIFT) /* No pull */
#  define GPIO_CFG_PUPD_PULLUP   (1 << GPIO_CFG_PUPD_SHIFT) /* Pull-up */
#  define GPIO_CFG_PUPD_PULLDOWN (2 << GPIO_CFG_PUPD_SHIFT) /* Pull-down */

/* Bit 16: Open-drain or push-pull output */

#define GPIO_CFG_ODPP_SHIFT      (16)
#define GPIO_CFG_ODPP_MASK       (1 << GPIO_CFG_ODPP_SHIFT)
#define GPIO_CFG_OD              (1 << GPIO_CFG_ODPP_SHIFT) /* Open drain */
#define GPIO_CFG_PP              (0)                        /* Push pull */

/* Bit 15: initial value of an output, or EXTI for an input */

#define GPIO_CFG_OUTPUT_SHIFT    (15)
#define GPIO_CFG_OUTPUT_MASK     (1 << GPIO_CFG_OUTPUT_SHIFT)
#define GPIO_CFG_OUTPUT_SET      (1 << GPIO_CFG_OUTPUT_SHIFT)
#define GPIO_CFG_OUTPUT_RESET    (0)

#define GPIO_CFG_EXTI            (1 << 15)

/* Bits 13-14: output speed (GD32H73x_75x User Manual, GPIOx_OSPD) */

#define GPIO_CFG_SPEED_SHIFT     (13)
#define GPIO_CFG_SPEED_MASK      (3 << GPIO_CFG_SPEED_SHIFT)
#  define GPIO_CFG_SPEED_12MHZ   (0 << GPIO_CFG_SPEED_SHIFT) /* 12 MHz */
#  define GPIO_CFG_SPEED_60MHZ   (1 << GPIO_CFG_SPEED_SHIFT) /* 60 MHz */
#  define GPIO_CFG_SPEED_85MHZ   (2 << GPIO_CFG_SPEED_SHIFT) /* 85 MHz */
#  define GPIO_CFG_SPEED_MAX     (3 << GPIO_CFG_SPEED_SHIFT) /* 100/220 */

/* Bits 8-12: Alternate function, AF0-AF15 (AF0-AF18 on the H77x/78x) */

#define GPIO_CFG_AF_SHIFT        (8)
#define GPIO_CFG_AF_MASK         (31 << GPIO_CFG_AF_SHIFT)
#  define GPIO_CFG_AF(n)         ((n) << GPIO_CFG_AF_SHIFT)
#  define GPIO_CFG_AF_0          GPIO_CFG_AF(0)
#  define GPIO_CFG_AF_1          GPIO_CFG_AF(1)
#  define GPIO_CFG_AF_2          GPIO_CFG_AF(2)
#  define GPIO_CFG_AF_3          GPIO_CFG_AF(3)
#  define GPIO_CFG_AF_4          GPIO_CFG_AF(4)
#  define GPIO_CFG_AF_5          GPIO_CFG_AF(5)
#  define GPIO_CFG_AF_6          GPIO_CFG_AF(6)
#  define GPIO_CFG_AF_7          GPIO_CFG_AF(7)
#  define GPIO_CFG_AF_8          GPIO_CFG_AF(8)
#  define GPIO_CFG_AF_9          GPIO_CFG_AF(9)
#  define GPIO_CFG_AF_10         GPIO_CFG_AF(10)
#  define GPIO_CFG_AF_11         GPIO_CFG_AF(11)
#  define GPIO_CFG_AF_12         GPIO_CFG_AF(12)
#  define GPIO_CFG_AF_13         GPIO_CFG_AF(13)
#  define GPIO_CFG_AF_14         GPIO_CFG_AF(14)
#  define GPIO_CFG_AF_15         GPIO_CFG_AF(15)
#  define GPIO_CFG_AF_16         GPIO_CFG_AF(16)
#  define GPIO_CFG_AF_17         GPIO_CFG_AF(17)
#  define GPIO_CFG_AF_18         GPIO_CFG_AF(18)

/* Bits 4-7: Port index, which is also the SYSCFG EXTI source code */

#define GPIO_CFG_PORT_SHIFT      (4)
#define GPIO_CFG_PORT_MASK       (15 << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_A        (GD32H7_GPIO_PORTA << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_B        (GD32H7_GPIO_PORTB << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_C        (GD32H7_GPIO_PORTC << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_D        (GD32H7_GPIO_PORTD << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_E        (GD32H7_GPIO_PORTE << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_F        (GD32H7_GPIO_PORTF << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_G        (GD32H7_GPIO_PORTG << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_H        (GD32H7_GPIO_PORTH << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_J        (GD32H7_GPIO_PORTJ << GPIO_CFG_PORT_SHIFT)
#  define GPIO_CFG_PORT_K        (GD32H7_GPIO_PORTK << GPIO_CFG_PORT_SHIFT)

/* Bits 0-3: GPIO pin number, 0-15 */

#define GPIO_CFG_PIN_SHIFT       (0)
#define GPIO_CFG_PIN_MASK        (15 << GPIO_CFG_PIN_SHIFT)
#  define GPIO_CFG_PIN(n)        ((n) << GPIO_CFG_PIN_SHIFT)
#  define GPIO_CFG_PIN_0         GPIO_CFG_PIN(0)
#  define GPIO_CFG_PIN_1         GPIO_CFG_PIN(1)
#  define GPIO_CFG_PIN_2         GPIO_CFG_PIN(2)
#  define GPIO_CFG_PIN_3         GPIO_CFG_PIN(3)
#  define GPIO_CFG_PIN_4         GPIO_CFG_PIN(4)
#  define GPIO_CFG_PIN_5         GPIO_CFG_PIN(5)
#  define GPIO_CFG_PIN_6         GPIO_CFG_PIN(6)
#  define GPIO_CFG_PIN_7         GPIO_CFG_PIN(7)
#  define GPIO_CFG_PIN_8         GPIO_CFG_PIN(8)
#  define GPIO_CFG_PIN_9         GPIO_CFG_PIN(9)
#  define GPIO_CFG_PIN_10        GPIO_CFG_PIN(10)
#  define GPIO_CFG_PIN_11        GPIO_CFG_PIN(11)
#  define GPIO_CFG_PIN_12        GPIO_CFG_PIN(12)
#  define GPIO_CFG_PIN_13        GPIO_CFG_PIN(13)
#  define GPIO_CFG_PIN_14        GPIO_CFG_PIN(14)
#  define GPIO_CFG_PIN_15        GPIO_CFG_PIN(15)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_gpio_config
 *
 * Description:
 *   Configure a GPIO pin based on bit-encoded description of the pin.
 *
 * Input Parameters:
 *   cfgset - Bit-encoded description of the pin
 *
 * Returned Value:
 *   OK on success
 *   A negated errno value on invalid port or mode.
 *
 ****************************************************************************/

int gd32_gpio_config(uint32_t cfgset);

/****************************************************************************
 * Name: gd32_gpio_unconfig
 *
 * Description:
 *   Unconfigure a GPIO pin based on bit-encoded description of the pin, set
 *   it into default HiZ state.
 *
 * Input Parameters:
 *   cfgset - Bit-encoded description of the pin
 *
 * Returned Value:
 *   OK on success
 *   A negated errno value on invalid port or mode.
 *
 ****************************************************************************/

int gd32_gpio_unconfig(uint32_t cfgset);

/****************************************************************************
 * Name: gd32_gpio_write
 *
 * Description:
 *   Write one or zero to the selected GPIO pin
 *
 ****************************************************************************/

void gd32_gpio_write(uint32_t pinset, bool value);

/****************************************************************************
 * Name: gd32_gpio_read
 *
 * Description:
 *   Read one or zero from the selected GPIO pin
 *
 ****************************************************************************/

bool gd32_gpio_read(uint32_t pinset);

/****************************************************************************
 * Name: gd32_gpio_clock_enable
 *
 * Description:
 *   Enable the clock of a GPIO port, given its index (GD32H7_GPIO_PORTx).
 *
 ****************************************************************************/

void gd32_gpio_clock_enable(uint32_t port);

/****************************************************************************
 * Name: gd32_gpio_setevent
 *
 * Description:
 *   Set the edges that trigger the EXTI line of a GPIO pin, attach the
 *   handler and enable the interrupt.  A NULL func disables the line.
 *
 * Input Parameters:
 *   pinset      - GPIO pin configuration
 *   risingedge  - Enable interrupt generation on the rising edge
 *   fallingedge - Enable interrupt generation on the falling edge
 *   event       - Generate an event when set
 *   func        - The handler, or NULL to disable
 *   arg         - Argument passed to the handler
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_GPIO_IRQ
int gd32_gpio_setevent(uint32_t pinset, bool risingedge, bool fallingedge,
                       bool event, xcpt_t func, void *arg);
#endif

/****************************************************************************
 * Name: gd32_dump_gpio
 *
 * Description:
 *   Dump all GPIO registers of the port of the given pinset.
 *
 ****************************************************************************/

#ifdef CONFIG_DEBUG_GPIO_INFO
int gd32_dump_gpio(uint32_t pinset, const char *msg);
#else
#  define gd32_dump_gpio(p,m) (0)
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_GPIO_H */
