/****************************************************************************
 * arch/arm/src/um324xf/um324xf_gpio.h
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

#ifndef __ARCH_ARM_SRC_UM324XF_UM324XF_GPIO_H
#define __ARCH_ARM_SRC_UM324XF_UM324XF_GPIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <stdint.h>
#  include <stdbool.h>
#endif

#include <nuttx/irq.h>
#include "hardware/um324xf_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* 32-bit Encoded GPIO Pin Descriptor:
 *
 *   [20:19] Mode:       00=Input, 01=Output, 10=Alternate, 11=Analog
 *   [18]    EXTI:       1=External interrupt pin
 *   [17]    Init Value: 1=Initial output high, 0=Initial output low
 *   [16:15] Pull:       00=Float, 01=Pull-up, 10=Pull-down
 *   [14]    Schmitt:    1=Schmitt trigger input, 0=CMOS
 *   [13]    Slew Rate:  0=High speed (default), 1=Low slew
 *   [12:11] Drive:      00=2mA, 01=4mA, 10=8mA, 11=12mA
 *   [10:7]  AF:         0..15 (AF0..AF15)
 *   [6:4]   Port:       0=PA, 1=PB, 2=PC, 3=PD, 4=PE, 5=PH
 *   [3:0]   Pin:        0..15
 */

#define GPIO_MODE_SHIFT         (19)
#define GPIO_MODE_MASK          (3ul << GPIO_MODE_SHIFT)
#  define GPIO_INPUT            (0ul << GPIO_MODE_SHIFT)
#  define GPIO_OUTPUT           (1ul << GPIO_MODE_SHIFT)
#  define GPIO_ALT              (2ul << GPIO_MODE_SHIFT)
#  define GPIO_ANALOG           (3ul << GPIO_MODE_SHIFT)

#define GPIO_EXTI               (1ul << 18)

#define GPIO_OUTPUT_SET         (1ul << 17)
#define GPIO_OUTPUT_CLEAR       (0ul << 17)

#define GPIO_PUPD_SHIFT         (15)
#define GPIO_PUPD_MASK          (3ul << GPIO_PUPD_SHIFT)
#  define GPIO_FLOAT            (0ul << GPIO_PUPD_SHIFT)
#  define GPIO_PULLUP           (1ul << GPIO_PUPD_SHIFT)
#  define GPIO_PULLDOWN         (2ul << GPIO_PUPD_SHIFT)

#define GPIO_SCHMITT            (1ul << 14)
#define GPIO_CMOS               (0ul << 14)

#define GPIO_SLEW_HIGH          (0ul << 13)
#define GPIO_SLEW_LOW           (1ul << 13)

#define GPIO_DRIVE_SHIFT        (11)
#define GPIO_DRIVE_MASK         (3ul << GPIO_DRIVE_SHIFT)
#  define GPIO_DRIVE_2MA        (0ul << GPIO_DRIVE_SHIFT)
#  define GPIO_DRIVE_4MA        (1ul << GPIO_DRIVE_SHIFT)
#  define GPIO_DRIVE_8MA        (2ul << GPIO_DRIVE_SHIFT)
#  define GPIO_DRIVE_12MA       (3ul << GPIO_DRIVE_SHIFT)

/* Compatibility aliases expected by PX4 px4_arch / board_config.h */

#define GPIO_PUSHPULL           (0ul)
#define GPIO_OPENDRAIN          (0ul) /* UM324xF GPIO output stage is PP */
#define GPIO_SPEED_2MHz         GPIO_DRIVE_2MA
#define GPIO_SPEED_25MHz        GPIO_DRIVE_4MA
#define GPIO_SPEED_50MHz        GPIO_DRIVE_8MA
#define GPIO_SPEED_100MHz       GPIO_DRIVE_12MA

#define GPIO_AF_SHIFT           (7)
#define GPIO_AF_MASK            (0xful << GPIO_AF_SHIFT)
#define GPIO_AF(n)              (((uint32_t)(n) & 0xful) << GPIO_AF_SHIFT)
#  define GPIO_AF0              GPIO_AF(0)
#  define GPIO_AF1              GPIO_AF(1)
#  define GPIO_AF2              GPIO_AF(2)
#  define GPIO_AF3              GPIO_AF(3)
#  define GPIO_AF4              GPIO_AF(4)
#  define GPIO_AF5              GPIO_AF(5)
#  define GPIO_AF6              GPIO_AF(6)
#  define GPIO_AF7              GPIO_AF(7)
#  define GPIO_AF8              GPIO_AF(8)
#  define GPIO_AF9              GPIO_AF(9)
#  define GPIO_AF10             GPIO_AF(10)
#  define GPIO_AF11             GPIO_AF(11)
#  define GPIO_AF12             GPIO_AF(12)
#  define GPIO_AF13             GPIO_AF(13)
#  define GPIO_AF14             GPIO_AF(14)
#  define GPIO_AF15             GPIO_AF(15)

#define GPIO_PORT_SHIFT         (4)
#define GPIO_PORT_MASK          (7ul << GPIO_PORT_SHIFT)
#  define GPIO_PORTA            (0ul << GPIO_PORT_SHIFT)
#  define GPIO_PORTB            (1ul << GPIO_PORT_SHIFT)
#  define GPIO_PORTC            (2ul << GPIO_PORT_SHIFT)
#  define GPIO_PORTD            (3ul << GPIO_PORT_SHIFT)
#  define GPIO_PORTE            (4ul << GPIO_PORT_SHIFT)
#  define GPIO_PORTH            (5ul << GPIO_PORT_SHIFT)

#define GPIO_PIN_SHIFT          (0)
#define GPIO_PIN_MASK           (0xful << GPIO_PIN_SHIFT)
#  define GPIO_PIN0             (0ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN1             (1ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN2             (2ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN3             (3ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN4             (4ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN5             (5ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN6             (6ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN7             (7ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN8             (8ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN9             (9ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN10            (10ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN11            (11ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN12            (12ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN13            (13ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN14            (14ul << GPIO_PIN_SHIFT)
#  define GPIO_PIN15            (15ul << GPIO_PIN_SHIFT)

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

extern const uintptr_t g_um324xf_gpiobase[6];

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

void um324xf_gpioinit(void);
int um324xf_configgpio(uint32_t cfgset);
int um324xf_unconfiggpio(uint32_t cfgset);
void um324xf_gpiowrite(uint32_t pinset, bool value);
bool um324xf_gpioread(uint32_t pinset);
int um324xf_gpiosetevent(uint32_t pinset, bool risingedge, bool fallingedge,
                         bool event, xcpt_t func, FAR void *arg);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_UM324XF_UM324XF_GPIO_H */
