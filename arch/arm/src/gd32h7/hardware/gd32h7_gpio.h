/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_gpio.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_GPIO_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_GPIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* GPIO ports A to H, J and K.  There is no port I.  The port index used by
 * the pin encoding (gd32h7_gpio.h) is also the EXTI source code of the
 * SYSCFG EXTISSx registers: A=0 ... H=7, J=9, K=10.  The port base is
 * GD32H7_GPIOA_BASE + (index << 10).
 */

#define GD32H7_NGPIO_PORTS             11  /* Index 0-10, 8 is not used */

#define GD32H7_GPIO_PORTA              0
#define GD32H7_GPIO_PORTB              1
#define GD32H7_GPIO_PORTC              2
#define GD32H7_GPIO_PORTD              3
#define GD32H7_GPIO_PORTE              4
#define GD32H7_GPIO_PORTF              5
#define GD32H7_GPIO_PORTG              6
#define GD32H7_GPIO_PORTH              7
#define GD32H7_GPIO_PORTJ              9
#define GD32H7_GPIO_PORTK              10

#define GD32H7_GPIO_PORTBASE(p)        (GD32H7_GPIOA_BASE + ((p) << 10))

/* Register offsets (relative to a GPIO port base) **************************/

#define GD32H7_GPIO_CTL_OFFSET         0x0000  /* Port control */
#define GD32H7_GPIO_OMODE_OFFSET       0x0004  /* Port output mode */
#define GD32H7_GPIO_OSPD_OFFSET        0x0008  /* Port output speed */
#define GD32H7_GPIO_PUD_OFFSET         0x000c  /* Port pull-up/down */
#define GD32H7_GPIO_ISTAT_OFFSET       0x0010  /* Port input status */
#define GD32H7_GPIO_OCTL_OFFSET        0x0014  /* Port output control */
#define GD32H7_GPIO_BOP_OFFSET         0x0018  /* Port bit operate */
#define GD32H7_GPIO_LOCK_OFFSET        0x001c  /* Port config lock */
#define GD32H7_GPIO_AFSEL0_OFFSET      0x0020  /* AF select, pins 0-7 */
#define GD32H7_GPIO_AFSEL1_OFFSET      0x0024  /* AF select, pins 8-15 */
#define GD32H7_GPIO_BC_OFFSET          0x0028  /* Port bit clear */
#define GD32H7_GPIO_TG_OFFSET          0x002c  /* Port bit toggle */
#define GD32H7_GPIO_IFL_OFFSET         0x0030  /* Input filter */
#define GD32H7_GPIO_IFTP_OFFSET        0x0034  /* Input filter type */
#ifdef CONFIG_GD32H7_HAVE_GPIO_AFSEL2
#  define GD32H7_GPIO_AFSEL2_OFFSET    0x0038  /* AF bit 4 (ports B-E) */
#endif

/* Register addresses *******************************************************/

#define GD32H7_GPIO_CTL(b)             ((b) + GD32H7_GPIO_CTL_OFFSET)
#define GD32H7_GPIO_OMODE(b)           ((b) + GD32H7_GPIO_OMODE_OFFSET)
#define GD32H7_GPIO_OSPD(b)            ((b) + GD32H7_GPIO_OSPD_OFFSET)
#define GD32H7_GPIO_PUD(b)             ((b) + GD32H7_GPIO_PUD_OFFSET)
#define GD32H7_GPIO_ISTAT(b)           ((b) + GD32H7_GPIO_ISTAT_OFFSET)
#define GD32H7_GPIO_OCTL(b)            ((b) + GD32H7_GPIO_OCTL_OFFSET)
#define GD32H7_GPIO_BOP(b)             ((b) + GD32H7_GPIO_BOP_OFFSET)
#define GD32H7_GPIO_LOCK(b)            ((b) + GD32H7_GPIO_LOCK_OFFSET)
#define GD32H7_GPIO_AFSEL0(b)          ((b) + GD32H7_GPIO_AFSEL0_OFFSET)
#define GD32H7_GPIO_AFSEL1(b)          ((b) + GD32H7_GPIO_AFSEL1_OFFSET)
#define GD32H7_GPIO_BC(b)              ((b) + GD32H7_GPIO_BC_OFFSET)
#define GD32H7_GPIO_TG(b)              ((b) + GD32H7_GPIO_TG_OFFSET)
#define GD32H7_GPIO_IFL(b)             ((b) + GD32H7_GPIO_IFL_OFFSET)
#define GD32H7_GPIO_IFTP(b)            ((b) + GD32H7_GPIO_IFTP_OFFSET)
#ifdef CONFIG_GD32H7_HAVE_GPIO_AFSEL2
#  define GD32H7_GPIO_AFSEL2(b)        ((b) + GD32H7_GPIO_AFSEL2_OFFSET)
#endif

/* Register bitfield definitions ********************************************/

/* Port control register (CTL), 2 bits per pin */

#define GPIO_MODE_INPUT                0  /* Input mode */
#define GPIO_MODE_OUTPUT               1  /* Output mode */
#define GPIO_MODE_AF                   2  /* Alternate function mode */
#define GPIO_MODE_ANALOG               3  /* Analog mode */

#define GPIO_MODE_SHIFT(n)             ((n) << 1)
#define GPIO_MODE_MASK(n)              (3 << GPIO_MODE_SHIFT(n))

/* Port output mode register (OMODE), 1 bit per pin */

#define GPIO_OMODE_OD(n)               (1 << (n))  /* Open-drain output */

/* Port output speed register (OSPD), 2 bits per pin.  The manual gives
 * level 3 as "100/220M" (GD32H73x_75x User Manual, section 10.4.3).
 */

#define GPIO_OSPEED_12MHZ              0
#define GPIO_OSPEED_60MHZ              1
#define GPIO_OSPEED_85MHZ              2
#define GPIO_OSPEED_MAX                3

#define GPIO_OSPEED_SHIFT(n)           ((n) << 1)
#define GPIO_OSPEED_MASK(n)            (3 << GPIO_OSPEED_SHIFT(n))

/* Port pull-up/pull-down register (PUD), 2 bits per pin */

#define GPIO_PUPD_NONE                 0  /* No pull resistor */
#define GPIO_PUPD_PULLUP               1  /* Pull-up resistor */
#define GPIO_PUPD_PULLDOWN             2  /* Pull-down resistor */

#define GPIO_PUPD_SHIFT(n)             ((n) << 1)
#define GPIO_PUPD_MASK(n)              (3 << GPIO_PUPD_SHIFT(n))

/* Port bit operate register (BOP) */

#define GPIO_BOP_SET(n)                (1 << (n))
#define GPIO_BOP_CLEAR(n)              (1 << ((n) + 16))

/* Port configuration lock register (LOCK) */

#define GPIO_LOCK_LKK                  (1 << 16)  /* Lock key */

/* Alternate function select registers (AFSEL0/1), 4 bits per pin.  The
 * GD32H77x/78x has AF0 to AF18 on ports B to E: bit 4 of the AF number
 * goes to AFSEL2, one bit per pin.
 */

#define GPIO_AF_SHIFT(n)               (((n) & 7) << 2)
#define GPIO_AF_MASK(n)                (15 << GPIO_AF_SHIFT(n))

/* Pin mask */

#define GPIO_PIN(n)                    (1 << (n))

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_GPIO_H */
