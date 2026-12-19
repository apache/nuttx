/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_exti.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EXTI_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EXTI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* EXTI.  Two banks of 32 lines: bank 0 holds lines 0-31 (0-15 are the
 * GPIO lines), bank 1 lines 32-63.  The registers of a bank use the same
 * bit for a line.  The register layout is the same on both lines
 * (gd32h73x_75x_exti.h, gd32h77x_78x_exti.h).
 */

/* Register offsets *********************************************************/

#define GD32H7_EXTI_INTEN_OFFSET(b)  (0x0000 + (b) * 0x18) /* Interrupt en */
#define GD32H7_EXTI_EVEN_OFFSET(b)   (0x0004 + (b) * 0x18) /* Event enable */
#define GD32H7_EXTI_RTEN_OFFSET(b)   (0x0008 + (b) * 0x18) /* Rising edge */
#define GD32H7_EXTI_FTEN_OFFSET(b)   (0x000c + (b) * 0x18) /* Falling edge */
#define GD32H7_EXTI_SWIEV_OFFSET(b)  (0x0010 + (b) * 0x18) /* Software */
#define GD32H7_EXTI_PD_OFFSET(b)     (0x0014 + (b) * 0x18) /* Pending */

/* Register addresses *******************************************************/

#define GD32H7_EXTI_INTEN(b) \
          (GD32H7_EXTI_BASE + GD32H7_EXTI_INTEN_OFFSET(b))
#define GD32H7_EXTI_EVEN(b)   (GD32H7_EXTI_BASE + GD32H7_EXTI_EVEN_OFFSET(b))
#define GD32H7_EXTI_RTEN(b)   (GD32H7_EXTI_BASE + GD32H7_EXTI_RTEN_OFFSET(b))
#define GD32H7_EXTI_FTEN(b)   (GD32H7_EXTI_BASE + GD32H7_EXTI_FTEN_OFFSET(b))
#define GD32H7_EXTI_SWIEV(b) \
          (GD32H7_EXTI_BASE + GD32H7_EXTI_SWIEV_OFFSET(b))
#define GD32H7_EXTI_PD(b)     (GD32H7_EXTI_BASE + GD32H7_EXTI_PD_OFFSET(b))

/* Register bitfield definitions ********************************************/

#define EXTI_BANK(line)              ((line) >> 5)
#define EXTI_LINE(line)              (1 << ((line) & 31))

#define EXTI_GPIO_LINE_MASK          0x0000ffff  /* GPIO lines 0-15 */
#define EXTI_LINE_RTC_ALARM          17          /* RTC alarms 0 and 1 */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EXTI_H */
