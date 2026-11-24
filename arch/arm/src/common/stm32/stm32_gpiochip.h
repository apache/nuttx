/****************************************************************************
 * arch/arm/src/common/stm32/stm32_gpiochip.h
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

#ifndef __ARCH_ARM_SRC_COMMON_STM32_STM32_GPIOCHIP_H
#define __ARCH_ARM_SRC_COMMON_STM32_STM32_GPIOCHIP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/ioexpander/ioexpander.h>

#ifdef CONFIG_STM32_GPIOCHIP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The I/O expander pin ID of a port pin: 16 per port, GPIOA first */

#define STM32_GPIOCHIP_PIN(port, pin) (((port) << 4) | (pin))

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_gpiochip_initialize
 *
 * Description:
 *   Return the on-chip GPIO ports as an I/O expander.  Pin IDs are the
 *   port and pin: PA0 is 0, PA15 is 15, PB0 is 16 (STM32_GPIOCHIP_PIN()).
 *
 ****************************************************************************/

FAR struct ioexpander_dev_s *stm32_gpiochip_initialize(void);

#endif /* CONFIG_STM32_GPIOCHIP */
#endif /* __ARCH_ARM_SRC_COMMON_STM32_STM32_GPIOCHIP_H */
