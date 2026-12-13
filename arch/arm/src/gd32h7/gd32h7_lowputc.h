/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_lowputc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_LOWPUTC_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_LOWPUTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include "gd32h7_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The DE pin of a port in RS485 mode while the USART does not drive it
 * (before the port is opened and after it is closed): a GPIO output at the
 * level that keeps the transceiver driver off.  The pull-down of the pin is
 * not enough: the pull-up on DE of the common MAX485 modules wins over it
 * and the transceiver drives the bus.
 */

#define GD32_DE_IDLE(pin, pol) \
  (((pin) & (GPIO_CFG_PORT_MASK | GPIO_CFG_PIN_MASK)) | \
   GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PP | GPIO_CFG_SPEED_12MHZ | \
   ((pol) ? GPIO_CFG_OUTPUT_RESET : GPIO_CFG_OUTPUT_SET))

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_lowsetup
 *
 * Description:
 *   Configure the pins of the enabled U(S)ARTs and set up the console, so
 *   that arm_lowputc() works before the serial driver starts.
 *
 ****************************************************************************/

void gd32h7_lowsetup(void);

/****************************************************************************
 * Name: gd32h7_usart_configure
 *
 * Description:
 *   Configure a U(S)ART for 8N1 at the given baud rate, oversampling by 16,
 *   and enable it with the transmitter and the receiver.
 *
 ****************************************************************************/

void gd32h7_usart_configure(uintptr_t base, uint32_t clock, uint32_t baud);

#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_LOWPUTC_H */
