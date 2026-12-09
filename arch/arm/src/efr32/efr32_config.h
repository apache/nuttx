/****************************************************************************
 * arch/arm/src/efr32/efr32_config.h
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

#ifndef __ARCH_ARM_SRC_EFR32_EFR32_CONFIG_H
#define __ARCH_ARM_SRC_EFR32_EFR32_CONFIG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <arch/chip/chip.h>
#include <arch/board/board.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#undef HAVE_UART_DEVICE
#if defined(CONFIG_EFR32_USART0) || defined(CONFIG_EFR32_EUSART_UART)
#  define HAVE_UART_DEVICE 1
#endif

/* The EUSARTs used as UARTs cannot be the console */

#if defined(CONFIG_UART1_SERIAL_CONSOLE)
#  error "EUSART1 (UART1) cannot be the console, use USART0"
#endif

/* Determine which (if any) console driver to use */

#undef HAVE_SERIAL_CONSOLE
#if defined(CONFIG_USART0_SERIAL_CONSOLE) && defined(CONFIG_EFR32_USART0)
#  define HAVE_SERIAL_CONSOLE 1
#else
#  undef CONFIG_USART0_SERIAL_CONSOLE
#endif

#endif /* __ARCH_ARM_SRC_EFR32_EFR32_CONFIG_H */
