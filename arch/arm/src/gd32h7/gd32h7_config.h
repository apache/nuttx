/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_config.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_CONFIG_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_CONFIG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <arch/chip/chip.h>
#include <arch/board/board.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Is any U(S)ART enabled? */

#undef HAVE_UART_DEVICE
#if defined(CONFIG_GD32H7_USART0) || defined(CONFIG_GD32H7_USART1) || \
    defined(CONFIG_GD32H7_USART2) || defined(CONFIG_GD32H7_UART3) || \
    defined(CONFIG_GD32H7_UART4) || defined(CONFIG_GD32H7_USART5) || \
    defined(CONFIG_GD32H7_UART6) || defined(CONFIG_GD32H7_UART7)
#  define HAVE_UART_DEVICE 1
#endif

/* Which one is the console?  Only an enabled U(S)ART can be the console */

#undef HAVE_SERIAL_CONSOLE
#if defined(CONFIG_USART0_SERIAL_CONSOLE) && defined(CONFIG_GD32H7_USART0)
#  define HAVE_SERIAL_CONSOLE 1
#  define CONSOLE_USART0 1
#elif defined(CONFIG_USART1_SERIAL_CONSOLE) && defined(CONFIG_GD32H7_USART1)
#  define HAVE_SERIAL_CONSOLE 1
#  define CONSOLE_USART1 1
#elif defined(CONFIG_USART2_SERIAL_CONSOLE) && defined(CONFIG_GD32H7_USART2)
#  define HAVE_SERIAL_CONSOLE 1
#  define CONSOLE_USART2 1
#elif defined(CONFIG_UART3_SERIAL_CONSOLE) && defined(CONFIG_GD32H7_UART3)
#  define HAVE_SERIAL_CONSOLE 1
#  define CONSOLE_UART3 1
#elif defined(CONFIG_UART4_SERIAL_CONSOLE) && defined(CONFIG_GD32H7_UART4)
#  define HAVE_SERIAL_CONSOLE 1
#  define CONSOLE_UART4 1
#elif defined(CONFIG_USART5_SERIAL_CONSOLE) && defined(CONFIG_GD32H7_USART5)
#  define HAVE_SERIAL_CONSOLE 1
#  define CONSOLE_USART5 1
#elif defined(CONFIG_UART6_SERIAL_CONSOLE) && defined(CONFIG_GD32H7_UART6)
#  define HAVE_SERIAL_CONSOLE 1
#  define CONSOLE_UART6 1
#elif defined(CONFIG_UART7_SERIAL_CONSOLE) && defined(CONFIG_GD32H7_UART7)
#  define HAVE_SERIAL_CONSOLE 1
#  define CONSOLE_UART7 1
#endif

/* Does any port drive an RS485 transceiver? */

#undef HAVE_RS485
#if defined(CONFIG_USART0_RS485) || defined(CONFIG_USART1_RS485) || \
    defined(CONFIG_USART2_RS485) || defined(CONFIG_UART3_RS485) || \
    defined(CONFIG_UART4_RS485) || defined(CONFIG_USART5_RS485) || \
    defined(CONFIG_UART6_RS485) || defined(CONFIG_UART7_RS485)
#  define HAVE_RS485 1
#endif

/* Does any port move its data by DMA?  The console port never does: it is
 * set up before the DMA.
 */

#undef HAVE_SERIAL_RXDMA
#if defined(CONFIG_USART0_RXDMA) || defined(CONFIG_USART1_RXDMA) || \
    defined(CONFIG_USART2_RXDMA) || defined(CONFIG_UART3_RXDMA) || \
    defined(CONFIG_UART4_RXDMA) || defined(CONFIG_USART5_RXDMA) || \
    defined(CONFIG_UART6_RXDMA) || defined(CONFIG_UART7_RXDMA)
#  define HAVE_SERIAL_RXDMA 1
#endif

#undef HAVE_SERIAL_TXDMA
#if defined(CONFIG_USART0_TXDMA) || defined(CONFIG_USART1_TXDMA) || \
    defined(CONFIG_USART2_TXDMA) || defined(CONFIG_UART3_TXDMA) || \
    defined(CONFIG_UART4_TXDMA) || defined(CONFIG_USART5_TXDMA) || \
    defined(CONFIG_UART6_TXDMA) || defined(CONFIG_UART7_TXDMA)
#  define HAVE_SERIAL_TXDMA 1
#endif

#if (defined(HAVE_SERIAL_RXDMA) || defined(HAVE_SERIAL_TXDMA)) && \
    !defined(CONFIG_GD32H7_DMA)
#  error "U(S)ART DMA needs CONFIG_GD32H7_DMA"
#endif

#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_CONFIG_H */
