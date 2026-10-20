/****************************************************************************
 * arch/mips/src/qemu/qemu_serial.c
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

#include <stdint.h>

#include <nuttx/serial/uart_16550.h>

#include "mips_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_16550_UART0_SERIAL_CONSOLE

/* Malta wires a standard byte-spaced 16550 on the ISA I/O window.  The low
 * console path pokes the THR/LSR registers directly so progress characters
 * can be emitted before the upper-half driver is registered.
 */

#  define QEMU_CONSOLE_BASE CONFIG_16550_UART0_BASE
#  define UART_THR_OFFSET        0
#  define UART_LSR_OFFSET        5

#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mips_lowputc
 *
 * Description:
 *   Output one byte on the serial console using a polled write.  Used by the
 *   common low-level output path (mips_lowputs) and by showprogress().
 *
 ****************************************************************************/

void mips_lowputc(char ch)
{
#ifdef CONFIG_16550_UART0_SERIAL_CONSOLE
  volatile uint8_t *base = (volatile uint8_t *)QEMU_CONSOLE_BASE;

  while ((base[UART_LSR_OFFSET] & UART_LSR_THRE) == 0)
    {
    }

  base[UART_THR_OFFSET] = (uint8_t)ch;
#endif
}

/****************************************************************************
 * Name: mips_earlyserialinit
 ****************************************************************************/

#ifdef USE_EARLYSERIALINIT
void mips_earlyserialinit(void)
{
#ifdef CONFIG_16550_UART
  u16550_earlyserialinit();
#endif
}
#endif

/****************************************************************************
 * Name: mips_serialinit
 ****************************************************************************/

#ifdef USE_SERIALDRIVER
void mips_serialinit(void)
{
#ifdef CONFIG_16550_UART
  u16550_serialinit();
#endif
}
#endif
