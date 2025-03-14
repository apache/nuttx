/***************************************************************************
 * arch/arm64/src/fvp-v8r/fvp_serial.c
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
 ***************************************************************************/

/***************************************************************************
 * Included Files
 ***************************************************************************/

#include <nuttx/config.h>
#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <unistd.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/rptun/rptun.h>
#include <nuttx/serial/uart_rpmsg.h>

#include <nuttx/serial/uart_pl011.h>
#include "arm64_internal.h"

#ifdef USE_SERIALDRIVER

/***************************************************************************
 * Public Functions
 ***************************************************************************/

/***************************************************************************
 * Name: arm64_earlyserialinit
 *
 * Description:
 *   see arm64_internal.h
 *
 ***************************************************************************/

void arm64_earlyserialinit(void)
{
  /* Enable the console UART.  The other UARTs will be initialized if and
   * when they are first opened.
   */
#ifdef CONFIG_UART_PL011
  pl011_earlyserialinit();
#endif
}

/***************************************************************************
 * Name: arm64_serialinit
 *
 * Description:
 *   see arm64_internal.h
 *
 ***************************************************************************/

void arm64_serialinit(void)
{
  if (this_cpu() == 0)
    {
      pl011_serialinit();
    }
}

#ifdef CONFIG_RPMSG_UART
void rpmsg_serialinit(void)
{
  switch (this_cpu())
    {
      case 0:
        uart_rpmsg_init("core1", "CORE1", 256, false);
        uart_rpmsg_init("core2", "CORE2", 256, false);
        uart_rpmsg_init("core3", "CORE3", 256, false);
        break;

      case 1:
        uart_rpmsg_init("core0", "CORE1", 256, true);
        break;

      case 2:
        uart_rpmsg_init("core0", "CORE2", 256, true);
        break;

      case 3:
        uart_rpmsg_init("core0", "CORE3", 256, true);
        break;

      default:
        PANIC();
        break;
    }
}
#endif

#endif /* USE_SERIALDRIVER */
