/****************************************************************************
 * arch/mips/src/qemu/qemu_start.c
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

#include <nuttx/init.h>
#include <nuttx/arch.h>

#include "mips_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_DEBUG_FEATURES
#  define showprogress(c) up_putc(c)
#else
#  define showprogress(c)
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: qemu_start
 *
 * Description:
 *   Entered from the assembly startup trampoline with the stack, global
 *   pointer and CP0 state already set up.  Clears .bss and starts NuttX.
 *   QEMU loads the ELF image with .data already in place, so no FLASH-to-RAM
 *   data copy is needed.
 *
 ****************************************************************************/

void qemu_start(void)
{
  uint32_t *dest;

  /* Clear .bss inline to avoid relying on any global before it is zeroed */

  for (dest = (uint32_t *)_sbss; dest < (uint32_t *)_ebss; )
    {
      *dest++ = 0;
    }

  showprogress('A');

#ifdef USE_EARLYSERIALINIT
  mips_earlyserialinit();
#endif

  showprogress('B');

  nx_start();

  /* nx_start() should not return */

  for (; ; );
}
