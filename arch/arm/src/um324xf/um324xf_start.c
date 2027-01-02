/****************************************************************************
 * arch/arm/src/um324xf/um324xf_start.c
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
#include <assert.h>
#include <debug.h>

#include <nuttx/init.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "nvic.h"
#include "mpu.h"

#include "um324xf.h"
#ifdef CONFIG_ARM_MPU
#  include "um324xf_mpuinit.h"
#endif
#include "um324xf_start.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Primary general SRAM (160 KB contiguous SRAM0 + SRAM1 at 0x20000000) holds
 * .data, .bss, the IDLE thread stack, and the primary NuttX heap (g_mmheap).
 */

#define HEAP_BASE ((uintptr_t)_ebss + CONFIG_IDLETHREAD_STACKSIZE)

#ifdef CONFIG_DEBUG_FEATURES
#  define showprogress(c) arm_lowputc(c)
#else
#  define showprogress(c)
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

const uintptr_t g_idle_topstack = HEAP_BASE;

/* Optional hybrid linker script section boundaries */

extern uint8_t _ssram2[] weak_data;
extern uint8_t _esram2[] weak_data;
extern const uint8_t _sipsram_data[] weak_data;
extern uint8_t _spsram_data[] weak_data;
extern uint8_t _epsram_data[] weak_data;
extern uint8_t _spsram_bss[] weak_data;
extern uint8_t _epsram_bss[] weak_data;

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_ARM_STACKCHECK
void __start(void) noinstrument_function;
#endif

/****************************************************************************
 * Name: __start
 *
 * Description:
 *   Reset entry point for UM324xF firmware (both standalone eFlash builds
 *   and hybrid eFlash + QSPI PSRAM application builds jumped to at
 *   0x00008000 by the dual-flash bootloader).
 *
 ****************************************************************************/

void __start(void)
{
  const uint32_t *src;
  uint32_t *dest;

#ifdef CONFIG_ARM_STACKCHECK
  /* Set the stack limit register before calling any instrumented function */

  __asm__ volatile("sub r10, sp, %0" : :
                   "r"(CONFIG_IDLETHREAD_STACKSIZE - 64) :);
#endif

  /* Disable MPU before reprogramming memory regions and clocks */

  mpu_early_reset();

  /* Point VTOR at this image's vector table immediately */

  putreg32((uint32_t)_vectors, NVIC_VECTAB);

  /* Configure system clocks (336 MHz PLL0, USB 48 MHz, ICACHE + DCACHE) */

  um324xf_clockconfig();
  arm_fpuconfig();

  /* Zero primary SRAM .bss */

  dest = (uint32_t *)_START_BSS;
  while (dest < (uint32_t *)_END_BSS)
    {
      *dest++ = 0;
    }

  /* Copy initialized .data from read-only load image into primary SRAM */

  src  = (const uint32_t *)_DATA_INIT;
  dest = (uint32_t *)_START_DATA;
  while (dest < (uint32_t *)_END_DATA)
    {
      *dest++ = *src++;
    }

  /* Zero streaming DMA SRAM2 (.sram2) using 32-bit word stores */

  if ((uintptr_t)_ssram2 != 0 && (uintptr_t)_esram2 > (uintptr_t)_ssram2)
    {
      dest = (uint32_t *)_ssram2;
      while (dest < (uint32_t *)_esram2)
        {
          *dest++ = 0;
        }
    }

#ifdef CONFIG_UM324XF_QSPI_PSRAM
  /* Ensure QSPI PSRAM controller is active while preserving cold code
   * already loaded into 0x38000000..0x3817ffff by the bootloader.
   */

  um324xf_qspi_psram_init(true);

  /* Copy opt-in .psram_data into the upper 512 KB PSRAM data partition */

  if ((uintptr_t)_spsram_data != 0 &&
      (uintptr_t)_epsram_data > (uintptr_t)_spsram_data &&
      (uintptr_t)_sipsram_data != 0)
    {
      um324xf_psram_write(_spsram_data, _sipsram_data,
                          (size_t)((uintptr_t)_epsram_data -
                                   (uintptr_t)_spsram_data));
    }

  /* Zero opt-in .psram_bss in the upper 512 KB PSRAM data partition */

  if ((uintptr_t)_spsram_bss != 0 &&
      (uintptr_t)_epsram_bss > (uintptr_t)_spsram_bss)
    {
      dest = (uint32_t *)_spsram_bss;
      while (dest < (uint32_t *)_epsram_bss)
        {
          *dest++ = 0;
        }

      um324xf_qspi_wait_idle();
    }

  /* Flush and enable the 2 KB QSPICACHE for cold-code XIP at 0x00080000 */

  um324xf_qspicache_enable();
#endif

  /* Enable GPIO port clocks and early console UART */

  um324xf_gpioinit();
  um324xf_lowsetup();
  showprogress('A');

#ifdef CONFIG_UM324XF_PSRAM_HEAP
  /* Initialize the isolated secondary PSRAM heap before board drivers run */

  um324xf_psram_heap_initialize();
#endif

#ifdef USE_EARLYSERIALINIT
  arm_earlyserialinit();
#endif
  showprogress('B');

#ifdef CONFIG_ARM_MPU
  /* Lock cold-code PSRAM (0x38000000..0x3817ffff) as Read-Only + XN and
   * mark PSRAM data + SRAM2 as non-executable RW + XN.
   */

  um324xf_mpuinitialize();
#endif
  showprogress('C');

  /* Board-level peripheral pin and power rail initialization */

  um324xf_boardinitialize();
  showprogress('D');
  showprogress('\r');
  showprogress('\n');

  /* Transfer control to NuttX OS kernel */

  nx_start();

  /* Should never reach here */

  while (true)
    {
    }
}
