/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_allocateheap.c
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

#include <sys/types.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>

#include <nuttx/debug.h>
#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/kmalloc.h>
#include <arch/board/board.h>

#include "chip.h"
#include "arm_internal.h"
#include "hardware/gd32h7_memorymap.h"
#ifdef CONFIG_GD32H7_GD32H73X_75X
#  include "hardware/gd32h7_fmc.h"
#endif
#include "gd32h7_exmc.h"
#ifdef CONFIG_GD32H7_TLI
#  include "gd32h7_tli.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Heap regions:
 *
 *   1. AXI SRAM, from the end of .bss and the idle stack (g_idle_topstack)
 *      to the end of the AXI SRAM.  Every DMA master reaches it.  With
 *      CONFIG_GD32H7_TLI_FB_AXISRAM it ends where the framebuffer starts.
 *   2. SRAM0 and SRAM1 (CONFIG_GD32H7_SRAM01_HEAP).  Non-cacheable (see
 *      gd32h7_mpuinit.c); all DMA masters but the TLI and SDIO0 reach it.
 *   3. DTCM (CONFIG_GD32H7_DTCM_HEAP).  Only the CPU and the MDMA reach it.
 *   4. External SDRAM (CONFIG_GD32H7_SDRAM_HEAP).  Write-through cached.
 *      With CONFIG_GD32H7_TLI_FB_SDRAM it ends where the framebuffer
 *      starts.
 *   5. External SDRAM of the EXMC device 1 (CONFIG_GD32H7_SDRAM1_HEAP).
 *      Write-through cached.
 */

#ifdef CONFIG_BUILD_PROTECTED
#  error "The protected build is not supported on the GD32H7 yet"
#endif

#ifdef CONFIG_GD32H7_SRAM01_HEAP
#  define SRAM01_REGION 1
#else
#  define SRAM01_REGION 0
#endif

#ifdef CONFIG_GD32H7_DTCM_HEAP
#  define DTCM_REGION   1
#else
#  define DTCM_REGION   0
#endif

#ifdef CONFIG_GD32H7_SDRAM_HEAP
#  define SDRAM_REGION  1
#else
#  define SDRAM_REGION  0
#endif

#ifdef CONFIG_GD32H7_SDRAM1_HEAP
#  define SDRAM1_REGION 1
#else
#  define SDRAM1_REGION 0
#endif

#define HEAP_NREGIONS   (1 + SRAM01_REGION + DTCM_REGION + SDRAM_REGION + \
                         SDRAM1_REGION)

#if CONFIG_MM_REGIONS < HEAP_NREGIONS
#  error "CONFIG_MM_REGIONS too small for the selected heap regions"
#elif CONFIG_MM_REGIONS > HEAP_NREGIONS
#  warning "CONFIG_MM_REGIONS larger than the number of heap regions"
#endif

#ifdef CONFIG_GD32H7_TLI_FB_SDRAM
#  define SDRAM_HEAP_SIZE (CONFIG_GD32H7_TLI_FBBASE - GD32H7_SDRAM0_BASE)
#else
#  define SDRAM_HEAP_SIZE BOARD_SDRAM_SIZE
#endif

#ifdef CONFIG_HEAP_COLORATION
#  define up_heap_color(start, size) memset(start, HEAP_COLOR, size)
#else
#  define up_heap_color(start, size)
#endif

/* The TLI reads the frames in bursts: start them on a cache line */

#define TLI_FB_ALIGN 32

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_GD32H7_TLI_FB_AXISRAM
static uintptr_t g_tli_fb;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_GD32H7_GD32H73X_75X
/****************************************************************************
 * Name: gd32h7_shrram_size
 *
 * Description:
 *   Decode an ITCM_SZ_SHRRAM or DTCM_SZ_SHRRAM option bit field (user
 *   manual, FMC_OBSTAT1_EFT): 0 is 0 KB, 7 to 10 are 64 to 512 KB.
 *
 ****************************************************************************/

static size_t gd32h7_shrram_size(uint32_t code)
{
  if (code >= 7 && code <= 10)
    {
      return (size_t)(64 * 1024) << (code - 7);
    }

  return 0;
}
#endif

/****************************************************************************
 * Name: gd32h7_axisram_size / gd32h7_dtcm_size
 *
 * Description:
 *   Size of the AXI SRAM and of the DTCM.  On the GD32H73x/75x 512 KB of
 *   RAM are shared by the ITCM, the DTCM and the AXI SRAM, split by option
 *   bits.  The split in effect is read from FMC_OBSTAT1_EFT, so the heap
 *   never covers RAM that is not there.  A difference with the Kconfig
 *   choice (used by the linker script) is reported.
 *
 ****************************************************************************/

static size_t gd32h7_axisram_size(void)
{
#ifdef CONFIG_GD32H7_GD32H73X_75X
  uint32_t regval = getreg32(GD32H7_FMC_OBSTAT1_EFT);
  size_t itcm;
  size_t dtcm;

  itcm = gd32h7_shrram_size((regval & FMC_OBSTAT1_EFT_ITCM_SZ_SHRRAM_MASK)
                            >> FMC_OBSTAT1_EFT_ITCM_SZ_SHRRAM_SHIFT);
  dtcm = gd32h7_shrram_size((regval & FMC_OBSTAT1_EFT_DTCM_SZ_SHRRAM_MASK)
                            >> FMC_OBSTAT1_EFT_DTCM_SZ_SHRRAM_SHIFT);

  if (itcm != GD32H7_ITCM_SIZE || dtcm != GD32H7_DTCM_SIZE)
    {
      mwarn("WARNING: option bytes give ITCM %zu KB DTCM %zu KB, "
            "the configuration %u KB and %u KB\n",
            itcm / 1024, dtcm / 1024,
            GD32H7_ITCM_SIZE / 1024, GD32H7_DTCM_SIZE / 1024);
    }

  if (itcm + dtcm >= GD32H7_SHRRAM_SIZE)
    {
      return GD32H7_AXISRAM_FIXED_SIZE;
    }

  return GD32H7_AXISRAM_FIXED_SIZE + GD32H7_SHRRAM_SIZE - itcm - dtcm;
#else
  return GD32H7_AXISRAM_SIZE;
#endif
}

#ifdef CONFIG_GD32H7_DTCM_HEAP
static size_t gd32h7_dtcm_size(void)
{
#ifdef CONFIG_GD32H7_GD32H73X_75X
  uint32_t regval = getreg32(GD32H7_FMC_OBSTAT1_EFT);
  size_t dtcm;

  dtcm = gd32h7_shrram_size((regval & FMC_OBSTAT1_EFT_DTCM_SZ_SHRRAM_MASK)
                            >> FMC_OBSTAT1_EFT_DTCM_SZ_SHRRAM_SHIFT);

  return dtcm < GD32H7_DTCM_SIZE ? dtcm : GD32H7_DTCM_SIZE;
#else
  return GD32H7_DTCM_SIZE;
#endif
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_allocate_heap
 *
 * Description:
 *   This function will be called to dynamically set aside the heap region.
 *   The heap is the AXI SRAM from g_idle_topstack to its end, or to the
 *   framebuffer of the TLI if it is there.
 *
 ****************************************************************************/

void up_allocate_heap(void **heap_start, size_t *heap_size)
{
  uintptr_t end = GD32H7_AXISRAM_BASE + gd32h7_axisram_size();

  DEBUGASSERT(g_idle_topstack < end);

#ifdef CONFIG_GD32H7_TLI_FB_AXISRAM
  /* Without room for the framebuffer the heap keeps the memory and
   * gd32_tli_initialize() fails.
   */

  if (end - g_idle_topstack > GD32_TLI_FBSIZE + TLI_FB_ALIGN)
    {
      g_tli_fb = (end - GD32_TLI_FBSIZE) & ~(TLI_FB_ALIGN - 1);
      end      = g_tli_fb;
    }
#endif

  board_autoled_on(LED_HEAPALLOCATE);
  *heap_start = (void *)g_idle_topstack;
  *heap_size  = end - g_idle_topstack;

  up_heap_color(*heap_start, *heap_size);
}

/****************************************************************************
 * Name: gd32_tli_axisram_fb
 *
 * Description:
 *   Return the address of the framebuffer that up_allocate_heap() reserved
 *   at the end of the AXI SRAM; zero if it did not fit.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_TLI_FB_AXISRAM
uintptr_t gd32_tli_axisram_fb(void)
{
  return g_tli_fb;
}
#endif

/****************************************************************************
 * Name: arm_addregion
 *
 * Description:
 *   Add the SRAM0/1, DTCM and SDRAM regions to the heap when selected.
 *
 ****************************************************************************/

#if CONFIG_MM_REGIONS > 1
void arm_addregion(void)
{
#ifdef CONFIG_GD32H7_SRAM01_HEAP
  up_heap_color((void *)GD32H7_SRAM0_BASE,
                GD32H7_SRAM0_SIZE + GD32H7_SRAM1_SIZE);
  kumm_addregion((void *)GD32H7_SRAM0_BASE,
                 GD32H7_SRAM0_SIZE + GD32H7_SRAM1_SIZE);
#endif

#ifdef CONFIG_GD32H7_DTCM_HEAP
  size_t dtcm = gd32h7_dtcm_size();

  if (dtcm > 0)
    {
      up_heap_color((void *)GD32H7_DTCM_BASE, dtcm);
      kumm_addregion((void *)GD32H7_DTCM_BASE, dtcm);
    }
#endif

#ifdef CONFIG_GD32H7_SDRAM_HEAP
  if (gd32h7_sdram_ready())
    {
      up_heap_color((void *)GD32H7_SDRAM0_BASE, SDRAM_HEAP_SIZE);
      kumm_addregion((void *)GD32H7_SDRAM0_BASE, SDRAM_HEAP_SIZE);
    }
  else
    {
      _err("ERROR: The SDRAM does not work, left out of the heap\n");
    }
#endif

#ifdef CONFIG_GD32H7_SDRAM1_HEAP
  if (gd32h7_sdram1_ready())
    {
      up_heap_color((void *)GD32H7_SDRAM1_BASE, BOARD_SDRAM1_SIZE);
      kumm_addregion((void *)GD32H7_SDRAM1_BASE, BOARD_SDRAM1_SIZE);
    }
  else
    {
      _err("ERROR: The SDRAM1 does not work, left out of the heap\n");
    }
#endif
}
#endif
