/****************************************************************************
 * arch/arm/src/um324xf/um324xf_allocateheap.c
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
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/mm/mm.h>

#include "arm_internal.h"
#include "hardware/um324xf_memorymap.h"
#ifdef CONFIG_UM324XF_PSRAM_HEAP
#  include "um324xf_qspi_psram.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if CONFIG_MM_REGIONS > 1
#  error "CONFIG_MM_REGIONS must be 1 on UM324xF to keep QSPI PSRAM and SRAM2 isolated from g_mmheap"
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_UM324XF_PSRAM_HEAP
extern uint8_t _epsram_noinit[] weak_data;
static FAR struct mm_heap_s *g_psram_heap;
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_allocate_heap
 *
 * Description:
 *   Allocate the primary NuttX heap exclusively inside the 160 KB contiguous
 *   internal general SRAM window (SRAM0 128 KB + SRAM1 32 KB:
 *   0x20000000..0x20027fff).  Streaming SRAM2 (0x20028000..0x2002ffff) and
 *   QSPI PSRAM (0x38180000..0x381fffff) are intentionally excluded so that
 *   task stacks, control-loop state, and general DMA buffers never land in
 *   restricted or high-latency memory.
 *
 ****************************************************************************/

void up_allocate_heap(FAR void **heap_start, size_t *heap_size)
{
  uintptr_t ubase = g_idle_topstack;
  uintptr_t uend  = UM324XF_SRAM_GEN_END;

  DEBUGASSERT(ubase < uend);

#ifdef CONFIG_MM_COLORATION
  memset((FAR void *)ubase, HEAP_COLOR, uend - ubase);
#endif

  *heap_start = (FAR void *)ubase;
  *heap_size  = (size_t)(uend - ubase);
}

#ifdef CONFIG_UM324XF_PSRAM_HEAP

/****************************************************************************
 * Name: um324xf_psram_heap_initialize
 *
 * Description:
 *   Initialize the isolated secondary NuttX heap in the upper 512 KB QSPI
 *   PSRAM data partition (0x38180000..0x381fffff), starting immediately
 *   after any static .psram_data/.psram_bss/.psram_noinit sections.
 *
 ****************************************************************************/

void um324xf_psram_heap_initialize(void)
{
  uintptr_t start;
  uintptr_t end;

  if (g_psram_heap != NULL)
    {
      return;
    }

  if (!um324xf_qspi_psram_ready())
    {
      return;
    }

  start = (uintptr_t)_epsram_noinit;
  if (start < UM324XF_PSRAM_DATA_BASE)
    {
      start = UM324XF_PSRAM_DATA_BASE;
    }

  start = (start + 7u) & ~((uintptr_t)7u);
  end   = UM324XF_PSRAM_DATA_BASE + UM324XF_PSRAM_DATA_SIZE;

  if (start < end)
    {
      g_psram_heap = mm_initialize("psram", (FAR void *)start,
                                   (size_t)(end - start));
    }
}

/****************************************************************************
 * Name: um324xf_psram_get_heap
 ****************************************************************************/

FAR struct mm_heap_s *um324xf_psram_get_heap(void)
{
  return g_psram_heap;
}

/****************************************************************************
 * Name: um324xf_psram_malloc
 ****************************************************************************/

FAR void *um324xf_psram_malloc(size_t size)
{
  if (g_psram_heap == NULL)
    {
      return NULL;
    }

  return mm_malloc(g_psram_heap, size);
}

/****************************************************************************
 * Name: um324xf_psram_zalloc
 ****************************************************************************/

FAR void *um324xf_psram_zalloc(size_t size)
{
  if (g_psram_heap == NULL)
    {
      return NULL;
    }

  return mm_zalloc(g_psram_heap, size);
}

/****************************************************************************
 * Name: um324xf_psram_calloc
 ****************************************************************************/

FAR void *um324xf_psram_calloc(size_t nmemb, size_t size)
{
  if (g_psram_heap == NULL)
    {
      return NULL;
    }

  return mm_calloc(g_psram_heap, nmemb, size);
}

/****************************************************************************
 * Name: um324xf_psram_memalign
 ****************************************************************************/

FAR void *um324xf_psram_memalign(size_t alignment, size_t size)
{
  if (g_psram_heap == NULL)
    {
      return NULL;
    }

  return mm_memalign(g_psram_heap, alignment, size);
}

/****************************************************************************
 * Name: um324xf_psram_free
 ****************************************************************************/

void um324xf_psram_free(FAR void *mem)
{
  if (g_psram_heap != NULL && mem != NULL)
    {
      mm_free(g_psram_heap, mem);
    }
}

/****************************************************************************
 * Name: um324xf_psram_mallinfo
 ****************************************************************************/

struct mallinfo um324xf_psram_mallinfo(void)
{
  struct mallinfo info;

  if (g_psram_heap == NULL)
    {
      memset(&info, 0, sizeof(info));
      return info;
    }

  return mm_mallinfo(g_psram_heap);
}

#endif /* CONFIG_UM324XF_PSRAM_HEAP */
