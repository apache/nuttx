/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-start/src/gd32_dma_alloc.c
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

#include <stddef.h>
#include <stdint.h>
#include <errno.h>

#include <nuttx/compiler.h>
#include <nuttx/fs/fat.h>
#include <nuttx/mm/gran.h>

#include "gd32h759i-start.h"

#ifdef CONFIG_FAT_DMAMEMORY

#ifndef CONFIG_GRAN
#  error CONFIG_FAT_DMAMEMORY needs CONFIG_GRAN
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The FAT file system takes one sector buffer for each mounted volume and
 * one for each open file.  The pool holds eight 512-byte sectors, aligned
 * to the 32-byte lines of the data cache, so that the SDIO moves them with
 * its IDMA directly, without its bounce buffer, also with a write-back
 * data cache.  The pool is in .bss, in the AXI SRAM that the IDMA reaches.
 */

#define DMA_POOL_SIZE    (8 * 512)
#define DMA_LOG2_GRANULE 9   /* 512-byte granules: one per sector */
#define DMA_LOG2_ALIGN   5   /* 32-byte alignment: one cache line */

/****************************************************************************
 * Private Data
 ****************************************************************************/

static GRAN_HANDLE g_dma_allocator;
static uint8_t g_dma_pool[DMA_POOL_SIZE] aligned_data(32);

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_dma_alloc_init
 *
 * Description:
 *   Create the pool of DMA-capable sector buffers for the FAT file system.
 *
 ****************************************************************************/

int gd32_dma_alloc_init(void)
{
  g_dma_allocator = gran_initialize(g_dma_pool, sizeof(g_dma_pool),
                                    DMA_LOG2_GRANULE, DMA_LOG2_ALIGN);
  return g_dma_allocator != NULL ? OK : -ENOMEM;
}

/****************************************************************************
 * Name: fat_dma_alloc and fat_dma_free
 *
 * Description:
 *   Allocate and free the sector buffers of the FAT file system
 *   (CONFIG_FAT_DMAMEMORY).
 *
 ****************************************************************************/

void *fat_dma_alloc(size_t size)
{
  return gran_alloc(g_dma_allocator, size);
}

void fat_dma_free(void *memory, size_t size)
{
  gran_free(g_dma_allocator, memory, size);
}

#endif /* CONFIG_FAT_DMAMEMORY */
