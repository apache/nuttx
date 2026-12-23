/****************************************************************************
 * mm/mm_gran/mm_graninit.c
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

#include <assert.h>
#include <errno.h>
#include <limits.h>

#include <nuttx/mm/gran.h>
#include <nuttx/kmalloc.h>

#include "mm_gran/mm_gran.h"

#ifdef CONFIG_GRAN

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gran_initialize
 *
 * Description:
 *   Set up one granule allocator instance.  Allocations will be aligned to
 *   the alignment size (log2align; allocations will be in units of the
 *   granule size (log2gran). Larger granules will give better performance
 *   and less overhead but more losses of memory due to quantization waste.
 *   Additional memory waste can occur from alignment; log2align should be
 *   set to 0 unless you are using the granule allocator to manage DMA
 *   or page-aligned memory and your hardware has specific memory alignment
 *   requirements.
 *
 *   General Usage Summary.  This is an example using the GCC section
 *   attribute to position a DMA heap in memory (logic in the linker script
 *   would assign the section .dmaheap to the DMA memory.
 *
 *   FAR uint32_t g_dmaheap[DMAHEAP_SIZE] locate_data(.dmaheap);
 *
 *   The heap is created by calling gran_initialize().  Here the granule size
 *   is set to 64 bytes (2**6) and the alignment to 16 bytes (2**4):
 *
 *     GRAN_HANDLE handle = gran_initialize(g_dmaheap, DMAHEAP_SIZE, 6, 4);
 *
 *   Then the GRAN_HANDLE can be used to allocate memory:
 *
 *     FAR uint8_t *dma_memory = (FAR uint8_t *)gran_alloc(handle, 47);
 *
 *   The actual memory allocates will be 64 byte (wasting 17 bytes) and
 *   will be aligned at least to (1 << log2align).
 *
 *   NOTE: The current implementation also restricts the maximum allocation
 *   size to 32 granules.  That restriction could be eliminated with some
 *   additional coding effort.
 *
 * Input Parameters:
 *   heapstart - Start of the granule allocation heap
 *   heapsize  - Size of heap in bytes
 *   log2gran  - Log base 2 of the size of one granule.  0->1 byte,
 *               1->2 bytes, 2->4 bytes, 3->8 bytes, etc.
 *   log2align - Log base 2 of required alignment.  0->1 byte,
 *               1->2 bytes, 2->4 bytes, 3->8 bytes, etc.  Note that
 *               log2gran must be greater than or equal to log2align
 *               so that all contiguous granules in memory will meet
 *               the minimum alignment requirement. A value of zero
 *               would mean that no alignment is required.
 *
 * Returned Value:
 *   On success, a non-NULL handle is returned that may be used with other
 *   granule allocator interfaces.
 *
 ****************************************************************************/

GRAN_HANDLE gran_initialize(FAR void *heapstart, size_t heapsize,
                            uint8_t log2gran, uint8_t log2align)
{
  struct gran_config_s config;

  config.start     = heapstart;
  config.size      = heapsize;
  config.log2gran  = log2gran;
  config.log2align = log2align;
  config.tracksize = false;

  return gran_initialize_config(&config);
}

/****************************************************************************
 * Name: gran_initialize_config
 *
 * Description:
 *   Set up one granule allocator instance from a config, see
 *   gran_initialize().
 *
 * Input Parameters:
 *   config - The allocator parameters
 *
 * Returned Value:
 *   On success, a non-NULL handle is returned that may be used with other
 *   granule allocator interfaces.
 *
 ****************************************************************************/

GRAN_HANDLE gran_initialize_config(FAR const struct gran_config_s *config)
{
  FAR void          *heapstart;
  size_t             heapsize;
  uint8_t            log2gran;
  uint8_t            log2align;
  FAR struct gran_s *priv;
  size_t             cbmsize;
  uintptr_t          heapend;
  uintptr_t          alignedstart;
  size_t             mask;
  size_t             alignedsize;
  size_t             ngranules;

  /* Check parameters.  Note the size of a granule is limited to 2**31 bytes
   * and the size of the granule must be greater than or equal to the
   * alignment size.
   */

  if (config == NULL)
    {
      return NULL;
    }

  heapstart = config->start;
  heapsize  = config->size;
  log2gran  = config->log2gran;
  log2align = config->log2align;

  DEBUGASSERT(heapstart && heapsize > 0 &&
              log2gran > 0 && log2gran < 32 &&
              log2gran >= log2align);

  if (heapstart == NULL || heapsize == 0 ||
      log2gran == 0 || log2gran >= 32 ||
      log2gran < log2align)
    {
      return NULL;
    }

  /* Get the aligned start of the heap */

  mask         = ((size_t)1 << log2align) - 1;
  alignedstart = ((uintptr_t)heapstart + mask) & ~mask;
  heapend      = (uintptr_t)heapstart + heapsize;

  if (alignedstart < (uintptr_t)heapstart ||
      heapend < (uintptr_t)heapstart ||
      alignedstart >= heapend)
    {
      return NULL;
    }

  /* Determine the number of granules */

  mask         = ((size_t)1 << log2gran) - 1;
  alignedsize  = (heapend - alignedstart) & ~mask;
  ngranules    = alignedsize >> log2gran;

  /* Reject empty or oversized pools. */

  DEBUGASSERT(ngranules > 0 && ngranules <= UINT_MAX);
  if (ngranules == 0 || ngranules > UINT_MAX)
    {
      return NULL;
    }

  /* Allocate the information structure with a granule table of the
   * correct size.
   */

  cbmsize = config->tracksize ? SIZEOF_GAT(ngranules) * sizeof(uint32_t) : 0;
  priv = kmm_zalloc(SIZEOF_GRAN_S(ngranules) + cbmsize);
  if (priv)
    {
      /* Initialize non-zero elements of the granules heap info structure */

      priv->log2gran  = log2gran;
      priv->log2align = log2align;
      priv->ngranules = ngranules;
      priv->heapstart = alignedstart;

      if (config->tracksize)
        {
          priv->cbm = &priv->gat[SIZEOF_GAT(ngranules)];
        }

      /* Initialize mutual exclusion support */

#ifndef CONFIG_GRAN_INTR
      nxmutex_init(&priv->lock);
#endif
    }

  return (GRAN_HANDLE)priv;
}

#endif /* CONFIG_GRAN */
