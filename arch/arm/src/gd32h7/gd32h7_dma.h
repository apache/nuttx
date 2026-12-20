/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_dma.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_DMA_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_DMA_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "chip.h"
#include "hardware/gd32h7_dma.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Status passed to the callback: the DMA_INT_* flags of the channel */

#define DMA_STATUS_ERROR  (DMA_INT_FEEIF | DMA_INT_SDEIF | DMA_INT_TAEIF)
#define DMA_STATUS_HALF   DMA_INT_HTFIF
#define DMA_STATUS_FULL   DMA_INT_FTFIF

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__

/* An opaque reference to one DMA channel */

typedef void *DMA_HANDLE;

/* Completion callback, called from the interrupt of the channel.  status
 * holds the DMA_INT_* flags of the event: DMA_STATUS_HALF and
 * DMA_STATUS_FULL on progress, any DMA_STATUS_ERROR bit on failure (the
 * channel is then stopped by the hardware or should be stopped).
 */

typedef void (*dma_callback_t)(DMA_HANDLE handle, uint8_t status,
                               void *arg);

/* Transfer description for gd32_dma_setup() */

struct gd32_dma_config_s
{
  uint32_t paddr;   /* Peripheral address (source in memory-to-memory) */
  uint32_t maddr;   /* Memory address */
  uint32_t ndata;   /* Number of peripheral-width items, 1..65535 */
  uint32_t ctl;     /* DMA_CHCTL_* bits: TM, CMEN, PNAGA, MNAGA, PWIDTH,
                     * MWIDTH, PAIF, PRIO, PBURST and MBURST.  The other
                     * bits are ignored */
  uint32_t fctl;    /* DMA_CHFCTL_MDMEN and DMA_CHFCTL_FCCV_*: 0 selects
                     * the single-data (direct) mode */
};

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_dma_channel_alloc
 *
 * Description:
 *   Reserve a free channel of DMA0 or DMA1 and route a DMAMUX request
 *   input to it.
 *
 * Input Parameters:
 *   request - The DMAMUX request input, one of DMAMUX_REQ_*
 *
 * Returned Value:
 *   A channel handle, or NULL if every channel is in use.
 *
 ****************************************************************************/

DMA_HANDLE gd32_dma_channel_alloc(uint8_t request);

/****************************************************************************
 * Name: gd32_dma_channel_free
 *
 * Description:
 *   Stop a channel and give it back.  The handle must not be used again.
 *
 ****************************************************************************/

void gd32_dma_channel_free(DMA_HANDLE handle);

/****************************************************************************
 * Name: gd32_dma_setup
 *
 * Description:
 *   Program a transfer on a stopped channel.
 *
 * Returned Value:
 *   OK on success; -EINVAL if the transfer count is out of range;
 *   -EFAULT if a memory address is not reachable by the DMA.
 *
 ****************************************************************************/

int gd32_dma_setup(DMA_HANDLE handle, const struct gd32_dma_config_s *cfg);

/****************************************************************************
 * Name: gd32_dma_start
 *
 * Description:
 *   Start the transfer programmed by gd32_dma_setup().  The callback runs
 *   at the end of the transfer (in circular mode at the end of every
 *   pass), at half transfer if half is true, and on errors.
 *
 ****************************************************************************/

void gd32_dma_start(DMA_HANDLE handle, dma_callback_t callback, void *arg,
                    bool half);

/****************************************************************************
 * Name: gd32_dma_stop
 *
 * Description:
 *   Stop the transfer and wait until the channel is idle.  The channel
 *   must be set up again before the next start.
 *
 ****************************************************************************/

void gd32_dma_stop(DMA_HANDLE handle);

/****************************************************************************
 * Name: gd32_dma_residual
 *
 * Description:
 *   Number of items that remain to be transferred.
 *
 ****************************************************************************/

size_t gd32_dma_residual(DMA_HANDLE handle);

/****************************************************************************
 * Name: gd32_dma_capable
 *
 * Description:
 *   Tell whether DMA0/DMA1 can reach a memory range: they cannot reach the
 *   ITCM and the DTCM.
 *
 ****************************************************************************/

bool gd32_dma_capable(uintptr_t addr, size_t size);

/****************************************************************************
 * Name: gd32_dma_narrow_read_ok
 *
 * Description:
 *   Tell whether a DMA may read a memory range with 8-bit accesses.  It may
 *   not read the EXMC SDRAM that way: with the read burst of the SDRAM
 *   controller off, an 8-bit read leaves data in the read FIFO of the EXMC
 *   that the next 64-bit burst of the same row returns in place of the
 *   SDRAM data, so a later cache line fill of the CPU reads wrong data (see
 *   "EXMC SDRAM" in the GD32H7 documentation).  Wider reads and all writes
 *   are not affected.
 *
 ****************************************************************************/

bool gd32_dma_narrow_read_ok(uintptr_t addr, size_t size);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_DMA_H */
