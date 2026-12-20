/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_mdma.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_MDMA_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_MDMA_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "chip.h"
#include "hardware/gd32h7_mdma.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Memory-to-memory transfers have no hardware request: the channel is
 * allocated with MDMA_TRIG_SOFTWARE and gd32_mdma_start() issues the
 * software request.  A software request moves what TRIGMOD selects: use
 * MDMA_CHCFG_TRIGMOD_BLOCK for one block and MDMA_CHCFG_TRIGMOD_MBLOCK for
 * several.
 */

#define MDMA_TRIG_SOFTWARE  0xff

/* Status passed to the callback: the MDMA_CHSTAT0_* flags of the event */

#define MDMA_STATUS_ERROR   MDMA_CHSTAT0_ERR    /* Bus, size or address */
#define MDMA_STATUS_DONE    MDMA_CHSTAT0_CHTCF  /* Channel transfer complete */
#define MDMA_STATUS_MBLOCK  MDMA_CHSTAT0_MBTCF  /* Last block complete */
#define MDMA_STATUS_BLOCK   MDMA_CHSTAT0_BTCF   /* One block complete */
#define MDMA_STATUS_BUFFER  MDMA_CHSTAT0_TCF    /* One buffer complete */

/* Data cache and memories **************************************************
 *
 * The MDMA reaches every memory of the chip: the AXI SRAM, the flash, the
 * OSPI windows and the EXMC through its AXI port, SRAM0/1 and the backup
 * SRAM through the AHB matrix, and the ITCM and the DTCM through the AHBS
 * port of the Cortex-M7.  gd32_mdma_setup() selects the TCM port by itself
 * for addresses in the ITCM or in the DTCM; one side of a transfer cannot
 * span a TCM and another memory.  On the TCM port a burst needs a data size
 * of 32 bits or less and an address increment equal to it.  A transfer
 * with both sides on the TCM port (TCM to TCM) stops after the first
 * buffer on the GD32H779, or after none when other channels run, and
 * leaves the MDMA stuck until it is reset: gd32_mdma_setup() refuses it.
 * An access to an EXMC or OSPI window while the clock of that controller
 * is off gets no bus error either: it waits for ever, and from then on no
 * channel of the MDMA completes a transfer until the chip is reset (the
 * MDMA and EXMC resets of the RCU do not get it back).  gd32_mdma_setup()
 * refuses those windows while their clock is off.  A channel that does not
 * stop when it is told to is not handed out again.
 *
 * The MDMA does not see the data cache of the Cortex-M7.  The caller keeps
 * the cache coherent around a transfer:
 *
 * - the AXI SRAM is write-back cacheable (write-through with
 *   CONFIG_ARCH_DCACHE_WRITETHROUGH) and the SDRAM is write-through
 *   cacheable (MPU).  Before gd32_mdma_start(): up_clean_dcache() on the
 *   source and up_flush_dcache() on the destination.  After the end of the
 *   transfer and before reading it: up_invalidate_dcache() on the
 *   destination.  Between the two, the CPU must not write to the cache
 *   lines (32 bytes) that hold the destination: a destination that does
 *   not start and end on a cache line shares its first and last lines with
 *   other data;
 * - SRAM0/1 is mapped non-cacheable by the MPU, and the TCMs are not
 *   cached: no maintenance is needed.
 */

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__

/* An opaque reference to one MDMA channel */

typedef void *MDMA_HANDLE;

/* Callback, called from the MDMA interrupt.  status holds the
 * MDMA_STATUS_* flags of the event.  The transfer is over when
 * MDMA_STATUS_DONE or MDMA_STATUS_ERROR is set: the hardware has then
 * disabled the channel.
 */

typedef void (*mdma_callback_t)(MDMA_HANDLE handle, uint8_t status,
                                void *arg);

/* Transfer description for gd32_mdma_setup() */

struct gd32_mdma_config_s
{
  uint32_t saddr;    /* Source address */
  uint32_t daddr;    /* Destination address */
  uint32_t nbytes;   /* Bytes in a block, 1..65536, a multiple of the
                      * source and of the destination data sizes */
  uint32_t nblocks;  /* Blocks, 1..4096; more than one with
                      * MDMA_CHCFG_TRIGMOD_MBLOCK for a software request */
  int32_t  sgap;     /* Added to the source and to the destination */
  int32_t  dgap;     /* addresses after each block, on top of the
                      * increments of the block: -65535..65535, a multiple
                      * of the data size */
  uint32_t cfg;      /* MDMA_CHCFG_* bits: SIMOD, DIMOD, SWIDTH, DWIDTH,
                      * SIOS, DIOS, SBURST, DBURST, BTLEN, PKEN, PAMOD,
                      * TRIGMOD and BWMOD.  SWREQMOD comes from the
                      * request given to gd32_mdma_channel_alloc() */
  uint32_t ctl0;     /* MDMA_CHCTL0_PRIO_*, BES, HWES and WES */
  uint32_t maddr;    /* Mask address: the MDMA writes mdata there to */
  uint32_t mdata;    /* acknowledge a hardware request, 0 for none */
};

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_mdma_initialize
 *
 * Description:
 *   Enable the MDMA clock, reset every channel and attach the interrupt.
 *   Called by arm_dma_initialize().
 *
 ****************************************************************************/

void gd32_mdma_initialize(void);

/****************************************************************************
 * Name: gd32_mdma_channel_alloc
 *
 * Description:
 *   Reserve a free MDMA channel.  The lowest free channel is taken: for
 *   requests of the same software priority the MDMA serves the lower
 *   channel first.
 *
 * Input Parameters:
 *   trigger - The hardware request (MDMA_TRIG_*), or MDMA_TRIG_SOFTWARE
 *
 * Returned Value:
 *   A channel handle, or NULL if every channel is in use.
 *
 ****************************************************************************/

MDMA_HANDLE gd32_mdma_channel_alloc(uint8_t trigger);

/****************************************************************************
 * Name: gd32_mdma_channel_free
 *
 * Description:
 *   Stop a channel and give it back.  The handle must not be used again.
 *
 ****************************************************************************/

void gd32_mdma_channel_free(MDMA_HANDLE handle);

/****************************************************************************
 * Name: gd32_mdma_setup
 *
 * Description:
 *   Program a transfer on a stopped channel.
 *
 * Returned Value:
 *   OK on success; -EINVAL if a count, a size or a burst is out of range;
 *   -EFAULT if an address range is not reachable by the MDMA; -ENXIO if it
 *   is in an EXMC or OSPI window whose controller has its clock off; -EIO
 *   if the channel did not stop after an earlier transfer.
 *
 ****************************************************************************/

int gd32_mdma_setup(MDMA_HANDLE handle,
                    const struct gd32_mdma_config_s *cfg);

/****************************************************************************
 * Name: gd32_mdma_start
 *
 * Description:
 *   Start the transfer programmed by gd32_mdma_setup().  With
 *   MDMA_TRIG_SOFTWARE this also issues the software request.  The
 *   callback runs at the end of the transfer, on errors and on the events
 *   given in events (MDMA_STATUS_BUFFER, MDMA_STATUS_BLOCK and
 *   MDMA_STATUS_MBLOCK).  These events are flags, not counters: when two
 *   buffers or blocks end before the interrupt is served, the callback
 *   runs once for both.  Each start needs its own gd32_mdma_setup(): the
 *   counters of a finished transfer are zero, and a start without a new
 *   setup would never end.
 *
 ****************************************************************************/

void gd32_mdma_start(MDMA_HANDLE handle, mdma_callback_t callback,
                     void *arg, uint8_t events);

/****************************************************************************
 * Name: gd32_mdma_stop
 *
 * Description:
 *   Stop the transfer and wait until the data in the MDMA FIFO has been
 *   written.  The callback is not called after the return.  The channel
 *   must be set up again before the next start.
 *
 ****************************************************************************/

void gd32_mdma_stop(MDMA_HANDLE handle);

/****************************************************************************
 * Name: gd32_mdma_residual
 *
 * Description:
 *   Number of bytes that remain to be transferred: the rest of the current
 *   block and the blocks that have not started.
 *
 ****************************************************************************/

size_t gd32_mdma_residual(MDMA_HANDLE handle);

/****************************************************************************
 * Name: gd32_mdma_errstat
 *
 * Description:
 *   The MDMA_CHSTAT1_* flags (cause, direction and low address bits) of the
 *   last error of the channel, 0 if none since gd32_mdma_start().
 *
 ****************************************************************************/

uint32_t gd32_mdma_errstat(MDMA_HANDLE handle);

/****************************************************************************
 * Name: gd32_mdma_capable
 *
 * Description:
 *   Tell whether the MDMA can reach a memory range on one of its ports: a
 *   range must lie entirely inside or entirely outside the ITCM and the
 *   DTCM.
 *
 ****************************************************************************/

bool gd32_mdma_capable(uintptr_t addr, size_t size);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_MDMA_H */
