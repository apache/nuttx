/****************************************************************************
 * arch/arm/src/pp502x/pp502x_cache.c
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

#include <nuttx/cache.h>
#include <nuttx/irq.h>

#include "chip.h"
#include "arm_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PP502X_CACHE_MAX_POLLS  0x100000

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_cache_op
 *
 * Description:
 *   Run one whole-cache operation with interrupts masked.  Does nothing
 *   while the cache is off.  Runs from IRAM, so that no instruction is
 *   fetched through the cache meanwhile.  The controller has no range
 *   operation and no invalidate without a write back, so the public
 *   functions below all run a whole-cache clean or flush.
 *
 ****************************************************************************/

static void __ramfunc__ pp502x_cache_op(uint32_t op)
{
  irqstate_t flags;
  unsigned int polls;

  flags = up_irq_save();
  if ((getreg32(PP502X_CACHE_CTL) & PP502X_CACHE_CTL_ENABLE) != 0)
    {
      putreg32(op, PP502X_CACHE_OPERATION);
      for (polls = 0; polls < PP502X_CACHE_MAX_POLLS; polls++)
        {
          if ((getreg32(PP502X_CACHE_CTL) & PP502X_CACHE_CTL_BUSY) == 0)
            {
              break;
            }
        }

      __asm__ __volatile__("nop\n nop\n nop\n nop\n");
    }

  up_irq_restore(flags);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_cache_init
 *
 * Description:
 *   Copy the RAM functions to IRAM, then turn the CPU cache on: mask and
 *   operation word cleared, init mode, one status word per line cleared,
 *   CPU priority bit, the mask, the init operation, enable and run, and
 *   one read of every line of the first 8 KiB of logical SDRAM, which is
 *   cached; the physical alias is not.
 *
 ****************************************************************************/

void pp502x_cache_init(void)
{
  FAR const uint32_t *src = (FAR const uint32_t *)_framfuncs;
  FAR uint32_t *dest = (FAR uint32_t *)_sramfuncs;
  uintptr_t addr;

  while (dest < (FAR uint32_t *)_eramfuncs)
    {
      *dest++ = *src++;
    }

  putreg32(0, PP502X_CACHE_MASK);
  putreg32(0, PP502X_CACHE_OPERATION);
  putreg32(PP502X_CACHE_CTL_INIT, PP502X_CACHE_CTL);

  for (addr = PP502X_CACHE_STATUS_CPU;
       addr < PP502X_CACHE_STATUS_CPU + PP502X_CACHE_SIZE;
       addr += PP502X_CACHE_LINESIZE)
    {
      putreg32(0, addr);
    }

  putreg32(getreg32(PP502X_CACHE_PRIORITY) | PP502X_CACHE_PRIORITY_CPU,
           PP502X_CACHE_PRIORITY);
  putreg32(PP502X_CACHE_MASK_CACHED, PP502X_CACHE_MASK);
  putreg32(PP502X_CACHE_OP_INIT, PP502X_CACHE_OPERATION);
  putreg32(PP502X_CACHE_CTL_ENABLE | PP502X_CACHE_CTL_RUN |
           PP502X_CACHE_CTL_INIT, PP502X_CACHE_CTL);

  for (addr = PP502X_SDRAM_LOGICAL;
       addr < PP502X_SDRAM_LOGICAL + PP502X_CACHE_SIZE;
       addr += PP502X_CACHE_LINESIZE)
    {
      (void)getreg8(addr);
    }
}

/****************************************************************************
 * Name: up_get_icache_linesize, up_get_dcache_linesize
 ****************************************************************************/

size_t up_get_icache_linesize(void)
{
  return PP502X_CACHE_LINESIZE;
}

size_t up_get_dcache_linesize(void)
{
  return PP502X_CACHE_LINESIZE;
}

/****************************************************************************
 * Name: up_get_icache_size, up_get_dcache_size
 ****************************************************************************/

size_t up_get_icache_size(void)
{
  return PP502X_CACHE_SIZE;
}

size_t up_get_dcache_size(void)
{
  return PP502X_CACHE_SIZE;
}

/****************************************************************************
 * Name: up_invalidate_icache, up_invalidate_icache_all
 ****************************************************************************/

void up_invalidate_icache(uintptr_t start, uintptr_t end)
{
  if (start < end)
    {
      pp502x_cache_op(PP502X_CACHE_OP_FLUSH);
    }
}

void up_invalidate_icache_all(void)
{
  pp502x_cache_op(PP502X_CACHE_OP_FLUSH);
}

/****************************************************************************
 * Name: up_invalidate_dcache, up_invalidate_dcache_all
 ****************************************************************************/

void up_invalidate_dcache(uintptr_t start, uintptr_t end)
{
  if (start < end)
    {
      pp502x_cache_op(PP502X_CACHE_OP_FLUSH);
    }
}

void up_invalidate_dcache_all(void)
{
  pp502x_cache_op(PP502X_CACHE_OP_FLUSH);
}

/****************************************************************************
 * Name: up_clean_dcache, up_clean_dcache_all
 ****************************************************************************/

void up_clean_dcache(uintptr_t start, uintptr_t end)
{
  if (start < end)
    {
      pp502x_cache_op(PP502X_CACHE_OP_CLEAN);
    }
}

void up_clean_dcache_all(void)
{
  pp502x_cache_op(PP502X_CACHE_OP_CLEAN);
}

/****************************************************************************
 * Name: up_flush_dcache, up_flush_dcache_all
 ****************************************************************************/

void up_flush_dcache(uintptr_t start, uintptr_t end)
{
  if (start < end)
    {
      pp502x_cache_op(PP502X_CACHE_OP_FLUSH);
    }
}

void up_flush_dcache_all(void)
{
  pp502x_cache_op(PP502X_CACHE_OP_FLUSH);
}

/****************************************************************************
 * Name: up_coherent_dcache
 ****************************************************************************/

void up_coherent_dcache(uintptr_t addr, size_t len)
{
  if (len > 0)
    {
      pp502x_cache_op(PP502X_CACHE_OP_FLUSH);
    }
}
