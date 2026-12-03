/****************************************************************************
 * arch/risc-v/src/common/riscv_cache.c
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
#include <nuttx/cache.h>

#include <stdint.h>
#include <string.h>
#include <sys/types.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define CBOM_BLOCK_SIZE       CONFIG_ARCH_RV_ZICBOM_BLOCK_SIZE
#define CBOZ_BLOCK_SIZE       CONFIG_ARCH_RV_ZICBOZ_BLOCK_SIZE
#define CBOP_BLOCK_SIZE       CONFIG_ARCH_RV_ZICBOP_BLOCK_SIZE

#define ALIGN_DOWN(a, s)      ((a) & ~(uintptr_t)((s) - 1))
#define ALIGN_UP(a, s)        ALIGN_DOWN((a) + (s) - 1, s)

/* Apply a cache block management instruction to every cache block that
 * overlaps [start, end), then wait for all of them to complete.
 */

#define CBOM_RANGE(start, end, insn)                               \
  do                                                               \
    {                                                              \
      uintptr_t addr;                                              \
                                                                   \
      for (addr = ALIGN_DOWN(start, CBOM_BLOCK_SIZE);              \
           addr < (end); addr += CBOM_BLOCK_SIZE)                  \
        {                                                          \
          __asm__ __volatile__(insn " 0(%0)" : : "r"(addr)         \
                               : "memory");                        \
        }                                                          \
                                                                   \
      __asm__ __volatile__("fence rw, rw" : : : "memory");         \
    }                                                              \
  while (0)

/* Issue a prefetch hint for every cache block that overlaps [start, end).
 * The hints need no fence.
 */

#define CBOP_RANGE(start, end, insn)                               \
  do                                                               \
    {                                                              \
      uintptr_t addr;                                              \
                                                                   \
      for (addr = ALIGN_DOWN(start, CBOP_BLOCK_SIZE);              \
           addr < (end); addr += CBOP_BLOCK_SIZE)                  \
        {                                                          \
          __asm__ __volatile__(insn " 0(%0)" : : "r"(addr));       \
        }                                                          \
    }                                                              \
  while (0)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_ARCH_RV_ISA_ZICBOM

/****************************************************************************
 * Name: up_get_dcache_linesize
 *
 * Description:
 *   Return the cache block size used by the Zicbom instructions.
 *
 ****************************************************************************/

size_t up_get_dcache_linesize(void)
{
  return CBOM_BLOCK_SIZE;
}

/****************************************************************************
 * Name: up_invalidate_dcache
 *
 * Description:
 *   Invalidate the cache blocks that overlap [start, end) with cbo.inval,
 *   so that the next read comes from memory (e.g. after a DMA receive).
 *   Dirty data in these blocks is lost, so the range should be cache
 *   block aligned.
 *
 ****************************************************************************/

void up_invalidate_dcache(uintptr_t start, uintptr_t end)
{
  CBOM_RANGE(start, end, "cbo.inval");
}

/****************************************************************************
 * Name: up_clean_dcache
 *
 * Description:
 *   Write back the cache blocks that overlap [start, end) with cbo.clean
 *   (e.g. before a DMA transmit).  The blocks stay valid.
 *
 ****************************************************************************/

void up_clean_dcache(uintptr_t start, uintptr_t end)
{
  CBOM_RANGE(start, end, "cbo.clean");
}

/****************************************************************************
 * Name: up_flush_dcache
 *
 * Description:
 *   Write back and invalidate the cache blocks that overlap [start, end)
 *   with cbo.flush.
 *
 ****************************************************************************/

void up_flush_dcache(uintptr_t start, uintptr_t end)
{
  CBOM_RANGE(start, end, "cbo.flush");
}

/****************************************************************************
 * Name: up_flush_dcache_all
 *
 * Description:
 *   Zicbom only operates on addresses; it has no operation for the whole
 *   cache.  Do nothing.  This is still provided because the scheduler
 *   (nx_smpstart.c, assert.c) calls it when CONFIG_ARCH_DCACHE is set.
 *
 ****************************************************************************/

void up_flush_dcache_all(void)
{
}

#endif /* CONFIG_ARCH_RV_ISA_ZICBOM */

#ifdef CONFIG_ARCH_RV_ISA_ZICBOZ

/****************************************************************************
 * Name: up_zero_dcache
 *
 * Description:
 *   Zero [start, start + len).  The cache blocks fully inside the range
 *   are zeroed with cbo.zero, the partial blocks at both ends with
 *   memset().
 *
 ****************************************************************************/

void up_zero_dcache(uintptr_t start, size_t len)
{
  uintptr_t end = start + len;
  uintptr_t head = ALIGN_UP(start, CBOZ_BLOCK_SIZE);
  uintptr_t tail = ALIGN_DOWN(end, CBOZ_BLOCK_SIZE);

  if (head >= tail)
    {
      memset((FAR void *)start, 0, len);
      return;
    }

  memset((FAR void *)start, 0, head - start);

  for (; head < tail; head += CBOZ_BLOCK_SIZE)
    {
      __asm__ __volatile__("cbo.zero 0(%0)" : : "r"(head) : "memory");
    }

  memset((FAR void *)tail, 0, end - tail);
}

#endif /* CONFIG_ARCH_RV_ISA_ZICBOZ */

#ifdef CONFIG_ARCH_RV_ISA_ZICBOP

/****************************************************************************
 * Name: up_dcache_prefetch_read
 *
 * Description:
 *   Issue prefetch.r for the cache blocks that overlap [start, end).
 *
 ****************************************************************************/

void up_dcache_prefetch_read(uintptr_t start, uintptr_t end)
{
  CBOP_RANGE(start, end, "prefetch.r");
}

/****************************************************************************
 * Name: up_dcache_prefetch_write
 *
 * Description:
 *   Issue prefetch.w for the cache blocks that overlap [start, end).
 *
 ****************************************************************************/

void up_dcache_prefetch_write(uintptr_t start, uintptr_t end)
{
  CBOP_RANGE(start, end, "prefetch.w");
}

/****************************************************************************
 * Name: up_icache_prefetch
 *
 * Description:
 *   Issue prefetch.i for the cache blocks that overlap [start, end).
 *
 ****************************************************************************/

void up_icache_prefetch(uintptr_t start, uintptr_t end)
{
  CBOP_RANGE(start, end, "prefetch.i");
}

#endif /* CONFIG_ARCH_RV_ISA_ZICBOP */
