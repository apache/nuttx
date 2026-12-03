/****************************************************************************
 * arch/arm/src/stm32n6/stm32_allocateheap.c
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
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/nuttx.h>
#include <nuttx/userspace.h>

#include "arm_internal.h"
#include "stm32_mpuinit.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The kernel heap follows the user .bss, the user heap takes the rest of
 * the SRAM.  Both start on an MPU region boundary (32 bytes), so that no
 * user region reaches into the kernel heap.
 */

#define KHEAP_BASE  ALIGN_UP((uintptr_t)USERSPACE->us_bssend, 32)
#define UHEAP_BASE  ALIGN_UP(KHEAP_BASE + CONFIG_MM_KERNEL_HEAPSIZE, 32)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm_addregion
 *
 * Description:
 *   The internal AXISRAM is the single region set up by up_allocate_heap().
 *   External memories, such as a PSRAM behind XSPI1, need their controller
 *   and memory device initialized first.  Boards add them to the heap with
 *   kumm_addregion() from their bring-up code, so nothing is added here.
 *
 ****************************************************************************/

#ifdef CONFIG_BUILD_PROTECTED

/****************************************************************************
 * Name: up_allocate_heap
 *
 * Description:
 *   Return the user heap, and give user mode access to it.
 *
 ****************************************************************************/

void up_allocate_heap(void **heap_start, size_t *heap_size)
{
  uintptr_t ubase = UHEAP_BASE;
  size_t    usize = CONFIG_RAM_END - ubase;

  DEBUGASSERT(ubase < CONFIG_RAM_END);

  board_autoled_on(LED_HEAPALLOCATE);

  *heap_start = (void *)ubase;
  *heap_size  = usize;

  stm32_mpu_uheap(ubase, usize);
}

/****************************************************************************
 * Name: up_allocate_kheap
 *
 * Description:
 *   Return the kernel heap, between the user .bss and the user heap.
 *
 ****************************************************************************/

void up_allocate_kheap(void **heap_start, size_t *heap_size)
{
  *heap_start = (void *)KHEAP_BASE;
  *heap_size  = UHEAP_BASE - KHEAP_BASE;
}

#endif /* CONFIG_BUILD_PROTECTED */

/****************************************************************************
 * Name: arm_addregion
 ****************************************************************************/

#if CONFIG_MM_REGIONS > 1
void arm_addregion(void)
{
}
#endif
