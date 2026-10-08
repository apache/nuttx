/****************************************************************************
 * mm/kmm_heap/kmm_initialize.c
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
#include <sys/param.h>
#include <nuttx/mm/mm.h>

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* This is the kernel heap */

#undef g_kmmheap
DEFINE_PER_CPU_BSS_BMP(FAR struct mm_heap_s *, g_kmmheap);
#define g_kmmheap this_cpu_var_bmp(g_kmmheap)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: kmm_initialize
 *
 * Description:
 *   Initialize the kernel heap data structures, providing the initial
 *   heap region.
 *
 * Input Parameters:
 *   heap_start - Address of the beginning of the (initial) memory region
 *   heap_size  - The size (in bytes) if the (initial) memory region.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void kmm_initialize(FAR void *heap_start, size_t heap_size)
{
  struct mm_heap_config_s config;
#ifdef CONFIG_MM_POOL_PARAM_KERNEL
  /* Array of mm_pool_config_s, indexed by this_cpu().
   * Each element is wrapped in {}. npools=0 means no pool for that CPU.
   * CPUs beyond the array size pass NULL to skip pool initialization.
   */

  const struct mm_pool_config_s pool_configs[] =
    {
      CONFIG_MM_POOL_PARAM_KERNEL
    };

  unsigned int cpu = this_cpu();
#endif

  memset(&config, 0, sizeof(config));
  config.name  = "Kmem";
  config.start = heap_start;
  config.size  = heap_size;

#ifdef CONFIG_MM_POOL_PARAM_KERNEL
  DEBUGASSERT(cpu < nitems(pool_configs));
  mm_initialize_pool(&config, &pool_configs[cpu], &g_kmmheap);
#else
  mm_initialize_pool(&config, NULL, &g_kmmheap);
#endif

#ifdef CONFIG_MM_HEAP_FORBID
  /* Apply the configured initial forbid mask to the kernel heap. Heaps are
   * created in the "allow all" state, so the MM_HEAP_FORBID_INIT_* default
   * only takes effect on the system heaps that opt in here.
   */

  mm_heap_forbid(g_kmmheap, MM_FORBID_INIT);
#endif
}
