/****************************************************************************
 * mm/umm_heap/umm_globals.c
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

#include <nuttx/mm/mm.h>
#include <nuttx/tls.h>
#include <nuttx/tls_task.h>
#include <nuttx/userspace.h>

#include "umm_heap/umm_heap.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if !defined(CONFIG_BUILD_PROTECTED) || !defined(__KERNEL__)
/* Otherwise, the user heap data structures are in common .bss */

#  undef g_mmheap
DEFINE_PER_CPU_BMP(FAR struct mm_heap_s *, g_mmheap);
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_MM_TASK_HEAP
FAR struct mm_heap_s **umm_getheap(void)
{
  FAR struct task_info_s *info = task_get_info();

  if (info != NULL && info->ta_heap != NULL)
    {
      return &info->ta_heap;
    }

  /* Before the running task owns a heap (early initialization), fall back
   * to the single system heap.
   */

#if defined(CONFIG_BUILD_PROTECTED) && defined(__KERNEL__)
  return &USERSPACE_HEAP;
#else
  return &g_mmheap;
#endif
}
#endif
