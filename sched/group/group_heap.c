/****************************************************************************
 * sched/group/group_heap.c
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

#include <nuttx/arch.h>
#include <nuttx/mm/mm.h>

#include "group/group.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: group_heap_initialize
 *
 * Description:
 *   This function initializes the group heap.
 *
 * Input Parameters:
 *   heap      - The heap to initialize.
 *   alignment - The alignment to use for the heap.
 *   heapsize  - The size of the heap.
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int group_heap_initialize(FAR struct mm_heap_s **heap,
                          size_t alignment, size_t heapsize)
{
  /* A heapsize of zero means use the default size, which may itself be
   * zero to share the user heap.  The shared heap must never be
   * uninitialized, see group_heap_uninitialize().
   */

  if (heapsize == 0)
    {
      heapsize = CONFIG_MM_TASK_HEAP_DEFAULT_SIZE;
    }

  if (heapsize == 0)
    {
      *heap = GROUP_HEAP;
      return OK;
    }

  if (alignment == 0)
    {
      alignment = CONFIG_MM_TASK_HEAP_DEFAULT_ALIGN;
    }

  *heap = mm_memalign(GROUP_HEAP, alignment, heapsize);
  if (*heap != NULL)
    {
      /* Initialize the memory manager */

      mm_initialize("Task heap", *heap, heapsize);
    }
  else
    {
      return -ENOMEM;
    }

  return OK;
}

/****************************************************************************
 * Name: group_heap_share
 *
 * Description:
 *   Add a reference to a task heap that another group will share.
 *
 ****************************************************************************/

void group_heap_share(FAR struct mm_heap_s *heap)
{
  if (heap != GROUP_HEAP)
    {
      mm_heap_ref(heap, 1);
    }
}

/****************************************************************************
 * Name: group_heap_release
 *
 * Description:
 *   Drop a reference to a task heap.  Returns true when this was the last
 *   reference and the caller must uninitialize the heap.
 *
 ****************************************************************************/

bool group_heap_release(FAR struct mm_heap_s *heap)
{
  if (heap == GROUP_HEAP)
    {
      return false;
    }

  return mm_heap_ref(heap, -1) == 0;
}

/****************************************************************************
 * Name: group_heap_uninitialize
 *
 * Description:
 *   This function uninitializes the group heap.
 *
 * Input Parameters:
 *   group - The group to uninitialize.
 *
 ****************************************************************************/

void group_heap_uninitialize(FAR struct mm_heap_s *heap)
{
  if (heap != NULL && heap != GROUP_HEAP)
    {
      mm_uninitialize(heap);
      if (mm_heapmember(GROUP_HEAP, heap))
        {
          mm_free(GROUP_HEAP, heap);
        }
    }
}
