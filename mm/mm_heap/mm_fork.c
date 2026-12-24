/****************************************************************************
 * mm/mm_heap/mm_fork.c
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
#include <stdbool.h>

#include <nuttx/mm/mm.h>
#include <nuttx/mutex.h>

#include "mm_heap/mm.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mm_fork_restore
 *
 * Description:
 *   The holder of a copied lock is a thread of the parent.  Make the copy
 *   free, or give it to the caller with the same count if it held the lock
 *   before fork().  The count can be 0: a signal handler can interrupt
 *   nxrmutex_lock() after the change of the holder.
 *
 ****************************************************************************/

static void mm_fork_restore(FAR rmutex_t *lock, bool held)
{
  unsigned int count = lock->count;

  nxrmutex_init(lock);
  if (held)
    {
      nxrmutex_restorelock(lock, 1);
      lock->count = count;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mm_fork_prepare
 *
 * Description:
 *   fork() copies the heap.  Take the two locks of the heap before that, in
 *   the order of mm_sbrk(): then no other thread changes the heap or its
 *   break during the copy.
 *
 *   A caller can hold the locks already (a signal handler that interrupted
 *   malloc() calls fork()).  A caller that holds mm_lock does not wait for
 *   mm_brklock, because the thread in mm_sbrk() can wait for mm_lock.
 *
 * Input Parameters:
 *   heap - The heap
 *
 * Returned Value:
 *   The locks that the caller held before, for the functions below: a set
 *   of MM_FORK_HEAP and MM_FORK_BRK.
 *
 ****************************************************************************/

int mm_fork_prepare(FAR struct mm_heap_s *heap)
{
  int held = 0;

  if (nxrmutex_is_hold(&heap->mm_brklock))
    {
      held |= MM_FORK_BRK;
    }

  if (nxrmutex_is_hold(&heap->mm_lock))
    {
      return held | MM_FORK_HEAP;
    }

  if ((held & MM_FORK_BRK) == 0)
    {
      DEBUGVERIFY(nxrmutex_lock(&heap->mm_brklock));
    }

  DEBUGVERIFY(nxrmutex_lock(&heap->mm_lock));
  return held;
}

/****************************************************************************
 * Name: mm_fork_parent
 *
 * Description:
 *   Release the locks that mm_fork_prepare() took.
 *
 * Input Parameters:
 *   heap - The heap
 *   held - The value that mm_fork_prepare() returned
 *
 ****************************************************************************/

void mm_fork_parent(FAR struct mm_heap_s *heap, int held)
{
  if ((held & MM_FORK_HEAP) == 0)
    {
      DEBUGVERIFY(nxrmutex_unlock(&heap->mm_lock));
      if ((held & MM_FORK_BRK) == 0)
        {
          DEBUGVERIFY(nxrmutex_unlock(&heap->mm_brklock));
        }
    }
}

/****************************************************************************
 * Name: mm_fork_child
 *
 * Description:
 *   Correct the copies of the locks.  The child calls this before it uses
 *   the heap.
 *
 * Input Parameters:
 *   heap - The heap
 *   held - The value that mm_fork_prepare() returned
 *
 ****************************************************************************/

void mm_fork_child(FAR struct mm_heap_s *heap, int held)
{
  mm_fork_restore(&heap->mm_brklock, (held & MM_FORK_BRK) != 0);
  mm_fork_restore(&heap->mm_lock, (held & MM_FORK_HEAP) != 0);
}
