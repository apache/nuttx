/****************************************************************************
 * mm/mm_heap/mm_lock.c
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

#include <unistd.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <nuttx/mm/mm.h>

#include "mm_heap/mm.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mm_lock
 *
 * Description:
 *   Take the MM mutex. This may be called from the OS in certain conditions
 *   when it is impossible to wait on a mutex:
 *     1.The idle process performs the memory corruption check.
 *     2.The task/thread free the memory in the exiting process.
 *
 * Input Parameters:
 *   heap  - heap instance want to take mutex
 *
 * Returned Value:
 *   0 if the lock can be taken, otherwise negative errno.
 *
 ****************************************************************************/

int mm_lock(FAR struct mm_heap_s *heap)
{
#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
  /* Check current environment */

  if (up_interrupt_context())
    {
#  ifndef CONFIG_SMP
      /* Check the mutex value, if held by someone, then return false.
       * Or, touch the heap internal data directly.
       */

      return nxmutex_is_locked(&heap->mm_lock) ? -EAGAIN : 0;
#  else
      /* Can't take mutex in SMP interrupt handler */

      return -EAGAIN;
#  endif
    }
#endif

  /* _SCHED_GETTID() returns the task ID of the task at the head of the
   * ready-to-run task list.  mm_lock() may be called during context
   * switches.  There are certain situations during context switching when
   * the OS data structures are in flux and then can't be freed immediately
   * (e.g. the running thread stack).
   *
   * This is handled by _SCHED_GETTID() to return the special value -ESRCH
   * to indicate this special situation.
   */

  if (_SCHED_GETTID() < 0)
    {
      return -ESRCH;
    }
  else
    {
      int ret;

      /* A signal must not make the caller run without the lock.  Not
       * nxmutex_lock(): it retries -ECANCELED, and the end of the process
       * must end the wait for a heap in user memory (see mm_malloc()).
       */

      do
        {
          ret = nxsem_wait(&heap->mm_lock.sem);
        }
      while (ret == -EINTR);

      if (ret >= 0)
        {
          nxmutex_add_backtrace(&heap->mm_lock);
        }

      return ret;
    }
}

/****************************************************************************
 * Name: mm_unlock
 *
 * Description:
 *   Release the MM mutex when it is not longer needed.
 *
 ****************************************************************************/

void mm_unlock(FAR struct mm_heap_s *heap)
{
#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
  if (up_interrupt_context())
    {
      return;
    }
#endif

  DEBUGVERIFY(nxmutex_unlock(&heap->mm_lock));
}

/****************************************************************************
 * Name: mm_lock_irq
 *
 * Description:
 *   Locking by pausing interruption
 *
 ****************************************************************************/

irqstate_t mm_lock_irq(FAR struct mm_heap_s *heap)
{
  UNUSED(heap);
  return up_irq_save();
}

/****************************************************************************
 * Name: mm_unlock_irq
 *
 * Description:
 *   Release the lock by resuming the interrupt
 *
 ****************************************************************************/

void mm_unlock_irq(FAR struct mm_heap_s *heap, irqstate_t state)
{
  UNUSED(heap);
  up_irq_restore(state);
}

#if defined(CONFIG_ARCH_HAVE_FORK) && !defined(CONFIG_MM_UMM_CUSTOMIZE_MANAGER)
/****************************************************************************
 * Name: mm_fork_prepare, mm_fork_parent and mm_fork_child
 *
 * Description:
 *   fork() copies the heap of the parent.  Another thread of the parent can
 *   change the heap at that time: then the child gets a heap that is half
 *   changed, and a lock whose holder is not in the child.  fork() takes the
 *   lock before the copy (mm_fork_prepare()), releases it after the copy
 *   (mm_fork_parent()), and makes the copy of the lock in the child free
 *   (mm_fork_child(), with the address environment of the child selected).
 *
 *   mm_fork_prepare() does not wait.  The caller tries again, or copies the
 *   heap without the lock when a wait would not end.
 *
 * Input Parameters:
 *   heap   - The heap
 *   holder - mm_fork_prepare(): the holder of the lock when the caller
 *            does not get it (-1: no holder any more)
 *
 * Returned Value:
 *   mm_fork_prepare(): true if the caller holds the lock now.
 *
 ****************************************************************************/

bool mm_fork_prepare(FAR struct mm_heap_s *heap, FAR pid_t *holder)
{
  if (nxmutex_trylock(&heap->mm_lock) >= 0)
    {
      return true;
    }

  *holder = nxmutex_get_holder(&heap->mm_lock);
  return false;
}

void mm_fork_parent(FAR struct mm_heap_s *heap)
{
  mm_unlock(heap);
}

void mm_fork_child(FAR struct mm_heap_s *heap)
{
  nxmutex_init(&heap->mm_lock);
}
#endif
