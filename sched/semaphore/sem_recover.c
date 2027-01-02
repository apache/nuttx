/****************************************************************************
 * sched/semaphore/sem_recover.c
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
#include <errno.h>

#include <nuttx/addrenv.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/sched.h>
#include <nuttx/mm/kmap.h>

#include "sched/sched.h"
#include "semaphore/semaphore.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsem_recover
 *
 * Description:
 *   This function is called from nxtask_recover() when a task is deleted via
 *   task_delete() or via pthread_cancel().  It current only checks on the
 *   case where a task is waiting for semaphore at the time that is was
 *   killed.
 *
 *   REVISIT:  A more complete implementation would release counts on all
 *   semaphores held by the thread.  That would, however, require some
 *   significant extension to the semaphore data structures because given
 *   only the task, there is not mechanism to traverse all of the semaphores
 *   with counts held by the task.
 *
 * Input Parameters:
 *   tcb - The TCB of the terminated task or thread
 *
 * Returned Value:
 *   None.
 *
 * Assumptions:
 *   This function is called from task deletion logic in a safe context.
 *
 ****************************************************************************/

void nxsem_recover(FAR struct tcb_s *tcb, tstate_t exit_state)
{
  irqstate_t flags;

  /* The task is being deleted.  If it is waiting for a semaphore, then
   * increment the count on the semaphores.  This logic is almost identical
   * to what you see in nxsem_wait_irq() except that no attempt is made to
   * restart the exiting task.
   *
   * NOTE:  In the case that the task is waiting we can assume: (1) That the
   * task state is TSTATE_WAIT_SEM and (2) that the 'waitobj' in the TCB is
   * non-null.  If we get here via pthread_cancel() or via task_delete(),
   * then the task state should be preserved; it will be altered in other
   * cases but in those cases waitobj should be NULL anyway (but we do not
   * enforce that here).
   */

  flags = enter_critical_section();
  if (exit_state == TSTATE_WAIT_SEM)
    {
      FAR sem_t *sem = tcb->waitobj;

      DEBUGASSERT(sem != NULL);

      /* Restore the correct priority of all threads that hold references
       * to this semaphore.
       */

      nxsem_canceled(tcb, sem);

      /* Remove the tcb from the semaphore wait list if it exists there.
       * nxtask_terminate() has already removed it, and a second dq_rem()
       * would empty the list.
       */

      if (dq_inqueue((FAR dq_entry_t *)tcb, SEM_WAITLIST(sem)))
        {
          dq_rem((FAR dq_entry_t *)tcb, SEM_WAITLIST(sem));
        }

      /* And increment the count on the semaphore.  This releases the count
       * that was taken by sem_wait().  This count decremented the semaphore
       * count to negative and caused the thread to be blocked in the first
       * place.
       */

      /* The kind of the wait comes from the TCB (nxsem_wait_irq()) */

      if ((tcb->flags & TCB_FLAG_MUTEX_WAIT) != 0)
        {
          /* Clear the blocking bit, if not blocked any more */

          if (dq_empty(SEM_WAITLIST(sem)))
            {
              atomic_and(NXSEM_MHOLDER(sem), ~NXSEM_MBLOCKING_BIT);
            }
        }
      else
        {
          atomic_add(NXSEM_COUNT(sem), 1);
        }

#ifdef CONFIG_MM_KMAP
      kmm_unmap(sem);
#endif
    }

  /* Release all semaphore holders for the task */

  nxsem_release_all(tcb);
  nxsem_protect_release_all(tcb);

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: nxsem_recover_mholder
 *
 * Description:
 *   Wake the threads that wait for a mutex that a thread held when it
 *   ended.  nxsem_wait_slow() takes such a mutex over only if the TCB of
 *   the holder is gone when the wait starts.  A thread that started to
 *   wait before that gets no unlock.  The woken threads try again and take
 *   the mutex over.
 *
 *   The caller calls this only for a thread with TCB_FLAG_MUTEX_WAITED:
 *   a thread blocked on a mutex while this thread held it.
 *
 * Input Parameters:
 *   tcb - The TCB of the thread that ended.  Its pid is not in g_pidhash
 *         any more.
 *
 * Returned Value:
 *   None.
 *
 * Assumptions:
 *   This can select another address environment (kernel build).
 *
 ****************************************************************************/

void nxsem_recover_mholder(FAR struct tcb_s *tcb)
{
  uint32_t holder = NXSEM_MAKE_MHOLDER(tcb->pid);
#ifdef CONFIG_BUILD_KERNEL
  FAR struct addrenv_s *oldenv = NULL;
  bool selected = false;
#endif
  FAR struct tcb_s *wtcb;
  FAR sem_t *sem;
  irqstate_t flags;
  int i;

  flags = enter_critical_section();

  for (i = 0; i < g_npidhash; i++)
    {
      wtcb = g_pidhash[i];
      if (wtcb == NULL || wtcb->task_state != TSTATE_WAIT_SEM)
        {
          continue;
        }

      sem = wtcb->waitobj;

#ifdef CONFIG_BUILD_KERNEL
      /* A semaphore in user memory has waiters of its process only.  Read
       * it in that address environment: the current one can be another.
       */

      if (up_addrenv_user_vaddr((uintptr_t)sem))
        {
          if (tcb->group == NULL || tcb->group->tg_addrenv_own == NULL ||
              wtcb->group == NULL || wtcb->group->tg_addrenv_own == NULL ||
              wtcb->group->tg_addrenv_own != tcb->group->tg_addrenv_own)
            {
              continue;
            }

          if (!selected)
            {
              addrenv_select(tcb->group->tg_addrenv_own, &oldenv);
              selected = true;
            }
        }
#endif

      if ((atomic_read(NXSEM_MHOLDER(sem)) & ~NXSEM_MBLOCKING_BIT) ==
          holder)
        {
          nxsem_wait_irq(wtcb, EOWNERDEAD);
        }
    }

#ifdef CONFIG_BUILD_KERNEL
  if (selected)
    {
      addrenv_restore(oldenv);
    }
#endif

  leave_critical_section(flags);
}
