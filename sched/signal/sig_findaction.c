/****************************************************************************
 * sched/signal/sig_findaction.c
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

#include <nuttx/sched.h>
#include <nuttx/spinlock.h>

#include "signal/signal.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsig_find_action_locked
 *
 * Description:
 *   Search group->tg_sigactionq for signo while holding group->tg_lock.
 *
 ****************************************************************************/

FAR sigactq_t *nxsig_find_action_locked(FAR struct task_group_s *group,
                                        int signo)
{
  FAR sigactq_t *sigact = NULL;

  /* Verify the caller's sanity */

  if (group != NULL)
    {
      /* Search the list for a sigaction on this signal */

      for (sigact = (FAR sigactq_t *)group->tg_sigactionq.head;
           sigact != NULL && sigact->signo != signo;
           sigact = sigact->flink)
        {
        }
    }

  return sigact;
}

/****************************************************************************
 * Name: nxsig_find_action
 *
 * Description:
 *   Search group->tg_sigactionq for signo.
 *
 ****************************************************************************/

FAR sigactq_t *nxsig_find_action(FAR struct task_group_s *group, int signo)
{
  FAR sigactq_t *sigact = NULL;
  irqstate_t flags;

  /* Verify the caller's sanity */

  if (group != NULL)
    {
      flags = spin_lock_irqsave(&group->tg_lock);
      sigact = nxsig_find_action_locked(group, signo);
      spin_unlock_irqrestore(&group->tg_lock, flags);
    }

  return sigact;
}
