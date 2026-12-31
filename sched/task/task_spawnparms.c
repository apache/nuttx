/****************************************************************************
 * sched/task/task_spawnparms.c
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

#include <fcntl.h>
#include <spawn.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <errno.h>

#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/spawn.h>
#include <nuttx/fs/fs.h>

#include "group/group.h"
#include "sched/sched.h"
#include "signal/signal.h"
#include "task/spawn.h"
#include "task/task.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxspawn_close, nxspawn_dup2, and nxspawn_open
 *
 * Description:
 *   Implement individual file actions
 *
 * Input Parameters:
 *   action - describes the action to be performed
 *
 * Returned Value:
 *   posix_spawn() and posix_spawnp() will return zero on success.
 *   Otherwise, an error number will be returned as the function return
 *   value to indicate the error.
 *
 ****************************************************************************/

static inline void
nxspawn_close(FAR struct tcb_s *tcb,
              FAR struct spawn_close_file_action_s *action)
{
  /* The return value from nx_close() is ignored */

  sinfo("Closing fd=%d\n", action->fd);

  fdlist_close(nxsched_get_fdlist_from_tcb(tcb), action->fd);
}

static inline int nxspawn_dup2(FAR struct tcb_s *tcb,
                               FAR struct spawn_dup2_file_action_s *action)
{
  FAR struct fdlist *list = nxsched_get_fdlist_from_tcb(tcb);
  FAR struct file *filep;
  FAR struct fd *fdp;
  int ret;

  /* Perform the dup */

  sinfo("Dup'ing %d->%d\n", action->fd1, action->fd2);

  if (action->fd1 != action->fd2)
    {
      return fdlist_dup2(list, action->fd1, action->fd2);
    }

  ret = fdlist_get2(list, action->fd1, &filep, &fdp);
  if (ret < 0)
    {
      return ret;
    }

  /* A same-fd dup2 spawn action clears FD_CLOEXEC in the child. */

  fdp->f_cloexec = false;
  file_put(filep);
  return action->fd2;
}

static inline int nxspawn_open(FAR struct tcb_s *tcb,
                               FAR struct spawn_open_file_action_s *action)
{
  FAR struct fdlist *list;
  int ret = OK;
  int fd;

  /* Open the file */

  sinfo("Open'ing path=%s oflags=%04x mode=%04x\n",
        action->path, action->oflags, action->mode);

  list = nxsched_get_fdlist_from_tcb(tcb);
  fdlist_close(list, action->fd);

  fd = fdlist_open(list, action->path, action->oflags, action->mode);
  if (fd < 0)
    {
      ret = fd;
    }
  else if (fd != action->fd)
    {
      ret = fdlist_dup3(list, fd, action->fd,
                        action->oflags & O_CLOEXEC);
      if (ret >= 0)
        {
          ret = OK;
        }

      fdlist_close(list, fd);
    }

  return ret;
}

static inline void nxspawn_close_cloexec(FAR struct tcb_s *tcb)
{
  FAR struct fdlist *list = nxsched_get_fdlist_from_tcb(tcb);
  int count = fdlist_count(list);
  int fd;

  for (fd = 0; fd < count; fd++)
    {
      FAR struct file *filep;
      FAR struct fd *fdp;

      if (fdlist_get2(list, fd, &filep, &fdp) >= 0)
        {
          int cloexec = fdp->f_cloexec;

          file_put(filep);
          if (cloexec)
            {
              fdlist_close(list, fd);
            }
        }
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: spawn_execattrs
 *
 * Description:
 *   Set attributes of the new child task after it has been spawned.
 *
 * Input Parameters:
 *
 *   tcb - The TCB of the new task.
 *   attr - The attributes to use
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  A negated errno value is returned
 *   on failure.
 *
 * Assumptions:
 *   That task has been started but has not yet executed because pre-
 *   emption is disabled.
 *
 ****************************************************************************/

int spawn_execattrs(FAR struct tcb_s *tcb, FAR const posix_spawnattr_t *attr)
{
  struct sched_param param;
  pid_t pid = tcb->pid;
  int ret = OK;

  DEBUGASSERT(attr);

  /* Now set the attributes. */

  /* Firstly, set the signal mask if requested to do so */

#ifndef CONFIG_DISABLE_ALL_SIGNALS
  if ((attr->flags & POSIX_SPAWN_SETSIGMASK) != 0u)
    {
      nxsig_setblocked(tcb, &attr->sigmask);
    }
#endif

#ifdef CONFIG_SCHED_PROCESS_GROUPS
  /* The new task leads a new session and a new process group */

  if ((attr->flags & POSIX_SPAWN_SETSID) != 0u)
    {
      tcb->group->tg_pgid = tcb->group->tg_pid;
      tcb->group->tg_sid  = tcb->group->tg_pid;
    }

  /* Then it joins a process group, as setpgid(pid, pgroup) in the caller */

  if ((attr->flags & POSIX_SPAWN_SETPGROUP) != 0u)
    {
      ret = group_setpgid(pid, attr->pgroup);
      if (ret < 0)
        {
          return ret;
        }
    }
#endif

  /* If we are only setting the priority, then call sched_setparm()
   * to set the priority of the of the new task.
   */

  if ((attr->flags & POSIX_SPAWN_SETSCHEDPARAM) != 0u)
    {
#ifdef CONFIG_SCHED_SPORADIC
      /* Get the current sporadic scheduling parameters.  Those will not be
       * modified.
       */

      ret = nxsched_get_param(pid, &param);
      if (ret == OK)
#endif
        {
#if CONFIG_RR_INTERVAL > 0 || defined(CONFIG_SCHED_SPORADIC)
          /* Get the priority from the attributes */

          param.sched_priority = attr->priority;

          /* If we are setting *both* the priority and the scheduler,
           * then we will call nxsched_set_scheduler() below.
           */

          if ((attr->flags & POSIX_SPAWN_SETSCHEDULER) == 0u)
#endif
            {
              sinfo("Setting priority=%d for pid=%d\n",
                    param.sched_priority, pid);
#ifdef CONFIG_SCHED_SPORADIC
              ret = nxsched_set_param(pid, &param);
#else
              ret = nxsched_set_priority(tcb, attr->priority);
#endif
            }
        }
    }

#if CONFIG_RR_INTERVAL > 0 || defined(CONFIG_SCHED_SPORADIC)
  /* If we are only changing the scheduling policy, then reset
   * the priority to the default value (the same as this thread) in
   * preparation for the nxsched_set_scheduler() call below.
   */

  else if ((attr->flags & POSIX_SPAWN_SETSCHEDULER) != 0u)
    {
      ret = nxsched_get_param(0, &param);
    }

  /* Are we setting the scheduling policy?  If so, use the priority
   * setting determined above.
   */

  if (ret == OK && (attr->flags & POSIX_SPAWN_SETSCHEDULER) != 0u)
    {
      sinfo("Setting policy=%d priority=%d for pid=%d\n",
            attr->policy, param.sched_priority, pid);

#ifdef CONFIG_SCHED_SPORADIC
      /* But take the sporadic scheduler parameters from the attributes */

      param.sched_ss_low_priority        = (int)attr->low_priority;
      param.sched_ss_max_repl            = (int)attr->max_repl;
      param.sched_ss_repl_period.tv_sec  = attr->repl_period.tv_sec;
      param.sched_ss_repl_period.tv_nsec = attr->repl_period.tv_nsec;
      param.sched_ss_init_budget.tv_sec  = attr->budget.tv_sec;
      param.sched_ss_init_budget.tv_nsec = attr->budget.tv_nsec;
#endif
#if CONFIG_RR_INTERVAL > 0 || defined(CONFIG_SCHED_SPORADIC)
      ret = nxsched_set_scheduler(pid, attr->policy, &param);
#else
      /* SCHED_FIFO is the only policy and SCHED_OTHER maps to it, so only
       * the priority can change.
       */

      ret = attr->policy == SCHED_FIFO || attr->policy == SCHED_OTHER ?
            nxsched_set_param(pid, &param) : -EINVAL;
#endif
    }
#endif /* CONFIG_RR_INTERVAL > 0 || defined(CONFIG_SCHED_SPORADIC) */

  return ret;
}

/****************************************************************************
 * Name: spawn_file_actions
 *
 * Description:
 *   Perform Spawn file object that specifies file-related actions
 *
 * Input Parameters:
 *
 *   actions - The spawn file actions
 *
 * Returned Value:
 *   0 (OK) on success; A negated errno value is returned on failure.
 *
 ****************************************************************************/

int spawn_file_actions(FAR struct tcb_s *tcb,
                       FAR const posix_spawn_file_actions_t *actions)
{
  FAR struct spawn_general_file_action_s *entry;
  int ret = OK;

  /* Execute each file action */

  for (entry = (FAR struct spawn_general_file_action_s *)actions;
       entry && ret >= 0;
       entry = entry->flink)
    {
      switch (entry->action)
        {
          case SPAWN_FILE_ACTION_CLOSE:

            /* Ignore return value of nxspawn_close(),
             * Closing an invalid file descriptor will
             * not cause the action fail.
             */

            nxspawn_close(tcb, (FAR void *)entry);
            break;

          case SPAWN_FILE_ACTION_DUP2:
            ret = nxspawn_dup2(tcb, (FAR void *)entry);
            break;

          case SPAWN_FILE_ACTION_OPEN:
            ret = nxspawn_open(tcb, (FAR void *)entry);
            break;

          case SPAWN_FILE_ACTION_NONE:
          default:
            serr("ERROR: Unknown action: %d\n", entry->action);
            ret = -EINVAL;
            break;
        }
    }

  if (ret >= 0)
    {
      nxspawn_close_cloexec(tcb);
    }

  return ret;
}

/****************************************************************************
 * Name: spawn_file_is_duplicateable
 *
 * Description:
 *   Check the input file descriptor is duplicateable from spawn actions
 *
 * Input Parameters:
 *
 *   actions - The spawn file actions
 *   fd      - file descriptor
 *
 * Returned Value:
 *   True is returned if file descriptor is duplicate able
 *
 ****************************************************************************/

bool
spawn_file_is_duplicateable(FAR const posix_spawn_file_actions_t *actions,
                            int fd, bool cloexec)
{
  FAR struct spawn_general_file_action_s *entry;
  FAR struct spawn_close_file_action_s *close;
  FAR struct spawn_open_file_action_s *open;
  FAR struct spawn_dup2_file_action_s *dup2;
  int dup = -1;

  /* check each file action */

  for (entry = (FAR struct spawn_general_file_action_s *)actions;
       entry != NULL && dup < 0;
       entry = entry->flink)
    {
      switch (entry->action)
        {
          case SPAWN_FILE_ACTION_CLOSE:
            close = (FAR struct spawn_close_file_action_s *)entry;
            if (close->fd == fd)
              {
                dup = 0;
              }
            break;

          case SPAWN_FILE_ACTION_DUP2:
            dup2 = (FAR struct spawn_dup2_file_action_s *)entry;
            if (dup2->fd1 == fd)
              {
                dup = 1;
              }
            else if (dup2->fd2 == fd)
              {
                dup = 0;
              }
            break;

          case SPAWN_FILE_ACTION_OPEN:
            open = (FAR struct spawn_open_file_action_s *)entry;
            if (open->fd == fd)
              {
                dup = 0;
              }
            break;

          default:
            break;
        }
    }

  if (dup < 0)
    {
      dup = cloexec ? 0 : 1;
    }

  return dup > 0;
}
