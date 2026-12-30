/****************************************************************************
 * sched/group/group_create.c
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

#include <string.h>
#include <sched.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/addrenv.h>
#include <nuttx/arch.h>
#include <nuttx/debug.h>
#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mm/mm.h>
#include <nuttx/semaphore.h>
#include <nuttx/sched.h>

#include "sched/sched.h"
#include "group/group.h"
#include "tls/tls.h"

#ifdef CONFIG_FS_CHROOT
#  include "../../fs/fs_heap.h"
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Shared among kthreads */

static DEFINE_PER_CPU_BSS_BMP(struct task_group_s, g_kthread_group);
#define g_kthread_group this_cpu_var_bmp(g_kthread_group)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: group_inherit_identity
 *
 * Description:
 *   All inherit the user identity from the parent task group.
 *
 * Input Parameters:
 *   group - The new task group.
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The parent of the new task is the task at the head of the assigned task
 *   list for the current CPU.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_USER_IDENTITY
static inline void group_inherit_identity(FAR struct task_group_s *group)
{
  FAR struct tcb_s *rtcb          = this_task();
  FAR struct task_group_s *rgroup = rtcb->group;

  /* Inherit the user identity from the parent task group. */

  DEBUGASSERT(group != NULL);
  group->tg_uid  = rgroup->tg_uid;
  group->tg_gid  = rgroup->tg_gid;
  group->tg_euid = rgroup->tg_euid;
  group->tg_egid = rgroup->tg_egid;
  group->tg_suid = rgroup->tg_suid;
  group->tg_sgid = rgroup->tg_sgid;
#if CONFIG_SCHED_NGROUPS > 0
  group->tg_ngroups = rgroup->tg_ngroups;
  if (rgroup->tg_ngroups > 0)
    {
      memcpy(group->tg_groups, rgroup->tg_groups,
             rgroup->tg_ngroups * sizeof(gid_t));
    }
#endif
}
#else
#  define group_inherit_identity(group)
#endif

#ifdef CONFIG_FS_CHROOT
/****************************************************************************
 * Name: group_inherit_chroot
 *
 * Description:
 *   Inherit the chroot jail from the parent task group.  Kernel threads
 *   share g_kthread_group and must not inherit a user jail.
 *   CONFIG_FS_CHROOT is selected in fs/Kconfig.
 *
 * Input Parameters:
 *   group - The new task group.
 *   ttype - The type of the new thread (TCB_FLAG_TTYPE_* value).
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int group_inherit_chroot(FAR struct task_group_s *group,
                                 uint8_t ttype)
{
  FAR struct tcb_s *rtcb;
  FAR struct task_group_s *rgroup;

  if (ttype == TCB_FLAG_TTYPE_KERNEL)
    {
      return OK;
    }

  rtcb   = this_task();
  rgroup = rtcb->group;

  DEBUGASSERT(group != NULL && rgroup != NULL);

  if (rgroup->tg_root == NULL)
    {
      return OK;
    }

  group->tg_root = fs_heap_strdup(rgroup->tg_root);
  if (group->tg_root == NULL)
    {
      return -ENOMEM;
    }

  return OK;
}
#else
#  define group_inherit_chroot(group, ttype) (0)
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: group_allocate
 *
 * Description:
 *   Create and a new task group structure for the specified TCB. This
 *   function is called as part of the task creation sequence.  The structure
 *   allocated and zeroed, but otherwise uninitialized.  The full creation
 *   of the group of a two step process:  (1) First, this function allocates
 *   group structure early in the task creation sequence in order to provide
 *   a group container, then (2) group_initialize() is called to set up the
 *   group membership.
 *
 * Input Parameters:
 *   tcb      - The tcb in need of the task group.
 *   ttype    - Type of the thread that is the parent of the group
 *   heapsize - heap size to allocate for the group
 *   share    - The heap of the parent, when the group shares it
 *   info     - The task information of the group; NULL to allocate it
 *
 * Returned Value:
 *   0 (OK) on success; a negated errno value on failure.
 *
 * Assumptions:
 *   Called during task creation in a safe context.  No special precautions
 *   are required here.
 *
 ****************************************************************************/

int group_allocate(FAR struct tcb_s *tcb, uint8_t ttype, size_t heapsize,
                   FAR struct mm_heap_s *share,
                   FAR struct task_info_s *info)
{
  FAR struct task_group_s *group;
#ifdef CONFIG_ARCH_ADDRENV
  bool new_addrenv = false;
#endif
  int ret;

  DEBUGASSERT(tcb && !tcb->group);

  ttype &= TCB_FLAG_TTYPE_MASK;

  /* Initialize group pointer and assign to TCB */

  if (ttype == TCB_FLAG_TTYPE_KERNEL)
    {
      group = &g_kthread_group;
      tcb->group = group;
      group->tg_flags |= GROUP_FLAG_KERNEL;
#ifdef CONFIG_MM_TASK_HEAP
      group->tg_heap = KNR_HEAP;
#endif
#ifdef CONFIG_SCHED_CAPABILITIES
      group->tg_caps = PR_CAP_ALL;
#endif
      if (group->tg_info)
        {
          return OK;
        }
    }
  else
    {
      group = kmm_zalloc(sizeof(struct task_group_s));
      if (group != NULL)
        {
          atomic_set(&group->tg_refs, 1);
        }
    }

  if (!group)
    {
      return -ENOMEM;
    }

#ifdef CONFIG_ARCH_ADDRENV
  if (ttype == TCB_FLAG_TTYPE_TASK)
    {
#  if defined(CONFIG_MM_TASK_HEAP) && !defined(CONFIG_BUILD_KERNEL)
      if (share != NULL)
        {
          /* Fork shares the parent heap; lifetime belongs to addrenv */

          group->tg_heap = share;
        }
      else
        {
          if (tcb->addrenv_curr != NULL &&
              tcb->addrenv_curr->addrenv.heap != 0)
            {
              /* Reuse an environment already attached by exec() so its MPU
               * mappings continue to cover the program image.
               */

              group->tg_heap =
                (FAR struct mm_heap_s *)tcb->addrenv_curr->addrenv.heap;
              group->tg_addrenv_own = tcb->addrenv_curr;
            }
          else
            {
              ret = group_heap_initialize(&group->tg_heap,
                                          CONFIG_MM_TASK_HEAP_DEFAULT_ALIGN,
                                          heapsize);
              if (ret < 0)
                {
                  goto errout_with_group;
                }

              group->tg_addrenv_own = addrenv_allocate();
              if (group->tg_addrenv_own == NULL)
                {
                  group_heap_uninitialize(group->tg_heap);
                  group->tg_heap = NULL;
                  ret = -ENOMEM;
                  goto errout_with_group;
                }

              new_addrenv = true;
              tcb->addrenv_curr = group->tg_addrenv_own;
              group->tg_addrenv_own->addrenv.heap =
                (uintptr_t)group->tg_heap;
              group->tg_addrenv_own->addrenv.heapsize =
                group->tg_heap != GROUP_HEAP ?
                mm_malloc_size(GROUP_HEAP, group->tg_heap) : 0;
            }
        }
#  elif defined(CONFIG_MM_TASK_HEAP)
      FAR struct addrenv_s *addrenv;

      addrenv = tcb->addrenv_curr != NULL ?
                tcb->addrenv_curr : this_task()->addrenv_curr;
      if (addrenv == NULL)
        {
          ret = -EINVAL;
          goto errout_with_group;
        }

      ret = up_addrenv_vheap(&addrenv->addrenv,
                             (FAR void **)&group->tg_heap);
      if (ret < 0)
        {
          goto errout_with_group;
        }
#  endif

      if (group->tg_addrenv_own == NULL)
        {
          if (tcb->addrenv_curr != NULL)
            {
              group->tg_addrenv_own = tcb->addrenv_curr;
            }
          else
            {
              group->tg_addrenv_own = addrenv_allocate();
              if (group->tg_addrenv_own == NULL)
                {
                  ret = -ENOMEM;
                  goto errout_with_group;
                }

              new_addrenv = true;
              tcb->addrenv_curr = group->tg_addrenv_own;
            }
        }
    }
#elif defined(CONFIG_MM_TASK_HEAP)
  if (ttype == TCB_FLAG_TTYPE_TASK)
    {
#  if defined(CONFIG_BUILD_KERNEL)
      FAR struct addrenv_s *addrenv;

      addrenv = tcb->addrenv_curr != NULL ?
                tcb->addrenv_curr : this_task()->addrenv_curr;
      if (addrenv == NULL)
        {
          ret = -EINVAL;
          goto errout_with_group;
        }

      ret = up_addrenv_vheap(&addrenv->addrenv,
                             (FAR void **)&group->tg_heap);
      if (ret < 0)
        {
          goto errout_with_group;
        }
#  else
      if (share != NULL)
        {
          /* The child runs in the memory image of the parent: share its
           * heap and release it when the last group using it ends.
           */

          group->tg_heap = share;
          group_heap_share(share);
        }
      else
        {
          ret = group_heap_initialize(&group->tg_heap,
                                      CONFIG_MM_TASK_HEAP_DEFAULT_ALIGN,
                                      heapsize);
          if (ret < 0)
            {
              goto errout_with_group;
            }
        }
#  endif
    }
#endif

#if defined(CONFIG_MM_KERNEL_HEAP)
  /* If this group is being created for a privileged thread, then all
   * elements of the group must be created for privileged access.
   */

  if ((ttype & TCB_FLAG_TTYPE_MASK) == TCB_FLAG_TTYPE_KERNEL)
    {
      group->tg_flags |= GROUP_FLAG_PRIVILEGED;
    }
#endif /* defined(CONFIG_MM_KERNEL_HEAP) */

#ifdef HAVE_GROUP_MEMBERS
  /* Initialize member list of the group */

  sq_init(&group->tg_members);
#endif

#ifdef CONFIG_FS_BACKTRACE_DEFAULT
  /* Enable FD backtrace for the group by default */

  group->tg_flags |= GROUP_FLAG_FD_BACKTRACE;
#endif

  group->tg_flags |= GROUP_FLAG_DUMPABLE;

  /* Attach the group to the TCB */

  tcb->group = group;

  /* Inherit the user identity from the parent task group */

  group_inherit_identity(group);

  ret = group_inherit_chroot(group, ttype);
  if (ret < 0)
    {
      goto errout_with_group;
    }

  /* Inherit the current directory.  Kernel threads share one group, which
   * keeps its own.
   */

  if (ttype != TCB_FLAG_TTYPE_KERNEL)
    {
      ret = fs_cwd_inherit(group);
      if (ret < 0)
        {
          goto errout_with_group;
        }
    }

#ifdef CONFIG_SCHED_CAPABILITIES
  group->tg_caps = this_task()->group != NULL ?
                   this_task()->group->tg_caps : PR_CAP_ALL;
#endif

  /* Inherit the resource limits from the parent task group */

  group_init_rlimit(group, this_task()->group);

  /* Inherit the file mode creation mask.  Kernel threads share one group
   * and keep the mask 0.
   */

  if (ttype != TCB_FLAG_TTYPE_KERNEL && this_task()->group != NULL)
    {
      group->tg_umask = this_task()->group->tg_umask;
    }

  /* Initialize file descriptors for the TCB */

  fdlist_init(&group->tg_fdlist);

  /* Alloc task info for group, unless the caller gives it */

  if (info != NULL)
    {
      group->tg_info = info;
    }
  else
    {
      ret = task_init_info(group);
      if (ret < 0)
        {
          goto errout_with_group;
        }
    }

  nxrmutex_init(&group->tg_mutex);

#ifndef CONFIG_DISABLE_PTHREAD
  /* Initialize the task group join */

  sq_init(&group->tg_joinqueue);
#endif

#if defined(CONFIG_SCHED_WAITPID) && !defined(CONFIG_SCHED_HAVE_PARENT)
  /* Initialize the exit/wait semaphores */

  nxsem_init(&group->tg_exitsem, 0, 0);
#endif

  return OK;

errout_with_group:
  if (group != &g_kthread_group)
    {
      fs_cwd_release(group);
    }

#ifdef CONFIG_FS_CHROOT
  if (group->tg_root != NULL)
    {
      fs_heap_free(group->tg_root);
      group->tg_root = NULL;
    }
#endif

  if (group != &g_kthread_group)
    {
#ifdef CONFIG_ARCH_ADDRENV
      /* Heap lifetime belongs to up_addrenv_destroy() with ARCH_ADDRENV.
       * Drop here only an addrenv allocated by group_allocate() itself;
       * one adopted from tcb->addrenv_curr stays owned by the caller.
       */

      if (new_addrenv && group->tg_addrenv_own != NULL)
        {
          addrenv_drop(group->tg_addrenv_own, false);
          group->tg_addrenv_own = NULL;
          tcb->addrenv_curr = NULL;
        }
#else
#  if defined(CONFIG_MM_TASK_HEAP) && !defined(CONFIG_BUILD_KERNEL)
      if (group->tg_heap != NULL &&
          group_heap_release(group->tg_heap))
        {
          group_heap_uninitialize(group->tg_heap);
        }
#  endif
#endif

      kmm_free(group);
    }

  tcb->group = NULL;
  return ret;
}

/****************************************************************************
 * Name: group_initialize
 *
 * Description:
 *   Add the task as the initial member of the group.  The full creation of
 *   the group of a two step process:  (1) First, this group structure is
 *   allocated by group_allocate() early in the task creation sequence, then
 *   (2) this function  is called to set up the initial group membership.
 *
 * Input Parameters:
 *   tcb - The tcb in need of the task group.
 *
 * Returned Value:
 *   None.
 *
 * Assumptions:
 *   Called during task creation in a safe context.  No special precautions
 *   are required here.
 *
 ****************************************************************************/

void group_initialize(FAR struct tcb_s *tcb)
{
  FAR struct task_group_s *group;
#ifdef CONFIG_SCHED_PROCESS_GROUPS
  FAR struct tcb_s *rtcb;
#endif

  DEBUGASSERT(tcb && tcb->group);
  group = tcb->group;
  spin_lock_init(&group->tg_lock);

  /* Allocate mm_map list if required */

  mm_map_initialize(&group->tg_mm_map,
                    (tcb->flags & TCB_FLAG_TTYPE_KERNEL) != 0);

#ifdef HAVE_GROUP_MEMBERS
  /* Assign the PID of this new task as a member of the group. */

  sq_addlast(&tcb->member, &group->tg_members);
#endif

  /* Save the ID of the main task within the group of threads.  This needed
   * for things like SIGCHLD.  It ID is also saved in the TCB of the main
   * task but is also retained in the group which may persist after the main
   * task has exited.
   */

  if (group != &g_kthread_group)
    {
      group->tg_pid = tcb->pid;
    }

  group->tg_info->ta_pid = group->tg_pid;

#ifdef CONFIG_SCHED_PROCESS_GROUPS
  /* A task that a user task creates gets the process group and the
   * session of that task.  A task that the kernel creates (the init task,
   * a task that a kernel thread starts) is the leader of a new session.
   * The kernel threads share one group with the IDs 0.
   */

  rtcb = this_task();
  if (group != &g_kthread_group && rtcb->group != NULL &&
      (rtcb->flags & TCB_FLAG_TTYPE_MASK) != TCB_FLAG_TTYPE_KERNEL)
    {
      group->tg_pgid = rtcb->group->tg_pgid;
      group->tg_sid  = rtcb->group->tg_sid;
    }
  else
    {
      group->tg_pgid = group->tg_pid;
      group->tg_sid  = group->tg_pid;
    }
#endif
}
