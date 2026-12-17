/****************************************************************************
 * binfmt/binfmt_execmodule.c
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

#include <sys/stat.h>
#include <sys/types.h>
#include <stdint.h>
#include <stdlib.h>
#include <sched.h>
#include <nuttx/debug.h>
#include <errno.h>

#include <nuttx/addrenv.h>
#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/sched.h>
#include <nuttx/tls.h>
#include <group/group.h>
#include <sched/sched.h>
#include <task/spawn.h>
#include <nuttx/spawn.h>
#include <nuttx/binfmt/binfmt.h>
#include <nuttx/environ.h>

#include "binfmt.h"

#ifndef CONFIG_BINFMT_DISABLE

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: exec_swap
 *
 * Description:
 *   swap the pid of tasks, and reverse parent-child relationship.
 *
 * Input Parameters:
 *   ptcb  - parent task tcb.
 *   chtcb - child task tcb.
 *
 * Returned Value:
 *   none
 *
 ****************************************************************************/

static void exec_swap(FAR struct tcb_s *ptcb, FAR struct tcb_s *chtcb)
{
  int        pndx;
  int        chndx;
  pid_t      pid;
  irqstate_t flags;
  FAR struct tls_info_s *info;
#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
  FAR struct addrenv_s *oldenv;
#endif
#ifdef CONFIG_SCHED_HAVE_PARENT
#  ifdef CONFIG_SCHED_CHILD_STATUS
  FAR struct child_status_s *child;
#  else
  uint16_t   nchildren;
#  endif
#endif

  DEBUGASSERT(ptcb);
  DEBUGASSERT(chtcb);

  flags = enter_critical_section();

  pndx  = PIDHASH(ptcb->pid);
  chndx = PIDHASH(chtcb->pid);

  DEBUGASSERT(g_pidhash[pndx]);
  DEBUGASSERT(g_pidhash[chndx]);

  /* Exchange g_pidhash index */

  g_pidhash[pndx] = chtcb;
  g_pidhash[chndx] = ptcb;

  /* Exchange pid */

  pid = chtcb->pid;
  chtcb->pid = ptcb->pid;
  ptcb->pid = pid;

  /* Exchange group info. This will reverse parent-child relationship */

  pid = chtcb->group->tg_pid;
  chtcb->group->tg_pid = ptcb->group->tg_pid;
  ptcb->group->tg_pid = pid;

  pid = chtcb->group->tg_ppid;
  chtcb->group->tg_ppid = ptcb->group->tg_ppid;
  ptcb->group->tg_ppid = pid;

#ifdef CONFIG_SCHED_HAVE_PARENT
#  ifdef CONFIG_SCHED_CHILD_STATUS
  child = chtcb->group->tg_children;
  chtcb->group->tg_children = ptcb->group->tg_children;
  ptcb->group->tg_children = child;
#  else
  nchildren = chtcb->group->tg_nchildren;
  chtcb->group->tg_nchildren = ptcb->group->tg_nchildren;
  ptcb->group->tg_nchildren = nchildren;
#  endif
#endif

  /* The caller exits when the new image starts: it is not a child of the
   * new image.  Without a parent, its exit sends no SIGCHLD to the new
   * image and leaves no status that wait() in the new image returns.
   */

  ptcb->group->tg_ppid = INVALID_PROCESS_ID;

#if defined(CONFIG_SCHED_HAVE_PARENT) && !defined(CONFIG_SCHED_CHILD_STATUS)
  if (chtcb->group->tg_nchildren > 0)
    {
      chtcb->group->tg_nchildren--;
    }
#endif

  leave_critical_section(flags);

#if defined(CONFIG_SCHED_HAVE_PARENT) && defined(CONFIG_SCHED_CHILD_STATUS)
  child = group_remove_child(chtcb->group, ptcb->pid);
  group_free_child(child);
#endif

  /* getpid() and gettid() read copies of the pids in TLS.  The address
   * environment of the child is current here, and the TLS of the caller
   * is in its own.
   */

  info = (FAR struct tls_info_s *)chtcb->stack_alloc_ptr;
  info->tl_tid = chtcb->pid;
  chtcb->group->tg_info->ta_pid = chtcb->group->tg_pid;

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
  addrenv_select(ptcb->addrenv_own, &oldenv);
#endif

  info = (FAR struct tls_info_s *)ptcb->stack_alloc_ptr;
  info->tl_tid = ptcb->pid;
  ptcb->group->tg_info->ta_pid = ptcb->group->tg_pid;

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
  addrenv_restore(oldenv);
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: exec_module_init
 *
 * Description:
 *   Create and initialize the task for a module loaded into memory by
 *   load_module(), without activating it.  The caller must either call
 *   nxtask_activate() to start the task or nxtask_uninit() to discard it.
 *
 * Input Parameters:
 *   binp     - Load information populated by load_module().
 *   filename - Path to the module.
 *   argv     - Argument list; may be NULL.
 *   envp     - Environment; may be NULL.
 *   actions  - Spawn file actions; may be NULL.
 *   attr     - Spawn attributes; may be NULL.
 *   spawn    - True to create a separate task, false to replace the
 *              calling task as exec() does.
 *   tcbp     - Receives the initialized TCB on success.
 *
 * Returned Value:
 *   This is a NuttX internal function so it follows the convention that
 *   0 (OK) is returned on success and a negated errno is returned on
 *   failure.
 *
 ****************************************************************************/

int exec_module_init(FAR struct binary_s *binp,
                     FAR const char *filename, FAR char * const *argv,
                     FAR char * const *envp,
                     FAR const posix_spawn_file_actions_t *actions,
                     FAR const posix_spawnattr_t *attr, bool spawn,
                     FAR struct tcb_s **tcbp)
{
  FAR struct tcb_s *tcb;
#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
  FAR struct arch_addrenv_s *addrenv = &binp->addrenv->addrenv;
  FAR void *vheap;
  char name[PATH_MAX];
  posix_spawnattr_t kattr;
#endif
  FAR void *stackaddr = NULL;
#ifdef CONFIG_MM_TASK_HEAP
  size_t heapsize = binp->heapsize;
#else
  size_t heapsize = 0;
#endif
#if defined(CONFIG_BINFMT_LOADABLE) && defined(CONFIG_BUILD_FLAT)
  FAR struct list_node *node;
#endif
  pid_t pid;
  int ret;

  /* Sanity checking */

#ifdef CONFIG_DEBUG_FEATURES
  if (!binp || !binp->entrypt || binp->stacksize <= 0)
    {
      return -EINVAL;
    }
#endif

  binfo("Executing %s\n", filename);

  /* Allocate a TCB for the new task. */

  tcb = kmm_zalloc(sizeof(struct tcb_s));
  if (!tcb)
    {
      return -ENOMEM;
    }

  ret = binfmt_copyargv(&argv, binp->argv, argv);
  if (ret < 0)
    {
      goto errout_with_tcb;
    }

  /* Make a copy of the environment here */

  if (envp == NULL)
    {
      envp = environ;
    }

  ret = binfmt_copyenv(&envp, envp);
  if (ret < 0)
    {
      goto errout_with_args;
    }

  ret = binfmt_copyactions(&actions, actions);
  if (ret < 0)
    {
      goto errout_with_envp;
    }

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
  /* If there is no argument vector, the process name must be copied here */

  if (argv == NULL)
    {
      strlcpy(name, filename, PATH_MAX);
      filename = name;
    }

  /* spawn_execattrs() runs in the address environment of the new task:
   * copy the attributes of the caller.
   */

  if (attr != NULL)
    {
      kattr = *attr;
      attr  = &kattr;
    }

  /* Instantiate the address environment containing the user heap */

  ret = addrenv_select(binp->addrenv, &binp->oldenv);
  if (ret < 0)
    {
      berr("ERROR: addrenv_select() failed: %d\n", ret);
      goto errout_with_actions;
    }

  ret = up_addrenv_vheap(addrenv, &vheap);
  if (ret < 0)
    {
      berr("ERROR: up_addrenv_vheap() failed: %d\n", ret);
      goto errout_with_addrenv;
    }

  binfo("Initialize the user heap (heapsize=%zu)\n",
        up_addrenv_heapsize(addrenv));
  umm_initialize(vheap, up_addrenv_heapsize(addrenv));
#endif

  /* Note that tcb->flags are not modified.  0=normal task */

  /* tcb->flags |= TCB_FLAG_TTYPE_TASK; */

  tcb->flags |= TCB_FLAG_FREE_TCB;

  /* Initialize the task */

#ifndef CONFIG_BUILD_KERNEL
  stackaddr = binp->stackaddr;
#endif

#ifdef CONFIG_ARCH_ADDRENV
  /* Attach the address environment to the new task */

  ret = addrenv_attach(tcb, binp->addrenv);
  if (ret < 0)
    {
      berr("ERROR: addrenv_attach() failed: %d\n", ret);
      goto errout_with_addrenv;
    }

  /* The task has the address environment now: the caller does not drop it */

  binp->addrenv = NULL;
#endif

  if (argv && argv[0])
    {
      ret = nxtask_init_with_heapsize(tcb, argv[0], binp->priority,
                                      stackaddr, binp->stacksize,
                                      binp->entrypt, &argv[1], envp,
                                      actions, heapsize);
    }
  else
    {
      ret = nxtask_init_with_heapsize(tcb, filename, binp->priority,
                                      stackaddr, binp->stacksize,
                                      binp->entrypt, argv, envp, actions,
                                      heapsize);
    }

  if (ret < 0)
    {
      berr("nxtask_init() failed: %d\n", ret);
      goto errout_with_addrenv;
    }

  /* The copied argv and envp can now be released */

  binfmt_freeactions(actions);
  binfmt_freeargv(argv, binp->argv);
  binfmt_freeenv(envp);
  actions = NULL;
  argv    = NULL;
  envp    = NULL;

  /* The task has its arguments: the list of the loader is not needed */

  kmm_free(binp->argv);
  binp->argv = NULL;

#ifdef CONFIG_PIC
  /* Add the D-Space address as the PIC base address.  By convention, this
   * must be the first allocated address space.
   */

  tcb->dspace = binp->picbase;

  /* Re-initialize the task's initial state to account for the new PIC base */

  up_initial_state(tcb);
#endif

#ifdef CONFIG_SCHED_USER_IDENTITY
  /* Apply set-user-ID / set-group-ID credentials for the new image. */

  if ((binp->mode & (S_ISUID | S_ISGID)) != 0)
    {
      FAR struct task_group_s *group = tcb->group;

      if ((binp->mode & S_ISUID) != 0)
        {
          group->tg_euid = binp->uid;
          group->tg_suid = binp->uid;
        }

      if ((binp->mode & S_ISGID) != 0)
        {
          group->tg_egid = binp->gid;
          group->tg_sgid = binp->gid;
        }

      group->tg_flags |= GROUP_FLAG_SECURE_EXEC;
      group->tg_flags &= ~(GROUP_FLAG_FD_BACKTRACE | GROUP_FLAG_DUMPABLE);
#ifndef CONFIG_DISABLE_ENVIRON
      ret = env_sanitize_secure(group->tg_info);
      if (ret < 0)
        {
          berr("ERROR: env_sanitize_secure() failed: %d\n", ret);
          goto errout_with_tcbinit;
        }
#endif
    }
#endif

  if (!spawn)
    {
      exec_swap(this_task(), tcb);
    }

  /* Get the assigned pid before we start the task */

  pid = tcb->pid;

  /* Set the attributes */

  if (attr)
    {
      ret = spawn_execattrs(pid, attr);
      if (ret < 0)
        {
          goto errout_with_tcbinit;
        }
    }

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
  /* Restore the address environment of the caller */

  addrenv_restore(binp->oldenv);
#endif

#ifdef CONFIG_BINFMT_LOADABLE
  tcb->group->tg_bininfo = binp;
#endif

#if defined(CONFIG_BINFMT_LOADABLE) && defined(CONFIG_BUILD_FLAT)
  /* The libraries the program needs belong to its task group, where its
   * own dlopen() finds them.  Only in a flat build: elsewhere the program
   * has another libc, with its own lock and heap.
   */

  while ((node = list_remove_head(&binp->libraries)) != NULL)
    {
      list_add_tail(&tcb->group->tg_info->ta_modules, node);
    }
#endif

#ifdef CONFIG_SCHED_PROCESS_GROUPS
  /* After an exec(), the parent cannot change the process group of the
   * process.
   */

  tcb->group->tg_flags |= GROUP_FLAG_EXECED;
#endif

  *tcbp = tcb;
  return OK;

errout_with_tcbinit:
#ifndef CONFIG_BUILD_KERNEL
  if (binp->stackaddr != NULL)
    {
      tcb->stack_alloc_ptr = NULL;
    }
#endif

  /* nxtask_uninit() releases the TCB and its address environment.  The
   * copied lists are already released.
   */

  nxtask_uninit(tcb);
  tcb = NULL;

errout_with_addrenv:
#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
  addrenv_restore(binp->oldenv);
errout_with_actions:
  binfmt_freeactions(actions);
#endif
errout_with_envp:
  binfmt_freeenv(envp);
errout_with_args:
  binfmt_freeargv(argv, binp->argv);
errout_with_tcb:
  kmm_free(tcb);
  return ret;
}

/****************************************************************************
 * Name: exec_module
 *
 * Description:
 *   Execute a module that has been loaded into memory by load_module().
 *   The new task takes the address environment of the module.  On failure
 *   the caller releases a binp->addrenv that is not NULL.
 *
 * Returned Value:
 *   This is a NuttX internal function so it follows the convention that
 *   0 (OK) is returned on success and a negated errno is returned on
 *   failure.
 *
 ****************************************************************************/

int exec_module(FAR struct binary_s *binp,
                FAR const char *filename, FAR char * const *argv,
                FAR char * const *envp,
                FAR const posix_spawn_file_actions_t *actions,
                FAR const posix_spawnattr_t *attr,
                bool spawn)
{
  FAR struct tcb_s *tcb;
  pid_t pid;
  int ret;

  ret = exec_module_init(binp, filename, argv, envp, actions, attr,
                         spawn, &tcb);
  if (ret < 0)
    {
      return ret;
    }

  /* Get the assigned pid before we start the task */

  pid = tcb->pid;

  /* Then activate the task at the provided priority */

  nxtask_activate(tcb);

  return pid;
}

#endif /* CONFIG_BINFMT_DISABLE */
