/****************************************************************************
 * libs/libc/unistd/lib_fork.c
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
#include <nuttx/tls.h>
#include <nuttx/tls_task.h>

#include <unistd.h>
#include <signal.h>
#include <stdio.h>
#include <sys/wait.h>
#include <errno.h>
#include <nuttx/debug.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_PTHREAD_ATFORK
/****************************************************************************
 * Name:  atfork_prepare
 *
 * Description:
 *    Invoke this method in the parent process before fork starts
 *
 ****************************************************************************/

static int atfork_prepare(void)
{
  FAR struct task_info_s *info = task_get_info();
  FAR struct list_node *list = &info->ta_atfork;
  FAR struct pthread_atfork_s *entry;
  int ret;

  /* POSIX: the prepare handlers are called in the reverse order of
   * registration.  pthread_atfork() adds each entry at the tail.
   */

  ret = nxrmutex_lock(&info->ta_lock);
  if (ret < 0)
    {
      return ret;
    }

  list_for_every_entry_reverse(list, entry,
                               struct pthread_atfork_s, node)
    {
       if (entry->prepare != NULL)
         {
           entry->prepare();
         }
    }

  nxrmutex_unlock(&info->ta_lock);
  return OK;
}

/****************************************************************************
 * Name:  atfork_child
 *
 * Description:
 *    Invoke this method in the child process after fork completes
 *
 ****************************************************************************/

static void atfork_child(void)
{
  FAR struct task_info_s *info = task_get_info();
  FAR struct list_node *list = &info->ta_atfork;
  FAR struct pthread_atfork_s *entry;

  /* The child handlers are called in the order of registration */

  if (nxrmutex_lock(&info->ta_lock) < 0)
    {
      return;
    }

  list_for_every_entry(list, entry,
                       struct pthread_atfork_s, node)
    {
       if (entry->child != NULL)
         {
           entry->child();
         }
    }

  nxrmutex_unlock(&info->ta_lock);
}

/****************************************************************************
 * Name:  atfork_parent
 *
 * Description:
 *    Invoke this method in the parent process after fork completes
 *
 ****************************************************************************/

static void atfork_parent(void)
{
  FAR struct task_info_s *info = task_get_info();
  FAR struct list_node *list = &info->ta_atfork;
  FAR struct pthread_atfork_s *entry;

  /* The parent handlers are called in the order of registration */

  if (nxrmutex_lock(&info->ta_lock) < 0)
    {
      return;
    }

  list_for_every_entry(list, entry,
                       struct pthread_atfork_s, node)
    {
      if (entry->parent != NULL)
        {
          entry->parent();
        }
    }

  nxrmutex_unlock(&info->ta_lock);
}
#endif

#if defined(CONFIG_ARCH_HAVE_FORK) && !defined(CONFIG_DISABLE_ALL_SIGNALS)
/****************************************************************************
 * Name: fork_block_signals
 *
 * Description:
 *   Block every signal of the calling thread and save its mask in oset.
 *   fork() holds the lock of the task information from here until the
 *   lock is free in the parent and in the child.  A signal that is pending
 *   for the child is delivered on its first return to user mode, before
 *   fork() gives the child a free copy of the lock.  The child inherits
 *   the mask, so its handlers wait until then.
 *
 ****************************************************************************/

static void fork_block_signals(FAR sigset_t *oset)
{
  sigset_t set;

  sigfillset(&set);
  sigprocmask(SIG_SETMASK, &set, oset);
}

/****************************************************************************
 * Name: fork_restore_signals
 *
 * Description:
 *   Set the mask that fork_block_signals() saved.  A signal that came in
 *   meanwhile is delivered now.
 *
 ****************************************************************************/

static void fork_restore_signals(FAR const sigset_t *oset)
{
  sigprocmask(SIG_SETMASK, oset, NULL);
}
#elif defined(CONFIG_ARCH_HAVE_FORK)
#  define fork_block_signals(oset)
#  define fork_restore_signals(oset)
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vfork
 *
 * Description:
 *   The vfork() function is equivalent to fork(), except that the behavior
 *   is undefined if the process created by vfork() either modifies any data
 *   other than a variable of type pid_t used to store the return value from
 *   vfork(), or returns from the function in which vfork() was called, or
 *   calls any other function before successfully calling _exit() or one of
 *   the exec family of functions.
 *
 *   The child shares the parent's memory and the parent is suspended until
 *   the child _exit()s or exec()s.  The suspension lives in the kernel, so
 *   vfork() does not depend on CONFIG_SCHED_WAITPID.  Wrapper of the
 *   up_fork() syscall.
 *
 * Returned Value:
 *   Upon successful completion, vfork() returns 0 to the child process and
 *   returns the process ID of the child process to the parent process.
 *   Otherwise, -1 is returned to the parent, no child process is created,
 *   and errno is set to indicate the error.
 *
 ****************************************************************************/

#ifdef CONFIG_ARCH_HAVE_VFORK
pid_t vfork(void)
{
  pid_t pid;

#ifdef CONFIG_PTHREAD_ATFORK
  pid = atfork_prepare();
  if (pid < 0)
    {
      set_errno(-pid);
      return ERROR;
    }
#endif

  pid = up_fork(true);

#ifdef CONFIG_PTHREAD_ATFORK
  if (pid == 0)
    {
      atfork_child();
    }
  else
    {
      atfork_parent();
    }
#endif

  return pid;
}
#endif /* CONFIG_ARCH_HAVE_VFORK */

/****************************************************************************
 * Name: fork
 *
 * Description:
 *   POSIX fork().  The child receives its own copy of the parent's memory,
 *   at the same virtual addresses.  It may modify anything, call anything,
 *   return from the function that called fork(), and it runs concurrently
 *   with the parent.  None of vfork()'s restrictions apply.
 *
 *   Provided only where CONFIG_ARCH_HAVE_FORK is selected; elsewhere fork()
 *   is not declared at all, so calling it is a build error.  Wrapper of the
 *   up_fork() syscall.
 *
 * Returned Value:
 *   Upon successful completion, fork() returns 0 to the child process and
 *   returns the process ID of the child process to the parent process.
 *   Otherwise, -1 is returned to the parent, no child process is created,
 *   and errno is set to indicate the error.
 *
 ****************************************************************************/

#ifdef CONFIG_ARCH_HAVE_FORK
pid_t fork(void)
{
  FAR struct task_info_s *info = task_get_info();
#ifndef CONFIG_DISABLE_ALL_SIGNALS
  sigset_t oset;
#endif
  pid_t pid;
  int held;

#ifdef CONFIG_PTHREAD_ATFORK
  pid = atfork_prepare();
  if (pid < 0)
    {
      set_errno(-pid);
      return ERROR;
    }
#endif

  /* No signal handler runs while the lock below is held, in the parent or
   * in the child.  See fork_block_signals().
   */

  fork_block_signals(&oset);

  /* Hold the lock of the task information during the copy.  Then no other
   * thread changes the environment, the exit functions or the fork
   * handlers while the child gets its copy of them.
   */

  pid = nxrmutex_lock(&info->ta_lock);
  if (pid < 0)
    {
      fork_restore_signals(&oset);
#ifdef CONFIG_PTHREAD_ATFORK
      atfork_parent();
#endif
      set_errno(-pid);
      return ERROR;
    }

  /* Hold the locks of the heap too, for the same reason */

  held = mm_fork_prepare(USR_HEAP);

  pid = up_fork(false);

  if (pid == 0)
    {
      /* The copies of the locks have a holder that is not in the child */

      mm_fork_child(USR_HEAP, held);
      nxrmutex_init(&info->ta_lock);
      fork_restore_signals(&oset);
#ifdef CONFIG_PTHREAD_ATFORK
      atfork_child();
#endif
    }
  else
    {
      mm_fork_parent(USR_HEAP, held);
      nxrmutex_unlock(&info->ta_lock);
      fork_restore_signals(&oset);
#ifdef CONFIG_PTHREAD_ATFORK
      atfork_parent();
#endif
    }

  return pid;
}
#endif /* CONFIG_ARCH_HAVE_FORK */
