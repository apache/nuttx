/****************************************************************************
 * fs/vfs/fs_open.c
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

#include <sys/types.h>
#include <sys/stat.h>
#include <stdbool.h>
#include <fcntl.h>
#include <sched.h>
#include <errno.h>
#include <assert.h>
#include <stdarg.h>

#include <nuttx/sched.h>
#include <nuttx/cancelpt.h>
#include <nuttx/fs/fs.h>

#include "sched/sched.h"
#include "inode/inode.h"
#include "driver/driver.h"
#include "vfs.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: file_checkdir
 *
 * Description:
 *   Check that the path of an open with O_DIRECTORY is a directory, without
 *   opening the directory.
 *
 * Input Parameters:
 *   inode - The inode of the path, or of its mount point
 *   desc  - The result of the search for the path
 *
 * Returned Value:
 *   Zero (OK) if the path is a directory, -ENOTDIR if it is not, -ELOOP if
 *   it is a symbolic link that O_NOFOLLOW does not follow, or the negated
 *   errno value of the stat method of the file system.
 *
 ****************************************************************************/

static int file_checkdir(FAR struct inode *inode,
                         FAR const struct inode_search_s *desc)
{
#ifndef CONFIG_DISABLE_MOUNTPOINT
  if (INODE_IS_MOUNTPT(inode))
    {
      struct stat buf;
      int ret;

      if (inode->u.i_mops == NULL || inode->u.i_mops->stat == NULL)
        {
          return -ENOSYS;
        }

#ifdef CONFIG_FS_LINKS
      /* The stat and the opendir methods follow a symbolic link.  Only the
       * lstat method tells it from a directory.
       */

      if (desc->nofollow && inode->u.i_mops->lstat != NULL &&
          inode->u.i_mops->lstat(inode, desc->relpath, &buf) >= 0 &&
          S_ISLNK(buf.st_mode))
        {
          return -ELOOP;
        }
#endif

      ret = inode->u.i_mops->stat(inode, desc->relpath, &buf);
      if (ret < 0)
        {
          return ret;
        }

      return S_ISDIR(buf.st_mode) ? OK : -ENOTDIR;
    }
#else
  UNUSED(desc);
#endif

  return INODE_IS_PSEUDODIR(inode) ? OK : -ENOTDIR;
}

/****************************************************************************
 * Name: file_vopen
 *
 * Description:
 *   file_vopen() is similar to the standard 'open' interface except that it
 *   populates an instance of 'struct file' rather than return a file
 *   descriptor.  It also is not a cancellation point and does not modify
 *   the errno variable.
 *
 * Input Parameters:
 *   filep  - The caller provided location in which to return the 'struct
 *            file' instance.
 *   path   - The full path to the file to be opened.
 *   oflags - open flags.
 *   umask  - File mode creation mask. Overrides the open flags.
 *   ap     - Variable argument list, may include 'mode_t mode'
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  On failure, a negated errno value is
 *   returned.
 *
 ****************************************************************************/

static int file_vopen(FAR struct file *filep, FAR const char *path,
                      int oflags, mode_t umask, va_list ap)
{
  struct inode_search_s desc;
  FAR struct inode *inode;
#if !defined(CONFIG_DISABLE_MOUNTPOINT) || defined(CONFIG_PSEUDOFS_FILE)
  mode_t mode = 0666;
#endif
#ifdef CONFIG_FS_NOTIFY
  bool created = false;
#endif
  int ret;

  if (path == NULL)
    {
      return -EINVAL;
    }

#ifndef CONFIG_DISABLE_MOUNTPOINT

  /* If the file is opened for creation, then get the mode bits */

  if ((oflags & O_CREAT) != 0)
    {
      mode = va_arg(ap, mode_t);
    }

  mode &= ~umask;
#endif

  /* Get an inode for this file */

  ret = inode_search_setup(&desc, path, (oflags & O_NOFOLLOW) != 0);
  if (ret < 0)
    {
      return ret;
    }

  /* With O_DIRECTORY, a final slash, '.' or '..' names the directory that
   * a symbolic link leads to: O_NOFOLLOW does not apply to this link.
   */

  if ((oflags & O_DIRECTORY) != 0 && desc.trailing)
    {
      desc.nofollow = false;
    }

  /* A final slash, '.' or '..' requires a directory.  Do not let the
   * normalized path create or truncate a regular file.  Leave root and
   * explicit directory opens to the existing directory handling.
   */

  if ((oflags & (O_CREAT | O_DIRECTORY)) == O_CREAT &&
      desc.trailing && desc.path[1] != '\0')
    {
      ret = -ENOTDIR;
      goto errout_with_search;
    }

  ret = inode_find(&desc, &inode);
  if (ret < 0)
    {
#ifdef CONFIG_PSEUDOFS_FILE
      if ((oflags & O_CREAT) != 0)
        {
          ret = pseudofile_create(&inode, path, mode);
#ifdef CONFIG_FS_NOTIFY
          created = ret >= 0;
#endif
        }

      if (ret < 0)
#endif

        {
          /* "O_CREAT is not set and the named file does not exist.  Or, a
           * directory component in pathname does not exist or is a dangling
           * symbolic link."
           */

          goto errout_with_search;
        }

      desc.relpath = "";
    }

  /* Get the search results */

  DEBUGASSERT(inode != NULL);

#ifdef CONFIG_FS_LINKS
  if (INODE_IS_HARDLINK(inode))
    {
      FAR struct inode *link = inode;

      /* The inode is a hard link.  The actual inode is referenced
       * by the i_private field.
       */

      DEBUGASSERT(link->i_private != NULL);
      inode = link->i_private;
      inode_addref(inode);
      inode_release(link);
    }

  if (desc.nofollow && INODE_IS_SOFTLINK(inode))
    {
      ret = -ELOOP;
      goto errout_with_inode;
    }
#endif

  if ((INODE_IS_BLOCK(inode) || INODE_IS_MTD(inode)) &&
      !nxsched_capable(PR_CAP_RAWIO))
    {
      ret = -EPERM;
      goto errout_with_inode;
    }

#if defined(CONFIG_BCH) && defined(CONFIG_FS_BLOCK_DRIVER) && \
    !defined(CONFIG_DISABLE_PSEUDOFS_OPERATIONS)
  /* If the inode is block driver, then we may return a character driver
   * proxy for the block driver.  block_proxy() will instantiate a BCH
   * character driver wrapper around the block driver, open(), then
   * unlink() the character driver.
   *
   * NOTE: This will recurse to open the character driver proxy.
   */

  if (INODE_IS_BLOCK(inode) || INODE_IS_MTD(inode))
    {
      /* Release the inode reference */

      inode_release(inode);
      inode_search_release(&desc);

      /* Get the file structure of the opened character driver proxy */

#ifdef CONFIG_BCH_DEVICE_READONLY
      oflags &= ~O_RDWR;
      oflags |= O_RDONLY;
#endif

      ret = block_proxy(filep, path, oflags);
#ifdef CONFIG_FS_NOTIFY
      if (ret >= 0)
        {
          notify_open(path, filep->f_oflags & ~O_CREAT);
        }
#endif

      return ret;
    }
#endif

  /* Enforce directory search (X_OK) on ancestors / mount gates, then
   * validate open modes.  inode_checkpathperm() takes the tree read lock
   * for the path walk; for non-mountpoints, hold it again around openperm
   * so i_mode cannot race with concurrent chmod.
   */

  ret = inode_checkpathperm(inode, INODE_PATH_AMODE(&desc), 0);
  if (ret < 0)
    {
      goto errout_with_inode;
    }

#ifndef CONFIG_DISABLE_MOUNTPOINT
  if (INODE_IS_MOUNTPT(inode))
    {
      ret = inode_checkopenperm(inode, oflags);
    }
  else
#endif
    {
      inode_rlock();
      ret = inode_checkopenperm(inode, oflags);
      inode_runlock();
    }

  if (ret < 0)
    {
      goto errout_with_inode;
    }

  /* Associate the inode with a file structure */

  filep->f_oflags = oflags;
  filep->f_inode  = inode;

  /* Perform the driver open operation.  NOTE that the open method may be
   * called many times.  The driver/mountpoint logic should handle this
   * because it may also be closed that many times.
   */

  clock_t start_time;

  FS_PROFILE_START(start_time);

  if (oflags & O_DIRECTORY)
    {
      /* A file fails with ENOTDIR.  Without a stat method, the opendir
       * method of the file system decides.
       */

      ret = file_checkdir(inode, &desc);
      if ((oflags & O_ACCMODE) == O_RDONLY)
        {
          if (ret >= 0 || ret == -ENOSYS)
            {
              ret = dir_allocate(filep, desc.relpath);
            }
        }
      else if (ret >= 0)
        {
          /* A directory cannot be opened for writing.  O_TMPFILE (it
           * includes O_DIRECTORY) asks for an unnamed regular file in the
           * directory.  No file system makes one: fail as Linux does for a
           * file system without it, so that the caller can use mkstemp()
           * and unlink().
           */

#ifdef __O_TMPFILE
          ret = (oflags & __O_TMPFILE) != 0 ? -EOPNOTSUPP : -EISDIR;
#else
          ret = -EISDIR;
#endif
        }
    }
#ifndef CONFIG_DISABLE_MOUNTPOINT
  else if (INODE_IS_MOUNTPT(inode))
    {
#ifdef CONFIG_FS_NOTIFY
      /* The file system makes the file.  O_CREAT does not tell if the file
       * is new: ask the stat method before the open.
       */

      if ((oflags & O_CREAT) != 0)
        {
          struct stat buf;

          created = (oflags & O_EXCL) != 0 ||
                    inode->u.i_mops->stat == NULL ||
                    inode->u.i_mops->stat(inode, desc.relpath, &buf) < 0;
        }
#endif

      if (inode->u.i_mops->open != NULL)
        {
          ret = inode->u.i_mops->open(filep, desc.relpath, oflags, mode);
        }
    }
#endif
  else if (INODE_IS_DRIVER(inode) || INODE_IS_PIPE(inode))
    {
      if (inode->u.i_ops->open != NULL)
        {
          ret = inode->u.i_ops->open(filep);
        }
    }
  else if (INODE_IS_PSEUDODIR(inode))
    {
      /* A directory: open it below with the directory operations */

      ret = -EISDIR;
    }
  else
    {
      ret = -ENXIO;
    }

  FS_PROFILE_STOP(start_time, g_fs_profile.total_open_time,
                  g_fs_profile.opens);

  if (ret == -EISDIR)
    {
      /* O_CREAT without O_DIRECTORY must fail even for read-only opens. */

      if ((oflags & (O_CREAT | O_DIRECTORY)) == O_CREAT)
        {
          ret = (oflags & O_EXCL) != 0 ? -EEXIST : -EISDIR;
        }
      else if ((oflags & O_ACCMODE) == O_RDONLY)
        {
          ret = dir_allocate(filep, desc.relpath);
        }
    }

  if (ret < 0)
    {
      goto errout_with_inode;
    }

  inode_search_release(&desc);
#ifdef CONFIG_FS_NOTIFY
  /* IN_CREATE only for a file that this open made */

  notify_open(path, created ? filep->f_oflags :
                              filep->f_oflags & ~O_CREAT);
#endif

  filep->f_oflags &= ~(O_CREAT | O_EXCL | O_NOCTTY | O_TRUNC);
  return OK;

errout_with_inode:
  filep->f_inode = NULL;
  inode_release(inode);

errout_with_search:
  inode_search_release(&desc);
  return ret;
}

/****************************************************************************
 * Name: nx_vopen
 *
 * Description:
 *   nx_vopen() is similar to the standard 'open' interface except that it
 *   is not a cancellation point and it does not modify the errno variable.
 *
 *   nx_open() is an internal NuttX interface and should not be called from
 *   applications.
 *
 * Input Parameters:
 *   tcb    - Address of the task's TCB
 *   path   - The full path to the file to be opened.
 *   oflags - open flags.
 *   ap     - Variable argument list, may include 'mode_t mode'
 *
 * Returned Value:
 *   The new file descriptor is returned on success; a negated errno value is
 *   returned on any failure.
 *
 ****************************************************************************/

static int nx_vopen(FAR struct fdlist *list,
                    FAR const char *path, int oflags, va_list ap)
{
  FAR struct file *filep;
  int ret;
  int fd;

  filep = file_allocate();
  if (filep == NULL)
    {
      return -ENOMEM;
    }

  ret = file_vopen(filep, path, oflags, getumask(), ap);
  if (ret < 0)
    {
      file_deallocate(filep);
      return ret;
    }

  fd = fdlist_dupfile(list, oflags, 0, filep);
  if (fd < 0)
    {
      file_close(filep);
      file_deallocate(filep);
    }

  return fd;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: file_open
 *
 * Description:
 *   file_open() is similar to the standard 'open' interface except that it
 *   populates an instance of 'struct file' rather than return a file
 *   descriptor.  It also is not a cancellation point and does not modify
 *   the errno variable.
 *
 * Input Parameters:
 *   filep  - The caller provided location in which to return the 'struct
 *            file' instance.
 *   path   - The full path to the file to be opened.
 *   oflags - open flags.
 *   ...    - Variable number of arguments, may include 'mode_t mode'
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  On failure, a negated errno value is
 *   returned.
 *
 ****************************************************************************/

int file_open(FAR struct file *filep, FAR const char *path, int oflags, ...)
{
  va_list ap;
  int ret;

  memset(filep, 0, sizeof(*filep));

  va_start(ap, oflags);
  ret = file_vopen(filep, path, oflags, 0, ap);
  va_end(ap);

  if (ret >= OK)
    {
      atomic_add(&filep->f_refs, 1);
    }

  return ret;
}

/****************************************************************************
 * Name: fdlist_open
 *
 * Description:
 *   fdlist_open() is similar to the standard 'open' interface except
 *   that it is not a cancellation point and it does not modify the errno
 *   variable.
 *
 *   fdlist_open() is an internal NuttX interface and should not be
 *   called from applications.
 *
 * Input Parameters:
 *   tcb    - Address of the task's TCB
 *   path   - The full path to the file to be opened.
 *   oflags - open flags.
 *   ...    - Variable number of arguments, may include 'mode_t mode'
 *
 * Returned Value:
 *   The new file descriptor is returned on success; a negated errno value is
 *   returned on any failure.
 *
 ****************************************************************************/

int fdlist_open(FAR struct fdlist *list,
                FAR const char *path, int oflags, ...)
{
  va_list ap;
  int fd;

  /* Let nx_vopen() do all of the work */

  va_start(ap, oflags);
  fd = nx_vopen(list, path, oflags, ap);
  va_end(ap);

  return fd;
}

/****************************************************************************
 * Name: nx_open
 *
 * Description:
 *   nx_open() is similar to the standard 'open' interface except that it is
 *   not a cancellation point and it does not modify the errno variable.
 *
 *   nx_open() is an internal NuttX interface and should not be called from
 *   applications.
 *
 * Input Parameters:
 *   path   - The full path to the file to be opened.
 *   oflags - open flags.
 *   ...    - Variable number of arguments, may include 'mode_t mode'
 *
 * Returned Value:
 *   The new file descriptor is returned on success; a negated errno value is
 *   returned on any failure.
 *
 ****************************************************************************/

int nx_open(FAR const char *path, int oflags, ...)
{
  va_list ap;
  int fd;

  /* Let nx_vopen() do all of the work */

  va_start(ap, oflags);
  fd = nx_vopen(nxsched_get_fdlist_from_tcb(this_task()), path, oflags, ap);
  va_end(ap);

  return fd;
}

/****************************************************************************
 * Name: open
 *
 * Description:
 *   Standard 'open' interface
 *
 * Returned Value:
 *   The new file descriptor is returned on success; -1 (ERROR) is returned
 *   on any failure with the errno value set appropriately.
 *
 ****************************************************************************/

int open(FAR const char *path, int oflags, ...)
{
  va_list ap;
  int fd;

  /* open() is a cancellation point */

  enter_cancellation_point();

  /* Let nx_vopen() do most of the work */

  va_start(ap, oflags);
  fd = nx_vopen(nxsched_get_fdlist_from_tcb(this_task()), path, oflags, ap);
  va_end(ap);

  /* If a cancellation is pending, close the file before leaving the
   * cancellation point.  open() must not leak a file descriptor when it
   * is canceled after the file has been opened.
   */

  if (fd >= 0 && check_cancellation_point())
    {
      nx_close(fd);
      fd = -ECANCELED;
    }

  /* Set the errno value if any errors were reported by nx_open() */

  if (fd < 0)
    {
      set_errno(-fd);
      fd = ERROR;
    }

  leave_cancellation_point();
  return fd;
}
