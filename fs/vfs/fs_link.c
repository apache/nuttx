/****************************************************************************
 * fs/vfs/fs_link.c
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
#include <unistd.h>
#include <limits.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/lib/lib.h>
#include <nuttx/fs/fs.h>
#include <nuttx/atomic.h>

#include "inode/inode.h"
#include "vfs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_FS_LINKS

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: link
 *
 * Description:
 *  The link() function creates a new hard link for the existing file
 *  specified by 'path1'. The new link is created at the location specified
 *  by 'path2'.
 *
 *  This implementation currently only supports creating hard links within
 *  the NuttX pseudo-filesystem (pseudofs). Hard links for files within
 *  mounted filesystems are not yet supported. In the future, support for
 *  hard links in mounted filesystems may be added.
 *
 * Input Parameters:
 *   path1 - Points to a pathname naming an existing file.
 *   path2 - Points to a pathname naming the new directory entry to be
 *           created.
 *
 * Returned Value:
 *   On success, zero (OK) is returned.  Otherwise, -1 (ERROR) is returned
 *   the errno variable is set appropriately.
 *
 ****************************************************************************/

int link(FAR const char *path1, FAR const char *path2)
{
  struct inode_search_s desc_path1;
  struct inode_search_s desc_path2;
  FAR struct inode *target = NULL;
  FAR struct inode *newinode = NULL;
  int ret;

  if (path1 == NULL || path2 == NULL)
    {
      ret = -EINVAL;
      goto errout;
    }

  if (*path1 == '\0' || *path2 == '\0')
    {
      ret = -ENOENT;
      goto errout;
    }

  ret = path_check(path1, EPERM);
  if (ret < 0)
    {
      goto errout;
    }

  ret = path_check(path2, EEXIST);
  if (ret < 0)
    {
      goto errout;
    }

  ret = inode_search_setup(&desc_path1, path1, false);
  if (ret < 0)
    {
      goto errout;
    }

  ret = inode_find(&desc_path1, &target);
  if (ret < 0)
    {
      goto errout_with_search_path1;
    }

  if (INODE_GET_NLINK(target) >= LINK_MAX)
    {
      /* Too many links to the target inode */

      ret = -EMLINK;
      goto errout_with_target;
    }

  /* Check that no inode exists at the 'path2' and that the path up to
   * 'path2' does not lie on a mounted volume.
   */

  ret = inode_search_setup(&desc_path2, path2, true);
  if (ret < 0)
    {
      goto errout_with_target;
    }

  ret = inode_find(&desc_path2, &newinode);
  if (ret >= 0)
    {
      /* Something exists at the path2 where we are trying to create the
       * link.
       */

#ifndef CONFIG_DISABLE_MOUNTPOINT
      /* Check if the inode is a mountpoint. */

      DEBUGASSERT(newinode != NULL);
      if (INODE_IS_MOUNTPT(newinode))
        {
          /* Check if path1 and path2 are on the same mountpoint */

          if (newinode != target)
            {
              ret = -EXDEV;
              goto errout_with_newinode;
            }

          if (target->u.i_mops && target->u.i_mops->link)
            {
              /* Perform the link operation using the relative path at the
               * mountpoint.
               */

              ret = target->u.i_mops->link(target, desc_path1.relpath,
                                           desc_path2.relpath);
              if (ret < 0)
                {
                  goto errout_with_newinode;
                }

              /* The inode_find() of path2 took its own reference on the
               * mount point, apart from the one target holds.
               */

              inode_release(newinode);
            }
          else
            {
              /* Hard links within this type of fs are not supported */

              ret = -ENOSYS;
              goto errout_with_newinode;
            }
        }
      else
#endif
        {
          /* A node already exists in the pseudofs at 'path2' */

          ret = -EEXIST;
          goto errout_with_newinode;
        }
    }

  /* No inode exists that contains this path.  Create a new inode in the
   * pseudo-filesystem at this location.
   */

  else
    {
      /* If inode_find for path2 failed for a reason other than "path does
       * not exist" (e.g. ENAMETOOLONG, ELOOP), propagate that error
       * directly instead of falling through to the EXDEV check.
       */

      if (ret != -ENOENT && ret != -ENOTDIR)
        {
          goto errout_with_newinode;
        }

      /* Cannot link between pseudofs and other mountpoints */

      if (INODE_IS_MOUNTPT(target))
        {
          ret = -EXDEV;
          goto errout_with_newinode;
        }

      /* mq_unlink() and sem_unlink(), not the removal of a hard link, free
       * a message queue and a named semaphore.
       */

      if (INODE_IS_MQUEUE(target) || INODE_IS_NAMEDSEM(target))
        {
          ret = -EPERM;
          goto errout_with_newinode;
        }

      /* Create an inode in the pseudo-filesystem at this path. */

      inode_lock();

      /* The last name of the target may have gone after inode_find().  Its
       * unlink operation then runs: no new name may refer to it.
       */

      if (target->i_parent == NULL && !INODE_IS_PSEUDODIR(target) &&
          !INODE_HAS_LINKS(target))
        {
          ret = -ENOENT;
        }
      else
        {
          ret = inode_reserve(path2, 0777, &newinode);
        }

      if (ret >= 0)
        {
          /* Initialize the inode */

          INODE_SET_HARDLINK(newinode);
          newinode->i_private = target;
          atomic_add(&target->i_crefs, INODE_NLINK_INC);
#ifdef CONFIG_PSEUDOFS_ATTRIBUTES
          clock_gettime(CLOCK_REALTIME, &target->i_ctime);
#endif
        }

      inode_unlock();
      if (ret < 0)
        {
          goto errout_with_newinode;
        }
    }

  /* Hard link successfully created */

  inode_search_release(&desc_path1);
  inode_search_release(&desc_path2);
  inode_release(target);

#ifdef CONFIG_FS_NOTIFY
  notify_create(path2);
#endif
  return OK;

errout_with_newinode:
  inode_release(newinode);
  inode_search_release(&desc_path2);
errout_with_target:
  inode_release(target);
errout_with_search_path1:
  inode_search_release(&desc_path1);

errout:
  set_errno(-ret);
  return ERROR;
}

#else /* CONFIG_FS_LINKS */

/****************************************************************************
 * Name: link
 *
 * Description:
 *   When CONFIG_FS_LINKS is disabled, link() is not supported.  The symbol
 *   is still provided so that applications referencing link() continue to
 *   link, but the call always fails with ENOSYS.
 *
 ****************************************************************************/

int link(FAR const char *path1, FAR const char *path2)
{
  UNUSED(path1);
  UNUSED(path2);

  set_errno(ENOSYS);
  return ERROR;
}

#endif /* CONFIG_FS_LINKS */
