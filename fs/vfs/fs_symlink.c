/****************************************************************************
 * fs/vfs/fs_symlink.c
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
#include <string.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/lib/lib.h>
#include <nuttx/fs/fs.h>

#include "inode/inode.h"
#include "fs_heap.h"
#include "vfs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_FS_LINKS

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: symlink
 *
 * Description:
 *   The symlink() function will create a new link (directory entry) for the
 *   existing file, path2.  This implementation is simplified for use with
 *   NuttX in these ways:
 *
 *   - Links may be created only within the NuttX top-level, pseudo file
 *     system.  No file system currently supported by NuttX provides
 *     symbolic links.
 *   - For the same reason, only soft links are implemented.
 *   - File privileges are ignored.
 *   - c_time is not updated.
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

int symlink(FAR const char *path1, FAR const char *path2)
{
  struct inode_search_s desc;
  FAR struct inode *inode = NULL;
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

  ret = path_check(path2, EEXIST);
  if (ret < 0)
    {
      goto errout;
    }

  /* Check that no inode exists at the 'path2' and that the path up to
   * 'path2' does not lie on a mounted volume.
   */

  ret = inode_search_setup(&desc, path2, true);
  if (ret < 0)
    {
      goto errout;
    }

  ret = inode_find(&desc, &inode);
  if (ret >= 0)
    {
      /* Something exists at the path2 where we are trying to create the
       * link.  inode_find() took a reference on it, which every way out of
       * this branch has to give back.
       */

#ifndef CONFIG_DISABLE_MOUNTPOINT
      /* Check if the inode is a mountpoint. */

      DEBUGASSERT(inode != NULL);
      if (INODE_IS_MOUNTPT(inode))
        {
          if (inode->u.i_mops && inode->u.i_mops->symlink)
            {
              ret = inode->u.i_mops->symlink(inode, path1,
                                             desc.relpath);
              if (ret < 0)
                {
                  goto errout_with_inode;
                }

              inode_release(inode);
            }
          else
            {
              /* Symbolic links within this type of fs are not supported */

              ret = -ENOSYS;
              goto errout_with_inode;
            }
        }
      else
#endif
        {
          /* A node already exists in the pseudofs at 'path1' */

          ret = -EEXIST;
          goto errout_with_inode;
        }
    }

  /* Only a missing path2 may be created; any other error stands */

  else if (ret != -ENOENT)
    {
      goto errout_with_search;
    }

  /* No inode exists that contains this path.  Create a new inode in the
   * pseudo-filesystem at this location.
   */

  else
    {
      /* Copy path1 */

      FAR char *newpath2 = fs_heap_strdup(path1);

      if (newpath2 == NULL)
        {
          ret = -ENOMEM;
          goto errout_with_search;
        }

      /* Create an inode in the pseudo-filesystem at this path.
       * NOTE that the new inode will be created with a reference
       * count of zero.
       */

      inode_lock();
      ret = inode_reserve(path2, 0777, &inode);

      if (ret >= 0)
        {
          /* Initialize the inode */

          INODE_SET_SOFTLINK(inode);
          inode->u.i_link = newpath2;
        }

      inode_unlock();
      if (ret < 0)
        {
          fs_heap_free(newpath2);
          goto errout_with_search;
        }
    }

  /* Symbolic link successfully created */

  inode_search_release(&desc);
#ifdef CONFIG_FS_NOTIFY
  notify_create(path2);
#endif
  return OK;

errout_with_inode:
  inode_release(inode);

errout_with_search:
  inode_search_release(&desc);

errout:
  set_errno(-ret);
  return ERROR;
}

#endif /* CONFIG_FS_LINKS */
