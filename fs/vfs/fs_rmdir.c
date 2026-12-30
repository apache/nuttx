/****************************************************************************
 * fs/vfs/fs_rmdir.c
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

#include <stdbool.h>
#include <unistd.h>
#include <assert.h>
#include <errno.h>
#include <string.h>

#include <nuttx/fs/fs.h>

#include "inode/inode.h"
#include "vfs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#undef FS_HAVE_RMDIR
#if !defined(CONFIG_DISABLE_MOUNTPOINT) || !defined(CONFIG_DISABLE_PSEUDOFS_OPERATIONS)
#  define FS_HAVE_RMDIR 1
#endif

#ifdef FS_HAVE_RMDIR

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rmdir
 *
 * Description:  Remove a file managed a mountpoint
 *
 ****************************************************************************/

int rmdir(FAR const char *pathname)
{
  struct inode_search_s desc;
  FAR struct inode *inode;
  size_t len;
  int ret;

  /* The lookup collapses ".", so reject a last component of "." first */

  len = pathname != NULL ? strlen(pathname) : 0;
  while (len > 1 && pathname[len - 1] == '/')
    {
      len--;
    }

  if ((len == 1 && pathname[0] == '.') ||
      (len >= 2 && pathname[len - 1] == '.' && pathname[len - 2] == '/'))
    {
      ret = -EINVAL;
      goto errout;
    }

  /* Get an inode for the directory (or for the mountpoint containing the
   * directory).  inode_find() automatically increments the reference count
   * on the inode if one is found.
   */

  ret = inode_search_setup(&desc, pathname, true);
  if (ret < 0)
    {
      goto errout;
    }

  ret = inode_find(&desc, &inode);
  if (ret < 0)
    {
      /* There is no inode that includes in this path */

      goto errout_with_search;
    }

  DEBUGASSERT(inode != NULL);

#ifndef CONFIG_DISABLE_MOUNTPOINT
  /* Check if the inode is a valid mountpoint. */

  if (INODE_IS_MOUNTPT(inode) && inode->u.i_mops)
    {
      ret = inode_checkpathperm(inode, INODE_PATH_AMODE(&desc), 0);
      if (ret < 0)
        {
          goto errout_with_inode;
        }

      /* Perform the rmdir operation using the relative path
       * from the mountpoint.
       */

      if (inode->u.i_mops->rmdir)
        {
#ifdef CONFIG_FS_PATHCACHE
          if (INODE_IS_PATHCACHE(inode))
            {
              pathcache_remove(pathname, PATHCACHE_SUBTREE |
                                         PATHCACHE_SELF |
                                         PATHCACHE_PARENT);
            }
#endif

          ret = inode->u.i_mops->rmdir(inode, desc.relpath);
          if (ret < 0)
            {
              goto errout_with_inode;
            }

#ifdef CONFIG_FS_PATHCACHE
          if (INODE_IS_PATHCACHE(inode))
            {
              /* A concurrent reader may have re-cached the directory while
               * the rmdir was in flight; invalidate it again.
               */

              pathcache_remove(pathname, PATHCACHE_SUBTREE |
                                         PATHCACHE_SELF |
                                         PATHCACHE_PARENT);
            }
#endif
        }
      else
        {
          ret = -ENOSYS;
          goto errout_with_inode;
        }
    }
  else
#endif

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  /* If this is a "dangling" pseudo-directory node (i.e., it has no
   * operations) then rmdir should remove the node.
   */

  if (!inode->u.i_ops)
    {
      /* If the directory inode has children, however, then it cannot be
       * removed.
       */

      if (inode->i_child)
        {
          ret = -ENOTEMPTY;
          goto errout_with_inode;
        }

      /* Remove the inode.  NOTE: Because we hold a reference count on the
       * inode, it will not be deleted now.  But probably when
       * inode_release() is called below.  inode_remove should return
       * -EBUSY to indicate that the inode was not deleted now.
       */

      inode_lock();
      ret = inode_remove(pathname);
      inode_unlock();

      if (ret < 0 && ret != -EBUSY)
        {
          goto errout_with_inode;
        }
    }
  else
    {
      ret = -ENOTDIR;
      goto errout_with_inode;
    }
#else
  {
    ret = -ENXIO;
    goto errout_with_inode;
  }
#endif

  /* Successfully removed the directory */

  inode_release(inode);
  inode_search_release(&desc);
#ifdef CONFIG_FS_NOTIFY
  notify_rmdir(pathname);
#endif

  /* A current directory there is removed with it */

  fs_cwd_removed(pathname);
  return OK;

errout_with_inode:
  inode_release(inode);
errout_with_search:
  inode_search_release(&desc);
errout:
  set_errno(-ret);
  return ERROR;
}

#endif /* FS_HAVE_RMDIR */
