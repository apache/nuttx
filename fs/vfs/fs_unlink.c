/****************************************************************************
 * fs/vfs/fs_unlink.c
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

#include <nuttx/fs/fs.h>

#include "inode/inode.h"
#include "vfs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#undef FS_HAVE_UNLINK
#if !defined(CONFIG_DISABLE_MOUNTPOINT) || !defined(CONFIG_DISABLE_PSEUDOFS_OPERATIONS)
#  define FS_HAVE_UNLINK 1
#endif

#ifdef FS_HAVE_UNLINK

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: inode_unlink_notify
 *
 * Description:
 *   Call the unlink operation of a driver, shm or pipe node.
 *
 * Input Parameters:
 *   inode - The node whose name goes
 *
 * Returned Value:
 *   The result of the unlink operation, or OK if the node has none.
 *
 ****************************************************************************/

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
int inode_unlink_notify(FAR struct inode *inode)
{
  if ((INODE_IS_DRIVER(inode) || INODE_IS_SHM(inode) ||
      INODE_IS_PIPE(inode)) && inode->u.i_ops->unlink)
    {
      return inode->u.i_ops->unlink(inode);
    }
#  ifdef CONFIG_FS_BLOCK_DRIVER
  else if (INODE_IS_BLOCK(inode) && inode->u.i_bops->unlink)
    {
      return inode->u.i_bops->unlink(inode);
    }
#  endif

  return OK;
}
#endif

/****************************************************************************
 * Name: nx_unlink
 *
 * Description:  Remove a file managed a mountpoint
 *
 ****************************************************************************/

int nx_unlink(FAR const char *pathname)
{
  struct inode_search_s desc;
  FAR struct inode *inode;
  int ret;

  /* Get an inode for this file (without deference the final node in the path
   * which may be a symbolic link)
   */

  ret = inode_search_setup(&desc, pathname, true);
  if (ret < 0)
    {
      return ret;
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

      /* Perform the unlink operation using the relative path at the
       * mountpoint.
       */

      if (inode->u.i_mops->unlink)
        {
#ifdef CONFIG_FS_PATHCACHE
          if (INODE_IS_PATHCACHE(inode))
            {
              pathcache_remove(pathname, PATHCACHE_SELF | PATHCACHE_PARENT);
            }
#endif

          ret = inode->u.i_mops->unlink(inode, desc.relpath);
          if (ret < 0)
            {
              goto errout_with_inode;
            }

#ifdef CONFIG_FS_PATHCACHE
          if (INODE_IS_PATHCACHE(inode))
            {
              /* A concurrent reader may have re-cached the file while the
               * unlink was in flight; invalidate it again.
               */

              pathcache_remove(pathname, PATHCACHE_SELF | PATHCACHE_PARENT);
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

    {
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
      FAR struct inode *target = NULL;

      /* Refuse to unlink the inode if it has children.  I.e., if it is
       * functioning as a directory and the directory is not empty.
       */

      if (inode->i_child != NULL)
        {
          ret = -ENOTEMPTY;
          goto errout_with_inode;
        }

      /* Notify the driver that it has been unlinked.  If there are no
       * open references to the driver instance, then the driver should
       * release all resources because it is no longer accessible.
       */

      if ((INODE_IS_DRIVER(inode) || INODE_IS_SHM(inode) ||
          INODE_IS_PIPE(inode)) && inode->u.i_ops->unlink)
        {
          /* Notify the character driver that it has been unlinked.  While
           * a hard link names the node, the removal of the last hard link
           * notifies it.
           */

          ret = INODE_HAS_LINKS(inode) ? OK : inode_unlink_notify(inode);
          if (ret < 0)
            {
              goto errout_with_inode;
            }
        }
#ifdef CONFIG_FS_BLOCK_DRIVER
      else if (INODE_IS_BLOCK(inode) && inode->u.i_bops->unlink)
        {
          /* Notify the block driver that it has been unlinked */

          ret = INODE_HAS_LINKS(inode) ? OK : inode_unlink_notify(inode);
          if (ret < 0)
            {
              goto errout_with_inode;
            }
        }
#endif
      else if (INODE_IS_PSEUDODIR(inode))
        {
          ret = -EISDIR;
          goto errout_with_inode;
        }
#ifdef CONFIG_FS_LINKS
      else if (INODE_IS_SOFTLINK(inode) || INODE_IS_HARDLINK(inode))
        {
          /* A link has no operations: removing the node removes it */
        }
#endif
      else
        {
          ret = -ENXIO;
          goto errout_with_inode;
        }

      /* Remove the old inode.  Because we hold a reference count on the
       * inode, it will not be deleted now.  It will be deleted when all
       * of the references to the inode have been released (perhaps
       * when inode_release() is called below).  inode_remove() will
       * return -EBUSY to indicate that the inode was not deleted now.
       */

      inode_lock();
      if (INODE_IS_HARDLINK(inode))
        {
          /* Hold the target of the hard link while the link goes */

          target = inode->i_private;
          inode_addref(target);
        }

      ret = inode_remove(pathname);
      if (target != NULL && ((ret < 0 && ret != -EBUSY) ||
          target->i_parent != NULL || INODE_HAS_LINKS(target)))
        {
          /* The target keeps a name: nothing to notify */

          inode_release(target);
          target = NULL;
        }

      inode_unlock();

      if (ret < 0 && ret != -EBUSY)
        {
          goto errout_with_inode;
        }

      if (target != NULL)
        {
          /* The hard link was the last name of its target.  Notify the
           * driver of the target now, after inode_unlock(): the unlink
           * operation of a driver can wait for a thread that takes the
           * inode lock.
           */

          inode_unlink_notify(target);
          inode_release(target);
        }
#endif
    }

  /* Successfully unlinked */

  inode_release(inode);
  inode_search_release(&desc);
#ifdef CONFIG_FS_NOTIFY
  notify_unlink(pathname);
#endif
  return OK;

#if !defined(CONFIG_DISABLE_MOUNTPOINT) || !defined(CONFIG_DISABLE_PSEUDOFS_OPERATIONS)
errout_with_inode:
  inode_release(inode);
#endif

errout_with_search:
  inode_search_release(&desc);
  return ret;
}

/****************************************************************************
 * Name: unlink
 *
 * Description:  Remove a file managed a mountpoint
 *
 ****************************************************************************/

int unlink(FAR const char *pathname)
{
  int ret;

  ret = nx_unlink(pathname);
  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return OK;
}

#endif /* FS_HAVE_UNLINK */
