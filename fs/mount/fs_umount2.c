/****************************************************************************
 * fs/mount/fs_umount2.c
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

#include <sys/mount.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/fs/fs.h>
#include <nuttx/lib/lib.h>
#include <nuttx/sched.h>

#include "inode/inode.h"
#include "mount/mount.h"
#include "vfs/vfs.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifndef CONFIG_DISABLE_MOUNTPOINT

/****************************************************************************
 * Name: umount_all_handler
 *
 * Description:
 *   foreach_mountpoint() callback for umount_all() (readonly=false).
 *   Flushes and force-unmounts the mountpoint it is handed, then returns 0
 *   so the single traversal continues to the next one.
 *
 *   This is safe even though nx_umount2() may remove (and free) this very
 *   inode: the traversal core snapshots each inode's sibling/child links
 *   before invoking the callback, so it never dereferences the freed node.
 *   A mountpoint that cannot be unmounted (e.g. a read-only or proxy fs
 *   whose unbind returns an error) is simply left in the tree; returning 0
 *   moves on without revisiting it, so the traversal always terminates.
 *
 ****************************************************************************/

static int umount_all_handler(FAR const char *mountpoint, FAR void *arg)
{
  int ret;

  UNUSED(arg);

  /* Force-unmount the mountpoint.  nx_umount2() re-resolves the path and
   * flushes (syncfs) before unbind under the inode write lock that
   * foreach_mountpoint() holds for the whole traversal (readonly=false);
   * the NuttX rwsem is recursive for the current holder, so the nested
   * acquisition is safe.
   */

  ret = nx_umount2(mountpoint, MNT_FORCE);
  if (ret < 0)
    {
      ferr("Failed to unmount %s during reboot: %d\n", mountpoint, ret);
    }

  return 0;
}

#endif /* CONFIG_DISABLE_MOUNTPOINT */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nx_umount2
 *
 * Description:
 *   nx_umount2() is similar to the standard 'umount2' interface except that
 *   is not a cancellation point and it does not modify the errno variable.
 *
 *   nx_umount2() is an internal NuttX interface and should not be called
 *   from applications.
 *
 * Returned Value:
 *   Zero is returned on success; a negated value is returned on any failure.
 *
 ****************************************************************************/

int nx_umount2(FAR const char *target, unsigned int flags)
{
  FAR struct inode *mountpt_inode;
  FAR struct inode *blkdrvr_inode = NULL;
  struct inode_search_s desc;
  FAR char *path = NULL;
  int ret;
#ifdef CONFIG_FS_UNIONFS_WRITABLE
  bool overlayref = false;
#endif

  if (!nxsched_capable(PR_CAP_RAWIO))
    {
      return -EPERM;
    }

  /* Verify required pointer arguments */

  if (!target)
    {
      ret = -EFAULT;
      goto errout;
    }

  /* Find the mountpt */

  ret = inode_search_setup(&desc, target, false);
  if (ret < 0)
    {
      return ret;
    }

  ret = inode_find(&desc, &mountpt_inode);
  if (ret < 0)
    {
      goto errout_with_search;
    }

  /* Get the search results */

  DEBUGASSERT(mountpt_inode != NULL);

  /* Verify that the inode is a mountpoint and that the path names the
   * mountpoint itself, not a file or directory in the mounted volume.
   */

  if (!INODE_IS_MOUNTPT(mountpt_inode) ||
      (desc.relpath != NULL && *desc.relpath != '\0'))
    {
      ret = -EINVAL;
      goto errout_with_mountpt;
    }

  /* Unbind the block driver from the file system (destroying any fs
   * private data.
   */

  if (!mountpt_inode->u.i_mops->unbind)
    {
      /* The filesystem does not support the unbind operation ??? */

      ret = -EINVAL;
      goto errout_with_mountpt;
    }

  /* The unbind method returns the number of references to the
   * filesystem (i.e., open files), zero if the unbind was
   * performed, or a negated error code on a failure.
   */

  /* Hold the inode tree lock across permission checks and unbind,
   * matching mount()'s check-under-lock pattern.
   */

  inode_lock();

#ifdef CONFIG_FS_UNIONFS_WRITABLE
  if (mountpt_inode->u.i_mops == &g_unionfs_writable_operations)
    {
      if (atomic_read(&mountpt_inode->i_crefs) >
          INODE_MOUNT_REFS(mountpt_inode) + 1)
        {
          ret = -EBUSY;
          goto errout_with_lock;
        }

      overlayref = INODE_MOUNT_REFS(mountpt_inode) == 2;
    }
#endif

  ret = inode_checkpathperm(mountpt_inode, W_OK | X_OK, INODE_CHECK_LOCKED);
  if (ret < 0)
    {
      goto errout_with_lock;
    }

#ifdef CONFIG_FS_CWD_TRACKING
  /* A file system that holds the current directory of a task group is
   * busy, except for MNT_FORCE and MNT_DETACH (the unmount of all file
   * systems before a reboot uses MNT_FORCE).  The tree lock keeps the
   * mount point path as it is.
   */

  path = lib_get_tempbuffer(PATH_MAX);
  if (path != NULL)
    {
      if (inode_getpath(mountpt_inode, path, PATH_MAX) < 0)
        {
          lib_put_tempbuffer(path);
          path = NULL;
        }
      else
        {
          size_t len = strlen(path);

          if (len > 1 && path[len - 1] == '/')
            {
              path[len - 1] = '\0';
            }
        }
    }

  if ((flags & (MNT_FORCE | MNT_DETACH)) == 0)
    {
      if (path == NULL)
        {
          ret = -ENOMEM;
          goto errout_with_lock;
        }

      if (fs_cwd_busy(path))
        {
          ret = -EBUSY;
          goto errout_with_path;
        }
    }
#endif

  if (mountpt_inode->u.i_mops->syncfs)
    {
      mountpt_inode->u.i_mops->syncfs(mountpt_inode);
    }

  ret = mountpt_inode->u.i_mops->unbind(mountpt_inode->i_private,
                                       &blkdrvr_inode, flags);
  if (ret < 0)
    {
      /* The inode is unhappy with the blkdrvr for some reason */

      goto errout_with_path;
    }
  else if (ret > 0)
    {
      ret = -EBUSY;
      goto errout_with_path;
    }

#ifdef CONFIG_FS_CWD_TRACKING
  /* The current directories in the file system are removed with it */

  if (path != NULL)
    {
      fs_cwd_unmounted(mountpt_inode, path);
      lib_put_tempbuffer(path);
    }
#endif

  /* Successfully unbound.  Convert the mountpoint inode to a regular
   * pseudo-file inode.
   */

  mountpt_inode->i_flags  &= ~(FSNODEFLAG_TYPE_MASK | FSNODEFLAG_NOEXEC);
#ifdef CONFIG_FS_UNIONFS_WRITABLE
  mountpt_inode->i_flags  &= ~FSNODEFLAG_MOUNTREF;
#endif
  mountpt_inode->i_private = NULL;
  mountpt_inode->u.i_mops  = NULL;

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  /* If the node has children, then do not delete it. */

  if (mountpt_inode->i_child != NULL)
    {
      /* Just decrement the reference count (without deleting it) */

      atomic_sub(&mountpt_inode->i_crefs, 1);
      inode_unlock();
    }
  else
#endif
    {
      /* Remove the mountpoint inode from the inode tree.  The inode will
       * not be deleted yet because there is still at least reference on
       * it (from the mount)
       */

      ret = inode_remove(target);
      inode_unlock();

      /* The return value of -EBUSY is normal (in fact, it should
       * not be OK)
       */

      if (ret != OK && ret != -EBUSY)
        {
          goto errout_with_mountpt;
        }

      /* Release the mountpoint inode and any block driver inode
       * returned by the file system unbind above.  This should cause
       * the inode to be deleted (unless there are other references)
       */

      inode_release(mountpt_inode);
#ifdef CONFIG_FS_UNIONFS_WRITABLE
      if (overlayref)
        {
          inode_release(mountpt_inode);
        }
#endif
    }

  /* Did the unbind method return a contained block driver */

  if (blkdrvr_inode)
    {
      inode_release(blkdrvr_inode);
    }

  inode_search_release(&desc);
#ifdef CONFIG_FS_NOTIFY
  notify_unmount(target);
#endif
  return OK;

  /* A lot of goto's!  But they make the error handling much simpler */

errout_with_path:
  if (path != NULL)
    {
      lib_put_tempbuffer(path);
    }

errout_with_lock:
  inode_unlock();

errout_with_mountpt:
  inode_release(mountpt_inode);
  if (blkdrvr_inode)
    {
      inode_release(blkdrvr_inode);
    }

errout_with_search:
  inode_search_release(&desc);

errout:
  return ret;
}

/****************************************************************************
 * Name: umount2
 *
 * Description:
 *   umount() detaches the filesystem mounted at the path specified by
 *  'target.'
 *
 * Returned Value:
 *   Zero is returned on success; -1 is returned on an error and errno is
 *   set appropriately:
 *
 *   EACCES A component of a path was not searchable or mounting a read-only
 *      filesystem was attempted without giving the MS_RDONLY flag.
 *   EBUSY The target could not be unmounted because it is busy.
 *   EFAULT The pointer argument points outside the user address space.
 *
 ****************************************************************************/

int umount2(FAR const char *target, unsigned int flags)
{
  int ret;

  ret = nx_umount2(target, flags);
  if (ret < 0)
    {
      set_errno(-ret);
      ret = ERROR;
    }

  return ret;
}

#ifndef CONFIG_DISABLE_MOUNTPOINT

/****************************************************************************
 * Name: umount_all
 *
 * Description:
 *   Flush (syncfs) and force-unmount every mountpoint.  Intended for the
 *   reboot/poweroff path so that every filesystem's unbind() logic runs
 *   (e.g. metadata a filesystem only writes at unmount), which a bare
 *   sync() does not reach.
 *
 *   foreach_mountpoint() with readonly=false holds the inode write lock for
 *   whole traversal; nx_umount2() then re-takes the write lock inside the
 *   callback, which is safe because the NuttX rwsem is recursive for the
 *   current writer (holder == tid).  Holding one lock across the (now
 *   bounded) filesystem operations also serializes the whole teardown, which
 *   is exactly what the reboot path wants.
 *
 *   A single traversal unmounts every mountpoint: the handler unmounts the
 *   inode it is handed and returns 0 to continue.  The traversal core
 *   snapshots each inode's sibling/child links before the callback, so
 *   freeing the current inode from nx_umount2() is safe, and a mountpoint
 *   that cannot be unmounted is simply left in the tree and stepped over.
 *
 ****************************************************************************/

void umount_all(void)
{
  foreach_mountpoint(umount_all_handler, NULL, false);
}

#endif /* CONFIG_DISABLE_MOUNTPOINT */
