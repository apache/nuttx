/****************************************************************************
 * fs/vfs/fs_rename.c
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
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <unistd.h>

#include <nuttx/fs/fs.h>
#include <nuttx/lib/lib.h>

#include "inode/inode.h"
#include "vfs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#undef FS_HAVE_RENAME
#if !defined(CONFIG_DISABLE_MOUNTPOINT) || !defined(CONFIG_DISABLE_PSEUDOFS_OPERATIONS)
#  define FS_HAVE_RENAME 1
#endif

#ifdef FS_HAVE_RENAME

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rename_isdot
 ****************************************************************************/

static bool rename_isdot(FAR const char *path)
{
  size_t len = strlen(path);

  while (len > 1 && path[len - 1] == '/')
    {
      len--;
    }

  if (len > 0 && path[len - 1] == '.')
    {
      len--;
      if (len > 0 && path[len - 1] == '.')
        {
          len--;
        }

      return len == 0 || path[len - 1] == '/';
    }

  return false;
}

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
/****************************************************************************
 * Name: pseudorename
 *
 * Description:
 *   Rename an inode in the pseudo file system
 *
 ****************************************************************************/

static int pseudorename(FAR const char *oldpath, FAR struct inode *oldinode,
                        FAR struct inode *oldparent,
                        FAR const char *newpath)
{
  struct inode_search_s newdesc;
  FAR struct inode *unlinked = NULL;
  FAR struct inode *newinode;
  FAR struct inode *child;
  FAR struct inode *parent;
  bool isdir = INODE_IS_PSEUDODIR(oldinode);
#ifdef CONFIG_FS_LINKS
  FAR struct inode *target = oldinode;
#endif
  int ret;

  /* Hold the inode tree lock across resolve / permission checks / mutate
   * so symbolic links cannot be swapped between check and use.
   * Destination parent permissions are enforced by inode_reserve().
   */

  inode_lock();

  ret = inode_search_setup(&newdesc, newpath, true);
  if (ret < 0)
    {
      goto errout_with_lock;
    }

  /* Ancestor X_OK was already checked by rename() via
   * inode_checkpathperm(oldinode, ...).  Still require parent W_OK here
   * under the tree lock before mutating.
   */

  ret = inode_checkperm(oldparent, W_OK);
  if (ret < 0)
    {
      goto errout_with_newsearch;
    }

  /* Path aliases must be resolved before checking directory ancestry. */

  ret = inode_search(&newdesc, &newinode);
  if (ret < 0 && ret != -ENOENT)
    {
      goto errout_with_newsearch;
    }

  if (isdir)
    {
      for (parent = newdesc.parent; parent != NULL;
           parent = parent->i_parent)
        {
          if (parent == oldinode)
            {
              ret = -EINVAL;
              goto errout_with_newsearch;
            }
        }
    }

  /* POSIX permits replacing a file or an empty directory. */

  if (ret >= 0)
    {
      FAR struct inode *oldtarget = oldinode;
      FAR struct inode *newtarget = newinode;

      /* We found it.  Get the search results */

      DEBUGASSERT(newinode != NULL);

#ifdef CONFIG_FS_LINKS
      if (INODE_IS_HARDLINK(oldtarget))
        {
          oldtarget = oldtarget->i_private;
        }

      if (INODE_IS_HARDLINK(newtarget))
        {
          newtarget = newtarget->i_private;
        }
#endif

      /* POSIX requires both names to remain when they refer to the same
       * file.  No entry moves, so no rename notification should be sent.
       */

      if (oldtarget == newtarget)
        {
          inode_search_release(&newdesc);
          inode_unlock();
          return OK;
        }

#ifndef CONFIG_DISABLE_MOUNTPOINT
      /* Make sure that the old path does not lie on a mounted volume. */

      if (INODE_IS_MOUNTPT(newinode))
        {
          ret = -EXDEV;
          goto errout_with_newsearch;
        }
#endif

      if (INODE_IS_PSEUDODIR(newinode))
        {
          if (!isdir)
            {
              ret = -EISDIR;
              goto errout_with_newsearch;
            }

          if (newinode->i_child != NULL)
            {
              ret = -ENOTEMPTY;
              goto errout_with_newsearch;
            }
        }
      else if (isdir)
        {
          ret = -ENOTDIR;
          goto errout_with_newsearch;
        }

      /* Hold the node that the new name refers to while the name goes */

      unlinked = newtarget;
      inode_addref(unlinked);

      ret = inode_remove(newpath);
      if ((ret < 0 && ret != -EBUSY) || unlinked->i_parent != NULL ||
          INODE_HAS_LINKS(unlinked))
        {
          /* The node keeps a name: nothing to notify */

          inode_release(unlinked);
          unlinked = NULL;
        }

      if (ret < 0 && ret != -EBUSY)
        {
          goto errout_with_newsearch;
        }

#ifdef CONFIG_FS_NOTIFY
      notify_unlink(newpath);
#endif
    }

  /* Create a new, empty inode at the destination location.
   * NOTE that the new inode will be created with a reference count
   * of  zero.
   */

  ret = inode_reserve(newpath, 0777, &newinode);
  if (ret < 0)
    {
      goto errout_with_newsearch;
    }

  /* Copy the inode state from the old inode to the newly allocated inode */

  newinode->i_child   = oldinode->i_child;   /* Link to lower level inode */
  newinode->i_flags   = oldinode->i_flags;   /* Flags for inode */
  newinode->u.i_ops   = oldinode->u.i_ops;   /* Inode operations */
  newinode->i_ino     = oldinode->i_ino;
  newinode->i_mode    = oldinode->i_mode;    /* Access mode flags */
#ifdef CONFIG_PSEUDOFS_ATTRIBUTES
  newinode->i_owner   = oldinode->i_owner;   /* Owner */
  newinode->i_group   = oldinode->i_group;   /* Group */
  newinode->i_atime   = oldinode->i_atime;   /* Time of last access */
  newinode->i_mtime   = oldinode->i_mtime;   /* Time of last modification */
  newinode->i_ctime   = oldinode->i_ctime;   /* Time of last status change */
#endif
  newinode->i_private = oldinode->i_private; /* Per inode driver private data */

#ifdef CONFIG_FS_LINKS
  /* A hard link, and a node that a hard link names, keep their node: the
   * new name is one more hard link to it.  A copy of the node would leave
   * the other hard links on the old node.
   */

  if (INODE_IS_HARDLINK(oldinode))
    {
      target = oldinode->i_private;
    }

  if (!isdir && (target != oldinode || INODE_HAS_LINKS(oldinode)))
    {
      INODE_SET_HARDLINK(newinode);
      newinode->u.i_ops   = NULL;
      newinode->i_private = target;
      atomic_add(&target->i_crefs, INODE_NLINK_INC);
    }
  else
    {
      /* Prevent the link target string from being deallocated.  The
       * pointer to the allocated link target path was copied above (under
       * the guise of u.i_ops).  Now we must nullify the u.i_link pointer so
       * that it is not deallocated when inode_free() is (eventually called.
       */

      oldinode->u.i_link = NULL;
    }
#endif

  /* We now have two copies of the inode.  One with a reference count of
   * zero (the new one), and one that may have multiple references
   * including one by this logic (the old one)
   *
   * Remove the old inode.  Because we hold a reference count on the
   * inode, it will not be deleted now.  It will be deleted when all of
   * the references to the inode have been released (perhaps when
   * inode_release() is called in remove()).  inode_remove() should return
   * -EBUSY to indicate that the inode was not deleted now.
   */

  ret = inode_remove(oldpath);
  if (ret < 0 && ret != -EBUSY)
    {
      /* Remove the new node we just recreated */

      inode_remove(newpath);
      goto errout_with_newsearch;
    }

  /* Children must not retain a parent that will be freed when the old
   * directory's last reference is released.
   */

  for (child = newinode->i_child; child != NULL; child = child->i_peer)
    {
      child->i_parent = newinode;
    }

  /* Remove all of the children from the unlinked inode */

  oldinode->i_child  = NULL;
  oldinode->i_parent = NULL;
  ret = OK;

errout_with_newsearch:
  inode_search_release(&newdesc);

errout_with_lock:
  inode_unlock();

  if (unlinked != NULL)
    {
      /* The new name was the last name of the node that it referred to.
       * Notify its driver after inode_unlock(), as nx_unlink() does.
       */

      inode_unlink_notify(unlinked);
      inode_release(unlinked);
    }

#ifdef CONFIG_FS_NOTIFY
  if (ret >= 0)
    {
      notify_rename(oldpath, newpath, isdir);
    }
#endif

  /* A current directory at or below the directory follows it */

  if (ret >= 0 && isdir)
    {
      fs_cwd_renamed(oldpath, newpath);
    }

  return ret;
}

#endif /* CONFIG_DISABLE_PSEUDOFS_OPERATIONS */

/****************************************************************************
 * Name: mountptrename
 *
 * Description:
 *   Rename a file residing on a mounted volume.
 *
 ****************************************************************************/

#ifndef CONFIG_DISABLE_MOUNTPOINT
static int mountptrename(FAR const char *oldpath, FAR struct inode *oldinode,
                         FAR const char *oldrelpath, FAR const char *newpath)
{
  struct inode_search_s newdesc;
  FAR struct inode *newinode;
  FAR const char *newrelpath;
  bool newexists = false;
  bool newisdir = false;
  bool oldisdir = false;
  int ret;

  DEBUGASSERT(oldinode->u.i_mops);

  /* Get an inode for the new relpath -- it should lie on the same
   * mountpoint
   */

  ret = inode_search_setup(&newdesc, newpath, true);
  if (ret < 0)
    {
      return ret;
    }

  ret = inode_find(&newdesc, &newinode);
  if (ret < 0)
    {
      /* There is no mountpoint that includes in this path */

      goto errout_with_newsearch;
    }

  /* Get the search results */

  newrelpath = newdesc.relpath;
  DEBUGASSERT(newinode != NULL && newrelpath != NULL);

  /* Verify that the two paths lie on the same mountpoint inode */

  if (oldinode != newinode)
    {
      ret = -EXDEV;
      goto errout_with_newinode;
    }

  /* If oldrelpath and newrelpath are the same, then this is an attempt
   * to move the directory entry onto itself.  Let's not but say we did.
   */

  if (strcmp(oldrelpath, newrelpath) == 0)
    {
      ret = OK;
      goto errout_with_newinode; /* Same name, this is not an error case. */
    }

  /* Does a directory entry already exist at the 'newrelpath'?  And is it
   * not the same directory entry that we are moving?
   *
   * The rename replaces a regular file or an empty directory at the
   * newrelpath.  It fails with ENOTEMPTY for a non-empty directory.
   */

#ifdef CONFIG_FS_LINKS
  if (oldinode->u.i_mops->lstat != NULL || oldinode->u.i_mops->stat != NULL)
#else
  if (oldinode->u.i_mops->stat != NULL)
#endif
    {
      struct stat oldbuf;
      struct stat newbuf;

      /* Zero the buffers first, as nx_stat() does.  Mountpoint stat methods
       * are not required to fill every field, and the identity check below
       * relies on st_dev and st_ino being zero when not populated.
       */

      memset(&oldbuf, 0, sizeof(oldbuf));
      memset(&newbuf, 0, sizeof(newbuf));

#ifdef CONFIG_FS_LINKS
      /* Use lstat if available to avoid dereferencing symlinks */

      if (oldinode->u.i_mops->lstat)
        {
          ret = oldinode->u.i_mops->lstat(oldinode, oldrelpath, &oldbuf);
        }
      else
#endif
        {
          ret = oldinode->u.i_mops->stat(oldinode, oldrelpath, &oldbuf);
        }

      if (ret < 0)
        {
          goto errout_with_newinode;
        }

      oldisdir = S_ISDIR(oldbuf.st_mode);

      /* It is an error to rename a directory into one of its own
       * subdirectories (new is below old), whether new exists or not.
       */

      if (oldisdir)
        {
          size_t oldlen = strlen(oldrelpath);

          if (strncmp(newrelpath, oldrelpath, oldlen) == 0 &&
              newrelpath[oldlen] == '/')
            {
              ret = -EINVAL;
              goto errout_with_newinode;
            }
        }

#ifdef CONFIG_FS_LINKS
      /* Use lstat if available to avoid dereferencing symlinks */

      if (oldinode->u.i_mops->lstat)
        {
          ret = oldinode->u.i_mops->lstat(oldinode, newrelpath, &newbuf);
        }
      else
#endif
        {
          ret = oldinode->u.i_mops->stat(oldinode, newrelpath, &newbuf);
        }

      if (ret >= 0)
        {
          /* If old and new refer to the same file (same st_dev and
           * st_ino), POSIX requires rename() to return success without
           * doing anything.  Both names must remain intact.
           *
           * Guard: only trust st_ino when it is non-zero.  Several
           * filesystems (tmpfs, littlefs, fat) do not populate st_ino,
           * leaving it 0 for every file.  Without this guard, any two
           * distinct files would be mistaken for hard links to the same
           * inode, causing rename() to skip the actual operation.
           */

          if (oldbuf.st_ino != 0 &&
              oldbuf.st_dev == newbuf.st_dev &&
              oldbuf.st_ino == newbuf.st_ino)
            {
              ret = OK;
              goto errout_with_newinode;
            }

          newisdir = S_ISDIR(newbuf.st_mode);

          /* Is the new path a directory? */

          if (newisdir)
            {
              /* It is an error to rename a file to a directory */

              if (!oldisdir)
                {
                  ret = -EISDIR;
                  goto errout_with_newinode;
                }
            }
          else
            {
              /* No.. newrelpath must refer to a regular file. */

              if (oldisdir)
                {
                  /* It is an error to rename a directory to a file */

                  ret = -ENOTDIR;
                  goto errout_with_newinode;
                }
            }

          newexists = true;
        }
    }

  /* A file system without the rename method cannot rename.  Check this
   * after the paths, so that EXDEV and ENOENT come first.
   */

  if (oldinode->u.i_mops->rename == NULL)
    {
      ret = -EPERM;
      goto errout_with_newinode;
    }

  /* Perform the rename operation using the relative paths at the common
   * mountpoint.  The file system replaces an existing newrelpath in one
   * step if it can.
   */

#ifdef CONFIG_FS_PATHCACHE
  if (INODE_IS_PATHCACHE(oldinode))
    {
      pathcache_remove(oldpath, PATHCACHE_SUBTREE | PATHCACHE_SELF |
                                PATHCACHE_PARENT);
      pathcache_remove(newpath, PATHCACHE_SUBTREE | PATHCACHE_SELF |
                                PATHCACHE_PARENT);
    }
#endif

  ret = oldinode->u.i_mops->rename(oldinode, oldrelpath, newrelpath);
  if (ret < 0 && newexists)
    {
      int ret2 = ret;

      /* It cannot.  Remove newrelpath first, then rename again.  If the
       * removal fails, return the error of the rename.
       */

      if (newisdir && oldinode->u.i_mops->rmdir)
        {
          ret2 = oldinode->u.i_mops->rmdir(oldinode, newrelpath);
#ifdef CONFIG_FS_PATHCACHE
          if (ret2 >= 0 && INODE_IS_PATHCACHE(oldinode))
            {
              pathcache_remove(newpath, PATHCACHE_SUBTREE | PATHCACHE_SELF |
                                        PATHCACHE_PARENT);
            }
#endif
        }
      else if (!newisdir && oldinode->u.i_mops->unlink)
        {
          ret2 = oldinode->u.i_mops->unlink(oldinode, newrelpath);
#ifdef CONFIG_FS_PATHCACHE
          if (ret2 >= 0 && INODE_IS_PATHCACHE(oldinode))
            {
              pathcache_remove(newpath, PATHCACHE_SELF | PATHCACHE_PARENT);
            }
#endif

#ifdef CONFIG_FS_NOTIFY
          if (ret2 >= 0)
            {
              notify_unlink(newrelpath);
            }
#endif
        }

      if (ret2 >= 0)
        {
          ret = oldinode->u.i_mops->rename(oldinode, oldrelpath,
                                           newrelpath);
        }
    }

#ifdef CONFIG_FS_NOTIFY
  if (ret >= 0)
    {
      notify_rename(oldpath, newpath, oldisdir);
    }
#endif

  /* A current directory at or below the directory follows it */

  if (ret >= 0 && oldisdir)
    {
      fs_cwd_renamed(oldpath, newpath);
    }

#ifdef CONFIG_FS_PATHCACHE
  if (ret >= 0 && INODE_IS_PATHCACHE(oldinode))
    {
      /* Rename changes the cache key of the moved entry and the contents
       * of both parent directories: invalidate the entry and its subtree
       * plus both parents.
       */

      pathcache_remove(oldpath, PATHCACHE_SUBTREE | PATHCACHE_SELF |
                                PATHCACHE_PARENT);
      pathcache_remove(newpath, PATHCACHE_SUBTREE | PATHCACHE_SELF |
                                PATHCACHE_PARENT);
    }
#endif

errout_with_newinode:
  inode_release(newinode);

errout_with_newsearch:
  inode_search_release(&newdesc);

  return ret;
}
#endif /* CONFIG_DISABLE_MOUNTPOINT */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rename
 *
 * Description:
 *   Rename a file or directory.
 *
 ****************************************************************************/

int rename(FAR const char *oldpath, FAR const char *newpath)
{
  struct inode_search_s olddesc;
  FAR struct inode *oldinode;
  int ret;

  /* Ignore paths that are interpreted as the root directory which has no
   * name and cannot be moved
   */

  if (!oldpath || *oldpath == '\0' ||
      !newpath || *newpath == '\0')
    {
      ret = -ENOENT;
      goto errout;
    }

  /* Reject a final dot or dot-dot before lookup normalizes the
   * pathname for either a mounted file system or the pseudo FS.
   */

  if (rename_isdot(oldpath) || rename_isdot(newpath))
    {
      ret = -EINVAL;
      goto errout;
    }

  /* Get an inode that includes the oldpath */

  ret = inode_search_setup(&olddesc, oldpath, true);
  if (ret < 0)
    {
      goto errout;
    }

  ret = inode_find(&olddesc, &oldinode);
  if (ret < 0)
    {
      /* There is no inode that includes in this path */

      goto errout_with_oldsearch;
    }

  DEBUGASSERT(oldinode != NULL);

  ret = inode_checkpathperm(oldinode, INODE_PATH_AMODE(&olddesc), 0);
  if (ret < 0)
    {
      inode_release(oldinode);
      goto errout_with_oldsearch;
    }

#ifndef CONFIG_DISABLE_MOUNTPOINT
  /* Verify that the old inode is a valid mountpoint. */

  if (INODE_IS_MOUNTPT(oldinode) && *olddesc.relpath != '\0')
    {
      ret = mountptrename(oldpath, oldinode, olddesc.relpath, newpath);
    }
  else
#endif /* CONFIG_DISABLE_MOUNTPOINT */
    {
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
      ret = pseudorename(oldpath, oldinode, olddesc.parent, newpath);
#else
      ret = -EPERM;
#endif
    }

  inode_release(oldinode);

errout_with_oldsearch:
  inode_search_release(&olddesc);

errout:
  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return OK;
}

#endif /* FS_HAVE_RENAME */
