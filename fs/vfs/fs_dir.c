/****************************************************************************
 * fs/vfs/fs_dir.c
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

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <limits.h>

#include <nuttx/kmalloc.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/lib/lib.h>

#include "inode/inode.h"
#include "fs_heap.h"
#include "vfs.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* For the root pseudo-file system, we need retain only the 'next' inode
 * need for the next readdir() operation. We hold a reference on this
 * inode so we know that it will persist until closedir is called.
 */

struct fs_pseudodir_s
{
  struct fs_dirent_s dir;
  FAR struct inode *next;
};

/****************************************************************************
 * Private Functions Prototypes
 ****************************************************************************/

static int     dir_open(FAR struct file *filep);
static int     dir_close(FAR struct file *filep);
static ssize_t dir_read(FAR struct file *filep, FAR char *buffer,
                        size_t buflen);
static off_t   dir_seek(FAR struct file *filep, off_t offset, int whence);
static int     dir_ioctl(FAR struct file *filep, int cmd, unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_dir_fileops =
{
  dir_open,   /* open */
  dir_close,  /* close */
  dir_read,   /* read */
  NULL,       /* write */
  dir_seek,   /* seek */
  dir_ioctl,  /* ioctl */
};

static DEFINE_PER_CPU_BMP(struct inode, g_dir_inode) =
{
  NULL,
  NULL,
  NULL,
  1,
  0,
  { &g_dir_fileops },
};
#define g_dir_inode this_cpu_var_bmp(g_dir_inode)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: open_pathcache
 *
 * Description:
 *   Open a directory of a mountpoint that caches by path.  The cache key is
 *   the canonical absolute path, so resolve it here; other mountpoints do
 *   not need it.
 *
 ****************************************************************************/

#if !defined(CONFIG_DISABLE_MOUNTPOINT) && defined(CONFIG_FS_PATHCACHE)
static int open_pathcache(FAR struct inode *inode, FAR const char *relpath,
                          FAR struct fs_dirent_s **dir)
{
  FAR char *path;
  FAR char *abspath;
  int ret;

  path = lib_get_pathbuffer();
  if (path == NULL)
    {
      return -ENOMEM;
    }

  abspath = lib_get_pathbuffer();
  if (abspath == NULL)
    {
      lib_put_pathbuffer(path);
      return -ENOMEM;
    }

  ret = inode_getpath(inode, path, PATH_MAX);
  if (ret >= 0)
    {
      strlcat(path, relpath, PATH_MAX);
      strlcat(path, "/", PATH_MAX);
      ret = lib_realpath(path, abspath, true) < 0 ? -ENOENT :
            pathcache_opendir(inode, relpath, dir, abspath);
    }

  lib_put_pathbuffer(abspath);
  lib_put_pathbuffer(path);
  return ret;
}
#endif

/****************************************************************************
 * Name: open_mountpoint
 *
 * Description:
 *   Handle the case where the inode to be opened is within a mountpoint.
 *
 * Input Parameters:
 *   inode -- the inode of the mountpoint to open
 *   relpath -- the relative path within the mountpoint to open
 *   dir -- the dirent structure to be initialized
 *
 * Returned Value:
 *   On success, 0 is returned; Otherwise, a negative errno is returned.
 *
 ****************************************************************************/

#ifndef CONFIG_DISABLE_MOUNTPOINT
static int open_mountpoint(FAR struct inode *inode, FAR const char *relpath,
                           FAR struct fs_dirent_s **dir)
{
  int ret;

  /* The inode itself as the 'root' of mounted volume. The actually
   * directory is at relpath into the mounted filesystem.
   *
   * Verify that the mountpoint inode supports the opendir() method.
   */

  if (inode->u.i_mops == NULL || inode->u.i_mops->opendir == NULL ||
      inode->u.i_mops->readdir == NULL)
    {
      return -ENOSYS;
    }

#ifdef CONFIG_FS_PATHCACHE
  if (INODE_IS_PATHCACHE(inode))
    {
      ret = open_pathcache(inode, relpath, dir);
    }
  else
#endif
    {
      ret = inode->u.i_mops->opendir(inode, relpath, dir);
      if (ret >= 0)
        {
          /* Not all filesystems zero their dirent (littlefs uses malloc),
           * so initialize fd_pathcache explicitly.
           */

          (*dir)->fd_pathcache = false;
        }
    }

  if (ret >= 0)
    {
      (*dir)->fd_root = inode;
    }

  return ret;
}

/****************************************************************************
 * Name: close_mountpoint
 *
 * Description:
 *   Handle the case where the inode to be closed is within a mountpoint.
 *
 * Input Parameters:
 *   inode -- the inode of the mountpoint to close
 *   dir -- the dirent structure to be closed
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void close_mountpoint(FAR struct inode *inode,
                             FAR struct fs_dirent_s *dir)
{
#ifdef CONFIG_FS_PATHCACHE
  if (dir->fd_pathcache)
    {
      pathcache_closedir(inode, dir);
      return;
    }
#endif

  if (inode->u.i_mops != NULL && inode->u.i_mops->closedir != NULL)
    {
      inode->u.i_mops->closedir(inode, dir);
    }
}
#endif

/****************************************************************************
 * Name: open_pseudodir
 *
 * Description:
 *   Handle the case where the inode to be opened is within the top-level
 *   pseudo-file system.
 *
 * Input Parameters:
 *   inode -- the inode of the mountpoint to open
 *   dir -- the dirent structure to be initialized
 *
 * Returned Value:
 *   On success, 0 is returned; Otherwise, a negative errno is returned.
 *
 ****************************************************************************/

static int open_pseudodir(FAR struct inode *inode,
                          FAR struct fs_dirent_s **dir)
{
  FAR struct fs_pseudodir_s *pdir;

  pdir = fs_heap_zalloc(sizeof(*pdir));
  if (pdir == NULL)
    {
      return -ENOMEM;
    }

  *dir              = &pdir->dir;
  pdir->dir.fd_root = inode;          /* Save the inode where we start */

  /* A concurrent unlink may free i_child between the read and the addref */

  inode_lock();
  pdir->next        = inode->i_child; /* This next node for readdir */
  inode_addref(pdir->next);
  inode_unlock();
  return 0;
}

/****************************************************************************
 * Name: close_pseudodir
 *
 * Description:
 *   Handle the case where the inode to be closed is within the top-level
 *   pseudo-file system.
 *
 * Input Parameters:
 *   dir -- the dirent structure to be closed
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void close_pseudodir(FAR struct fs_dirent_s *dir)
{
  FAR struct fs_pseudodir_s *pdir = (FAR struct fs_pseudodir_s *)dir;

  if (pdir->next != NULL)
    {
      inode_release(pdir->next);
    }

  fs_heap_free(pdir);
}

/****************************************************************************
 * Name: seek_pseudodir
 ****************************************************************************/

static off_t seek_pseudodir(FAR struct file *filep, off_t offset)
{
  FAR struct fs_pseudodir_s *pdir = filep->f_priv;
  FAR struct inode *curr;
  FAR struct inode *prev;
  off_t pos;

  if (offset < 0)
    {
      return -EINVAL;
    }

  /* Determine a starting point for the seek. If the seek
   * is "forward" from the current position, then we will
   * start at the current position. Otherwise, we will
   * "rewind" to the root dir.
   */

  inode_lock();

  if (offset < filep->f_pos)
    {
      pos  = 0;
      curr = pdir->dir.fd_root->i_child;
    }
  else
    {
      pos  = filep->f_pos;
      curr = pdir->next;
    }

  /* Traverse the peer list starting at the 'root' of the
   * the list until we find the node at 'offset". If devices
   * are being registered and unregistered, then this can
   * be a very unpredictable operation.
   */

  for (; curr != NULL && pos != offset; pos++, curr = curr->i_peer)
    {
    }

  /* Now get the inode to visit next time that readdir() is called */

  prev = pdir->next;

  /* The next node to visit (might be null) */

  pdir->next = curr;
  if (curr != NULL)
    {
      /* Increment the reference count on this next node */

      atomic_add(&curr->i_crefs, 1);
    }

  inode_unlock();

  if (prev != NULL)
    {
      inode_release(prev);
    }

  return pos;
}

/****************************************************************************
 * Name: seek_mountptdir
 ****************************************************************************/

#ifndef CONFIG_DISABLE_MOUNTPOINT
static off_t seek_mountptdir(FAR struct file *filep, off_t offset)
{
  FAR struct fs_dirent_s *dir = filep->f_priv;
  FAR struct inode *inode = dir->fd_root;
  struct dirent entry;
  off_t pos;

  if (offset < 0)
    {
      return -EINVAL;
    }

  /* Determine a starting point for the seek. If the seek
   * is "forward" from the current position, then we will
   * start at the current position. Otherwise, we will
   * "rewind" to the root dir.
   */

  if (offset < filep->f_pos)
    {
      #ifdef CONFIG_FS_PATHCACHE
      if (dir->fd_pathcache)
        {
          pathcache_rewinddir(inode, dir);
          pos = 0;
        }
      else
#endif
      if (inode->u.i_mops->rewinddir != NULL)
        {
          int ret = inode->u.i_mops->rewinddir(inode, dir);

          if (ret < 0)
            {
              return ret;
            }

          pos = 0;
        }
      else
        {
          return -ENOTSUP;
        }
    }
  else
    {
      pos = filep->f_pos;
    }

  /* This is a brute force approach... we will just read
   * directory entries until we are at the desired position.
   */

  while (pos < offset)
    {
      int ret;

      #ifdef CONFIG_FS_PATHCACHE
      if (dir->fd_pathcache)
        {
          ret = pathcache_readdir(inode, dir, &entry);
        }
      else
#endif
        {
          ret = inode->u.i_mops->readdir(inode, dir, &entry);
        }

      if (ret < 0)
        {
          if (ret == -ENOENT)
            {
              break;
            }

          return ret;
        }

      /* Increment the position on each successful read */

      pos++;
    }

  return offset;
}
#endif

/****************************************************************************
 * Name: read_pseudodir
 ****************************************************************************/

static int read_pseudodir(FAR struct fs_dirent_s *dir,
                          FAR struct dirent *entry)
{
  FAR struct fs_pseudodir_s *pdir = (FAR struct fs_pseudodir_s *)dir;
  FAR struct inode *next;
  FAR struct inode *prev;

  /* Hold the lock while the entry is used: a concurrent unregister may
   * unlink and free it.
   */

  inode_lock();

  next = pdir->next;

  /* Check if we are at the end of the list */

  if (next == NULL)
    {
      /* End of file and error conditions are not distinguishable with
       * readdir. Here we return -ENOENT to signal the end of the directory.
       */

      inode_unlock();
      return -ENOENT;
    }

  /* Copy the inode name into the dirent structure.
   * If it's a hardlink, we should get the name of hardlink itself,
   * not the target file name.
   * But other information like type should be based on the target file.
   * So we put this line before the INODE_IS_HARDLINK() check.
   */

  strlcpy(entry->d_name, next->i_name, sizeof(entry->d_name));

#ifdef CONFIG_FS_LINKS
  if (INODE_IS_HARDLINK(next))
    {
      DEBUGASSERT(next->i_private != NULL);
      next = next->i_private;
    }
#endif

  /* If the node has file operations, we will say that it is a file. */

  entry->d_type = DTYPE_UNKNOWN;
  if (next->u.i_ops != NULL)
    {
#ifndef CONFIG_DISABLE_MOUNTPOINT
      if (INODE_IS_BLOCK(next))
        {
          entry->d_type = DTYPE_BLK;
        }
      else if (INODE_IS_MTD(next))
        {
          entry->d_type = DTYPE_MTD;
        }
      else if (INODE_IS_MOUNTPT(next))
        {
          entry->d_type = DTYPE_DIRECTORY;
        }
      else
#endif
#ifdef CONFIG_FS_LINKS
      if (INODE_IS_SOFTLINK(next))
        {
          entry->d_type = DTYPE_LINK;
        }
      else
#endif
      if (INODE_IS_DRIVER(next))
        {
          entry->d_type = DTYPE_CHR;
        }
      else if (INODE_IS_NAMEDSEM(next))
        {
          entry->d_type = DTYPE_SEM;
        }
      else if (INODE_IS_MQUEUE(next))
        {
          entry->d_type = DTYPE_MQ;
        }
      else if (INODE_IS_SHM(next))
        {
          entry->d_type = DTYPE_SHM;
        }
      else if (INODE_IS_PIPE(next))
        {
          entry->d_type = DTYPE_FIFO;
        }
    }

  /* If the node has child node(s) or no operations, then we will say that
   * it is a directory rather than a special file. NOTE: that the node can
   * be both!
   */

  if (next->i_child != NULL ||
      next->u.i_ops == NULL)
    {
      entry->d_type = DTYPE_DIRECTORY;
    }

  entry->d_ino = pdir->next->i_ino;

  /* Now get the inode to visit next time that readdir() is called */

  prev       = pdir->next;
  pdir->next = prev->i_peer; /* The next node to visit */

  if (pdir->next != NULL)
    {
      /* Increment the reference count on this next node */

      atomic_add(&pdir->next->i_crefs, 1);
    }

  inode_unlock();

  if (prev != NULL)
    {
      inode_release(prev);
    }

  return 0;
}

static int dir_open(FAR struct file *filep)
{
  FAR struct fs_dirent_s *dir = filep->f_priv;

  return dir_allocate(filep, dir->fd_path);
}

static int dir_close(FAR struct file *filep)
{
  FAR struct fs_dirent_s *dir = filep->f_priv;
  FAR struct inode *inode = dir->fd_root;
  FAR char *relpath = dir->fd_path;

  /* This is the 'root' inode of the directory. This means different
   * things with different filesystems.
   */

#ifndef CONFIG_DISABLE_MOUNTPOINT
  /* The way that we handle the close operation depends on what kind of
   * root inode we have open.
   */

  if (INODE_IS_MOUNTPT(inode))
    {
      close_mountpoint(inode, dir);
    }
  else
#endif
    {
      close_pseudodir(dir);
    }

  /* Release our references on the contained 'root' inode */

  inode_release(inode);
  fs_heap_free(relpath);
  return OK;
}

static ssize_t dir_read(FAR struct file *filep, FAR char *buffer,
                        size_t buflen)
{
  FAR struct fs_dirent_s *dir = filep->f_priv;
  FAR struct dirent *entry = (FAR struct dirent *)buffer;
#ifndef CONFIG_DISABLE_MOUNTPOINT
  FAR struct inode *inode = dir->fd_root;
#endif
  int ret;

  /* Verify that we were provided with a valid directory structure */

  if (buffer == NULL || buflen < sizeof(struct dirent))
    {
      return -EINVAL;
    }

  /* A file system that has no file serial numbers leaves d_ino alone */

  entry->d_ino = 0;

  /* The way we handle the readdir depends on the type of inode
   * that we are dealing with.
   */

#ifndef CONFIG_DISABLE_MOUNTPOINT
  if (INODE_IS_MOUNTPT(inode))
    {
#ifdef CONFIG_FS_PATHCACHE
      if (dir->fd_pathcache)
        {
          ret = pathcache_readdir(inode, dir, entry);
        }
      else
#endif
        {
          ret = inode->u.i_mops->readdir(inode, dir, entry);
        }
    }
  else
#endif
    {
      /* The node is part of the root pseudo file system */

      ret = read_pseudodir(dir, entry);
#ifdef CONFIG_PSEUDOFS_ATTRIBUTES
      nxclock_gettime(CLOCK_REALTIME, &dir->fd_root->i_atime);
#endif
    }

  /* ret < 0 is an error. Special case: ret = -ENOENT is end of file */

  if (ret < 0)
    {
      if (ret == -ENOENT)
        {
          ret = 0;
        }

      return ret;
    }

  /* Programs skip an entry with d_ino 0 as a deleted one.  Give it a hash
   * of its path instead.
   */

  if (entry->d_ino == 0)
    {
      entry->d_ino = inode_hash(inode_hash(INODE_HASH_INIT, dir->fd_path),
                                entry->d_name);
    }

  filep->f_pos++;
  return sizeof(struct dirent);
}

static off_t dir_seek(FAR struct file *filep, off_t offset, int whence)
{
  off_t pos = 0;

  /* The way we handle the readdir depends on the type of inode
   * that we are dealing with.
   */

  if (whence == SEEK_SET)
    {
#ifndef CONFIG_DISABLE_MOUNTPOINT
      FAR struct fs_dirent_s *dir = filep->f_priv;

      if (INODE_IS_MOUNTPT(dir->fd_root))
        {
          pos = seek_mountptdir(filep, offset);
        }
      else
#endif
        {
          pos = seek_pseudodir(filep, offset);
        }
    }
  else if (whence == SEEK_CUR)
    {
      return filep->f_pos;
    }
  else
    {
      return -EINVAL;
    }

  if (pos >= 0)
    {
      filep->f_pos = pos;
    }

  return pos;
}

static int dir_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct fs_dirent_s *dir = filep->f_priv;
  int ret = -ENOTTY;

#ifndef CONFIG_DISABLE_MOUNTPOINT
  /* If this directory belongs to a mounted volume whose file system offers
   * volume-wide commands, give it the first chance:  it is the one route to
   * them that does not require an unrelated file to be open.  Anything the
   * file system does not recognize falls through to the VFS defaults.
   */

  if (INODE_IS_MOUNTPT(dir->fd_root) &&
      dir->fd_root->u.i_mops != NULL &&
      dir->fd_root->u.i_mops->ioctldir != NULL)
    {
      ret = dir->fd_root->u.i_mops->ioctldir(dir->fd_root, dir, cmd, arg);
    }
#endif

  if (ret == -ENOTTY)
    {
      if (cmd == FIOC_FILEPATH)
        {
          strlcpy((FAR char *)(uintptr_t)arg, dir->fd_path, PATH_MAX);
          ret = OK;
        }
      else if (cmd == BIOC_FLUSH)
        {
          ret = OK;
        }
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dir_allocate
 *
 * Description:
 *   Allocate a directory instance and bind it to f_priv of filep.
 *
 ****************************************************************************/

int dir_allocate(FAR struct file *filep, FAR const char *relpath)
{
  FAR struct fs_dirent_s *dir;
  FAR struct inode *inode = filep->f_inode;
  FAR const char *last;
  FAR char *path_prefix;
  size_t len;
  int ret;

  path_prefix = lib_get_pathbuffer();
  if (path_prefix == NULL)
    {
      return -ENOMEM;
    }

  /* Is this a node in the pseudo filesystem? Or a mountpoint? */

#ifndef CONFIG_DISABLE_MOUNTPOINT
  if (INODE_IS_MOUNTPT(inode))
    {
      /* Open the directory at the relative path */

      ret = open_mountpoint(inode, relpath, &dir);
      if (ret < 0)
        {
          lib_put_pathbuffer(path_prefix);
          return ret;
        }
    }
  else
#endif
    {
      ret = open_pseudodir(inode, &dir);
      if (ret < 0)
        {
          lib_put_pathbuffer(path_prefix);
          return ret;
        }
    }

  /* inode_getpath() already ends a mountpoint with '/', so only add the
   * separator when the path does not end with one.
   */

  inode_getpath(inode, path_prefix, PATH_MAX);
  last = *relpath != '\0' ? relpath : path_prefix;
  len  = strlen(last);
  ret  = fs_heap_asprintf(&dir->fd_path, "%s%s%s", path_prefix, relpath,
                          len > 0 && last[len - 1] == '/' ? "" : "/");
  lib_put_pathbuffer(path_prefix);
  if (ret < 0)
    {
      dir->fd_path = NULL;
      goto errout;
    }

  filep->f_inode = &g_dir_inode;
  filep->f_priv  = dir;
  inode_addref(&g_dir_inode);
  return ret;

errout:
#ifndef CONFIG_DISABLE_MOUNTPOINT
  if (INODE_IS_MOUNTPT(inode))
    {
      close_mountpoint(inode, dir);
    }
  else
#endif
    {
      close_pseudodir(dir);
    }

  return ret;
}

/****************************************************************************
 * Name: dir_fstat
 *
 * Description:
 *   fstat() of a file descriptor that open() returned for a directory.
 *   Such a descriptor has a stand-in inode, so stat the directory itself
 *   by its path.
 *
 * Returned Value:
 *   Zero (OK) on success, a negated errno value on failure, or -ENOTTY if
 *   filep is not a directory opened with open().
 *
 ****************************************************************************/

int dir_fstat(FAR struct file *filep, FAR struct stat *buf)
{
  FAR struct fs_dirent_s *dir;

  if (filep->f_inode != &g_dir_inode)
    {
      return -ENOTTY;
    }

  dir = filep->f_priv;
  return nx_stat(dir->fd_path, buf, 1);
}

/****************************************************************************
 * Name: dir_isdirectory
 *
 * Description:
 *   Return true if filep is a directory opened with open().
 *
 ****************************************************************************/

bool dir_isdirectory(FAR struct file *filep)
{
  return filep->f_inode == &g_dir_inode;
}
