/****************************************************************************
 * fs/unionfs/fs_unionfs_writable.c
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

#include <sys/param.h>
#include <sys/types.h>
#include <sys/statfs.h>
#include <sys/stat.h>
#include <sys/mount.h>
#include <sys/uio.h>

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <fcntl.h>
#include <limits.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/lib/lib.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/fs/uio.h>
#include <nuttx/mutex.h>

#include "inode/inode.h"
#include "mount/mount.h"
#include "unionfs.h"
#include "fs_heap.h"

#if !defined(CONFIG_DISABLE_MOUNTPOINT) && defined(CONFIG_FS_UNIONFS_WRITABLE)

#define OVERLAYFS_COPY_BUFSIZE 512
#define OVERLAYFS_WHITEOUT     ".wh."
#define OVERLAYFS_OPAQUE       ".wh..wh..opq"
#define OVERLAYFS_TEMP         ".ovl."
#define OVERLAYFS_TEMP_LEN     (sizeof(OVERLAYFS_TEMP) + 10)
#define OVERLAYFS_TEMP_TRIES   16

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct overlayfs_dir_s
{
  struct fs_dirent_s fu_base;          /* Vfs directory structure */
  uint8_t fu_ndx;                      /* Index of file system */
  bool fu_eod;                         /* True: At end of directory */
  FAR char *fu_relpath;                /* Path being enumerated */
  FAR struct fs_dirent_s *fu_lower[2]; /* Contained filesystem dirents */
};

/* This structure describes the overlay file system */

struct overlayfs_inode_s
{
  struct unionfs_mountpt_s ui_fs[2]; /* Contained file systems */
  mutex_t ui_lock;                   /* Enforces exclusive access */
  unsigned int ui_nopen;             /* Number of open references */
  uint32_t ui_sequence;              /* Temporary name sequence */
  FAR char *ui_cleanup;              /* Unpublished or retired scratch */
  bool ui_cleanup_dir;               /* Scratch is a directory */
};

/* This structure describes one opened file */

struct overlayfs_file_s
{
  uint8_t uf_ndx;                   /* Filesystem index */
  FAR char *uf_path;                /* Visible path */
  FAR struct file uf_file;          /* Filesystem open file description */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Helper functions */

static ssize_t overlayfs_under_read(FAR const struct mountpt_operations *ops,
                                  FAR struct file *filep,
                                  FAR char *buffer, size_t buflen);
static ssize_t overlayfs_under_write(
                                  FAR const struct mountpt_operations *ops,
                                   FAR struct file *filep,
                                   FAR const char *buffer, size_t buflen);
static int     overlayfs_tryopendir(FAR struct inode *inode,
                                  FAR const char *relpath,
                                  FAR struct fs_dirent_s **dir);
static int     overlayfs_visible(FAR struct overlayfs_inode_s *oi,
                                 FAR const char *relpath,
                                 FAR uint8_t *index, FAR struct stat *buf);
static bool    overlayfs_hidden_name(FAR const char *name);
static int     overlayfs_whiteout(FAR struct overlayfs_inode_s *oi,
                                  FAR const char *relpath);
static int     overlayfs_dir_opaque(FAR struct overlayfs_inode_s *oi,
                                     FAR const char *relpath);
static int     overlayfs_copyup(FAR struct overlayfs_inode_s *oi,
                                FAR const char *relpath,
                                FAR const struct stat *st,
                                FAR struct file *opened,
                                FAR const struct stat *changes, int flags);
static int     overlayfs_ensure_parent(FAR struct overlayfs_inode_s *oi,
                                       FAR const char *relpath);
static int     overlayfs_promote(FAR struct file *filep,
                                 FAR struct overlayfs_file_s *of);
static int     overlayfs_create_whiteout(FAR struct overlayfs_inode_s *oi,
                                         FAR const char *relpath,
                                         FAR char **created);
static int     overlayfs_dir_empty(FAR struct inode *mountpt,
                                   FAR const char *relpath);

static void    overlayfs_destroy(FAR struct overlayfs_inode_s *ui);

/* Operations on opened files (with struct file) */

static int     overlayfs_open(FAR struct file *filep,
                            FAR const char *relpath,
                            int oflags, mode_t mode);
static int     overlayfs_close(FAR struct file *filep);
static ssize_t overlayfs_read(FAR struct file *filep, FAR char *buffer,
                            size_t buflen);
static ssize_t overlayfs_write(FAR struct file *filep,
                             FAR const char *buffer,
                             size_t buflen);
static off_t   overlayfs_seek(FAR struct file *filep, off_t offset,
                            int whence);
static int     overlayfs_ioctl(FAR struct file *filep, int cmd,
                             unsigned long arg);
static int     overlayfs_sync(FAR struct file *filep);
static int     overlayfs_dup(FAR const struct file *oldp,
                           FAR struct file *newp);
static int     overlayfs_fstat(FAR const struct file *filep,
                             FAR struct stat *buf);
static int     overlayfs_fchstat(FAR const struct file *filep,
                               FAR const struct stat *buf, int flags);
static int     overlayfs_truncate(FAR struct file *filep, off_t length);

/* Operations on directories */

static int     overlayfs_opendir(FAR struct inode *mountpt,
                               FAR const char *relpath,
                               FAR struct fs_dirent_s **dir);
static int     overlayfs_closedir(FAR struct inode *mountpt,
                                FAR struct fs_dirent_s *dir);
static int     overlayfs_readdir(FAR struct inode *mountpt,
                               FAR struct fs_dirent_s *dir,
                               FAR struct dirent *entry);
static int     overlayfs_rewinddir(FAR struct inode *mountpt,
                                 FAR struct fs_dirent_s *dir);

static int     overlayfs_bind(FAR struct inode *blkdriver,
                            FAR const void *data, FAR void **handle);
static int     overlayfs_unbind(FAR void *handle,
                              FAR struct inode **blkdriver,
                              unsigned int flags);
static int     overlayfs_statfs(FAR struct inode *mountpt,
                              FAR struct statfs *buf);

  /* Operations on paths */

static int     overlayfs_unlink(FAR struct inode *mountpt,
                              FAR const char *relpath);
static int     overlayfs_mkdir(FAR struct inode *mountpt,
                             FAR const char *relpath, mode_t mode);
static int     overlayfs_rmdir(FAR struct inode *mountpt,
                             FAR const char *relpath);
static int     overlayfs_rename(FAR struct inode *mountpt,
                              FAR const char *oldrelpath,
                              FAR const char *newrelpath);
static int     overlayfs_stat(FAR struct inode *mountpt,
                            FAR const char *relpath, FAR struct stat *buf);
static int     overlayfs_chstat(FAR struct inode *mountpt,
                              FAR const char *relpath,
                              FAR const struct stat *buf, int flags);
#ifdef CONFIG_FS_LINKS
static int     overlayfs_link(FAR struct inode *mountpt,
                            FAR const char *relpath1,
                            FAR const char *relpath2);
static int     overlayfs_symlink(FAR struct inode *mountpt,
                               FAR const char *target,
                               FAR const char *relpath);
static ssize_t overlayfs_readlink(FAR struct inode *mountpt,
                                FAR const char *relpath,
                                FAR char *buf, size_t bufsize);
static int     overlayfs_lstat(FAR struct inode *mountpt,
                             FAR const char *relpath,
                             FAR struct stat *buf);
#endif

/* Initialization */

static int     overlayfs_getmount(FAR const char *path,
                                FAR struct inode **inode);
static int     overlayfs_dobind(FAR const char *fspath1,
                              FAR const char *fspath2,
                              FAR void **handle);

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* See fs_mount.c -- this structure is explicitly extern'ed there.
 * We use the old-fashioned kind of initializers so that this will compile
 * with any compiler.
 */

const struct mountpt_operations g_unionfs_writable_operations =
{
  overlayfs_open,        /* open */
  overlayfs_close,       /* close */
  overlayfs_read,        /* read */
  overlayfs_write,       /* write */
  overlayfs_seek,        /* seek */
  overlayfs_ioctl,       /* ioctl */
  overlayfs_truncate,    /* truncate */
  NULL,                  /* poll */
  NULL,                  /* readv */
  NULL,                  /* writev */
#ifdef CONFIG_FS_FILEMAP
  NULL,                /* mmap */
#endif

  overlayfs_sync,        /* sync */
  overlayfs_dup,         /* dup */
  overlayfs_fstat,       /* fstat */
  overlayfs_fchstat,     /* fchstat */

  overlayfs_opendir,     /* opendir */
  overlayfs_closedir,    /* closedir */
  overlayfs_readdir,     /* readdir */
  overlayfs_rewinddir,   /* rewinddir */

  overlayfs_bind,        /* bind */
  overlayfs_unbind,      /* unbind */
  overlayfs_statfs,      /* statfs */

  overlayfs_unlink,      /* unlink */
  overlayfs_mkdir,       /* mkdir */
  overlayfs_rmdir,       /* rmdir */
  overlayfs_rename,      /* rename */
  overlayfs_stat,        /* stat */
  overlayfs_chstat,      /* chstat */
  NULL,                  /* syncfs */
  NULL,                  /* ioctldir */
  NULL,                  /* permission */
#ifdef CONFIG_FS_LINKS
  overlayfs_link,        /* link */
  overlayfs_symlink,     /* symlink */
  overlayfs_readlink,    /* readlink */
  overlayfs_lstat        /* lstat */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: overlayfs_under_read
 ****************************************************************************/

static ssize_t overlayfs_under_read(FAR const struct mountpt_operations *ops,
                                    FAR struct file *filep,
                                    FAR char *buffer, size_t buflen)
{
  struct iovec iov;
  struct uio uio;
  int ret;

  if (ops->read != NULL)
    {
      return ops->read(filep, buffer, buflen);
    }

  if (ops->readv == NULL)
    {
      return -EPERM;
    }

  iov.iov_base = buffer;
  iov.iov_len  = buflen;
  ret = uio_init(&uio, &iov, 1);
  if (ret < 0)
    {
      return ret;
    }

  return ops->readv(filep, &uio);
}

/****************************************************************************
 * Name: overlayfs_under_write
 ****************************************************************************/

static ssize_t overlayfs_under_write(
                                   FAR const struct mountpt_operations *ops,
                                   FAR struct file *filep,
                                   FAR const char *buffer, size_t buflen)
{
  struct iovec iov;
  struct uio uio;
  int ret;

  if (ops->write != NULL)
    {
      return ops->write(filep, buffer, buflen);
    }

  if (ops->writev == NULL)
    {
      return -EPERM;
    }

  iov.iov_base = (FAR void *)buffer;
  iov.iov_len  = buflen;
  ret = uio_init(&uio, &iov, 1);
  if (ret < 0)
    {
      return ret;
    }

  return ops->writev(filep, &uio);
}

/****************************************************************************
 * Name: overlayfs_tryopendir
 ****************************************************************************/

static int overlayfs_tryopendir(FAR struct inode *inode,
                              FAR const char *relpath,
                              FAR struct fs_dirent_s **dir)
{
  FAR const struct mountpt_operations *ops;

  ops = inode->u.i_mops;
  if (ops->opendir == NULL || ops->closedir == NULL ||
      ops->readdir == NULL)
    {
      return -ENOSYS;
    }

  return ops->opendir(inode, relpath, dir);
}

/****************************************************************************
 * Name: overlayfs_hidden_name
 ****************************************************************************/

static bool overlayfs_hidden_name(FAR const char *name)
{
  while (name != NULL)
    {
      if (strncasecmp(name, OVERLAYFS_WHITEOUT,
                      sizeof(OVERLAYFS_WHITEOUT) - 1) == 0 ||
          strncasecmp(name, OVERLAYFS_TEMP,
                      sizeof(OVERLAYFS_TEMP) - 1) == 0)
        {
          return true;
        }

      name = strchr(name, '/');
      if (name != NULL)
        {
          name++;
        }
    }

  return false;
}

/****************************************************************************
 * Name: overlayfs_upper_stat
 ****************************************************************************/

static int overlayfs_upper_stat(FAR struct inode *upper,
                                FAR const char *path, FAR struct stat *buf)
{
  FAR const struct mountpt_operations *ops = upper->u.i_mops;
  FAR char *parent;
  FAR char *slash;
  struct stat st;
  int ret;

  ret = ops->stat(upper, path, buf);
  if (ret != -ENOTDIR)
    {
      return ret;
    }

  parent = fs_heap_strdup(path);
  if (parent == NULL)
    {
      return -ENOMEM;
    }

  for (slash = strrchr(parent, '/'); slash != NULL;
       slash = strrchr(parent, '/'))
    {
      *slash = '\0';
      ret = ops->stat(upper, parent, &st);
      if (ret != -ENOTDIR)
        {
          ret = ret == -ENOENT ? -ENOENT : ret < 0 ? ret : -ENOTDIR;
          break;
        }
    }

  fs_heap_free(parent);
  return ret;
}

/****************************************************************************
 * Name: overlayfs_whiteout_path
 ****************************************************************************/

static int overlayfs_whiteout_path(FAR const char *relpath,
                                   FAR char **path)
{
  FAR const char *name = strrchr(relpath, '/');
  size_t parentlen = name == NULL ? 0 : name + 1 - relpath;
  size_t len = strlen(relpath);
  size_t prefixlen = sizeof(OVERLAYFS_WHITEOUT) - 1;

  if (len >= PATH_MAX - prefixlen || len - parentlen > NAME_MAX - prefixlen)
    {
      return -ENAMETOOLONG;
    }

  *path = fs_heap_malloc(len + prefixlen + 1);
  if (*path == NULL)
    {
      return -ENOMEM;
    }

  memcpy(*path, relpath, parentlen);
  memcpy(*path + parentlen, OVERLAYFS_WHITEOUT, prefixlen);
  memcpy(*path + parentlen + prefixlen, relpath + parentlen,
         len - parentlen + 1);
  return OK;
}

/****************************************************************************
 * Name: overlayfs_whiteout
 ****************************************************************************/

static int overlayfs_whiteout(FAR struct overlayfs_inode_s *oi,
                              FAR const char *relpath)
{
  FAR struct inode *upper = oi->ui_fs[0].um_node;
  FAR char *path;
  struct stat st;
  int ret;

  ret = overlayfs_whiteout_path(relpath, &path);
  if (ret < 0)
    {
      return ret == -ENAMETOOLONG ? -ENOENT : ret;
    }

  ret = overlayfs_upper_stat(upper, path, &st);
  fs_heap_free(path);
  if (ret >= 0 && (!S_ISREG(st.st_mode) || st.st_size != 0))
    {
      return -EIO;
    }

  return ret == -ENAMETOOLONG ? -ENOENT : ret;
}

/****************************************************************************
 * Name: overlayfs_dot
 ****************************************************************************/

static bool overlayfs_dot(FAR const char *name)
{
  return strcmp(name, ".") == 0 || strcmp(name, "..") == 0;
}

/****************************************************************************
 * Name: overlayfs_scan_markers
 ****************************************************************************/

static int overlayfs_scan_markers(FAR struct inode *upper,
                                  FAR const char *path, bool remove)
{
  FAR const struct mountpt_operations *ops = upper->u.i_mops;
  FAR struct fs_dirent_s *dir;
  FAR char *child;
  FAR const char *name;
  struct dirent entry;
  struct stat st;
  bool found = false;
  int closed;
  int ret;

  do
    {
      dir = NULL;
      child = NULL;
      ret = overlayfs_tryopendir(upper, path, &dir);
      if (ret < 0)
        {
          return ret;
        }

      dir->fd_root = upper;
      while ((ret = ops->readdir(upper, dir, &entry)) >= 0)
        {
          if (overlayfs_dot(entry.d_name))
            {
              continue;
            }

          name = entry.d_name + sizeof(OVERLAYFS_WHITEOUT) - 1;
          if (strncmp(entry.d_name, OVERLAYFS_WHITEOUT,
                      sizeof(OVERLAYFS_WHITEOUT) - 1) != 0 ||
              strchr(entry.d_name, '/') != NULL ||
              (strcmp(entry.d_name, OVERLAYFS_OPAQUE) != 0 &&
               (*name == '\0' || overlayfs_dot(name) ||
                overlayfs_hidden_name(name))))
            {
              ret = -ENOTEMPTY;
              break;
            }

          child = unionfs_relpath(path, entry.d_name);
          if (child == NULL)
            {
              ret = -ENOMEM;
              break;
            }

#ifdef CONFIG_FS_LINKS
          if (ops->lstat != NULL)
            {
              ret = ops->lstat(upper, child, &st);
            }
          else
#endif
            {
              ret = ops->stat(upper, child, &st);
            }

          if (ret == -ENOENT)
            {
              ret = -EIO;
            }

          if (ret < 0 || !S_ISREG(st.st_mode) || st.st_size != 0)
            {
              ret = ret < 0 ? ret : -ENOTEMPTY;
              break;
            }

          found = true;
          if (remove)
            {
              break;
            }

          fs_heap_free(child);
          child = NULL;
        }

      closed = ops->closedir(upper, dir);
      if (ret == -ENOENT)
        {
          return closed < 0 ? closed : found;
        }

      if (ret >= 0)
        {
          ret = closed;
        }

      if (ret >= 0)
        {
          ret = ops->unlink(upper, child);
        }

      fs_heap_free(child);
    }
  while (ret >= 0);

  return ret;
}

/****************************************************************************
 * Name: overlayfs_retry_cleanup
 ****************************************************************************/

static int overlayfs_retry_cleanup(FAR struct overlayfs_inode_s *oi)
{
  FAR struct inode *upper = oi->ui_fs[0].um_node;
  FAR const struct mountpt_operations *ops = upper->u.i_mops;
  int ret;

  if (oi->ui_cleanup == NULL)
    {
      return OK;
    }

  if (oi->ui_cleanup_dir)
    {
      ret = overlayfs_scan_markers(upper, oi->ui_cleanup, true);
      if (ret >= 0)
        {
          ret = ops->rmdir(upper, oi->ui_cleanup);
        }
    }
  else
    {
      ret = ops->unlink(upper, oi->ui_cleanup);
    }

  if (ret < 0 && ret != -ENOENT)
    {
      ferr("ERROR: OverlayFS cleanup %s: %d\n", oi->ui_cleanup, ret);
      return ret;
    }

  fs_heap_free(oi->ui_cleanup);
  oi->ui_cleanup = NULL;
  return OK;
}

/****************************************************************************
 * Name: overlayfs_discard
 ****************************************************************************/

static void overlayfs_discard(FAR struct overlayfs_inode_s *oi,
                              FAR char *path, bool directory)
{
  DEBUGASSERT(oi->ui_cleanup == NULL);
  oi->ui_cleanup = path;
  oi->ui_cleanup_dir = directory;
  overlayfs_retry_cleanup(oi);
}

/****************************************************************************
 * Name: overlayfs_create_marker
 ****************************************************************************/

static int overlayfs_create_marker(FAR struct overlayfs_inode_s *oi,
                                    FAR const char *path, FAR bool *made)
{
  FAR struct inode *upper = oi->ui_fs[0].um_node;
  FAR const struct mountpt_operations *ops = upper->u.i_mops;
  struct file file;
  int ret;

  *made = false;
  if (ops->open == NULL || ops->close == NULL || ops->unlink == NULL)
    {
      return -ENOSYS;
    }

  memset(&file, 0, sizeof(file));
  file.f_inode = upper;
  file.f_oflags = O_WRONLY | O_CREAT | O_EXCL;
  ret = ops->open(&file, path, file.f_oflags, 0600);
  if (ret >= 0)
    {
      *made = true;
      ret = ops->close(&file);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_temp_path
 ****************************************************************************/

static int overlayfs_temp_path(FAR const char *relpath, FAR char **temp)
{
  FAR const char *slash = strrchr(relpath, '/');
  size_t parentlen = slash == NULL ? 0 : slash + 1 - relpath;

  if (parentlen + OVERLAYFS_TEMP_LEN > PATH_MAX)
    {
      return -ENAMETOOLONG;
    }

  *temp = fs_heap_malloc(parentlen + OVERLAYFS_TEMP_LEN);
  if (*temp == NULL)
    {
      return -ENOMEM;
    }

  memcpy(*temp, relpath, parentlen);
  (*temp)[parentlen] = '\0';
  return parentlen;
}

/****************************************************************************
 * Name: overlayfs_temp_dir
 ****************************************************************************/

static int overlayfs_temp_dir(FAR struct overlayfs_inode_s *oi,
                               FAR const char *relpath, FAR char **temp,
                               mode_t mode, bool create)
{
  FAR struct inode *upper = oi->ui_fs[0].um_node;
  FAR const struct mountpt_operations *ops = upper->u.i_mops;
  struct stat st;
  int prefix;
  int attempt;
  int ret = -EEXIST;

  prefix = overlayfs_temp_path(relpath, temp);
  if (prefix < 0)
    {
      return prefix;
    }

  for (attempt = 0; attempt < OVERLAYFS_TEMP_TRIES; attempt++)
    {
      snprintf(*temp + prefix, OVERLAYFS_TEMP_LEN, "%s%lu",
               OVERLAYFS_TEMP, (unsigned long)++oi->ui_sequence);
      if (create)
        {
          ret = ops->mkdir(upper, *temp, mode);
        }
      else
        {
          ret = ops->stat(upper, *temp, &st);
          ret = ret == -ENOENT ? OK : ret < 0 ? ret : -EEXIST;
        }

      if (ret != -EEXIST)
        {
          break;
        }
    }

  if (ret < 0)
    {
      fs_heap_free(*temp);
      *temp = NULL;
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_create_whiteout
 ****************************************************************************/

static int overlayfs_create_whiteout(FAR struct overlayfs_inode_s *oi,
                                      FAR const char *relpath,
                                      FAR char **created)
{
  FAR struct inode *upper = oi->ui_fs[0].um_node;
  FAR char *path;
  FAR char *temp;
  bool made;
  int prefix;
  int attempt;
  int ret;

  *created = NULL;
  ret = overlayfs_whiteout(oi, relpath);
  if (ret != -ENOENT)
    {
      return ret;
    }

  if (upper->u.i_mops->rename == NULL)
    {
      return -ENOSYS;
    }

  ret = overlayfs_ensure_parent(oi, relpath);
  if (ret < 0)
    {
      return ret;
    }

  ret = overlayfs_whiteout_path(relpath, &path);
  if (ret < 0)
    {
      return ret;
    }

  prefix = overlayfs_temp_path(relpath, &temp);
  if (prefix < 0)
    {
      fs_heap_free(path);
      return prefix;
    }

  for (attempt = 0; attempt < OVERLAYFS_TEMP_TRIES; attempt++)
    {
      snprintf(temp + prefix, OVERLAYFS_TEMP_LEN, "%s%lu",
               OVERLAYFS_TEMP, (unsigned long)++oi->ui_sequence);
      ret = overlayfs_create_marker(oi, temp, &made);
      if (ret != -EEXIST || made)
        {
          break;
        }
    }

  if (ret >= 0)
    {
      ret = upper->u.i_mops->rename(upper, temp, path);
    }

  if (ret < 0)
    {
      if (made)
        {
          overlayfs_discard(oi, temp, false);
        }
      else
        {
          fs_heap_free(temp);
        }

      fs_heap_free(path);
      return ret;
    }

  fs_heap_free(temp);
  *created = path;
  return OK;
}

/****************************************************************************
 * Name: overlayfs_rollback_whiteout
 ****************************************************************************/

static int overlayfs_rollback_whiteout(FAR struct overlayfs_inode_s *oi,
                                       FAR const char *marker)
{
  FAR struct inode *upper = oi->ui_fs[0].um_node;
  int ret;

  if (marker == NULL)
    {
      return OK;
    }

  ret = upper->u.i_mops->unlink(upper, marker);
  if (ret < 0 && ret != -ENOENT)
    {
      ferr("ERROR: OverlayFS whiteout rollback %s: %d\n", marker, ret);
      return ret;
    }

  return OK;
}

/****************************************************************************
 * Name: overlayfs_visible
 ****************************************************************************/

static int overlayfs_visible(FAR struct overlayfs_inode_s *oi,
                             FAR const char *relpath, FAR uint8_t *index,
                             FAR struct stat *buf)
{
  FAR const struct mountpt_operations *ops;
  FAR char *parent;
  FAR char *slash;
  int ret;

  if (relpath == NULL)
    {
      return -ENOENT;
    }

  if (overlayfs_hidden_name(relpath))
    {
      return -ENOENT;
    }

  ops = oi->ui_fs[0].um_node->u.i_mops;
  if (ops->stat == NULL)
    {
      return -ENOSYS;
    }

  ret = overlayfs_upper_stat(oi->ui_fs[0].um_node, relpath, buf);
  if (ret >= 0)
    {
      *index = 0;
      return OK;
    }
  else if (ret != -ENOENT)
    {
      return ret;
    }

  ret = overlayfs_whiteout(oi, relpath);
  if (ret != -ENOENT)
    {
      return ret < 0 ? ret : -ENOENT;
    }

  parent = fs_heap_strdup(relpath);
  if (parent == NULL)
    {
      return -ENOMEM;
    }

  slash = strrchr(parent, '/');
  if (slash != NULL)
    {
      *slash = '\0';
    }
  else
    {
      parent[0] = '\0';
    }

  for (; ; )
    {
      ret = overlayfs_dir_opaque(oi, parent);
      if (ret >= 0)
        {
          fs_heap_free(parent);
          return -ENOENT;
        }
      else if (ret != -ENOENT)
        {
          fs_heap_free(parent);
          return ret;
        }

      if (parent[0] == '\0')
        {
          break;
        }

      ret = overlayfs_whiteout(oi, parent);
      if (ret >= 0)
        {
          /* An opaque marker, rather than a dormant whiteout, hides
           * lower children of an existing upper directory.
           */

          ret = overlayfs_upper_stat(oi->ui_fs[0].um_node, parent, buf);
          if (ret >= 0 && !S_ISDIR(buf->st_mode))
            {
              ret = -ENOTDIR;
            }
        }
      else if (ret == -ENOENT)
        {
          ret = OK;
        }

      if (ret < 0)
        {
          fs_heap_free(parent);
          return ret;
        }

      slash = strrchr(parent, '/');
      if (slash == NULL)
        {
          slash = parent;
        }

      *slash = '\0';
    }

  fs_heap_free(parent);
  ops = oi->ui_fs[1].um_node->u.i_mops;
  if (ops->stat == NULL)
    {
      return -ENOSYS;
    }

  ret = ops->stat(oi->ui_fs[1].um_node, relpath, buf);
  if (ret >= 0)
    {
      *index = 1;
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_dir_opaque
 ****************************************************************************/

static int overlayfs_dir_opaque(FAR struct overlayfs_inode_s *oi,
                                FAR const char *relpath)
{
  FAR struct inode *upper = oi->ui_fs[0].um_node;
  FAR char *path;
  struct stat st;
  int ret;

  path = unionfs_relpath(relpath, OVERLAYFS_OPAQUE);
  if (path == NULL)
    {
      return -ENOMEM;
    }

  ret = overlayfs_upper_stat(upper, path, &st);
  fs_heap_free(path);
  if (ret >= 0 && (!S_ISREG(st.st_mode) || st.st_size != 0))
    {
      return -EIO;
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_ensure_parent
 ****************************************************************************/

static int overlayfs_ensure_parent(FAR struct overlayfs_inode_s *oi,
                                   FAR const char *relpath)
{
  FAR struct inode *upper = oi->ui_fs[0].um_node;
  FAR const struct mountpt_operations *ops = upper->u.i_mops;
  FAR char *parent;
  FAR char *slash;
  struct stat st;
  uint8_t index;
  int ret = OK;

  if (strchr(relpath, '/') == NULL)
    {
      return OK;
    }

  parent = fs_heap_strdup(relpath);
  if (parent == NULL)
    {
      return -ENOMEM;
    }

  for (slash = strchr(parent, '/'); slash != NULL;
       slash = strchr(slash + 1, '/'))
    {
      if (slash == parent || *(slash - 1) == '/')
        {
          continue;
        }

      *slash = '\0';
      ret = overlayfs_visible(oi, parent, &index, &st);
      if (ret < 0)
        {
          break;
        }

      if (!S_ISDIR(st.st_mode))
        {
          ret = -ENOTDIR;
          break;
        }

      if (index == 1)
        {
          ret = ops->mkdir != NULL ? ops->mkdir(upper, parent, 0777) :
                -ENOSYS;
          if (ret < 0)
            {
              break;
            }
        }

      *slash = '/';
    }

  fs_heap_free(parent);
  return ret;
}

/****************************************************************************
 * Name: overlayfs_copyup
 ****************************************************************************/

static int overlayfs_copyup(FAR struct overlayfs_inode_s *oi,
                            FAR const char *relpath,
                            FAR const struct stat *st,
                            FAR struct file *opened,
                            FAR const struct stat *changes, int flags)
{
  FAR const struct mountpt_operations *lops = oi->ui_fs[1].um_node->u.i_mops;
  FAR const struct mountpt_operations *uops = oi->ui_fs[0].um_node->u.i_mops;
  FAR struct file src;
  FAR struct file dst;
  FAR char *temp;
  FAR char *buffer;
  FAR char *cursor;
  off_t copied = 0;
  size_t nread;
  ssize_t nwritten;
  int requested = opened != NULL ? opened->f_oflags : 0;
  int prefix;
  int close_ret;
  int attempt;
  int ret;

  if (S_ISDIR(st->st_mode))
    {
      FAR struct inode *upper = oi->ui_fs[0].um_node;

      if (uops->mkdir == NULL || uops->rename == NULL ||
          uops->rmdir == NULL || uops->opendir == NULL ||
          uops->readdir == NULL || uops->closedir == NULL)
        {
          return -ENOSYS;
        }

      ret = overlayfs_ensure_parent(oi, relpath);
      if (ret < 0)
        {
          return ret;
        }

      ret = overlayfs_temp_dir(oi, relpath, &temp, st->st_mode & 0777, true);
      if (ret < 0)
        {
          return ret;
        }

      if (uops->chstat != NULL)
        {
          ret = uops->chstat(upper, temp, st,
                             CH_STAT_MODE | CH_STAT_UID | CH_STAT_GID |
                             CH_STAT_ATIME | CH_STAT_MTIME);
          if (ret == -ENOSYS)
            {
              ret = OK;
            }
        }

      if (ret >= 0 && changes != NULL)
        {
          ret = uops->chstat(upper, temp, changes, flags);
        }

      if (ret >= 0)
        {
          ret = uops->rename(upper, temp, relpath);
        }

      if (ret < 0)
        {
          overlayfs_discard(oi, temp, true);
        }
      else
        {
          fs_heap_free(temp);
        }

      return ret;
    }

  if (!S_ISREG(st->st_mode))
    {
      return -EOPNOTSUPP;
    }

  if (lops->open == NULL ||
      (lops->read == NULL && lops->readv == NULL) || lops->close == NULL ||
      uops->open == NULL || uops->rename == NULL || uops->unlink == NULL ||
      (uops->write == NULL && uops->writev == NULL) || uops->close == NULL)
    {
      return -ENOSYS;
    }

  ret = overlayfs_ensure_parent(oi, relpath);
  if (ret < 0)
    {
      return ret;
    }

  prefix = overlayfs_temp_path(relpath, &temp);
  if (prefix < 0)
    {
      return prefix;
    }

  memset(&src, 0, sizeof(src));
  src.f_inode = oi->ui_fs[1].um_node;
  src.f_oflags = O_RDONLY;
  ret = lops->open(&src, relpath, O_RDONLY, 0);
  if (ret < 0)
    {
      fs_heap_free(temp);
      return ret;
    }

  for (attempt = 0; attempt < OVERLAYFS_TEMP_TRIES; attempt++)
    {
      snprintf(temp + prefix, OVERLAYFS_TEMP_LEN, "%s%lu", OVERLAYFS_TEMP,
               (unsigned long)++oi->ui_sequence);
      memset(&dst, 0, sizeof(dst));
      dst.f_inode = oi->ui_fs[0].um_node;
      dst.f_oflags = O_WRONLY | O_CREAT | O_EXCL;
      ret = uops->open(&dst, temp, dst.f_oflags, st->st_mode & 0777);
      if (ret != -EEXIST)
        {
          break;
        }
    }

  if (ret < 0)
    {
      lops->close(&src);
      fs_heap_free(temp);
      return ret;
    }

  buffer = NULL;
  if (st->st_size > 0)
    {
      buffer = fs_heap_malloc(OVERLAYFS_COPY_BUFSIZE);
      if (buffer == NULL)
        {
          ret = -ENOMEM;
          goto copyout;
        }
    }

  cursor = buffer;

  while (copied < st->st_size)
    {
      nread = MIN(OVERLAYFS_COPY_BUFSIZE, st->st_size - copied);
      ret = overlayfs_under_read(lops, &src, buffer, nread);
      if (ret <= 0 || (size_t)ret > nread)
        {
          ret = ret < 0 ? ret : -EIO;
          goto copyout_buffer;
        }

      nread = ret;
      copied += nread;
      while (nread > 0)
        {
          nwritten = overlayfs_under_write(uops, &dst, cursor, nread);
          if (nwritten <= 0 || (size_t)nwritten > nread)
            {
              ret = nwritten < 0 ? nwritten : -EIO;
              goto copyout_buffer;
            }

          cursor += nwritten;
          nread -= nwritten;
        }

      cursor = buffer;
    }

  ret = OK;

copyout_buffer:
  fs_heap_free(buffer);
copyout:
  close_ret = uops->close(&dst);
  if (close_ret < 0 && ret >= 0)
    {
      ret = close_ret;
    }

  close_ret = lops->close(&src);
  if (close_ret < 0 && ret >= 0)
    {
      ret = close_ret;
    }

  if (ret >= 0 && uops->chstat != NULL)
    {
      int statret;

      statret = uops->chstat(oi->ui_fs[0].um_node, temp, st,
                             CH_STAT_MODE | CH_STAT_UID | CH_STAT_GID |
                             CH_STAT_ATIME | CH_STAT_MTIME);
      if (statret < 0 && statret != -ENOSYS)
        {
          ret = statret;
        }
    }

  if (ret >= 0 && opened != NULL)
    {
      opened->f_inode = oi->ui_fs[0].um_node;
      opened->f_oflags &= ~(O_CREAT | O_EXCL | O_TRUNC);
      ret = uops->open(opened, temp, opened->f_oflags, 0);
      if (ret >= 0)
        {
          ret = uops->close(opened);
        }
    }

  if (ret >= 0 && changes != NULL)
    {
      ret = uops->chstat(oi->ui_fs[0].um_node, temp, changes, flags);
    }

  if (ret >= 0)
    {
      ret = uops->rename(oi->ui_fs[0].um_node, temp, relpath);
    }

  if (ret >= 0 && opened != NULL)
    {
      memset(opened, 0, sizeof(*opened));
      opened->f_inode = oi->ui_fs[0].um_node;
      opened->f_oflags = requested & ~(O_CREAT | O_EXCL);
      ret = uops->open(opened, relpath, opened->f_oflags, 0);
      if (ret < 0)
        {
          int rollback = uops->rename(oi->ui_fs[0].um_node,
                                      relpath, temp);

          if (rollback < 0)
            {
              /* The complete upper copy remains visible. */

              ferr("ERROR: OverlayFS copy rollback %s: %d\n",
                   relpath, rollback);
              fs_heap_free(temp);
              return ret;
            }
        }
    }

  if (ret < 0)
    {
      overlayfs_discard(oi, temp, false);
    }
  else
    {
      fs_heap_free(temp);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_promote
 ****************************************************************************/

static int overlayfs_promote(FAR struct file *filep,
                             FAR struct overlayfs_file_s *of)
{
  FAR struct overlayfs_inode_s *oi = filep->f_inode->i_private;
  FAR const struct mountpt_operations *lops;
  FAR const struct mountpt_operations *uops;
  struct stat st;
  struct file upper;
  off_t position;
  uint8_t index;
  int ret;

  if (of->uf_ndx == 0)
    {
      return OK;
    }

  lops = oi->ui_fs[1].um_node->u.i_mops;
  uops = oi->ui_fs[0].um_node->u.i_mops;
  if (lops->stat == NULL || lops->close == NULL || uops->open == NULL)
    {
      return -ENOSYS;
    }

  ret = overlayfs_visible(oi, of->uf_path, &index, &st);
  if (ret < 0)
    {
      return ret == -ENOENT ? -ESTALE : ret;
    }

  if (index != 1)
    {
      return -ESTALE;
    }

  ret = overlayfs_retry_cleanup(oi);
  if (ret < 0)
    {
      return ret;
    }

  ret = overlayfs_copyup(oi, of->uf_path, &st, NULL, NULL, 0);
  if (ret < 0)
    {
      return ret;
    }

  position = of->uf_file.f_pos;
  memset(&upper, 0, sizeof(upper));
  upper.f_inode = oi->ui_fs[0].um_node;
  upper.f_oflags = filep->f_oflags;
  ret = uops->open(&upper, of->uf_path, filep->f_oflags, 0);
  if (ret < 0)
    {
      return ret;
    }

  ret = lops->close(&of->uf_file);
  if (ret < 0)
    {
      if (uops->close != NULL)
        {
          uops->close(&upper);
        }

      return ret;
    }

  of->uf_file = upper;
  of->uf_file.f_pos = position;
  of->uf_ndx = 0;
  return OK;
}

/****************************************************************************
 * Name: overlayfs_destroy
 ****************************************************************************/

static void overlayfs_destroy(FAR struct overlayfs_inode_s *ui)
{
  DEBUGASSERT(ui != NULL && ui->ui_fs[0].um_node != NULL &&
              ui->ui_fs[1].um_node != NULL && ui->ui_nopen == 0);

  /* Unbind the contained file systems */

  unionfs_unbind_child(&ui->ui_fs[0]);
  unionfs_unbind_child(&ui->ui_fs[1]);

  /* And finally free the allocated overlayfs state structure as well */

  nxmutex_destroy(&ui->ui_lock);
  fs_heap_free(ui);
}

/****************************************************************************
 * Name: overlayfs_open
 ****************************************************************************/

static int overlayfs_open(FAR struct file *filep, FAR const char *relpath,
                          int oflags, mode_t mode)
{
  FAR struct overlayfs_inode_s *ui = filep->f_inode->i_private;
  FAR struct overlayfs_file_s *uf;
  struct stat st;
  uint8_t index;
  bool writeopen = (oflags & (O_ACCMODE | O_TRUNC)) != 0;
  bool copy = false;
  int ret;

  if (overlayfs_hidden_name(relpath))
    {
      return (oflags & O_CREAT) != 0 ? -EINVAL : -ENOENT;
    }

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret < 0)
    {
      return ret;
    }

  if (writeopen || (oflags & O_CREAT) != 0)
    {
      ret = overlayfs_retry_cleanup(ui);
      if (ret < 0)
        {
          goto errout_with_lock;
        }
    }

  ret = overlayfs_visible(ui, relpath, &index, &st);
  if (ret >= 0)
    {
      if ((oflags & (O_CREAT | O_EXCL)) == (O_CREAT | O_EXCL))
        {
          ret = -EEXIST;
          goto errout_with_lock;
        }

      copy = index == 1 && writeopen;
      if (copy && !S_ISREG(st.st_mode))
        {
          ret = S_ISDIR(st.st_mode) ? -EISDIR : -EACCES;
          goto errout_with_lock;
        }
    }
  else if (ret == -ENOENT && (oflags & O_CREAT) != 0)
    {
      ret = overlayfs_ensure_parent(ui, relpath);
      if (ret < 0)
        {
          goto errout_with_lock;
        }

      index = 0;
    }
  else
    {
      goto errout_with_lock;
    }

  uf = fs_heap_zalloc(sizeof(*uf));
  if (uf == NULL)
    {
      ret = -ENOMEM;
      goto errout_with_lock;
    }

  uf->uf_path = fs_heap_strdup(relpath);
  if (uf->uf_path == NULL)
    {
      ret = -ENOMEM;
      goto errout_with_uf;
    }

  if (copy)
    {
      uf->uf_ndx = 0;
      uf->uf_file.f_oflags = oflags;
      ret = overlayfs_copyup(ui, relpath, &st, &uf->uf_file, NULL, 0);
    }
  else
    {
      uf->uf_ndx = index;
      uf->uf_file.f_inode = ui->ui_fs[index].um_node;
      if (index == 1)
        {
          oflags &= ~(O_CREAT | O_EXCL);
        }

      uf->uf_file.f_oflags = oflags;
      ret = unionfs_tryopen(&uf->uf_file, relpath, NULL, oflags, mode);
    }

  if (ret < 0)
    {
      goto errout_with_uf;
    }

  ui->ui_nopen++;
  filep->f_priv = uf;
  ret = OK;

errout_with_lock:
  nxmutex_unlock(&ui->ui_lock);
  return ret;

errout_with_uf:
  fs_heap_free(uf->uf_path);
  fs_heap_free(uf);
  goto errout_with_lock;
}

/****************************************************************************
 * Name: overlayfs_close
 ****************************************************************************/

static int overlayfs_close(FAR struct file *filep)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct overlayfs_file_s *uf;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;
  int ret = OK;

  /* Recover the open file data from the struct file instance */

  ui = filep->f_inode->i_private;

  /* Get exclusive access to the file system data structures */

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret < 0)
    {
      return ret;
    }

  DEBUGASSERT(ui != NULL && filep->f_priv != NULL);
  uf = (FAR struct overlayfs_file_s *)filep->f_priv;

  DEBUGASSERT(uf->uf_ndx == 0 || uf->uf_ndx == 1);
  um = &ui->ui_fs[uf->uf_ndx];

  DEBUGASSERT(um != NULL && um->um_node != NULL &&
              um->um_node->u.i_mops != NULL);
  ops = um->um_node->u.i_mops;

  finfo("Closing: ui_nopen=%d\n", ui->ui_nopen);

  /* Perform the lower level close operation */

  if (ops->close != NULL)
    {
      ret = ops->close(&uf->uf_file);
    }

  /* Decrement the count of open reference.  If that count would go to zero
   * and if the file system has been unmounted, then destroy the file system
   * now.
   */

  DEBUGASSERT(ui->ui_nopen > 0);
  ui->ui_nopen--;
  nxmutex_unlock(&ui->ui_lock);

  /* Free the open file container */

  fs_heap_free(uf->uf_path);
  fs_heap_free(uf);
  filep->f_priv = NULL;
  return ret;
}

/****************************************************************************
 * Name: overlayfs_read
 ****************************************************************************/

static ssize_t overlayfs_read_locked(FAR struct file *filep,
                                     FAR char *buffer, size_t buflen)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct overlayfs_file_s *uf;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;
  ssize_t ret;

  finfo("buflen: %lu\n", (unsigned long)buflen);

  /* Recover the open file data from the struct file instance */

  ui = filep->f_inode->i_private;

  DEBUGASSERT(ui != NULL && filep->f_priv != NULL);
  uf = (FAR struct overlayfs_file_s *)filep->f_priv;

  DEBUGASSERT(uf->uf_ndx == 0 || uf->uf_ndx == 1);
  um = &ui->ui_fs[uf->uf_ndx];

  DEBUGASSERT(um != NULL && um->um_node != NULL &&
              um->um_node->u.i_mops != NULL);
  ops = um->um_node->u.i_mops;

  /* Perform the lower level read operation */

  ret = overlayfs_under_read(ops, &uf->uf_file, buffer, buflen);
  if (ret > 0)
    {
      filep->f_pos = uf->uf_file.f_pos;
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_write
 ****************************************************************************/

static ssize_t overlayfs_write_locked(FAR struct file *filep,
                             FAR const char *buffer,
                             size_t buflen)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct overlayfs_file_s *uf;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;
  ssize_t ret;

  finfo("buflen: %lu\n", (unsigned long)buflen);

  /* Recover the open file data from the struct file instance */

  ui = filep->f_inode->i_private;

  DEBUGASSERT(ui != NULL && filep->f_priv != NULL);
  uf = (FAR struct overlayfs_file_s *)filep->f_priv;

  DEBUGASSERT(uf->uf_ndx == 0 || uf->uf_ndx == 1);
  um = &ui->ui_fs[uf->uf_ndx];

  DEBUGASSERT(um != NULL && um->um_node != NULL &&
              um->um_node->u.i_mops != NULL);
  ops = um->um_node->u.i_mops;

  /* Perform the lower level write operation */

  ret = overlayfs_under_write(ops, &uf->uf_file, buffer, buflen);
  if (ret > 0)
    {
      filep->f_pos = uf->uf_file.f_pos;
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_seek
 ****************************************************************************/

static off_t overlayfs_seek_locked(FAR struct file *filep,
                                   off_t offset, int whence)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct overlayfs_file_s *uf;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;

  finfo("offset: %lu whence: %d\n", (unsigned long)offset, whence);

  /* Recover the open file data from the struct file instance */

  ui = filep->f_inode->i_private;

  DEBUGASSERT(ui != NULL && filep->f_priv != NULL);
  uf = (FAR struct overlayfs_file_s *)filep->f_priv;

  DEBUGASSERT(uf->uf_ndx == 0 || uf->uf_ndx == 1);
  um = &ui->ui_fs[uf->uf_ndx];

  DEBUGASSERT(um != NULL && um->um_node != NULL &&
              um->um_node->u.i_mops != NULL);
  ops = um->um_node->u.i_mops;

  /* Invoke the file seek method if available */

  if (ops->seek != NULL)
    {
      offset = ops->seek(&uf->uf_file, offset, whence);
      if (offset >= 0)
        {
          filep->f_pos = offset;
        }
    }
  else
    {
      /* No... Just set the common file position value */

      switch (whence)
        {
          case SEEK_CUR:
            offset += filep->f_pos;

          case SEEK_SET:
            if (offset >= 0)
              {
                filep->f_pos = offset;
                uf->uf_file.f_pos = offset;
              }
            else
              {
                offset = (off_t)-EINVAL;
              }
            break;

          case SEEK_END:
            offset = (off_t)-ENOSYS;
            break;

          default:
            offset = (off_t)-EINVAL;
            break;
        }
    }

  return offset;
}

/****************************************************************************
 * Name: overlayfs_ioctl
 ****************************************************************************/

static int overlayfs_ioctl_locked(FAR struct file *filep, int cmd,
                         unsigned long arg)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct overlayfs_file_s *uf;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;

  finfo("cmd: %d arg: %lu\n", cmd, arg);

  /* Recover the open file data from the struct file instance */

  ui = filep->f_inode->i_private;

  DEBUGASSERT(ui != NULL && filep->f_priv != NULL);
  uf = (FAR struct overlayfs_file_s *)filep->f_priv;

  DEBUGASSERT(uf->uf_ndx == 0 || uf->uf_ndx == 1);
  um = &ui->ui_fs[uf->uf_ndx];

  DEBUGASSERT(um != NULL && um->um_node != NULL &&
              um->um_node->u.i_mops != NULL);
  ops = um->um_node->u.i_mops;

  /* Perform the lower level ioctl operation */

  return ops->ioctl ? ops->ioctl(&uf->uf_file, cmd, arg) : -ENOTTY;
}

/****************************************************************************
 * Name: overlayfs_sync
 ****************************************************************************/

static int overlayfs_sync_locked(FAR struct file *filep)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct overlayfs_file_s *uf;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;

  finfo("filep=%p\n", filep);

  /* Recover the open file data from the struct file instance */

  ui = filep->f_inode->i_private;

  DEBUGASSERT(ui != NULL && filep->f_priv != NULL);
  uf = (FAR struct overlayfs_file_s *)filep->f_priv;

  DEBUGASSERT(uf->uf_ndx == 0 || uf->uf_ndx == 1);
  um = &ui->ui_fs[uf->uf_ndx];

  DEBUGASSERT(um != NULL && um->um_node != NULL &&
              um->um_node->u.i_mops != NULL);
  ops = um->um_node->u.i_mops;

  /* Perform the lower level sync operation */

  return ops->sync ? ops->sync(&uf->uf_file) : -EINVAL;
}

/****************************************************************************
 * Name: overlayfs_dup
 ****************************************************************************/

static int overlayfs_dup(FAR const struct file *oldp, FAR struct file *newp)
{
  FAR struct overlayfs_file_s *oldpriv;
  FAR struct overlayfs_file_s *newpriv;
  FAR struct overlayfs_inode_s *ui;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;
  int ret = -ENOMEM;

  finfo("oldp=%p newp=%p\n", oldp, newp);

  /* Recover the open file data from the struct file instance */

  DEBUGASSERT(oldp != NULL && oldp->f_inode != NULL);
  ui = oldp->f_inode->i_private;

  DEBUGASSERT(ui != NULL && oldp->f_priv != NULL);
  oldpriv = (FAR struct overlayfs_file_s *)oldp->f_priv;

  DEBUGASSERT(newp != NULL && newp->f_priv == NULL);

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret < 0)
    {
      return ret;
    }

  um = &ui->ui_fs[oldpriv->uf_ndx];
  ops = um->um_node->u.i_mops;
  ret = -ENOMEM;

  /* Allocate a new container for the overlay FS open file */

  newpriv = (FAR struct overlayfs_file_s *)
    fs_heap_malloc(sizeof(struct overlayfs_file_s));
  if (newpriv != NULL)
    {
      /* Clone the old file structure into the newly allocated one */

      memcpy(newpriv, oldpriv, sizeof(struct overlayfs_file_s));
      newpriv->uf_file.f_priv = NULL;
      newpriv->uf_path = fs_heap_strdup(oldpriv->uf_path);
      if (newpriv->uf_path == NULL)
        {
          fs_heap_free(newpriv);
          newpriv = NULL;
          goto errout;
        }

      /* Then perform the lower level dup operation */

      ret = ops->dup != NULL ?
            ops->dup(&oldpriv->uf_file, &newpriv->uf_file) : -ENOSYS;
      if (ret < 0)
        {
          fs_heap_free(newpriv->uf_path);
          fs_heap_free(newpriv);
          newpriv = NULL;
        }

      /* Save the new container in the new file structure */

      newp->f_priv = newpriv;
      if (newpriv != NULL)
        {
          ui->ui_nopen++;
        }
    }

  nxmutex_unlock(&ui->ui_lock);
  return ret;

errout:
  newp->f_priv = NULL;
  nxmutex_unlock(&ui->ui_lock);
  return ret;
}

/****************************************************************************
 * Name: overlayfs_fstat
 *
 * Description:
 *   Obtain information about an open file associated with the file
 *   descriptor 'fd', and will write it to the area pointed to by 'buf'.
 *
 ****************************************************************************/

static int overlayfs_fstat_locked(FAR const struct file *filep,
                         FAR struct stat *buf)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct overlayfs_file_s *uf;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;

  finfo("filep=%p buf=%p\n", filep, buf);

  /* Recover the open file data from the struct file instance */

  ui = filep->f_inode->i_private;

  DEBUGASSERT(ui != NULL && filep->f_priv != NULL);
  uf = (FAR struct overlayfs_file_s *)filep->f_priv;

  DEBUGASSERT(uf->uf_ndx == 0 || uf->uf_ndx == 1);
  um = &ui->ui_fs[uf->uf_ndx];

  DEBUGASSERT(um != NULL && um->um_node != NULL &&
              um->um_node->u.i_mops != NULL);
  ops = um->um_node->u.i_mops;

  /* Perform the lower level fstat operation */

  return ops->fstat ? ops->fstat(&uf->uf_file, buf) : -EPERM;
}

/****************************************************************************
 * Name: overlayfs_fchstat
 *
 * Description:
 *   Change information about an open file associated with the file
 *   descriptor 'filep'.
 *
 ****************************************************************************/

static int overlayfs_fchstat_locked(FAR const struct file *filep,
                           FAR const struct stat *buf, int flags)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct overlayfs_file_s *uf;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;
  int ret;

  finfo("filep=%p buf=%p\n", filep, buf);

  /* Recover the open file data from the struct file instance */

  ui = filep->f_inode->i_private;

  DEBUGASSERT(ui != NULL && filep->f_priv != NULL);
  uf = (FAR struct overlayfs_file_s *)filep->f_priv;

  if (uf->uf_ndx == 1)
    {
      ret = overlayfs_promote((FAR struct file *)filep, uf);
      if (ret < 0)
        {
          return ret;
        }
    }

  DEBUGASSERT(uf->uf_ndx == 0 || uf->uf_ndx == 1);
  um = &ui->ui_fs[uf->uf_ndx];

  DEBUGASSERT(um != NULL && um->um_node != NULL &&
              um->um_node->u.i_mops != NULL);
  ops = um->um_node->u.i_mops;

  /* Perform the lower level change operation */

  return ops->fchstat ? ops->fchstat(&uf->uf_file, buf, flags) : -EPERM;
}

/****************************************************************************
 * Name: overlayfs_truncate
 *
 * Description:
 *   Set the size of the file references by 'filep' to 'length'.
 *
 ****************************************************************************/

static int overlayfs_truncate_locked(FAR struct file *filep, off_t length)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct overlayfs_file_s *uf;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;
  int ret;

  finfo("filep=%p length=%ld\n", filep, (long)length);

  /* Recover the open file data from the struct file instance */

  ui = filep->f_inode->i_private;

  DEBUGASSERT(ui != NULL && filep->f_priv != NULL);
  uf = (FAR struct overlayfs_file_s *)filep->f_priv;

  if (uf->uf_ndx == 1)
    {
      ret = overlayfs_promote(filep, uf);
      if (ret < 0)
        {
          return ret;
        }
    }

  DEBUGASSERT(uf->uf_ndx == 0 || uf->uf_ndx == 1);
  um = &ui->ui_fs[uf->uf_ndx];

  DEBUGASSERT(um != NULL && um->um_node != NULL &&
              um->um_node->u.i_mops != NULL);
  ops = um->um_node->u.i_mops;

  /* Perform the lower level truncate operation */

  return ops->truncate ? ops->truncate(&uf->uf_file, length) : -EPERM;
}

/****************************************************************************
 * Name: overlayfs_opendir
 ****************************************************************************/

static int overlayfs_opendir_locked(FAR struct inode *mountpt,
                           FAR const char *relpath,
                           FAR struct fs_dirent_s **dir)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct unionfs_mountpt_s *um;
  FAR struct overlayfs_dir_s *udir;
  struct stat st;
  uint8_t index;
  int i;
  int ret;

  finfo("relpath: \"%s\"\n", relpath ? relpath : "NULL");

  if (!relpath)
    {
      return -EINVAL;
    }

  /* Recover the filesystem data from the struct inode instance */

  DEBUGASSERT(mountpt != NULL && mountpt->i_private != NULL);
  ui = mountpt->i_private;

  udir = fs_heap_zalloc(sizeof(*udir));
  if (udir == NULL)
    {
      return -ENOMEM;
    }

  DEBUGASSERT(dir);

  ret = overlayfs_visible(ui, relpath, &index, &st);
  if (ret < 0 || !S_ISDIR(st.st_mode))
    {
      ret = ret < 0 ? ret : -ENOTDIR;
      goto errout_with_udir;
    }

  udir->fu_relpath = fs_heap_strdup(relpath);
  if (udir->fu_relpath == NULL)
    {
      ret = -ENOMEM;
      goto errout_with_udir;
    }

  um = &ui->ui_fs[0];
  ret = overlayfs_tryopendir(um->um_node, relpath, &udir->fu_lower[0]);
  if (ret < 0 && ret != -ENOENT && ret != -ENOTDIR)
    {
      goto errout_with_relpath;
    }
  else if (ret >= 0)
    {
      udir->fu_lower[0]->fd_root = um->um_node;
      udir->fu_ndx = 0;
    }

  ret = overlayfs_dir_opaque(ui, relpath);
  if (ret == -ENOENT)
    {
      um = &ui->ui_fs[1];
      ret = overlayfs_tryopendir(um->um_node, relpath, &udir->fu_lower[1]);
      if (ret < 0 && ret != -ENOENT && ret != -ENOTDIR)
        {
          goto errout_with_relpath;
        }

      if (ret >= 0)
        {
          udir->fu_lower[1]->fd_root = um->um_node;
          if (udir->fu_lower[0] == NULL)
            {
              udir->fu_ndx = 1;
            }
        }
    }
  else if (ret < 0)
    {
      goto errout_with_relpath;
    }

  if (udir->fu_lower[0] == NULL && udir->fu_lower[1] == NULL)
    {
      ret = -ENOENT;
      goto errout_with_relpath;
    }

  /* Increment the number of open references and return success */

  ui->ui_nopen++;
  DEBUGASSERT(ui->ui_nopen > 0);

  *dir = &udir->fu_base;
  return OK;

errout_with_relpath:
  for (i = 0; i < 2; i++)
    {
      if (udir->fu_lower[i] != NULL &&
          ui->ui_fs[i].um_node->u.i_mops->closedir != NULL)
        {
          ui->ui_fs[i].um_node->u.i_mops->closedir(
            ui->ui_fs[i].um_node, udir->fu_lower[i]);
          udir->fu_lower[i] = NULL;
        }
    }

  if (udir->fu_relpath != NULL)
    {
      fs_heap_free(udir->fu_relpath);
    }

errout_with_udir:
  fs_heap_free(udir);
  return ret;
}

/****************************************************************************
 * Name: overlayfs_closedir
 ****************************************************************************/

static int overlayfs_closedir_locked(FAR struct inode *mountpt,
                            FAR struct fs_dirent_s *dir)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;
  FAR struct overlayfs_dir_s *udir;
  int ret = OK;
  int i;

  finfo("mountpt=%p dir=%p\n", mountpt, dir);

  /* Recover the overlay file system data from the struct inode instance */

  DEBUGASSERT(mountpt != NULL && mountpt->i_private != NULL);
  ui = mountpt->i_private;

  DEBUGASSERT(dir);
  udir = (FAR struct overlayfs_dir_s *)dir;

  /* Close both contained file systems */

  for (i = 0; i < 2; i++)
    {
      /* Was this file system opened? */

      if (udir->fu_lower[i] != NULL)
        {
          um = &ui->ui_fs[i];

          DEBUGASSERT(um != NULL && um->um_node != NULL &&
                      um->um_node->u.i_mops != NULL);
          ops = um->um_node->u.i_mops;

          /* Perform the lower level closedir operation */

          if (ops->closedir != NULL)
            {
              ret = ops->closedir(um->um_node, udir->fu_lower[i]);
            }
        }
    }

  /* Free any allocated path */

  if (udir->fu_relpath != NULL)
    {
      fs_heap_free(udir->fu_relpath);
    }

  fs_heap_free(udir);

  /* Decrement the count of open reference.  If that count would go to zero
   * and if the file system has been unmounted, then destroy the file system
   * now.
   */

  DEBUGASSERT(ui->ui_nopen > 0);
  ui->ui_nopen--;
  return ret;
}

/****************************************************************************
 * Name: overlayfs_readdir
 ****************************************************************************/

static int overlayfs_readdir_locked(FAR struct inode *mountpt,
                           FAR struct fs_dirent_s *dir,
                           FAR struct dirent *entry)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;
  FAR struct overlayfs_dir_s *udir;
  FAR char *relpath;
  struct stat buf;
  uint8_t index;
  int ret;

  /* Recover the overlay file system data from the struct inode instance */

  DEBUGASSERT(mountpt != NULL && mountpt->i_private != NULL);
  ui = mountpt->i_private;

  DEBUGASSERT(dir);
  udir = (FAR struct overlayfs_dir_s *)dir;

  /* Check if we are at the end of the directory listing. */

  if (udir->fu_eod)
    {
      /* End of file and error conditions are not distinguishable
       * with readdir.  Here we return -ENOENT to signal the end
       * of the directory.
       */

      return -ENOENT;
    }

  while (true)
    {
      if (udir->fu_lower[udir->fu_ndx] == NULL)
        {
          if (udir->fu_ndx == 0 && udir->fu_lower[1] != NULL)
            {
              udir->fu_ndx = 1;
              continue;
            }

          udir->fu_eod = true;
          return -ENOENT;
        }

      um = &ui->ui_fs[udir->fu_ndx];
      ops = um->um_node->u.i_mops;
      ret = ops->readdir(um->um_node, udir->fu_lower[udir->fu_ndx], entry);
      if (ret < 0)
        {
          if (ret == -ENOENT && udir->fu_ndx == 0 &&
              udir->fu_lower[1] != NULL)
            {
              udir->fu_ndx = 1;
              continue;
            }

          udir->fu_eod = true;
          return ret;
        }

      if (overlayfs_hidden_name(entry->d_name))
        {
          continue;
        }

      if (udir->fu_ndx == 1 && !overlayfs_dot(entry->d_name))
        {
          relpath = unionfs_relpath(udir->fu_relpath, entry->d_name);
          if (relpath == NULL)
            {
              return -ENOMEM;
            }

          ret = overlayfs_visible(ui, relpath, &index, &buf);
          fs_heap_free(relpath);
          if (ret == -ENOENT || (ret >= 0 && index == 0))
            {
              continue;
            }

          if (ret < 0)
            {
              return ret;
            }
        }

      return OK;
    }
}

/****************************************************************************
 * Name: overlayfs_dir_empty
 ****************************************************************************/

static int overlayfs_dir_empty(FAR struct inode *mountpt,
                               FAR const char *relpath)
{
  FAR struct fs_dirent_s *dir = NULL;
  struct dirent entry;
  int closed;
  int ret;

  ret = overlayfs_opendir_locked(mountpt, relpath, &dir);
  if (ret < 0)
    {
      return ret;
    }

  do
    {
      ret = overlayfs_readdir_locked(mountpt, dir, &entry);
    }
  while (ret >= 0 && overlayfs_dot(entry.d_name));

  closed = overlayfs_closedir_locked(mountpt, dir);
  return ret == -ENOENT ? closed : ret < 0 ? ret : -ENOTEMPTY;
}

/****************************************************************************
 * Name: overlayfs_rewindir
 ****************************************************************************/

static int overlayfs_rewinddir_locked(FAR struct inode *mountpt,
                             FAR struct fs_dirent_s *dir)
{
  FAR struct overlayfs_inode_s *ui;
  FAR struct unionfs_mountpt_s *um;
  FAR const struct mountpt_operations *ops;
  FAR struct overlayfs_dir_s *udir;
  int ret = -EINVAL;

  finfo("mountpt=%p dir=%p\n", mountpt, dir);

  /* Recover the overlay file system data from the struct inode instance */

  DEBUGASSERT(mountpt != NULL && mountpt->i_private != NULL);
  ui = mountpt->i_private;

  DEBUGASSERT(dir);
  udir = (FAR struct overlayfs_dir_s *)dir;

  udir->fu_eod = false;
  if (udir->fu_lower[0] != NULL)
    {
      udir->fu_ndx = 0;
      um = &ui->ui_fs[0];

      DEBUGASSERT(um != NULL && um->um_node != NULL &&
                  um->um_node->u.i_mops != NULL);
      ops = um->um_node->u.i_mops;

      /* Perform the file system rewind operation */

      if (ops->rewinddir != NULL)
        {
          ret = ops->rewinddir(um->um_node, udir->fu_lower[udir->fu_ndx]);
        }
    }

  if (udir->fu_lower[1] != NULL)
    {
      um = &ui->ui_fs[1];
      if (um->um_node->u.i_mops->rewinddir != NULL)
        {
          ret = um->um_node->u.i_mops->rewinddir(um->um_node,
                                                 udir->fu_lower[1]);
        }
      else
        {
          ret = -ENOSYS;
        }

      if (udir->fu_lower[0] == NULL)
        {
          udir->fu_ndx = 1;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_bind
 ****************************************************************************/

static int overlayfs_bind(FAR struct inode *blkdriver, FAR const void *data,
                        FAR void **handle)
{
  size_t data_size;
  FAR const char *upperdir = NULL;
  FAR const char *lowerdir = NULL;
  FAR char *dup;
  FAR char *tmp;
  FAR char *tok;
  int ret;

  DEBUGASSERT(data != NULL);
  data_size = strlen(data) + 1;

  /* Parse options from mount syscall */

  dup = tmp = lib_get_tempbuffer(data_size);
  if (!dup)
    {
      return -ENOMEM;
    }

  memcpy(dup, data, data_size);

  while ((tok = strsep(&tmp, ",")))
    {
      if (strncmp(tok, "upperdir=", 9) == 0)
        {
          upperdir = tok + 9;
        }
      else if (strncmp(tok, "lowerdir=", 9) == 0)
        {
          lowerdir = tok + 9;
        }
      else if (strcmp(tok, "overlay") != 0)
        {
          lib_put_tempbuffer(dup);
          return -EINVAL;
        }
    }

  if (upperdir == NULL || lowerdir == NULL || upperdir[0] == '\0' ||
      lowerdir[0] == '\0' ||
      strcmp(upperdir, lowerdir) == 0)
    {
      lib_put_tempbuffer(dup);
      return -EINVAL;
    }

  if ((strncmp(upperdir, lowerdir, strlen(upperdir)) == 0 &&
       (lowerdir[strlen(upperdir)] == '/' ||
        lowerdir[strlen(upperdir)] == '\0')) ||
      (strncmp(lowerdir, upperdir, strlen(lowerdir)) == 0 &&
       (upperdir[strlen(lowerdir)] == '/' ||
        upperdir[strlen(lowerdir)] == '\0')))
    {
      lib_put_tempbuffer(dup);
      return -EINVAL;
    }

  ret = overlayfs_dobind(upperdir, lowerdir, handle);
  lib_put_tempbuffer(dup);

  return ret;
}

/****************************************************************************
 * Name: overlayfs_unbind
 ****************************************************************************/

static int overlayfs_unbind(FAR void *handle, FAR struct inode **blkdriver,
                          unsigned int flags)
{
  FAR struct overlayfs_inode_s *ui;
  int ret;

  finfo("handle=%p blkdriver=%p flags=%x\n", handle, blkdriver, flags);

  /* Recover the overlay file system data from the struct inode instance */

  DEBUGASSERT(handle != NULL);
  ui = (FAR struct overlayfs_inode_s *)handle;

  /* Get exclusive access to the file system data structures */

  /* The VFS holds the inode tree lock during unbind. */

  ret = nxmutex_trylock(&ui->ui_lock);
  if (ret < 0)
    {
      return ret;
    }

  if (ui->ui_nopen != 0)
    {
      nxmutex_unlock(&ui->ui_lock);
      return -EBUSY;
    }

  ret = overlayfs_retry_cleanup(ui);
  nxmutex_unlock(&ui->ui_lock);
  if (ret < 0)
    {
      return ret;
    }

  overlayfs_destroy(ui);
  return OK;
}

/****************************************************************************
 * Name: overlayfs_statfs
 ****************************************************************************/

static int overlayfs_statfs_locked(FAR struct inode *mountpt,
                          FAR struct statfs *buf)
{
  FAR struct overlayfs_inode_s *ui;
  FAR const struct mountpt_operations *ops;
  int ret;

  finfo("mountpt=%p buf=%p\n", mountpt, buf);

  /* Recover the overlay file system data from the struct inode instance */

  DEBUGASSERT(mountpt != NULL && mountpt->i_private != NULL && buf != NULL);
  ui = mountpt->i_private;

  ops = ui->ui_fs[0].um_node->u.i_mops;
  if (ops->statfs == NULL)
    {
      return -ENOSYS;
    }

  ret = ops->statfs(ui->ui_fs[0].um_node, buf);
  if (ret >= 0)
    {
      buf->f_type = UNIONFS_MAGIC;
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_unlink
 ****************************************************************************/

static int overlayfs_unlink_locked(FAR struct inode *mountpt,
                                    FAR const char *relpath)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  FAR struct inode *upper = ui->ui_fs[0].um_node;
  FAR struct inode *lower = ui->ui_fs[1].um_node;
  FAR char *marker = NULL;
  struct stat st;
  uint8_t index;
  int ret;

  ret = overlayfs_retry_cleanup(ui);
  if (ret < 0)
    {
      return ret;
    }

  ret = overlayfs_visible(ui, relpath, &index, &st);
  if (ret < 0)
    {
      return ret;
    }

  if (!S_ISREG(st.st_mode))
    {
      return S_ISDIR(st.st_mode) ? -EISDIR : -EACCES;
    }

  if (index == 1)
    {
      ret = overlayfs_create_whiteout(ui, relpath, &marker);
    }
  else
    {
      if (upper->u.i_mops->unlink == NULL)
        {
          return -ENOSYS;
        }

      ret = lower->u.i_mops->stat(lower, relpath, &st);
      if (ret >= 0)
        {
          ret = overlayfs_create_whiteout(ui, relpath, &marker);
          if (ret < 0)
            {
              return ret;
            }
        }
      else if (ret != -ENOENT && ret != -ENOTDIR)
        {
          return ret;
        }

      ret = upper->u.i_mops->unlink(upper, relpath);
      if (ret < 0)
        {
          overlayfs_rollback_whiteout(ui, marker);
        }
    }

  fs_heap_free(marker);
  return ret;
}

/****************************************************************************
 * Name: overlayfs_mkdir
 ****************************************************************************/

static int overlayfs_mkdir_locked(FAR struct inode *mountpt,
                                   FAR const char *relpath, mode_t mode)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  FAR struct inode *upper = ui->ui_fs[0].um_node;
  FAR struct inode *lower = ui->ui_fs[1].um_node;
  FAR const struct mountpt_operations *ops = upper->u.i_mops;
  FAR char *temp;
  FAR char *marker;
  struct stat st;
  uint8_t index;
  bool made;
  bool opaque;
  int ret;

  if (overlayfs_hidden_name(relpath))
    {
      return -EINVAL;
    }

  ret = overlayfs_retry_cleanup(ui);
  if (ret < 0)
    {
      return ret;
    }

  ret = overlayfs_visible(ui, relpath, &index, &st);
  if (ret != -ENOENT)
    {
      return ret < 0 ? ret : -EEXIST;
    }

  ret = lower->u.i_mops->stat(lower, relpath, &st);
  if (ret < 0 && ret != -ENOENT && ret != -ENOTDIR)
    {
      return ret;
    }

  opaque = ret >= 0 && S_ISDIR(st.st_mode);
  if (ops->mkdir == NULL ||
      (opaque && (ops->rename == NULL || ops->rmdir == NULL ||
                  ops->unlink == NULL || ops->opendir == NULL ||
                  ops->readdir == NULL || ops->closedir == NULL)))
    {
      return -ENOSYS;
    }

  ret = overlayfs_ensure_parent(ui, relpath);
  if (ret < 0)
    {
      return ret;
    }

  if (!opaque)
    {
      return ops->mkdir(upper, relpath, mode);
    }

  ret = overlayfs_temp_dir(ui, relpath, &temp, mode, true);
  if (ret < 0)
    {
      return ret;
    }

  marker = unionfs_relpath(temp, OVERLAYFS_OPAQUE);
  if (marker == NULL)
    {
      ret = -ENOMEM;
    }
  else
    {
      ret = overlayfs_create_marker(ui, marker, &made);
      fs_heap_free(marker);
    }

  if (ret >= 0)
    {
      ret = ops->rename(upper, temp, relpath);
    }

  if (ret < 0)
    {
      overlayfs_discard(ui, temp, true);
    }
  else
    {
      fs_heap_free(temp);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_rmdir
 ****************************************************************************/

static int overlayfs_rmdir_locked(FAR struct inode *mountpt,
                                   FAR const char *relpath)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  FAR struct inode *upper = ui->ui_fs[0].um_node;
  FAR struct inode *lower = ui->ui_fs[1].um_node;
  FAR const struct mountpt_operations *ops = upper->u.i_mops;
  FAR char *marker = NULL;
  FAR char *temp = NULL;
  struct stat st;
  uint8_t index;
  int ret;

  if (*relpath == '\0')
    {
      return -EBUSY;
    }

  ret = overlayfs_retry_cleanup(ui);
  if (ret < 0)
    {
      return ret;
    }

  ret = overlayfs_visible(ui, relpath, &index, &st);
  if (ret < 0 || !S_ISDIR(st.st_mode))
    {
      return ret < 0 ? ret : -ENOTDIR;
    }

  ret = overlayfs_dir_empty(mountpt, relpath);
  if (ret < 0)
    {
      return ret;
    }

  if (index == 1)
    {
      ret = overlayfs_create_whiteout(ui, relpath, &marker);
      fs_heap_free(marker);
      return ret;
    }

  if (ops->rmdir == NULL)
    {
      return -ENOSYS;
    }

  ret = overlayfs_scan_markers(upper, relpath, false);
  if (ret < 0)
    {
      return ret;
    }

  if (ret > 0)
    {
      if (ops->rename == NULL || ops->unlink == NULL)
        {
          return -ENOSYS;
        }

      ret = overlayfs_temp_dir(ui, relpath, &temp, 0, false);
      if (ret < 0)
        {
          return ret;
        }
    }

  ret = lower->u.i_mops->stat(lower, relpath, &st);
  if (ret >= 0)
    {
      ret = overlayfs_create_whiteout(ui, relpath, &marker);
    }
  else if (ret == -ENOENT || ret == -ENOTDIR)
    {
      ret = OK;
    }

  if (ret >= 0)
    {
      ret = temp == NULL ? ops->rmdir(upper, relpath) :
            ops->rename(upper, relpath, temp);
      if (ret < 0)
        {
          overlayfs_rollback_whiteout(ui, marker);
        }
    }

  fs_heap_free(marker);
  if (ret >= 0 && temp != NULL)
    {
      /* The name has been removed.  Retain the scratch path on error. */

      overlayfs_discard(ui, temp, true);
    }
  else
    {
      fs_heap_free(temp);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_rename
 ****************************************************************************/

static int overlayfs_rename_locked(FAR struct inode *mountpt,
                                    FAR const char *oldrelpath,
                                    FAR const char *newrelpath)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  FAR struct inode *upper = ui->ui_fs[0].um_node;
  FAR struct inode *lower = ui->ui_fs[1].um_node;
  FAR const struct mountpt_operations *ops = upper->u.i_mops;
  FAR char *marker = NULL;
  struct stat oldst;
  struct stat st;
  bool source_lower;
  uint8_t index;
  uint8_t newindex;
  int ret;

  if (overlayfs_hidden_name(newrelpath))
    {
      return -EINVAL;
    }

  if (strcmp(oldrelpath, newrelpath) == 0)
    {
      return OK;
    }

  ret = overlayfs_retry_cleanup(ui);
  if (ret < 0)
    {
      return ret;
    }

  ret = overlayfs_visible(ui, oldrelpath, &index, &oldst);
  if (ret < 0)
    {
      return ret;
    }

  ret = lower->u.i_mops->stat(lower, oldrelpath, &st);
  if (ret < 0 && ret != -ENOENT && ret != -ENOTDIR)
    {
      return ret;
    }

  source_lower = ret >= 0;
  if (S_ISDIR(oldst.st_mode) && source_lower)
    {
      return -EXDEV;
    }

  ret = overlayfs_visible(ui, newrelpath, &newindex, &st);
  if (ret >= 0)
    {
      if (S_ISDIR(st.st_mode) != S_ISDIR(oldst.st_mode))
        {
          return S_ISDIR(st.st_mode) ? -EISDIR : -ENOTDIR;
        }

      if (S_ISDIR(st.st_mode))
        {
          ret = overlayfs_dir_empty(mountpt, newrelpath);
          if (ret < 0)
            {
              return ret;
            }
        }
    }
  else if (ret != -ENOENT)
    {
      return ret;
    }

  if (S_ISDIR(oldst.st_mode))
    {
      ret = lower->u.i_mops->stat(lower, newrelpath, &st);
      if (ret != -ENOENT && ret != -ENOTDIR)
        {
          return ret < 0 ? ret : -EXDEV;
        }
    }

  if (ops->rename == NULL)
    {
      return -ENOSYS;
    }

  ret = overlayfs_ensure_parent(ui, newrelpath);
  if (ret < 0)
    {
      return ret;
    }

  if (index == 1)
    {
      /* Keep the copied source visible until the backing rename succeeds. */

      ret = overlayfs_copyup(ui, oldrelpath, &oldst, NULL, NULL, 0);
      if (ret < 0)
        {
          return ret;
        }
    }

  if (source_lower)
    {
      ret = overlayfs_create_whiteout(ui, oldrelpath, &marker);
    }

  if (ret >= 0)
    {
      ret = ops->rename(upper, oldrelpath, newrelpath);
    }

  if (ret < 0 && overlayfs_rollback_whiteout(ui, marker) >= 0 &&
      index == 1)
    {
      int err = ops->unlink(upper, oldrelpath);

      if (err < 0)
        {
          ferr("ERROR: OverlayFS source copy retained %s: %d\n",
               oldrelpath, err);
        }
    }

  fs_heap_free(marker);
  return ret;
}

/****************************************************************************
 * Name: overlayfs_stat
 ****************************************************************************/

static int overlayfs_stat_locked(FAR struct inode *mountpt,
                                FAR const char *relpath,
                                FAR struct stat *buf)
{
  FAR struct overlayfs_inode_s *ui;
  uint8_t index;

  finfo("relpath: %s\n", relpath);

  /* Recover the overlay file system data from the struct inode instance */

  DEBUGASSERT(mountpt != NULL && mountpt->i_private != NULL &&
              relpath != NULL);
  ui = mountpt->i_private;

  return overlayfs_visible(ui, relpath, &index, buf);
}

/****************************************************************************
 * Name: overlayfs_chstat
 ****************************************************************************/

static int overlayfs_chstat_locked(FAR struct inode *mountpt,
                                    FAR const char *relpath,
                                    FAR const struct stat *buf, int flags)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  FAR struct inode *upper = ui->ui_fs[0].um_node;
  struct stat st;
  uint8_t index;
  int ret;

  ret = overlayfs_retry_cleanup(ui);
  if (ret < 0)
    {
      return ret;
    }

  ret = overlayfs_visible(ui, relpath, &index, &st);
  if (ret < 0)
    {
      return ret;
    }

  if (upper->u.i_mops->chstat == NULL)
    {
      return -ENOSYS;
    }

  if (index == 1)
    {
      return overlayfs_copyup(ui, relpath, &st, NULL, buf, flags);
    }

  return upper->u.i_mops->chstat(upper, relpath, buf, flags);
}

#ifdef CONFIG_FS_LINKS
/****************************************************************************
 * Name: overlayfs_link
 ****************************************************************************/

static int overlayfs_link(FAR struct inode *mountpt,
                        FAR const char *relpath1,
                        FAR const char *relpath2)
{
  UNUSED(mountpt);
  UNUSED(relpath1);
  UNUSED(relpath2);
  return -ENOSYS;
}

/****************************************************************************
 * Name: overlayfs_symlink
 ****************************************************************************/

static int overlayfs_symlink(FAR struct inode *mountpt,
                           FAR const char *target,
                           FAR const char *relpath)
{
  UNUSED(mountpt);
  UNUSED(target);
  UNUSED(relpath);
  return -ENOSYS;
}

/****************************************************************************
 * Name: overlayfs_readlink
 ****************************************************************************/

static ssize_t overlayfs_readlink(FAR struct inode *mountpt,
                                FAR const char *relpath,
                                FAR char *buf, size_t bufsize)
{
  UNUSED(mountpt);
  UNUSED(relpath);
  UNUSED(buf);
  UNUSED(bufsize);
  return -ENOSYS;
}

/****************************************************************************
 * Name: overlayfs_lstat
 ****************************************************************************/

static int overlayfs_lstat(FAR struct inode *mountpt,
                         FAR const char *relpath,
                         FAR struct stat *buf)
{
  return overlayfs_stat(mountpt, relpath, buf);
}

#endif

/****************************************************************************
 * Name: overlayfs_getmount
 ****************************************************************************/

static int overlayfs_getmount(FAR const char *path, FAR struct inode **inode)
{
  FAR struct inode *minode;
  struct inode_search_s desc;
  int ret;

  /* Find the mountpt */

  ret = inode_search_setup(&desc, path, true);
  if (ret < 0)
    {
      return ret;
    }

  ret = inode_search(&desc, &minode);
  if (ret < 0)
    {
      /* Mountpoint inode not found */

      goto errout_with_search;
    }

  /* Get the search results */

  DEBUGASSERT(minode != NULL);

  /* Verify that the inode is a mountpoint.
   *
   * REVISIT: If desc.relpath points to a non-empty string, then the path
   * does not really refer to a mountpoint but, rather, to a some entity
   * within the mounted volume.
   */

  if (!INODE_IS_MOUNTPT(minode) || desc.relpath == NULL ||
      *desc.relpath != '\0' ||
      minode->i_parent == NULL || minode->i_child != NULL ||
      minode->u.i_mops == &g_unionfs_writable_operations)
    {
      /* Inode was found, but is it is not a mounpoint */

      ret = -EINVAL;
      goto errout_with_search;
    }

  if (minode->u.i_mops->stat == NULL || minode->u.i_mops->unbind == NULL)
    {
      ret = -ENOSYS;
      goto errout_with_search;
    }

  /* Success! */

  inode_addref(minode);
  *inode = minode;
  inode_search_release(&desc);
  return OK;

errout_with_search:
  inode_search_release(&desc);
  return ret;
}

/****************************************************************************
 * Name: overlayfs_dobind
 ****************************************************************************/

static int overlayfs_dobind(FAR const char *fspath1,
                          FAR const char *fspath2, FAR void **handle)
{
  FAR struct overlayfs_inode_s *ui;
  int ret;

  DEBUGASSERT(fspath1 != NULL && fspath2 != NULL && handle != NULL);

  /* Allocate a structure a structure that will describe the overlay file
   * system.
   */

  ui = (FAR struct overlayfs_inode_s *)
    fs_heap_zalloc(sizeof(struct overlayfs_inode_s));
  if (!ui)
    {
      ferr("ERROR: Failed to allocated overlay FS state structure\n");
      return -ENOMEM;
    }

  nxmutex_init(&ui->ui_lock);

  /* Get the inodes associated with fspath1 and fspath2 */

  ret = overlayfs_getmount(fspath1, &ui->ui_fs[0].um_node);
  if (ret < 0)
    {
      ferr("ERROR: overlayfs_getmount(fspath1) failed: %d\n", ret);
      goto errout_with_uinode;
    }

  ret = overlayfs_getmount(fspath2, &ui->ui_fs[1].um_node);
  if (ret < 0)
    {
      ferr("ERROR: overlayfs_getmount(fspath2) failed: %d\n", ret);
      goto errout_with_fs1;
    }

  if (ui->ui_fs[0].um_node == ui->ui_fs[1].um_node)
    {
      ret = -EINVAL;
      goto errout_with_fs2;
    }

  if (atomic_read(&ui->ui_fs[0].um_node->i_crefs) !=
      INODE_MOUNT_REFS(ui->ui_fs[0].um_node) + 1 ||
      atomic_read(&ui->ui_fs[1].um_node->i_crefs) !=
      INODE_MOUNT_REFS(ui->ui_fs[1].um_node) + 1)
    {
      ret = -EBUSY;
      goto errout_with_fs2;
    }

  ret = inode_checkpathperm(ui->ui_fs[0].um_node->i_parent, W_OK | X_OK,
                            INODE_CHECK_LOCKED);
  if (ret >= 0)
    {
      ret = inode_checkpathperm(ui->ui_fs[1].um_node->i_parent, W_OK | X_OK,
                                INODE_CHECK_LOCKED);
    }

  if (ret < 0)
    {
      goto errout_with_fs2;
    }

  /* Unlink the contained mountpoint inodes from the pseudo file system.
   * The inodes will be marked as deleted so that they will be removed when
   * the reference count decrements to zero in inode_release().  Because we
   * hold a reference count on the inodes, they will not be deleted until
   * this logic calls inode_release() in the overlayfs_destroy() function.
   */

  ret = inode_remove(fspath1);
  if (ret != -EBUSY)
    {
      goto errout_with_fs2;
    }

  ret = inode_remove(fspath2);
  DEBUGASSERT(ret == -EBUSY);

  if (INODE_MOUNT_REFS(ui->ui_fs[0].um_node) == 2)
    {
      inode_release(ui->ui_fs[0].um_node);
    }

  if (INODE_MOUNT_REFS(ui->ui_fs[1].um_node) == 2)
    {
      inode_release(ui->ui_fs[1].um_node);
    }

  *handle = ui;
  return OK;

errout_with_fs2:
  inode_release(ui->ui_fs[1].um_node);

errout_with_fs1:
  inode_release(ui->ui_fs[0].um_node);

errout_with_uinode:
  nxmutex_destroy(&ui->ui_lock);
  fs_heap_free(ui);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: overlayfs_read
 ****************************************************************************/

static ssize_t overlayfs_read(FAR struct file *filep, FAR char *buffer,
                            size_t buflen)
{
  FAR struct overlayfs_inode_s *ui = filep->f_inode->i_private;
  ssize_t ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_read_locked(filep, buffer, buflen);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_write
 ****************************************************************************/

static ssize_t overlayfs_write(FAR struct file *filep,
                             FAR const char *buffer,
                             size_t buflen)
{
  FAR struct overlayfs_inode_s *ui = filep->f_inode->i_private;
  ssize_t ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_write_locked(filep, buffer, buflen);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_seek
 ****************************************************************************/

static off_t overlayfs_seek(FAR struct file *filep, off_t offset, int whence)
{
  FAR struct overlayfs_inode_s *ui = filep->f_inode->i_private;
  off_t ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_seek_locked(filep, offset, whence);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_ioctl
 ****************************************************************************/

static int overlayfs_ioctl(FAR struct file *filep, int cmd,
                         unsigned long arg)
{
  FAR struct overlayfs_inode_s *ui = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_ioctl_locked(filep, cmd, arg);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_sync
 ****************************************************************************/

static int overlayfs_sync(FAR struct file *filep)
{
  FAR struct overlayfs_inode_s *ui = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_sync_locked(filep);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_fstat
 ****************************************************************************/

static int overlayfs_fstat(FAR const struct file *filep,
                         FAR struct stat *buf)
{
  FAR struct overlayfs_inode_s *ui = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_fstat_locked(filep, buf);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_fchstat
 ****************************************************************************/

static int overlayfs_fchstat(FAR const struct file *filep,
                           FAR const struct stat *buf, int flags)
{
  FAR struct overlayfs_inode_s *ui = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_fchstat_locked(filep, buf, flags);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_truncate
 ****************************************************************************/

static int overlayfs_truncate(FAR struct file *filep, off_t length)
{
  FAR struct overlayfs_inode_s *ui = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_truncate_locked(filep, length);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_opendir
 ****************************************************************************/

static int overlayfs_opendir(FAR struct inode *mountpt,
                           FAR const char *relpath,
                           FAR struct fs_dirent_s **dir)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_opendir_locked(mountpt, relpath, dir);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_closedir
 ****************************************************************************/

static int overlayfs_closedir(FAR struct inode *mountpt,
                            FAR struct fs_dirent_s *dir)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_closedir_locked(mountpt, dir);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_readdir
 ****************************************************************************/

static int overlayfs_readdir(FAR struct inode *mountpt,
                           FAR struct fs_dirent_s *dir,
                           FAR struct dirent *entry)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_readdir_locked(mountpt, dir, entry);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_rewinddir
 ****************************************************************************/

static int overlayfs_rewinddir(FAR struct inode *mountpt,
                             FAR struct fs_dirent_s *dir)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_rewinddir_locked(mountpt, dir);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_statfs
 ****************************************************************************/

static int overlayfs_statfs(FAR struct inode *mountpt,
                          FAR struct statfs *buf)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_statfs_locked(mountpt, buf);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_unlink
 ****************************************************************************/

static int overlayfs_unlink(FAR struct inode *mountpt,
                          FAR const char *relpath)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_unlink_locked(mountpt, relpath);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_mkdir
 ****************************************************************************/

static int overlayfs_mkdir(FAR struct inode *mountpt,
                         FAR const char *relpath,
                         mode_t mode)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_mkdir_locked(mountpt, relpath, mode);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_rmdir
 ****************************************************************************/

static int overlayfs_rmdir(FAR struct inode *mountpt,
                         FAR const char *relpath)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_rmdir_locked(mountpt, relpath);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_rename
 ****************************************************************************/

static int overlayfs_rename(FAR struct inode *mountpt,
                          FAR const char *oldrelpath,
                          FAR const char *newrelpath)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_rename_locked(mountpt, oldrelpath, newrelpath);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_stat
 ****************************************************************************/

static int overlayfs_stat(FAR struct inode *mountpt, FAR const char *relpath,
                        FAR struct stat *buf)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_stat_locked(mountpt, relpath, buf);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: overlayfs_chstat
 ****************************************************************************/

static int overlayfs_chstat(FAR struct inode *mountpt,
                          FAR const char *relpath,
                          FAR const struct stat *buf, int flags)
{
  FAR struct overlayfs_inode_s *ui = mountpt->i_private;
  int ret;

  ret = nxmutex_lock(&ui->ui_lock);
  if (ret >= 0)
    {
      ret = overlayfs_chstat_locked(mountpt, relpath, buf, flags);
      nxmutex_unlock(&ui->ui_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: unionfs_overlay_option
 ****************************************************************************/

bool unionfs_overlay_option(FAR const char *options)
{
  FAR const char *end;

  while (options != NULL)
    {
      end = strchr(options, ',');
      if ((end == NULL && strcmp(options, "overlay") == 0) ||
          (end != NULL && end - options == 7 &&
           strncmp(options, "overlay", 7) == 0))
        {
          return true;
        }

      options = end == NULL ? NULL : end + 1;
    }

  return false;
}

#endif /* !CONFIG_DISABLE_MOUNTPOINT && CONFIG_FS_UNIONFS_WRITABLE */
