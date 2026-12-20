/****************************************************************************
 * fs/littlefs/lfs_vfs.c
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

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <nuttx/crc16.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/kmalloc.h>
#include <nuttx/lib/lib.h>
#include <nuttx/mtd/mtd.h>
#include <nuttx/mutex.h>

#include <sys/statfs.h>

#include "inode/inode.h"
#include "littlefs/lfs.h"
#include "littlefs/lfs_util.h"
#include "fs_heap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_C99_BOOL
#  error littlefs requires CONFIG_C99_BOOL to be selected
#endif

#define LITTLEFS_OPTLEN(opt) (sizeof(opt) - 1)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct littlefs_dir_s
{
  struct fs_dirent_s    base;
  struct lfs_dir        dir;
};

struct littlefs_file_s
{
  struct lfs_file       file;
  int                   refs;
  char                  relpath[1];
};

/* This structure represents the overall mountpoint state. An instance of
 * this structure is retained as inode private data on each mountpoint that
 * is mounted with a littlefs filesystem.
 */

struct littlefs_mountpt_s
{
  mutex_t               lock;
  FAR struct inode     *drv;
  struct mtd_geometry_s geo;
  struct lfs_config     cfg;
  struct lfs            lfs;
  bool                  readonly;
};

/* NuttX specific file attributes.
 *
 * If CONFIG_FS_LITTLEFS_ATTR_UPDATE is enabled, we store this structure
 * on-disk as a littlefs user attribute with type=0.
 *
 * Note: the fields of this structure are in the host-endian, even on-disk.
 */

struct littlefs_attr_s
{
  uint32_t at_ver;     /* For the later extension */
  uint32_t at_mode;    /* File type, attributes, and access mode bits */
  uint32_t at_uid;     /* User ID of file */
  uint32_t at_gid;     /* Group ID of file */
  uint64_t at_atim;    /* Time of last access */
  uint64_t at_mtim;    /* Time of last modification */
  uint64_t at_ctim;    /* Time of last status change */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int     littlefs_open(FAR struct file *filep, FAR const char *relpath,
                             int oflags, mode_t mode);
static int     littlefs_close(FAR struct file *filep);
static ssize_t littlefs_read(FAR struct file *filep, FAR char *buffer,
                             size_t buflen);
static ssize_t littlefs_write(FAR struct file *filep, FAR const char *buffer,
                              size_t buflen);
static off_t   littlefs_seek(FAR struct file *filep, off_t offset,
                             int whence);
static int     littlefs_ioctl(FAR struct file *filep, int cmd,
                              unsigned long arg);

static int     littlefs_sync(FAR struct file *filep);
static int     littlefs_dup(FAR const struct file *oldp,
                            FAR struct file *newp);
static int     littlefs_fstat(FAR const struct file *filep,
                              FAR struct stat *buf);
static int     littlefs_truncate(FAR struct file *filep,
                                 off_t length);

static int     littlefs_opendir(FAR struct inode *mountpt,
                                FAR const char *relpath,
                                FAR struct fs_dirent_s **dir);
static int     littlefs_closedir(FAR struct inode *mountpt,
                                 FAR struct fs_dirent_s *dir);
static int     littlefs_readdir(FAR struct inode *mountpt,
                                FAR struct fs_dirent_s *dir,
                                FAR struct dirent *entry);
static int     littlefs_rewinddir(FAR struct inode *mountpt,
                                  FAR struct fs_dirent_s *dir);

static int     littlefs_bind(FAR struct inode *driver,
                             FAR const void *data, FAR void **handle);
static int     littlefs_unbind(FAR void *handle, FAR struct inode **driver,
                               unsigned int flags);
static int     littlefs_statfs(FAR struct inode *mountpt,
                               FAR struct statfs *buf);

static int     littlefs_unlink(FAR struct inode *mountpt,
                               FAR const char *relpath);
static int     littlefs_mkdir(FAR struct inode *mountpt,
                              FAR const char *relpath, mode_t mode);
static int     littlefs_rmdir(FAR struct inode *mountpt,
                              FAR const char *relpath);
static int     littlefs_rename(FAR struct inode *mountpt,
                               FAR const char *oldrelpath,
                               FAR const char *newrelpath);
static int     littlefs_stat(FAR struct inode *mountpt,
                             FAR const char *relpath, FAR struct stat *buf);
#ifdef CONFIG_FS_LITTLEFS_ATTR_UPDATE
static int     littlefs_fchstat(FAR const struct file *filep,
                                FAR const struct stat *buf, int flags);
static int     littlefs_chstat(FAR struct inode *mountpt,
                               FAR const char *relpath,
                               FAR const struct stat *buf, int flags);
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* See fs_mount.c -- this structure is explicitly extern'ed there.
 * We use the old-fashioned kind of initializers so that this will compile
 * with any compiler.
 */

const struct mountpt_operations g_littlefs_operations =
{
  littlefs_open,          /* open */
  littlefs_close,         /* close */
  littlefs_read,          /* read */
  littlefs_write,         /* write */
  littlefs_seek,          /* seek */
  littlefs_ioctl,         /* ioctl */
  littlefs_truncate,      /* truncate */
  NULL,                   /* poll */
  NULL,                   /* readv */
  NULL,                   /* writev */
#ifdef CONFIG_FS_FILEMAP
  NULL,                   /* mmap */
#endif

  littlefs_sync,          /* sync */
  littlefs_dup,           /* dup */
  littlefs_fstat,         /* fstat */
#ifdef CONFIG_FS_LITTLEFS_ATTR_UPDATE
  littlefs_fchstat,       /* fchstat */
#else
  NULL,
#endif

  littlefs_opendir,       /* opendir */
  littlefs_closedir,      /* closedir */
  littlefs_readdir,       /* readdir */
  littlefs_rewinddir,     /* rewinddir */

  littlefs_bind,          /* bind */
  littlefs_unbind,        /* unbind */
  littlefs_statfs,        /* statfs */

  littlefs_unlink,        /* unlink */
  littlefs_mkdir,         /* mkdir */
  littlefs_rmdir,         /* rmdir */
  littlefs_rename,        /* rename */
  littlefs_stat,          /* stat */
#ifdef CONFIG_FS_LITTLEFS_ATTR_UPDATE
  littlefs_chstat         /* chstat */
#else
  NULL,
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: littlefs_convert_result
 ****************************************************************************/

static int littlefs_convert_result(int ret)
{
  switch (ret)
    {
      case LFS_ERR_IO:
        return -EIO;

      case LFS_ERR_CORRUPT:
        return -EFAULT;

      case LFS_ERR_NOENT:
        return -ENOENT;

      case LFS_ERR_EXIST:
        return -EEXIST;

      case LFS_ERR_NOTDIR:
        return -ENOTDIR;

      case LFS_ERR_ISDIR:
        return -EISDIR;

      case LFS_ERR_NOTEMPTY:
        return -ENOTEMPTY;

      case LFS_ERR_BADF:
        return -EBADF;

      case LFS_ERR_FBIG:
        return -EFBIG;

      case LFS_ERR_INVAL:
        return -EINVAL;

      case LFS_ERR_NOSPC:
        return -ENOSPC;

      case LFS_ERR_NOMEM:
        return -ENOMEM;

      case LFS_ERR_NOATTR:
        return -ENODATA;

      case LFS_ERR_NAMETOOLONG:
        return -ENAMETOOLONG;

      case LFS_ERR_OK:
      default:
        return ret;
    }
}

/****************************************************************************
 * Name: littlefs_convert_oflags
 ****************************************************************************/

static int littlefs_convert_oflags(int oflags)
{
  int ret = 0;

  switch (oflags & O_ACCMODE)
    {
      case O_RDONLY:
        ret |= LFS_O_RDONLY;
        break;

      case O_WRONLY:
        ret |= LFS_O_WRONLY;
        break;

      case O_RDWR:
        ret |= LFS_O_RDWR;
        break;
    }

  if ((oflags & O_CREAT) != 0)
    {
      ret |= LFS_O_CREAT;
    }

  if ((oflags & O_EXCL) != 0)
    {
      ret |= LFS_O_EXCL;
    }

  if ((oflags & O_APPEND) != 0)
    {
      ret |= LFS_O_APPEND;
    }

  if ((oflags & O_TRUNC) != 0)
    {
      ret |= LFS_O_TRUNC;
    }

  return ret;
}

/****************************************************************************
 * Name: littlefs_convert_path
 ****************************************************************************/

static FAR const char *littlefs_convert_path(FAR const char *path)
{
  /* littlefs 2.10.0 and later rejects an empty path ("").
   * use "/" instead.
   */

  if (path[0] == '\0')
    {
      path = "/";
    }

  return path;
}

#if defined(CONFIG_FS_PERMISSION) && defined(CONFIG_FS_LITTLEFS_ATTR_UPDATE)

/****************************************************************************
 * Name: littlefs_statbuf_locked
 ****************************************************************************/

static int littlefs_statbuf_locked(FAR struct littlefs_mountpt_s *fs,
                                   FAR const char *relpath,
                                   FAR struct stat *buf)
{
  struct lfs_info info;
  struct littlefs_attr_s attr;
  int ret;

  memset(buf, 0, sizeof(*buf));

  ret = lfs_stat(&fs->lfs, relpath, &info);
  if (ret < 0)
    {
      return littlefs_convert_result(ret);
    }

  ret = littlefs_convert_result(lfs_getattr(&fs->lfs, relpath, 0,
                                            &attr, sizeof(attr)));
  if (ret < 0)
    {
      if (ret != -ENODATA)
        {
          return ret;
        }

      memset(&attr, 0, sizeof(attr));
      attr.at_mode = S_IRWXG | S_IRWXU | S_IRWXO;
    }

  buf->st_mode         = attr.at_mode;
  buf->st_uid          = attr.at_uid;
  buf->st_gid          = attr.at_gid;
  buf->st_atim.tv_sec  = attr.at_atim / 1000000000ull;
  buf->st_atim.tv_nsec = attr.at_atim % 1000000000ull;
  buf->st_mtim.tv_sec  = attr.at_mtim / 1000000000ull;
  buf->st_mtim.tv_nsec = attr.at_mtim % 1000000000ull;
  buf->st_ctim.tv_sec  = attr.at_ctim / 1000000000ull;
  buf->st_ctim.tv_nsec = attr.at_ctim % 1000000000ull;
  buf->st_blksize      = fs->cfg.block_size;

  if (info.type == LFS_TYPE_REG)
    {
      buf->st_mode |= S_IFREG;
      buf->st_size = info.size;
    }
  else
    {
      buf->st_mode |= S_IFDIR;
      buf->st_size = 0;
    }

  buf->st_blocks = (buf->st_size + buf->st_blksize - 1) / buf->st_blksize;
  return OK;
}

/****************************************************************************
 * Name: littlefs_check_pathperm_locked
 ****************************************************************************/

static int littlefs_check_pathperm_locked(FAR struct littlefs_mountpt_s *fs,
                                          FAR const char *relpath,
                                          int final_amode)
{
  struct stat st;
  char subpath[PATH_MAX];
  size_t begin = 0;
  size_t end;
  int ret;

  while (relpath[begin] == '/')
    {
      begin++;
    }

  if (relpath[begin] == '\0')
    {
      return OK;
    }

  for (end = begin; ; end++)
    {
      if (relpath[end] != '\0' && relpath[end] != '/')
        {
          continue;
        }

      if (relpath[end] == '\0')
        {
          break;
        }

      if (end - begin >= PATH_MAX)
        {
          return -ENAMETOOLONG;
        }

      memcpy(subpath, relpath + begin, end - begin);
      subpath[end - begin] = '\0';

      ret = littlefs_statbuf_locked(fs, subpath, &st);
      if (ret < 0)
        {
          return ret;
        }

      ret = fs_checkmode(st.st_uid, st.st_gid, st.st_mode, X_OK);
      if (ret < 0)
        {
          return ret;
        }
    }

  /* Check permission on the final path component */

  ret = littlefs_statbuf_locked(fs, &relpath[begin], &st);
  if (ret < 0)
    {
      return ret;
    }

  return fs_checkmode(st.st_uid, st.st_gid, st.st_mode, final_amode);
}

/****************************************************************************
 * Name: littlefs_check_openperm_locked
 ****************************************************************************/

static int littlefs_check_openperm_locked(FAR struct littlefs_mountpt_s *fs,
                                          FAR const char *relpath,
                                          int oflags)
{
  return littlefs_check_pathperm_locked(fs, relpath,
                                        fs_open_amode(oflags));
}

/****************************************************************************
 * Name: littlefs_check_parentperm_locked
 ****************************************************************************/

static int littlefs_check_parentperm_locked(
                FAR struct littlefs_mountpt_s *fs,
                FAR const char *relpath, int amode)
{
  FAR const char *slash;
  char parent[PATH_MAX + 1];
  struct stat st;
  size_t pathlen;
  int ret;

  slash = strrchr(relpath, '/');
  if (slash == NULL || slash == relpath)
    {
      ret = littlefs_statbuf_locked(fs, "/", &st);
      if (ret < 0)
        {
          return ret;
        }

      return fs_checkmode(st.st_uid, st.st_gid, st.st_mode, amode);
    }

  pathlen = slash - relpath;
  if (pathlen > PATH_MAX)
    {
      return -ENAMETOOLONG;
    }

  memcpy(parent, relpath, pathlen);
  parent[pathlen] = '\0';

  ret = littlefs_statbuf_locked(fs, parent, &st);
  if (ret < 0)
    {
      return ret;
    }

  return fs_checkmode(st.st_uid, st.st_gid, st.st_mode, amode);
}

#endif /* CONFIG_FS_PERMISSION && CONFIG_FS_LITTLEFS_ATTR_UPDATE */

/****************************************************************************
 * Name: littlefs_open
 ****************************************************************************/

static int littlefs_open(FAR struct file *filep, FAR const char *relpath,
                         int oflags, mode_t mode)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
#if defined(CONFIG_FS_PERMISSION) && defined(CONFIG_FS_LITTLEFS_ATTR_UPDATE)
  struct lfs_info info;
#endif
  size_t len;
  int ret;

  /* Get the mountpoint inode reference from the file structure and the
   * mountpoint private data from the inode structure
   */

  inode = filep->f_inode;
  fs    = inode->i_private;

  /* Allocate memory for the open file */

  len  = strlen(relpath);
  priv = fs_heap_malloc(sizeof(*priv) + len);
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->refs = 1;
  memcpy(priv->relpath, relpath, len + 1);

  /* Lock */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      goto errlock;
    }

  /* Try to open the file */

  relpath = littlefs_convert_path(relpath);

#if defined(CONFIG_FS_PERMISSION) && defined(CONFIG_FS_LITTLEFS_ATTR_UPDATE)
  ret = lfs_stat(&fs->lfs, relpath, &info);
  if (ret == 0)
    {
      ret = littlefs_check_openperm_locked(fs, relpath, oflags);
      if (ret < 0)
        {
          goto errout;
        }
    }
  else if (ret == LFS_ERR_NOENT && (oflags & O_CREAT) != 0)
    {
      ret = littlefs_check_parentperm_locked(fs, relpath, W_OK | X_OK);
      if (ret < 0)
        {
          goto errout;
        }
    }
  else if (ret < 0)
    {
      /* Metadata read failed (e.g. LFS_ERR_IO). Do not continue with
       * the open: the failed read may have left the littlefs read
       * cache inconsistent, so opening based on it could expose stale
       * directory state. Match the other lfs_stat() call sites.
       */

      ret = littlefs_convert_result(ret);
      goto errout;
    }
#endif

  oflags = littlefs_convert_oflags(oflags);
  if (fs->readonly)
    {
      if (oflags != LFS_O_RDONLY)
        {
          ret = -EROFS;
          goto errout;
        }
    }

  ret = littlefs_convert_result(lfs_file_open(&fs->lfs, &priv->file,
                                              relpath, oflags));
  if (ret < 0)
    {
      /* Error opening file */

      goto errout;
    }

#ifdef CONFIG_FS_LITTLEFS_ATTR_UPDATE
  if (oflags & LFS_O_CREAT)
    {
      struct littlefs_attr_s attr;
      struct timespec time;

      clock_gettime(CLOCK_REALTIME, &time);
      memset(&attr, 0, sizeof(attr));
      attr.at_mode = mode;
#ifdef CONFIG_FS_PERMISSION
      attr.at_uid = geteuid();
      attr.at_gid = getegid();
#endif
      attr.at_ctim = 1000000000ull * time.tv_sec + time.tv_nsec;
      attr.at_atim = attr.at_ctim;
      attr.at_mtim = attr.at_ctim;
      ret = littlefs_convert_result(lfs_setattr(&fs->lfs, relpath, 0,
                                                &attr, sizeof(attr)));
      if (ret < 0)
        {
          lfs_remove(&fs->lfs, relpath);
          goto errout_with_file;
        }
    }
#endif

  /* In append mode, we need to set the file pointer to the end of the
   * file.
   */

  if (oflags & LFS_O_APPEND)
    {
      ret = littlefs_convert_result(lfs_file_seek(&fs->lfs, &priv->file,
                                                  0, LFS_SEEK_END));
      if (ret >= 0)
        {
          filep->f_pos = ret;
        }
      else
        {
          goto errout_with_file;
        }
    }

  /* In case of O_TRUNC, sync to commit the truncation.
   *
   * For example, consider a 6MB file on an 8MB filesystem.
   * Open the file with O_TRUNC and (re)write some data until it grows
   * to 6MB. Without this sync, it ends up with ENOSPC because
   * littlefs doesn't commit the updates until sync/close and thus
   * doesn't recycle the truncated space. Although it's normal for
   * filesystems like littlefs, we automatically sync the truncation
   * here to allow such a sequence to succeed, assuming it's what many
   * of NuttX users expect.
   *
   * CAVEAT: On the other hand, this might surprise users who are familiar
   * with the bare littlefs semantics.
   */

  if (oflags & LFS_O_TRUNC)
    {
      lfs_file_sync(&fs->lfs, &priv->file);
    }

  nxmutex_unlock(&fs->lock);

  /* Attach the private date to the struct file instance */

  filep->f_priv = priv;
  return OK;

errout_with_file:
  lfs_file_close(&fs->lfs, &priv->file);
errout:
  nxmutex_unlock(&fs->lock);
errlock:
  fs_heap_free(priv);
  return ret;
}

/****************************************************************************
 * Name: littlefs_close
 ****************************************************************************/

static int littlefs_close(FAR struct file *filep)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
  int ret;

  /* Recover our private data from the struct file instance */

  priv  = filep->f_priv;
  inode = filep->f_inode;
  fs    = inode->i_private;

  /* Close the file */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (--priv->refs <= 0)
    {
      ret = littlefs_convert_result(lfs_file_close(&fs->lfs, &priv->file));
    }

  nxmutex_unlock(&fs->lock);
  if (priv->refs <= 0)
    {
      fs_heap_free(priv);
    }

  return ret;
}

/****************************************************************************
 * Name: littlefs_read
 ****************************************************************************/

static ssize_t littlefs_read(FAR struct file *filep, FAR char *buffer,
                             size_t buflen)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
  ssize_t ret;

  /* Recover our private data from the struct file instance */

  priv  = filep->f_priv;
  inode = filep->f_inode;
  fs    = inode->i_private;

  /* Call LFS to perform the read */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (filep->f_pos != priv->file.pos)
    {
      ret = littlefs_convert_result(lfs_file_seek(&fs->lfs, &priv->file,
                                                  filep->f_pos,
                                                  LFS_SEEK_SET));
      if (ret < 0)
        {
          goto out;
        }
    }

  ret = littlefs_convert_result(lfs_file_read(&fs->lfs, &priv->file,
                                              buffer, buflen));
  if (ret > 0)
    {
      filep->f_pos += ret;
    }

out:
  nxmutex_unlock(&fs->lock);
  return ret;
}

/****************************************************************************
 * Name: littlefs_write
 ****************************************************************************/

static ssize_t littlefs_write(FAR struct file *filep, const char *buffer,
                              size_t buflen)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
  ssize_t ret;

  /* Recover our private data from the struct file instance */

  priv  = filep->f_priv;
  inode = filep->f_inode;
  fs    = inode->i_private;

  /* Call LFS to perform the write */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (filep->f_pos != priv->file.pos)
    {
      ret = littlefs_convert_result(lfs_file_seek(&fs->lfs, &priv->file,
                                                  filep->f_pos,
                                                  LFS_SEEK_SET));
      if (ret < 0)
        {
          goto out;
        }
    }

  ret = littlefs_convert_result(lfs_file_write(&fs->lfs, &priv->file,
                                               buffer, buflen));
  if (ret > 0)
    {
      filep->f_pos += ret;
    }

out:
  nxmutex_unlock(&fs->lock);
  return ret;
}

/****************************************************************************
 * Name: littlefs_seek
 ****************************************************************************/

static off_t littlefs_seek(FAR struct file *filep, off_t offset, int whence)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
  off_t ret;

  /* Recover our private data from the struct file instance */

  priv  = filep->f_priv;
  inode = filep->f_inode;
  fs    = inode->i_private;

  /* Call LFS to perform the seek */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = littlefs_convert_result(lfs_file_seek(&fs->lfs, &priv->file,
                                              offset, whence));
  if (ret >= 0)
    {
      filep->f_pos = ret;
    }

  nxmutex_unlock(&fs->lock);
  return ret;
}

/****************************************************************************
 * Name: littlefs_ioctl
 ****************************************************************************/

static int littlefs_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct littlefs_mountpt_s *fs;
#ifdef CONFIG_FS_LITTLEFS_GETPATH
  FAR struct littlefs_file_s *priv;
#endif
  FAR struct inode *inode;
  FAR struct inode *drv;
  int ret;

  /* Recover our private data from the struct file instance */

#ifdef CONFIG_FS_LITTLEFS_GETPATH
  priv  = filep->f_priv;
#endif
  inode = filep->f_inode;
  fs    = inode->i_private;
  drv   = fs->drv;

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
#ifdef CONFIG_FS_LITTLEFS_GETPATH
      case FIOC_FILEPATH:
        {
          FAR char *path = (FAR char *)(uintptr_t)arg;

          ret = inode_getpath(inode, path, PATH_MAX);
          if (ret >= 0)
            {
              /* lfs_file_path() cannot walk back from a directory's
               * continuation block, so report the path given to open().
               */

              strlcat(path, priv->relpath, PATH_MAX);
            }
        }
        break;
#endif

      default:
        {
          if (INODE_IS_MTD(drv))
            {
              ret = MTD_IOCTL(drv->u.i_mtd, cmd, arg);
            }
          else
            {
              if (drv->u.i_bops->ioctl != NULL)
                {
                  ret = drv->u.i_bops->ioctl(drv, cmd, arg);
                }
              else
                {
                  ret = -ENOTTY;
                }
            }
        }
    }

  nxmutex_unlock(&fs->lock);
  return ret;
}

/****************************************************************************
 * Name: littlefs_sync
 *
 * Description: Synchronize the file state on disk to match internal, in-
 *   memory state.
 *
 ****************************************************************************/

static int littlefs_sync(FAR struct file *filep)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
  int ret;

  /* Recover our private data from the struct file instance */

  priv  = filep->f_priv;
  inode = filep->f_inode;
  fs    = inode->i_private;

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = littlefs_convert_result(lfs_file_sync(&fs->lfs, &priv->file));
  nxmutex_unlock(&fs->lock);

  return ret;
}

/****************************************************************************
 * Name: littlefs_dup
 *
 * Description: Duplicate open file data in the new file structure.
 *
 ****************************************************************************/

static int littlefs_dup(FAR const struct file *oldp, FAR struct file *newp)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
  int ret;

  /* Recover our private data from the struct file instance */

  priv  = oldp->f_priv;
  inode = oldp->f_inode;
  fs    = inode->i_private;

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  priv->refs++;
  newp->f_priv = priv;
  nxmutex_unlock(&fs->lock);

  return ret;
}

/****************************************************************************
 * Name: littlefs_fstat
 *
 * Description:
 *   Obtain information about an open file associated with the file
 *   descriptor 'fd', and will write it to the area pointed to by 'buf'.
 *
 ****************************************************************************/

static int littlefs_fstat(FAR const struct file *filep, FAR struct stat *buf)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
#ifdef CONFIG_FS_LITTLEFS_ATTR_UPDATE
  struct littlefs_attr_s attr;
#endif
  int ret;

  memset(buf, 0, sizeof(*buf));

  /* Recover our private data from the struct file instance */

  priv  = filep->f_priv;
  inode = filep->f_inode;
  fs    = inode->i_private;

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Call LFS to get file size */

  buf->st_size = lfs_file_size(&fs->lfs, &priv->file);
  if (buf->st_size < 0)
    {
      ret = littlefs_convert_result(buf->st_size);
      goto errout;
    }

#ifdef CONFIG_FS_LITTLEFS_ATTR_UPDATE
  /* Fetch extended attributes directly via the open file handle.
   * Using lfs_file_getattr() avoids resolving the absolute path (which
   * would call lfs_file_path() -> lfs_fs_parent() and walk every mdir
   * pair in the filesystem, i.e. O(n * flash_read) per fstat()).
   */

  ret = littlefs_convert_result(lfs_file_getattr(&fs->lfs, &priv->file, 0,
                                                 &attr, sizeof(attr)));
  if (ret < 0)
    {
      if (ret != -ENODATA && ret != -ENOENT)
        {
          goto errout;
        }

      memset(&attr, 0, sizeof(attr));
      attr.at_mode = S_IRWXG | S_IRWXU | S_IRWXO;
    }

  ret = 0;
  buf->st_mode         = attr.at_mode;
  buf->st_uid          = attr.at_uid;
  buf->st_gid          = attr.at_gid;
  buf->st_atim.tv_sec  = attr.at_atim / 1000000000ull;
  buf->st_atim.tv_nsec = attr.at_atim % 1000000000ull;
  buf->st_mtim.tv_sec  = attr.at_mtim / 1000000000ull;
  buf->st_mtim.tv_nsec = attr.at_mtim % 1000000000ull;
  buf->st_ctim.tv_sec  = attr.at_ctim / 1000000000ull;
  buf->st_ctim.tv_nsec = attr.at_ctim % 1000000000ull;
#endif /* CONFIG_FS_LITTLEFS_ATTR_UPDATE */
  buf->st_mode        |= S_IFREG;
  buf->st_blksize      = fs->cfg.block_size;
  buf->st_blocks       = (buf->st_size + buf->st_blksize - 1) /
                         buf->st_blksize;
  buf->st_nlink        = 1;

errout:
  nxmutex_unlock(&fs->lock);
  return ret;
}

#ifdef CONFIG_FS_LITTLEFS_ATTR_UPDATE
static int littlefs_fchstat(FAR const struct file *filep,
                            FAR const struct stat *buf, int flags)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
  struct littlefs_attr_s attr;
  int ret;

  /* Recover our private data from the struct file instance */

  priv  = filep->f_priv;
  inode = filep->f_inode;
  fs    = inode->i_private;

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Operate on extended attributes through the open file handle to avoid
   * the O(n * flash_read) path lookup that lfs_file_path() performs.
   */

  ret = littlefs_convert_result(lfs_file_getattr(&fs->lfs, &priv->file,
                                                 0, &attr, sizeof(attr)));
  if (ret < 0)
    {
      if (ret != -ENODATA)
        {
          goto errout;
        }

      memset(&attr, 0, sizeof(attr));
      attr.at_mode = S_IRWXG | S_IRWXU | S_IRWXO;
    }

  if ((CH_STAT_MODE & flags) == CH_STAT_MODE)
    {
      attr.at_mode = buf->st_mode;
    }

  if ((CH_STAT_UID & flags) == CH_STAT_UID)
    {
      attr.at_uid = buf->st_uid;
    }

  if ((CH_STAT_GID & flags) == CH_STAT_GID)
    {
      attr.at_gid = buf->st_gid;
    }

  /* The VFS layer sets CH_STAT_CTIME (with st_ctim holding the current time)
   * whenever any metadata field changes, so just honor the flag here.
   */

  if ((CH_STAT_CTIME & flags) == CH_STAT_CTIME)
    {
      attr.at_ctim = 1000000000ull * buf->st_ctim.tv_sec +
                     buf->st_ctim.tv_nsec;
    }

  if ((CH_STAT_ATIME & flags) == CH_STAT_ATIME)
    {
      attr.at_atim = 1000000000ull * buf->st_atim.tv_sec +
                     buf->st_atim.tv_nsec;
    }

  if ((CH_STAT_MTIME & flags) == CH_STAT_MTIME)
    {
      attr.at_mtim = 1000000000ull * buf->st_mtim.tv_sec +
                     buf->st_mtim.tv_nsec;
    }

  ret = littlefs_convert_result(lfs_file_setattr(&fs->lfs, &priv->file, 0,
                                                 &attr, sizeof(attr)));
  if (ret < 0)
    {
      goto errout;
    }

errout:
  nxmutex_unlock(&fs->lock);
  return ret;
}
#endif

/****************************************************************************
 * Name: littlefs_truncate
 *
 * Description:
 *   Set the length of the open, regular file associated with the file
 *   structure 'filep' to 'length'.
 *
 ****************************************************************************/

static int littlefs_truncate(FAR struct file *filep, off_t length)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_file_s *priv;
  FAR struct inode *inode;
  int ret;

  /* Recover our private data from the struct file instance */

  priv  = filep->f_priv;
  inode = filep->f_inode;
  fs    = inode->i_private;

  /* Call LFS to perform the truncate */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = littlefs_convert_result(lfs_file_truncate(&fs->lfs, &priv->file,
                                                  length));
  nxmutex_unlock(&fs->lock);

  return ret;
}

/****************************************************************************
 * Name: littlefs_opendir
 *
 * Description: Open a directory for read access
 *
 ****************************************************************************/

static int littlefs_opendir(FAR struct inode *mountpt,
                            FAR const char *relpath,
                            FAR struct fs_dirent_s **dir)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_dir_s *ldir;
  int ret;

  /* Recover our private data from the inode instance */

  fs = mountpt->i_private;

  /* Allocate memory for the open directory */

  ldir = fs_heap_malloc(sizeof(*ldir));
  if (ldir == NULL)
    {
      return -ENOMEM;
    }

  /* Take the lock */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      goto errlock;
    }

  /* Call the LFS's opendir function */

  relpath = littlefs_convert_path(relpath);

#if defined(CONFIG_FS_PERMISSION) && defined(CONFIG_FS_LITTLEFS_ATTR_UPDATE)
  ret = littlefs_check_pathperm_locked(fs, relpath, R_OK | X_OK);
  if (ret < 0)
    {
      goto errout;
    }
#endif

  ret = littlefs_convert_result(lfs_dir_open(&fs->lfs, &ldir->dir, relpath));
  if (ret < 0)
    {
      goto errout;
    }

  nxmutex_unlock(&fs->lock);
  *dir = &ldir->base;
  return OK;

errout:
  nxmutex_unlock(&fs->lock);
errlock:
  fs_heap_free(ldir);
  return ret;
}

/****************************************************************************
 * Name: littlefs_closedir
 *
 * Description: Close a directory
 *
 ****************************************************************************/

static int littlefs_closedir(FAR struct inode *mountpt,
                             FAR struct fs_dirent_s *dir)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_dir_s *ldir;
  int ret;

  /* Recover our private data from the inode instance */

  ldir = (FAR struct littlefs_dir_s *)dir;
  fs   = mountpt->i_private;

  /* Call the LFS's closedir function */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  lfs_dir_close(&fs->lfs, &ldir->dir);
  nxmutex_unlock(&fs->lock);

  fs_heap_free(ldir);
  return OK;
}

/****************************************************************************
 * Name: littlefs_readdir
 *
 * Description: Read the next directory entry
 *
 ****************************************************************************/

static int littlefs_readdir(FAR struct inode *mountpt,
                            FAR struct fs_dirent_s *dir,
                            FAR struct dirent *entry)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_dir_s *ldir;
  struct lfs_info info;
  int ret;

  /* Recover our private data from the inode instance */

  ldir = (FAR struct littlefs_dir_s *)dir;
  fs   = mountpt->i_private;

  /* Call the LFS's readdir function */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = littlefs_convert_result(lfs_dir_read(&fs->lfs, &ldir->dir, &info));
  if (ret > 0)
    {
      if (info.type == LFS_TYPE_REG)
        {
          entry->d_type = DTYPE_FILE;
        }
      else
        {
          entry->d_type = DTYPE_DIRECTORY;
        }

      strlcpy(entry->d_name, info.name, sizeof(entry->d_name));
    }
  else if (ret == 0)
    {
      ret = -ENOENT;
    }

  nxmutex_unlock(&fs->lock);
  return ret;
}

/****************************************************************************
 * Name: littlefs_rewindir
 *
 * Description: Reset directory read to the first entry
 *
 ****************************************************************************/

static int littlefs_rewinddir(FAR struct inode *mountpt,
                              FAR struct fs_dirent_s *dir)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR struct littlefs_dir_s *ldir;
  int ret;

  /* Recover our private data from the inode instance */

  ldir = (FAR struct littlefs_dir_s *)dir;
  fs   = mountpt->i_private;

  /* Call the LFS's rewinddir function */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = littlefs_convert_result(lfs_dir_rewind(&fs->lfs, &ldir->dir));

  nxmutex_unlock(&fs->lock);
  return ret;
}

/****************************************************************************
 * Name: littlefs_check
 ****************************************************************************/

#ifdef CONFIG_FS_LITTLEFS_DEBUG
static void littlefs_check(FAR struct inode *drv, lfs_block_t block,
                           lfs_size_t size, FAR const void *buffer,
                           FAR struct mtd_geometry_s *geo)
{
  uint16_t crc16_check;
  uint16_t crc16_ori;
  int ret;

  crc16_ori = crc16(buffer, geo->blocksize * size);

  if (INODE_IS_MTD(drv))
    {
      ret = MTD_BREAD(drv->u.i_mtd, block, size, (FAR void *)buffer);
    }
  else
    {
      ret = drv->u.i_bops->read(drv, (FAR void *)buffer, block, size);
    }

  if (ret < 0)
    {
      ferr("[%s] read block failed!\n", __func__);
      lib_dumpbuffer("buffer:", buffer, geo->blocksize * size);
      DEBUGASSERT(0);
    }
  else
    {
      crc16_check = crc16(buffer, geo->blocksize * size);
      if (crc16_ori != crc16_check)
        {
          ferr("CRC16 check failed\n");
          lib_dumpbuffer("check:", buffer, geo->blocksize * size);
          DEBUGASSERT(0);
        }
    }
}
#endif

/****************************************************************************
 * Name: littlefs_read_block
 ****************************************************************************/

static int littlefs_read_block(FAR const struct lfs_config *c,
                               lfs_block_t block, lfs_off_t off,
                               FAR void *buffer, lfs_size_t size)
{
  FAR struct littlefs_mountpt_s *fs = c->context;
  FAR struct mtd_geometry_s *geo = &fs->geo;
  FAR struct inode *drv = fs->drv;
  int ret;

  block = (block * c->block_size + off) / geo->blocksize;
  size  = size / geo->blocksize;

  if (INODE_IS_MTD(drv))
    {
      ret = MTD_BREAD(drv->u.i_mtd, block, size, buffer);
    }
  else
    {
      ret = drv->u.i_bops->read(drv, buffer, block, size);
    }

#ifdef CONFIG_FS_LITTLEFS_DEBUG
  littlefs_check(drv, block, size, buffer, geo);
#endif
  return ret >= 0 ? OK : ret;
}

/****************************************************************************
 * Name: littlefs_write_block
 ****************************************************************************/

static int littlefs_write_block(FAR const struct lfs_config *c,
                                lfs_block_t block, lfs_off_t off,
                                FAR const void *buffer, lfs_size_t size)
{
  FAR struct littlefs_mountpt_s *fs = c->context;
  FAR struct mtd_geometry_s *geo = &fs->geo;
  FAR struct inode *drv = fs->drv;
  int ret;

  if (fs->readonly)
    {
      return -EROFS;
    }

  block = (block * c->block_size + off) / geo->blocksize;
  size  = size / geo->blocksize;

  if (INODE_IS_MTD(drv))
    {
      ret = MTD_BWRITE(drv->u.i_mtd, block, size, buffer);
    }
  else
    {
      ret = drv->u.i_bops->write(drv, buffer, block, size);
    }

#ifdef CONFIG_FS_LITTLEFS_DEBUG
  littlefs_check(drv, block, size, buffer, geo);
#endif
  return ret >= 0 ? OK : ret;
}

/****************************************************************************
 * Name: littlefs_erase_block
 ****************************************************************************/

static int littlefs_erase_block(FAR const struct lfs_config *c,
                                lfs_block_t block)
{
  FAR struct littlefs_mountpt_s *fs = c->context;
  FAR struct inode *drv = fs->drv;
  int ret = OK;

  if (fs->readonly)
    {
      return -EROFS;
    }

  if (INODE_IS_MTD(drv))
    {
      FAR struct mtd_geometry_s *geo = &fs->geo;
      size_t size = c->block_size / geo->erasesize;

      block = block * c->block_size / geo->erasesize;
      ret = MTD_ERASE(drv->u.i_mtd, block, size);
    }

  return ret >= 0 ? OK : ret;
}

/****************************************************************************
 * Name: littlefs_sync_block
 ****************************************************************************/

static int littlefs_sync_block(FAR const struct lfs_config *c)
{
  FAR struct littlefs_mountpt_s *fs = c->context;
  FAR struct inode *drv = fs->drv;
  int ret;

  if (fs->readonly)
    {
      return -EROFS;
    }

  if (INODE_IS_MTD(drv))
    {
      ret = MTD_IOCTL(drv->u.i_mtd, BIOC_FLUSH, 0);
    }
  else
    {
      if (drv->u.i_bops->ioctl != NULL)
        {
          ret = drv->u.i_bops->ioctl(drv, BIOC_FLUSH, 0);
        }
      else
        {
          ret = -ENOTTY;
        }
    }

  return ret == -ENOTTY ? OK : ret;
}

/****************************************************************************
 * Name: littlefs_bind
 *
 * Description: This implements a portion of the mount operation. This
 *  function allocates and initializes the mountpoint private data and
 *  binds the driver inode to the filesystem private data. The final
 *  binding of the private data (containing the driver) to the
 *  mountpoint is performed by mount().
 *
 ****************************************************************************/

static int littlefs_bind(FAR struct inode *driver, FAR const void *data,
                         FAR void **handle)
{
  FAR struct littlefs_mountpt_s *fs;
  int ret;
  uint32_t block_size_factor = CONFIG_FS_LITTLEFS_BLOCK_SIZE_FACTOR;
  bool autoformat = false;
  bool forceformat = false;
  bool readonly = false;

  /* Open the block driver */

  if (INODE_IS_BLOCK(driver) && driver->u.i_bops->open)
    {
      ret = driver->u.i_bops->open(driver);
      if (ret < 0)
        {
          return ret;
        }
    }

  /* Create an instance of the mountpt state structure */

  fs = fs_heap_zalloc(sizeof(*fs));
  if (!fs)
    {
      ret = -ENOMEM;
      goto errout_with_block;
    }

  /* Initialize the allocated mountpt state structure. The filesystem is
   * responsible for one reference on the driver inode and does not
   * have to addref() here (but does have to release in unbind().
   */

  fs->drv = driver;        /* Save the driver reference */
  nxmutex_init(&fs->lock); /* Initialize the access control mutex */

  if (INODE_IS_MTD(driver))
    {
      /* Get MTD geometry directly */

      ret = MTD_IOCTL(driver->u.i_mtd, MTDIOC_GEOMETRY,
                      (unsigned long)&fs->geo);
    }
  else
    {
      /* Try to get FLT MTD geometry first */

      if (driver->u.i_bops->ioctl != NULL)
        {
          ret = driver->u.i_bops->ioctl(driver, MTDIOC_GEOMETRY,
                                        (unsigned long)&fs->geo);
        }
      else
        {
          ret = -ENOTTY;
        }

      if (ret < 0)
        {
          struct geometry geometry;

          /* Not FLT MTD device, get normal block geometry */

          ret = driver->u.i_bops->geometry(driver, &geometry);
          if (ret >= 0)
            {
              /* And convert to MTD geometry */

              fs->geo.blocksize    = geometry.geo_sectorsize;
              fs->geo.erasesize    = geometry.geo_sectorsize;
              fs->geo.neraseblocks = geometry.geo_nsectors;
            }
        }
    }

  if (ret < 0)
    {
      goto errout_with_fs;
    }

  /* Parse comma-separated mount options. Recognised tokens:
   *   autoformat           - format if mount fails
   *   forceformat          - always format before mounting
   *   ro                   - mount read-only
   *   block_size_factor=N  - override CONFIG_FS_LITTLEFS_BLOCK_SIZE_FACTOR
   */

  if (data != NULL)
    {
      FAR const char *p = data;

      while (*p != '\0')
        {
          FAR const char *end = strchrnul(p, ',');
          size_t len = end - p;

          if (len == LITTLEFS_OPTLEN("autoformat") &&
              strncmp(p, "autoformat", len) == 0)
            {
              autoformat = true;
            }
          else if (len == LITTLEFS_OPTLEN("forceformat") &&
                   strncmp(p, "forceformat", len) == 0)
            {
              forceformat = true;
            }
          else if (len == LITTLEFS_OPTLEN("ro") &&
                   strncmp(p, "ro", len) == 0)
            {
              readonly = true;
            }
          else if (len >= LITTLEFS_OPTLEN("block_size_factor=") &&
                   strncmp(p, "block_size_factor=",
                           LITTLEFS_OPTLEN("block_size_factor=")) == 0)
            {
              FAR char *num_end;
              unsigned long value;

              value = strtoul(p + LITTLEFS_OPTLEN("block_size_factor="),
                              &num_end, 10);
              if (num_end != end || value == 0 ||
                  value > fs->geo.neraseblocks)
                {
                  ret = -EINVAL;
                  goto errout_with_fs;
                }

              block_size_factor = value;
            }

          p = (*end != '\0') ? end + 1 : end;
        }
    }

  /* Initialize lfs_config structure */

  fs->cfg.context        = fs;
  fs->cfg.read           = littlefs_read_block;
  fs->cfg.prog           = littlefs_write_block;
  fs->cfg.erase          = littlefs_erase_block;
  fs->cfg.sync           = littlefs_sync_block;
  fs->cfg.read_size      = fs->geo.blocksize *
                           CONFIG_FS_LITTLEFS_READ_SIZE_FACTOR;
  fs->cfg.prog_size      = fs->geo.blocksize *
                           CONFIG_FS_LITTLEFS_PROGRAM_SIZE_FACTOR;
  fs->cfg.block_size     = fs->geo.erasesize * block_size_factor;
  fs->cfg.block_count    = fs->geo.neraseblocks / block_size_factor;
  fs->cfg.block_cycles   = CONFIG_FS_LITTLEFS_BLOCK_CYCLE;
  fs->cfg.cache_size     = fs->geo.blocksize *
                           CONFIG_FS_LITTLEFS_CACHE_SIZE_FACTOR;

#if CONFIG_FS_LITTLEFS_LOOKAHEAD_SIZE == 0
  fs->cfg.lookahead_size = lfs_min(lfs_alignup(fs->cfg.block_count, 64) / 8,
                                   fs->cfg.read_size);
#else
  fs->cfg.lookahead_size = CONFIG_FS_LITTLEFS_LOOKAHEAD_SIZE;
#endif

#ifdef CONFIG_FS_LITTLEFS_MULTI_VERSION
  fs->cfg.disk_version   = CONFIG_FS_LITTLEFS_DISK_VERSION;
#endif

  /* littlefs asserts on sizes it cannot use.  They come from the driver
   * geometry and the Kconfig factors, so a bad combination has to fail
   * this mount rather than the system.
   */

  if (fs->cfg.read_size == 0 || fs->cfg.prog_size == 0 ||
      fs->cfg.cache_size == 0 || fs->cfg.block_count == 0 ||
      fs->cfg.block_size < 128 ||
      fs->cfg.cache_size % fs->cfg.read_size != 0 ||
      fs->cfg.cache_size % fs->cfg.prog_size != 0 ||
      fs->cfg.block_size % fs->cfg.cache_size != 0)
    {
      ferr("ERROR: unusable geometry: read %" PRIu32 " prog %" PRIu32
           " cache %" PRIu32 " block %" PRIu32 " count %" PRIu32 "\n",
           fs->cfg.read_size, fs->cfg.prog_size, fs->cfg.cache_size,
           fs->cfg.block_size, fs->cfg.block_count);
      ret = -EINVAL;
      goto errout_with_fs;
    }

  /* Then get information about the littlefs filesystem on the devices
   * managed by this driver.
   */

  /* Force format the device if -o forceformat */

  if (forceformat)
    {
      ret = littlefs_convert_result(lfs_format(&fs->lfs, &fs->cfg));
      if (ret < 0)
        {
          goto errout_with_fs;
        }
    }

  fs->readonly = readonly;

  ret = littlefs_convert_result(lfs_mount(&fs->lfs, &fs->cfg));
  if (ret < 0)
    {
      /* Auto format the device if -o autoformat */

      if (ret != -EFAULT || !autoformat)
        {
          goto errout_with_fs;
        }

      ret = littlefs_convert_result(lfs_format(&fs->lfs, &fs->cfg));
      if (ret < 0)
        {
          goto errout_with_fs;
        }

      /* Try to mount the device again */

      ret = littlefs_convert_result(lfs_mount(&fs->lfs, &fs->cfg));
      if (ret < 0)
        {
          goto errout_with_fs;
        }
    }

  *handle = fs;
  return OK;

errout_with_fs:
  nxmutex_destroy(&fs->lock);
  fs_heap_free(fs);
errout_with_block:
  if (INODE_IS_BLOCK(driver) && driver->u.i_bops->close)
    {
      driver->u.i_bops->close(driver);
    }

  return ret;
}

/****************************************************************************
 * Name: littlefs_unbind
 *
 * Description: This implements the filesystem portion of the umount
 *  operation.
 *
 ****************************************************************************/

static int littlefs_unbind(FAR void *handle, FAR struct inode **driver,
                           unsigned int flags)
{
  FAR struct littlefs_mountpt_s *fs = handle;
  FAR struct inode *drv = fs->drv;
  int ret;

  /* Unmount */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = littlefs_convert_result(lfs_unmount(&fs->lfs));
  nxmutex_unlock(&fs->lock);

  if (ret >= 0)
    {
      /* Close the block driver */

      if (INODE_IS_BLOCK(drv) && drv->u.i_bops->close)
        {
          drv->u.i_bops->close(drv);
        }

      /* We hold a reference to the driver but should not but
       * mucking with inodes in this context. So, we will just return
       * our contained reference to the driver inode and let the
       * umount logic dispose of it.
       */

      if (driver)
        {
          *driver = drv;
        }

      /* Release the mountpoint private data */

      nxmutex_destroy(&fs->lock);
      fs_heap_free(fs);
    }

  return ret;
}

/****************************************************************************
 * Name: littlefs_statfs
 *
 * Description: Return filesystem statistics
 *
 ****************************************************************************/

static int littlefs_statfs(FAR struct inode *mountpt, FAR struct statfs *buf)
{
  FAR struct littlefs_mountpt_s *fs;
  int ret;

  /* Get the mountpoint private data from the inode structure */

  fs = mountpt->i_private;

  /* Return something for the file system description */

  buf->f_type    = LITTLEFS_SUPER_MAGIC;
  buf->f_namelen = LFS_NAME_MAX;
  buf->f_bsize   = fs->cfg.block_size;
  buf->f_blocks  = fs->cfg.block_count;
  buf->f_bfree   = fs->cfg.block_count;
  buf->f_bavail  = fs->cfg.block_count;

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = littlefs_convert_result(lfs_fs_size(&fs->lfs));
  if (ret > 0)
    {
      /* Clamp to prevent underflow - lfs_fs_size can return more than
       * block_count during active writes due to COW blocks
       */

      if ((fsblkcnt_t)ret < buf->f_bfree)
        {
          buf->f_bfree -= ret;
          buf->f_bavail -= ret;
        }
      else
        {
          buf->f_bfree = 0;
          buf->f_bavail = 0;
        }

      ret = 0;
    }

  nxmutex_unlock(&fs->lock);
  return ret;
}

/****************************************************************************
 * Name: littlefs_remove
 *
 * Description: Remove a file or directory of the requested type
 *
 ****************************************************************************/

static int littlefs_remove(FAR struct inode *mountpt,
                           FAR const char *relpath, uint8_t type)
{
  FAR struct littlefs_mountpt_s *fs = mountpt->i_private;
  struct lfs_info info;
  int ret;

  /* Keep the type check and removal under the same lock. */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  relpath = littlefs_convert_path(relpath);
  ret = littlefs_convert_result(lfs_stat(&fs->lfs, relpath, &info));
  if (ret == 0)
    {
      if (info.type == type)
        {
          ret = littlefs_convert_result(lfs_remove(&fs->lfs, relpath));
        }
      else
        {
          ret = type == LFS_TYPE_DIR ? -ENOTDIR : -EISDIR;
        }
    }

  nxmutex_unlock(&fs->lock);

  return ret;
}

/****************************************************************************
 * Name: littlefs_unlink
 *
 * Description: Remove a file
 *
 ****************************************************************************/

static int littlefs_unlink(FAR struct inode *mountpt,
                           FAR const char *relpath)
{
  return littlefs_remove(mountpt, relpath, LFS_TYPE_REG);
}

/****************************************************************************
 * Name: littlefs_mkdir
 *
 * Description: Create a directory
 *
 ****************************************************************************/

static int littlefs_mkdir(FAR struct inode *mountpt, FAR const char *relpath,
                          mode_t mode)
{
  FAR struct littlefs_mountpt_s *fs;
  FAR char *path;
  size_t len = strlen(relpath);
  int ret;

  relpath = littlefs_convert_path(relpath);
  path = (FAR char *)relpath;

  /* We need remove all the '/' in the end of relpath */

  if (len > 0 && relpath[len - 1] == '/')
    {
      path = lib_get_pathbuffer();
      if (path == NULL)
        {
          return -ENOMEM;
        }

      while (len > 0 && relpath[len - 1] == '/')
        {
          len--;
        }

      memcpy(path, relpath, len);
      path[len] = '\0';
    }

  /* Get the mountpoint private data from the inode structure */

  fs = mountpt->i_private;

  /* Call LFS to do the mkdir */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      goto errout;
    }

  ret = littlefs_convert_result(lfs_mkdir(&fs->lfs, path));
  if (ret >= 0)
    {
      struct littlefs_attr_s attr;
      struct timespec time;

      clock_gettime(CLOCK_REALTIME, &time);
      memset(&attr, 0, sizeof(attr));
      attr.at_mode = mode;
#ifdef CONFIG_FS_PERMISSION
      attr.at_uid = geteuid();
      attr.at_gid = getegid();
#endif
      attr.at_ctim = 1000000000ull * time.tv_sec + time.tv_nsec;
      attr.at_atim = attr.at_ctim;
      attr.at_mtim = attr.at_ctim;
      ret = littlefs_convert_result(lfs_setattr(&fs->lfs, path, 0,
                                                &attr, sizeof(attr)));
      if (ret < 0)
        {
          lfs_remove(&fs->lfs, path);
        }
    }

  nxmutex_unlock(&fs->lock);

errout:
  if (path != relpath)
    {
      lib_put_pathbuffer(path);
    }

  return ret;
}

/****************************************************************************
 * Name: littlefs_rmdir
 *
 * Description: Remove a directory
 *
 ****************************************************************************/

static int littlefs_rmdir(FAR struct inode *mountpt, FAR const char *relpath)
{
  return littlefs_remove(mountpt, relpath, LFS_TYPE_DIR);
}

/****************************************************************************
 * Name: littlefs_rename
 *
 * Description: Rename a file or directory
 *
 ****************************************************************************/

static int littlefs_rename(FAR struct inode *mountpt,
                           FAR const char *oldrelpath,
                           FAR const char *newrelpath)
{
  FAR struct littlefs_mountpt_s *fs;
  int ret;

  /* Get the mountpoint private data from the inode structure */

  fs = mountpt->i_private;

  /* Call LFS to do the rename */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  oldrelpath = littlefs_convert_path(oldrelpath);
  newrelpath = littlefs_convert_path(newrelpath);
  ret = littlefs_convert_result(lfs_rename(&fs->lfs, oldrelpath,
                                           newrelpath));
  nxmutex_unlock(&fs->lock);

  return ret;
}

/****************************************************************************
 * Name: littlefs_stat
 *
 * Description: Return information about a file or directory
 *
 ****************************************************************************/

static int littlefs_stat(FAR struct inode *mountpt, FAR const char *relpath,
                         FAR struct stat *buf)
{
  FAR struct littlefs_mountpt_s *fs;
  struct lfs_info info;
  struct littlefs_attr_s attr;
  int ret;

  memset(buf, 0, sizeof(*buf));

  /* Get the mountpoint private data from the inode structure */

  fs = mountpt->i_private;

  /* Call the LFS to do the stat operation */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  relpath = littlefs_convert_path(relpath);
  ret = littlefs_convert_result(lfs_stat(&fs->lfs, relpath, &info));
  if (ret < 0)
    {
      goto errout;
    }

  ret = littlefs_convert_result(lfs_getattr(&fs->lfs, relpath, 0,
                                            &attr, sizeof(attr)));
  if (ret < 0)
    {
      if (ret != -ENODATA)
        {
          goto errout;
        }

      memset(&attr, 0, sizeof(attr));
      attr.at_mode = S_IRWXG | S_IRWXU | S_IRWXO;
    }

  ret = 0;
  buf->st_mode         = attr.at_mode;
  buf->st_uid          = attr.at_uid;
  buf->st_gid          = attr.at_gid;
  buf->st_atim.tv_sec  = attr.at_atim / 1000000000ull;
  buf->st_atim.tv_nsec = attr.at_atim % 1000000000ull;
  buf->st_mtim.tv_sec  = attr.at_mtim / 1000000000ull;
  buf->st_mtim.tv_nsec = attr.at_mtim % 1000000000ull;
  buf->st_ctim.tv_sec  = attr.at_ctim / 1000000000ull;
  buf->st_ctim.tv_nsec = attr.at_ctim % 1000000000ull;
  buf->st_blksize      = fs->cfg.block_size;

  if (info.type == LFS_TYPE_REG)
    {
      buf->st_mode |= S_IFREG;
      buf->st_size = info.size;
    }
  else
    {
      buf->st_mode |= S_IFDIR;
      buf->st_size = 0;
    }

  buf->st_blocks = (buf->st_size + buf->st_blksize - 1) / buf->st_blksize;

  if (!S_ISDIR(buf->st_mode))
    {
      buf->st_nlink = 1;
    }

errout:
  nxmutex_unlock(&fs->lock);
  return ret;
}

#ifdef CONFIG_FS_LITTLEFS_ATTR_UPDATE
static int littlefs_chstat(FAR struct inode *mountpt,
                           FAR const char *relpath,
                           FAR const struct stat *buf, int flags)
{
  FAR struct littlefs_mountpt_s *fs;
  struct littlefs_attr_s attr;
  int ret;

  /* Get the mountpoint private data from the inode structure */

  fs = mountpt->i_private;

  /* Call LFS to get file size */

  ret = nxmutex_lock(&fs->lock);
  if (ret < 0)
    {
      return ret;
    }

  relpath = littlefs_convert_path(relpath);
  ret = littlefs_convert_result(lfs_getattr(&fs->lfs, relpath, 0,
                                            &attr, sizeof(attr)));
  if (ret < 0)
    {
      if (ret != -ENODATA)
        {
          goto errout;
        }

      memset(&attr, 0, sizeof(attr));
    }

  if ((CH_STAT_MODE & flags) == CH_STAT_MODE)
    {
      attr.at_mode = buf->st_mode;
    }

  if ((CH_STAT_UID & flags) == CH_STAT_UID)
    {
      attr.at_uid = buf->st_uid;
    }

  if ((CH_STAT_GID & flags) == CH_STAT_GID)
    {
      attr.at_gid = buf->st_gid;
    }

  /* The VFS layer sets CH_STAT_CTIME (with st_ctim holding the current time)
   * whenever any metadata field changes, so just honor the flag here.
   */

  if ((CH_STAT_CTIME & flags) == CH_STAT_CTIME)
    {
      attr.at_ctim = 1000000000ull * buf->st_ctim.tv_sec +
                     buf->st_ctim.tv_nsec;
    }

  if ((CH_STAT_ATIME & flags) == CH_STAT_ATIME)
    {
      attr.at_atim = 1000000000ull * buf->st_atim.tv_sec +
                     buf->st_atim.tv_nsec;
    }

  if ((CH_STAT_MTIME & flags) == CH_STAT_MTIME)
    {
      attr.at_mtim = 1000000000ull * buf->st_mtim.tv_sec +
                     buf->st_mtim.tv_nsec;
    }

  ret = littlefs_convert_result(lfs_setattr(&fs->lfs, relpath, 0,
                                            &attr, sizeof(attr)));
  if (ret < 0)
    {
      goto errout;
    }

errout:
  nxmutex_unlock(&fs->lock);
  return ret;
}
#endif
