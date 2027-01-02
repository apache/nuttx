/****************************************************************************
 * fs/tmpfs/fs_tmpfs.c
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
#include <sys/statfs.h>
#include <stdint.h>
#include <string.h>
#include <fcntl.h>
#include <limits.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/atomic.h>
#include <nuttx/sched.h>
#include <nuttx/kmalloc.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/fs/uio.h>

#include "inode/inode.h"
#include "fs_tmpfs.h"
#include "fs_heap.h"

#ifndef CONFIG_DISABLE_MOUNTPOINT

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if CONFIG_FS_TMPFS_DIRECTORY_FREEGUARD <= CONFIG_FS_TMPFS_DIRECTORY_ALLOCGUARD
#  warning CONFIG_FS_TMPFS_DIRECTORY_FREEGUARD needs to be > ALLOCGUARD
#endif

#if CONFIG_FS_TMPFS_FILE_FREEGUARD <= CONFIG_FS_TMPFS_FILE_ALLOCGUARD
#  warning CONFIG_FS_TMPFS_FILE_FREEGUARD needs to be > ALLOCGUARD
#endif

#ifdef CONFIG_FS_LARGEFILE
#  define TMPFS_OFF_MAX INT64_MAX
#else
#  define TMPFS_OFF_MAX INT32_MAX
#endif

#define tmpfs_lock(fs) \
           nxrmutex_lock(&fs->tfs_lock)
#define tmpfs_lock_object(to) \
           nxrmutex_lock(&to->to_lock)
#define tmpfs_lock_file(tfo) \
           nxrmutex_lock(&tfo->tfo_lock)
#define tmpfs_lock_directory(tdo) \
           nxrmutex_lock(&tdo->tdo_lock)
#define tmpfs_unlock(fs) \
           nxrmutex_unlock(&fs->tfs_lock)
#define tmpfs_unlock_object(to) \
           nxrmutex_unlock(&to->to_lock)
#define tmpfs_unlock_file(tfo) \
           nxrmutex_unlock(&tfo->tfo_lock)
#define tmpfs_unlock_directory(tdo) \
           nxrmutex_unlock(&tdo->tdo_lock)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct tmpfs_lookup_s
{
  FAR struct tmpfs_object_s *object;
  FAR struct tmpfs_directory_s *parent;
  char name[NAME_MAX + 1];
};

struct tmpfs_dir_s
{
  struct fs_dirent_s tf_base;           /* Vfs directory structure */
  FAR struct tmpfs_directory_s *tf_tdo; /* Directory being enumerated */
  unsigned int tf_index;                /* Directory index */
  struct list_node tf_node;             /* Link in tf_tdo->tdo_streams */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* TMPFS helpers */

static int tmpfs_lookup(FAR struct tmpfs_s *fs,
              FAR struct tmpfs_directory_s *start,
              FAR const char *path, size_t len, bool nofollow,
              FAR unsigned int *links, FAR struct tmpfs_lookup_s *result);

static int  tmpfs_realloc_directory(FAR struct tmpfs_directory_s *tdo,
              unsigned int nentries);
static int  tmpfs_realloc_file(FAR struct tmpfs_file_s *tfo,
              size_t newsize);
static void tmpfs_drop_link(FAR struct tmpfs_s *fs,
              FAR struct tmpfs_file_s *tfo);
static void tmpfs_release_lockedobject(FAR struct tmpfs_object_s *to);
static void tmpfs_release_lockedfile(FAR struct tmpfs_file_s *tfo);
static int  tmpfs_release_file(FAR struct tmpfs_file_s *tfo);
static int  tmpfs_find_dirent(FAR struct tmpfs_directory_s *tdo,
              FAR const char *name, size_t len);
static int  tmpfs_remove_dirent(FAR struct tmpfs_directory_s *tdo,
              FAR const char *name);
static int  tmpfs_add_dirent(FAR struct tmpfs_directory_s *tdo,
              FAR struct tmpfs_object_s *to, FAR const char *name);
static int  tmpfs_replace_dirent(FAR struct tmpfs_s *fs,
              FAR struct tmpfs_directory_s *tdo,
              int index, FAR struct tmpfs_object_s *to);
static FAR struct tmpfs_file_s *
tmpfs_alloc_file(FAR struct tmpfs_directory_s *parent, mode_t mode);
static int  tmpfs_create_file(FAR struct tmpfs_s *fs,
              FAR const char *relpath, mode_t mode,
              FAR struct tmpfs_file_s **tfo, bool nofollow);
static FAR struct tmpfs_directory_s *
tmpfs_alloc_directory(FAR struct tmpfs_directory_s *parent, mode_t mode);
static int  tmpfs_create_directory(FAR struct tmpfs_s *fs,
              FAR const char *relpath, mode_t mode,
              FAR struct tmpfs_directory_s **tdo);
static int  tmpfs_find_object(FAR struct tmpfs_s *fs,
              FAR const char *relpath, size_t len,
              FAR struct tmpfs_object_s **object,
              FAR struct tmpfs_directory_s **parent, bool nofollow);
static int  tmpfs_find_file(FAR struct tmpfs_s *fs,
              FAR const char *relpath,
              FAR struct tmpfs_file_s **tfo,
              FAR struct tmpfs_directory_s **parent, bool nofollow);
static int  tmpfs_find_directory(FAR struct tmpfs_s *fs,
              FAR const char *relpath, size_t len,
              FAR struct tmpfs_directory_s **tdo,
              FAR struct tmpfs_directory_s **parent, bool nofollow);
static int  tmpfs_statfs_callout(FAR struct tmpfs_directory_s *tdo,
              unsigned int index, FAR void *arg);
static int  tmpfs_free_callout(FAR struct tmpfs_directory_s *tdo,
              unsigned int index, FAR void *arg);
static int  tmpfs_foreach(FAR struct tmpfs_directory_s *tdo,
              tmpfs_foreach_t callout, FAR void *arg);

/* File system operations */

static int  tmpfs_open(FAR struct file *filep, FAR const char *relpath,
              int oflags, mode_t mode);
static int  tmpfs_close(FAR struct file *filep);
static ssize_t tmpfs_readv(FAR struct file *filep, FAR struct uio *uio);
static ssize_t tmpfs_writev(FAR struct file *filep, FAR struct uio *uio);
static off_t tmpfs_seek(FAR struct file *filep, off_t offset, int whence);
static int  tmpfs_ioctl(FAR struct file *filep, int cmd, unsigned long arg);
static int  tmpfs_sync(FAR struct file *filep);
static int  tmpfs_dup(FAR const struct file *oldp, FAR struct file *newp);
static int  tmpfs_fstat(FAR const struct file *filep, FAR struct stat *buf);
static int  tmpfs_fchstat(FAR const struct file *filep,
              FAR const struct stat *buf, int flags);
static int  tmpfs_truncate(FAR struct file *filep, off_t length);
#ifdef CONFIG_FS_FILEMAP
static int  tmpfs_mmap(FAR struct file *filep,
                       FAR struct mm_map_entry_s *map);
#endif

static int  tmpfs_opendir(FAR struct inode *mountpt, FAR const char *relpath,
              FAR struct fs_dirent_s **dir);
static int  tmpfs_closedir(FAR struct inode *mountpt,
              FAR struct fs_dirent_s *dir);
static int  tmpfs_readdir(FAR struct inode *mountpt,
              FAR struct fs_dirent_s *dir,
              FAR struct dirent *entry);
static int  tmpfs_rewinddir(FAR struct inode *mountpt,
              FAR struct fs_dirent_s *dir);
static int  tmpfs_ioctldir(FAR struct inode *mountpt,
              FAR struct fs_dirent_s *dir, int cmd, unsigned long arg);
static int  tmpfs_bind(FAR struct inode *blkdriver, FAR const void *data,
              FAR void **handle);
static int  tmpfs_unbind(FAR void *handle, FAR struct inode **blkdriver,
              unsigned int flags);
static int  tmpfs_statfs(FAR struct inode *mountpt, FAR struct statfs *buf);
static int  tmpfs_syncfs(FAR struct inode *mountpt);
static int  tmpfs_unlink(FAR struct inode *mountpt, FAR const char *relpath);
static int  tmpfs_mkdir(FAR struct inode *mountpt, FAR const char *relpath,
              mode_t mode);
static int  tmpfs_rmdir(FAR struct inode *mountpt, FAR const char *relpath);
static int  tmpfs_rename(FAR struct inode *mountpt,
              FAR const char *oldrelpath, FAR const char *newrelpath);
static void tmpfs_stat_common(FAR struct tmpfs_object_s *to,
              FAR struct stat *buf);
static int  tmpfs_stat(FAR struct inode *mountpt, FAR const char *relpath,
              FAR struct stat *buf);
static int  tmpfs_chstat(FAR struct inode *mountpt, FAR const char *relpath,
              FAR const struct stat *buf, int flags);
#ifdef CONFIG_FS_LINKS
static int  tmpfs_link(FAR struct inode *mountpt, FAR const char *oldrelpath,
              FAR const char *newrelpath);
static int  tmpfs_symlink(FAR struct inode *mountpt, FAR const char *target,
              FAR const char *relpath);
static ssize_t tmpfs_readlink(FAR struct inode *mountpt,
              FAR const char *relpath, FAR char *buf, size_t buflen);
static int  tmpfs_lstat(FAR struct inode *mountpt, FAR const char *relpath,
              FAR struct stat *buf);
#endif
#ifdef CONFIG_FS_PERMISSION
static int  tmpfs_permission(FAR struct inode *mountpt,
              FAR const char *relpath, int amode);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The last file serial number given, shared by all tmpfs mounts */

static atomic_t g_tmpfs_ino;

/****************************************************************************
 * Public Data
 ****************************************************************************/

const struct mountpt_operations g_tmpfs_operations =
{
  tmpfs_open,       /* open */
  tmpfs_close,      /* close */
  NULL,             /* read */
  NULL,             /* write */
  tmpfs_seek,       /* seek */
  tmpfs_ioctl,      /* ioctl */
  tmpfs_truncate,   /* truncate */
  NULL,             /* poll */
  tmpfs_readv,      /* readv */
  tmpfs_writev,     /* writev */
#ifdef CONFIG_FS_FILEMAP
  tmpfs_mmap,       /* mmap */
#endif

  tmpfs_sync,       /* sync */
  tmpfs_dup,        /* dup */
  tmpfs_fstat,      /* fstat */
  tmpfs_fchstat,    /* fchstat */

  tmpfs_opendir,    /* opendir */
  tmpfs_closedir,   /* closedir */
  tmpfs_readdir,    /* readdir */
  tmpfs_rewinddir,  /* rewinddir */

  tmpfs_bind,       /* bind */
  tmpfs_unbind,     /* unbind */
  tmpfs_statfs,     /* statfs */

  tmpfs_unlink,     /* unlink */
  tmpfs_mkdir,      /* mkdir */
  tmpfs_rmdir,      /* rmdir */
  tmpfs_rename,     /* rename */
  tmpfs_stat,       /* stat */
  tmpfs_chstat,     /* chstat */
  tmpfs_syncfs,     /* syncfs */
  tmpfs_ioctldir,   /* ioctldir */
#ifdef CONFIG_FS_PERMISSION
  tmpfs_permission, /* permission */
#else
  NULL,             /* permission */
#endif
#ifdef CONFIG_FS_LINKS
  tmpfs_link,       /* link */
  tmpfs_symlink,    /* symlink */
  tmpfs_readlink,   /* readlink */
  tmpfs_lstat,      /* lstat */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tmpfs_lock_mount
 ****************************************************************************/

static int tmpfs_lock_mount(FAR struct inode *mountpt,
                            FAR struct tmpfs_s **fs)
{
  int ret;

  /* Unbind holds the inode tree write lock while freeing private data.
   * Keep this order when resolving absolute symbolic link targets too.
   */

  inode_rlock();
  if (!INODE_IS_MOUNTPT(mountpt) ||
      mountpt->u.i_mops != &g_tmpfs_operations || mountpt->i_private == NULL)
    {
      inode_runlock();
      return -ENOENT;
    }

  *fs = mountpt->i_private;
  ret = tmpfs_lock((*fs));
  if (ret < 0)
    {
      inode_runlock();
    }

  return ret;
}

/****************************************************************************
 * Name: tmpfs_unlock_mount
 ****************************************************************************/

static void tmpfs_unlock_mount(FAR struct tmpfs_s *fs)
{
  tmpfs_unlock(fs);
  inode_runlock();
}

/****************************************************************************
 * Name: tmpfs_update_atime
 ****************************************************************************/

static inline void tmpfs_update_atime(FAR struct tmpfs_object_s *to)
{
  clock_gettime(CLOCK_REALTIME, &to->to_atime);
}

/****************************************************************************
 * Name: tmpfs_update_mtime
 ****************************************************************************/

static inline void tmpfs_update_mtime(FAR struct tmpfs_object_s *to)
{
  clock_gettime(CLOCK_REALTIME, &to->to_mtime);
}

/****************************************************************************
 * Name: tmpfs_update_ctime
 ****************************************************************************/

static inline void tmpfs_update_ctime(FAR struct tmpfs_object_s *to)
{
  clock_gettime(CLOCK_REALTIME, &to->to_ctime);
}

/****************************************************************************
 * Name: tmpfs_init_times
 ****************************************************************************/

static void tmpfs_init_times(FAR struct tmpfs_object_s *to)
{
  tmpfs_update_atime(to);
  to->to_mtime = to->to_atime;
  to->to_ctime = to->to_atime;
}

/****************************************************************************
 * Name: tmpfs_update_rename_times
 ****************************************************************************/

static void tmpfs_update_rename_times(FAR struct tmpfs_object_s *to,
                                      FAR struct tmpfs_directory_s *oldtdo,
                                      FAR struct tmpfs_directory_s *newtdo)
{
  tmpfs_update_ctime(to);
  oldtdo->tdo_mtime = to->to_ctime;
  oldtdo->tdo_ctime = to->to_ctime;
  newtdo->tdo_mtime = to->to_ctime;
  newtdo->tdo_ctime = to->to_ctime;
}

/****************************************************************************
 * Name: tmpfs_realloc_directory
 ****************************************************************************/

static int tmpfs_realloc_directory(FAR struct tmpfs_directory_s *tdo,
                                   unsigned int nentries)
{
  FAR struct tmpfs_dirent_s *newentry;
  size_t objsize;
  int ret = tdo->tdo_nentries;

  /* Get the new object size */

  objsize = SIZEOF_TMPFS_DIRECTORY(nentries);
  if (objsize <= tdo->tdo_alloc)
    {
      /* Already big enough.
       * REVISIT: Missing logic to shrink directory objects.
       */

      tdo->tdo_nentries = nentries;
      return ret;
    }

  /* Added some additional amount to the new size to account frequent
   * reallocations.
   */

  objsize += CONFIG_FS_TMPFS_DIRECTORY_ALLOCGUARD;

  /* Realloc the directory object */

  newentry = fs_large_realloc(tdo->tdo_entry, objsize);
  if (newentry == NULL)
    {
      return -ENOMEM;
    }

  /* Return the new address of the reallocated directory object */

  tdo->tdo_alloc    = objsize;
  tdo->tdo_nentries = nentries;
  tdo->tdo_entry    = newentry;

  /* Return the index to the first, newly allocated directory entry */

  return ret;
}

/****************************************************************************
 * Name: tmpfs_realloc_file
 ****************************************************************************/

static int tmpfs_realloc_file(FAR struct tmpfs_file_s *tfo,
                              size_t newsize)
{
  FAR uint8_t *newdata;
  size_t allocsize;
  size_t delta;

  /* A mapping points into tfo_data, so the buffer must not move or be
   * freed while the file is mapped.
   */

  if (tfo->tfo_maps > 0)
    {
      if (newsize > tfo->tfo_alloc)
        {
          return -ENOMEM;
        }

      memset(tfo->tfo_data + newsize, 0, tfo->tfo_alloc - newsize);
      tfo->tfo_size = newsize;
      return OK;
    }

  /* Are we growing or shrinking the object? */

  if (newsize <= tfo->tfo_alloc)
    {
      /* Shrinking ... Shrink unconditionally if the size is shrinking to
       * zero.
       */

      if (newsize == 0)
        {
          /* Free the file object */

          fs_large_free(tfo->tfo_data);
          tfo->tfo_data = NULL;
          tfo->tfo_alloc = 0;
          tfo->tfo_size = 0;
          return OK;
        }
      else if (newsize > 0)
        {
          /* Otherwise, don't realloc unless the object has shrunk by a
           * lot.
           */

          delta = tfo->tfo_alloc - newsize;

          /* We should make sure the shrunked memory be zero */

          memset(tfo->tfo_data + newsize, 0, delta);
          if (delta <= CONFIG_FS_TMPFS_FILE_FREEGUARD)
            {
              /* Hasn't shrunk enough.. Return doing nothing for now */

              tfo->tfo_size = newsize;
              return OK;
            }
        }
    }

  /* Added some additional amount to the new size to account frequent
   * reallocations.
   */

  allocsize = newsize + CONFIG_FS_TMPFS_FILE_ALLOCGUARD;
  if (allocsize < newsize)
    {
      /* There must have been an integer overflow */

      return -ENOMEM;
    }

  /* Realloc the file object */

  newdata = fs_large_realloc(tfo->tfo_data, allocsize);
  if (newdata == NULL)
    {
      return -ENOMEM;
    }

  /* Return the new address of the reallocated file object */

  tfo->tfo_alloc = allocsize;
  tfo->tfo_size  = newsize;
  tfo->tfo_data  = newdata;
  return OK;
}

/****************************************************************************
 * Name: tmpfs_find_alias
 *
 ****************************************************************************/

static FAR struct tmpfs_directory_s *
tmpfs_find_alias(FAR struct tmpfs_directory_s *tdo,
                 FAR struct tmpfs_file_s *tfo)
{
  FAR struct tmpfs_directory_s *parent;
  FAR struct tmpfs_object_s *to;
  unsigned int i;

  for (i = 0; i < tdo->tdo_nentries; i++)
    {
      to = tdo->tdo_entry[i].tde_object;
      if (to == (FAR struct tmpfs_object_s *)tfo)
        {
          return tdo;
        }

      if (to->to_type == TMPFS_DIRECTORY)
        {
          parent = tmpfs_find_alias((FAR struct tmpfs_directory_s *)to, tfo);
          if (parent != NULL)
            {
              return parent;
            }
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: tmpfs_drop_link
 ****************************************************************************/

static void tmpfs_drop_link(FAR struct tmpfs_s *fs,
                            FAR struct tmpfs_file_s *tfo)
{
  DEBUGASSERT(tfo->tfo_nlink > 0);
  tfo->tfo_nlink--;
  tfo->tfo_parent = NULL;
  tmpfs_update_ctime((FAR struct tmpfs_object_s *)tfo);

  /* FIOC_FILEPATH must not retain the directory of a removed alias.
   * Unbind passes NULL because it removes every remaining name.
   */

  if (fs != NULL && tfo->tfo_nlink > 0)
    {
      tfo->tfo_parent = tmpfs_find_alias(
        (FAR struct tmpfs_directory_s *)fs->tfs_root.tde_object, tfo);
      DEBUGASSERT(tfo->tfo_parent != NULL);
    }
}

/****************************************************************************
 * Name: tmpfs_release_lockedobject
 ****************************************************************************/

static void tmpfs_release_lockedobject(FAR struct tmpfs_object_s *to)
{
  DEBUGASSERT(to && to->to_refs > 0);

  /* Is this a file object? */

  if (to->to_type != TMPFS_DIRECTORY)
    {
      tmpfs_release_lockedfile((FAR struct tmpfs_file_s *)to);
    }
  else
    {
      to->to_refs--;
      tmpfs_unlock_object(to);
    }
}

/****************************************************************************
 * Name: tmpfs_release_lockedfile
 ****************************************************************************/

static void tmpfs_release_lockedfile(FAR struct tmpfs_file_s *tfo)
{
  DEBUGASSERT(tfo && tfo->tfo_refs > 0);

  /* If there are no longer any references to the file and the file has been
   * unlinked from its parent directory, then free the file object now.
   */

  if (tfo->tfo_refs == 1 && tfo->tfo_nlink == 0)
    {
      tmpfs_unlock_file(tfo);
      nxrmutex_destroy(&tfo->tfo_lock);
      fs_large_free(tfo->tfo_data);
      fs_heap_free(tfo);
    }

  /* Otherwise, just decrement the reference count on the file object */

  else
    {
      tfo->tfo_refs--;
      tmpfs_unlock_file(tfo);
    }
}

/****************************************************************************
 * Name: tmpfs_release_file
 ****************************************************************************/

static int tmpfs_release_file(FAR struct tmpfs_file_s *tfo)
{
  int ret;

  DEBUGASSERT(tfo);

  /* Get exclusive access to the file */

  ret = tmpfs_lock_file(tfo);
  if (ret < 0)
    {
      return ret;
    }

  tmpfs_release_lockedfile(tfo);
  return OK;
}

/****************************************************************************
 * Name: tmpfs_find_dirent
 ****************************************************************************/

static int tmpfs_find_dirent(FAR struct tmpfs_directory_s *tdo,
                             FAR const char *name, size_t len)
{
  int i;

  if (len == 0)
    {
      return -EINVAL;
    }
  else if (name[len - 1] == '/')
    {
      /* Ignore the tail '/' */

      if (--len == 0)
        {
          return -EINVAL;
        }
    }

  /* Search the list of directory entries for a match */

  for (i = 0;
       i < tdo->tdo_nentries &&
       (strncmp(tdo->tdo_entry[i].tde_name, name, len) != 0 ||
       tdo->tdo_entry[i].tde_name[len] != 0);
       i++);

  /* Return what we found, if anything */

  return i < tdo->tdo_nentries ? i : -ENOENT;
}

/****************************************************************************
 * Name: tmpfs_remove_dirent
 ****************************************************************************/

static int tmpfs_remove_dirent(FAR struct tmpfs_directory_s *tdo,
                               FAR const char *name)
{
  FAR struct tmpfs_dir_s *tdir;
  int index;
  int last;

  /* Search the list of directory entries for a match */

  index = tmpfs_find_dirent(tdo, name, strlen(name));
  if (index < 0)
    {
      return index;
    }

  /* Free the object name */

  if (tdo->tdo_entry[index].tde_name != NULL)
    {
      fs_heap_free(tdo->tdo_entry[index].tde_name);
    }

  /* Keep the order so that open streams neither skip nor repeat an entry.
   * A stream reads downward from tf_index, so it only moves when the
   * removed entry is below it.
   */

  last = tdo->tdo_nentries - 1;
  if (index != last)
    {
      memmove(&tdo->tdo_entry[index], &tdo->tdo_entry[index + 1],
              (last - index) * sizeof(struct tmpfs_dirent_s));
    }

  tdo->tdo_nentries = last;

  list_for_every_entry(&tdo->tdo_streams, tdir, struct tmpfs_dir_s,
                       tf_node)
    {
      if (tdir->tf_index > (unsigned int)index)
        {
          tdir->tf_index--;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: tmpfs_add_dirent
 ****************************************************************************/

static int tmpfs_add_dirent(FAR struct tmpfs_directory_s *tdo,
                            FAR struct tmpfs_object_s *to,
                            FAR const char *name)
{
  FAR struct tmpfs_dirent_s *tde;
  FAR char *newname;
  unsigned int nentries;
  size_t namelen;
  int index;

  /* Copy the name string so that it will persist as long as the
   * directory entry.
   */

  namelen = strlen(name);
  if (namelen == 0)
    {
      return -EINVAL;
    }
  else if (name[namelen - 1] == '/')
    {
      /* Don't copy the tail '/' */

      if (--namelen == 0)
        {
          return -EINVAL;
        }
    }

  if (namelen > NAME_MAX)
    {
      return -ENAMETOOLONG;
    }

  newname = fs_heap_strndup(name, namelen);
  if (newname == NULL)
    {
      return -ENOMEM;
    }

  /* Get the new number of entries */

  nentries = tdo->tdo_nentries + 1;

  /* Reallocate the directory object (if necessary) */

  index = tmpfs_realloc_directory(tdo, nentries);
  if (index < 0)
    {
      fs_heap_free(newname);
      return index;
    }

  /* Save the new object info in the new directory entry */

  to->to_parent   = tdo;
  tde             = &tdo->tdo_entry[index];
  tde->tde_object = to;
  tde->tde_name   = newname;

  return OK;
}

/****************************************************************************
 * Name: tmpfs_replace_dirent
 *
 * Description:
 *   Make the entry at 'index' refer to 'to' and free the object that it
 *   referred to.  An open file stays until its last close.  Return 1 if
 *   the entry already refers to 'to'.
 *
 ****************************************************************************/

static int tmpfs_replace_dirent(FAR struct tmpfs_s *fs,
                                FAR struct tmpfs_directory_s *tdo,
                                int index, FAR struct tmpfs_object_s *to)
{
  FAR struct tmpfs_object_s *old = tdo->tdo_entry[index].tde_object;
  int ret;

  if (old == to)
    {
      return 1;
    }

  ret = tmpfs_lock_object(old);
  if (ret < 0)
    {
      return ret;
    }

  if (old->to_type == TMPFS_DIRECTORY)
    {
      FAR struct tmpfs_directory_s *olddir =
        (FAR struct tmpfs_directory_s *)old;

      if (to->to_type != TMPFS_DIRECTORY)
        {
          ret = -EISDIR;
        }
      else if (olddir->tdo_nentries > 0)
        {
          ret = -ENOTEMPTY;
        }
      else if (olddir->tdo_refs > 0)
        {
          ret = -EBUSY;
        }
    }
  else if (to->to_type == TMPFS_DIRECTORY)
    {
      ret = -ENOTDIR;
    }

  if (ret < 0)
    {
      tmpfs_unlock_object(old);
      return ret;
    }

  tdo->tdo_entry[index].tde_object = to;
  to->to_parent = tdo;

  if (old->to_type == TMPFS_DIRECTORY)
    {
      FAR struct tmpfs_directory_s *olddir =
        (FAR struct tmpfs_directory_s *)old;

      tmpfs_unlock_directory(olddir);
      nxrmutex_destroy(&olddir->tdo_lock);
      fs_large_free(olddir->tdo_entry);
      fs_heap_free(olddir);
    }
  else
    {
      FAR struct tmpfs_file_s *oldfile = (FAR struct tmpfs_file_s *)old;

      oldfile->tfo_refs++;
      tmpfs_drop_link(fs, oldfile);
      tmpfs_release_lockedfile(oldfile);
    }

  return OK;
}

/****************************************************************************
 * Name: tmpfs_init_object
 ****************************************************************************/

static void tmpfs_init_object(FAR struct tmpfs_object_s *to, mode_t mode)
{
#ifdef CONFIG_FS_PERMISSION
  FAR struct tcb_s *rtcb;
#endif

  to->to_mode = mode & 07777;

#ifdef CONFIG_FS_PERMISSION
  rtcb = nxsched_self();
  if ((rtcb->flags & TCB_FLAG_TTYPE_MASK) == TCB_FLAG_TTYPE_KERNEL ||
      rtcb->group == NULL)
    {
      to->to_uid = 0;
      to->to_gid = 0;
    }
  else
    {
      to->to_uid = rtcb->group->tg_euid;
      to->to_gid = rtcb->group->tg_egid;
    }
#endif
}

#ifdef CONFIG_FS_PERMISSION

/****************************************************************************
 * Name: tmpfs_check_pathperm
 ****************************************************************************/

static int tmpfs_check_pathperm(FAR struct tmpfs_s *fs,
                                FAR const char *relpath, size_t relpathlen,
                                int final_amode)
{
  FAR struct tmpfs_directory_s *tdo;
  FAR struct tmpfs_object_s *to;
  size_t begin = 0;
  size_t end;
  int ret;

  while (begin < relpathlen && relpath[begin] == '/')
    {
      begin++;
    }

  if (begin >= relpathlen)
    {
      to = fs->tfs_root.tde_object;
      return fs_checkmode(to->to_uid, to->to_gid,
                          to->to_mode | S_IFDIR, final_amode);
    }

  for (end = begin; end <= relpathlen; end++)
    {
      if (end < relpathlen && relpath[end] != '/')
        {
          continue;
        }

      ret = tmpfs_find_directory(fs, relpath, end, &tdo, NULL, false);
      if (ret < 0)
        {
          return ret;
        }

      to = (FAR struct tmpfs_object_s *)tdo;
      ret = fs_checkmode(to->to_uid, to->to_gid,
                         to->to_mode | S_IFDIR,
                         end >= relpathlen ? final_amode : X_OK);
      tdo->tdo_refs--;
      tmpfs_unlock_directory(tdo);
      if (ret < 0)
        {
          return ret;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: tmpfs_check_parentperm
 ****************************************************************************/

static int tmpfs_check_parentperm(FAR struct tmpfs_s *fs,
                                  FAR const char *relpath, int amode)
{
  FAR const char *slash;
  FAR struct tmpfs_object_s *to;
  size_t parentlen;

  slash = strrchr(relpath, '/');
  if (slash == NULL || slash == relpath)
    {
      to = fs->tfs_root.tde_object;
      return fs_checkmode(to->to_uid, to->to_gid,
                          to->to_mode | S_IFDIR, amode);
    }

  parentlen = slash - relpath;
  return tmpfs_check_pathperm(fs, relpath, parentlen, amode);
}

#endif /* CONFIG_FS_PERMISSION */

/****************************************************************************
 * Name: tmpfs_chstat_object
 ****************************************************************************/

static int tmpfs_chstat_object(FAR struct tmpfs_object_s *to,
                               FAR const struct stat *buf, int flags)
{
#ifdef CONFIG_FS_PERMISSION
  FAR struct tcb_s *rtcb;
  uid_t euid;

  rtcb = nxsched_self();
  if ((rtcb->flags & TCB_FLAG_TTYPE_MASK) != TCB_FLAG_TTYPE_KERNEL &&
      rtcb->group != NULL)
    {
      euid = rtcb->group->tg_euid;

      if ((flags & (CH_STAT_UID | CH_STAT_GID)) != 0 && euid != 0)
        {
          return -EPERM;
        }

      if ((flags & CH_STAT_MODE) != 0 &&
          euid != 0 && euid != to->to_uid)
        {
          return -EPERM;
        }
    }

  if ((flags & CH_STAT_UID) != 0)
    {
      to->to_uid = buf->st_uid;
    }

  if ((flags & CH_STAT_GID) != 0)
    {
      to->to_gid = buf->st_gid;
    }
#endif

  if ((flags & CH_STAT_MODE) != 0)
    {
      to->to_mode = buf->st_mode & 07777;
    }

  if ((flags & (CH_STAT_UID | CH_STAT_GID)) != 0)
    {
      to->to_mode &= ~S_ISUID;

      if (to->to_mode & S_IXGRP)
        {
          to->to_mode &= ~S_ISGID;
        }
    }

  if ((flags & CH_STAT_ATIME) != 0)
    {
      to->to_atime = buf->st_atim;
    }

  if ((flags & CH_STAT_MTIME) != 0)
    {
      to->to_mtime = buf->st_mtim;
    }

  if ((flags & CH_STAT_CTIME) != 0)
    {
      to->to_ctime = buf->st_ctim;
    }

  return OK;
}

/****************************************************************************
 * Name: tmpfs_new_ino
 *
 * Description:
 *   Return a new file serial number.  The numbers are unique in all tmpfs
 *   mounts.
 *
 ****************************************************************************/

static ino_t tmpfs_new_ino(void)
{
  return (ino_t)atomic_add(&g_tmpfs_ino, 1) + 1;
}

/****************************************************************************
 * Name: tmpfs_alloc_file
 ****************************************************************************/

static FAR struct tmpfs_file_s *
tmpfs_alloc_file(FAR struct tmpfs_directory_s *parent, mode_t mode)
{
  FAR struct tmpfs_file_s *tfo;

  /* Create a new zero length file object */

  tfo = fs_heap_zalloc(sizeof(*tfo));
  if (tfo == NULL)
    {
      return NULL;
    }

  /* Initialize the new file object.  NOTE that the initial state is
   * locked with one reference count.
   */

  tfo->tfo_alloc  = 0;
  tfo->tfo_type   = TMPFS_REGULAR;
  tfo->tfo_refs   = 1;
  tfo->tfo_parent = parent;
  tfo->tfo_ino    = tmpfs_new_ino();
  tfo->tfo_nlink  = 1;
  tfo->tfo_size   = 0;
  tfo->tfo_data   = NULL;

  tmpfs_init_times((FAR struct tmpfs_object_s *)tfo);

  tmpfs_init_object((FAR struct tmpfs_object_s *)tfo, mode);

  nxrmutex_init(&tfo->tfo_lock);
  tmpfs_lock_file(tfo);

  return tfo;
}

/****************************************************************************
 * Name: tmpfs_create_file
 ****************************************************************************/

static int tmpfs_create_file(FAR struct tmpfs_s *fs,
                             FAR const char *relpath, mode_t mode,
                             FAR struct tmpfs_file_s **tfo, bool nofollow)
{
  struct tmpfs_lookup_s result;
  FAR struct tmpfs_directory_s *parent;
  FAR struct tmpfs_file_s *newtfo;
  unsigned int links = 0;
  int ret;

  ret = tmpfs_lookup(fs, (FAR struct tmpfs_directory_s *)
                    fs->tfs_root.tde_object, relpath, strlen(relpath),
                    nofollow, &links, &result);
  if (ret != -ENOENT || result.parent == NULL)
    {
      return ret == OK ? -EEXIST : ret;
    }

  parent = result.parent;
  ret = tmpfs_lock_directory(parent);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_FS_PERMISSION
  ret = fs_checkmode(parent->tdo_uid, parent->tdo_gid,
                     parent->tdo_mode | S_IFDIR, W_OK | X_OK);
  if (ret < 0)
    {
      goto out_parent;
    }
#endif

  newtfo = tmpfs_alloc_file(parent, mode);
  if (newtfo == NULL)
    {
      ret = -ENOMEM;
      goto out_parent;
    }

  ret = tmpfs_add_dirent(parent, (FAR struct tmpfs_object_s *)newtfo,
                         result.name);
  if (ret < 0)
    {
      tmpfs_unlock_file(newtfo);
      nxrmutex_destroy(&newtfo->tfo_lock);
      fs_heap_free(newtfo);
      goto out_parent;
    }

  tmpfs_update_mtime((FAR struct tmpfs_object_s *)parent);
  tmpfs_update_ctime((FAR struct tmpfs_object_s *)parent);
  *tfo = newtfo;

out_parent:
  tmpfs_unlock_directory(parent);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_alloc_directory
 ****************************************************************************/

static FAR struct tmpfs_directory_s *
tmpfs_alloc_directory(FAR struct tmpfs_directory_s *parent, mode_t mode)
{
  FAR struct tmpfs_directory_s *tdo;

  /* Create a new zero length directory object */

  tdo = fs_heap_zalloc(sizeof(*tdo));
  if (tdo == NULL)
    {
      return NULL;
    }

  /* Initialize the new directory object */

  tdo->tdo_alloc    = 0;
  tdo->tdo_type     = TMPFS_DIRECTORY;
  tdo->tdo_refs     = 0;
  tdo->tdo_parent   = parent;
  tdo->tdo_ino      = tmpfs_new_ino();
  tdo->tdo_nentries = 0;
  tdo->tdo_entry    = NULL;
  list_initialize(&tdo->tdo_streams);

  tmpfs_init_times((FAR struct tmpfs_object_s *)tdo);

  tmpfs_init_object((FAR struct tmpfs_object_s *)tdo, mode);

  nxrmutex_init(&tdo->tdo_lock);

  return tdo;
}

/****************************************************************************
 * Name: tmpfs_create_directory
 ****************************************************************************/

static int tmpfs_create_directory(FAR struct tmpfs_s *fs,
                                  FAR const char *relpath, mode_t mode,
                                  FAR struct tmpfs_directory_s **tdo)
{
  FAR struct tmpfs_directory_s *parent;
  FAR struct tmpfs_directory_s *newtdo;
  FAR const char *name;
  int ret;

  /* Separate the path into the file name and the path to the parent
   * directory.
   */

  name = strrchr(relpath, '/');
  if (name && name[1] == '\0')
    {
      /* Ignore the tail '/' */

      name = memrchr(relpath, '/', name - relpath);
    }

  if (name == NULL)
    {
      /* No subdirectories... use the root directory */

      name   = relpath;
      parent = (FAR struct tmpfs_directory_s *)fs->tfs_root.tde_object;

      ret = tmpfs_lock_directory(parent);
      if (ret < 0)
        {
          return ret;
        }

      parent->tdo_refs++;
    }
  else
    {
      /* Locate the parent directory that should contain this name.
       * On success, tmpfs_find_directory() will lockthe parent
       * directory and increment the reference count.
       */

      ret = tmpfs_find_directory(fs, relpath, name - relpath,
                                 &parent, NULL, false);
      if (ret < 0)
        {
          return ret;
        }

      /* Skip the '/' path separator */

      name++;
    }

  /* Verify that no object of this name already exists in the directory */

  ret = tmpfs_find_dirent(parent, name, strlen(name));
  if (ret != -ENOENT)
    {
      /* Something with this name already exists in the directory.
       * OR perhaps some fatal error occurred.
       */

      if (ret >= 0)
        {
          ret = -EEXIST;
        }

      goto errout_with_parent;
    }

  /* Allocate an empty directory object.  NOTE that there is no reference on
   * the new directory and the object is not locked.
   */

  newtdo = tmpfs_alloc_directory(parent, mode);
  if (newtdo == NULL)
    {
      ret = -ENOMEM;
      goto errout_with_parent;
    }

  /* Then add the new, empty file to the directory */

  ret = tmpfs_add_dirent(parent, (FAR struct tmpfs_object_s *)newtdo, name);
  if (ret < 0)
    {
      goto errout_with_directory;
    }

  tmpfs_update_mtime((FAR struct tmpfs_object_s *)parent);
  tmpfs_update_ctime((FAR struct tmpfs_object_s *)parent);

  /* Free the copy of the relpath, release our reference to the parent
   * directory, and return success
   */

  parent->tdo_refs--;
  tmpfs_unlock_directory(parent);

  /* Return the (unlocked, unreferenced) directory object to the caller */

  if (tdo != NULL)
    {
      *tdo = newtdo;
    }

  return OK;

  /* Error exits */

errout_with_directory:
  nxrmutex_destroy(&newtdo->tdo_lock);
  fs_heap_free(newtdo);

errout_with_parent:
  parent->tdo_refs--;
  tmpfs_unlock_directory(parent);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_lookup
 ****************************************************************************/

static int tmpfs_lookup(FAR struct tmpfs_s *fs,
                        FAR struct tmpfs_directory_s *start,
                        FAR const char *path, size_t len, bool nofollow,
                        FAR unsigned int *links,
                        FAR struct tmpfs_lookup_s *result)
{
  FAR struct tmpfs_object_s *to = (FAR struct tmpfs_object_s *)start;
  FAR struct tmpfs_directory_s *parent = NULL;
  FAR const char *segment;
  size_t used = 0;
  size_t count;
#ifdef CONFIG_FS_LINKS
  bool trailing;
#endif
  int index;
#if defined(CONFIG_FS_LINKS) || defined(CONFIG_FS_PERMISSION)
  int ret;
#endif

  memset(result, 0, sizeof(*result));
  while (used < len)
    {
      memset(result, 0, sizeof(*result));

      while (used < len && path[used] == '/')
        {
          used++;
        }

      if (to->to_type != TMPFS_DIRECTORY)
        {
          return -ENOTDIR;
        }

      if (used == len)
        {
          break;
        }

      parent = (FAR struct tmpfs_directory_s *)to;
#ifdef CONFIG_FS_PERMISSION
      ret = tmpfs_lock_directory(parent);
      if (ret < 0)
        {
          return ret;
        }

      ret = fs_checkmode(parent->tdo_uid, parent->tdo_gid,
                         parent->tdo_mode | S_IFDIR, X_OK);
      tmpfs_unlock_directory(parent);
      if (ret < 0)
        {
          return ret;
        }
#endif

      segment = path + used;
      count = 0;
      while (used < len && path[used] != '/')
        {
          used++;
          count++;
        }

      if (count > NAME_MAX)
        {
          return -ENAMETOOLONG;
        }

#ifdef CONFIG_FS_LINKS
      trailing = used < len;
#endif
      if (count == 1 && segment[0] == '.')
        {
          to = (FAR struct tmpfs_object_s *)parent;
          parent = to->to_parent;
        }
      else if (count == 2 && !memcmp(segment, "..", 2))
        {
          if (parent->tdo_parent == NULL)
            {
              return -EXDEV;
            }

          to = (FAR struct tmpfs_object_s *)parent->tdo_parent;
          parent = to->to_parent;
        }
      else
        {
          index = tmpfs_find_dirent(parent, segment, count);
          if (index < 0)
            {
              if (index == -ENOENT && used == len)
                {
                  result->parent = parent;
                  memcpy(result->name, segment, count);
                  result->name[count] = '\0';
                }

              return index;
            }

          to = parent->tdo_entry[index].tde_object;
        }

#ifdef CONFIG_FS_LINKS
      if (to->to_type == TMPFS_SYMLINK && (!nofollow || trailing))
        {
          FAR struct tmpfs_file_s *link = (FAR struct tmpfs_file_s *)to;
          FAR const char *target = (FAR const char *)link->tfo_data;

          if ((*links)++ >= SYMLOOP_MAX)
            {
              return -ELOOP;
            }

          if (target[0] == '/')
            {
              struct inode_search_s desc;
              FAR struct inode *inode;

              ret = inode_search_setup(&desc, target, false);
              if (ret < 0)
                {
                  return ret;
                }

              ret = inode_search(&desc, &inode);
              if (ret >= 0)
                {
                  if (!INODE_IS_MOUNTPT(inode) || inode->i_private != fs)
                    {
                      ret = -EXDEV;
                    }
                  else
                    {
                      ret = tmpfs_lookup(fs,
                        (FAR struct tmpfs_directory_s *)
                        fs->tfs_root.tde_object, desc.relpath,
                        strlen(desc.relpath), false, links, result);
                    }
                }

              inode_search_release(&desc);
            }
          else
            {
              ret = tmpfs_lookup(fs, parent, target, link->tfo_size,
                                 false, links, result);
            }

          if (ret < 0)
            {
              if (trailing)
                {
                  result->parent = NULL;
                }

              return ret;
            }

          to = result->object;
          parent = result->parent;
        }
#endif
    }

  result->object = to;
  result->parent = parent;
  return OK;
}

/****************************************************************************
 * Name: tmpfs_find_object
 ****************************************************************************/

static int tmpfs_find_object(FAR struct tmpfs_s *fs,
                             FAR const char *relpath, size_t len,
                             FAR struct tmpfs_object_s **object,
                             FAR struct tmpfs_directory_s **parent,
                             bool nofollow)
{
  struct tmpfs_lookup_s result;
  unsigned int links = 0;
  int ret;

  ret = tmpfs_lookup(fs, (FAR struct tmpfs_directory_s *)
                    fs->tfs_root.tde_object, relpath, len, nofollow,
                    &links, &result);
  if (ret < 0)
    {
      return ret;
    }

  if (parent != NULL && result.parent != NULL)
    {
      ret = tmpfs_lock_directory(result.parent);
      if (ret < 0)
        {
          return ret;
        }

      result.parent->tdo_refs++;
    }

  if (object != NULL)
    {
      ret = tmpfs_lock_object(result.object);
      if (ret < 0)
        {
          if (parent != NULL && result.parent != NULL)
            {
              result.parent->tdo_refs--;
              tmpfs_unlock_directory(result.parent);
            }

          return ret;
        }

      result.object->to_refs++;
      *object = result.object;
    }

  if (parent != NULL)
    {
      *parent = result.parent;
    }

  return OK;
}

/****************************************************************************
 * Name: tmpfs_find_file
 ****************************************************************************/

static int tmpfs_find_file(FAR struct tmpfs_s *fs,
                           FAR const char *relpath,
                           FAR struct tmpfs_file_s **tfo,
                           FAR struct tmpfs_directory_s **parent,
                           bool nofollow)
{
  FAR struct tmpfs_object_s *to;
  size_t len;
  int ret;

  len = strlen(relpath);
  if (len == 0)
    {
      return -EINVAL;
    }
  else if (relpath[len - 1] == '/')
    {
      return -EISDIR;
    }

  /* Find the object at this path.  If successful, tmpfs_find_object() will
   * lock both the object and the parent directory and will increment the
   * reference count on both.
   */

  ret = tmpfs_find_object(fs, relpath, len, &to, parent, nofollow);
  if (ret >= 0)
    {
      /* Reject directories before returning a file object. */

      if (to->to_type == TMPFS_DIRECTORY)
        {
          /* No... unlock the object and its parent and return an error */

          tmpfs_release_lockedobject(to);

          if (parent != NULL && *parent != NULL)
            {
              FAR struct tmpfs_directory_s *tdo = *parent;

              tdo->tdo_refs--;
              tmpfs_unlock_directory(tdo);
            }

          ret = -EISDIR;
        }

      /* Return the verified file object */

      *tfo = (FAR struct tmpfs_file_s *)to;
    }

  return ret;
}

/****************************************************************************
 * Name: tmpfs_find_directory
 ****************************************************************************/

static int tmpfs_find_directory(FAR struct tmpfs_s *fs,
                           FAR const char *relpath, size_t len,
                           FAR struct tmpfs_directory_s **tdo,
                           FAR struct tmpfs_directory_s **parent,
                           bool nofollow)
{
  FAR struct tmpfs_object_s *to;
  int ret;

  /* Find the object at this path */

  ret = tmpfs_find_object(fs, relpath, len, &to, parent, nofollow);
  if (ret >= 0)
    {
      /* The caller requires a directory object. */

      if (to->to_type != TMPFS_DIRECTORY)
        {
          /* No... unlock the object and its parent and return an error */

          tmpfs_release_lockedobject(to);

          if (parent != NULL && *parent != NULL)
            {
              FAR struct tmpfs_directory_s *tmptdo = *parent;

              tmptdo->tdo_refs--;
              tmpfs_unlock_directory(tmptdo);
            }

          ret = -ENOTDIR;
        }

      /* Return the verified file object */

      *tdo = (FAR struct tmpfs_directory_s *)to;
    }

  return ret;
}

/****************************************************************************
 * Name: tmpfs_getpath
 ****************************************************************************/

static int tmpfs_getpath(FAR struct tmpfs_object_s *to,
                         FAR char *path, size_t len)
{
  FAR struct tmpfs_dirent_s *tde = NULL;
  FAR struct tmpfs_directory_s *tdo;
  uint16_t i;

  if (to->to_parent != NULL)
    {
      int ret = tmpfs_getpath((FAR struct tmpfs_object_s *)to->to_parent,
                               path, len);

      if (ret < 0)
        {
          return ret;
        }

      tdo = to->to_parent;

      /* unlink/rename free names and compact tdo_entry[] under this lock */

      tmpfs_lock_directory(tdo);

      for (i = 0; i < tdo->tdo_nentries; i++)
        {
          tde = &tdo->tdo_entry[i];
          if (to == tde->tde_object)
            {
              break;
            }
        }

      if (i == tdo->tdo_nentries)
        {
          tmpfs_unlock_directory(tdo);
          return -ENOENT;
        }

      strlcat(path, tde->tde_name, len);
      if (to->to_type == TMPFS_DIRECTORY)
        {
          strlcat(path, "/", len);
        }

      tmpfs_unlock_directory(tdo);
    }

  return OK;
}

/****************************************************************************
 * Name: tmpfs_statfs_callout
 ****************************************************************************/

static int tmpfs_statfs_callout(FAR struct tmpfs_directory_s *tdo,
                                unsigned int index, FAR void *arg)
{
  FAR struct tmpfs_object_s *to;
  FAR struct tmpfs_statfs_s *tmpbuf;
  unsigned int i;

  DEBUGASSERT(tdo != NULL && arg != NULL && index < tdo->tdo_nentries);

  to     = tdo->tdo_entry[index].tde_object;
  tmpbuf = (FAR struct tmpfs_statfs_s *)arg;

  DEBUGASSERT(to != NULL);

  /* Accumulate statistics.  Save the total memory allocated
   * for this object.
   */

  tmpbuf->tsf_alloc += strlen(tdo->tdo_entry[index].tde_name) + 1;

  /* Each alias owns a name; the object and data are shared. */

  if (to->to_type != TMPFS_DIRECTORY)
    {
      if (to->to_parent != tdo)
        {
          return TMPFS_CONTINUE;
        }

      for (i = 0; i < index; i++)
        {
          if (tdo->tdo_entry[i].tde_object == to)
            {
              return TMPFS_CONTINUE;
            }
        }
    }

  tmpbuf->tsf_alloc += to->to_alloc;

  /* Is this directory entry a file object? */

  if (to->to_type != TMPFS_DIRECTORY)
    {
      FAR struct tmpfs_file_s *tmptfo;

      /* It is a file object.  Increment the number of files and update the
       * amount of memory in use.
       */

      tmptfo             = (FAR struct tmpfs_file_s *)to;
      tmpbuf->tsf_alloc += sizeof(struct tmpfs_file_s);
      tmpbuf->tsf_avail += to->to_alloc - tmptfo->tfo_size;
      tmpbuf->tsf_files++;
    }
  else /* if (to->to_type == TMPFS_DIRECTORY) */
    {
      FAR struct tmpfs_directory_s *tmptdo;
      size_t avail;

      /* It is a directory object.  Update the amount of memory in use
       * for the directory and estimate the number of free directory nodes.
       */

      tmptdo = (FAR struct tmpfs_directory_s *)to;
      avail  = tmptdo->tdo_alloc -
               SIZEOF_TMPFS_DIRECTORY(tmptdo->tdo_nentries);

      tmpbuf->tsf_alloc += sizeof(struct tmpfs_directory_s);
      tmpbuf->tsf_avail += avail;
      tmpbuf->tsf_ffree += avail / sizeof(struct tmpfs_dirent_s);
    }

  return TMPFS_CONTINUE;
}

/****************************************************************************
 * Name: tmpfs_free_callout
 ****************************************************************************/

static int tmpfs_free_callout(FAR struct tmpfs_directory_s *tdo,
                              unsigned int index, FAR void *arg)
{
  FAR struct tmpfs_dirent_s *tde;
  FAR struct tmpfs_object_s *to;
  FAR struct tmpfs_file_s *tfo;
  unsigned int last;

  /* Free the object name */

  if (tdo->tdo_entry[index].tde_name != NULL)
    {
      fs_heap_free(tdo->tdo_entry[index].tde_name);
    }

  /* Remove by replacing this entry with the final directory entry */

  tde  = &tdo->tdo_entry[index];
  to   = tde->tde_object;
  last = tdo->tdo_nentries - 1;

  if (index != last)
    {
      /* Move the directory entry */

      *tde = tdo->tdo_entry[last];
    }

  /* And decrement the count of directory entries */

  tdo->tdo_nentries = last;

  /* Is this directory entry a file object? */

  if (to->to_type != TMPFS_DIRECTORY)
    {
      tfo = (FAR struct tmpfs_file_s *)to;

      tmpfs_drop_link(NULL, tfo);
      return TMPFS_UNLINKED;
    }
  else /* if (to->to_type == TMPFS_DIRECTORY) */
    {
      tdo = (FAR struct tmpfs_directory_s *)to;

      fs_large_free(tdo->tdo_entry);
    }

  /* Free the object now */

  nxrmutex_destroy(&to->to_lock);
  fs_heap_free(to);
  return TMPFS_DELETED;
}

/****************************************************************************
 * Name: tmpfs_foreach
 ****************************************************************************/

static int tmpfs_foreach(FAR struct tmpfs_directory_s *tdo,
                         tmpfs_foreach_t callout, FAR void *arg)
{
  FAR struct tmpfs_object_s *to;
  unsigned int index;
  int ret;

  /* Visit each directory entry */

  for (index = 0; index < tdo->tdo_nentries; )
    {
      /* Lock the object and take a reference */

      to  = tdo->tdo_entry[index].tde_object;
      ret = tmpfs_lock_object(to);
      if (ret < 0)
        {
          return ret;
        }

      to->to_refs++;

      /* Is the next entry a directory? */

      if (to->to_type == TMPFS_DIRECTORY)
        {
          FAR struct tmpfs_directory_s *next =
            (FAR struct tmpfs_directory_s *)to;

          /* Yes.. traverse its children first in the case the final
           * action will be to delete the directory.
           */

          ret = tmpfs_foreach(next, callout, arg);
          if (ret < 0)
            {
              return -ECANCELED;
            }
        }

      /* Perform the callout */

      ret = callout(tdo, index, arg);
      switch (ret)
        {
          case TMPFS_CONTINUE:    /* Continue enumeration */

            /* Release the object and index to the next entry */

            tmpfs_release_lockedobject(to);
            index++;
            break;

          case TMPFS_HALT:        /* Stop enumeration */

            /* Release the object and cancel the traversal */

            tmpfs_release_lockedobject(to);
            return -ECANCELED;

          case TMPFS_UNLINKED:    /* Only the directory entry was deleted */

            /* Release the object and continue with the same index */

            tmpfs_release_lockedobject(to);

          case TMPFS_DELETED:     /* Object and directory entry deleted */
            break;                /* Continue with the same index */
        }
    }

  return OK;
}

/****************************************************************************
 * Name: tmpfs_open
 ****************************************************************************/

static int tmpfs_open(FAR struct file *filep, FAR const char *relpath,
                      int oflags, mode_t mode)
{
  FAR struct inode *inode;
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_file_s *tfo;
#ifdef CONFIG_FS_PERMISSION
  FAR struct tmpfs_object_s *to;
#endif
  off_t offset;
  int ret;

  finfo("filep: %p\n", filep);
  DEBUGASSERT(filep->f_priv == NULL);

  /* Get the mountpoint inode reference from the file structure and the
   * mountpoint private data from the inode structure
   */

  inode = filep->f_inode;

  /* Skip over any leading directory separators (shouldn't be any) */

  for (; *relpath == '/'; relpath++);

  /* An empty relative path refers to the mountpoint root, which is
   * always a directory.  Report EISDIR so that the VFS open fallback
   * can complete the open as a directory stream (e.g. for O_PATH or
   * O_DIRECTORY opens of the mountpoint itself).
   */

  if (*relpath == '\0')
    {
      return -EISDIR;
    }

  /* Get exclusive access to the file system */

  ret = tmpfs_lock_mount(inode, &fs);
  if (ret < 0)
    {
      return ret;
    }

  /* Find the file object associated with this relative path.
   * If successful, this action will lock both the parent directory and
   * the file object, adding one to the reference count of both.
   */

  ret = tmpfs_find_file(fs, relpath, &tfo, NULL,
                         (oflags & O_NOFOLLOW) != 0 ||
                         (oflags & (O_CREAT | O_EXCL)) ==
                         (O_CREAT | O_EXCL));
  if (ret >= 0)
    {
      /* The file exists.  We hold the lock and one reference count
       * on the file object.
       *
       * It would be an error if we are asked to create it exclusively
       */

      if ((oflags & (O_CREAT | O_EXCL)) == (O_CREAT | O_EXCL))
        {
          /* Already exists -- can't create it exclusively */

          ret = -EEXIST;
          goto errout_with_filelock;
        }

#ifdef CONFIG_FS_LINKS
      if (tfo->tfo_type == TMPFS_SYMLINK)
        {
          ret = -ELOOP;
          goto errout_with_filelock;
        }
#endif

      /* Check if the caller has sufficient privileges to open the file. */

#ifdef CONFIG_FS_PERMISSION
      to = (FAR struct tmpfs_object_s *)tfo;
      ret = tmpfs_check_parentperm(fs, relpath, X_OK);
      if (ret < 0)
        {
          goto errout_with_filelock;
        }

      ret = fs_checkopenperm(to->to_uid, to->to_gid,
                             to->to_mode | S_IFREG, oflags);
      if (ret < 0)
        {
          goto errout_with_filelock;
        }
#endif

      /* If O_TRUNC is specified and the file is opened for writing,
       * then truncate the file.  This operation requires that the file is
       * writeable, but we have already checked that. O_TRUNC without write
       * access is ignored.
       */

      if ((oflags & O_TRUNC) != 0 && (oflags & O_ACCMODE) != O_RDONLY)
        {
          /* Truncate the file to zero length (if it is not already
           * zero length)
           */

          if (tfo->tfo_size > 0)
            {
              ret = tmpfs_realloc_file(tfo, 0);
              if (ret < 0)
                {
                  goto errout_with_filelock;
                }

              tmpfs_update_mtime((FAR struct tmpfs_object_s *)tfo);
              tmpfs_update_ctime((FAR struct tmpfs_object_s *)tfo);
            }
        }
    }

  /* ENOENT would be returned by tmpfs_find_file() if the full directory
   * path was found, but the file was not found in the final directory.
   */

  else if (ret == -ENOENT)
    {
      /* The file does not exist.  Were we asked to create it? */

      if ((oflags & O_CREAT) == 0)
        {
          /* No.. then we fail with -ENOENT */

          ret = -ENOENT;
          goto errout_with_fslock;
        }

      /* Yes.. create the file object.  There will be a reference and a lock
       * on the new file object.
       */

      ret = tmpfs_create_file(fs, relpath, mode, &tfo, false);
      if (ret < 0)
        {
          goto errout_with_fslock;
        }
    }

  /* Some other error occurred */

  else
    {
      goto errout_with_fslock;
    }

  /* Save the struct tmpfs_file_s instance as the file private data */

  filep->f_priv = tfo;

  /* In write/append mode, we need to set the file pointer to the end of the
   * file.
   */

  offset = 0;
  if ((oflags & O_APPEND) && (oflags & O_ACCMODE) != O_RDONLY)
    {
      offset = tfo->tfo_size;
    }

  filep->f_pos = offset;

  /* Unlock the file file object, but retain the reference count */

  tmpfs_unlock_file(tfo);
  tmpfs_unlock_mount(fs);
  return OK;

  /* Error exits */

errout_with_filelock:
  tmpfs_release_lockedfile(tfo);

errout_with_fslock:
  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_close
 ****************************************************************************/

static int tmpfs_close(FAR struct file *filep)
{
  FAR struct tmpfs_file_s *tfo;
  int ret;

  finfo("filep: %p\n", filep);
  DEBUGASSERT(filep->f_priv != NULL);

  tfo = filep->f_priv;

  ret = tmpfs_release_file(tfo);
  if (ret >= 0)
    {
      filep->f_priv = NULL;
    }

  return ret;
}

/****************************************************************************
 * Name: tmpfs_readv
 ****************************************************************************/

static ssize_t tmpfs_readv(FAR struct file *filep, FAR struct uio *uio)
{
  FAR struct tmpfs_file_s *tfo;
  ssize_t nread;
  off_t startpos;
  off_t endpos;
  int ret;

  finfo("filep: %p resid: %zu\n", filep, uio->uio_resid);
  DEBUGASSERT(filep->f_priv != NULL);

  /* Recover our private data from the struct file instance */

  tfo = filep->f_priv;

  /* Get exclusive access to the file */

  ret = tmpfs_lock_file(tfo);
  if (ret < 0)
    {
      return ret;
    }

  /* The file size can change while waiting for its lock. */

  if (filep->f_pos > tfo->tfo_size)
    {
      nread = 0;
      goto out;
    }

  /* Handle attempts to read beyond the end of the file. */

  if (uio->uio_offset != UIO_OFFSET_UNSPECIFIED)
    {
      startpos = uio->uio_offset;
    }
  else
    {
      startpos = filep->f_pos;
    }

  if (startpos < 0)
    {
      tmpfs_unlock_file(tfo);
      return -EINVAL;
    }

  if (startpos >= tfo->tfo_size)
    {
      nread = 0;
      goto out;
    }

  nread    = uio->uio_resid;
  endpos   = startpos + nread;

  if (endpos > tfo->tfo_size)
    {
      endpos = tfo->tfo_size;
      nread  = endpos - startpos;
    }

  /* Copy data from the memory object to the user buffers */

  if (tfo->tfo_data != NULL)
    {
      uio_copyfrom(uio, 0, &tfo->tfo_data[startpos], nread);
      if (uio->uio_offset == UIO_OFFSET_UNSPECIFIED)
        {
          filep->f_pos += nread;
        }
    }
  else
    {
      DEBUGASSERT(tfo->tfo_size == 0 && nread == 0);
    }

out:
  /* A successful nonzero request marks atime even at EOF.  A
   * zero-length request must leave the timestamp unchanged.
   */

  if (uio->uio_resid > 0 && (filep->f_oflags & O_NOATIME) == 0)
    {
      tmpfs_update_atime((FAR struct tmpfs_object_s *)tfo);
    }

  tmpfs_unlock_file(tfo);
  return nread;
}

/****************************************************************************
 * Name: tmpfs_writev
 ****************************************************************************/

static ssize_t tmpfs_writev(FAR struct file *filep, FAR struct uio *uio)
{
  FAR struct tmpfs_file_s *tfo;
  ssize_t nwritten;
  off_t startpos;
  off_t endpos;
  int ret;

  finfo("filep: %p resid: %zu\n", filep, uio->uio_resid);
  DEBUGASSERT(filep->f_priv != NULL);

  /* Recover our private data from the struct file instance */

  tfo = filep->f_priv;

  /* Get exclusive access to the file */

  ret = tmpfs_lock_file(tfo);
  if (ret < 0)
    {
      return ret;
    }

  /* Handle attempts to write beyond the end of the file */

  if ((filep->f_oflags & O_APPEND) != 0)
    {
      if ((uint64_t)tfo->tfo_size > TMPFS_OFF_MAX)
        {
          ret = -EFBIG;
          goto errout_with_lock;
        }

      startpos = tfo->tfo_size;
    }
  else if (uio->uio_offset != UIO_OFFSET_UNSPECIFIED)
    {
      startpos = uio->uio_offset;
    }
  else
    {
      startpos = filep->f_pos;
    }

  if (startpos < 0)
    {
      ret = -EINVAL;
      goto errout_with_lock;
    }

  /* Both the file offset and the backing allocation must represent the end.
   */

  if ((uintmax_t)startpos > SIZE_MAX ||
      uio->uio_resid > SIZE_MAX - (size_t)startpos ||
      uio->uio_resid > TMPFS_OFF_MAX - startpos)
    {
      ret = -EFBIG;
      goto errout_with_lock;
    }

  nwritten = uio->uio_resid;
  endpos   = startpos + nwritten;

  /* A positioned write carries an unbounded caller offset; reject it when
   * startpos + nwritten overflows off_t.
   */

  if (startpos < 0 || endpos < startpos)
    {
      tmpfs_unlock_file(tfo);
      return -EINVAL;
    }

  if (endpos > tfo->tfo_size)
    {
      /* Reallocate the file to handle the write past the end of the file. */

      size_t oldsize = tfo->tfo_size;
      size_t newsize = (size_t)endpos;

      /* Reject a file that would grow past the size_t range (the cast
       * would truncate on 32-bit with CONFIG_FS_LARGEFILE).
       */

      if ((off_t)newsize != endpos)
        {
          ret = -EFBIG;
          goto errout_with_lock;
        }

      ret = tmpfs_realloc_file(tfo, newsize);
      if (ret < 0)
        {
          goto errout_with_lock;
        }

      /* A seek past EOF followed by a write leaves a hole that must read
       * back as zeros; realloc() leaves the gap unzeroed.
       */

      if (startpos > oldsize)
        {
          memset(&tfo->tfo_data[oldsize], 0, startpos - oldsize);
        }
    }

  /* Copy data from the user buffers to the memory object */

  if (tfo->tfo_data != NULL)
    {
      uio_copyto(uio, 0, &tfo->tfo_data[startpos], nwritten);
    }
  else
    {
      DEBUGASSERT(tfo->tfo_size == 0 && nwritten == 0);
    }

  if (uio->uio_offset == UIO_OFFSET_UNSPECIFIED)
    {
      filep->f_pos = endpos;
    }

  tmpfs_update_mtime((FAR struct tmpfs_object_s *)tfo);
  tmpfs_update_ctime((FAR struct tmpfs_object_s *)tfo);

  /* Release the lock on the file */

  tmpfs_unlock_file(tfo);
  return nwritten;

errout_with_lock:
  tmpfs_unlock_file(tfo);
  return (ssize_t)ret;
}

/****************************************************************************
 * Name: tmpfs_seek
 ****************************************************************************/

static off_t tmpfs_seek(FAR struct file *filep, off_t offset, int whence)
{
  FAR struct tmpfs_file_s *tfo;
  off_t position;
  int ret;

  finfo("filep: %p\n", filep);
  DEBUGASSERT(filep->f_priv != NULL);

  /* Recover our private data from the struct file instance */

  tfo = filep->f_priv;

  ret = tmpfs_lock_file(tfo);
  if (ret < 0)
    {
      return ret;
    }

  /* Map the offset according to the whence option */

  switch (whence)
    {
      case SEEK_SET:
        position = 0;
        break;

      case SEEK_CUR:
        position = filep->f_pos;
        break;

      case SEEK_END:
        if ((uint64_t)tfo->tfo_size > TMPFS_OFF_MAX)
          {
            position = -EOVERFLOW;
            goto out;
          }

        position = tfo->tfo_size;
        break;

      default:
        position = -EINVAL;
        goto out;
    }

  /* Check before adding so failure preserves the file position and the
   * addition cannot overflow off_t.
   */

  if (offset < -position)
    {
      position = -EINVAL;
      goto out;
    }

  if (offset > TMPFS_OFF_MAX - position)
    {
      position = -EOVERFLOW;
      goto out;
    }

  position += offset;
  filep->f_pos = position;

out:
  tmpfs_unlock_file(tfo);
  return position;
}

#ifdef CONFIG_FS_FILEMAP
/****************************************************************************
 * Name: tmpfs_release_mapping
 *
 * Description:
 *   Drop one mapping and its file reference.  Called with the file locked;
 *   the lock is released on return.
 *
 ****************************************************************************/

static void tmpfs_release_mapping(FAR struct tmpfs_file_s *tfo)
{
  /* Give back memory grown for a mapping past EOF */

  if (--tfo->tfo_maps == 0)
    {
      tmpfs_realloc_file(tfo, tfo->tfo_size);
    }

  tmpfs_release_lockedfile(tfo);
}

static int tmpfs_unmap(FAR struct task_group_s *group,
                       FAR struct mm_map_entry_s *entry,
                       FAR void *start, size_t length)
{
  FAR struct tmpfs_file_s *tfo = entry->priv.p;
  off_t offset;
  int ret;

  offset = (uintptr_t)start - (uintptr_t)entry->vaddr;
  if (offset + length < entry->length)
    {
      ferr("ERROR: Cannot umap without unmapping to the end\n");
      return -ENOSYS;
    }

  /* Okay.. the region is being unmapped to the end.  Make sure the length
   * indicates that.
   */

  length = entry->length - offset;

  /* Are we unmapping the entire region (offset == 0)? */

  if (length >= entry->length)
    {
      /* Lock the file first: once the entry is removed, the counts must
       * be dropped.
       */

      ret = tmpfs_lock_file(tfo);
      if (ret < 0)
        {
          return ret;
        }

      ret = mm_map_remove(get_group_mm(group), entry);
      if (ret < 0)
        {
          tmpfs_unlock_file(tfo);
          return ret;
        }

      DEBUGASSERT(tfo->tfo_maps > 0);
      tmpfs_release_mapping(tfo);
    }

  /* No.. We have been asked to "unmap' only a portion of the memory
   * (offset > 0).
   */

  else
    {
      entry->length = offset;
      ret = OK;
    }

  return ret;
}

/****************************************************************************
 * Name: tmpfs_msync
 ****************************************************************************/

static int tmpfs_msync(FAR struct mm_map_entry_s *entry, FAR void *start,
                       size_t length, int flags)
{
  FAR struct tmpfs_file_s *tfo = entry->priv.p;
  int ret;

  DEBUGASSERT(tfo != NULL);

  /* The mapping is the file data itself, so there is nothing to write
   * back.  Only mark the times as POSIX requires for a shared mapping.
   */

  ret = tmpfs_lock_file(tfo);
  if (ret < 0)
    {
      return ret;
    }

  tmpfs_update_mtime((FAR struct tmpfs_object_s *)tfo);
  tfo->tfo_ctime = tfo->tfo_mtime;
  tmpfs_unlock_file(tfo);
  return OK;
}

static int tmpfs_mmap(FAR struct file *filep, FAR struct mm_map_entry_s *map)
{
  FAR struct tmpfs_file_s *tfo;
  FAR uint8_t *newdata;
  size_t mapend;
  int ret;

  DEBUGASSERT(filep->f_priv != NULL);

  /* Recover our private data from the struct file instance */

  tfo = filep->f_priv;

  DEBUGASSERT(tfo != NULL);

  /* munmap() holds the mm_map lock while tmpfs_unmap() takes the file
   * lock, so take them in the same order.
   */

  ret = mm_map_lock();
  if (ret < 0)
    {
      return ret;
    }

  ret = tmpfs_lock_file(tfo);
  if (ret < 0)
    {
      goto errout_with_mmlock;
    }

  if (map->offset < 0 || map->offset >= tfo->tfo_size ||
      map->length == 0 || map->length > SIZE_MAX - (size_t)map->offset)
    {
      ret = -EINVAL;
      goto errout_with_lock;
    }

  /* Keep the 8-bit tfo_maps in range */

  if (tfo->tfo_maps == UINT8_MAX)
    {
      ret = -ENOMEM;
      goto errout_with_lock;
    }

  /* A mapping may extend past the end of the file.  Back the whole range
   * with tfo_data; the file size is unchanged.  The buffer can only grow
   * while nothing else maps it.
   */

  mapend = map->offset + map->length;
  if (mapend > tfo->tfo_alloc)
    {
      if (tfo->tfo_maps > 0)
        {
          ret = -ENOMEM;
          goto errout_with_lock;
        }

      newdata = fs_large_realloc(tfo->tfo_data, mapend);
      if (newdata == NULL)
        {
          ret = -ENOMEM;
          goto errout_with_lock;
        }

      tfo->tfo_data  = newdata;
      tfo->tfo_alloc = mapend;
    }

  /* Zero past EOF only for the first mapping, so a later mapping sees what
   * an earlier one wrote there.  tmpfs_realloc_file() keeps the tail zeroed
   * while the file stays mapped.
   */

  if (tfo->tfo_maps == 0)
    {
      memset(tfo->tfo_data + tfo->tfo_size, 0,
             tfo->tfo_alloc - tfo->tfo_size);
    }

  map->vaddr = tfo->tfo_data + map->offset;
  map->priv.p = tfo;
  map->munmap = tmpfs_unmap;
  map->msync = tmpfs_msync;

  ret = mm_map_add(get_current_mm(), map);
  if (ret >= 0)
    {
      tfo->tfo_refs++;
      tfo->tfo_maps++;

      /* POSIX marks st_atime for update on the first access to the
       * mapping.  tmpfs cannot trap that access, so mark it here.
       */

      tmpfs_update_atime((FAR struct tmpfs_object_s *)tfo);
    }
  else if (tfo->tfo_maps == 0)
    {
      /* Give back what was grown for this mapping */

      tmpfs_realloc_file(tfo, tfo->tfo_size);
    }

errout_with_lock:
  tmpfs_unlock_file(tfo);

errout_with_mmlock:
  mm_map_unlock();
  return ret;
}
#endif /* CONFIG_FS_FILEMAP */

/****************************************************************************
 * Name: tmpfs_ioctl
 ****************************************************************************/

static int tmpfs_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct tmpfs_file_s *tfo;
  int ret = -ENOTTY;

  /* Sanity checks */

  DEBUGASSERT(filep->f_priv != NULL);

  /* Recover our private data from the struct file instance */

  tfo = filep->f_priv;

  /* Only one ioctl command is supported */

  if (cmd == FIOC_FILEPATH)
    {
      FAR struct tmpfs_s *fs;
      FAR char *ptr = (FAR char *)((uintptr_t)arg);

      ret = tmpfs_lock_mount(filep->f_inode, &fs);
      if (ret < 0)
        {
          return ret;
        }

      /* Namespace changes can replace the parent selected for an alias. */

      ret = inode_getpath(filep->f_inode, ptr, PATH_MAX);
      if (ret < 0)
        {
          tmpfs_unlock_mount(fs);
          return ret;
        }

      if (tfo->tfo_nlink == 0)
        {
          ret = -ENOENT;
        }
      else
        {
          ret = tmpfs_getpath((FAR struct tmpfs_object_s *)tfo,
                               ptr, PATH_MAX);
        }

      tmpfs_unlock_mount(fs);
    }
  else if (cmd == FIOC_XIPBASE)
    {
      FAR uintptr_t *ptr = (FAR uintptr_t *)arg;

      *ptr = (uintptr_t)tfo->tfo_data;
      return OK;
    }

  return ret;
}

/****************************************************************************
 * Name: tmpfs_sync
 ****************************************************************************/

static int tmpfs_sync(FAR struct file *filep)
{
  return 0;
}

/****************************************************************************
 * Name: tmpfs_dup
 ****************************************************************************/

static int tmpfs_dup(FAR const struct file *oldp, FAR struct file *newp)
{
  FAR struct tmpfs_file_s *tfo;
  int ret;

  finfo("Dup %p->%p\n", oldp, newp);
  DEBUGASSERT(oldp->f_priv != NULL && oldp->f_inode != NULL &&
              newp->f_priv == NULL && newp->f_inode != NULL);

  /* Recover our private data from the struct file instance */

  tfo = oldp->f_priv;
  DEBUGASSERT(tfo != NULL);

  /* Increment the reference count (atomically) */

  ret = tmpfs_lock_file(tfo);
  if (ret >= 0)
    {
      tfo->tfo_refs++;
      tmpfs_unlock_file(tfo);

      /* Save a copy of the file object as the dup'ed file.  This
       * simple implementation does not many any per-open data
       * structures so there is not really much to the dup operation.
       */

      newp->f_priv = tfo;
      ret = OK;
    }

  return ret;
}

/****************************************************************************
 * Name: tmpfs_fstat
 *
 * Description:
 *   Obtain information about an open file associated with the file
 *   descriptor 'fd', and will write it to the area pointed to by 'buf'.
 *
 ****************************************************************************/

static int tmpfs_fstat(FAR const struct file *filep, FAR struct stat *buf)
{
  FAR struct tmpfs_file_s *tfo;
  int ret;

  finfo("Fstat %p\n", buf);
  DEBUGASSERT(buf != NULL);

  /* Recover our private data from the struct file instance */

  DEBUGASSERT(filep->f_priv != NULL);
  tfo = filep->f_priv;

  /* Get exclusive access to the file */

  ret = tmpfs_lock_file(tfo);
  if (ret < 0)
    {
      return ret;
    }

  /* Return information about the file in the stat buffer. */

  tmpfs_stat_common((FAR struct tmpfs_object_s *)tfo, buf);

  /* Release the lock on the file and return success. */

  tmpfs_unlock_file(tfo);
  return OK;
}

/****************************************************************************
 * Name: tmpfs_fchstat
 ****************************************************************************/

static int tmpfs_fchstat(FAR const struct file *filep,
                         FAR const struct stat *buf, int flags)
{
  FAR struct tmpfs_file_s *tfo;
  int ret;

  DEBUGASSERT(filep->f_priv != NULL && buf != NULL);

  tfo = filep->f_priv;

  ret = tmpfs_lock_file(tfo);
  if (ret < 0)
    {
      return ret;
    }

  ret = tmpfs_chstat_object((FAR struct tmpfs_object_s *)tfo, buf, flags);
  tmpfs_unlock_file(tfo);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_truncate
 ****************************************************************************/

static int tmpfs_truncate(FAR struct file *filep, off_t length)
{
  FAR struct tmpfs_file_s *tfo;
  size_t oldsize;
  int ret;

  finfo("filep: %p length: %ld\n", filep, (long)length);
  DEBUGASSERT(length >= 0);

  /* Recover our private data from the struct file instance */

  tfo = filep->f_priv;

  /* Get exclusive access to the file */

  ret = tmpfs_lock_file(tfo);
  if (ret < 0)
    {
      return ret;
    }

  /* Get the old size of the file.  Do nothing if the file size is not
   * changing.
   */

  oldsize = tfo->tfo_size;
  if (oldsize != length)
    {
      /* The size is changing.. up or down.  Reallocate the file memory. */

      ret = tmpfs_realloc_file(tfo, (size_t)length);
      if (ret < 0)
        {
          goto errout_with_lock;
        }

      /* If the size has increased, then we need to zero the newly added
       * memory.
       */

      if (length > oldsize)
        {
          memset(&tfo->tfo_data[oldsize], 0, length - oldsize);
        }

      tmpfs_update_mtime((FAR struct tmpfs_object_s *)tfo);
      tmpfs_update_ctime((FAR struct tmpfs_object_s *)tfo);
      ret = OK;
    }

  /* Release the lock on the file */

errout_with_lock:
  tmpfs_unlock_file(tfo);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_opendir
 ****************************************************************************/

static int tmpfs_opendir(FAR struct inode *mountpt, FAR const char *relpath,
                         FAR struct fs_dirent_s **dir)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_dir_s *tdir;
  FAR struct tmpfs_directory_s *tdo;
  int ret;

  finfo("mountpt: %p relpath: %s dir: %p\n",
        mountpt, relpath, dir);
  DEBUGASSERT(mountpt != NULL && relpath != NULL && dir != NULL);

  tdir = fs_heap_zalloc(sizeof(*tdir));
  if (tdir == NULL)
    {
      return -ENOMEM;
    }

  /* Get exclusive access to the file system */

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      fs_heap_free(tdir);
      return ret;
    }

  /* Find the directory object associated with this relative path.
   * If successful, this action will lock both the parent directory and
   * the file object, adding one to the reference count of both.
   */

  ret = tmpfs_find_directory(fs, relpath, strlen(relpath),
                             &tdo, NULL, false);
  if (ret >= 0)
    {
#ifdef CONFIG_FS_PERMISSION
      ret = tmpfs_check_pathperm(fs, relpath, strlen(relpath), R_OK | X_OK);
      if (ret < 0)
        {
          tdo->tdo_refs--;
          tmpfs_unlock_directory(tdo);
        }
      else
#endif
        {
          tdir->tf_tdo   = tdo;
          tdir->tf_index = tdo->tdo_nentries;
          list_add_tail(&tdo->tdo_streams, &tdir->tf_node);
          *dir = &tdir->tf_base;
          tmpfs_unlock_directory(tdo);
        }
    }

  /* Release the lock on the file system and return the result */

  tmpfs_unlock_mount(fs);
  if (ret < 0)
    {
      fs_heap_free(tdir);
    }

  return ret;
}

/****************************************************************************
 * Name: tmpfs_ioctldir
 *
 * Description:
 *   Resolve an open directory from its TMPFS object.  The path cached
 *   when the stream was opened need not name that directory after a
 *   rename of the directory or one of its ancestors.
 *
 ****************************************************************************/

static int tmpfs_ioctldir(FAR struct inode *mountpt,
                          FAR struct fs_dirent_s *dir,
                          int cmd, unsigned long arg)
{
  FAR struct tmpfs_dir_s *tdir = (FAR struct tmpfs_dir_s *)dir;
  FAR char *path = (FAR char *)(uintptr_t)arg;
  FAR struct tmpfs_s *fs;
  int ret;

  if (cmd != FIOC_FILEPATH)
    {
      return -ENOTTY;
    }

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  ret = inode_getpath(mountpt, path, PATH_MAX);
  if (ret >= 0)
    {
      ret = tmpfs_getpath((FAR struct tmpfs_object_s *)tdir->tf_tdo,
                          path, PATH_MAX);
    }

  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_closedir
 ****************************************************************************/

static int tmpfs_closedir(FAR struct inode *mountpt,
                          FAR struct fs_dirent_s *dir)
{
  FAR struct tmpfs_directory_s *tdo;

  finfo("mountpt: %p dir: %p\n",  mountpt, dir);
  DEBUGASSERT(mountpt != NULL && dir != NULL);

  /* Get the directory structure from the dir argument */

  tdo = ((FAR struct tmpfs_dir_s *)dir)->tf_tdo;
  DEBUGASSERT(tdo != NULL);

  /* Decrement the reference count on the directory object */

  tmpfs_lock_directory(tdo);
  list_delete(&((FAR struct tmpfs_dir_s *)dir)->tf_node);
  tdo->tdo_refs--;
  tmpfs_unlock_directory(tdo);
  fs_heap_free(dir);
  return OK;
}

/****************************************************************************
 * Name: tmpfs_readdir
 ****************************************************************************/

static int tmpfs_readdir(FAR struct inode *mountpt,
                         FAR struct fs_dirent_s *dir,
                         FAR struct dirent *entry)
{
  FAR struct tmpfs_directory_s *tdo;
  FAR struct tmpfs_dir_s *tdir;
  unsigned int index;
  int ret;

  finfo("mountpt: %p dir: %p\n",  mountpt, dir);
  DEBUGASSERT(mountpt != NULL && dir != NULL);

  /* Get the directory structure from the dir argument and lock it */

  tdir = (FAR struct tmpfs_dir_s *)dir;
  tdo = tdir->tf_tdo;
  DEBUGASSERT(tdo != NULL);

  tmpfs_lock_directory(tdo);

  /* Have we reached the end of the directory? */

  index = tdir->tf_index;
  if (index-- == 0)
    {
      /* We signal the end of the directory by returning the special error:
       * -ENOENT
       */

      finfo("End of directory\n");
      ret = -ENOENT;
    }
  else
    {
      FAR struct tmpfs_dirent_s *tde;
      FAR struct tmpfs_object_s *to;

      /* Does this entry refer to a file or a directory object? */

      tde = &tdo->tdo_entry[index];
      to  = tde->tde_object;
      DEBUGASSERT(to != NULL);

      if (to->to_type == TMPFS_DIRECTORY)
        {
          /* A directory */

          entry->d_type = DTYPE_DIRECTORY;
        }
#ifdef CONFIG_FS_LINKS
      else if (to->to_type == TMPFS_SYMLINK)
        {
          entry->d_type = DTYPE_LINK;
        }
#endif
      else
        {
          /* A regular file */

          entry->d_type = DTYPE_FILE;
        }

      /* Copy the serial number and the entry name */

      entry->d_ino = to->to_ino;
      strlcpy(entry->d_name, tde->tde_name, sizeof(entry->d_name));

      /* Save the index for next time */

      tdir->tf_index = index;
      ret = OK;
    }

  tmpfs_unlock_directory(tdo);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_rewinddir
 ****************************************************************************/

static int tmpfs_rewinddir(FAR struct inode *mountpt,
                           FAR struct fs_dirent_s *dir)
{
  FAR struct tmpfs_directory_s *tdo;
  FAR struct tmpfs_dir_s *tdir;

  finfo("mountpt: %p dir: %p\n",  mountpt, dir);
  DEBUGASSERT(mountpt != NULL && dir != NULL);

  /* Get the directory structure from the dir argument and lock it */

  tdir = (FAR struct tmpfs_dir_s *)dir;
  tdo = tdir->tf_tdo;
  DEBUGASSERT(tdo != NULL);

  /* Set the readdir index pass the end */

  tmpfs_lock_directory(tdo);
  tdir->tf_index = tdo->tdo_nentries;
  tmpfs_unlock_directory(tdo);
  return OK;
}

/****************************************************************************
 * Name: tmpfs_bind
 ****************************************************************************/

static int tmpfs_bind(FAR struct inode *blkdriver, FAR const void *data,
                      FAR void **handle)
{
  FAR struct tmpfs_directory_s *tdo;
  FAR struct tmpfs_s *fs;

  finfo("blkdriver: %p data: %p handle: %p\n", blkdriver, data, handle);
  DEBUGASSERT(blkdriver == NULL && handle != NULL);

  /* Create an instance of the tmpfs file system */

  fs = fs_heap_zalloc(sizeof(struct tmpfs_s));
  if (fs == NULL)
    {
      return -ENOMEM;
    }

  /* Create a root file system.  This is like a single directory entry in
   * the file system structure.  Everybody can make files in it, so it has
   * the sticky bit (01777), as the shmfs directory.
   */

  tdo = tmpfs_alloc_directory(NULL, S_ISVTX | 0777);
  if (tdo == NULL)
    {
      fs_heap_free(fs);
      return -ENOMEM;
    }

  fs->tfs_root.tde_object = (FAR struct tmpfs_object_s *)tdo;
  fs->tfs_root.tde_name   = "";

  /* Initialize the file system state */

  nxrmutex_init(&fs->tfs_lock);

  /* Return the new file system handle */

  *handle = (FAR void *)fs;
  return OK;
}

/****************************************************************************
 * Name: tmpfs_unbind
 ****************************************************************************/

static int tmpfs_unbind(FAR void *handle, FAR struct inode **blkdriver,
                        unsigned int flags)
{
  FAR struct tmpfs_s *fs = (FAR struct tmpfs_s *)handle;
  FAR struct tmpfs_directory_s *tdo;
  int ret;

  finfo("handle: %p blkdriver: %p flags: %02x\n",
        handle, blkdriver, flags);
  DEBUGASSERT(fs != NULL && fs->tfs_root.tde_object != NULL);

  /* Lock the file system */

  ret = tmpfs_lock(fs);
  if (ret < 0)
    {
      return ret;
    }

  /* Traverse all directory entries (recursively), freeing all resources. */

  tdo = (FAR struct tmpfs_directory_s *)fs->tfs_root.tde_object;
  ret = tmpfs_foreach(tdo, tmpfs_free_callout, NULL);

  /* Now we can destroy the root file system and the file system itself. */

  nxrmutex_destroy(&tdo->tdo_lock);
  fs_large_free(tdo->tdo_entry);
  fs_heap_free(tdo);

  nxrmutex_destroy(&fs->tfs_lock);
  fs_heap_free(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_statfs
 ****************************************************************************/

static int tmpfs_statfs(FAR struct inode *mountpt, FAR struct statfs *buf)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_directory_s *tdo;
  struct tmpfs_statfs_s tmpbuf;
  size_t avail;
  off_t blkalloc;
  off_t blkavail;
  int ret;

  finfo("mountpt: %p buf: %p\n", mountpt, buf);
  DEBUGASSERT(mountpt != NULL && buf != NULL);

  /* Get exclusive access to the file system */

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  /* Set up the memory use for the file system and root directory object */

  tdo              = (FAR struct tmpfs_directory_s *)fs->tfs_root.tde_object;
  avail            = tdo->tdo_alloc -
                     SIZEOF_TMPFS_DIRECTORY(tdo->tdo_nentries);

  tmpbuf.tsf_alloc = sizeof(struct tmpfs_s) +
                     sizeof(struct tmpfs_directory_s) +
                     tdo->tdo_alloc;
  tmpbuf.tsf_avail = avail;
  tmpbuf.tsf_files = 0;
  tmpbuf.tsf_ffree = avail / sizeof(struct tmpfs_dirent_s);

  /* Traverse the file system to accurmulate statistics */

  ret = tmpfs_foreach(tdo, tmpfs_statfs_callout, (FAR void *)&tmpbuf);
  if (ret < 0)
    {
      tmpfs_unlock_mount(fs);
      return -ECANCELED;
    }

  /* Return something for the file system description */

  blkalloc        = (tmpbuf.tsf_alloc + CONFIG_FS_TMPFS_BLOCKSIZE - 1) /
                     CONFIG_FS_TMPFS_BLOCKSIZE;
  blkavail        = (tmpbuf.tsf_avail + CONFIG_FS_TMPFS_BLOCKSIZE - 1) /
                     CONFIG_FS_TMPFS_BLOCKSIZE;

  buf->f_type     = TMPFS_MAGIC;
  buf->f_namelen  = NAME_MAX;
  buf->f_bsize    = CONFIG_FS_TMPFS_BLOCKSIZE;
  buf->f_blocks   = blkalloc;
  buf->f_bfree    = blkavail;
  buf->f_bavail   = blkavail;
  buf->f_files    = tmpbuf.tsf_files;
  buf->f_ffree    = tmpbuf.tsf_ffree;

  /* Release the lock on the file system */

  tmpfs_unlock_mount(fs);
  return OK;
}

/****************************************************************************
 * Name: tmpfs_syncfs
 ****************************************************************************/

static int tmpfs_syncfs(FAR struct inode *mountpt)
{
  /* tmpfs lives in RAM only, so there is nothing to write back */

  UNUSED(mountpt);
  return OK;
}

/****************************************************************************
 * Name: tmpfs_unlink
 ****************************************************************************/

static int tmpfs_unlink(FAR struct inode *mountpt, FAR const char *relpath)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_directory_s *tdo;
  FAR struct tmpfs_file_s *tfo = NULL;
  FAR const char *name;
  int ret;

  finfo("mountpt: %p relpath: %s\n", mountpt, relpath);
  DEBUGASSERT(mountpt != NULL && relpath != NULL);

  /* Get exclusive access to the file system */

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  /* Find the file object and parent directory associated with this relative
   * path.  If successful, tmpfs_find_file will lock both the file object
   * and the parent directory and take one reference count on each.
   */

  ret = tmpfs_find_file(fs, relpath, &tfo, &tdo, true);
  if (ret < 0)
    {
      goto errout_with_lock;
    }

  DEBUGASSERT(tfo != NULL);

  /* Get the file name from the relative path */

  name = strrchr(relpath, '/');
  if (name != NULL)
    {
      /* Skip over the file '/' character */

      name++;
    }
  else
    {
      /* The name must lie in the root directory */

      name = relpath;
    }

  /* Remove the file from parent directory */

  ret = tmpfs_remove_dirent(tdo, name);
  if (ret < 0)
    {
      goto errout_with_objects;
    }

  tmpfs_drop_link(fs, tfo);
  tmpfs_release_lockedfile(tfo);

  tmpfs_update_mtime((FAR struct tmpfs_object_s *)tdo);
  tmpfs_update_ctime((FAR struct tmpfs_object_s *)tdo);

  /* Release the reference and lock on the parent directory */

  tdo->tdo_refs--;
  tmpfs_unlock_directory(tdo);
  tmpfs_unlock_mount(fs);

  return OK;

errout_with_objects:
  tmpfs_release_lockedfile(tfo);

  tdo->tdo_refs--;
  tmpfs_unlock_directory(tdo);

errout_with_lock:
  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_mkdir
 ****************************************************************************/

static int tmpfs_mkdir(FAR struct inode *mountpt, FAR const char *relpath,
                       mode_t mode)
{
  FAR struct tmpfs_s *fs;
  int ret;

  finfo("mountpt: %p relpath: %s mode: %04x\n", mountpt, relpath, mode);
  DEBUGASSERT(mountpt != NULL && relpath != NULL);

  /* Get exclusive access to the file system */

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  /* Create the directory. */

  ret = tmpfs_create_directory(fs, relpath, mode, NULL);
  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_rmdir
 ****************************************************************************/

static int tmpfs_rmdir(FAR struct inode *mountpt, FAR const char *relpath)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_directory_s *parent;
  FAR struct tmpfs_directory_s *tdo;
  FAR const char *name;
  size_t len = strlen(relpath);
  int ret;

  finfo("mountpt: %p relpath: %s\n", mountpt, relpath);
  DEBUGASSERT(mountpt != NULL && relpath != NULL);

  /* Get exclusive access to the file system */

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  /* Find the directory object and parent directory associated with this
   * relative path.  If successful, tmpfs_find_file will lock both the
   * directory object and the parent directory and take one reference count
   * on each.
   */

  while (len > 0 && relpath[len - 1] == '/')
    {
      len--;
    }

  ret = tmpfs_find_directory(fs, relpath, len,
                             &tdo, &parent, true);
  if (ret < 0)
    {
      goto errout_with_lock;
    }

  if (parent == NULL)
    {
      tmpfs_release_lockedobject((FAR struct tmpfs_object_s *)tdo);
      ret = -EBUSY;
      goto errout_with_lock;
    }

  /* Is the directory empty?  We cannot remove directories that still
   * contain references to file system objects.
   */

  if (tdo->tdo_nentries > 0)
    {
      ret = -ENOTEMPTY;
      goto errout_with_objects;
    }

  /* Nor can we remove the directory if there are outstanding references on
   * it (other than our reference).
   */

  if (tdo->tdo_refs > 1)
    {
      ret = -EBUSY;
      goto errout_with_objects;
    }

  /* Get the directory name from the relative path */

  name = strrchr(relpath, '/');
  if (name && name[1] == '\0')
    {
      /* Ignore the tail '/' */

      name = memrchr(relpath, '/', name - relpath);
    }

  if (name != NULL)
    {
      /* Skip over the fidirectoryle '/' character */

      name++;
    }
  else
    {
      /* The name must lie in the root directory */

      name = relpath;
    }

  /* Remove the directory from parent directory */

  ret = tmpfs_remove_dirent(parent, name);
  if (ret < 0)
    {
      goto errout_with_objects;
    }

  /* Free the directory object */

  nxrmutex_destroy(&tdo->tdo_lock);
  fs_large_free(tdo->tdo_entry);
  fs_heap_free(tdo);

  tmpfs_update_mtime((FAR struct tmpfs_object_s *)parent);
  tmpfs_update_ctime((FAR struct tmpfs_object_s *)parent);

  /* Release the reference and lock on the parent directory */

  parent->tdo_refs--;
  tmpfs_unlock_directory(parent);
  tmpfs_unlock_mount(fs);

  return OK;

errout_with_objects:
  tdo->tdo_refs--;
  tmpfs_unlock_directory(tdo);

  parent->tdo_refs--;
  tmpfs_unlock_directory(parent);

errout_with_lock:
  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_rename
 ****************************************************************************/

static int tmpfs_rename(FAR struct inode *mountpt,
                        FAR const char *oldrelpath,
                        FAR const char *newrelpath)
{
  FAR struct tmpfs_directory_s *ancestor;
  FAR struct tmpfs_directory_s *oldparent;
  FAR struct tmpfs_directory_s *newparent;
  FAR struct tmpfs_object_s *to;
  FAR struct tmpfs_s *fs;
  FAR const char *oldname;
  FAR const char *newname;
  size_t oldlen = strlen(oldrelpath);
  int index;
  int ret;

  finfo("mountpt: %p oldrelpath: %s newrelpath: %s\n",
        mountpt, oldrelpath, newrelpath);
  DEBUGASSERT(mountpt != NULL && oldrelpath != NULL && newrelpath != NULL);

  /* Get exclusive access to the file system */

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  /* Separate the new path into the new file name and the path to the new
   * parent directory.
   */

  newname = strrchr(newrelpath, '/');
  if (newname && newname[1] == '\0')
    {
      /* Ignore the tail '/' */

      newname = memrchr(newrelpath, '/', newname - newrelpath);
    }

  if (newname == NULL)
    {
      /* No subdirectories... use the root directory */

      newname   = newrelpath;
      newparent = (FAR struct tmpfs_directory_s *)fs->tfs_root.tde_object;

      tmpfs_lock_directory(newparent);
      newparent->tdo_refs++;
    }
  else
    {
      /* Locate the parent directory that should contain this name.
       * On success, tmpfs_find_directory() will lockthe parent
       * directory and increment the reference count.
       */

      ret = tmpfs_find_directory(fs, newrelpath, newname - newrelpath,
                                 &newparent, NULL, false);
      if (ret < 0)
        {
          goto errout_with_lock;
        }

      /* Skip the '/' path separator */

      newname++;
    }

  /* Find the old object at oldpath.  If successful, tmpfs_find_object()
   * will lock both the object and the parent directory and will increment
   * the reference count on both.
   */

  while (oldlen > 0 && oldrelpath[oldlen - 1] == '/')
    {
      oldlen--;
    }

  ret = tmpfs_find_object(fs, oldrelpath, oldlen,
                          &to, &oldparent, true);
  if (ret < 0)
    {
      goto errout_with_newparent;
    }

  if (oldparent == NULL)
    {
      tmpfs_release_lockedobject(to);
      ret = -EBUSY;
      goto errout_with_newparent;
    }

  /* A directory link in the destination path can resolve inside the source.
   * Reject moving a directory below itself before changing either name.
   */

  for (ancestor = newparent; ancestor != NULL;
       ancestor = ancestor->tdo_parent)
    {
      if ((FAR struct tmpfs_object_s *)ancestor == to)
        {
          ret = -EINVAL;
          goto errout_with_oldparent;
        }
    }

  /* Get the old file name from the relative path */

  oldname = strrchr(oldrelpath, '/');
  if (oldname && oldname[1] == '\0')
    {
      /* Ignore the tail '/' */

      oldname = memrchr(oldrelpath, '/', oldname - oldrelpath);
    }

  if (oldname != NULL)
    {
      /* Skip over the file '/' character */

      oldname++;
    }
  else
    {
      /* The name must lie in the root directory */

      oldname = oldrelpath;
    }

  /* Is there an object of this name in the destination directory? */

  index = tmpfs_find_dirent(newparent, newname, strlen(newname));
  if (index >= 0)
    {
      /* Yes.. replace it in one step, then remove the old entry */

      ret = tmpfs_replace_dirent(fs, newparent, index, to);
      if (ret > 0)
        {
          ret = OK;
        }
      else if (ret == OK)
        {
          ret = tmpfs_remove_dirent(oldparent, oldname);
          if (ret >= 0)
            {
              tmpfs_update_rename_times(to, oldparent, newparent);
            }
        }

      goto errout_with_oldparent;
    }
  else if (index != -ENOENT)
    {
      ret = index;
      goto errout_with_oldparent;
    }

  /* Preserve the source name if the destination allocation fails. */

  ret = tmpfs_add_dirent(newparent, to, newname);
  if (ret >= 0)
    {
      ret = tmpfs_remove_dirent(oldparent, oldname);
      DEBUGASSERT(ret == OK);
      tmpfs_update_rename_times(to, oldparent, newparent);
    }

errout_with_oldparent:
  oldparent->tdo_refs--;
  tmpfs_unlock_directory(oldparent);

  tmpfs_release_lockedobject(to);

errout_with_newparent:
  newparent->tdo_refs--;
  tmpfs_unlock_directory(newparent);

errout_with_lock:
  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_link
 ****************************************************************************/

#ifdef CONFIG_FS_LINKS
static int tmpfs_link(FAR struct inode *mountpt, FAR const char *oldrelpath,
                      FAR const char *newrelpath)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_directory_s *parent;
  FAR struct tmpfs_file_s *target;
  FAR const char *name;
  int ret;

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  if (*oldrelpath == '\0')
    {
      ret = -EPERM;
      goto out_fs;
    }

#ifdef CONFIG_FS_PERMISSION
  ret = tmpfs_check_parentperm(fs, oldrelpath, X_OK);
  if (ret < 0)
    {
      goto out_fs;
    }

  ret = tmpfs_check_parentperm(fs, newrelpath, W_OK | X_OK);
  if (ret < 0)
    {
      goto out_fs;
    }
#endif

  ret = tmpfs_find_file(fs, oldrelpath, &target, NULL, true);
  if (ret < 0)
    {
      if (ret == -EISDIR)
        {
          ret = -EPERM;
        }

      goto out_fs;
    }

  if (target->tfo_nlink >= LINK_MAX)
    {
      ret = -EMLINK;
      goto out_file;
    }

  name = strrchr(newrelpath, '/');
  if (name == NULL)
    {
      name = newrelpath;
      ret = tmpfs_find_directory(fs, "", 0, &parent, NULL, false);
    }
  else
    {
      ret = tmpfs_find_directory(fs, newrelpath, name - newrelpath,
                                 &parent, NULL, false);
      name++;
    }

  if (ret < 0)
    {
      goto out_file;
    }

  ret = tmpfs_find_dirent(parent, name, strlen(name));
  if (ret >= 0)
    {
      ret = -EEXIST;
    }
  else if (ret == -ENOENT)
    {
      ret = tmpfs_add_dirent(parent, (FAR struct tmpfs_object_s *)target,
                             name);
      if (ret >= 0)
        {
          target->tfo_nlink++;
          tmpfs_update_ctime((FAR struct tmpfs_object_s *)target);
          tmpfs_update_mtime((FAR struct tmpfs_object_s *)parent);
          tmpfs_update_ctime((FAR struct tmpfs_object_s *)parent);
        }
    }

  parent->tdo_refs--;
  tmpfs_unlock_directory(parent);

out_file:
  tmpfs_release_lockedfile(target);
out_fs:
  tmpfs_unlock_mount(fs);
  return ret;
}
#endif

/****************************************************************************
 * Name: tmpfs_symlink
 ****************************************************************************/

#ifdef CONFIG_FS_LINKS
static int tmpfs_symlink(FAR struct inode *mountpt, FAR const char *target,
                         FAR const char *relpath)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_file_s *link;
  FAR char *data;
  size_t len = strlen(target);
  int ret;

  if (len == 0)
    {
      return -ENOENT;
    }

  if (len > SYMLINK_MAX)
    {
      return -ENAMETOOLONG;
    }

  data = fs_large_strdup(target);
  if (data == NULL)
    {
      return -ENOMEM;
    }

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      fs_large_free(data);
      return ret;
    }

  ret = tmpfs_create_file(fs, relpath, 0777, &link, true);
  if (ret >= 0)
    {
      link->tfo_type = TMPFS_SYMLINK;
      link->tfo_data = (FAR uint8_t *)data;
      link->tfo_size = len;
      link->tfo_alloc = len + 1;
      tmpfs_release_lockedfile(link);
    }
  else
    {
      fs_large_free(data);
    }

  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_readlink
 ****************************************************************************/

static ssize_t tmpfs_readlink(FAR struct inode *mountpt,
                              FAR const char *relpath, FAR char *buf,
                              size_t buflen)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_object_s *to;
  FAR struct tmpfs_file_s *link;
  ssize_t ret;

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  ret = tmpfs_find_object(fs, relpath, strlen(relpath), &to, NULL, true);
  if (ret >= 0)
    {
      if (to->to_type != TMPFS_SYMLINK)
        {
          ret = -EINVAL;
        }
      else
        {
          link = (FAR struct tmpfs_file_s *)to;
          ret = buflen < link->tfo_size ? buflen : link->tfo_size;
          memcpy(buf, link->tfo_data, ret);
          tmpfs_update_atime(to);
        }

      tmpfs_release_lockedobject(to);
    }

  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_lstat
 ****************************************************************************/

static int tmpfs_lstat(FAR struct inode *mountpt, FAR const char *relpath,
                       FAR struct stat *buf)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_object_s *to;
  int ret;

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  ret = tmpfs_find_object(fs, relpath, strlen(relpath), &to, NULL, true);
  if (ret >= 0)
    {
      tmpfs_stat_common(to, buf);
      tmpfs_release_lockedobject(to);
    }

  tmpfs_unlock_mount(fs);
  return ret;
}
#endif

/****************************************************************************
 * Name: tmpfs_stat_common
 ****************************************************************************/

static void tmpfs_stat_common(FAR struct tmpfs_object_s *to,
                              FAR struct stat *buf)
{
  size_t objsize;
  unsigned int i;

  /* Is the tmpfs object a regular file? */

  memset(buf, 0, sizeof(struct stat));
  buf->st_ino = to->to_ino;

  if (to->to_type != TMPFS_DIRECTORY)
    {
      FAR struct tmpfs_file_s *tfo =
        (FAR struct tmpfs_file_s *)to;

      buf->st_mode = (to->to_mode & 07777) | S_IFREG;
#ifdef CONFIG_FS_PERMISSION
      buf->st_uid  = to->to_uid;
      buf->st_gid  = to->to_gid;
#endif

#ifdef CONFIG_FS_LINKS
      if (to->to_type == TMPFS_SYMLINK)
        {
          buf->st_mode = (buf->st_mode & ~S_IFMT) | S_IFLNK;
        }
#endif

      /* Get the size of the object */

      objsize = tfo->tfo_size;
      buf->st_nlink = tfo->tfo_nlink;
    }
  else /* if (to->to_type == TMPFS_DIRECTORY) */
    {
      FAR struct tmpfs_directory_s *tdo =
        (FAR struct tmpfs_directory_s *)to;

      buf->st_mode = (to->to_mode & 07777) | S_IFDIR;
#ifdef CONFIG_FS_PERMISSION
      buf->st_uid  = to->to_uid;
      buf->st_gid  = to->to_gid;
#endif

      /* Get the size of the object */

      objsize = SIZEOF_TMPFS_DIRECTORY(tdo->tdo_nentries);

      /* A directory has a link from its parent, its "." and the ".." of
       * each subdirectory
       */

      buf->st_nlink = 2;
      for (i = 0; i < tdo->tdo_nentries; i++)
        {
          if (tdo->tdo_entry[i].tde_object->to_type == TMPFS_DIRECTORY)
            {
              buf->st_nlink++;
            }
        }
    }

  /* Fake the rest of the information */

  buf->st_size    = objsize;
  buf->st_blksize = CONFIG_FS_TMPFS_BLOCKSIZE;
  buf->st_blocks  = (objsize + CONFIG_FS_TMPFS_BLOCKSIZE - 1) /
                    CONFIG_FS_TMPFS_BLOCKSIZE;
  buf->st_atim    = to->to_atime;
  buf->st_mtim    = to->to_mtime;
  buf->st_ctim    = to->to_ctime;
}

/****************************************************************************
 * Name: tmpfs_stat
 ****************************************************************************/

static int tmpfs_stat(FAR struct inode *mountpt, FAR const char *relpath,
                      FAR struct stat *buf)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_object_s *to;
  int ret;

  finfo("mountpt=%p relpath=%s buf=%p\n", mountpt, relpath, buf);
  DEBUGASSERT(mountpt != NULL && relpath != NULL && buf != NULL);

  /* Get exclusive access to the file system */

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  /* Find the tmpfs object at the relpath.  If successful,
   * tmpfs_find_object() will lock the object and increment the
   * reference count on the object.
   */

  ret = tmpfs_find_object(fs, relpath, strlen(relpath), &to, NULL, false);
  if (ret < 0)
    {
      goto errout_with_fslock;
    }

  /* We found it... Return information about the file object in the stat
   * buffer.
   */

  DEBUGASSERT(to != NULL);
  tmpfs_stat_common(to, buf);

  /* Unlock the object and return success */

  tmpfs_release_lockedobject(to);
  ret = OK;

errout_with_fslock:
  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_chstat
 ****************************************************************************/

static int tmpfs_chstat(FAR struct inode *mountpt, FAR const char *relpath,
                        FAR const struct stat *buf, int flags)
{
  FAR struct tmpfs_s *fs;
  FAR struct tmpfs_object_s *to;
  int ret;

  DEBUGASSERT(mountpt != NULL && relpath != NULL && buf != NULL);

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  ret = tmpfs_find_object(fs, relpath, strlen(relpath), &to, NULL,
                           (flags & CH_STAT_NOFOLLOW) != 0);
  if (ret < 0)
    {
      goto errout_with_fslock;
    }

  ret = tmpfs_chstat_object(to, buf, flags);
  tmpfs_release_lockedobject(to);

errout_with_fslock:
  tmpfs_unlock_mount(fs);
  return ret;
}

/****************************************************************************
 * Name: tmpfs_permission
 ****************************************************************************/

#ifdef CONFIG_FS_PERMISSION
static int tmpfs_permission(FAR struct inode *mountpt,
                            FAR const char *relpath, int amode)
{
  FAR struct tmpfs_s *fs;
  int ret;

  DEBUGASSERT(mountpt != NULL && relpath != NULL);

  ret = tmpfs_lock_mount(mountpt, &fs);
  if (ret < 0)
    {
      return ret;
    }

  ret = tmpfs_check_pathperm(fs, relpath, strlen(relpath), amode);
  tmpfs_unlock_mount(fs);
  return ret;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#endif /* CONFIG_DISABLE_MOUNTPOINT */
