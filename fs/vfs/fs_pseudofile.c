/****************************************************************************
 * fs/vfs/fs_pseudofile.c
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
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <limits.h>
#include <fcntl.h>
#include <sys/param.h>
#include <sys/mman.h>

#include <nuttx/kmalloc.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>

#include "inode/inode.h"
#include "fs_heap.h"
#include "vfs.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct fs_pseudofile_s
{
  mutex_t lock;
  uint8_t crefs;
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  bool unlinked;
#endif
  FAR char *content;
};

/****************************************************************************
 * Private Functions Prototypes
 ****************************************************************************/

static int     pseudofile_open(FAR struct file *filep);
static int     pseudofile_close(FAR struct file *filep);
#ifndef CONFIG_PSEUDOFS_FILE_READONLY
static ssize_t pseudofile_write(FAR struct file *filep,
                                FAR const char *buffer, size_t buflen);
#endif
static ssize_t pseudofile_read(FAR struct file *filep, FAR char *buffer,
                               size_t buflen);
static off_t   pseudofile_seek(FAR struct file *filep, off_t offset,
                               int whence);
#ifdef CONFIG_FS_FILEMAP
static int     pseudofile_mmap(FAR struct file *filep,
                               FAR struct mm_map_entry_s *map);
static int     pseudofile_munmap(FAR struct task_group_s *group,
                                 FAR struct mm_map_entry_s *map,
                                 FAR void *start,
                                 size_t length);
#endif
#ifndef CONFIG_PSEUDOFS_FILE_READONLY
static int     pseudofile_truncate(FAR struct file *filep, off_t length);
#endif
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int     pseudofile_unlink(FAR struct inode *inode);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_pseudofile_ops =
{
  pseudofile_open,     /* open */
  pseudofile_close,    /* close */
  pseudofile_read,     /* read */
#ifdef CONFIG_PSEUDOFS_FILE_READONLY
  NULL,                /* write */
#else
  pseudofile_write,    /* write */
#endif
  pseudofile_seek,     /* seek */
  NULL,                /* ioctl */
#ifdef CONFIG_PSEUDOFS_FILE_READONLY
  NULL,                /* truncate */
#else
  pseudofile_truncate, /* truncate */
#endif
  NULL,                /* poll */
  NULL,                /* readv */
  NULL,                /* writev */
#ifdef CONFIG_FS_FILEMAP
  pseudofile_mmap,     /* mmap */
#endif
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  pseudofile_unlink,   /* unlink */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int pseudofile_open(FAR struct file *filep)
{
  FAR struct inode *node = filep->f_inode;
  FAR struct fs_pseudofile_s *pf = node->i_private;
  int ret;

#ifdef CONFIG_PSEUDOFS_FILE_READONLY
  if ((filep->f_oflags & O_ACCMODE) != O_RDONLY)
    {
      return -EACCES;
    }
#endif

  ret = nxmutex_lock(&pf->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (pf->crefs >= 255)
    {
      ret = -EMFILE;
    }
  else
    {
      pf->crefs += 1;
      ret = OK;
    }

#ifdef CONFIG_PSEUDOFS_ATTRIBUTES
  node->i_atime.tv_sec = time(NULL);
#endif
  nxmutex_unlock(&pf->lock);
  return ret;
}

static void pseudofile_remove(FAR struct fs_pseudofile_s *pf)
{
  nxmutex_unlock(&pf->lock);
  nxmutex_destroy(&pf->lock);
  fs_large_free(pf->content);
  fs_heap_free(pf);
}

static int pseudofile_close(FAR struct file *filep)
{
  FAR struct inode *node = filep->f_inode;
  FAR struct fs_pseudofile_s *pf = node->i_private;
  int ret;

  ret = nxmutex_lock(&pf->lock);
  if (ret < 0)
    {
      return ret;
    }

  pf->crefs--;
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  if (pf->crefs <= 0 && pf->unlinked)
#else
  if (pf->crefs <= 0)
#endif
    {
      pseudofile_remove(pf);
      return OK;
    }

  nxmutex_unlock(&pf->lock);
  return OK;
}

/* Grow allocation by doubling until it covers the requested size. */

#ifndef CONFIG_PSEUDOFS_FILE_READONLY
static size_t pseudofile_buffersize(FAR struct fs_pseudofile_s *pf,
                                    size_t size)
{
  size_t alloc = 0;

  if (pf->content != NULL)
    {
      alloc = fs_large_malloc_size(pf->content);
    }

  if (alloc == 0)
    {
      alloc = 1;
    }

  while (alloc < size)
    {
      if (alloc > (SIZE_MAX >> 1))
        {
          return size;
        }

      alloc <<= 1;
    }

  return alloc;
}

static int pseudofile_expand(FAR struct inode *node,
                             size_t size)
{
  FAR struct fs_pseudofile_s *pf = node->i_private;
  FAR void *tmp;
  size_t oldsize = (size_t)node->i_size;

  if (pf->content != NULL && fs_large_malloc_size(pf->content) >= size)
    {
      if (size > oldsize)
        {
          memset(pf->content + oldsize, 0, size - oldsize);
        }

      node->i_size = size;
      return 0;
    }

  tmp = fs_large_realloc(pf->content, pseudofile_buffersize(pf, size));
  if (tmp == NULL)
    {
      return -ENOMEM;
    }

  pf->content = tmp;

  if (size > oldsize)
    {
      memset(pf->content + oldsize, 0, size - oldsize);
    }

  node->i_size = size;
  return 0;
}
#endif

#ifndef CONFIG_PSEUDOFS_FILE_READONLY
static ssize_t pseudofile_write(FAR struct file *filep,
                                FAR const char *buffer, size_t buflen)
{
  FAR struct inode *node = filep->f_inode;
  FAR struct fs_pseudofile_s *pf = node->i_private;
  uintmax_t limit;
  off_t pos;
  int ret;

  ret = nxmutex_lock(&pf->lock);
  if (ret < 0)
    {
      return ret;
    }

  limit = MIN((uintmax_t)NX_OFF_MAX, SIZE_MAX);
  pos = (filep->f_oflags & O_APPEND) ? node->i_size : filep->f_pos;
  if ((uintmax_t)pos > limit || buflen > limit - (uintmax_t)pos)
    {
      nxmutex_unlock(&pf->lock);
      return -EFBIG;
    }

  if (pos + (off_t)buflen > node->i_size)
    {
      ret = pseudofile_expand(node, (size_t)pos + buflen);
      if (ret < 0)
        {
          nxmutex_unlock(&pf->lock);
          return ret;
        }
    }

  memcpy(pf->content + pos, buffer, buflen);
  filep->f_pos = pos + (off_t)buflen;
#ifdef CONFIG_PSEUDOFS_ATTRIBUTES
  node->i_mtime.tv_sec = time(NULL);
#endif

  nxmutex_unlock(&pf->lock);
  return buflen;
}
#endif

static ssize_t pseudofile_read(FAR struct file *filep, FAR char *buffer,
                               size_t buflen)
{
  FAR struct inode *node = filep->f_inode;
  FAR struct fs_pseudofile_s *pf = node->i_private;
  int ret;

  ret = nxmutex_lock(&pf->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (buffer == NULL || node->i_size < filep->f_pos)
    {
      nxmutex_unlock(&pf->lock);
      return -EINVAL;
    }

  buflen = MIN((size_t)(node->i_size - filep->f_pos), buflen);
  memcpy(buffer, pf->content + filep->f_pos, buflen);
  filep->f_pos += buflen;

#ifdef CONFIG_PSEUDOFS_ATTRIBUTES
  node->i_atime.tv_sec = time(NULL);
#endif
  nxmutex_unlock(&pf->lock);

  return buflen;
}

static off_t pseudofile_seek(FAR struct file *filep, off_t offset,
                             int whence)
{
  FAR struct inode *node = filep->f_inode;
  FAR struct fs_pseudofile_s *pf = node->i_private;
  off_t base;
  int ret;

  ret = nxmutex_lock(&pf->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Map the offset according to the whence option */

  switch (whence)
    {
      case SEEK_SET:
        base = 0;
        break;

      case SEEK_CUR:
        base = filep->f_pos;
        break;

      case SEEK_END:
        base = node->i_size;
        break;

      default:
        nxmutex_unlock(&pf->lock);
        return -EINVAL;
    }

  if (offset > NX_OFF_MAX - base)
    {
      nxmutex_unlock(&pf->lock);
      return -EOVERFLOW;
    }

  offset += base;
  if (offset < 0)
    {
      nxmutex_unlock(&pf->lock);
      return -EINVAL;
    }

  filep->f_pos = offset;
#ifdef CONFIG_PSEUDOFS_ATTRIBUTES
  node->i_atime.tv_sec = time(NULL);
#endif
  nxmutex_unlock(&pf->lock);
  return offset;
}

#ifdef CONFIG_FS_FILEMAP
static int pseudofile_mmap(FAR struct file *filep,
                           FAR struct mm_map_entry_s *map)
{
  FAR struct inode *node = filep->f_inode;
  FAR struct fs_pseudofile_s *pf = node->i_private;
  int ret = -EINVAL;

#ifdef CONFIG_PSEUDOFS_FILE_READONLY
  if ((map->prot & PROT_WRITE) != 0)
    {
      return -EACCES;
    }
#endif

  /* Keep the inode when mmapped, increase refcount */

  inode_addref(node);
  if (map->offset >= 0 && map->offset < node->i_size &&
      map->length != 0 &&
      map->length <= (uintmax_t)(node->i_size - map->offset))
    {
      map->vaddr = pf->content + map->offset;
      map->munmap = pseudofile_munmap;
      map->priv.p = (FAR void *)node;
      ret = mm_map_add(get_current_mm(), map);
    }

  if (ret < 0)
    {
      inode_release(node);
    }

  return ret;
}

static int pseudofile_munmap(FAR struct task_group_s *group,
                             FAR struct mm_map_entry_s *map,
                             FAR void *start,
                             size_t length)
{
  FAR struct inode *inode = (FAR struct inode *)map->priv.p;
  int ret = OK;

  /* If the file has been unlinked previously, delete the contents.
   * The inode is released after this call, hence checking if i_crefs <= 1.
   */

  if (inode->i_parent == NULL &&
      atomic_read(&inode->i_crefs) <= 1)
    {
      /* Delete the inode metadata */

      if (inode->i_private)
        {
          fs_heap_free(inode->i_private);
        }

      inode->i_private = NULL;
      ret = OK;
    }

  /* Unkeep the inode when unmapped, decrease refcount */

  if (ret == OK)
    {
      inode_release(inode);

      /* Remove the mapping. */

      ret = mm_map_remove(get_group_mm(group), map);
    }

  return ret;
}
#endif

#ifndef CONFIG_PSEUDOFS_FILE_READONLY
static int pseudofile_truncate(FAR struct file *filep, off_t length)
{
  FAR struct inode *node = filep->f_inode;
  FAR struct fs_pseudofile_s *pf = node->i_private;
  int ret;

  ret = nxmutex_lock(&pf->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (length < 0)
    {
      ret = -EINVAL;
      goto out;
    }

  if ((uintmax_t)length > SIZE_MAX)
    {
      ret = -EFBIG;
      goto out;
    }

  if (length < node->i_size)
    {
      FAR void *tmp;

      tmp = fs_large_realloc(pf->content, length);
      if (tmp == NULL)
        {
          ret = -ENOMEM;
          goto out;
        }

      pf->content = tmp;
      node->i_size = length;
    }
  else
    {
      ret = pseudofile_expand(node, length);
      if (ret < 0)
        {
          goto out;
        }
    }

#ifdef CONFIG_PSEUDOFS_ATTRIBUTES
  node->i_mtime.tv_sec = time(NULL);
#endif

out:
  nxmutex_unlock(&pf->lock);
  return ret;
}
#endif

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int pseudofile_unlink(FAR struct inode *node)
{
  FAR struct fs_pseudofile_s *pf = node->i_private;
  int ret;

  ret = nxmutex_lock(&pf->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (pf->crefs <= 0)
    {
      pseudofile_remove(pf);
      return OK;
    }

  pf->unlinked = true;
  nxmutex_unlock(&pf->lock);
  return OK;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pseudofile_create
 *
 * Description:
 *   Create the pseudo-file with specified path and mode, and alloc inode
 *   of this pseudo-file.
 *
 ****************************************************************************/

int pseudofile_create(FAR struct inode **node, FAR const char *path,
                      mode_t mode)
{
  FAR struct fs_pseudofile_s *pf;
  int ret;

  if (node == NULL || path == NULL)
    {
      return -EINVAL;
    }

  pf = fs_heap_zalloc(sizeof(struct fs_pseudofile_s));
  if (pf == NULL)
    {
      return -ENOMEM;
    }

  nxmutex_init(&pf->lock);

  inode_lock();
  ret = inode_reserve(path, mode, node);
  if (ret < 0)
    {
      goto reserve_err;
    }

  (*node)->i_flags = 1;
  (*node)->u.i_ops = &g_pseudofile_ops;
  (*node)->i_private = pf;

  atomic_add(&(*node)->i_crefs, 1);

  inode_unlock();
#ifdef CONFIG_FS_NOTIFY
  notify_create(path);
#endif
  return 0;

reserve_err:
  inode_unlock();
  nxmutex_destroy(&pf->lock);
  fs_heap_free(pf);
  return ret;
}

/****************************************************************************
 * Name: inode_is_pseudofile
 *
 * Description:
 *    Check inode whether is a pseudo file.
 *
 ****************************************************************************/

bool inode_is_pseudofile(FAR struct inode *inode)
{
  return inode != NULL && inode->u.i_ops == &g_pseudofile_ops;
}
