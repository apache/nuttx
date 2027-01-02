/****************************************************************************
 * fs/shm/shm_open.c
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
#include <nuttx/fs/fs.h>

#include <stdio.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/stat.h>
#include <sys/mman.h>

#include "inode/inode.h"
#include "vfs/vfs.h"
#include "shm/shmfs.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int file_shm_open(FAR struct file *shm, FAR const char *name,
                         int oflags, mode_t mode, FAR int *created)
{
  FAR struct shmfs_object_s *object;
  FAR struct inode *inode;
  struct inode_search_s desc;
  char fullpath[sizeof(CONFIG_FS_SHMFS_VFS_PATH) + CONFIG_NAME_MAX + 2];
  int ret;

  /* Make sure that a non-NULL name is supplied */

  if (!shm || !name)
    {
      return -EINVAL;
    }

#ifdef CONFIG_FS_SHMFS_NAME_INITIAL_SLASH
  /* POSIX.1-2001 requires the shm object name to begin with a '/' */

  if (name[0] != '/')
    {
      return -EINVAL;
    }
#endif

  /* Remove any number of leading '/' */

  while (*name == '/')
    {
      name++;
    }

  /* Empty name supplied? */

  if (*name == '\0')
    {
      return -EINVAL;
    }

  /* Name too long? */

  if (strnlen(name, CONFIG_NAME_MAX + 1) > CONFIG_NAME_MAX)
    {
      return -ENAMETOOLONG;
    }

  /* Get the full path to the shm object */

  snprintf(fullpath, sizeof(fullpath),
           CONFIG_FS_SHMFS_VFS_PATH "/%s", name);

  /* Get the inode for this shm object */

  ret = inode_search_setup(&desc, fullpath, false);
  if (ret < 0)
    {
      return ret;
    }

  inode_lock();
  ret = inode_find(&desc, &inode);
  if (ret >= 0)
    {
      /* Something exists at this path.  Get the search results */

      /* Verify that the inode is an shm object */

      if (!INODE_IS_SHM(inode))
        {
          ret = -EINVAL;
          inode_release(inode);
          goto errout_with_lock;
        }

      /* It exists and is an shm object.  Check if the caller wanted to
       * create a new object with this name.
       */

      if ((oflags & (O_CREAT | O_EXCL)) == (O_CREAT | O_EXCL))
        {
          ret = -EEXIST;
          inode_release(inode);
          goto errout_with_lock;
        }

#ifdef CONFIG_FS_PERMISSION
      ret = inode_checkopenperm(inode, oflags);
      if (ret < 0)
        {
          inode_release(inode);
          goto errout_with_lock;
        }
#endif

      /* If the shared memory object already exists, truncate it to
       * zero bytes.
       */

      if ((oflags & O_TRUNC) == O_TRUNC && inode->i_private != NULL)
        {
          object = inode->i_private;
          nxmutex_lock(&object->lock);

          /* A mapping points into the backing store, so keep it */

          if (atomic_read(&object->nmaps) > 0)
            {
              nxmutex_unlock(&object->lock);
              ret = -EBUSY;
              inode_release(inode);
              goto errout_with_lock;
            }

          shmfs_free_buffer(object);
          nxmutex_unlock(&object->lock);
          inode->i_size = 0;
        }

      *created = 0;
    }
  else
    {
      /* The shm does not exist. Were we asked to create it? */

      if ((oflags & O_CREAT) == 0)
        {
          /* The shm does not exist and O_CREAT is not set */

          ret = -ENOENT;
          goto errout_with_lock;
        }

      /* The object lives from shm_open() until the last reference after
       * unlink, so the file operations always find it.  ftruncate()
       * allocates its backing store.
       */

      object = shmfs_alloc_object(0);
      if (object == NULL)
        {
          ret = -ENOMEM;
          goto errout_with_lock;
        }

      /* Create an inode in the pseudo-filesystem at this path */

      ret = inode_reserve_path(fullpath, mode & ~getumask(), &inode);
      if (ret < 0)
        {
          shmfs_free_object(object);
          goto errout_with_lock;
        }

      INODE_SET_SHM(inode);
      inode->u.i_ops = &g_shmfs_operations;
      inode->i_private = object;
      inode_addref(inode);
      *created = 1;
    }

  /* Associate the inode with a file structure */

  shm->f_oflags = oflags | O_NOFOLLOW;
  shm->f_inode = inode;

errout_with_lock:
  inode_unlock();
  inode_search_release(&desc);
#ifdef CONFIG_FS_NOTIFY
  if (ret >= 0)
    {
      notify_open(fullpath, oflags);
    }
#endif

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int shm_open(FAR const char *name, int oflag, mode_t mode)
{
  FAR struct file *shm;
  int created = 0;
  int ret;
  int fd;

  shm = file_allocate();
  if (shm == NULL)
    {
      set_errno(ENOMEM);
      return ERROR;
    }

  ret = file_shm_open(shm, name, oflag, mode, &created);
  if (ret < 0)
    {
      file_deallocate(shm);
      set_errno(-ret);
      return ERROR;
    }

  fd = file_dup(shm, 0, oflag | O_CLOEXEC);
  if (fd < 0)
    {
      /* If this call created the object, remove its name so that a
       * failed shm_open() with O_CREAT does not leave it behind.
       */

      if (created)
        {
          shm_unlink(name);
        }

      file_close(shm);
      file_deallocate(shm);
      set_errno(-fd);
      return ERROR;
    }

  return fd;
}
