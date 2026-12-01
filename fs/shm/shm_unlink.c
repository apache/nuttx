/****************************************************************************
 * fs/shm/shm_unlink.c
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

#include <stdio.h>
#include <nuttx/fs/fs.h>
#include <assert.h>
#include <errno.h>

#include "inode/inode.h"
#include "vfs/vfs.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int file_shm_unlink(FAR const char *name)
{
  FAR struct inode *inode;
  struct inode_search_s desc;
  char fullpath[sizeof(CONFIG_FS_SHMFS_VFS_PATH) + CONFIG_NAME_MAX + 2];
  int ret;

  /* Make sure that a non-NULL name is supplied */

  if (!name)
    {
      return -ENOENT;
    }

  /* Remove any number of leading '/' */

  while (*name == '/')
    {
      name++;
    }

  /* Empty name supplied? */

  if (*name == '\0')
    {
      return -ENOENT;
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
  if (ret < 0)
    {
      /* There is no inode that includes in this path */

      goto errout_with_lock;
    }

  /* Get the search results */

  /* Verify that what we found is, indeed, an shm inode */

  if (!INODE_IS_SHM(inode))
    {
      ret = -ENOENT;
      goto errout_with_inode;
    }

  /* Remove the old inode from the tree. If we hold a reference count
   * on the inode, it will not be deleted now. This will put reference of
   * inode.
   */

  ret = inode_remove(fullpath);

  /* inode_remove() should always fail with -EBUSY because we have a
   * reference on the inode.  -EBUSY means that the inode was, indeed,
   * unlinked but it could not be freed because there are references.
   */

  if (ret == -EBUSY)
    {
      ret = OK;
    }

  DEBUGASSERT(ret == OK);

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  /* Notify the shmfs driver when the object has no name left: the name
   * was the original name or the last hard link.
   */

  if (inode->i_parent == NULL && !INODE_HAS_LINKS(inode) &&
      inode->u.i_ops->unlink)
    {
      inode->u.i_ops->unlink(inode);
    }
#endif

errout_with_inode:
  inode_release(inode);
errout_with_lock:
  inode_unlock();
  inode_search_release(&desc);
#ifdef CONFIG_FS_NOTIFY
  if (ret >= 0)
    {
      notify_unlink(fullpath);
    }
#endif

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int shm_unlink(FAR const char *name)
{
  int ret = file_shm_unlink(name);

  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return ret;
}
