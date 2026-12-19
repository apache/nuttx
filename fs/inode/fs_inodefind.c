/****************************************************************************
 * fs/inode/fs_inodefind.c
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
#include <assert.h>
#include <errno.h>
#include <unistd.h>

#include <nuttx/fs/fs.h>

#include "inode/inode.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: inode_find
 *
 * Description:
 *   This is called from the open() logic to get a reference to the inode
 *   associated with a path.  This is accomplished by calling inode_search().
 *   inode_find() is a simple wrapper around inode_search().  The primary
 *   difference between inode_find() and inode_search is that inode_find()
 *   will lock the inode tree and increment the reference count on the inode.
 *
 ****************************************************************************/

int inode_find(FAR struct inode_search_s *desc, FAR struct inode **inode)
{
  int ret;

  /* Find the node matching the path.  If found, increment the count of
   * references on the node.
   */

  if (inode == NULL)
    {
      return -EINVAL;
    }

  inode_rlock();
  ret = inode_search(desc, inode);
  if (ret >= 0)
    {
      /* Found it */

      DEBUGASSERT(*inode != NULL);

      /* Increment the reference count on the inode */

      atomic_add(&(*inode)->i_crefs, 1);
    }

  inode_runlock();
  return ret;
}

/****************************************************************************
 * Name: inode_checkdir
 *
 * Description:
 *   Check a resolved path without opening the directory.
 *
 * Returned Value:
 *   Zero (OK) if the path is a directory, -ENOTDIR if it is not, or the
 *   negated errno value of the stat method of the file system.
 *
 ****************************************************************************/

int inode_checkdir(FAR struct inode *inode, FAR const char *relpath)
{
#ifndef CONFIG_DISABLE_MOUNTPOINT
  if (INODE_IS_MOUNTPT(inode))
    {
      struct stat buf;
      int ret;

      if (inode->u.i_mops == NULL || inode->u.i_mops->stat == NULL)
        {
          return -ENOSYS;
        }

      ret = inode->u.i_mops->stat(inode, relpath, &buf);
      if (ret < 0)
        {
          return ret;
        }

      return S_ISDIR(buf.st_mode) ? OK : -ENOTDIR;
    }
#else
  UNUSED(relpath);
#endif

  return INODE_IS_PSEUDODIR(inode) ? OK : -ENOTDIR;
}

/****************************************************************************
 * Name: inode_file_setup
 *
 * Description:
 *   Set up an operation that cannot take a directory.  With a trailing
 *   slash, return the lookup error or the operation's directory error.
 *
 ****************************************************************************/

int inode_file_setup(FAR struct inode_search_s *desc, FAR const char *path,
                     bool nofollow, int direrr)
{
  FAR struct inode *inode;
  int ret;

  ret = inode_search_setup(desc, path, nofollow);
  if (ret < 0 || !desc->trailing)
    {
      return ret;
    }

  desc->nofollow = false;
  ret = inode_find(desc, &inode);
  if (ret >= 0)
    {
      ret = inode_checkpathperm(inode, INODE_PATH_AMODE(desc), 0);
      if (ret >= 0)
        {
          ret = inode_checkdir(inode, desc->relpath);
        }

      inode_release(inode);
    }

  inode_search_release(desc);
  return ret < 0 ? ret : -direrr;
}
