/****************************************************************************
 * fs/vfs/fs_readlink.c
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
#include <sys/stat.h>
#include <sys/types.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/fs/fs.h>

#include "inode/inode.h"

#ifdef CONFIG_FS_LINKS

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: readlink
 *
 * Description:
 *   The readlink() function will place the contents of the symbolic link
 *   referred to by 'path' in the buffer 'buf' which has size 'bufsize'. If
 *   the number of bytes in the symbolic link is less than bufsize, the
 *   contents of the remainder of 'buf' are unspecified. If the buf argument
 *   is not large enough to contain the link content, the first bufsize bytes
 *   will be placed in buf.  If the value of bufsize is greater than
 *   {SSIZE_MAX}, the result is implementation-defined. *
 *
 * Input Parameters:
 *   path   - The full path to the symbolic link
 *   buf    - The user-provided buffer in which to return the path to the
 *            link target.
 *   bufixe - The size of 'buf'
 *
 * Returned Value:
 *   Upon successful completion, readlink() will return the count of bytes
 *   placed in the buffer. Otherwise, it will return a value of -1, leave the
 *   buffer unchanged, and set errno to indicate the error.
 *
 ****************************************************************************/

ssize_t readlink(FAR const char *path, FAR char *buf, size_t bufsize)
{
  struct inode_search_s desc;
  FAR struct inode *node;
  ssize_t nread;
  int ret;

  DEBUGASSERT(path != NULL && buf != NULL);

  /* bufsize is a caller value, fail it like Linux instead of asserting */

  if (bufsize == 0)
    {
      set_errno(EINVAL);
      return ERROR;
    }

  /* Find the inode that includes this path (without dereferencing the final)
   * symbolic link node.
   */

  ret = inode_search_setup(&desc, path, true);
  if (ret < 0)
    {
      goto errout;
    }

  ret = inode_find(&desc, &node);
  if (ret < 0)
    {
      goto errout_with_search;
    }

  DEBUGASSERT(node != NULL);

#ifndef CONFIG_DISABLE_MOUNTPOINT
  /* If the inode is a mountpoint, let the mountpoint's readlink
   * method handle the request.
   */

  if (INODE_IS_MOUNTPT(node))
    {
      if (node->u.i_mops && node->u.i_mops->readlink)
        {
          nread = node->u.i_mops->readlink(node, desc.relpath, buf,
                                           bufsize);
          if (nread < 0)
            {
              ret = nread;
              goto errout_with_inode;
            }
        }
      else
        {
          /* This file system has no symbolic links.  So if the path exists,
           * it names "a file that is not a symbolic link", and POSIX wants
           * EINVAL for this.  If it does not exist, the error is ENOENT.
           */

          struct stat st;

          ret = -EINVAL;

          if (node->u.i_mops && node->u.i_mops->stat)
            {
              int err = node->u.i_mops->stat(node, desc.relpath, &st);

              if (err < 0)
                {
                  ret = err;
                }
            }

          goto errout_with_inode;
        }
    }
  else
#endif
    {
      ret = inode_checkpathperm(node, 0, 0);
      if (ret < 0)
        {
          goto errout_with_inode;
        }

      /* An inode was found that includes this path and possibly refers to a
       * symbolic link.
       *
       * Check if the inode is a valid symbolic link.
       */

      if (!INODE_IS_SOFTLINK(node))
        {
          ret = -EINVAL;
          goto errout_with_inode;
        }

      /* readlink() does not NUL-terminate: copy at most bufsize bytes */

      nread = MIN(strlen(node->u.i_link), bufsize);
      memcpy(buf, node->u.i_link, nread);
    }

  /* Release our reference on the inode and return the length */

  inode_release(node);
  inode_search_release(&desc);
  return nread;

errout_with_inode:
  inode_release(node);

errout_with_search:
  inode_search_release(&desc);

errout:
  set_errno(-ret);
  return ERROR;
}

#endif /* CONFIG_FS_LINKS */
