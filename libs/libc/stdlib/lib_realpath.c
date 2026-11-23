/****************************************************************************
 * libs/libc/stdlib/lib_realpath.c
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

#include <sys/stat.h>

#include <errno.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "libc.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lib_realpath
 *
 * Description:
 *   Put the canonical absolute path of 'path' in 'resolved'.
 *
 * Input Parameters:
 *   path      - The path to resolve.
 *   resolved  - The buffer for the result, PATH_MAX bytes.
 *   notfollow - If true, only remove ".", ".." and extra slashes and do
 *               not follow symbolic links.
 *
 * Returned Value:
 *   OK on success, or a negated errno value on failure.  lib_realpath()
 *   does not set errno, but the getcwd(), lstat() and readlink() calls
 *   that it makes can.
 *
 ****************************************************************************/

int lib_realpath(FAR const char *path, FAR char *resolved, bool notfollow)
{
#ifdef CONFIG_FS_LINKS
  FAR char *wbuf[2] =
    {
    };

  int nlnk = 0;
  int idx = 0;
  ssize_t n;
#endif
  FAR const char *q;
  FAR char *p;
  struct stat sb;
  size_t len;
  int ret = OK;

  if (path == NULL || resolved == NULL)
    {
      return -EINVAL;
    }

  if (*path == '\0')
    {
      return -ENOENT;
    }

  /* Build real path one by one with paying an attention to .,
   * .. and symbolic link.
   */

  /* `p' is where we'll put a new component with prepending
   * a delimiter.
   */

  p = resolved;

  /* If relative path, start from current working directory. */

  if (*path != '/')
    {
      if (getcwd(resolved, PATH_MAX) == NULL)
        {
          return -get_errno();
        }

      len = strlen(resolved);
      if (len > 1)
        {
          p += len;
        }
    }

loop:

  /* Skip any slash. */

  while (*path == '/')
    {
      path++;
    }

  if (*path == '\0')
    {
      if (p == resolved)
        {
          *p++ = '/';
        }

      *p = '\0';
      goto out;
    }

  /* Find the end of this component. */

  q = path;
  do
    {
      q++;
    }
  while (*q != '/' && *q != '\0');

  /* Test . or .. */

  if (path[0] == '.')
    {
      if (q - path == 1)
        {
          path = q;
          goto loop;
        }

      if (path[1] == '.' && q - path == 2)
        {
          /* Trim the last component. */

          if (p != resolved)
            {
              while (*--p != '/')
                {
                  continue;
                }
            }

          path = q;
          goto loop;
        }
    }

  /* Append this component. */

  if (p - resolved + 1 + q - path + 1 > PATH_MAX)
    {
      ret = -ENAMETOOLONG;
      goto out;
    }

  p[0] = '/';
  memcpy(&p[1], path, q - path);
  p[1 + q - path] = '\0';

  if (notfollow)
    {
      p += 1 + q - path;
      path = q;
      goto loop;
    }

  /* If this component is a symlink, toss it and prepend link
   * target to unresolved path.
   */

  if (lstat(resolved, &sb) < 0)
    {
      ret = -get_errno();
      goto out;
    }

#ifdef CONFIG_FS_LINKS
  if (S_ISLNK(sb.st_mode))
    {
      if (nlnk++ >= SYMLOOP_MAX)
        {
          ret = -ELOOP;
          goto out;
        }

      if (wbuf[0] == NULL)
        {
          wbuf[0] = lib_calloc(2, PATH_MAX);
          if (wbuf[0] == NULL)
            {
              ret = -ENOMEM;
              goto out;
            }

          wbuf[1] = wbuf[0] + PATH_MAX;
        }

      n = readlink(resolved, wbuf[idx], PATH_MAX - 1);
      if (n <= 0)
        {
          ret = n < 0 ? -get_errno() : -ENOENT;
          goto out;
        }

      /* Append unresolved path to link target and switch to it. */

      if (n + (len = strlen(q)) + 1 > PATH_MAX)
        {
          ret = -ENAMETOOLONG;
          goto out;
        }

      memcpy(&wbuf[idx][n], q, len + 1);
      path = wbuf[idx];
      idx ^= 1;

      /* If absolute symlink, start from root. */

      if (*path == '/')
        {
          p = resolved;
        }

      goto loop;
    }
#endif

  if (*q == '/' && !S_ISDIR(sb.st_mode))
    {
      ret = -ENOTDIR;
      goto out;
    }

  /* Advance both resolved and unresolved path. */

  p += 1 + q - path;
  path = q;
  goto loop;

out:
#ifdef CONFIG_FS_LINKS
  if (wbuf[0] != NULL)
    {
      lib_free(wbuf[0]);
    }
#endif

  return ret;
}

FAR char *realpath(FAR const char *path, FAR char *resolved)
{
  FAR char *alloc = NULL;
  int ret;

  if (resolved == NULL)
    {
      alloc = resolved = lib_malloc(PATH_MAX);
      if (resolved == NULL)
        {
          set_errno(ENOMEM);
          return NULL;
        }
    }

  ret = lib_realpath(path, resolved, false);
  if (ret < 0)
    {
      lib_free(alloc);
      set_errno(-ret);
      return NULL;
    }

  return resolved;
}
