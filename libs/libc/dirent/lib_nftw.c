/****************************************************************************
 * libs/libc/dirent/lib_nftw.c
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

#include <ftw.h>
#include <dirent.h>
#include <sys/stat.h>
#include <errno.h>
#include <unistd.h>
#include <string.h>
#include <limits.h>

#include <nuttx/lib/lib.h>

#include "libc.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int
call_nftw(FAR char *path, size_t off, nftw_cb_t fn, int flags, int base,
          int level, FAR const struct stat *buf, int info)
{
  struct FTW ftw =
  {
    base - off, level
  };

  int r;

  if (flags & FTW_CHDIR)
    {
      /* The directory of the object.  The path is absolute: see nftw() */

      if (base > 1)
        {
          path[base - 1] = '\0';
          r = chdir(path);
          path[base - 1] = '/';
        }
      else
        {
          r = chdir("/");
        }

      if (r < 0)
        {
          return r;
        }
    }

  return fn(path + off, buf, info, &ftw);
}

static int
do_nftw(FAR char *path, size_t off, nftw_cb_t fn, int fdlimit, int flags,
        int level, FAR dev_t *root_dev)
{
  FAR DIR *dir = NULL;
  struct stat buf;
  size_t base;
  size_t j;
  int info;
  int r;

  j = strlen(path);
  while (j > 1 && path[j - 1] == '/')
    {
      path[--j] = '\0';
    }

  base = j > 0 ? j - 1 : 0;
  while (base > 0 && path[base - 1] != '/')
    {
      --base;
    }

  r = (flags & FTW_PHYS) != 0 ? lstat(path, &buf) : stat(path, &buf);
  if (r < 0)
    {
      if (!(flags & FTW_PHYS) &&
          get_errno() == ENOENT && !lstat(path, &buf))
        {
          info = FTW_SLN;
        }
      else if (get_errno() == EACCES)
        {
          info = FTW_NS;
        }
      else
        {
          return -1;
        }
    }
  else
    {
      if (level == 0)
        {
          *root_dev = buf.st_dev;
        }
      else if ((flags & FTW_MOUNT) != 0 && buf.st_dev != *root_dev)
        {
          return 0;
        }

      if (S_ISDIR(buf.st_mode))
        {
          if (flags & FTW_DEPTH)
            {
              info = FTW_DP;
            }
          else
            {
              info = FTW_D;
            }
        }
      else if (S_ISLNK(buf.st_mode))
        {
          if (flags & FTW_PHYS)
            {
              info = FTW_SL;
            }
          else
            {
              info = FTW_SLN;
            }
        }
      else
        {
          info = FTW_F;
        }
    }

  if (info == FTW_D || info == FTW_DP)
    {
      dir = opendir(path);
      if (dir == NULL)
        {
          if (get_errno() == EACCES)
            {
              info = FTW_DNR;
            }
          else
            {
              return -1;
            }
        }
    }

  if (!(flags & FTW_DEPTH))
    {
      r = call_nftw(path, off, fn, flags, base, level, &buf, info);
      if (r != 0)
        {
          if (dir != NULL)
            {
              closedir(dir);
            }

          return r;
        }
    }

  if (dir != NULL)
    {
      FAR struct dirent *de;
      size_t l = j;
      int saved_errno;

      if (path[j - 1] != '/')
        {
          path[j++] = '/';
        }

      for (; ; )
        {
          saved_errno = get_errno();
          set_errno(0);
          de = readdir(dir);
          if (de == NULL)
            {
              if (get_errno() != 0)
                {
                  path[l] = '\0';
                  closedir(dir);
                  return -1;
                }

              set_errno(saved_errno);
              break;
            }

          set_errno(saved_errno);
          if (de->d_name[0] == '.' && (!de->d_name[1] ||
              (de->d_name[1] == '.' && !de->d_name[2])))
            {
              continue;
            }

          if (strlcpy(path + j, de->d_name, PATH_MAX + 1 - j) >=
              PATH_MAX + 1 - j)
            {
              path[l] = '\0';
              set_errno(ENAMETOOLONG);
              closedir(dir);
              return -1;
            }

          if (fdlimit <= 1)
            {
              off_t pos = telldir(dir);

              closedir(dir);
              r = do_nftw(path, off, fn, 1, flags, level + 1, root_dev);
              if (r != 0)
                {
                  path[l] = '\0';
                  return r;
                }

              path[l] = '\0';
              dir = opendir(path);
              if (dir == NULL)
                {
                  return -1;
                }

              if (pos >= 0)
                {
                  seekdir(dir, pos);
                }

              if (path[l - 1] != '/')
                {
                  path[l] = '/';
                }
            }
          else
            {
              r = do_nftw(path, off, fn, fdlimit - 1, flags, level + 1,
                          root_dev);
              if (r != 0)
                {
                  path[l] = '\0';
                  closedir(dir);
                  return r;
                }
            }
        }

      path[l] = '\0';
      closedir(dir);
    }

  if (flags & FTW_DEPTH)
    {
      r = call_nftw(path, off, fn, flags, base, level, &buf, info);
      if (r != 0)
        {
          return r;
        }
    }

  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int nftw(FAR const char *path, nftw_cb_t fn, int fdlimit, int flags)
{
  char pathbuf[PATH_MAX + 1];
  FAR char *cwd = NULL;
  dev_t root_dev = 0;
  size_t off = 0;
  int r;

  if (path == NULL || fn == NULL ||
      (flags & ~(FTW_PHYS | FTW_MOUNT | FTW_DEPTH | FTW_CHDIR)) != 0)
    {
      set_errno(EINVAL);
      return -1;
    }

  if (path[0] == '\0')
    {
      set_errno(ENOENT);
      return -1;
    }

  if (fdlimit <= 0)
    {
      fdlimit = 1;
    }

  if (flags & FTW_CHDIR)
    {
      /* The walk changes the current directory and goes back to it at the
       * end.  A relative path gets the current directory in front of it.
       */

      cwd = lib_get_tempbuffer(PATH_MAX);
      if (cwd == NULL)
        {
          set_errno(ENOMEM);
          return -1;
        }

      if (getcwd(cwd, PATH_MAX) == NULL)
        {
          lib_put_tempbuffer(cwd);
          return -1;
        }

      if (path[0] != '/')
        {
          off = strlcpy(pathbuf, cwd, sizeof(pathbuf));
          if (off >= sizeof(pathbuf) - 1)
            {
              lib_put_tempbuffer(cwd);
              set_errno(ENAMETOOLONG);
              return -1;
            }

          if (off > 1)
            {
              pathbuf[off++] = '/';
            }
        }
    }

  if (strlcpy(pathbuf + off, path, sizeof(pathbuf) - off) >=
      sizeof(pathbuf) - off)
    {
      set_errno(ENAMETOOLONG);
      r = -1;
    }
  else
    {
      r = do_nftw(pathbuf, off, fn, fdlimit, flags, 0, &root_dev);
    }

  if (cwd != NULL)
    {
      if (chdir(cwd) < 0 && r == 0)
        {
          r = -1;
        }

      lib_put_tempbuffer(cwd);
    }

  return r;
}
