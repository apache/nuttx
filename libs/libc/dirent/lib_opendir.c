/****************************************************************************
 * libs/libc/dirent/lib_opendir.c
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
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>

#ifdef CONFIG_FDSAN
#  include <android/fdsan.h>
#endif

#include <string.h>

#include "libc.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: opendir_checkparents
 *
 * Description:
 *   The VFS folds ".." before lookup.  Check the directory it would
 *   discard so a missing component or a regular file cannot be skipped.
 *
 ****************************************************************************/

static int opendir_checkparents(FAR const char *path)
{
  FAR const char *p = path;
  FAR char *prefix = NULL;
  struct stat st;
  int ret = 0;

  while ((p = strstr(p, "/..")) != NULL)
    {
      size_t len = p - path;

      p += 3;
      if (len == 0 || (*p != '/' && *p != '\0'))
        {
          continue;
        }

      if (prefix == NULL)
        {
          prefix = lib_malloc(strlen(path) + 1);
          if (prefix == NULL)
            {
              return -ENOMEM;
            }
        }

      memcpy(prefix, path, len);
      prefix[len] = '\0';
      if (stat(prefix, &st) < 0)
        {
          ret = -get_errno();
          break;
        }

      if (!S_ISDIR(st.st_mode))
        {
          ret = -ENOTDIR;
          break;
        }
    }

  lib_free(prefix);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: opendir
 *
 * Description:
 *   The  opendir() function opens a directory stream corresponding to the
 *   directory name, and returns a pointer to the directory stream. The
 *   stream is positioned at the first entry in the directory.
 *
 * Input Parameters:
 *   path -- the directory to open
 *
 * Returned Value:
 *   The opendir() function returns a pointer to the directory stream.  On
 *   error, NULL is returned, and errno is set appropriately.
 *
 *   EACCES  - Permission denied.
 *   EMFILE  - Too many file descriptors in use by process.
 *   ENFILE  - Too many files are currently open in the
 *             system.
 *   ENOENT  - Directory does not exist, or name is an empty
 *             string.
 *   ENOMEM  - Insufficient memory to complete the operation.
 *   ENOTDIR - 'path' is not a directory.
 *
 ****************************************************************************/

FAR DIR *opendir(FAR const char *path)
{
  FAR DIR *dir;
  int fd;

  if (path != NULL)
    {
      int ret = opendir_checkparents(path);

      if (ret < 0)
        {
          set_errno(-ret);
          return NULL;
        }
    }

  dir = lib_malloc(sizeof(*dir));
  if (dir == NULL)
    {
      set_errno(ENOMEM);
      return NULL;
    }

  fd = open(path, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (fd < 0)
    {
      lib_free(dir);
      return NULL;
    }

  dir->fd = fd;

#ifdef CONFIG_FDSAN
  android_fdsan_exchange_owner_tag(fd, 0,
    android_fdsan_create_owner_tag(ANDROID_FDSAN_OWNER_TYPE_DIR,
                                       (uintptr_t)dir));
#endif

  return dir;
}
