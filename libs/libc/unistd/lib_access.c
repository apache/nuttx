/****************************************************************************
 * libs/libc/unistd/lib_access.c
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
#include <limits.h>
#include <stdbool.h>
#include <sys/stat.h>
#include <unistd.h>

#include "libc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Private Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Private Data
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: access_perm
 *
 * Description:
 *   Verify that the caller has the permissions requested in amode for the
 *   file described by s.  When eaccess is true, effective user/group IDs
 *   are used; otherwise real user/group IDs are used.
 *
 ****************************************************************************/

static bool access_perm(FAR const struct stat *s, int amode, bool eaccess)
{
  mode_t rbits = S_IRUSR;
  mode_t wbits = S_IWUSR;
  mode_t xbits = S_IXUSR | S_IXGRP | S_IXOTH;
#ifdef CONFIG_SCHED_USER_IDENTITY
  uid_t uid = eaccess ? geteuid() : getuid();
  gid_t gid = eaccess ? getegid() : getgid();

  if (uid == 0)
    {
      /* Root always has read/write access, and has execute access on any
       * directory or any file with at least one execute bit set.
       */

      if ((amode & X_OK) != 0 && !S_ISDIR(s->st_mode) &&
          (s->st_mode & xbits) == 0)
        {
          return false;
        }

      return true;
    }

  if (s->st_uid == uid)
    {
      rbits = S_IRUSR;
      wbits = S_IWUSR;
      xbits = S_IXUSR;
    }
  else if (s->st_gid == gid)
    {
      rbits = S_IRGRP;
      wbits = S_IWGRP;
      xbits = S_IXGRP;
    }
  else
    {
      rbits = S_IROTH;
      wbits = S_IWOTH;
      xbits = S_IXOTH;
#  if NGROUPS_MAX > 0
      gid_t groups[NGROUPS_MAX];
      int ngroups;
      int i;

      ngroups = getgroups(NGROUPS_MAX, groups);
      for (i = 0; i < ngroups; i++)
        {
          if (groups[i] == s->st_gid)
            {
              rbits = S_IRGRP;
              wbits = S_IWGRP;
              xbits = S_IXGRP;
              break;
            }
        }
#  endif
    }
#endif

  if ((amode & R_OK) != 0 && (s->st_mode & rbits) == 0)
    {
      return false;
    }

  if ((amode & W_OK) != 0 && (s->st_mode & wbits) == 0)
    {
      return false;
    }

  if ((amode & X_OK) != 0 && (s->st_mode & xbits) == 0)
    {
      return false;
    }

  return true;
}

static int access_common(FAR const char *path, int amode, int flags)
{
  struct stat s;
  int ret;

  if (path == NULL || (amode & ~(R_OK | W_OK | X_OK)) != 0 ||
      (flags & ~(AT_EACCESS | AT_SYMLINK_NOFOLLOW)) != 0)
    {
      set_errno(EINVAL);
      return ERROR;
    }

  ret = (flags & AT_SYMLINK_NOFOLLOW) != 0 ?
        lstat(path, &s) : stat(path, &s);
  if (ret < 0)
    {
      return ERROR;
    }

  if (amode == F_OK)
    {
      return OK;
    }

  if (!access_perm(&s, amode, (flags & AT_EACCESS) != 0))
    {
      set_errno(EACCES);
      return ERROR;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: access
 *
 * Description:
 *   The access() function shall check the file named by the pathname pointed
 *   to by the path argument for accessibility according to the bit pattern
 *   contained in amode, using the real user ID in place of the effective
 *   user ID and the real group ID in place of the effective group ID.
 *
 * Input Parameters:
 *   path - a pointer to the path
 *   amode - the access mode
 *
 * Returned Value:
 *   Return OK (zero) if the caller can access the file with the required
 *   permission, otherwise return -1.
 *
 ****************************************************************************/

int access(FAR const char *path, int amode)
{
  return access_common(path, amode, 0);
}

/****************************************************************************
 * Name: faccessat
 *
 * Description:
 *   The faccessat() system call operates in exactly the same way as
 *   access(), except for the differences described here.
 *
 *   If the pathname given in pathname is relative, then it is interpreted
 *   relative to the directory referred to by the file descriptor dirfd
 *   (rather than relative to the current working directory of the calling
 *   process).
 *
 *   If pathname is relative and dirfd is the special value AT_FDCWD, then
 *   pathname is interpreted relative to the current working directory of
 *   the calling process (like access()).
 *
 *   If pathname is absolute, then dirfd is ignored.
 *
 * Input Parameters:
 *   dirfd - The file descriptor of directory.
 *   path  - A pointer to the path.
 *   amode - The access mode.
 *   flags - Bitwise OR of AT_EACCESS and AT_SYMLINK_NOFOLLOW, or 0.
 *
 * Returned Value:
 *   Return zero on success, or -1 if an error occurred (in which case,
 *   errno is set appropriately).
 *
 ****************************************************************************/

int faccessat(int dirfd, FAR const char *path, int amode, int flags)
{
  FAR char *fullpath;
  int ret;

  fullpath = lib_get_pathbuffer();
  if (fullpath == NULL)
    {
      set_errno(ENOMEM);
      return ERROR;
    }

  ret = lib_getfullpath(dirfd, path, fullpath, PATH_MAX);
  if (ret < 0)
    {
      lib_put_pathbuffer(fullpath);
      set_errno(-ret);
      return ERROR;
    }

  ret = access_common(fullpath, amode, flags);
  lib_put_pathbuffer(fullpath);
  return ret;
}
