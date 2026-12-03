/****************************************************************************
 * libs/libc/unistd/lib_posix_fadvise.c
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

#include <errno.h>
#include <fcntl.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: posix_fadvise
 *
 * Description:
 *   Advise the system about the expected access pattern for file data
 *   starting at 'offset' for 'len' bytes (or to end of file if 'len' is 0).
 *   NuttX has no page-cache prefetch/reclaim policy to tune, so valid
 *   advice is accepted as a no-op after validating the file descriptor and
 *   arguments.
 *
 * Input Parameters:
 *   fd     - Open file descriptor.
 *   offset - Starting byte offset in the file.
 *   len    - Length of the region in bytes (0 means to end of file).
 *   advice - One of POSIX_FADV_NORMAL, POSIX_FADV_RANDOM,
 *            POSIX_FADV_SEQUENTIAL, POSIX_FADV_WILLNEED,
 *            POSIX_FADV_DONTNEED, or POSIX_FADV_NOREUSE.
 *
 * Returned Value:
 *   0 on success, or a positive error number (EBADF, ESPIPE, EINVAL) on
 *   failure without modifying errno.
 *
 ****************************************************************************/

int posix_fadvise(int fd, off_t offset, off_t len, int advice)
{
  struct stat st;
  int saved_errno;
  int ret;

  saved_errno = get_errno();
  ret = fstat(fd, &st);
  if (ret < 0)
    {
      ret = get_errno();
      set_errno(saved_errno);
      return ret;
    }

  set_errno(saved_errno);

  if (S_ISFIFO(st.st_mode))
    {
      return ESPIPE;
    }

  if (offset < 0 || len < 0 ||
      advice < POSIX_FADV_NORMAL || advice > POSIX_FADV_NOREUSE)
    {
      return EINVAL;
    }

  return 0;
}
