/****************************************************************************
 * libs/libc/stdio/lib_freopen.c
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

#include <sys/ioctl.h>
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <errno.h>
#include <unistd.h>

#ifdef CONFIG_FDSAN
#  include <stdint.h>
#  include <android/fdsan.h>
#endif

#include "libc.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: freopen
 *
 * Description:
 *   Reuses stream to either open the file specified by path or to change
 *   its access mode.
 *
 *   If a new path is specified, the function first attempts to close
 *   any file already associated with stream (third parameter) and
 *   disassociates it. Then, independently of whether that stream was
 *   successfully closed or not, freopen opens the file specified by path
 *   and associates it with the stream just as fopen would do using the
 *   specified mode.
 *
 *   If path is a null pointer, the function attempts to change the mode
 *   of the stream. Although a particular library implementation is allowed
 *   to restrict the changes permitted, and under which circumstances.
 *
 *   The error indicator and eof indicator are automatically cleared (as if
 *   clearerr was called).
 *
 * Input Parameters:
 *   path   - If non-NULL, refers to the name of the file to be opened.
 *   mode   - String describing the new file access mode
 *   stream - Pointer to the type FILE to be reopened.
 *
 * Returned Value:
 *   If the file is successfully reopened, the function returns the pointer
 *   passed as parameter stream, which can be used to identify the reopened
 *   stream.   Otherwise, a null pointer is returned and the errno variable
 *   is also set to a system-specific error code on failure.
 *
 ****************************************************************************/

FAR FILE *freopen(FAR const char *path, FAR const char *mode,
                  FAR FILE *stream)
{
  int oflags;
  int ret;
  int fd;

  if (mode == NULL)
    {
      set_errno(EINVAL);
      return NULL;
    }

  /* Was a file name provided? */

  if (path != NULL)
    {
      /* Yes, open the file directly if no stream is opened yet */

      if (stream == NULL)
        {
          return fopen(path, mode);
        }

      /* Otherwise, open the file */

      oflags = lib_mode2oflags(mode);
      if (oflags < 0)
        {
          return NULL;
        }

      /* Make sure that we have exclusive access to the stream */

      flockfile(stream);

      /* Flush the stream and invalidate the read buffer. */

      lib_fflush_unlocked(stream);

#ifndef CONFIG_STDIO_DISABLE_BUFFERING
      lib_rdflush_unlocked(stream);
#endif
#if CONFIG_NUNGET_CHARS > 0
      /* Clear any characters pushed back onto the stream */

      stream->fs_nungotten = 0;
#endif

      funlockfile(stream);

      /* Close the old stream resource */

      if (stream->fs_iofunc.close != NULL)
        {
          stream->fs_iofunc.close(stream->fs_cookie);
          memset(&stream->fs_iofunc, 0, sizeof(stream->fs_iofunc));
        }
      else
        {
#ifdef CONFIG_FDSAN
          /* Standard streams are fdsan-unowned; bypass fdsan as fclose()
           * does.
           */

          if (stream == stdin || stream == stdout || stream == stderr)
            {
              close(fileno(stream));
            }
          else
            {
              android_fdsan_close_with_tag(fileno(stream),
                  android_fdsan_create_owner_tag(
                      ANDROID_FDSAN_OWNER_TYPE_FILE, (uintptr_t)stream));
            }
#else
          close(fileno(stream));
#endif
        }

      /* Open the new file and reuse the stream */

      fd = open(path, oflags, 0666);
      flockfile(stream);
      stream->fs_cookie = (FAR void *)(intptr_t)fd;
      stream->fs_oflags = oflags;
      funlockfile(stream);

      /* Return on open failure before fdsan exchange: ioctl(-1) would
       * set errno=EBADF and clobber the real failure cause.
       */

      if (fd < 0)
        {
          return NULL;
        }

#ifdef CONFIG_FDSAN
      if (stream != stdin && stream != stdout && stream != stderr)
        {
          android_fdsan_exchange_owner_tag(fd, 0,
              android_fdsan_create_owner_tag(ANDROID_FDSAN_OWNER_TYPE_FILE,
                                             (uintptr_t)stream));
        }
#endif

      clearerr(stream);
      return stream;
    }

  /* Otherwise, we are just changing the mode of the current file. */

  if (stream != NULL)
    {
      /* Convert the mode string into standard file open mode flags. */

      oflags = lib_mode2oflags(mode);
      if (oflags < 0)
        {
          return NULL;
        }

      flockfile(stream);

      /* Write out buffered data and discard read-ahead state before the
       * mode changes, as POSIX requires.
       */

      lib_fflush_unlocked(stream);

#ifndef CONFIG_STDIO_DISABLE_BUFFERING
      lib_rdflush_unlocked(stream);
#endif
#if CONFIG_NUNGET_CHARS > 0
      stream->fs_nungotten = 0;
#endif

      if (stream->fs_iofunc.close == NULL)
        {
          /* Get the underlying file descriptor from the stream */

          fd = fileno(stream);
          if (fd < 0)
            {
              funlockfile(stream);
              return NULL;
            }

          /* Set the new file mode for the file descriptor */

          ret = fcntl(fd, F_SETFL, oflags);
          if (ret < 0)
            {
              funlockfile(stream);
              return NULL;
            }

          /* F_SETFL cannot change the close-on-exec flag, so set or
           * clear it to match the 'e' in the mode string.
           */

          ret = ioctl(fd, (oflags & O_CLOEXEC) != 0 ? FIOCLEX : FIONCLEX,
                      0);
          if (ret < 0)
            {
              funlockfile(stream);
              return NULL;
            }
        }

      /* Set the new file mode for the file stream */

      stream->fs_oflags = oflags;
      clearerr(stream);
      funlockfile(stream);
      return stream;
    }

  set_errno(EINVAL);
  return NULL;
}
