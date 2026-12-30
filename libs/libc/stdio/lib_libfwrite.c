/****************************************************************************
 * libs/libc/stdio/lib_libfwrite.c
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

#include <sys/types.h>
#include <stdbool.h>
#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>

#include <nuttx/fs/fs.h>

#include "libc.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lib_fwrite_direct
 *
 * Description:
 *   Write all of the data directly to the stream, retrying after a
 *   partial write.  The number of bytes written is returned in
 *   'written' even on failure, so the caller can report a partial
 *   count.  Returns OK on success or a negated errno value on
 *   failure; setting the error indicator and errno is left to the
 *   caller.
 *
 ****************************************************************************/

static int lib_fwrite_direct(FAR FILE *stream, FAR const void *ptr,
                             size_t count, FAR size_t *written)
{
  FAR const char *src = ptr;
  size_t remaining = count;

  while (remaining > 0)
    {
      ssize_t ret;

      if (stream->fs_iofunc.write != NULL)
        {
          ret = stream->fs_iofunc.write(stream->fs_cookie, src, remaining);
        }
      else
        {
          ret = _NX_WRITE((int)(intptr_t)stream->fs_cookie, src, remaining);
        }

      if (ret <= 0)
        {
          *written = count - remaining;
          if (ret < 0)
            {
              ret = _NX_GETERRVAL(ret);
            }

          return ret < 0 ? ret : -EIO;
        }

      src += ret;
      remaining -= ret;
    }

  *written = count - remaining;
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lib_fwrite
 ****************************************************************************/

ssize_t lib_fwrite_unlocked(FAR const void *ptr, size_t count,
                            FAR FILE *stream)
#ifndef CONFIG_STDIO_DISABLE_BUFFERING
{
  FAR const char *start = ptr;
  FAR const char *src   = ptr;
  ssize_t ret = ERROR;
  size_t gulp_size;
  size_t bufsize;

  /* Make sure that writing to this stream is allowed */

  if (stream == NULL)
    {
      set_errno(EBADF);
      return ret;
    }

  /* Check if write access is permitted */

  if ((stream->fs_oflags & O_ACCMODE) == O_RDONLY)
    {
      set_errno(EBADF);
      goto errout;
    }

  stream->fs_flags |= __FS_FLAG_BYTE;

  /* If there is no I/O buffer, then output data immediately */

  if (stream->fs_bufstart == NULL)
    {
      size_t written;

      ret = lib_fwrite_direct(stream, ptr, count, &written);
      if (ret < 0)
        {
          set_errno(-ret);
          stream->fs_flags |= __FS_FLAG_ERROR;
          ret = written > 0 ? (ssize_t)written : ERROR;
        }
      else
        {
          ret = written;
        }

      goto errout;
    }

  /* If the buffer is currently being used for read access, then
   * discard all of the read-ahead data.  We do not support concurrent
   * buffered read/write access.
   */

  if (lib_rdflush_unlocked(stream) < 0)
    {
      goto errout;
    }

  /* Determine the number of bytes left in the buffer.  setvbuf() can set a
   * buffer of any size.
   */

  bufsize   = stream->fs_bufend - stream->fs_bufstart;
  gulp_size = stream->fs_bufend - stream->fs_bufpos;
  if (gulp_size != bufsize || count < gulp_size)
    {
      if (gulp_size > count)
        {
          /* Yes, clip the gulp to the size of the user data */

          gulp_size = count;
        }

      /* Adjust the number of bytes remaining to be transferred
       * on the next pass through the loop (might be zero).
       */

      count -= gulp_size;

      /* Transfer the data into the buffer */

      memcpy(stream->fs_bufpos, src, gulp_size);
      stream->fs_bufpos += gulp_size;
      src += gulp_size;

      /* Is the buffer full? */

      if (stream->fs_bufpos >= stream->fs_bufend)
        {
          /* Flush the buffered data to the IO stream */

          int bytes_buffered = lib_fflush_unlocked(stream);

          if (bytes_buffered < 0)
            {
              goto errout;
            }
        }
    }

  if (count >= bufsize)
    {
      size_t written;

      ret = lib_fwrite_direct(stream, src, count, &written);
      if (ret < 0)
        {
          set_errno(-ret);
          stream->fs_flags |= __FS_FLAG_ERROR;
          ret = written > 0 ? (ssize_t)written : ERROR;
          goto errout;
        }

      src += written;
    }
  else if (count > 0)
    {
      memcpy(stream->fs_bufpos, src, count);
      stream->fs_bufpos += count;
      src += count;
    }

  /* A line buffered stream is flushed when a newline is written */

  if ((stream->fs_flags & __FS_FLAG_LBF) != 0 &&
      memchr(start, '\n', src - start) != NULL &&
      lib_fflush_unlocked(stream) < 0)
    {
      goto errout;
    }

  /* Return the number of bytes written */

  ret = (uintptr_t)src - (uintptr_t)start;

errout:
  if (ret < 0)
    {
      stream->fs_flags |= __FS_FLAG_ERROR;
    }

  return ret;
}
#else
{
  size_t written;
  ssize_t ret;

  stream->fs_flags |= __FS_FLAG_BYTE;
  ret = lib_fwrite_direct(stream, ptr, count, &written);

  if (ret < 0)
    {
      stream->fs_flags |= __FS_FLAG_ERROR;
      set_errno(-ret);
      return written > 0 ? (ssize_t)written : ERROR;
    }

  return written;
}
#endif /* CONFIG_STDIO_DISABLE_BUFFERING */

ssize_t lib_fwrite(FAR const void *ptr, size_t count, FAR FILE *stream)
{
  ssize_t ret;

  flockfile(stream);
  ret = lib_fwrite_unlocked(ptr, count, stream);
  funlockfile(stream);

  return ret;
}
