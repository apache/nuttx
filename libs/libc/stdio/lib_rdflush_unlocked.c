/****************************************************************************
 * libs/libc/stdio/lib_rdflush_unlocked.c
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
#include <stdio.h>
#include <unistd.h>
#include <errno.h>

#include "libc.h"

#ifndef CONFIG_STDIO_DISABLE_BUFFERING

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lib_rdflush_unlocked
 *
 * Description:
 *   Flush read data from the I/O buffer and adjust the file pointer to
 *   account for the unread data
 *
 ****************************************************************************/

int lib_rdflush_unlocked(FAR FILE *stream)
{
  off_t rdoffset = 0;
  int ret;

  /* Sanity checking */

  if (stream == NULL)
    {
      set_errno(EBADF);
      return ERROR;
    }

  /* Calculate any unread buffered bytes and ungetc() characters */

  if (stream->fs_bufstart != NULL &&
      stream->fs_bufread != stream->fs_bufstart)
    {
      rdoffset = stream->fs_bufread - stream->fs_bufpos;
    }

#if CONFIG_NUNGET_CHARS > 0
  rdoffset += stream->fs_nungotten;
#endif

  if (rdoffset > 0)
    {
      /* Adjust the stream pointer to account for the unread data */

      rdoffset = -rdoffset;
      if (stream->fs_iofunc.seek != NULL)
        {
          ret = stream->fs_iofunc.seek(stream->fs_cookie, &rdoffset,
                                       SEEK_CUR);
        }
      else
        {
          ret = lseek((int)(intptr_t)stream->fs_cookie, rdoffset, SEEK_CUR);
        }

      if (ret < 0)
        {
          return ERROR;
        }
    }

  /* Mark the read buffer and ungetc() state as empty */

  if (stream->fs_bufstart != NULL &&
      stream->fs_bufread != stream->fs_bufstart)
    {
      stream->fs_bufpos = stream->fs_bufread = stream->fs_bufstart;
    }

#if CONFIG_NUNGET_CHARS > 0
  stream->fs_nungotten = 0;
#endif

  return OK;
}

#endif /* CONFIG_STDIO_DISABLE_BUFFERING */
