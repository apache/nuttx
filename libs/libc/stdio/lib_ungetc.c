/****************************************************************************
 * libs/libc/stdio/lib_ungetc.c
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
#include <stdio.h>
#include <fcntl.h>
#include <errno.h>
#include <nuttx/fs/fs.h>
#include "libc.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ungetc
 ****************************************************************************/

int ungetc(int c, FAR FILE *stream)
{
  int ret = EOF;
#if CONFIG_NUNGET_CHARS > 0
  int nungotten;
  unsigned char ch;
#endif

  /* Verify that a non-NULL stream was provided and c is not EOF */

  if (stream == NULL || c == EOF)
    {
      return EOF;
    }

  flockfile(stream);

  /* Stream must be open for read access */

  if ((stream->fs_oflags & O_ACCMODE) == O_WRONLY)
    {
      funlockfile(stream);
      return EOF;
    }

#if CONFIG_NUNGET_CHARS > 0
  nungotten = stream->fs_nungotten;
  if (nungotten < CONFIG_NUNGET_CHARS)
    {
      ch = (unsigned char)c;
      stream->fs_ungotten[nungotten] = ch;
      stream->fs_nungotten = nungotten + 1;
      stream->fs_flags &= ~__FS_FLAG_EOF;
      stream->fs_flags |= __FS_FLAG_BYTE;
      ret = ch;
    }
#endif

  funlockfile(stream);
  return ret;
}
