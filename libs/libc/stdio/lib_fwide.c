/****************************************************************************
 * libs/libc/stdio/lib_fwide.c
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

#include <stdio.h>
#include <wchar.h>

#include "libc.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: fwide
 *
 * Description:
 *   Set and get the orientation of a stream.  Only a stream that has no
 *   orientation can get one.  The first I/O also sets it, and freopen()
 *   removes it.
 *
 * Input Parameters:
 *   stream - The stream
 *   mode   - > 0 to make the stream wide, < 0 to make it byte oriented, and
 *            0 to only get the orientation
 *
 * Returned Value:
 *   A value > 0 for a wide stream, < 0 for a byte stream, and 0 for a
 *   stream that has no orientation.
 *
 ****************************************************************************/

int fwide(FAR FILE *stream, int mode)
{
  int ret = 0;

  flockfile(stream);

  if (mode > 0)
    {
      lib_orient_wide(stream);
    }
  else if (mode < 0)
    {
      stream->fs_flags |= __FS_FLAG_BYTE;
    }

  if ((stream->fs_flags & __FS_FLAG_WIDE) != 0)
    {
      ret = 1;
    }
  else if ((stream->fs_flags & __FS_FLAG_BYTE) != 0)
    {
      ret = -1;
    }

  funlockfile(stream);
  return ret;
}
