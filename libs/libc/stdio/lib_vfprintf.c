/****************************************************************************
 * libs/libc/stdio/lib_vfprintf.c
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

#include <nuttx/compiler.h>
#include <nuttx/streams.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if !defined(CONFIG_STDIO_DISABLE_BUFFERING) && \
    CONFIG_STREAM_OUT_BUFFER_SIZE > 0
#  define HAVE_UNBUFFERED_VSPRINTF 1
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vfprintf_unbuffered
 *
 * Description:
 *   Format for a stream without a buffer.  Collect the output, so that a
 *   short message is one write() and not one for each part of the format.
 *   Not inlined: only these streams need the stack for the buffer.
 *
 ****************************************************************************/

#ifdef HAVE_UNBUFFERED_VSPRINTF
static noinline_function int
vfprintf_unbuffered(FAR struct lib_outstream_s *stream,
                    FAR const IPTR char *fmt, va_list ap)
{
  struct lib_bufferedoutstream_s outstream;
  int n;

  lib_bufferedoutstream(&outstream, stream);
  n = lib_vsprintf(&outstream.common, fmt, ap);
  lib_stream_flush(&outstream.common);
  return n;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int vfprintf(FAR FILE *stream, FAR const IPTR char *fmt, va_list ap)
{
  struct lib_stdoutstream_s stdoutstream;
  int  n = ERROR;

  /* Wrap the stream in a stream object and let lib_vsprintf
   * do the work.
   */

  lib_stdoutstream(&stdoutstream, stream);

  /* Hold the stream semaphore throughout the lib_vsprintf
   * call so that this thread can get its entire message out
   * before being preempted by the next thread.
   */

  flockfile(stream);
#ifdef HAVE_UNBUFFERED_VSPRINTF
  if (stream->fs_bufstart == NULL)
    {
      n = vfprintf_unbuffered(&stdoutstream.common, fmt, ap);
    }
  else
#endif
    {
      n = lib_vsprintf(&stdoutstream.common, fmt, ap);
    }

  funlockfile(stream);

  /* The stream counts only what it could write */

  return n >= 0 && stdoutstream.common.nput != n ? EOF : n;
}
