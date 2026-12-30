/****************************************************************************
 * libs/libc/stdio/lib_fwprintf.c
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

#include <limits.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <wchar.h>

#include <nuttx/streams.h>

#include "libc.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Convert wide characters to multibyte characters for another stream */

struct wideoutstream_s
{
  struct lib_outstream_s common;  /* nput is the bytes that must go out */
  FAR struct lib_outstream_s *backend;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wideoutstream_puts
 ****************************************************************************/

static ssize_t wideoutstream_puts(FAR struct lib_outstream_s *self,
                                  FAR const void *buffer, size_t len)
{
  FAR struct wideoutstream_s *stream = (FAR struct wideoutstream_s *)self;

  self->nput += len;
  return lib_stream_puts(stream->backend, buffer, len);
}

/****************************************************************************
 * Name: wideoutstream_putc
 ****************************************************************************/

static void wideoutstream_putc(FAR struct lib_outstream_s *self, int ch)
{
  char mb[MB_LEN_MAX];
  int len = wctomb(mb, ch);

  if (len > 0)
    {
      wideoutstream_puts(self, mb, len);
    }
  else
    {
      self->nput++;  /* Not written: vfwprintf() returns an error */
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vfwprintf
 *
 * Description:
 *   Write the output of a wide format to a stream, as multibyte
 *   characters.
 *
 * Input Parameters:
 *   stream - The stream
 *   fmt    - The wide format
 *   ap     - The arguments
 *
 * Returned Value:
 *   The number of wide characters, or -1 with errno set on an output or an
 *   encoding error.
 *
 ****************************************************************************/

int vfwprintf(FAR FILE *stream, FAR const wchar_t *fmt, va_list ap)
{
  struct lib_stdoutstream_s stdoutstream;
  struct wideoutstream_s wideoutstream;
#if CONFIG_STREAM_OUT_BUFFER_SIZE > 0
  struct lib_bufferedoutstream_s bufferedoutstream;
#endif
  int n;

  lib_stdoutstream(&stdoutstream, stream);

  wideoutstream.common.nput  = 0;
  wideoutstream.common.putc  = wideoutstream_putc;
  wideoutstream.common.puts  = wideoutstream_puts;
  wideoutstream.common.flush = lib_noflush;

  /* The text of the format comes one character at a time, so collect it */

#if CONFIG_STREAM_OUT_BUFFER_SIZE > 0
  lib_bufferedoutstream(&bufferedoutstream, &stdoutstream.common);
  wideoutstream.backend = &bufferedoutstream.common;
#else
  wideoutstream.backend = &stdoutstream.common;
#endif

  flockfile(stream);
  lib_orient_wide(stream);
  n = lib_vswprintf(&wideoutstream.common, fmt, ap);
#if CONFIG_STREAM_OUT_BUFFER_SIZE > 0
  lib_stream_flush(&bufferedoutstream.common);
#endif
  funlockfile(stream);

  return n >= 0 && stdoutstream.common.nput != wideoutstream.common.nput ?
         -1 : n;
}

/****************************************************************************
 * Name: fwprintf
 ****************************************************************************/

int fwprintf(FAR FILE *stream, FAR const wchar_t *fmt, ...)
{
  va_list ap;
  int n;

  va_start(ap, fmt);
  n = vfwprintf(stream, fmt, ap);
  va_end(ap);

  return n;
}
