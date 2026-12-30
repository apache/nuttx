/****************************************************************************
 * libs/libc/wchar/lib_swprintf.c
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

#include <sys/types.h>
#include <errno.h>
#include <stdarg.h>
#include <wchar.h>

#include <nuttx/streams.h>

#include "libc.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct wmemoutstream_s
{
  struct lib_outstream_s common;  /* nput also counts what does not fit */
  FAR wchar_t *buffer;
  size_t buflen;                  /* In wide characters */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wmemoutstream_putc
 ****************************************************************************/

static void wmemoutstream_putc(FAR struct lib_outstream_s *self, int ch)
{
  FAR struct wmemoutstream_s *stream = (FAR struct wmemoutstream_s *)self;

  if (self->nput < stream->buflen)
    {
      stream->buffer[self->nput] = ch;
    }

  self->nput++;
}

/****************************************************************************
 * Name: wmemoutstream_puts
 ****************************************************************************/

static ssize_t wmemoutstream_puts(FAR struct lib_outstream_s *self,
                                  FAR const void *buffer, size_t len)
{
  FAR const unsigned char *ptr = buffer;
  size_t i;

  for (i = 0; i < len; i++)
    {
      wmemoutstream_putc(self, ptr[i]);
    }

  return len;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vswprintf
 *
 * Description:
 *   Write the output of a wide format to a buffer, with a null wide
 *   character at the end.
 *
 * Input Parameters:
 *   buf    - The buffer
 *   maxlen - The size of the buffer in wide characters
 *   fmt    - The wide format
 *   ap     - The arguments
 *
 * Returned Value:
 *   The number of wide characters, without the null wide character.  -1
 *   with errno set to EOVERFLOW if the buffer is too small, or to an error
 *   of lib_vswprintf().
 *
 ****************************************************************************/

int vswprintf(FAR wchar_t *buf, size_t maxlen, FAR const wchar_t *fmt,
              va_list ap)
{
  struct wmemoutstream_s stream;
  int ret;

  stream.common.nput  = 0;
  stream.common.putc  = wmemoutstream_putc;
  stream.common.puts  = wmemoutstream_puts;
  stream.common.flush = lib_noflush;
  stream.buffer       = buf;
  stream.buflen       = maxlen;

  ret = lib_vswprintf(&stream.common, fmt, ap);
  if (stream.common.nput < maxlen)
    {
      buf[stream.common.nput] = L'\0';
    }
  else
    {
      if (maxlen > 0)
        {
          buf[maxlen - 1] = L'\0';
        }

      if (ret >= 0)
        {
          set_errno(EOVERFLOW);
          ret = -1;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: swprintf
 ****************************************************************************/

int swprintf(FAR wchar_t *buf, size_t maxlen, FAR const wchar_t *fmt, ...)
{
  va_list ap;
  int n;

  va_start(ap, fmt);
  n = vswprintf(buf, maxlen, fmt, ap);
  va_end(ap);

  return n;
}
