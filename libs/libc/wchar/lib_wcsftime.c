/****************************************************************************
 * libs/libc/wchar/lib_wcsftime.c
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

#include <string.h>
#include <time.h>
#include <wchar.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

size_t wcsftime(FAR wchar_t *s, size_t maxsize, FAR const wchar_t *format,
                FAR const struct tm *tim_p)
{
  FAR const char *src;
  mbstate_t state;
  size_t count = 0;
  size_t len;
  size_t n;
  char spec[4];
  char buf[64];

  if (s == NULL || format == NULL || tim_p == NULL || maxsize == 0)
    {
      return 0;
    }

  while (*format != L'\0')
    {
      /* Copy regular characters */

      if (*format != L'%')
        {
          if (count + 1 >= maxsize)
            {
              return 0;
            }

          s[count++] = *format++;
          continue;
        }

      /* Format one conversion, with an optional E or O modifier, with
       * strftime() and widen the result.
       */

      n = 0;
      spec[n++] = *format++;
      if (*format == L'E' || *format == L'O')
        {
          spec[n++] = *format++;
        }

      if (*format == L'\0' || (unsigned long)*format > 0x7f)
        {
          return 0;
        }

      spec[n++] = *format++;
      spec[n] = '\0';

      len = strftime(buf, sizeof(buf), spec, tim_p);
      if (len == 0)
        {
          continue;
        }

      memset(&state, 0, sizeof(state));
      src = buf;
      n = mbsnrtowcs(&s[count], &src, len, maxsize - count - 1, &state);
      if (n == (size_t)-1 || src != &buf[len])
        {
          return 0;
        }

      count += n;
    }

  s[count] = L'\0';
  return count;
}
