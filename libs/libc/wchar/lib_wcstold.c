/****************************************************************************
 * libs/libc/wchar/lib_wcstold.c
 *
 * SPDX-License-Identifier: BSD-2-Clause
 * SPDX-FileCopyrightText: 1999 Citrus Project, All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdlib.h>
#include <wchar.h>

#include <nuttx/lib/lib.h>

#include "libc.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wcstold
 *
 * Description:
 *   The wcstold() function is the wide-character equivalent of the strtold()
 *   function. It converts a wchar string to long double value.
 *
 ****************************************************************************/

#ifdef CONFIG_HAVE_LONG_DOUBLE
long double wcstold(FAR const wchar_t *nptr, FAR wchar_t **endptr)
{
  FAR const wchar_t *start = nptr;
  FAR char *str;
  FAR char *end;
  long double value = 0;
  size_t len;

  len = lib_wcsnumber_len(&start);

  /* Get the buffer here, because it can be on the stack of the caller */

  str = lib_get_tempbuffer(len + 1);
  if (str == NULL)
    {
      set_errno(ENOMEM);
    }
  else
    {
      lib_wcsnumber_copy(str, start, len);
      value = strtold(str, &end);

      /* Each narrow character is one wide character */

      if (end != str)
        {
          nptr = start + (end - str);
        }

      lib_put_tempbuffer(str);
    }

  if (endptr != NULL)
    {
      *endptr = (FAR wchar_t *)nptr;
    }

  return value;
}
#endif
