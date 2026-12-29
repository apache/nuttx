/****************************************************************************
 * libs/libc/wchar/lib_wcstoull.c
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
#include <inttypes.h>
#include <limits.h>
#include <wchar.h>
#include <wctype.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wcstoull
 *
 * Description:
 *   The wcstoull() function is the wide-character equivalent of the
 *   strtoull() function.  It converts the initial part of the wide string
 *   in nptr to an unsigned long long value according to the given base,
 *   which must be between 2 and 36 inclusive, or be the special value 0.
 *
 * Returned Value:
 *   - The converted value, if the base and number are valid
 *   - 0 if an error occurs, and set errno to:
 *     * EINVAL if base < 2 or base > 36
 *   - ULLONG_MAX if an overflow occurs, and set errno to:
 *     * ERANGE if the number cannot be represented using unsigned long long
 *
 ****************************************************************************/

unsigned long long wcstoull(FAR const wchar_t *nptr,
                            FAR wchar_t **endptr, int base)
{
#if ULLONG_MAX < UINTMAX_MAX
  uintmax_t value;
  uintmax_t magnitude;
  int saved_errno;

  if (nptr == NULL)
    {
      if (endptr)
        {
          *endptr = NULL;
        }

      return 0;
    }

  saved_errno = get_errno();
  set_errno(0);
  value = wcstoumax(nptr, endptr, base);
  if (get_errno() == ERANGE)
    {
      return ULLONG_MAX;
    }
  else if (get_errno() != 0)
    {
      return 0;
    }

  set_errno(saved_errno);

  /* A leading '-' negates the value, so check the magnitude for overflow */

  while (iswspace(*nptr))
    {
      nptr++;
    }

  magnitude = (*nptr == L'-') ? -value : value;
  if (magnitude > ULLONG_MAX)
    {
      set_errno(ERANGE);
      return ULLONG_MAX;
    }

  return (unsigned long long)value;
#else
  return wcstoumax(nptr, endptr, base);
#endif
}
