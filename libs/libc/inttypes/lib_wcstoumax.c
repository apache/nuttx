/****************************************************************************
 * libs/libc/inttypes/lib_wcstoumax.c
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

#include <stdbool.h>
#include <inttypes.h>
#include <wchar.h>
#include <wctype.h>
#include <errno.h>

#include "libc.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wcscheckbase
 *
 * Description:
 *   The wide-character version of lib_checkbase().
 *
 ****************************************************************************/

static int wcscheckbase(int base, FAR const wchar_t **pptr)
{
  FAR const wchar_t *ptr = *pptr;

  if (!base)
    {
      base = 10;

      if (*ptr == L'0')
        {
          if ((ptr[1] == L'X' || ptr[1] == L'x') &&
              lib_isbasedigit(ptr[2], 16, NULL))
            {
              base = 16;
              ptr += 2;
            }
          else
            {
              base = 8;
            }
        }
    }
  else if (base == 16)
    {
      if (ptr[0] == L'0' && (ptr[1] == L'X' || ptr[1] == L'x') &&
          lib_isbasedigit(ptr[2], 16, NULL))
        {
          ptr += 2;
        }
    }
  else if (base < 2 || base > 36)
    {
      return -1;
    }

  *pptr = ptr;
  return base;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wcstoumax
 *
 * Description:
 *   The wcstoumax() function is the wide-character equivalent of the
 *   strtoumax() function.  It converts the initial part of the wide string
 *   in nptr to a uintmax_t integer value according to the given base,
 *   which must be between 2 and 36 inclusive, or be the special value 0.
 *
 * Returned Value:
 *   - The converted value, if the base and number are valid
 *   - 0 if an error occurs, and set errno to:
 *     * EINVAL if base < 2 or base > 36
 *   - UINTMAX_MAX if an overflow occurs, and set errno to:
 *     * ERANGE if the number cannot be represented using uintmax_t
 *
 ****************************************************************************/

uintmax_t wcstoumax(FAR const wchar_t *nptr, FAR wchar_t **endptr, int base)
{
  FAR const wchar_t *origin = nptr;
  uintmax_t accum = 0;
  uintmax_t limit;
  int value = -1;
  int last_digit;
  wchar_t sign = 0;
  bool overflow = false;

  if (nptr)
    {
      /* Skip leading spaces */

      while (iswspace(*nptr))
        {
          nptr++;
        }

      /* Check for leading + or - */

      if (*nptr == L'-' || *nptr == L'+')
        {
          sign = *nptr;
          nptr++;
        }

      /* Check for unspecified or incorrect base */

      base = wcscheckbase(base, &nptr);

      if (base < 0)
        {
          set_errno(EINVAL);
        }
      else
        {
          limit = UINTMAX_MAX / base;
          last_digit = UINTMAX_MAX % base;

          /* Accumulate each "digit" */

          while (lib_isbasedigit(*nptr, base, &value))
            {
              /* Check for overflow */

              if (accum > limit || (accum == limit && value > last_digit))
                {
                  set_errno(ERANGE);
                  accum = UINTMAX_MAX;
                  overflow = true;
                  break;
                }

              accum = accum * base + value;
              nptr++;
            }

          /* Consume any remaining digits after overflow */

          while (lib_isbasedigit(*nptr, base, &value))
            {
              nptr++;
            }

          if (sign == L'-' && !overflow)
            {
              accum = (~accum) + 1;
            }
        }
    }

  /* Return the final pointer to the unused value */

  if (endptr)
    {
      *endptr = (FAR wchar_t *)(value == -1 ? origin : nptr);
    }

  return accum;
}
