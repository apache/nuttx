/****************************************************************************
 * libs/libc/inttypes/lib_wcstoimax.c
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

#include <inttypes.h>
#include <wchar.h>
#include <wctype.h>
#include <errno.h>

#include "libc.h"

/* Current implementation depends on wcstoumax(). */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wcstoimax
 *
 * Description:
 *   The wcstoimax() function is the wide-character equivalent of the
 *   strtoimax() function.  It converts the initial part of the wide string
 *   in nptr to an intmax_t integer value according to the given base,
 *   which must be between 2 and 36 inclusive, or be the special value 0.
 *
 * Returned Value:
 *   - The converted value, if the base and number are valid
 *   - 0 if an error occurs, and set errno to:
 *     * EINVAL if base < 2 or base > 36
 *   - INTMAX_MIN or INTMAX_MAX, of correct sign, if an overflow occurs,
 *     and set errno to:
 *     * ERANGE if the number cannot be represented using intmax_t
 *
 ****************************************************************************/

intmax_t wcstoimax(FAR const wchar_t *nptr, FAR wchar_t **endptr, int base)
{
  intmax_t retval = 0;
  wchar_t sign = 0;

  if (nptr)
    {
      int saved_errno = get_errno();

      /* Get the unsigned value */

      set_errno(0);
      retval = (intmax_t)wcstoumax(nptr, endptr, base);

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

      /* Check for overflow */

      if (get_errno() == ERANGE)
        {
          retval = (sign == L'-') ? INTMAX_MIN : INTMAX_MAX;
        }
      else if (sign == L'-' && retval > 0)
        {
          set_errno(ERANGE);
          retval = INTMAX_MIN;
        }
      else if (sign != L'-' && retval < 0)
        {
          set_errno(ERANGE);
          retval = INTMAX_MAX;
        }
      else if (get_errno() == 0)
        {
          set_errno(saved_errno);
        }
    }
  else if (endptr)
    {
      *endptr = NULL;
    }

  return retval;
}
