/****************************************************************************
 * libs/libc/stdlib/lib_strtoll.c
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

#include <stdbool.h>
#include <stdlib.h>
#include <errno.h>

#include "libc.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: strtoll
 *
 * Description:
 *   The strtoll() function  converts  the initial part of the string in
 *   nptr to a long long integer value according to the given base, which
 *   must be between 2 and 36 inclusive, or be the special value 0.
 *
 * Returned Value:
 *   - The converted value, if the base and number are valid
 *   - 0 if an error occurs, and set errno to:
 *     * EINVAL if base < 2 or base > 36
 *   - LLONG_MIN or LLONG_MAX, of correct sign, if an overflow occurs,
 *     and set errno to:
 *     * ERANGE if the number cannot be represented using long long
 *
 ****************************************************************************/

long long strtoll(FAR const char *nptr, FAR char **endptr, int base)
{
  long long retval = 0;
  char sign = 0;

  if (nptr)
    {
      int saved_errno = get_errno();
      int conv_errno;

      set_errno(0);

      /* Get the unsigned value */

      retval = strtoull(nptr, endptr, base);
      conv_errno = get_errno();
      if (conv_errno == 0)
        {
          set_errno(saved_errno);
        }

      /* Skip leading spaces */

      lib_skipspace(&nptr);

      /* Check for leading + or - */

      if (*nptr == '-' || *nptr == '+')
        {
          sign = *nptr;
          nptr++;
        }

      /* Check for overflow */

      if (conv_errno == ERANGE)
        {
          retval = (sign == '-') ? LLONG_MIN : LLONG_MAX;
        }
      else if (sign == '-' && retval >= 0)
        {
          set_errno(ERANGE);
          retval = LLONG_MIN;
        }
      else if (sign != '-' && retval < 0)
        {
          set_errno(ERANGE);
          retval = LLONG_MAX;
        }
    }
  else if (endptr)
    {
      *endptr = NULL;
    }

  return retval;
}

