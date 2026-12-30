/****************************************************************************
 * libs/libc/wchar/lib_wcsnumber.c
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

#include <wchar.h>
#include <wctype.h>

#include "libc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* All characters that strtod() can use: decimal and hexadecimal digits, the
 * exponents, "infinity" and "nan".
 */

#define NUMBER_CHARS L"+-.0123456789abcdefinptxyABCDEFINPTXY"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lib_wcsnumber_len
 *
 * Description:
 *   Find the floating-point number at the start of a wide string, for
 *   wcstof(), wcstod() and wcstold().
 *
 * Input Parameters:
 *   pptr - The wide string.  It is moved past the leading white space.
 *
 * Returned Value:
 *   The number of characters that strtod() can use.  This can be more than
 *   the number has, for example with "1.2.3".
 *
 ****************************************************************************/

size_t lib_wcsnumber_len(FAR const wchar_t **pptr)
{
  FAR const wchar_t *ptr = *pptr;

  while (iswspace(*ptr))
    {
      ptr++;
    }

  *pptr = ptr;
  return wcsspn(ptr, NUMBER_CHARS);
}

/****************************************************************************
 * Name: lib_wcsnumber_copy
 *
 * Description:
 *   Copy the characters that lib_wcsnumber_len() found to a narrow string.
 *
 * Input Parameters:
 *   dest - The narrow string, with room for len + 1 characters
 *   src  - The wide string
 *   len  - The number of characters to copy
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void lib_wcsnumber_copy(FAR char *dest, FAR const wchar_t *src, size_t len)
{
  size_t i;

  for (i = 0; i < len; i++)
    {
      dest[i] = (char)src[i];
    }

  dest[len] = '\0';
}
