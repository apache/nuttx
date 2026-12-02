/****************************************************************************
 * libs/libc/stdlib/lib_a64l.c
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

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const char g_a64_digits[] =
  "./0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz";

static char g_l64a_buf[7];

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: a64l
 *
 * Description:
 *   Convert a radix-64 ASCII string (up to 6 characters, least-significant
 *   digit first) to a signed 32-bit integer value sign-extended to long.
 *
 * Input Parameters:
 *   s - Radix-64 ASCII string using the alphabet [./0-9A-Za-z].
 *
 * Returned Value:
 *   The decoded long value (0 if s is NULL or empty).
 *
 ****************************************************************************/

long a64l(FAR const char *s)
{
  uint32_t value = 0;
  int shift = 0;
  int i;

  if (s == NULL)
    {
      return 0;
    }

  for (i = 0; i < 6 && s[i] != '\0'; i++)
    {
      unsigned char c = (unsigned char)s[i];
      uint32_t digit;

      if (c >= '.' && c <= '9')
        {
          digit = c - '.';
        }
      else if (c >= 'A' && c <= 'Z')
        {
          digit = c - 'A' + 12;
        }
      else if (c >= 'a' && c <= 'z')
        {
          digit = c - 'a' + 38;
        }
      else
        {
          break;
        }

      value |= digit << shift;
      shift += 6;
    }

  return (long)(int32_t)value;
}

/****************************************************************************
 * Name: l64a
 *
 * Description:
 *   Convert the low 32 bits of 'value' to a radix-64 ASCII string in a
 *   static buffer (up to 6 characters, least-significant digit first).
 *
 * Input Parameters:
 *   value - Integer value to encode.
 *
 * Returned Value:
 *   Pointer to a static NUL-terminated radix-64 string ("" if value is 0).
 *
 ****************************************************************************/

FAR char *l64a(long value)
{
  uint32_t v = (uint32_t)value;
  int i = 0;

  while (v != 0 && i < 6)
    {
      g_l64a_buf[i++] = g_a64_digits[v & 0x3f];
      v >>= 6;
    }

  g_l64a_buf[i] = '\0';
  return g_l64a_buf;
}
