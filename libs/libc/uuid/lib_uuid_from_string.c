/****************************************************************************
 * libs/libc/uuid/lib_uuid_from_string.c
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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <uuid.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int uuid_hexval(char ch)
{
  if (ch >= '0' && ch <= '9')
    {
      return ch - '0';
    }

  if (ch >= 'a' && ch <= 'f')
    {
      return ch - 'a' + 10;
    }

  if (ch >= 'A' && ch <= 'F')
    {
      return ch - 'A' + 10;
    }

  return -1;
}

static bool uuid_parse_hex(FAR const char *s, size_t count,
                           FAR uint32_t *out)
{
  uint32_t val = 0;
  size_t i;

  for (i = 0; i < count; i++)
    {
      int d = uuid_hexval(s[i]);

      if (d < 0)
        {
          return false;
        }

      val = (val << 4) | (uint32_t)d;
    }

  *out = val;
  return true;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * uuid_from_string
 *
 * Description:
 *   convert a string representation of an UUID into a binary representation.
 *
 * See also:
 *   http://www.opengroup.org/onlinepubs/009629399/uuid_from_string.htm
 *
 ****************************************************************************/

void uuid_from_string(FAR const char *s, FAR uuid_t *u, FAR uint32_t *status)
{
  uuid_t tmp;
  uint32_t val;
  size_t i;
  int n;

  /* Short-circuit 2 special cases: NULL pointer and empty string. */

  if (s == NULL || *s == '\0')
    {
      uuid_create_nil(u, status);
      return;
    }

  /* Assume the worst. */

  if (status != NULL)
    {
      *status = uuid_s_invalid_string_uuid;
    }

  /* The UUID string representation has a fixed length and hyphens at
   * offsets 8, 13, 18, and 23:
   *  01234567-89ab-cdef-0123-456789abcdef
   */

  if (strnlen(s, UUID_STR_LEN + 1) != UUID_STR_LEN ||
      s[8] != '-' || s[13] != '-' || s[18] != '-' || s[23] != '-')
    {
      return;
    }

  if (!uuid_parse_hex(&s[0], 8, &tmp.time_low) ||
      !uuid_parse_hex(&s[9], 4, &val))
    {
      return;
    }

  tmp.time_mid = (uint16_t)val;
  if (!uuid_parse_hex(&s[14], 4, &val))
    {
      return;
    }

  tmp.time_hi_and_version = (uint16_t)val;
  if (!uuid_parse_hex(&s[19], 2, &val))
    {
      return;
    }

  tmp.clock_seq_hi_and_reserved = (uint8_t)val;
  if (!uuid_parse_hex(&s[21], 2, &val))
    {
      return;
    }

  tmp.clock_seq_low = (uint8_t)val;
  for (i = 0; i < sizeof(tmp.node); i++)
    {
      if (!uuid_parse_hex(&s[24 + i * 2], 2, &val))
        {
          return;
        }

      tmp.node[i] = (uint8_t)val;
    }

  if (u != NULL)
    {
      *u = tmp;
    }

  /* We have a successful scan. Check semantics... */

  n = tmp.clock_seq_hi_and_reserved;
  if ((n & 0x80) != 0x00 && /* variant 0? */
      (n & 0xc0) != 0x80 && /* variant 1? */
      (n & 0xe0) != 0xc0)   /* variant 2? */
    {
      if (status != NULL)
        {
          *status = uuid_s_bad_version;
        }
    }
  else
    {
      if (status != NULL)
        {
          *status = uuid_s_ok;
        }
    }
}
