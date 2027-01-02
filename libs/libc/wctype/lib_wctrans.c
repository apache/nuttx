/****************************************************************************
 * libs/libc/wctype/lib_wctrans.c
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
#include <wctype.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The values of wctrans_t.  0 is not valid. */

#define WCT_TOLOWER 1
#define WCT_TOUPPER 2

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wctrans
 *
 * Description:
 *   Return the mapping named by property, "tolower" or "toupper", for use
 *   with towctrans(), or 0 if there is no such mapping.
 *
 ****************************************************************************/

wctrans_t wctrans(FAR const char *property)
{
  if (strcmp(property, "tolower") == 0)
    {
      return WCT_TOLOWER;
    }
  else if (strcmp(property, "toupper") == 0)
    {
      return WCT_TOUPPER;
    }

  return 0;
}

/****************************************************************************
 * Name: towctrans
 *
 * Description:
 *   Map wc with a mapping from wctrans().  wc is returned unchanged if desc
 *   is not a valid mapping.
 *
 ****************************************************************************/

wint_t towctrans(wint_t wc, wctrans_t desc)
{
  switch (desc)
    {
      case WCT_TOLOWER:
        return towlower(wc);

      case WCT_TOUPPER:
        return towupper(wc);

      default:
        return wc;
    }
}
