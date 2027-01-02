/****************************************************************************
 * libs/libm/libm/lib_fmodf.c
 *
 * SPDX-License-Identifier: ISC
 * SPDX-FileCopyrightText: 2012 Gregory Nutt.
 * SPDX-FileCopyrightText: 2009, 2011 Nick Johnson
 * SPDX-FileContributor: Darcy Gong
 * SPDX-FileContributor: Nick Johnson <nickbjohnson4224 at gmail.com>
 *
 * It derives from the Rhombus OS math library by Nick Johnson which has
 * a compatible, MIT-style license:
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <math.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

float fmodf(float x, float div)
{
  float ax = fabsf(x);
  float ay = fabsf(div);
  float t;
  int e;

  if (isnan(x) || isnan(div) || isinf(x) || div == 0.0F)
    {
      return (x * div) / (x * div);
    }

  if (ax < ay)
    {
      return x;
    }

  /* Long division like in remquof(): every subtraction is exact, while
   * x / div is rounded and may even exceed the next integer.
   */

  e = ilogbf(ax) - ilogbf(ay);
  for (t = scalbnf(ay, e); e >= 0; e--)
    {
      if (ax >= t)
        {
          ax -= t;
        }

      t *= 0.5F;
    }

  return copysignf(ax, x);
}
