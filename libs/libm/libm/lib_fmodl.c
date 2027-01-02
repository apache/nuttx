/****************************************************************************
 * libs/libm/libm/lib_fmodl.c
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

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include <math.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_HAVE_LONG_DOUBLE
long double fmodl(long double x, long double div)
{
  long double ax = fabsl(x);
  long double ay = fabsl(div);
  long double t;
  int e;

  if (isnan(x) || isnan(div) || isinf(x) || div == 0.0L)
    {
      return (x * div) / (x * div);
    }

  if (ax < ay)
    {
      return x;
    }

  /* Long division like in remquol(): every subtraction is exact, while
   * x / div is rounded and may even exceed the next integer.
   */

  e = ilogbl(ax) - ilogbl(ay);
  for (t = scalbnl(ay, e); e >= 0; e--)
    {
      if (ax >= t)
        {
          ax -= t;
        }

      t *= 0.5L;
    }

  return copysignl(ax, x);
}
#endif
