/****************************************************************************
 * libs/libm/libm/lib_pow.c
 *
 * SPDX-License-Identifier: ISC
 * SPDX-FileCopyrightText: 2012 Gregory Nutt.
 * SPDX-FileCopyrightText: 2009, 2010 Nick Johnson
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

#ifdef CONFIG_HAVE_DOUBLE
double pow(double b, double e)
{
  double n;

  if (e == 0.0)
    {
      return 1.0;
    }

  if (b > 0.0)
    {
      return exp(e * log(b));
    }

  if (b < 0.0)
    {
      /* A negative base needs an integer exponent */

      if (modf(e, &n) != 0.0)
        {
          return NAN;
        }

      /* The sign depends on whether the exponent is odd */

      if (modf(e / 2.0, &n) == 0.0)
        {
          return exp(e * log(fabs(b)));
        }
      else
        {
          return -exp(e * log(fabs(b)));
        }
    }

  if (b == 0.0)
    {
      return e < 0.0 ? INFINITY : 0.0;
    }

  return b;  /* NaN */
}
#endif
