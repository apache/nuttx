/****************************************************************************
 * libs/libm/libm/lib_powf.c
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

#include <math.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

float powf(float b, float e)
{
  float n;

  if (e == 0.0f)
    {
      return 1.0f;
    }

  if (b > 0.0f)
    {
      return expf(e * logf(b));
    }

  if (b < 0.0f)
    {
      /* A negative base needs an integer exponent */

      if (modff(e, &n) != 0.0f)
        {
          return NAN_F;
        }

      /* The sign depends on whether the exponent is odd */

      if (modff(e / 2.0f, &n) == 0.0f)
        {
          return expf(e * logf(fabsf(b)));
        }
      else
        {
          return -expf(e * logf(fabsf(b)));
        }
    }

  if (b == 0.0f)
    {
      return e < 0.0f ? INFINITY_F : 0.0f;
    }

  return b;  /* NaN */
}
