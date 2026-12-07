/****************************************************************************
 * libs/libc/time/lib_calendar2utc.c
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
#include <time.h>
#include <nuttx/debug.h>

#include <nuttx/clock.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  clock_gregorian2utc, clock_julian2utc
 *
 * Description:
 *    UTC conversion routines.  These conversions are based
 *    on algorithms from p. 604 of Seidelman, P. K. 1992.
 *    Explanatory Supplement to the Astronomical Almanac.
 *    University Science Books, Mill Valley.
 *
 ****************************************************************************/

#ifdef CONFIG_GREGORIAN_TIME
static time_t clock_gregorian2utc(int year, int month, int day)
{
  int temp;

  /* temp = (month - 14)/12; */

  temp = (month <= 2 ? -1:0);

  return (1461 * (year + 4800 + temp)) / 4
    + (367 * (month - 2 - 12 * temp)) / 12
    - (3 * ((year + 4900 + temp) / 100)) / 4 + day - 32075;
}

#ifdef CONFIG_JULIAN_TIME
static time_t clock_julian2utc(int year, int month, int day)
{
  return 367 * year
    - (7 * (year + 5001 + (month - 9) / 7)) / 4
    + (275 * month) / 9
    + day + 1729777;
}
#endif /* CONFIG_JULIAN_TIME */
#endif /* CONFIG_GREGORIAN_TIME */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  clock_calendar2utc
 *
 * Description:
 *    Calendar/UTC conversion based on algorithms from p. 604
 *    of Seidelman, P. K. 1992.  Explanatory Supplement to
 *    the Astronomical Almanac.  University Science Books,
 *    Mill Valley.
 *
 ****************************************************************************/

#ifdef CONFIG_GREGORIAN_TIME
time_t clock_calendar2utc(int year, int month, int day)
{
  int dyear;
#ifdef CONFIG_JULIAN_TIME
  bool isgreg;
#endif /* CONFIG_JULIAN_TIME */

  /* Correct year & month ranges.  Input month is 0-based (0-11); shift
   * into 1-based range 1-12 for the Seidelman formulas.
   */

  dyear = month / MONSPERYEAR;
  month -= MONSPERYEAR * dyear;
  year += dyear;

  if (month < 0)
    {
      month += MONSPERYEAR;
      year -= 1;
    }

  month += 1;

#ifdef CONFIG_JULIAN_TIME
  /* Determine which calendar to use */

  if (year > GREG_YEAR)
    {
      isgreg = true;
    }
  else if (year < GREG_YEAR)
    {
      isgreg = false;
    }
  else if (month > GREG_MONTH)
    {
      isgreg = true;
    }
  else if (month < GREG_MONTH)
    {
      isgreg = false;
    }
  else
    {
      isgreg = (day >= GREG_DAY);
    }

  /* Calculate and return date */

  if (isgreg)
    {
      return clock_gregorian2utc(year, month, day) - JD_OF_EPOCH;
    }
  else
    {
      return clock_julian2utc (year, month, day) - JD_OF_EPOCH;
    }

#else /* CONFIG_JULIAN_TIME */

  return clock_gregorian2utc(year, month, day) - JD_OF_EPOCH;

#endif /* CONFIG_JULIAN_TIME */
}
#else

static int clock_leapyears(int year)
{
  int y = year - 1;
  int div4;
  int div100;
  int div400;

  div4   = y >= 0 ? y / 4 : -((-y + 3) / 4);
  div100 = y >= 0 ? y / 100 : -((-y + 99) / 100);
  div400 = y >= 0 ? y / 400 : -((-y + 399) / 400);

  return div4 - div100 + div400;
}

time_t clock_calendar2utc(int year, int month, int day)
{
  time_t days;
  int dyear;

  /* Normalize 0-based month into 0-11 and carry into year */

  dyear  = month / MONSPERYEAR;
  month -= MONSPERYEAR * dyear;
  year  += dyear;
  if (month < 0)
    {
      month += MONSPERYEAR;
      year  -= 1;
    }

  /* Years since epoch in units of days (ignoring leap years). */

  days = (time_t)(year - EPOCH_YEAR) * DAYSPERNYEAR;

  /* Add in the exact Gregorian leap days between EPOCH_YEAR and year. */

  days += clock_leapyears(year) - clock_leapyears(EPOCH_YEAR);

  /* Add in the days up to the beginning of this month. */

  days += clock_daysbeforemonth(month, clock_isleapyear(year));

  /* Add in the days since the beginning of this month (days are 1-based). */

  days += day - 1;

  return days;
}
#endif /* CONFIG_GREGORIAN_TIME */
