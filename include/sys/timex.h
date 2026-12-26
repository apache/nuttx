/****************************************************************************
 * include/sys/timex.h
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

#ifndef __INCLUDE_SYS_TIMEX_H
#define __INCLUDE_SYS_TIMEX_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <sys/time.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Mode codes (timex.mode) */

#define ADJ_OFFSET            0x0001 /* time offset */
#define ADJ_FREQUENCY         0x0002 /* frequency offset */
#define ADJ_MAXERROR          0x0004 /* maximum time error */
#define ADJ_ESTERROR          0x0008 /* estimated time error */
#define ADJ_STATUS            0x0010 /* clock status */
#define ADJ_TIMECONST         0x0020 /* pll time constant */
#define ADJ_TAI               0x0080 /* set TAI offset */
#define ADJ_SETOFFSET         0x0100 /* add 'time' to current time */
#define ADJ_MICRO             0x1000 /* select microsecond resolution */
#define ADJ_NANO              0x2000 /* select nanosecond resolution */
#define ADJ_TICK              0x4000 /* tick value */
#define ADJ_OFFSET_SINGLESHOT 0x8001 /* old-fashioned adjtime */
#define ADJ_OFFSET_SS_READ    0xa001 /* read-only adjtime */

/* Status codes (timex.status) */

#define STA_PLL               0x0001 /* enable PLL updates (rw) */
#define STA_PPSFREQ           0x0002 /* enable PPS freq discipline (rw) */
#define STA_PPSTIME           0x0004 /* enable PPS time discipline (rw) */
#define STA_FLL               0x0008 /* select frequency-lock mode (rw) */
#define STA_INS               0x0010 /* insert leap (rw) */
#define STA_DEL               0x0020 /* delete leap (rw) */
#define STA_UNSYNC            0x0040 /* clock unsynchronized (rw) */
#define STA_FREQHOLD          0x0080 /* hold frequency (rw) */
#define STA_PPSSIGNAL         0x0100 /* PPS signal present (ro) */
#define STA_PPSJITTER         0x0200 /* PPS signal jitter exceeded (ro) */
#define STA_PPSWANDER         0x0400 /* PPS signal wander exceeded (ro) */
#define STA_PPSERROR          0x0800 /* PPS signal calibration error (ro) */
#define STA_CLOCKERR          0x1000 /* clock hardware fault (ro) */
#define STA_NANO              0x2000 /* resolution (0 = us, 1 = ns) (ro) */
#define STA_MODE              0x4000 /* mode (0 = PLL, 1 = FLL) (ro) */
#define STA_CLK               0x8000 /* clock source (0 = A, 1 = B) (ro) */

#define STA_RONLY (STA_PPSSIGNAL | STA_PPSJITTER | STA_PPSWANDER | \
                   STA_PPSERROR | STA_CLOCKERR | STA_NANO | STA_MODE | \
                   STA_CLK)

/* Clock states: the value that a successful clock_adjtime() returns */

#define TIME_OK               0      /* clock synchronized, no leap second */
#define TIME_INS              1      /* insert leap second */
#define TIME_DEL              2      /* delete leap second */
#define TIME_OOP              3      /* leap second in progress */
#define TIME_WAIT             4      /* leap second has occurred */
#define TIME_ERROR            5      /* clock not synchronized */
#define TIME_BAD              TIME_ERROR

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct timex
{
  unsigned int modes;  /* mode selector */
  long offset;         /* time offset (usec) */
  long freq;           /* frequency offset (scaled ppm) */
  long maxerror;       /* maximum error (usec) */
  long esterror;       /* estimated error (usec) */
  int status;          /* clock command/status */
  long constant;       /* pll time constant */
  long precision;      /* clock precision (usec) (read only) */
  long tolerance;      /* clock frequency tolerance (ppm) (read only) */
  struct timeval time; /* (read only, except for ADJ_SETOFFSET) */
  long tick;           /* (modified) usecs between clock ticks */
  long ppsfreq;        /* pps frequency (scaled ppm) (ro) */
  long jitter;         /* pps jitter (us) (ro) */
  int shift;           /* interval duration (s) (shift) (ro) */
  long stabil;         /* pps stability (scaled ppm) (ro) */
  long jitcnt;         /* jitter limit exceeded (ro) */
  long calcnt;         /* calibration intervals (ro) */
  long errcnt;         /* calibration errors (ro) */
  long stbcnt;         /* stability limit exceeded (ro) */
  int tai;             /* TAI offset (ro) */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: clock_adjtime
 *
 * Description:
 *   Adjust the frequency and/or phase of a clock.
 *   This function allows the adjustment of the frequency and/or phase of a
 *   specified clock. It can be used to synchronize the clock with an
 *   external time source or to apply a frequency offset.
 *
 * Input Parameters:
 *   clk_id - The identifier of the clock to be adjusted. This is typically
 *            one of the predefined clock IDs such as CLOCK_REALTIME,
 *            CLOCK_MONOTONIC, or CLOCK_BOOTTIME.
 *
 *   buf    - A pointer to a `timex` structure that specifies the adjustment
 *            parameters. This structure includes fields for the frequency
 *            adjustment (`freq`), the maximum frequency error (`maxerror`),
 *            the estimated error (`esterror`), the phase offset (`offset`),
 *            and flags to indicate the type of adjustment (`status`).
 *
 * Returned Value:
 *            Return On success, the function returns 0. On error, it returns
 *            -1 and sets 'errno` to indicate the specific error that
 *            occurred.
 *
 ****************************************************************************/

#ifdef CONFIG_CLOCK_ADJTIME
int clock_adjtime(clockid_t clk_id, FAR struct timex *buf);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __INCLUDE_SYS_TIMEX_H */
