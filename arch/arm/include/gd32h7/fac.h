/****************************************************************************
 * arch/arm/include/gd32h7/fac.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_FAC_H
#define __ARCH_ARM_INCLUDE_GD32H7_FAC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* ioctl commands of the filter arithmetic accelerator (FAC), /dev/fac.
 *
 * The FAC computes an FIR or an IIR filter (direct form 1) in hardware:
 *
 *   FIR: y[n] = 2^gain * sum(k = 0..nb-1) b[k] * x[n-k]
 *   IIR: y[n] = 2^gain * (sum(k = 0..nb-1) b[k] * x[n-k] +
 *                         sum(k = 1..na) a[k-1] * y[n-k])
 *
 * Note the sign of the feedback term: a[] holds the feedback coefficients
 * as they are added, the negated denominator of the usual transfer
 * function.  The samples and the coefficients are either q1.15 (int16_t)
 * or IEEE-754 single precision (float), see struct fac_config_s.
 *
 * Usage: FACIOC_CONFIGURE, FACIOC_LOADCOEFFS, optionally FACIOC_PRELOAD,
 * FACIOC_START, then FACIOC_PROCESS as often as needed, and FACIOC_STOP.
 * The filter keeps its state (the last samples) between FACIOC_PROCESS
 * calls; FACIOC_STOP drops it, and a new FACIOC_START begins from an empty
 * history with the same coefficients.
 */

#define _FACIOCBASE          (0xa0)

#define _FACIOCVALID(c)      (_IOC_TYPE(c) == _FACIOCBASE)
#define _FACIOC(nr)          _IO(_FACIOCBASE, nr)
#define _FACIOCR(nr, t)      _IOR(_FACIOCBASE, nr, t)
#define _FACIOCW(nr, t)      _IOW(_FACIOCBASE, nr, t)
#define _FACIOCWR(nr, t)     _IOWR(_FACIOCBASE, nr, t)

/* Set the filter type, the sample format and the buffer layout; stops a
 * running filter.  Argument: FAR const struct fac_config_s *.
 */

#define FACIOC_CONFIGURE     _FACIOCW(1, struct fac_config_s)

/* Load the coefficients b[0..nb-1] and, for an IIR filter, a[0..na-1].
 * Argument: FAR const struct fac_coeffs_s *.
 */

#define FACIOC_LOADCOEFFS    _FACIOCW(2, struct fac_coeffs_s)

/* Preload the oldest input samples (FAC_BUFFER_X0, up to nb) or the
 * previous outputs of an IIR filter (FAC_BUFFER_Y, up to na, oldest
 * first) before FACIOC_START.  The filter computes an output only when
 * X0 holds nb samples: without a preload the first output is y[nb-1].
 * Preload nb - 1 zeros in X0 (and na zeros in Y for an IIR) to get y[0]
 * from the first input and one output for every input.
 * Argument: FAR const struct fac_preload_s *.
 */

#define FACIOC_PRELOAD       _FACIOCW(3, struct fac_preload_s)

/* Start and stop the filter.  No argument. */

#define FACIOC_START         _FACIOC(4)
#define FACIOC_STOP          _FACIOC(5)

/* Feed input samples and collect output samples.
 * Argument: FAR struct fac_process_s *.
 */

#define FACIOC_PROCESS       _FACIOCWR(6, struct fac_process_s)

/* Read the error flags (FAC_STATUS_*) of the accelerator.
 * Argument: FAR uint32_t *.
 */

#define FACIOC_GETSTATUS     _FACIOCR(7, uint32_t)

/* Filter types (struct fac_config_s func) */

#define FAC_FUNC_FIR         0     /* Convolution, FIR filter */
#define FAC_FUNC_IIR         1     /* IIR filter, direct form 1 */

/* Sample formats (struct fac_config_s format) */

#define FAC_FORMAT_Q15       0     /* int16_t, q1.15 */
#define FAC_FORMAT_FLOAT     1     /* float, IEEE-754 single precision */

/* Buffers that FACIOC_PRELOAD can fill */

#define FAC_BUFFER_X0        0     /* Input samples */
#define FAC_BUFFER_Y         1     /* Previous outputs (IIR) */

/* Error flags returned by FACIOC_GETSTATUS.  The hardware clears them when
 * the filter is stopped or configured again.
 */

#define FAC_STATUS_OVERFLOW  (1 << 8)  /* Input written while X0 was full */
#define FAC_STATUS_UNDERFLOW (1 << 9)  /* Output read while Y was empty */
#define FAC_STATUS_SATURATE  (1 << 10) /* Accumulator wrapped (q4.22) */
#define FAC_STATUS_GAINSAT   (1 << 11) /* Gain saturated the output */

/* Limits of the local memory of 256 words, which holds the coefficients
 * (nb + na), the input buffer (nb + x0extra) and the output buffer
 * (na + yextra).
 */

#define FAC_MEMORY_WORDS     256
#define FAC_FIR_MAXTAPS      127
#define FAC_IIR_MAXTAPS      64

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct fac_config_s
{
  uint8_t func;       /* FAC_FUNC_FIR or FAC_FUNC_IIR */
  uint8_t format;     /* FAC_FORMAT_Q15 or FAC_FORMAT_FLOAT */
  uint8_t nb;         /* Feed-forward taps: FIR 2..127, IIR 2..64 */
  uint8_t na;         /* Feedback taps: IIR 1..nb-1, FIR 0 */
  uint8_t gain;       /* Output gain 2^gain, 0..7 */
  bool    clip;       /* Saturate the q1.15 output instead of wrapping */
  uint8_t x0extra;    /* Free input words beyond nb, at least 1 */
  uint8_t yextra;     /* Free output words beyond na, at least 1 */
};

struct fac_coeffs_s
{
  FAR const void *b;  /* nb coefficients, b[0] first */
  FAR const void *a;  /* na coefficients, a[0] first; NULL for an FIR */
};

struct fac_preload_s
{
  uint8_t buffer;     /* FAC_BUFFER_X0 or FAC_BUFFER_Y */
  uint8_t count;      /* Number of samples */
  FAR const void *data;
};

struct fac_process_s
{
  FAR const void *in; /* Input samples */
  size_t ninput;      /* Number of input samples */
  FAR void *out;      /* Room for the output samples */
  size_t noutput;     /* Number of output samples that fit in out */

  /* Returned by the driver */

  size_t inused;      /* Input samples taken by the filter */
  size_t outdone;     /* Output samples stored in out */
};

#endif /* __ARCH_ARM_INCLUDE_GD32H7_FAC_H */
