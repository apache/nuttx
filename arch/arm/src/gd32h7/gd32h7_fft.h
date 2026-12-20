/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_fft.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_FFT_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_FFT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_FFT

/****************************************************************************
 * Name: gd32_fft_register
 *
 * Description:
 *   Register the FFT accelerator of the GD32H77x/78x as the FFT device at
 *   path, for example "/dev/fft0".  Use it with MATHIOC_FFT_CALC and a
 *   struct fft_calc_s:
 *
 *   - bitwidth must be 32: the data are IEEE-754 single precision floats.
 *     fft.h does not define a sample of 8 or 16 bits, so those widths
 *     return -ENOTSUP;
 *   - real: the input holds fft_length floats; otherwise it holds
 *     fft_length complex values, interleaved {re, im};
 *   - both buffers are 4-byte aligned and may overlap.  The hardware uses
 *     them in place when they are in the AXI SRAM and 32-byte aligned, and
 *     the driver copies them otherwise.
 *
 *   type MATH_FFT, fft_length 16, 32, ..., 4096:
 *
 *   - X_k = sum over n of x_n exp(-2 pi i n k / N), not scaled;
 *   - inverse: x_n = 1/N sum over k of X_k exp(2 pi i n k / N);
 *   - the output always holds fft_length complex values, interleaved
 *     {re, im} (2 * fft_length floats), also for a real input.
 *
 *   type MATH_DCT_TYPE_2, _3 or _4, fft_length 8, 16, ..., 2048, not
 *   scaled, as defined in https://en.wikipedia.org/wiki/
 *   Discrete_cosine_transform:
 *
 *   - DCT-II:  X_k = sum over n of x_n cos(pi / N (n + 1/2) k);
 *   - DCT-III: X_k = x_0 / 2 + sum over n >= 1 of
 *              x_n cos(pi / N n (k + 1/2));
 *   - DCT-IV:  X_k = sum over n of x_n cos(pi / N (n + 1/2) (k + 1/2));
 *   - inverse is the inverse of the chosen type, so that the inverse of
 *     the forward transform gives the input back: 2/N DCT-III for DCT-II,
 *     2/N DCT-II for DCT-III and 2/N DCT-IV for DCT-IV;
 *   - the output has the layout of the input: fft_length floats for a real
 *     input; for a complex input fft_length complex values, interleaved
 *     {re, im}, the DCT of the real parts and the DCT of the imaginary
 *     parts.
 *
 *   A length that is not a power of two, a NULL or misaligned buffer
 *   returns -EINVAL; a length out of range or an unknown type returns
 *   -ENOTSUP.  An FFT of more than 1024 points with overlapping buffers
 *   and a DCT allocate a scratch buffer and may return -ENOMEM.
 *
 * Input Parameters:
 *   path - The path of the device
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_fft_register(FAR const char *path);

#endif /* CONFIG_GD32H7_FFT */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_FFT_H */
