/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_fft.c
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

/* The FFT accelerator of the GD32H77x/78x computes a 32 to 1024 point
 * complex FFT or inverse FFT on IEEE-754 single precision numbers.  Its own
 * bus master reads the real parts and the imaginary parts from two separate
 * arrays (RESADDR and IMSADDR) and writes the result interleaved, {re, im},
 * at OSADDR.  The imaginary input can also be forced to zero, which serves
 * the real FFT.  The forward transform is not scaled, the inverse one is
 * scaled by 1/N.
 *
 * The math driver interface passes one input array: real samples, or
 * complex values interleaved like the output.  A complex input is split
 * into the two arrays in a bounce buffer.  A real input and the output are
 * used in place when they are in the AXI SRAM and aligned to a cache line,
 * and go through the bounce buffers otherwise: the DTCM is out of reach of
 * every bus master but the MDMA, and the other memories were not tested.
 *
 * The rest of the interface is built on the hardware transform, with the
 * FPU of the CPU:
 *
 * - FFT of 16 points: the even bins of the 32 point FFT of the input padded
 *   with zeros.  The inverse transform pads the spectrum the same way and
 *   doubles the result, to keep the 1/N scale.
 * - FFT of 2048 and 4096 points: decimation in time.  The hardware computes
 *   2 or 4 FFTs of 1024 points, each on every 2nd or 4th input sample, into
 *   the output buffer, and one radix-2 or radix-4 pass of the CPU combines
 *   them in place.  An input that overlaps the output is copied first.
 * - DCT-II, DCT-III and DCT-IV of N = 8 to 2048 points, each from one
 *   complex FFT of 2N points of the input padded with zeros, with a twiddle
 *   before (DCT-III and DCT-IV) and after (DCT-II and DCT-IV) the FFT.  The
 *   same formulas give the DCT of a complex input, which is the DCT of the
 *   real parts plus i times the DCT of the imaginary parts.
 *
 * The twiddle factors come from a rotation in double precision, which the
 * FPU of the Cortex-M7 computes in hardware, started from Taylor series:
 * the error after 4096 steps stays far below the single precision of the
 * data, and no table or math library is needed.
 *
 * The window function, the input down sampling and the loop buffer have no
 * counterpart in struct fft_calc_s and stay disabled.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <inttypes.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/cache.h>
#include <nuttx/clock.h>
#include <nuttx/compiler.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/math/fft.h>

#include "chip.h"
#include "arm_internal.h"
#include "gd32h7_fft.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_fft.h"

#ifdef CONFIG_GD32H7_FFT

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Lengths of the hardware transform */

#define FFT_MIN_POINTS     32
#define FFT_MAX_POINTS     1024

/* Lengths of the driver: struct fft_calc_s asks for FFTs of 16 to 4096
 * points and DCTs of 8 to 256 points.  A DCT of N points uses an FFT of 2N
 * points, so it comes up to 2048 points.
 */

#define FFT_MIN_LENGTH     16
#define FFT_MAX_LENGTH     4096
#define DCT_MIN_LENGTH     8
#define DCT_MAX_LENGTH     (FFT_MAX_LENGTH / 2)

#define FFT_PI             3.14159265358979323846

/* The datasheet gives no calculation time.  A 1024 point FFT has 5120
 * butterflies: even at 100 bus cycles each it ends in less than 2 ms at
 * 300 MHz.
 */

#define FFT_TIMEOUT        MSEC2TICK(100)

/* Wait for the bus master to go idle after the completion flag */

#define FFT_DMABSY_US      100

/* Memory that the FFT bus master is known to reach: the AXI SRAM, where the
 * GigaDevice demo keeps its buffers.
 */

#define FFT_DMA_START      GD32H7_AXISRAM_BASE
#define FFT_DMA_END        (GD32H7_AXISRAM_BASE + GD32H7_AXISRAM_SIZE)

#define FFT_INT_ALL        (FFT_CSR_CCIE | FFT_CSR_TAEIE)
#define FFT_FLAG_ALL       (FFT_CSR_CCF | FFT_CSR_TAEIF)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_fft_s
{
  struct fft_lowerhalf_s lower;   /* Must be the first member */
  mutex_t                lock;    /* One calculation at a time */
  sem_t                  done;    /* Posted by the interrupt */
  volatile uint32_t      status;  /* CSR seen by the interrupt */
  bool                   inuse;   /* True: registered */
};

/* cos and sin of an angle that grows by a constant step */

struct gd32_fft_rot_s
{
  double c;                       /* cos of the current angle */
  double s;                       /* sin of the current angle */
  double dc;                      /* cos of the step */
  double ds;                      /* sin of the step */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32_fft_calc(FAR struct fft_lowerhalf_s *lower,
                         FAR struct fft_calc_s *calc);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct fft_ops_s g_gd32_fft_ops =
{
  .calc = gd32_fft_calc,
};

static struct gd32_fft_s g_gd32_fft =
{
  .lower =
    {
      .ops = &g_gd32_fft_ops,
    },
  .lock = NXMUTEX_INITIALIZER,
  .done = SEM_INITIALIZER(0),
};

/* Bounce buffers in .bss, that is in the AXI SRAM.  The input holds the
 * real parts in its first half and the imaginary parts in its second half;
 * the output holds FFT_MAX_POINTS complex values.  The data are copied as
 * 32-bit words, bit for bit.
 */

static uint32_t g_fft_inbuf[2 * FFT_MAX_POINTS]
  aligned_data(ARCH_DCACHE_LINESIZE);
static uint32_t g_fft_outbuf[2 * FFT_MAX_POINTS]
  aligned_data(ARCH_DCACHE_LINESIZE);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_fft_dmaok
 *
 * Description:
 *   Return true when the FFT bus master can use the buffer in place: it is
 *   in the AXI SRAM and starts on a cache line.  The lengths of the data
 *   are multiples of the cache line, so the cache maintenance of an output
 *   buffer touches no other data.
 *
 ****************************************************************************/

static bool gd32_fft_dmaok(uintptr_t addr, size_t len)
{
  return (addr & (ARCH_DCACHE_LINESIZE - 1)) == 0 &&
         addr >= FFT_DMA_START && addr < FFT_DMA_END &&
         len <= FFT_DMA_END - addr;
}

/****************************************************************************
 * Name: gd32_fft_overlap
 ****************************************************************************/

static bool gd32_fft_overlap(uintptr_t a, size_t alen,
                             uintptr_t b, size_t blen)
{
  return a < b + blen && b < a + alen;
}

/****************************************************************************
 * Name: gd32_fft_sincos
 *
 * Description:
 *   cos(a) and sin(a) in double precision from their Taylor series.  The
 *   driver only asks for |a| <= pi / 16, where the terms past the tenth are
 *   below 1e-30.
 *
 ****************************************************************************/

static void gd32_fft_sincos(double a, FAR double *c, FAR double *s)
{
  double a2 = a * a;
  double tc = 1.0;
  double ts = a;
  int i;

  *c = tc;
  *s = ts;
  for (i = 1; i <= 10; i++)
    {
      tc *= -a2 / (double)((2 * i - 1) * (2 * i));
      ts *= -a2 / (double)((2 * i) * (2 * i + 1));
      *c += tc;
      *s += ts;
    }
}

/****************************************************************************
 * Name: gd32_fft_rot_init / gd32_fft_rot_next
 *
 * Description:
 *   Start a rotation at the angle start, then advance it by step.  The
 *   rounding error grows by about 1e-16 per step.
 *
 ****************************************************************************/

static void gd32_fft_rot_init(FAR struct gd32_fft_rot_s *rot,
                              double start, double step)
{
  gd32_fft_sincos(start, &rot->c, &rot->s);
  gd32_fft_sincos(step, &rot->dc, &rot->ds);
}

static void gd32_fft_rot_next(FAR struct gd32_fft_rot_s *rot)
{
  double c = rot->c * rot->dc - rot->s * rot->ds;

  rot->s = rot->s * rot->dc + rot->c * rot->ds;
  rot->c = c;
}

/****************************************************************************
 * Name: gd32_fft_reset
 *
 * Description:
 *   Reset the FFT through the RCU.  This also stops the bus master after a
 *   timeout or an access error.
 *
 ****************************************************************************/

static void gd32_fft_reset(void)
{
  modifyreg32(GD32H7_RCU_AHB2RST, 0, RCU_AHB2RST_FFTRST);
  modifyreg32(GD32H7_RCU_AHB2RST, RCU_AHB2RST_FFTRST, 0);
}

/****************************************************************************
 * Name: gd32_fft_interrupt
 *
 * Description:
 *   Completion or transfer access error.  Disable both interrupts and clear
 *   the flags by writing them back as one, like the GigaDevice library.
 *
 ****************************************************************************/

static int gd32_fft_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct gd32_fft_s *priv = arg;
  uint32_t csr = getreg32(GD32H7_FFT_CSR);

  if ((csr & FFT_FLAG_ALL) != 0)
    {
      putreg32(csr & ~FFT_INT_ALL, GD32H7_FFT_CSR);
      priv->status = csr;
      nxsem_post(&priv->done);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_fft_hw
 *
 * Description:
 *   Run one hardware transform of n = 32 to 1024 points.  re and im (zero
 *   for a real input) are the input arrays, dst the output of n complex
 *   values; all three are where the bus master reaches them.
 *
 ****************************************************************************/

static int gd32_fft_hw(FAR struct gd32_fft_s *priv, uintptr_t re,
                       uintptr_t im, uintptr_t dst, size_t n,
                       bool inverse)
{
  size_t   outlen = 2 * n * sizeof(uint32_t);
  size_t   i;
  uint32_t numpt;
  uint32_t csr;
  int      ret;

  for (numpt = 0; ((size_t)FFT_MIN_POINTS << numpt) < n; numpt++)
    {
    }

  up_clean_dcache(re, re + n * sizeof(uint32_t));
  if (im != 0)
    {
      up_clean_dcache(im, im + n * sizeof(uint32_t));
    }

  /* Output: no cache line of it may be written back during the transfer.
   * This comes after the copy of the input, which may share its memory.
   */

  up_invalidate_dcache(dst, dst + outlen);

  /* Start from the reset state, with the clock on for the calculation
   * only.
   */

  modifyreg32(GD32H7_RCU_AHB2EN, 0, RCU_AHB2EN_FFTEN);
  gd32_fft_reset();

  putreg32(0, GD32H7_FFT_LOOPLEN);
  putreg32(0, GD32H7_FFT_WSADDR);
  putreg32((uint32_t)re, GD32H7_FFT_RESADDR);
  putreg32((uint32_t)im, GD32H7_FFT_IMSADDR);
  putreg32((uint32_t)dst, GD32H7_FFT_OSADDR);

  csr = FFT_CSR_NUMPT(numpt) | FFT_CSR_DOWNSAMP_1 | FFT_INT_ALL;
  csr |= im == 0 ? FFT_CSR_IMSEL_ZERO : FFT_CSR_IMSEL_MEMORY;
  if (inverse)
    {
      csr |= FFT_CSR_IFFTMODE;
    }

  priv->status = 0;
  nxsem_reset(&priv->done, 0);

  putreg32(csr, GD32H7_FFT_CSR);
  putreg32(csr | FFT_CSR_FFTEN, GD32H7_FFT_CSR);

  ret = nxsem_tickwait_uninterruptible(&priv->done, FFT_TIMEOUT);
  if (ret < 0)
    {
      _err("ERROR: FFT timeout, CSR %08" PRIx32 "\n",
           getreg32(GD32H7_FFT_CSR));
    }
  else if ((priv->status & FFT_CSR_TAEIF) != 0)
    {
      /* The bus master could not reach one of the buffers */

      _err("ERROR: FFT transfer access error, CSR %08" PRIx32 "\n",
           priv->status);
      ret = -EFAULT;
    }
  else
    {
      for (i = 0; (getreg32(GD32H7_FFT_CSR) & FFT_CSR_DMABSY) != 0; i++)
        {
          if (i >= FFT_DMABSY_US)
            {
              _err("ERROR: FFT bus master still busy\n");
              ret = -ETIMEDOUT;
              break;
            }

          up_udelay(1);
        }
    }

  gd32_fft_reset();
  modifyreg32(GD32H7_RCU_AHB2EN, RCU_AHB2EN_FFTEN, 0);

  if (ret < 0)
    {
      return ret;
    }

  up_invalidate_dcache(dst, dst + outlen);
  return OK;
}

/****************************************************************************
 * Name: gd32_fft_load
 *
 * Description:
 *   Fill the input bounce buffer with n points: point m is the input sample
 *   first + m * stride, or zero past the nsamples values of the input.  A
 *   real input fills the real parts only.
 *
 ****************************************************************************/

static void gd32_fft_load(FAR const float *in, size_t nsamples, bool real,
                          size_t first, size_t stride, size_t n)
{
  FAR const uint32_t *src = (FAR const uint32_t *)in;
  FAR uint32_t *re = g_fft_inbuf;
  FAR uint32_t *im = g_fft_inbuf + n;
  size_t idx = first;
  size_t cnt;
  size_t m;

  cnt = first < nsamples ? (nsamples - first + stride - 1) / stride : 0;
  if (cnt > n)
    {
      cnt = n;
    }

  if (real)
    {
      for (m = 0; m < cnt; m++, idx += stride)
        {
          re[m] = src[idx];
        }
    }
  else
    {
      for (m = 0; m < cnt; m++, idx += stride)
        {
          re[m] = src[2 * idx];
          im[m] = src[2 * idx + 1];
        }

      memset(&im[cnt], 0, (n - cnt) * sizeof(uint32_t));
    }

  memset(&re[cnt], 0, (n - cnt) * sizeof(uint32_t));
}

/****************************************************************************
 * Name: gd32_fft_combine
 *
 * Description:
 *   Last pass of a decimation in time FFT of n = 2048 or 4096 points.  x
 *   holds the n / 1024 FFTs of 1024 points, one after the other; the pass
 *   turns them into the FFT of n points in place.  The hardware already
 *   scaled each inverse FFT by 1/1024; this pass scales by the rest.
 *
 ****************************************************************************/

static void gd32_fft_combine(FAR float *x, size_t n, bool inverse)
{
  struct gd32_fft_rot_s rot;
  const size_t m = FFT_MAX_POINTS;
  const float sign = inverse ? 1.0f : -1.0f;
  float scale;
  size_t k;

  /* W^k = exp(sign i 2 pi k / n) */

  gd32_fft_rot_init(&rot, 0.0, 2.0 * FFT_PI / (double)n);

  if (n == 2 * m)
    {
      scale = inverse ? 0.5f : 1.0f;
      for (k = 0; k < m; k++, gd32_fft_rot_next(&rot))
        {
          FAR float *a = &x[2 * k];
          FAR float *b = &x[2 * (k + m)];
          float wr = (float)rot.c;
          float wi = sign * (float)rot.s;
          float tr = b[0] * wr - b[1] * wi;
          float ti = b[0] * wi + b[1] * wr;

          b[0] = (a[0] - tr) * scale;
          b[1] = (a[1] - ti) * scale;
          a[0] = (a[0] + tr) * scale;
          a[1] = (a[1] + ti) * scale;
        }

      return;
    }

  /* Radix 4: X[k + q m] = sum over r of W^(r k) (-sign i)^(r q) Y_r[k] */

  scale = inverse ? 0.25f : 1.0f;
  for (k = 0; k < m; k++, gd32_fft_rot_next(&rot))
    {
      FAR float *p0 = &x[2 * k];
      FAR float *p1 = &x[2 * (k + m)];
      FAR float *p2 = &x[2 * (k + 2 * m)];
      FAR float *p3 = &x[2 * (k + 3 * m)];
      double c2 = rot.c * rot.c - rot.s * rot.s;
      double s2 = 2.0 * rot.c * rot.s;
      float w1r = (float)rot.c;
      float w1i = sign * (float)rot.s;
      float w2r = (float)c2;
      float w2i = sign * (float)s2;
      float w3r = (float)(c2 * rot.c - s2 * rot.s);
      float w3i = sign * (float)(s2 * rot.c + c2 * rot.s);
      float a1r = p1[0] * w1r - p1[1] * w1i;
      float a1i = p1[0] * w1i + p1[1] * w1r;
      float a2r = p2[0] * w2r - p2[1] * w2i;
      float a2i = p2[0] * w2i + p2[1] * w2r;
      float a3r = p3[0] * w3r - p3[1] * w3i;
      float a3i = p3[0] * w3i + p3[1] * w3r;
      float b0r = p0[0] + a2r;
      float b0i = p0[1] + a2i;
      float b1r = p0[0] - a2r;
      float b1i = p0[1] - a2i;
      float b2r = a1r + a3r;
      float b2i = a1i + a3i;

      /* b3 = (a1 - a3) times -i for the FFT, times i for the inverse */

      float b3r = -sign * (a1i - a3i);
      float b3i = sign * (a1r - a3r);

      p0[0] = (b0r + b2r) * scale;
      p0[1] = (b0i + b2i) * scale;
      p1[0] = (b1r + b3r) * scale;
      p1[1] = (b1i + b3i) * scale;
      p2[0] = (b0r - b2r) * scale;
      p2[1] = (b0i - b2i) * scale;
      p3[0] = (b1r - b3r) * scale;
      p3[1] = (b1i - b3i) * scale;
    }
}

/****************************************************************************
 * Name: gd32_fft_run
 *
 * Description:
 *   FFT or inverse FFT of n = 16 to 4096 points into out, n complex values.
 *   The input holds nsamples <= n real samples or complex values; the points
 *   past them are zero.  The input may overlap the output.
 *
 ****************************************************************************/

static int gd32_fft_run(FAR struct gd32_fft_s *priv, FAR const float *in,
                        size_t nsamples, bool real, FAR float *out, size_t n,
                        bool inverse)
{
  FAR const float *src;
  FAR float *copy;
  FAR float *sub;
  uintptr_t re;
  uintptr_t dst;
  size_t    inlen = nsamples * sizeof(float) * (real ? 1 : 2);
  size_t    outlen;
  size_t    hn;
  size_t    i;
  float     scale;
  int       ret;

  if (n <= FFT_MAX_POINTS)
    {
      /* One hardware transform; 16 points are computed on 32 */

      hn = n < FFT_MIN_POINTS ? FFT_MIN_POINTS : n;
      outlen = 2 * hn * sizeof(float);

      /* A real input in place if it can be.  An input that overlaps the
       * output is copied first, since the order in which the FFT reads
       * and writes memory is not documented.
       */

      re = (uintptr_t)in;
      if (!real || nsamples != hn || !gd32_fft_dmaok(re, inlen) ||
          gd32_fft_overlap(re, inlen, (uintptr_t)out, outlen))
        {
          gd32_fft_load(in, nsamples, real, 0, 1, hn);
          re = (uintptr_t)g_fft_inbuf;
        }

      dst = (uintptr_t)g_fft_outbuf;
      if (hn == n && gd32_fft_dmaok((uintptr_t)out, outlen))
        {
          dst = (uintptr_t)out;
        }

      ret = gd32_fft_hw(priv, re, real ? 0 : re + hn * sizeof(uint32_t),
                        dst, hn, inverse);
      if (ret < 0)
        {
          return ret;
        }

      if (hn != n)
        {
          /* The even bins of the 32 point transform of the input padded
           * with zeros.  The hardware scaled an inverse by 1/32: x2.
           */

          src = (FAR const float *)g_fft_outbuf;
          scale = inverse ? 2.0f : 1.0f;
          for (i = 0; i < n; i++)
            {
              out[2 * i]     = src[4 * i] * scale;
              out[2 * i + 1] = src[4 * i + 1] * scale;
            }
        }
      else if (dst != (uintptr_t)out)
        {
          memcpy(out, g_fft_outbuf, outlen);
        }

      return OK;
    }

  /* Decimation in time: sub FFT r of the samples r, r + n / 1024, ...
   * into the r-th quarter (or half) of the output.
   */

  copy = NULL;
  if (gd32_fft_overlap((uintptr_t)in, inlen, (uintptr_t)out,
                       2 * n * sizeof(float)))
    {
      copy = kmm_malloc(inlen);
      if (copy == NULL)
        {
          return -ENOMEM;
        }

      memcpy(copy, in, inlen);
      in = copy;
    }

  outlen = 2 * FFT_MAX_POINTS * sizeof(float);
  ret = OK;
  for (i = 0; i < n / FFT_MAX_POINTS; i++)
    {
      sub = &out[2 * FFT_MAX_POINTS * i];
      gd32_fft_load(in, nsamples, real, i, n / FFT_MAX_POINTS,
                    FFT_MAX_POINTS);
      re = (uintptr_t)g_fft_inbuf;

      dst = (uintptr_t)g_fft_outbuf;
      if (gd32_fft_dmaok((uintptr_t)sub, outlen))
        {
          dst = (uintptr_t)sub;
        }

      ret = gd32_fft_hw(priv, re,
                        real ? 0 : re + FFT_MAX_POINTS * sizeof(uint32_t),
                        dst, FFT_MAX_POINTS, inverse);
      if (ret < 0)
        {
          break;
        }

      if (dst != (uintptr_t)sub)
        {
          memcpy(sub, g_fft_outbuf, outlen);
        }
    }

  kmm_free(copy);
  if (ret >= 0)
    {
      gd32_fft_combine(out, n, inverse);
    }

  return ret;
}

/****************************************************************************
 * Name: gd32_fft_dct
 *
 * Description:
 *   DCT-II, DCT-III or DCT-IV of N points, or the inverse of one, from the
 *   FFT Y of 2N points of the input padded with zeros.  With x the input
 *   and Y_j = Y[j mod 2N]:
 *
 *   DCT-II:  X_k = 1/2 (v_k Y_k + conj(v_k) Y_(2N-k)),
 *            v_k = exp(-i pi k / 2N);
 *   DCT-III: X_k = 1/2 (Y_k + Y_(2N-1-k)),
 *            the input weighted by exp(-i pi n / 2N), x_0 halved;
 *   DCT-IV:  X_k = 1/2 (u_k Y_k + conj(u_k) Y_(2N-1-k)),
 *            u_k = exp(-i pi (2k + 1) / 4N),
 *            the input weighted by exp(-i pi n / 2N).
 *
 *   The second term is the conjugate transform: for a real input it is the
 *   conjugate of the first, and for a complex input the sum is the DCT of
 *   the real parts plus i times the DCT of the imaginary parts.
 *
 ****************************************************************************/

static int gd32_fft_dct(FAR struct gd32_fft_s *priv,
                        FAR const struct fft_calc_s *calc)
{
  FAR const float *in = calc->input_data;
  FAR float *out = calc->output_data;
  FAR float *y;
  FAR float *z;
  struct gd32_fft_rot_s rot;
  fft_type type = calc->type;
  size_t   n = calc->fft_length;
  size_t   k;
  bool     real = calc->real;
  float    scale = 0.5f;
  int      ret;

  /* The inverse of DCT-II is 2/N DCT-III and the other way round; the
   * inverse of DCT-IV is 2/N DCT-IV.
   */

  if (calc->inverse)
    {
      if (type == MATH_DCT_TYPE_2)
        {
          type = MATH_DCT_TYPE_3;
        }
      else if (type == MATH_DCT_TYPE_3)
        {
          type = MATH_DCT_TYPE_2;
        }

      scale = 1.0f / (float)n;
    }

  /* Y: 2N complex values, then the weighted input: N complex values */

  y = kmm_memalign(ARCH_DCACHE_LINESIZE, 6 * n * sizeof(float));
  if (y == NULL)
    {
      return -ENOMEM;
    }

  z = &y[4 * n];

  if (type == MATH_DCT_TYPE_2)
    {
      ret = gd32_fft_run(priv, in, n, real, y, 2 * n, false);
    }
  else
    {
      gd32_fft_rot_init(&rot, 0.0, FFT_PI / (double)(2 * n));
      for (k = 0; k < n; k++, gd32_fft_rot_next(&rot))
        {
          float c = (float)rot.c;
          float s = (float)rot.s;
          float xr = real ? in[k] : in[2 * k];
          float xi = real ? 0.0f : in[2 * k + 1];

          if (k == 0 && type == MATH_DCT_TYPE_3)
            {
              xr *= 0.5f;
              xi *= 0.5f;
            }

          z[2 * k]     = xr * c + xi * s;
          z[2 * k + 1] = xi * c - xr * s;
        }

      ret = gd32_fft_run(priv, z, n, false, y, 2 * n, false);
    }

  if (ret < 0)
    {
      kmm_free(y);
      return ret;
    }

  if (type == MATH_DCT_TYPE_2)
    {
      gd32_fft_rot_init(&rot, 0.0, FFT_PI / (double)(2 * n));
    }
  else
    {
      gd32_fft_rot_init(&rot, FFT_PI / (double)(4 * n),
                        FFT_PI / (double)(2 * n));
    }

  for (k = 0; k < n; k++, gd32_fft_rot_next(&rot))
    {
      FAR const float *a = &y[2 * k];
      FAR const float *b;
      float c;
      float s;
      float xr;
      float xi;

      if (type == MATH_DCT_TYPE_2)
        {
          b = &y[2 * ((2 * n - k) & (2 * n - 1))];
        }
      else
        {
          b = &y[2 * (2 * n - 1 - k)];
        }

      if (type == MATH_DCT_TYPE_3)
        {
          xr = a[0] + b[0];
          xi = a[1] + b[1];
        }
      else
        {
          /* w a + conj(w) b with w = c - i s */

          c  = (float)rot.c;
          s  = (float)rot.s;
          xr = c * (a[0] + b[0]) + s * (a[1] - b[1]);
          xi = c * (a[1] + b[1]) - s * (a[0] - b[0]);
        }

      if (real)
        {
          out[k] = xr * scale;
        }
      else
        {
          out[2 * k]     = xr * scale;
          out[2 * k + 1] = xi * scale;
        }
    }

  kmm_free(y);
  return OK;
}

/****************************************************************************
 * Name: gd32_fft_calc
 *
 * Description:
 *   Run one FFT, DCT or inverse.  See gd32h7_fft.h for the formats.
 *
 ****************************************************************************/

static int gd32_fft_calc(FAR struct fft_lowerhalf_s *lower,
                         FAR struct fft_calc_s *calc)
{
  FAR struct gd32_fft_s *priv = (FAR struct gd32_fft_s *)lower;
  uintptr_t in;
  uintptr_t out;
  size_t    n;
  size_t    minlen;
  size_t    maxlen;
  int       ret;

  DEBUGASSERT(priv != NULL && calc != NULL);

  /* The hardware works on single precision floats only.  fft.h does not
   * say what a sample of 8 or 16 bits would be (integer, fixed point, half
   * float), so those widths are not supported.
   */

  if (calc->bitwidth != 32)
    {
      return -ENOTSUP;
    }

  switch (calc->type)
    {
      case MATH_FFT:
        minlen = FFT_MIN_LENGTH;
        maxlen = FFT_MAX_LENGTH;
        break;

      case MATH_DCT_TYPE_2:
      case MATH_DCT_TYPE_3:
      case MATH_DCT_TYPE_4:
        minlen = DCT_MIN_LENGTH;
        maxlen = DCT_MAX_LENGTH;
        break;

      default:
        return -ENOTSUP;
    }

  n = calc->fft_length;
  if (n == 0 || (n & (n - 1)) != 0)
    {
      return -EINVAL;
    }

  if (n < minlen || n > maxlen)
    {
      return -ENOTSUP;
    }

  in  = (uintptr_t)calc->input_data;
  out = (uintptr_t)calc->output_data;
  if (in == 0 || out == 0 || ((in | out) & 3) != 0)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (calc->type == MATH_FFT)
    {
      ret = gd32_fft_run(priv, calc->input_data, n, calc->real,
                         calc->output_data, n, calc->inverse);
    }
  else
    {
      ret = gd32_fft_dct(priv, calc);
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_fft_register
 *
 * Description:
 *   Register the FFT accelerator as an FFT device of the math driver.  The
 *   clock is enabled during each calculation only.
 *
 ****************************************************************************/

int gd32_fft_register(FAR const char *path)
{
  int ret;

  if (g_gd32_fft.inuse)
    {
      return -EBUSY;
    }

  /* The bounce buffers must be where the bus master reaches them */

  if (!gd32_fft_dmaok((uintptr_t)g_fft_inbuf, sizeof(g_fft_inbuf)) ||
      !gd32_fft_dmaok((uintptr_t)g_fft_outbuf, sizeof(g_fft_outbuf)))
    {
      _err("ERROR: FFT bounce buffers are not in the AXI SRAM\n");
      return -EFAULT;
    }

  ret = irq_attach(GD32H7_IRQ_FFT, gd32_fft_interrupt, &g_gd32_fft);
  if (ret < 0)
    {
      return ret;
    }

  up_enable_irq(GD32H7_IRQ_FFT);

  ret = fft_register(path, &g_gd32_fft.lower);
  if (ret < 0)
    {
      up_disable_irq(GD32H7_IRQ_FFT);
      irq_detach(GD32H7_IRQ_FFT);
      return ret;
    }

  g_gd32_fft.inuse = true;
  return OK;
}

#endif /* CONFIG_GD32H7_FFT */
