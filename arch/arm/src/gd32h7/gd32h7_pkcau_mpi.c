/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_pkcau_mpi.c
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

/* The PKCAU as the lower half of the MPI driver (include/nuttx/math/mpi.h).
 *
 * An integer is a struct mpiparam: n bytes of magnitude at p, little-
 * endian, and its sign in s (negative when s < 0).  mpi.h calls n a
 * number of bits, but its only user, the MBEDTLS_BIGNUM_ALT module of
 * nuttx-apps (crypto/mbedtls/source/bignum_alt.c), passes the size in
 * bytes of its little-endian limbs and reads it back the same way; this
 * driver follows that user.  An output gives the room of its buffer in n;
 * the result goes there zero-padded, its sign goes to s and n is left as
 * it is, so the user keeps its limb count.  A result that does not fit
 * fails with -ENOBUFS.  Zero is positive.  All inputs are read before any
 * output is written, so an output may share the buffer of an input.
 *
 * The operations follow mbedtls:
 *
 *   ADD, SUB, MUL  X = A + B, A - B, A * B
 *   DIV            Q = A / B rounded toward zero, R = A - Q * B
 *   MOD            R = A mod B in [0, B), B > 0
 *   EXP_MOD        X = A^E mod N in [0, N), N > 0, E >= 0
 *   INV_MOD        X = A^-1 mod N in [0, N), N > 1; -EDOM without inverse
 *   GCD            G = gcd(|A|, |B|)
 *
 * The unit adds, subtracts and multiplies magnitudes of up to 3136 bits,
 * and reduces, exponentiates and inverts modulo an odd modulus of up to
 * 3136 bits.  Everything else, the division, the GCD, an even modulus or
 * a larger operand, is computed here in plain schoolbook arithmetic, and
 * an odd modulus above 3136 bits is exponentiated with crypto/rsa.c.  The
 * schoolbook code is not constant time: it only meets even moduli, which
 * no RSA or ECC key has, and operands too large for the unit.  The
 * inverse from the unit is checked by a multiplication, so that an
 * operand without inverse reaches the software path and fails there.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <crypto/rsa.h>
#include <nuttx/kmalloc.h>
#include <nuttx/math/mpi.h>

#include "hardware/gd32h7_pkcau.h"
#include "gd32h7_pkcau.h"

#ifdef CONFIG_GD32H7_PKCAU_MPI

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The largest operand of the unit, in words */

#define MPI_HW_WORDS     (GD32H7_PKCAU_RSA_MAX_BITS / 32)

/* The largest operand taken, in bytes: twice the 8192 bits mbedtls allows
 * by default, for products.
 */

#define MPI_MAX_BYTES    2048

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* A signed integer: n significant words at w, least significant first, in
 * room for cap words.
 */

struct mpi_val_s
{
  FAR uint32_t *w;
  size_t n;
  size_t cap;
  bool neg;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int pkcau_mpi_calc(FAR struct mpi_lowerhalf_s *lower,
                          FAR struct mpi_calc_s *calc);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct mpi_ops_s g_pkcau_mpi_ops =
{
  pkcau_mpi_calc,
};

static struct mpi_lowerhalf_s g_pkcau_mpi =
{
  &g_pkcau_mpi_ops,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: val_alloc / val_free
 ****************************************************************************/

static int val_alloc(FAR struct mpi_val_s *v, size_t cap)
{
  cap = MAX(cap, 1);
  v->w = kmm_zalloc(cap * sizeof(uint32_t));
  v->n = 0;
  v->cap = cap;
  v->neg = false;
  return v->w != NULL ? OK : -ENOMEM;
}

static void val_free(FAR struct mpi_val_s *v)
{
  if (v->w != NULL)
    {
      explicit_bzero(v->w, v->cap * sizeof(uint32_t));
      kmm_free(v->w);
      v->w = NULL;
    }
}

/****************************************************************************
 * Name: val_norm
 *
 * Description:
 *   Drop the leading zero words; zero is positive.
 *
 ****************************************************************************/

static void val_norm(FAR struct mpi_val_s *v)
{
  while (v->n > 0 && v->w[v->n - 1] == 0)
    {
      v->n--;
    }

  if (v->n == 0)
    {
      v->neg = false;
    }
}

/****************************************************************************
 * Name: val_bits
 ****************************************************************************/

static size_t val_bits(FAR const struct mpi_val_s *v)
{
  uint32_t top;
  size_t bits;

  if (v->n == 0)
    {
      return 0;
    }

  top = v->w[v->n - 1];
  bits = (v->n - 1) * 32;
  while (top != 0)
    {
      bits++;
      top >>= 1;
    }

  return bits;
}

/****************************************************************************
 * Name: val_copy
 *
 * Description:
 *   dst = src; dst must have room for src.
 *
 ****************************************************************************/

static void val_copy(FAR struct mpi_val_s *dst,
                     FAR const struct mpi_val_s *src)
{
  if (dst != src)
    {
      memmove(dst->w, src->w, src->n * sizeof(uint32_t));
      memset(dst->w + src->n, 0, (dst->cap - src->n) * sizeof(uint32_t));
      dst->n = src->n;
      dst->neg = src->neg;
    }
}

/****************************************************************************
 * Name: val_set
 ****************************************************************************/

static void val_set(FAR struct mpi_val_s *v, uint32_t x)
{
  memset(v->w, 0, v->cap * sizeof(uint32_t));
  v->w[0] = x;
  v->n = 1;
  v->neg = false;
  val_norm(v);
}

/****************************************************************************
 * Name: mpi_load
 *
 * Description:
 *   Read an integer parameter, with room for extra more words.
 *
 ****************************************************************************/

static int mpi_load(FAR const struct mpiparam *param,
                    FAR struct mpi_val_s *v, size_t extra)
{
  size_t len = param->n;
  size_t i;
  int ret;

  v->w = NULL;
  if (len > MPI_MAX_BYTES)
    {
      return -E2BIG;
    }

  if (len > 0 && param->p == NULL)
    {
      return -EINVAL;
    }

  ret = val_alloc(v, (len + 3) / 4 + extra);
  if (ret < 0)
    {
      return ret;
    }

  for (i = 0; i < len; i++)
    {
      v->w[i / 4] |= (uint32_t)param->p[i] << (8 * (i % 4));
    }

  v->n = (len + 3) / 4;
  v->neg = param->s < 0;
  val_norm(v);
  return OK;
}

/****************************************************************************
 * Name: mpi_fits
 *
 * Description:
 *   Check that the output parameter has room for v.
 *
 ****************************************************************************/

static int mpi_fits(FAR const struct mpiparam *param,
                    FAR const struct mpi_val_s *v)
{
  size_t need = (val_bits(v) + 7) / 8;

  if (param->n > 0 && param->p == NULL)
    {
      return -EINVAL;
    }

  return need <= param->n ? OK : -ENOBUFS;
}

/****************************************************************************
 * Name: mpi_store
 *
 * Description:
 *   Write v to an output parameter that has room for it.
 *
 ****************************************************************************/

static void mpi_store(FAR struct mpiparam *param,
                      FAR const struct mpi_val_s *v)
{
  size_t i;

  for (i = 0; i < param->n; i++)
    {
      param->p[i] = i / 4 < v->n ? (uint8_t)(v->w[i / 4] >> (8 * (i % 4)))
                                 : 0;
    }

  param->s = v->neg ? -1 : 1;
}

/****************************************************************************
 * Name: mag_cmp_n
 *
 * Description:
 *   Compare two n-word magnitudes.
 *
 ****************************************************************************/

static int mag_cmp_n(FAR const uint32_t *a, FAR const uint32_t *b,
                     size_t n)
{
  while (n-- > 0)
    {
      if (a[n] != b[n])
        {
          return a[n] > b[n] ? 1 : -1;
        }
    }

  return 0;
}

/****************************************************************************
 * Name: mag_cmp
 *
 * Description:
 *   Compare |a| and |b|; both are normalized.
 *
 ****************************************************************************/

static int mag_cmp(FAR const struct mpi_val_s *a,
                   FAR const struct mpi_val_s *b)
{
  if (a->n != b->n)
    {
      return a->n > b->n ? 1 : -1;
    }

  return mag_cmp_n(a->w, b->w, a->n);
}

/****************************************************************************
 * Name: mag_sub_n
 *
 * Description:
 *   a -= b on n words, with a >= b.
 *
 ****************************************************************************/

static void mag_sub_n(FAR uint32_t *a, FAR const uint32_t *b, size_t n)
{
  uint64_t d;
  uint32_t borrow = 0;
  size_t i;

  for (i = 0; i < n; i++)
    {
      d = (uint64_t)a[i] - b[i] - borrow;
      a[i] = (uint32_t)d;
      borrow = (uint32_t)(d >> 63);
    }
}

/****************************************************************************
 * Name: sw_add
 *
 * Description:
 *   |r| = |a| + |b|.  r has room for one word more than the longer
 *   operand and may be a or b.
 *
 ****************************************************************************/

static void sw_add(FAR struct mpi_val_s *r, FAR const struct mpi_val_s *a,
                   FAR const struct mpi_val_s *b)
{
  size_t n = MAX(a->n, b->n);
  uint64_t sum;
  uint32_t carry = 0;
  size_t i;

  for (i = 0; i < n; i++)
    {
      sum = (uint64_t)(i < a->n ? a->w[i] : 0) +
            (i < b->n ? b->w[i] : 0) + carry;
      r->w[i] = (uint32_t)sum;
      carry = (uint32_t)(sum >> 32);
    }

  r->w[n] = carry;
  r->n = n + 1;
  val_norm(r);
}

/****************************************************************************
 * Name: sw_sub
 *
 * Description:
 *   |r| = |a| - |b| with |a| >= |b|.  r has room for a and may be a or b.
 *
 ****************************************************************************/

static void sw_sub(FAR struct mpi_val_s *r, FAR const struct mpi_val_s *a,
                   FAR const struct mpi_val_s *b)
{
  uint64_t d;
  uint32_t borrow = 0;
  size_t i;

  for (i = 0; i < a->n; i++)
    {
      d = (uint64_t)a->w[i] - (i < b->n ? b->w[i] : 0) - borrow;
      r->w[i] = (uint32_t)d;
      borrow = (uint32_t)(d >> 63);
    }

  r->n = a->n;
  val_norm(r);
}

/****************************************************************************
 * Name: sw_mul
 *
 * Description:
 *   |r| = |a| * |b|.  r has room for both and is neither of them.
 *
 ****************************************************************************/

static void sw_mul(FAR struct mpi_val_s *r, FAR const struct mpi_val_s *a,
                   FAR const struct mpi_val_s *b)
{
  uint64_t t;
  uint32_t carry;
  size_t i;
  size_t j;

  memset(r->w, 0, r->cap * sizeof(uint32_t));
  for (i = 0; i < a->n; i++)
    {
      carry = 0;
      for (j = 0; j < b->n; j++)
        {
          t = (uint64_t)a->w[i] * b->w[j] + r->w[i + j] + carry;
          r->w[i + j] = (uint32_t)t;
          carry = (uint32_t)(t >> 32);
        }

      r->w[i + b->n] = carry;
    }

  r->n = a->n + b->n;
  val_norm(r);
}

/****************************************************************************
 * Name: sw_divmod
 *
 * Description:
 *   |a| = q * |b| + r by shift and subtract, with b not zero.  q (may be
 *   NULL), r and the scratch t have room for a; none of them is a or b.
 *
 ****************************************************************************/

static void sw_divmod(FAR struct mpi_val_s *q, FAR struct mpi_val_s *r,
                      FAR const struct mpi_val_s *a,
                      FAR const struct mpi_val_s *b,
                      FAR struct mpi_val_s *t)
{
  size_t n = a->n;
  size_t abits = val_bits(a);
  size_t bbits = val_bits(b);
  size_t shift;
  size_t ws;
  size_t bs;
  size_t i;

  val_copy(r, a);
  r->neg = false;
  if (q != NULL)
    {
      memset(q->w, 0, q->cap * sizeof(uint32_t));
      q->n = n;
      q->neg = false;
    }

  if (abits >= bbits)
    {
      /* t = b << shift, aligned on the top bit of a */

      shift = abits - bbits;
      ws = shift / 32;
      bs = shift % 32;
      memset(t->w, 0, t->cap * sizeof(uint32_t));
      for (i = 0; i < b->n; i++)
        {
          t->w[i + ws] |= b->w[i] << bs;
          if (bs != 0 && i + ws + 1 < n)
            {
              t->w[i + ws + 1] |= b->w[i] >> (32 - bs);
            }
        }

      for (; ; shift--)
        {
          if (mag_cmp_n(r->w, t->w, n) >= 0)
            {
              mag_sub_n(r->w, t->w, n);
              if (q != NULL)
                {
                  q->w[shift / 32] |= (uint32_t)1 << (shift % 32);
                }
            }

          if (shift == 0)
            {
              break;
            }

          for (i = 0; i + 1 < n; i++)
            {
              t->w[i] = (t->w[i] >> 1) | (t->w[i + 1] << 31);
            }

          t->w[n - 1] >>= 1;
        }
    }

  r->n = n;
  val_norm(r);
  if (q != NULL)
    {
      val_norm(q);
    }
}

/****************************************************************************
 * Name: hw_arith
 *
 * Description:
 *   |r| = |a| + |b|, |a| - |b| (|a| >= |b|) or |a| * |b| on the unit, for
 *   non-zero operands of at most MPI_HW_WORDS words.  r has room for the
 *   result.
 *
 ****************************************************************************/

static int hw_arith(uint32_t mode, FAR struct mpi_val_s *r,
                    FAR const struct mpi_val_s *a,
                    FAR const struct mpi_val_s *b)
{
  size_t nbits = MAX(val_bits(a), val_bits(b));
  size_t nwords = (nbits + 31) / 32;
  size_t rbits;
  int ret;

  rbits = mode == PKCAU_MODE_ARITH_ADD ? nbits + 1 :
          mode == PKCAU_MODE_ARITH_MUL ? 2 * nbits : nbits;
  if ((rbits + 31) / 32 > r->cap)
    {
      return -EINVAL;
    }

  ret = gd32_pkcau_lock();
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32_pkcau_begin();
  if (ret >= 0)
    {
      gd32_pkcau_write(PKCAU_ARITH_NBITS, nbits);
      gd32_pkcau_write_words(PKCAU_ARITH_A, a->w, a->n, nwords);
      gd32_pkcau_write_words(PKCAU_ARITH_B, b->w, b->n, nwords);
      ret = gd32_pkcau_run(mode);
      if (ret >= 0)
        {
          memset(r->w, 0, r->cap * sizeof(uint32_t));
          r->n = (rbits + 31) / 32;
          gd32_pkcau_read_words(PKCAU_ARITH_RESULT, r->w, r->n);
          val_norm(r);
        }
    }

  gd32_pkcau_end(ret < 0);
  gd32_pkcau_unlock();
  return ret;
}

/****************************************************************************
 * Name: hw_mod
 *
 * Description:
 *   r = a mod m (PKCAU_MODE_MOD_RED) or a^-1 mod m (PKCAU_MODE_MOD_INV) on
 *   the unit, with m odd and both operands of at most MPI_HW_WORDS words.
 *   The operand of the inversion is below m and goes in with its length.
 *
 ****************************************************************************/

static int hw_mod(uint32_t mode, FAR struct mpi_val_s *r,
                  FAR const struct mpi_val_s *a,
                  FAR const struct mpi_val_s *m)
{
  int ret;

  ret = gd32_pkcau_lock();
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32_pkcau_begin();
  if (ret >= 0)
    {
      if (mode == PKCAU_MODE_MOD_RED)
        {
          gd32_pkcau_write(PKCAU_MODRED_ABITS, val_bits(a));
        }

      gd32_pkcau_write(PKCAU_MODRED_NBITS, val_bits(m));
      gd32_pkcau_write_words(PKCAU_MODRED_A, a->w, a->n, MAX(a->n, m->n));
      gd32_pkcau_write_words(PKCAU_MODRED_N, m->w, m->n, m->n);
      ret = gd32_pkcau_run(mode);
      if (ret >= 0)
        {
          memset(r->w, 0, r->cap * sizeof(uint32_t));
          r->n = m->n;
          gd32_pkcau_read_words(PKCAU_MODRED_RESULT, r->w, r->n);
          r->neg = false;
          val_norm(r);
        }
    }

  gd32_pkcau_end(ret < 0);
  gd32_pkcau_unlock();
  return ret;
}

/****************************************************************************
 * Name: hw_expmod
 *
 * Description:
 *   r = a^e mod m on the unit, with 0 < a < m, m odd, e > 0 and m and e of
 *   at most MPI_HW_WORDS words.
 *
 ****************************************************************************/

static int hw_expmod(FAR struct mpi_val_s *r, FAR const struct mpi_val_s *a,
                     FAR const struct mpi_val_s *e,
                     FAR const struct mpi_val_s *m)
{
  size_t ebytes = (val_bits(e) + 7) / 8;
  int ret;

  ret = gd32_pkcau_lock();
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32_pkcau_begin();
  if (ret >= 0)
    {
      gd32_pkcau_write(PKCAU_MODEXP_EBITS, ebytes * 8);
      gd32_pkcau_write(PKCAU_MODEXP_NBITS, val_bits(m));
      gd32_pkcau_write_words(PKCAU_MODEXP_A, a->w, a->n, m->n);
      gd32_pkcau_write_words(PKCAU_MODEXP_E, e->w, e->n, e->n);
      gd32_pkcau_write_words(PKCAU_MODEXP_N, m->w, m->n, m->n);
      ret = gd32_pkcau_run(PKCAU_MODE_MOD_EXP);
      if (ret >= 0)
        {
          memset(r->w, 0, r->cap * sizeof(uint32_t));
          r->n = m->n;
          gd32_pkcau_read_words(PKCAU_MODEXP_RESULT, r->w, r->n);
          r->neg = false;
          val_norm(r);
        }
    }

  gd32_pkcau_end(ret < 0);
  gd32_pkcau_unlock();
  return ret;
}

/****************************************************************************
 * Name: mag_addsub
 *
 * Description:
 *   |r| = |a| + |b| or, with sub, |a| - |b| for |a| >= |b|; on the unit
 *   when it takes the operands.  r has room for one word more than the
 *   longer operand and may be a or b.
 *
 ****************************************************************************/

static int mag_addsub(FAR struct mpi_val_s *r, FAR const struct mpi_val_s *a,
                      FAR const struct mpi_val_s *b, bool sub)
{
  if (b->n == 0)
    {
      val_copy(r, a);
      return OK;
    }

  if (a->n == 0)
    {
      val_copy(r, b);
      return OK;
    }

  if (a->n <= MPI_HW_WORDS && b->n <= MPI_HW_WORDS)
    {
      return hw_arith(sub ? PKCAU_MODE_ARITH_SUB : PKCAU_MODE_ARITH_ADD,
                      r, a, b);
    }

  if (sub)
    {
      sw_sub(r, a, b);
    }
  else
    {
      sw_add(r, a, b);
    }

  return OK;
}

/****************************************************************************
 * Name: mag_mod
 *
 * Description:
 *   r = |a| mod m for m > 0, on the unit when it takes the operands.  r has
 *   room for a and m.
 *
 ****************************************************************************/

static int mag_mod(FAR struct mpi_val_s *r, FAR const struct mpi_val_s *a,
                   FAR const struct mpi_val_s *m)
{
  struct mpi_val_s rr;
  struct mpi_val_s t;
  int ret;

  if (mag_cmp(a, m) < 0)
    {
      val_copy(r, a);
      r->neg = false;
      return OK;
    }

  if ((m->w[0] & 1) != 0 && a->n <= MPI_HW_WORDS)
    {
      ret = hw_mod(PKCAU_MODE_MOD_RED, r, a, m);
      r->neg = false;
      return ret;
    }

  ret = val_alloc(&rr, a->n);
  if (ret >= 0)
    {
      ret = val_alloc(&t, a->n);
      if (ret >= 0)
        {
          sw_divmod(NULL, &rr, a, m, &t);
          val_copy(r, &rr);
          val_free(&t);
        }

      val_free(&rr);
    }

  return ret;
}

/****************************************************************************
 * Name: sw_expmod
 *
 * Description:
 *   r = a^e mod m with 0 < a < m and e > 0, in software: crypto/rsa.c for
 *   an odd modulus it takes, left-to-right square and multiply otherwise.
 *
 ****************************************************************************/

static int sw_expmod(FAR struct mpi_val_s *r, FAR const struct mpi_val_s *a,
                     FAR const struct mpi_val_s *e,
                     FAR const struct mpi_val_s *m)
{
  struct rsa_key_s key;
  struct mpi_val_s acc;
  struct mpi_val_s prod;
  struct mpi_val_s t;
  FAR uint8_t *buf;
  size_t mlen = (val_bits(m) + 7) / 8;
  size_t elen = (val_bits(e) + 7) / 8;
  size_t bit;
  size_t i;
  int ret;

  if ((m->w[0] & 1) != 0 && mlen <= RSA_MAX_BYTES)
    {
      /* Big-endian x || n || e for rsa_public() */

      buf = kmm_zalloc(2 * mlen + elen);
      if (buf == NULL)
        {
          return -ENOMEM;
        }

      for (i = 0; i < mlen; i++)
        {
          buf[mlen - 1 - i] = i / 4 < a->n ?
                              (uint8_t)(a->w[i / 4] >> (8 * (i % 4))) : 0;
          buf[2 * mlen - 1 - i] = (uint8_t)(m->w[i / 4] >> (8 * (i % 4)));
        }

      for (i = 0; i < elen; i++)
        {
          buf[2 * mlen + elen - 1 - i] =
            (uint8_t)(e->w[i / 4] >> (8 * (i % 4)));
        }

      memset(&key, 0, sizeof(key));
      key.n = buf + mlen;
      key.nlen = mlen;
      key.e = buf + 2 * mlen;
      key.elen = elen;
      ret = rsa_public(buf, mlen, &key);
      if (ret >= 0)
        {
          memset(r->w, 0, r->cap * sizeof(uint32_t));
          for (i = 0; i < mlen; i++)
            {
              r->w[i / 4] |= (uint32_t)buf[mlen - 1 - i] << (8 * (i % 4));
            }

          r->n = m->n;
          r->neg = false;
          val_norm(r);
        }

      explicit_bzero(buf, 2 * mlen + elen);
      kmm_free(buf);
      return ret;
    }

  ret = val_alloc(&acc, 2 * m->n);
  if (ret < 0)
    {
      return ret;
    }

  ret = val_alloc(&prod, 2 * m->n);
  if (ret < 0)
    {
      val_free(&acc);
      return ret;
    }

  ret = val_alloc(&t, 2 * m->n);
  if (ret < 0)
    {
      val_free(&prod);
      val_free(&acc);
      return ret;
    }

  val_set(&acc, 1);
  for (bit = val_bits(e); bit-- > 0; )
    {
      sw_mul(&prod, &acc, &acc);
      sw_divmod(NULL, &acc, &prod, m, &t);
      if ((e->w[bit / 32] >> (bit % 32)) & 1)
        {
          sw_mul(&prod, &acc, a);
          sw_divmod(NULL, &acc, &prod, m, &t);
        }
    }

  val_copy(r, &acc);
  val_free(&t);
  val_free(&prod);
  val_free(&acc);
  return OK;
}

/****************************************************************************
 * Name: sw_invmod
 *
 * Description:
 *   r = a^-1 mod m with 0 < a < m, by the extended Euclidean algorithm.
 *   -EDOM if gcd(a, m) is not 1.
 *
 ****************************************************************************/

static int sw_invmod(FAR struct mpi_val_s *r, FAR const struct mpi_val_s *a,
                     FAR const struct mpi_val_s *m)
{
  struct mpi_val_s v[8];
  FAR struct mpi_val_s *r0 = &v[0];
  FAR struct mpi_val_s *r1 = &v[1];
  FAR struct mpi_val_s *t0 = &v[2];
  FAR struct mpi_val_s *t1 = &v[3];
  FAR struct mpi_val_s *q = &v[4];
  FAR struct mpi_val_s *rem = &v[5];
  FAR struct mpi_val_s *prod = &v[6];
  FAR struct mpi_val_s *tmp = &v[7];
  FAR struct mpi_val_s *swap;
  size_t cap = 2 * m->n + 1;
  int ret = OK;
  int i;

  memset(v, 0, sizeof(v));
  for (i = 0; i < 8 && ret >= 0; i++)
    {
      ret = val_alloc(&v[i], cap);
    }

  if (ret < 0)
    {
      goto out;
    }

  /* r0 = m, r1 = a, t0 = 0, t1 = 1; invariant ti * a = ri (mod m) */

  val_copy(r0, m);
  val_copy(r1, a);
  val_set(t1, 1);

  while (r1->n != 0)
    {
      /* (r0, r1) = (r1, r0 mod r1), (t0, t1) = (t1, t0 - q * t1) */

      sw_divmod(q, rem, r0, r1, tmp);
      sw_mul(prod, q, t1);
      prod->neg = !t1->neg && prod->n != 0;

      if (t0->neg == prod->neg)
        {
          sw_add(tmp, t0, prod);
          tmp->neg = t0->neg;
        }
      else if (mag_cmp(t0, prod) >= 0)
        {
          sw_sub(tmp, t0, prod);
          tmp->neg = t0->neg;
        }
      else
        {
          sw_sub(tmp, prod, t0);
          tmp->neg = prod->neg;
        }

      val_norm(tmp);

      swap = r0;
      r0 = r1;
      r1 = rem;
      rem = swap;

      swap = t0;
      t0 = t1;
      t1 = tmp;
      tmp = swap;
    }

  if (r0->n != 1 || r0->w[0] != 1)
    {
      ret = -EDOM;
      goto out;
    }

  /* |t0| < m: a negative t0 becomes m - |t0| */

  if (t0->neg)
    {
      sw_sub(r, m, t0);
    }
  else
    {
      val_copy(r, t0);
    }

  r->neg = false;

out:
  for (i = 0; i < 8; i++)
    {
      val_free(&v[i]);
    }

  return ret;
}

/****************************************************************************
 * Name: inv_check
 *
 * Description:
 *   Whether x is the inverse of a modulo m: x < m and a * x mod m = 1.
 *
 ****************************************************************************/

static int inv_check(FAR const struct mpi_val_s *x,
                     FAR const struct mpi_val_s *a,
                     FAR const struct mpi_val_s *m, FAR bool *ok)
{
  struct mpi_val_s prod;
  struct mpi_val_s rem;
  struct mpi_val_s t;
  int ret;

  *ok = false;
  if (x->n == 0 || mag_cmp(x, m) >= 0)
    {
      return OK;
    }

  ret = val_alloc(&prod, a->n + x->n);
  if (ret < 0)
    {
      return ret;
    }

  ret = val_alloc(&rem, a->n + x->n);
  if (ret >= 0)
    {
      ret = val_alloc(&t, a->n + x->n);
      if (ret >= 0)
        {
          sw_mul(&prod, a, x);
          sw_divmod(NULL, &rem, &prod, m, &t);
          *ok = rem.n == 1 && rem.w[0] == 1;
          val_free(&t);
        }

      val_free(&rem);
    }

  val_free(&prod);
  return ret;
}

/****************************************************************************
 * Name: mpi_addsub
 ****************************************************************************/

static int mpi_addsub(FAR struct mpi_calc_s *calc, bool sub)
{
  struct mpi_val_s a;
  struct mpi_val_s b;
  struct mpi_val_s r;
  int ret;

  r.w = NULL;
  ret = mpi_load(&calc->param[0], &a, 0);
  if (ret < 0)
    {
      return ret;
    }

  ret = mpi_load(&calc->param[1], &b, 0);
  if (ret < 0)
    {
      goto out_a;
    }

  if (sub && b.n != 0)
    {
      b.neg = !b.neg;
    }

  ret = val_alloc(&r, MAX(a.n, b.n) + 1);
  if (ret < 0)
    {
      goto out;
    }

  if (a.neg == b.neg)
    {
      ret = mag_addsub(&r, &a, &b, false);
      r.neg = a.neg;
    }
  else if (mag_cmp(&a, &b) >= 0)
    {
      ret = mag_addsub(&r, &a, &b, true);
      r.neg = a.neg;
    }
  else
    {
      ret = mag_addsub(&r, &b, &a, true);
      r.neg = b.neg;
    }

  val_norm(&r);
  if (ret >= 0)
    {
      ret = mpi_fits(&calc->param[2], &r);
    }

  if (ret >= 0)
    {
      mpi_store(&calc->param[2], &r);
    }

out:
  val_free(&r);
  val_free(&b);
out_a:
  val_free(&a);
  return ret;
}

/****************************************************************************
 * Name: mpi_mul
 ****************************************************************************/

static int mpi_mul(FAR struct mpi_calc_s *calc)
{
  struct mpi_val_s a;
  struct mpi_val_s b;
  struct mpi_val_s r;
  int ret;

  r.w = NULL;
  ret = mpi_load(&calc->param[0], &a, 0);
  if (ret < 0)
    {
      return ret;
    }

  ret = mpi_load(&calc->param[1], &b, 0);
  if (ret < 0)
    {
      goto out_a;
    }

  /* The unit takes both operands with the length of the longer one */

  ret = val_alloc(&r, 2 * MAX(a.n, b.n));
  if (ret < 0)
    {
      goto out;
    }

  if (a.n == 0 || b.n == 0)
    {
      r.n = 0;
    }
  else if (a.n <= MPI_HW_WORDS && b.n <= MPI_HW_WORDS)
    {
      ret = hw_arith(PKCAU_MODE_ARITH_MUL, &r, &a, &b);
    }
  else
    {
      sw_mul(&r, &a, &b);
    }

  r.neg = a.neg != b.neg;
  val_norm(&r);
  if (ret >= 0)
    {
      ret = mpi_fits(&calc->param[2], &r);
    }

  if (ret >= 0)
    {
      mpi_store(&calc->param[2], &r);
    }

out:
  val_free(&r);
  val_free(&b);
out_a:
  val_free(&a);
  return ret;
}

/****************************************************************************
 * Name: mpi_div
 *
 * Description:
 *   DIV: Q = A / B rounded toward zero and R = A - Q * B, which has the
 *   sign of A.  MOD: R = A mod B in [0, B) for B > 0.
 *
 ****************************************************************************/

static int mpi_div(FAR struct mpi_calc_s *calc, bool div)
{
  struct mpi_val_s a;
  struct mpi_val_s b;
  struct mpi_val_s q;
  struct mpi_val_s r;
  struct mpi_val_s t;
  int ret;

  q.w = NULL;
  r.w = NULL;
  t.w = NULL;
  ret = mpi_load(&calc->param[0], &a, 0);
  if (ret < 0)
    {
      return ret;
    }

  ret = mpi_load(&calc->param[1], &b, 0);
  if (ret < 0)
    {
      goto out_a;
    }

  if (b.n == 0 || (!div && b.neg))
    {
      ret = -EINVAL;
      goto out;
    }

  ret = val_alloc(&q, a.n);
  if (ret >= 0)
    {
      ret = val_alloc(&r, MAX(a.n, b.n));
    }

  if (ret >= 0)
    {
      ret = val_alloc(&t, a.n);
    }

  if (ret < 0)
    {
      goto out;
    }

  if (div)
    {
      sw_divmod(&q, &r, &a, &b, &t);
      q.neg = a.neg != b.neg;
      r.neg = a.neg;
      val_norm(&q);
      val_norm(&r);
      ret = mpi_fits(&calc->param[2], &q);
      if (ret >= 0)
        {
          ret = mpi_fits(&calc->param[3], &r);
        }

      if (ret >= 0)
        {
          mpi_store(&calc->param[2], &q);
          mpi_store(&calc->param[3], &r);
        }
    }
  else
    {
      ret = mag_mod(&r, &a, &b);
      if (ret >= 0 && a.neg && r.n != 0)
        {
          sw_sub(&r, &b, &r);
        }

      if (ret >= 0)
        {
          ret = mpi_fits(&calc->param[2], &r);
        }

      if (ret >= 0)
        {
          mpi_store(&calc->param[2], &r);
        }
    }

out:
  val_free(&t);
  val_free(&r);
  val_free(&q);
  val_free(&b);
out_a:
  val_free(&a);
  return ret;
}

/****************************************************************************
 * Name: mpi_expmod
 *
 * Description:
 *   X = A^E mod N in [0, N), with N > 0 and E >= 0.  A negative A gives
 *   (-1)^E * |A|^E mod N.
 *
 ****************************************************************************/

static int mpi_expmod(FAR struct mpi_calc_s *calc)
{
  struct mpi_val_s a;
  struct mpi_val_s e;
  struct mpi_val_s m;
  struct mpi_val_s ar;
  struct mpi_val_s r;
  int ret;

  e.w = NULL;
  m.w = NULL;
  ar.w = NULL;
  r.w = NULL;
  ret = mpi_load(&calc->param[0], &a, 0);
  if (ret >= 0)
    {
      ret = mpi_load(&calc->param[1], &e, 0);
    }

  if (ret >= 0)
    {
      ret = mpi_load(&calc->param[2], &m, 0);
    }

  if (ret < 0)
    {
      goto out;
    }

  if (m.n == 0 || m.neg || e.neg)
    {
      ret = -EINVAL;
      goto out;
    }

  ret = val_alloc(&ar, MAX(a.n, m.n));
  if (ret >= 0)
    {
      ret = val_alloc(&r, m.n);
    }

  if (ret < 0)
    {
      goto out;
    }

  if (m.n == 1 && m.w[0] == 1)
    {
      r.n = 0;
    }
  else if (e.n == 0)
    {
      val_set(&r, 1);
    }
  else
    {
      ret = mag_mod(&ar, &a, &m);
      if (ret < 0)
        {
          goto out;
        }

      if (ar.n == 0)
        {
          r.n = 0;
        }
      else if ((m.w[0] & 1) != 0 && m.n <= MPI_HW_WORDS &&
               e.n <= MPI_HW_WORDS)
        {
          ret = hw_expmod(&r, &ar, &e, &m);
        }
      else
        {
          ret = sw_expmod(&r, &ar, &e, &m);
        }

      if (ret >= 0 && a.neg && (e.w[0] & 1) != 0 && r.n != 0)
        {
          sw_sub(&r, &m, &r);
        }
    }

  val_norm(&r);
  if (ret >= 0)
    {
      ret = mpi_fits(&calc->param[3], &r);
    }

  if (ret >= 0)
    {
      mpi_store(&calc->param[3], &r);
    }

out:
  val_free(&r);
  val_free(&ar);
  val_free(&m);
  val_free(&e);
  val_free(&a);
  return ret;
}

/****************************************************************************
 * Name: mpi_invmod
 *
 * Description:
 *   X = A^-1 mod N in [0, N), with N > 1.
 *
 ****************************************************************************/

static int mpi_invmod(FAR struct mpi_calc_s *calc)
{
  struct mpi_val_s a;
  struct mpi_val_s m;
  struct mpi_val_s ar;
  struct mpi_val_s r;
  bool ok = false;
  int ret;

  m.w = NULL;
  ar.w = NULL;
  r.w = NULL;
  ret = mpi_load(&calc->param[0], &a, 0);
  if (ret >= 0)
    {
      ret = mpi_load(&calc->param[1], &m, 0);
    }

  if (ret < 0)
    {
      goto out;
    }

  if (m.neg || m.n == 0 || (m.n == 1 && m.w[0] == 1))
    {
      ret = -EINVAL;
      goto out;
    }

  ret = val_alloc(&ar, MAX(a.n, m.n));
  if (ret >= 0)
    {
      ret = val_alloc(&r, m.n);
    }

  if (ret >= 0)
    {
      ret = mag_mod(&ar, &a, &m);
    }

  if (ret < 0)
    {
      goto out;
    }

  /* A in [0, N) */

  if (a.neg && ar.n != 0)
    {
      sw_sub(&ar, &m, &ar);
    }

  if (ar.n == 0)
    {
      ret = -EDOM;
      goto out;
    }

  if ((m.w[0] & 1) != 0 && m.n <= MPI_HW_WORDS)
    {
      ret = hw_mod(PKCAU_MODE_MOD_INV, &r, &ar, &m);
      if (ret >= 0)
        {
          ret = inv_check(&r, &ar, &m, &ok);
        }
    }

  if (ret >= 0 && !ok)
    {
      ret = sw_invmod(&r, &ar, &m);
    }

  if (ret >= 0)
    {
      ret = mpi_fits(&calc->param[2], &r);
    }

  if (ret >= 0)
    {
      mpi_store(&calc->param[2], &r);
    }

out:
  val_free(&r);
  val_free(&ar);
  val_free(&m);
  val_free(&a);
  return ret;
}

/****************************************************************************
 * Name: mpi_gcd
 ****************************************************************************/

static int mpi_gcd(FAR struct mpi_calc_s *calc)
{
  struct mpi_val_s v[4];
  FAR struct mpi_val_s *x = &v[0];
  FAR struct mpi_val_s *y = &v[1];
  FAR struct mpi_val_s *rem = &v[2];
  FAR struct mpi_val_s *swap;
  size_t cap;
  int ret;
  int i;

  /* x, y and rem take turns: each needs room for the longer operand */

  memset(v, 0, sizeof(v));
  if (calc->param[0].n > MPI_MAX_BYTES || calc->param[1].n > MPI_MAX_BYTES)
    {
      return -E2BIG;
    }

  cap = (MAX(calc->param[0].n, calc->param[1].n) + 3) / 4;
  ret = mpi_load(&calc->param[0], &v[0], cap);
  if (ret >= 0)
    {
      ret = mpi_load(&calc->param[1], &v[1], cap);
    }

  for (i = 2; i < 4 && ret >= 0; i++)
    {
      ret = val_alloc(&v[i], cap);
    }

  if (ret < 0)
    {
      goto out;
    }

  x->neg = false;
  y->neg = false;
  while (y->n != 0)
    {
      sw_divmod(NULL, rem, x, y, &v[3]);
      swap = x;
      x = y;
      y = rem;
      rem = swap;
    }

  ret = mpi_fits(&calc->param[2], x);
  if (ret >= 0)
    {
      mpi_store(&calc->param[2], x);
    }

out:
  for (i = 0; i < 4; i++)
    {
      val_free(&v[i]);
    }

  return ret;
}

/****************************************************************************
 * Name: pkcau_mpi_calc
 ****************************************************************************/

static int pkcau_mpi_calc(FAR struct mpi_lowerhalf_s *lower,
                          FAR struct mpi_calc_s *calc)
{
  if (calc == NULL)
    {
      return -EINVAL;
    }

  switch (calc->op)
    {
      case MPI_CALC_FUNC_ADD:
        return mpi_addsub(calc, false);

      case MPI_CALC_FUNC_SUB:
        return mpi_addsub(calc, true);

      case MPI_CALC_FUNC_MUL:
        return mpi_mul(calc);

      case MPI_CALC_FUNC_DIV:
        return mpi_div(calc, true);

      case MPI_CALC_FUNC_MOD:
        return mpi_div(calc, false);

      case MPI_CALC_FUNC_EXP_MOD:
        return mpi_expmod(calc);

      case MPI_CALC_FUNC_INV_MOD:
        return mpi_invmod(calc);

      case MPI_CALC_FUNC_GCD:
        return mpi_gcd(calc);

      default:
        return -EINVAL;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_pkcau_mpi_register
 ****************************************************************************/

int gd32_pkcau_mpi_register(FAR const char *path)
{
  int ret;

  ret = gd32_pkcau_initialize();
  if (ret < 0)
    {
      return ret;
    }

  return mpi_register(path, &g_pkcau_mpi);
}

#endif /* CONFIG_GD32H7_PKCAU_MPI */
