/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_pkcau.c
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

/* The PKCAU computes in GF(p) and modulo odd integers: RSA exponentiation,
 * plain and CRT, up to 3136 bits, and ECC on short Weierstrass curves up
 * to 640 bits.  The key operations of cryptodev it takes:
 *
 *   CRK_MOD_EXP, CRK_MOD_EXP_CRT and the RSA signatures
 *   CRK_RSA_PKCS15_SIGN/VERIFY and CRK_RSA_PSS_SIGN/VERIFY, whose padding
 *   runs in software (crypto/rsassa.c) around the exponentiation of the
 *   unit.  A key the unit cannot take (above 3136 bits, an even modulus,
 *   a CRT key with p < q) goes through crypto/rsa.c instead, so that this
 *   driver answers every RSA request the software driver answers, with
 *   the same results.
 *
 *   With CONFIG_GD32H7_PKCAU_ECC, on secp256r1: CRK_ECDSA_SECP256R1_SIGN,
 *   _VERIFY and _GENKEY, CRK_ECDH_GEN_PUBLIC and CRK_ECDH_COMPUTE_SHARED.
 *
 * CRK_DH_MAKE_PUBLIC and CRK_DH_COMPUTE_KEY stay with the software driver,
 * which implements them as X25519.  Curve25519 is a Montgomery curve; the
 * unit only knows short Weierstrass ones.  The curve maps to a Weierstrass
 * one, but X25519 takes any 32-byte u-coordinate, including points of the
 * quadratic twist, which map to no point of that curve: the unit refuses
 * or miscomputes them, and they would need a software path anyway.  The
 * u-only ladder, the clamping and the mapping in and out would also cost
 * more code than the scalar multiplication saves.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <crypto/cryptodev.h>
#include <crypto/rsa.h>
#include <crypto/rsassa.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>

#include "arm_internal.h"
#include "hardware/gd32h7_pkcau.h"
#include "hardware/gd32h7_pmu.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_pkcau.h"

#ifdef CONFIG_GD32H7_PKCAU

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The operand slots of the exponentiation are 99 words apart: 98 words of
 * operand and the closing zero word, 3136 bits as in the datasheet.
 */

#define PKCAU_RSA_MAX_BYTES  (GD32H7_PKCAU_RSA_MAX_BITS / 8)

#define PKCAU_P256_BYTES     32
#define PKCAU_P256_WORDS     (PKCAU_P256_BYTES / 4)
#define PKCAU_P256_BITS      (PKCAU_P256_BYTES * 8)

#define PKCAU_CTL_INTS       (PKCAU_CTL_ENDIE | PKCAU_CTL_RAMERRIE | \
                              PKCAU_CTL_ADDRERRIE)
#define PKCAU_STAT_ERRORS    (PKCAU_STAT_RAMERR | PKCAU_STAT_ADDRERR)

/* The unit is busy for a while after it is enabled, and the power switch
 * acknowledges the power-up; neither delay is documented, so both waits
 * are bounded generously.
 */

#define PKCAU_IDLE_US        1000
#define PKCAU_POWER_US       1000

/* Longest operation: an exponentiation with a 3136-bit modulus and a
 * full-length exponent.  Not measured; the bound only catches a unit that
 * never finishes.
 */

#define PKCAU_TIMEOUT        MSEC2TICK(5000)

/* The result words are preset with this value, so that a result the unit
 * does not write never reads as success (zero).
 */

#define PKCAU_NO_RESULT      0xffffffff

/* A random scalar is drawn again when it falls out of [1, n - 1], and an
 * ECDSA signature is retried with a fresh nonce when r or s is zero.
 */

#define PKCAU_RAND_TRIES     8

/* RSA key components, as the parameter slots of the requests */

#define PKCAU_RSA_N          1
#define PKCAU_RSA_E          2
#define PKCAU_RSA_D          3
#define PKCAU_RSA_P          4
#define PKCAU_RSA_Q          5
#define PKCAU_RSA_DP         6
#define PKCAU_RSA_DQ         7
#define PKCAU_RSA_QP         8
#define PKCAU_RSA_NCOMP      9

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* A big integer: len significant bytes at p, little-endian (the default
 * byte order of cryptodev) or big-endian (CRYPTO_F_STD_ENCODING and the
 * curve constants).
 */

struct pkcau_num_s
{
  FAR const uint8_t *p;
  size_t len;
  bool be;
};

/* An RSA key: comp[] is indexed by the parameter slots above; slot 0 is
 * the operand.
 */

struct pkcau_rsa_s
{
  struct pkcau_num_s comp[PKCAU_RSA_NCOMP];
};

struct gd32_pkcau_s
{
  mutex_t lock;            /* One operation at a time */
  sem_t done;              /* Posted at the end of an operation */
  volatile uint32_t stat;  /* Status flags seen by the interrupt */
  bool initialized;        /* Powered and interrupt attached */
#ifdef CONFIG_GD32H7_PKCAU_ECC
  int ptcheck;             /* Point check self-test: 0 not run, 1 passed,
                            * negated errno failed */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int pkcau_interrupt(int irq, FAR void *context, FAR void *arg);
static int pkcau_rsa_prim(FAR struct cryptkop *krp, bool priv,
                          FAR const uint8_t *in, size_t inlen,
                          FAR uint8_t *out, size_t outlen);
static int gd32_pkcau_kprocess(FAR struct cryptkop *krp);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gd32_pkcau_s g_pkcau =
{
  .lock = NXMUTEX_INITIALIZER,
  .done = SEM_INITIALIZER(0),
};

#ifdef CONFIG_GD32H7_PKCAU_ECC

/* secp256r1 (SEC 2), big-endian.  a = -3 is given as p - 3 with a positive
 * sign, the form the vendor examples use for the coefficient.
 */

static const uint8_t g_p256_p[PKCAU_P256_BYTES] =
{
  0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x01,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff,
  0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
};

static const uint8_t g_p256_a[PKCAU_P256_BYTES] =
{
  0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x01,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff,
  0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc,
};

static const uint8_t g_p256_b[PKCAU_P256_BYTES] =
{
  0x5a, 0xc6, 0x35, 0xd8, 0xaa, 0x3a, 0x93, 0xe7,
  0xb3, 0xeb, 0xbd, 0x55, 0x76, 0x98, 0x86, 0xbc,
  0x65, 0x1d, 0x06, 0xb0, 0xcc, 0x53, 0xb0, 0xf6,
  0x3b, 0xce, 0x3c, 0x3e, 0x27, 0xd2, 0x60, 0x4b,
};

static const uint8_t g_p256_gx[PKCAU_P256_BYTES] =
{
  0x6b, 0x17, 0xd1, 0xf2, 0xe1, 0x2c, 0x42, 0x47,
  0xf8, 0xbc, 0xe6, 0xe5, 0x63, 0xa4, 0x40, 0xf2,
  0x77, 0x03, 0x7d, 0x81, 0x2d, 0xeb, 0x33, 0xa0,
  0xf4, 0xa1, 0x39, 0x45, 0xd8, 0x98, 0xc2, 0x96,
};

static const uint8_t g_p256_gy[PKCAU_P256_BYTES] =
{
  0x4f, 0xe3, 0x42, 0xe2, 0xfe, 0x1a, 0x7f, 0x9b,
  0x8e, 0xe7, 0xeb, 0x4a, 0x7c, 0x0f, 0x9e, 0x16,
  0x2b, 0xce, 0x33, 0x57, 0x6b, 0x31, 0x5e, 0xce,
  0xcb, 0xb6, 0x40, 0x68, 0x37, 0xbf, 0x51, 0xf5,
};

static const uint8_t g_p256_n[PKCAU_P256_BYTES] =
{
  0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00,
  0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
  0xbc, 0xe6, 0xfa, 0xad, 0xa7, 0x17, 0x9e, 0x84,
  0xf3, 0xb9, 0xca, 0xc2, 0xfc, 0x63, 0x25, 0x51,
};

#endif /* CONFIG_GD32H7_PKCAU_ECC */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pkcau_num_set
 *
 * Description:
 *   Describe the len-byte integer at p, without its leading zero bytes.
 *
 ****************************************************************************/

static void pkcau_num_set(FAR struct pkcau_num_s *num,
                          FAR const uint8_t *p, size_t len, bool be)
{
  if (p == NULL)
    {
      len = 0;
    }

  if (be)
    {
      while (len > 0 && *p == 0)
        {
          p++;
          len--;
        }
    }
  else
    {
      while (len > 0 && p[len - 1] == 0)
        {
          len--;
        }
    }

  num->p   = p;
  num->len = len;
  num->be  = be;
}

/****************************************************************************
 * Name: pkcau_num_param
 *
 * Description:
 *   Describe the integer in krp_param[idx], in the byte order of the
 *   request.  Like cryptosoft, the length is crp_nbits / 8 and an empty
 *   parameter is refused.
 *
 ****************************************************************************/

static int pkcau_num_param(FAR const struct cryptkop *krp, int idx,
                           FAR struct pkcau_num_s *num)
{
  FAR const struct crparam *param = &krp->krp_param[idx];
  size_t len = param->crp_nbits / 8;

  if (param->crp_p == NULL || len == 0)
    {
      return -EINVAL;
    }

  pkcau_num_set(num, (FAR const uint8_t *)param->crp_p, len,
                (krp->krp_flags & CRYPTO_F_STD_ENCODING) != 0);
  return OK;
}

/****************************************************************************
 * Name: pkcau_out_param
 *
 * Description:
 *   Return the output buffer in krp_param[idx] and its length, which must
 *   be at least minlen bytes.
 *
 ****************************************************************************/

static FAR uint8_t *pkcau_out_param(FAR const struct cryptkop *krp,
                                    int idx, size_t minlen,
                                    FAR size_t *len)
{
  FAR const struct crparam *param = &krp->krp_param[idx];

  *len = param->crp_nbits / 8;
  if (param->crp_p == NULL || *len == 0 || *len < minlen)
    {
      return NULL;
    }

  return (FAR uint8_t *)param->crp_p;
}

/****************************************************************************
 * Name: pkcau_byte
 *
 * Description:
 *   Byte i of the integer, from the least significant one.
 *
 ****************************************************************************/

static uint8_t pkcau_byte(FAR const struct pkcau_num_s *num, size_t i)
{
  if (i >= num->len)
    {
      return 0;
    }

  return num->be ? num->p[num->len - 1 - i] : num->p[i];
}

/****************************************************************************
 * Name: pkcau_odd
 ****************************************************************************/

static bool pkcau_odd(FAR const struct pkcau_num_s *num)
{
  return (pkcau_byte(num, 0) & 1) != 0;
}

/****************************************************************************
 * Name: pkcau_bits
 *
 * Description:
 *   The length in bits of the integer.
 *
 ****************************************************************************/

static uint32_t pkcau_bits(FAR const struct pkcau_num_s *num)
{
  uint8_t top;
  uint32_t bits;

  if (num->len == 0)
    {
      return 0;
    }

  top = pkcau_byte(num, num->len - 1);
  bits = (num->len - 1) * 8;
  while (top != 0)
    {
      bits++;
      top >>= 1;
    }

  return bits;
}

/****************************************************************************
 * Name: pkcau_less
 *
 * Description:
 *   Return true if a < b.  The time depends on the lengths only.
 *
 ****************************************************************************/

static bool pkcau_less(FAR const struct pkcau_num_s *a,
                       FAR const struct pkcau_num_s *b)
{
  size_t len = MAX(a->len, b->len);
  uint32_t borrow = 0;
  size_t i;

  for (i = 0; i < len; i++)
    {
      borrow = ((uint32_t)pkcau_byte(a, i) - pkcau_byte(b, i) - borrow)
               >> 31;
    }

  return borrow != 0;
}

/****************************************************************************
 * Name: pkcau_num_store
 *
 * Description:
 *   Store the integer in out[] as outlen bytes in the given byte order.
 *   The integer must fit.
 *
 ****************************************************************************/

static void pkcau_num_store(FAR const struct pkcau_num_s *num,
                            FAR uint8_t *out, size_t outlen, bool be)
{
  size_t i;

  for (i = 0; i < outlen; i++)
    {
      out[be ? outlen - 1 - i : i] = pkcau_byte(num, i);
    }
}

/****************************************************************************
 * Name: pkcau_write_num
 *
 * Description:
 *   Write the integer to the PKCAU RAM as nwords 32-bit words, least
 *   significant word first, zero-padded, followed by the zero word the
 *   unit expects after each operand.  The integer must fit in nwords.
 *
 ****************************************************************************/

static void pkcau_write_num(uint32_t offset,
                            FAR const struct pkcau_num_s *num,
                            size_t nwords)
{
  uint32_t word;
  size_t i;
  size_t j;

  for (i = 0; i < nwords; i++)
    {
      word = 0;
      for (j = 0; j < 4; j++)
        {
          word |= (uint32_t)pkcau_byte(num, 4 * i + j) << (8 * j);
        }

      gd32_pkcau_write(offset + 4 * i, word);
    }

  gd32_pkcau_write(offset + 4 * nwords, 0);
}

/****************************************************************************
 * Name: pkcau_read_out
 *
 * Description:
 *   Store an nbytes-byte result of the PKCAU RAM in out[], in the byte
 *   order of the request.  Like cryptosoft, out[] gets the first outlen
 *   bytes of that encoding and zeros past nbytes.
 *
 ****************************************************************************/

static void pkcau_read_out(uint32_t offset, size_t nbytes,
                           FAR uint8_t *out, size_t outlen, bool be)
{
  uint32_t word;
  size_t i;
  size_t k;

  for (i = 0; i < outlen; i++)
    {
      if (i >= nbytes)
        {
          out[i] = 0;
          continue;
        }

      k = be ? nbytes - 1 - i : i;
      word = gd32_pkcau_read(offset + (k & ~3));
      out[i] = (uint8_t)(word >> (8 * (k & 3)));
    }
}

/****************************************************************************
 * Name: pkcau_ram_zero
 *
 * Description:
 *   Return true if the nwords words at offset are all zero.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_PKCAU_ECC
static bool pkcau_ram_zero(uint32_t offset, size_t nwords)
{
  uint32_t acc = 0;
  size_t i;

  for (i = 0; i < nwords; i++)
    {
      acc |= gd32_pkcau_read(offset + 4 * i);
    }

  return acc == 0;
}
#endif

/****************************************************************************
 * Name: pkcau_reset
 ****************************************************************************/

static void pkcau_reset(void)
{
  modifyreg32(GD32H7_RCU_AHB2RST, 0, RCU_AHB2RST_PKCAURST);
  modifyreg32(GD32H7_RCU_AHB2RST, RCU_AHB2RST_PKCAURST, 0);
}

/****************************************************************************
 * Name: pkcau_enable
 *
 * Description:
 *   Enable the unit and wait until it takes operands.
 *
 ****************************************************************************/

static int pkcau_enable(void)
{
  int i;

  putreg32(PKCAU_CTL_PKCAUEN, GD32H7_PKCAU_CTL);
  for (i = 0; (getreg32(GD32H7_PKCAU_STAT) & PKCAU_STAT_BUSY) != 0; i++)
    {
      if (i >= PKCAU_IDLE_US)
        {
          crypterr("ERROR: PKCAU stays busy\n");
          return -ETIMEDOUT;
        }

      up_udelay(1);
    }

  putreg32(PKCAU_STAT_ALL, GD32H7_PKCAU_STATC);
  return OK;
}

/****************************************************************************
 * Name: pkcau_interrupt
 ****************************************************************************/

static int pkcau_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct gd32_pkcau_s *priv = arg;
  uint32_t stat = getreg32(GD32H7_PKCAU_STAT) & PKCAU_STAT_ALL;

  putreg32(stat, GD32H7_PKCAU_STATC);
  if (stat != 0)
    {
      /* One completion per operation: mask the unit until the next one */

      modifyreg32(GD32H7_PKCAU_CTL, PKCAU_CTL_INTS, 0);
      priv->stat |= stat;
      nxsem_post(&priv->done);
    }

  return OK;
}

/****************************************************************************
 * Name: pkcau_hw_modexp
 *
 * Description:
 *   x^e mod n on the unit, with x < n, n odd and both n and e of 1 to 392
 *   bytes.  The unit computes the Montgomery parameter itself.
 *
 ****************************************************************************/

static int pkcau_hw_modexp(FAR const struct pkcau_num_s *x,
                           FAR const struct pkcau_num_s *n,
                           FAR const struct pkcau_num_s *e,
                           FAR uint8_t *out, size_t outlen, bool be)
{
  size_t nwords = (n->len + 3) / 4;
  int ret;

  ret = gd32_pkcau_begin();
  if (ret >= 0)
    {
      gd32_pkcau_write(PKCAU_MODEXP_EBITS, e->len * 8);
      gd32_pkcau_write(PKCAU_MODEXP_NBITS, pkcau_bits(n));
      pkcau_write_num(PKCAU_MODEXP_A, x, nwords);
      pkcau_write_num(PKCAU_MODEXP_E, e, (e->len + 3) / 4);
      pkcau_write_num(PKCAU_MODEXP_N, n, nwords);

      ret = gd32_pkcau_run(PKCAU_MODE_MOD_EXP);
      if (ret >= 0)
        {
          pkcau_read_out(PKCAU_MODEXP_RESULT, n->len, out, outlen, be);
        }
    }

  gd32_pkcau_end(ret < 0);
  return ret;
}

/****************************************************************************
 * Name: pkcau_hw_crt
 *
 * Description:
 *   x^d mod n on the unit through the CRT.  The primes and the CRT
 *   exponents go in with half the length of the modulus.
 *
 ****************************************************************************/

static int pkcau_hw_crt(FAR const struct pkcau_rsa_s *key,
                        FAR const struct pkcau_num_s *x,
                        FAR uint8_t *out, size_t outlen, bool be)
{
  FAR const struct pkcau_num_s *n = &key->comp[PKCAU_RSA_N];
  size_t nwords = (n->len + 3) / 4;
  size_t hwords = (n->len + 7) / 8;
  int ret;

  ret = gd32_pkcau_begin();
  if (ret >= 0)
    {
      gd32_pkcau_write(PKCAU_CRT_NBITS, n->len * 8);
      pkcau_write_num(PKCAU_CRT_DP, &key->comp[PKCAU_RSA_DP], hwords);
      pkcau_write_num(PKCAU_CRT_DQ, &key->comp[PKCAU_RSA_DQ], hwords);
      pkcau_write_num(PKCAU_CRT_QINV, &key->comp[PKCAU_RSA_QP], hwords);
      pkcau_write_num(PKCAU_CRT_P, &key->comp[PKCAU_RSA_P], hwords);
      pkcau_write_num(PKCAU_CRT_Q, &key->comp[PKCAU_RSA_Q], hwords);
      pkcau_write_num(PKCAU_CRT_A, x, nwords);

      ret = gd32_pkcau_run(PKCAU_MODE_CRT_EXP);
      if (ret >= 0)
        {
          pkcau_read_out(PKCAU_CRT_RESULT, n->len, out, outlen, be);
        }
    }

  gd32_pkcau_end(ret < 0);
  return ret;
}

/****************************************************************************
 * Name: pkcau_rsa_hw_ok
 *
 * Description:
 *   Whether the unit takes the operation: an odd modulus of at most 3136
 *   bits, x < n and, through the CRT, odd primes with p > q and every CRT
 *   component within half the modulus length, the form of the vendor
 *   vectors.  Anything else goes to the software implementation.
 *
 ****************************************************************************/

static bool pkcau_rsa_hw_ok(FAR const struct pkcau_rsa_s *key,
                            FAR const struct pkcau_num_s *x, bool crt,
                            int eidx)
{
  FAR const struct pkcau_num_s *n = &key->comp[PKCAU_RSA_N];
  size_t hmax = 4 * ((n->len + 7) / 8);
  int i;

  if (!pkcau_odd(n) || n->len > PKCAU_RSA_MAX_BYTES || !pkcau_less(x, n))
    {
      return false;
    }

  if (!crt)
    {
      return key->comp[eidx].len > 0 &&
             key->comp[eidx].len <= PKCAU_RSA_MAX_BYTES;
    }

  for (i = PKCAU_RSA_P; i <= PKCAU_RSA_QP; i++)
    {
      if (key->comp[i].len == 0 || key->comp[i].len > hmax)
        {
          return false;
        }
    }

  return pkcau_odd(&key->comp[PKCAU_RSA_P]) &&
         pkcau_odd(&key->comp[PKCAU_RSA_Q]) &&
         pkcau_less(&key->comp[PKCAU_RSA_Q], &key->comp[PKCAU_RSA_P]);
}

/****************************************************************************
 * Name: pkcau_rsa_sw
 *
 * Description:
 *   The same operation through crypto/rsa.c, for the keys the unit does
 *   not take.  The components go in big-endian.
 *
 ****************************************************************************/

static int pkcau_rsa_sw(FAR const struct pkcau_rsa_s *key,
                        FAR const struct pkcau_num_s *x, bool priv,
                        FAR uint8_t *out, size_t outlen, bool be)
{
  FAR const struct pkcau_num_s *comp;
  struct rsa_key_s rkey;
  FAR uint8_t *buf;
  FAR uint8_t *dst[PKCAU_RSA_NCOMP];
  size_t modlen = key->comp[PKCAU_RSA_N].len;
  size_t i;
  int ret;
  int k;

  buf = kmm_zalloc(PKCAU_RSA_NCOMP * RSA_MAX_BYTES);
  if (buf == NULL)
    {
      return -ENOMEM;
    }

  for (k = 0; k < PKCAU_RSA_NCOMP; k++)
    {
      comp = k == 0 ? x : &key->comp[k];
      dst[k] = buf + k * RSA_MAX_BYTES;
      pkcau_num_store(comp, dst[k], k == 0 ? modlen : comp->len, true);
    }

  memset(&rkey, 0, sizeof(rkey));
  rkey.n     = dst[PKCAU_RSA_N];
  rkey.nlen  = key->comp[PKCAU_RSA_N].len;
  rkey.e     = dst[PKCAU_RSA_E];
  rkey.elen  = key->comp[PKCAU_RSA_E].len;
  rkey.d     = dst[PKCAU_RSA_D];
  rkey.dlen  = key->comp[PKCAU_RSA_D].len;
  rkey.p     = dst[PKCAU_RSA_P];
  rkey.plen  = key->comp[PKCAU_RSA_P].len;
  rkey.q     = dst[PKCAU_RSA_Q];
  rkey.qlen  = key->comp[PKCAU_RSA_Q].len;
  rkey.dp    = dst[PKCAU_RSA_DP];
  rkey.dplen = key->comp[PKCAU_RSA_DP].len;
  rkey.dq    = dst[PKCAU_RSA_DQ];
  rkey.dqlen = key->comp[PKCAU_RSA_DQ].len;
  rkey.qp    = dst[PKCAU_RSA_QP];
  rkey.qplen = key->comp[PKCAU_RSA_QP].len;

  if (priv)
    {
      ret = rsa_private(dst[0], modlen, &rkey);
    }
  else
    {
      ret = rsa_public(dst[0], modlen, &rkey);
    }

  if (ret >= 0)
    {
      for (i = 0; i < outlen; i++)
        {
          if (i >= modlen)
            {
              out[i] = 0;
            }
          else
            {
              out[i] = dst[0][be ? i : modlen - 1 - i];
            }
        }
    }

  explicit_bzero(buf, PKCAU_RSA_NCOMP * RSA_MAX_BYTES);
  kmm_free(buf);
  return ret;
}

/****************************************************************************
 * Name: pkcau_rsa_comp
 *
 * Description:
 *   Describe the key component in krp_param[idx].  Like cryptosoft, it is
 *   required and holds at most RSA_MAX_BYTES bytes.
 *
 ****************************************************************************/

static int pkcau_rsa_comp(FAR const struct cryptkop *krp,
                          FAR struct pkcau_rsa_s *key, int idx)
{
  if (krp->krp_param[idx].crp_nbits / 8 > RSA_MAX_BYTES)
    {
      return -ENOBUFS;
    }

  return pkcau_num_param(krp, idx, &key->comp[idx]);
}

/****************************************************************************
 * Name: pkcau_rsa_prim
 *
 * Description:
 *   The RSA primitive of crypto/rsassa.h: the public operation, or the
 *   private one through the CRT when the request carries dp, on the unit
 *   when it takes the key and through crypto/rsa.c otherwise.  Returns
 *   the modulus length in bytes.
 *
 ****************************************************************************/

static int pkcau_rsa_prim(FAR struct cryptkop *krp, bool priv,
                          FAR const uint8_t *in, size_t inlen,
                          FAR uint8_t *out, size_t outlen)
{
  bool be = (krp->krp_flags & CRYPTO_F_STD_ENCODING) != 0;
  bool crt = priv && krp->krp_param[PKCAU_RSA_DP].crp_nbits != 0;
  struct pkcau_rsa_s key;
  FAR struct pkcau_num_s *x = &key.comp[0];
  int eidx = priv ? PKCAU_RSA_D : PKCAU_RSA_E;
  size_t modlen;
  int ret;
  int i;

  if (out == NULL && outlen > 0)
    {
      return -EINVAL;
    }

  memset(&key, 0, sizeof(key));
  ret = pkcau_rsa_comp(krp, &key, PKCAU_RSA_N);
  if (ret >= 0 && !crt)
    {
      ret = pkcau_rsa_comp(krp, &key, eidx);
    }

  if (ret >= 0 && crt)
    {
      if (krp->krp_iparams <= PKCAU_RSA_QP)
        {
          return -EINVAL;
        }

      for (i = PKCAU_RSA_P; ret >= 0 && i <= PKCAU_RSA_QP; i++)
        {
          ret = pkcau_rsa_comp(krp, &key, i);
        }
    }

  if (ret < 0)
    {
      return ret;
    }

  modlen = key.comp[PKCAU_RSA_N].len;
  if (modlen == 0)
    {
      return -EINVAL;
    }

  /* Bytes of the operand above the modulus length must be zero */

  pkcau_num_set(x, in, inlen, be);
  if (x->len > modlen)
    {
      return -EINVAL;
    }

  if (pkcau_rsa_hw_ok(&key, x, crt, eidx))
    {
      if (crt)
        {
          ret = pkcau_hw_crt(&key, x, out, outlen, be);
        }
      else
        {
          ret = pkcau_hw_modexp(x, &key.comp[PKCAU_RSA_N], &key.comp[eidx],
                                out, outlen, be);
        }
    }
  else
    {
      ret = pkcau_rsa_sw(&key, x, priv, out, outlen, be);
    }

  return ret < 0 ? ret : (int)modlen;
}

/****************************************************************************
 * Name: pkcau_modexp
 *
 * Description:
 *   CRK_MOD_EXP, x^e mod n with params 0 = x, 1 = n, 2 = e and the last
 *   param for the result, and CRK_MOD_EXP_CRT, x^d mod n with params
 *   0 = x, 1 = n, 2 = e, 3 = d, 4 = p, 5 = q, 6 = dp, 7 = dq, 8 = qp.
 *   As in cryptosoft, passing dp selects the CRT form; without it the
 *   plain exponentiation by d runs.
 *
 ****************************************************************************/

static int pkcau_modexp(FAR struct cryptkop *krp, bool priv)
{
  FAR struct crparam *src = &krp->krp_param[0];
  FAR uint8_t *out;
  size_t outlen;
  int ret;

  out = pkcau_out_param(krp, krp->krp_iparams + krp->krp_oparams - 1, 1,
                        &outlen);
  if (out == NULL || src->crp_p == NULL || src->crp_nbits / 8 == 0)
    {
      return -EINVAL;
    }

  ret = pkcau_rsa_prim(krp, priv, (FAR const uint8_t *)src->crp_p,
                       src->crp_nbits / 8, out, outlen);
  return ret < 0 ? ret : OK;
}

#ifdef CONFIG_GD32H7_PKCAU_ECC

/****************************************************************************
 * Name: pkcau_p256
 *
 * Description:
 *   Describe a big-endian curve constant.
 *
 ****************************************************************************/

static void pkcau_p256(FAR struct pkcau_num_s *num,
                       FAR const uint8_t *value)
{
  pkcau_num_set(num, value, PKCAU_P256_BYTES, true);
}

/****************************************************************************
 * Name: pkcau_ecc_param
 *
 * Description:
 *   Describe the secp256r1 integer in krp_param[idx]: like cryptosoft,
 *   1 to 32 bytes.
 *
 ****************************************************************************/

static int pkcau_ecc_param(FAR const struct cryptkop *krp, int idx,
                           FAR struct pkcau_num_s *num)
{
  if (krp->krp_param[idx].crp_nbits / 8 > PKCAU_P256_BYTES)
    {
      return -EINVAL;
    }

  return pkcau_num_param(krp, idx, num);
}

/****************************************************************************
 * Name: pkcau_ecc_scalar
 *
 * Description:
 *   Draw a scalar uniform in [1, n - 1] by rejection, from arc4random_buf()
 *   into the 32-byte buffer buf.
 *
 ****************************************************************************/

static int pkcau_ecc_scalar(FAR uint8_t *buf, FAR struct pkcau_num_s *k)
{
  struct pkcau_num_s n;
  int tries;

  pkcau_p256(&n, g_p256_n);
  for (tries = 0; tries < PKCAU_RAND_TRIES; tries++)
    {
      arc4random_buf(buf, PKCAU_P256_BYTES);
      pkcau_num_set(k, buf, PKCAU_P256_BYTES, true);
      if (k->len != 0 && pkcau_less(k, &n))
        {
          return OK;
        }
    }

  /* n is above 2^256 - 2^224: one draw in 2^32 is rejected */

  crypterr("ERROR: No random scalar below n\n");
  return -EIO;
}

/****************************************************************************
 * Name: pkcau_point_check
 *
 * Description:
 *   Ask the unit whether (x, y) is on secp256r1; *on is set to the answer.
 *
 ****************************************************************************/

static int pkcau_point_check(FAR const struct pkcau_num_s *x,
                             FAR const struct pkcau_num_s *y,
                             FAR bool *on)
{
  struct pkcau_num_s c;
  int ret;

  ret = gd32_pkcau_begin();
  if (ret >= 0)
    {
      gd32_pkcau_write(PKCAU_PTCHK_RESULT, PKCAU_NO_RESULT);
      gd32_pkcau_write(PKCAU_PTCHK_PBITS, PKCAU_P256_BITS);
      gd32_pkcau_write(PKCAU_PTCHK_ASIGN, 0);
      pkcau_p256(&c, g_p256_a);
      pkcau_write_num(PKCAU_PTCHK_A, &c, PKCAU_P256_WORDS);
      pkcau_p256(&c, g_p256_b);
      pkcau_write_num(PKCAU_PTCHK_B, &c, PKCAU_P256_WORDS);
      pkcau_p256(&c, g_p256_p);
      pkcau_write_num(PKCAU_PTCHK_P, &c, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_PTCHK_X, x, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_PTCHK_Y, y, PKCAU_P256_WORDS);

      ret = gd32_pkcau_run(PKCAU_MODE_POINT_CHECK);
      if (ret >= 0)
        {
          *on = gd32_pkcau_read(PKCAU_PTCHK_RESULT) == 0;
        }
    }

  gd32_pkcau_end(ret < 0);
  return ret;
}

/****************************************************************************
 * Name: pkcau_point_selftest
 *
 * Description:
 *   No document gives the meaning of the point check result.  Before the
 *   first ECDH, check that the base point passes and that a point off the
 *   curve fails; ECDH is refused if the unit answers otherwise.
 *
 ****************************************************************************/

static int pkcau_point_selftest(void)
{
  uint8_t gy1[PKCAU_P256_BYTES];
  struct pkcau_num_s x;
  struct pkcau_num_s y;
  bool on_g = false;
  bool on_g1 = true;
  int ret;

  if (g_pkcau.ptcheck != 0)
    {
      return g_pkcau.ptcheck < 0 ? g_pkcau.ptcheck : OK;
    }

  /* (Gx, Gy + 1) is not on the curve; Gy ends in 0xf5, so no carry */

  memcpy(gy1, g_p256_gy, sizeof(gy1));
  gy1[PKCAU_P256_BYTES - 1]++;

  pkcau_p256(&x, g_p256_gx);
  pkcau_p256(&y, g_p256_gy);
  ret = pkcau_point_check(&x, &y, &on_g);
  if (ret >= 0)
    {
      pkcau_p256(&y, gy1);
      ret = pkcau_point_check(&x, &y, &on_g1);
    }

  if (ret < 0)
    {
      return ret;
    }

  if (!on_g || on_g1)
    {
      crypterr("ERROR: PKCAU point check self-test failed (%d %d)\n",
               on_g, on_g1);
      g_pkcau.ptcheck = -ENOTSUP;
      return -ENOTSUP;
    }

  g_pkcau.ptcheck = 1;
  return OK;
}

/****************************************************************************
 * Name: pkcau_ecc_mul
 *
 * Description:
 *   k * (x, y) on secp256r1, with k in [1, n - 1] and (x, y) on the curve.
 *   The coordinates of the result go to xout and yout, 32 bytes each in
 *   the given byte order; yout may be NULL.
 *
 ****************************************************************************/

static int pkcau_ecc_mul(FAR const struct pkcau_num_s *k,
                         FAR const struct pkcau_num_s *x,
                         FAR const struct pkcau_num_s *y,
                         FAR uint8_t *xout, FAR uint8_t *yout, bool be)
{
  struct pkcau_num_s c;
  int ret;

  ret = gd32_pkcau_begin();
  if (ret >= 0)
    {
      gd32_pkcau_write(PKCAU_ECCMUL_KBITS, PKCAU_P256_BITS);
      gd32_pkcau_write(PKCAU_ECCMUL_PBITS, PKCAU_P256_BITS);
      gd32_pkcau_write(PKCAU_ECCMUL_ASIGN, 0);
      pkcau_p256(&c, g_p256_a);
      pkcau_write_num(PKCAU_ECCMUL_A, &c, PKCAU_P256_WORDS);
      pkcau_p256(&c, g_p256_p);
      pkcau_write_num(PKCAU_ECCMUL_P, &c, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_ECCMUL_K, k, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_ECCMUL_X, x, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_ECCMUL_Y, y, PKCAU_P256_WORDS);

      ret = gd32_pkcau_run(PKCAU_MODE_ECC_MUL);
      if (ret >= 0)
        {
          pkcau_read_out(PKCAU_ECCMUL_X, PKCAU_P256_BYTES, xout,
                         PKCAU_P256_BYTES, be);
          if (yout != NULL)
            {
              pkcau_read_out(PKCAU_ECCMUL_Y, PKCAU_P256_BYTES, yout,
                             PKCAU_P256_BYTES, be);
            }
        }
    }

  gd32_pkcau_end(ret < 0);
  return ret;
}

/****************************************************************************
 * Name: pkcau_ecc_genkey
 *
 * Description:
 *   CRK_ECDSA_SECP256R1_GENKEY and CRK_ECDH_GEN_PUBLIC: a key pair on
 *   secp256r1 with params 0 = d, 1 = Q.x and 2 = Q.y, 32 bytes each as in
 *   cryptosoft.  d is uniform in [1, n - 1] and Q = dG.
 *
 ****************************************************************************/

static int pkcau_ecc_genkey(FAR struct cryptkop *krp)
{
  bool be = (krp->krp_flags & CRYPTO_F_STD_ENCODING) != 0;
  uint8_t dbuf[PKCAU_P256_BYTES];
  struct pkcau_num_s d;
  struct pkcau_num_s gx;
  struct pkcau_num_s gy;
  FAR uint8_t *dout;
  FAR uint8_t *xout;
  FAR uint8_t *yout;
  size_t len;
  int ret;

  dout = pkcau_out_param(krp, 0, PKCAU_P256_BYTES, &len);
  xout = pkcau_out_param(krp, 1, PKCAU_P256_BYTES, &len);
  yout = pkcau_out_param(krp, 2, PKCAU_P256_BYTES, &len);
  if (dout == NULL || xout == NULL || yout == NULL)
    {
      return -EINVAL;
    }

  ret = pkcau_ecc_scalar(dbuf, &d);
  if (ret >= 0)
    {
      pkcau_p256(&gx, g_p256_gx);
      pkcau_p256(&gy, g_p256_gy);
      ret = pkcau_ecc_mul(&d, &gx, &gy, xout, yout, be);
    }

  if (ret >= 0)
    {
      pkcau_num_store(&d, dout, PKCAU_P256_BYTES, be);
    }

  explicit_bzero(dbuf, sizeof(dbuf));
  return ret;
}

/****************************************************************************
 * Name: pkcau_ecdsa_sign
 *
 * Description:
 *   ECDSA signature on secp256r1 with params 0 = d, 1 = hash, 2 = r and
 *   3 = s.  The nonce comes from arc4random_buf().
 *
 ****************************************************************************/

static int pkcau_ecdsa_sign(FAR struct cryptkop *krp)
{
  bool be = (krp->krp_flags & CRYPTO_F_STD_ENCODING) != 0;
  uint8_t kbuf[PKCAU_P256_BYTES];
  struct pkcau_num_s d;
  struct pkcau_num_s z;
  struct pkcau_num_s k;
  struct pkcau_num_s n;
  struct pkcau_num_s c;
  FAR uint8_t *rout;
  FAR uint8_t *sout;
  uint32_t result;
  size_t len;
  int tries;
  int ret;

  rout = pkcau_out_param(krp, 2, PKCAU_P256_BYTES, &len);
  sout = pkcau_out_param(krp, 3, PKCAU_P256_BYTES, &len);
  if (rout == NULL || sout == NULL)
    {
      return -EINVAL;
    }

  ret = pkcau_ecc_param(krp, 0, &d);
  if (ret >= 0)
    {
      ret = pkcau_ecc_param(krp, 1, &z);
    }

  if (ret < 0)
    {
      return ret;
    }

  pkcau_p256(&n, g_p256_n);
  if (d.len == 0 || !pkcau_less(&d, &n))
    {
      return -EINVAL;
    }

  for (tries = 0; tries < PKCAU_RAND_TRIES; tries++)
    {
      ret = pkcau_ecc_scalar(kbuf, &k);
      if (ret < 0)
        {
          break;
        }

      ret = gd32_pkcau_begin();
      if (ret >= 0)
        {
          gd32_pkcau_write(PKCAU_SIGN_RESULT, PKCAU_NO_RESULT);
          gd32_pkcau_write(PKCAU_SIGN_NBITS, PKCAU_P256_BITS);
          gd32_pkcau_write(PKCAU_SIGN_PBITS, PKCAU_P256_BITS);
          gd32_pkcau_write(PKCAU_SIGN_ASIGN, 0);
          pkcau_p256(&c, g_p256_a);
          pkcau_write_num(PKCAU_SIGN_A, &c, PKCAU_P256_WORDS);
          pkcau_p256(&c, g_p256_p);
          pkcau_write_num(PKCAU_SIGN_P, &c, PKCAU_P256_WORDS);
          pkcau_write_num(PKCAU_SIGN_K, &k, PKCAU_P256_WORDS);
          pkcau_p256(&c, g_p256_gx);
          pkcau_write_num(PKCAU_SIGN_GX, &c, PKCAU_P256_WORDS);
          pkcau_p256(&c, g_p256_gy);
          pkcau_write_num(PKCAU_SIGN_GY, &c, PKCAU_P256_WORDS);
          pkcau_write_num(PKCAU_SIGN_Z, &z, PKCAU_P256_WORDS);
          pkcau_write_num(PKCAU_SIGN_D, &d, PKCAU_P256_WORDS);
          pkcau_write_num(PKCAU_SIGN_N, &n, PKCAU_P256_WORDS);

          ret = gd32_pkcau_run(PKCAU_MODE_ECDSA_SIGN);
        }

      if (ret < 0)
        {
          gd32_pkcau_end(true);
          break;
        }

      /* A non-zero result is taken as r or s = 0: retry with a new k.
       * r and s are checked as well, the meaning of the result word being
       * known from the vendor code only.
       */

      result = gd32_pkcau_read(PKCAU_SIGN_RESULT);
      if (result == 0 &&
          (pkcau_ram_zero(PKCAU_SIGN_R, PKCAU_P256_WORDS) ||
           pkcau_ram_zero(PKCAU_SIGN_S, PKCAU_P256_WORDS)))
        {
          result = PKCAU_NO_RESULT;
        }

      if (result == 0)
        {
          pkcau_read_out(PKCAU_SIGN_R, PKCAU_P256_BYTES, rout,
                         PKCAU_P256_BYTES, be);
          pkcau_read_out(PKCAU_SIGN_S, PKCAU_P256_BYTES, sout,
                         PKCAU_P256_BYTES, be);
        }

      gd32_pkcau_end(false);

      if (result == 0)
        {
          break;
        }

      cryptwarn("WARNING: PKCAU ECDSA sign result %08" PRIx32 "\n",
                result);
      ret = -EIO;
    }

  explicit_bzero(kbuf, sizeof(kbuf));
  return ret;
}

/****************************************************************************
 * Name: pkcau_ecdsa_verify
 *
 * Description:
 *   ECDSA verification on secp256r1 with params 0 = Q.x, 1 = Q.y, 3 = r,
 *   4 = s and 5 = hash.  A signature that does not verify gives
 *   -EBADMSG, as in cryptosoft.
 *
 ****************************************************************************/

static int pkcau_ecdsa_verify(FAR struct cryptkop *krp)
{
  struct pkcau_num_s qx;
  struct pkcau_num_s qy;
  struct pkcau_num_s r;
  struct pkcau_num_s s;
  struct pkcau_num_s z;
  struct pkcau_num_s n;
  struct pkcau_num_s p;
  struct pkcau_num_s c;
  int ret;

  ret = pkcau_ecc_param(krp, 0, &qx);
  if (ret >= 0)
    {
      ret = pkcau_ecc_param(krp, 1, &qy);
    }

  if (ret >= 0)
    {
      ret = pkcau_ecc_param(krp, 3, &r);
    }

  if (ret >= 0)
    {
      ret = pkcau_ecc_param(krp, 4, &s);
    }

  if (ret >= 0)
    {
      ret = pkcau_ecc_param(krp, 5, &z);
    }

  if (ret < 0)
    {
      return ret;
    }

  /* Values out of range cannot make a valid signature */

  pkcau_p256(&n, g_p256_n);
  pkcau_p256(&p, g_p256_p);
  if (!pkcau_less(&qx, &p) || !pkcau_less(&qy, &p) ||
      r.len == 0 || !pkcau_less(&r, &n) ||
      s.len == 0 || !pkcau_less(&s, &n))
    {
      return -EBADMSG;
    }

  ret = gd32_pkcau_begin();
  if (ret >= 0)
    {
      gd32_pkcau_write(PKCAU_VERIFY_RESULT, PKCAU_NO_RESULT);
      gd32_pkcau_write(PKCAU_VERIFY_NBITS, PKCAU_P256_BITS);
      gd32_pkcau_write(PKCAU_VERIFY_PBITS, PKCAU_P256_BITS);
      gd32_pkcau_write(PKCAU_VERIFY_ASIGN, 0);
      pkcau_p256(&c, g_p256_a);
      pkcau_write_num(PKCAU_VERIFY_A, &c, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_VERIFY_P, &p, PKCAU_P256_WORDS);
      pkcau_p256(&c, g_p256_gx);
      pkcau_write_num(PKCAU_VERIFY_GX, &c, PKCAU_P256_WORDS);
      pkcau_p256(&c, g_p256_gy);
      pkcau_write_num(PKCAU_VERIFY_GY, &c, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_VERIFY_QX, &qx, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_VERIFY_QY, &qy, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_VERIFY_R, &r, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_VERIFY_S, &s, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_VERIFY_Z, &z, PKCAU_P256_WORDS);
      pkcau_write_num(PKCAU_VERIFY_N, &n, PKCAU_P256_WORDS);

      ret = gd32_pkcau_run(PKCAU_MODE_ECDSA_VERIFY);
      if (ret >= 0 && gd32_pkcau_read(PKCAU_VERIFY_RESULT) != 0)
        {
          ret = -EBADMSG;
        }
    }

  gd32_pkcau_end(ret < 0 && ret != -EBADMSG);
  return ret;
}

/****************************************************************************
 * Name: pkcau_ecdh_shared
 *
 * Description:
 *   ECDH on secp256r1 with params 0 = d, 1 = Q.x, 2 = Q.y and 3 = the
 *   shared secret, the x coordinate of dQ.  The peer point is checked to
 *   be on the curve first.
 *
 ****************************************************************************/

static int pkcau_ecdh_shared(FAR struct cryptkop *krp)
{
  bool be = (krp->krp_flags & CRYPTO_F_STD_ENCODING) != 0;
  struct pkcau_num_s d;
  struct pkcau_num_s qx;
  struct pkcau_num_s qy;
  struct pkcau_num_s n;
  struct pkcau_num_s p;
  FAR uint8_t *out;
  size_t len;
  bool on = false;
  int ret;

  out = pkcau_out_param(krp, 3, PKCAU_P256_BYTES, &len);
  if (out == NULL)
    {
      return -EINVAL;
    }

  ret = pkcau_ecc_param(krp, 0, &d);
  if (ret >= 0)
    {
      ret = pkcau_ecc_param(krp, 1, &qx);
    }

  if (ret >= 0)
    {
      ret = pkcau_ecc_param(krp, 2, &qy);
    }

  if (ret < 0)
    {
      return ret;
    }

  pkcau_p256(&n, g_p256_n);
  pkcau_p256(&p, g_p256_p);
  if (d.len == 0 || !pkcau_less(&d, &n) ||
      !pkcau_less(&qx, &p) || !pkcau_less(&qy, &p))
    {
      return -EINVAL;
    }

  ret = pkcau_point_selftest();
  if (ret >= 0)
    {
      ret = pkcau_point_check(&qx, &qy, &on);
    }

  if (ret < 0)
    {
      return ret;
    }

  if (!on)
    {
      return -EINVAL;
    }

  return pkcau_ecc_mul(&d, &qx, &qy, out, NULL, be);
}

#endif /* CONFIG_GD32H7_PKCAU_ECC */

/****************************************************************************
 * Name: pkcau_check_params
 *
 * Description:
 *   Check that the request carries the parameters its operation reads.
 *
 ****************************************************************************/

static int pkcau_check_params(FAR const struct cryptkop *krp)
{
  int in = krp->krp_iparams;
  int out = krp->krp_oparams;

  if (in < 0 || out < 0 || in + out > CRK_MAXPARAM)
    {
      return -EINVAL;
    }

  switch (krp->krp_op)
    {
      case CRK_MOD_EXP:
        return in >= 3 && out >= 1 ? OK : -EINVAL;

      case CRK_MOD_EXP_CRT:
        return in >= 9 && out >= 1 ? OK : -EINVAL;

      case CRK_RSA_PKCS15_SIGN:
      case CRK_RSA_PSS_SIGN:
        if (in < 4 || out < 1 ||
            krp->krp_param[in + out - 1].crp_p == NULL)
          {
            return -EINVAL;
          }

        return OK;

      case CRK_RSA_PKCS15_VERIFY:
        return in >= 5 ? OK : -EINVAL;

      case CRK_RSA_PSS_VERIFY:
        return in >= 4 ? OK : -EINVAL;

#ifdef CONFIG_GD32H7_PKCAU_ECC
      case CRK_ECDSA_SECP256R1_SIGN:
        return in >= 2 && out >= 2 ? OK : -EINVAL;

      case CRK_ECDSA_SECP256R1_VERIFY:
        return in >= 6 ? OK : -EINVAL;

      case CRK_ECDSA_SECP256R1_GENKEY:
      case CRK_ECDH_GEN_PUBLIC:
        return in + out >= 3 ? OK : -EINVAL;

      case CRK_ECDH_COMPUTE_SHARED:
        return in >= 3 && out >= 1 ? OK : -EINVAL;
#endif

      default:
        return -EINVAL;
    }
}

/****************************************************************************
 * Name: gd32_pkcau_kprocess
 *
 * Description:
 *   The key operation handler of the driver.  As in cryptosoft, the
 *   result goes to krp_status and the request is completed at once.
 *
 ****************************************************************************/

static int gd32_pkcau_kprocess(FAR struct cryptkop *krp)
{
  int ret;

  if (krp == NULL)
    {
      return -EINVAL;
    }

  ret = pkcau_check_params(krp);

  /* A key id refers to the software key store, out of reach here */

  if (ret >= 0 && (krp->krp_flags & CRD_F_KEYID) != 0)
    {
      ret = -ENOTSUP;
    }

  if (ret >= 0)
    {
      ret = gd32_pkcau_lock();
    }

  if (ret >= 0)
    {
      switch (krp->krp_op)
        {
          case CRK_MOD_EXP:
            ret = pkcau_modexp(krp, false);
            break;

          case CRK_MOD_EXP_CRT:
            ret = pkcau_modexp(krp, true);
            break;

          case CRK_RSA_PKCS15_SIGN:
            ret = rsassa_pkcs15_sign(krp, pkcau_rsa_prim);
            break;

          case CRK_RSA_PKCS15_VERIFY:
            ret = rsassa_pkcs15_verify(krp, pkcau_rsa_prim);
            break;

          case CRK_RSA_PSS_SIGN:
            ret = rsassa_pss_sign(krp, pkcau_rsa_prim);
            break;

          case CRK_RSA_PSS_VERIFY:
            ret = rsassa_pss_verify(krp, pkcau_rsa_prim);
            break;

#ifdef CONFIG_GD32H7_PKCAU_ECC
          case CRK_ECDSA_SECP256R1_SIGN:
            ret = pkcau_ecdsa_sign(krp);
            break;

          case CRK_ECDSA_SECP256R1_VERIFY:
            ret = pkcau_ecdsa_verify(krp);
            break;

          case CRK_ECDSA_SECP256R1_GENKEY:
          case CRK_ECDH_GEN_PUBLIC:
            ret = pkcau_ecc_genkey(krp);
            break;

          case CRK_ECDH_COMPUTE_SHARED:
            ret = pkcau_ecdh_shared(krp);
            break;
#endif

          default:
            ret = -EINVAL;
            break;
        }

      gd32_pkcau_unlock();
    }

  krp->krp_status = ret;

  if ((krp->krp_flags & CRYPTO_F_CBIMM) && krp->krp_callback != NULL)
    {
      krp->krp_callback(krp);
    }

  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_pkcau_initialize
 *
 * Description:
 *   Power the unit and attach its interrupt, once.  Called during the
 *   initialization, from hwcr_init() and the board bring-up, which do not
 *   run concurrently.
 *
 ****************************************************************************/

int gd32_pkcau_initialize(void)
{
  int ret;
  int i;

  if (g_pkcau.initialized)
    {
      return OK;
    }

  /* Clock, then the power domain of the unit and its output isolation,
   * in the order of the vendor example.
   */

  modifyreg32(GD32H7_RCU_APB4EN, 0, RCU_APB4EN_PMUEN);
  modifyreg32(GD32H7_RCU_AHB2EN, 0, RCU_AHB2EN_PKCAUEN);
  modifyreg32(GD32H7_PMU_CTL3, 0, PMU_CTL3_PKCAUSW);

  for (i = 0; (getreg32(GD32H7_PMU_CTL3) & PMU_CTL3_PKCAUHTF) == 0; i++)
    {
      if (i >= PKCAU_POWER_US)
        {
          cryptwarn("WARNING: No PKCAU power switch acknowledge\n");
          break;
        }

      up_udelay(1);
    }

  modifyreg32(GD32H7_PMU_CTL3, 0, PMU_CTL3_PKCAUHTEN);
  pkcau_reset();

  ret = irq_attach(GD32H7_IRQ_PKCAU, pkcau_interrupt, &g_pkcau);
  if (ret < 0)
    {
      return ret;
    }

  up_enable_irq(GD32H7_IRQ_PKCAU);
  g_pkcau.initialized = true;
  return OK;
}

/****************************************************************************
 * Name: gd32_pkcau_lock / gd32_pkcau_unlock
 ****************************************************************************/

int gd32_pkcau_lock(void)
{
  return nxmutex_lock(&g_pkcau.lock);
}

void gd32_pkcau_unlock(void)
{
  nxmutex_unlock(&g_pkcau.lock);
}

/****************************************************************************
 * Name: gd32_pkcau_begin
 *
 * Description:
 *   Start an operation from a freshly reset unit, as the vendor library
 *   does before each one.
 *
 ****************************************************************************/

int gd32_pkcau_begin(void)
{
  pkcau_reset();
  return pkcau_enable();
}

/****************************************************************************
 * Name: gd32_pkcau_write / gd32_pkcau_read
 ****************************************************************************/

void gd32_pkcau_write(uint32_t offset, uint32_t value)
{
  putreg32(value, GD32H7_PKCAU_BASE + offset);
}

uint32_t gd32_pkcau_read(uint32_t offset)
{
  return getreg32(GD32H7_PKCAU_BASE + offset);
}

/****************************************************************************
 * Name: gd32_pkcau_write_words
 *
 * Description:
 *   Write the n words of w[] as an nwords-word operand, zero-padded and
 *   followed by the closing zero word.
 *
 ****************************************************************************/

void gd32_pkcau_write_words(uint32_t offset, FAR const uint32_t *w,
                            size_t n, size_t nwords)
{
  size_t i;

  for (i = 0; i < nwords; i++)
    {
      gd32_pkcau_write(offset + 4 * i, i < n ? w[i] : 0);
    }

  gd32_pkcau_write(offset + 4 * nwords, 0);
}

/****************************************************************************
 * Name: gd32_pkcau_read_words
 ****************************************************************************/

void gd32_pkcau_read_words(uint32_t offset, FAR uint32_t *w, size_t nwords)
{
  size_t i;

  for (i = 0; i < nwords; i++)
    {
      w[i] = gd32_pkcau_read(offset + 4 * i);
    }
}

/****************************************************************************
 * Name: gd32_pkcau_run
 *
 * Description:
 *   Run the operation on the operands written to the RAM and wait for its
 *   end.
 *
 ****************************************************************************/

int gd32_pkcau_run(uint32_t mode)
{
  uint32_t stat;
  int ret;

  /* An access error while the operands went in */

  stat = getreg32(GD32H7_PKCAU_STAT);
  if ((stat & PKCAU_STAT_ERRORS) != 0)
    {
      crypterr("ERROR: PKCAU RAM access error, STAT %08" PRIx32 "\n",
               stat);
      return -EIO;
    }

  nxsem_reset(&g_pkcau.done, 0);
  g_pkcau.stat = 0;

  putreg32(PKCAU_CTL_PKCAUEN | PKCAU_CTL_MODESEL(mode) | PKCAU_CTL_INTS,
           GD32H7_PKCAU_CTL);
  modifyreg32(GD32H7_PKCAU_CTL, 0, PKCAU_CTL_START);

  ret = nxsem_tickwait_uninterruptible(&g_pkcau.done, PKCAU_TIMEOUT);
  if (ret < 0)
    {
      modifyreg32(GD32H7_PKCAU_CTL, PKCAU_CTL_INTS, 0);
      crypterr("ERROR: PKCAU mode %" PRIu32 " timed out\n", mode);
      return ret;
    }

  stat = g_pkcau.stat;
  if ((stat & PKCAU_STAT_ERRORS) != 0 || (stat & PKCAU_STAT_ENDF) == 0)
    {
      crypterr("ERROR: PKCAU mode %" PRIu32 " failed, STAT %08" PRIx32
               "\n", mode, stat);
      return -EIO;
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_pkcau_end
 *
 * Description:
 *   Clear the whole PKCAU RAM, which holds the operands and the
 *   intermediate values of the last operation, then disable the unit.  A
 *   unit that failed is reset and enabled again first, so that its RAM
 *   can be written.
 *
 ****************************************************************************/

void gd32_pkcau_end(bool failed)
{
  uint32_t offset;

  if (failed || (getreg32(GD32H7_PKCAU_STAT) & PKCAU_STAT_BUSY) != 0)
    {
      pkcau_reset();
      pkcau_enable();
    }

  for (offset = 0; offset < GD32H7_PKCAU_RAM_SIZE; offset += 4)
    {
      gd32_pkcau_write(GD32H7_PKCAU_RAM_OFFSET + offset, 0);
    }

  putreg32(0, GD32H7_PKCAU_CTL);
  putreg32(PKCAU_STAT_ALL, GD32H7_PKCAU_STATC);
}

/****************************************************************************
 * Name: gd32_pkcau_register
 *
 * Description:
 *   Power the PKCAU and register its key operations with the crypto
 *   framework.
 *
 ****************************************************************************/

int gd32_pkcau_register(void)
{
  int kalgs[CRK_ALGORITHM_MAX + 1];
  int driverid;
  int ret;

  ret = gd32_pkcau_initialize();
  if (ret < 0)
    {
      return ret;
    }

  driverid = crypto_get_driverid(0);
  if (driverid < 0)
    {
      return -ENOMEM;
    }

  memset(kalgs, 0, sizeof(kalgs));
  kalgs[CRK_MOD_EXP]                = CRYPTO_ALG_FLAG_SUPPORTED;
  kalgs[CRK_MOD_EXP_CRT]            = CRYPTO_ALG_FLAG_SUPPORTED;
  kalgs[CRK_RSA_PKCS15_SIGN]        = CRYPTO_ALG_FLAG_SUPPORTED;
  kalgs[CRK_RSA_PKCS15_VERIFY]      = CRYPTO_ALG_FLAG_SUPPORTED;
  kalgs[CRK_RSA_PSS_SIGN]           = CRYPTO_ALG_FLAG_SUPPORTED;
  kalgs[CRK_RSA_PSS_VERIFY]         = CRYPTO_ALG_FLAG_SUPPORTED;
#ifdef CONFIG_GD32H7_PKCAU_ECC
  kalgs[CRK_ECDSA_SECP256R1_SIGN]   = CRYPTO_ALG_FLAG_SUPPORTED;
  kalgs[CRK_ECDSA_SECP256R1_VERIFY] = CRYPTO_ALG_FLAG_SUPPORTED;
  kalgs[CRK_ECDSA_SECP256R1_GENKEY] = CRYPTO_ALG_FLAG_SUPPORTED;
  kalgs[CRK_ECDH_GEN_PUBLIC]        = CRYPTO_ALG_FLAG_SUPPORTED;
  kalgs[CRK_ECDH_COMPUTE_SHARED]    = CRYPTO_ALG_FLAG_SUPPORTED;
#endif

  return crypto_kregister(driverid, kalgs, gd32_pkcau_kprocess);
}

#endif /* CONFIG_GD32H7_PKCAU */
