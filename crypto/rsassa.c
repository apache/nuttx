/****************************************************************************
 * crypto/rsassa.c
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

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/kmalloc.h>

#include <crypto/rsa.h>
#include <crypto/rsassa.h>
#include <crypto/sha2.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Reverse a byte string in place: cryptodev carries RSA integers
 * little-endian unless the request sets CRYPTO_F_STD_ENCODING.
 */

static void rsassa_reverse(FAR uint8_t *buf, size_t len)
{
  uint8_t tmp;
  size_t i;

  for (i = 0; i < len / 2; i++)
    {
      tmp = buf[i];
      buf[i] = buf[len - 1 - i];
      buf[len - 1 - i] = tmp;
    }
}

/* EMSA-PKCS1-v1_5 with SHA-256 (RFC 8017 9.2), in the byte order of the
 * request: stored byte-reversed unless be, with hash[] reversed as well.
 */

static int rsassa_pkcs15_encode(FAR uint8_t *em, size_t emlen,
                                FAR const uint8_t *hash, size_t hashlen,
                                bool be)
{
  static const uint8_t digestinfo[] =
  {
    0x20, 0x04, 0x00, 0x05, 0x01, 0x02, 0x04, 0x03, 0x65, 0x01,
    0x48, 0x86, 0x60, 0x09, 0x06, 0x0d, 0x30, 0x31, 0x30
  };

  static const uint8_t digestinfo_std[] =
  {
    0x30, 0x31, 0x30, 0x0d, 0x06, 0x09, 0x60, 0x86, 0x48, 0x01,
    0x65, 0x03, 0x04, 0x02, 0x01, 0x05, 0x00, 0x04, 0x20
  };

  size_t pslen;

  if (hash == NULL || hashlen != SHA256_DIGEST_LENGTH ||
      emlen < hashlen + sizeof(digestinfo) + 11)
    {
      return -EINVAL;
    }

  pslen = emlen - hashlen - sizeof(digestinfo) - 3;
  if (be)
    {
      /* EM = 0x00 || 0x01 || PS || 0x00 || DigestInfo || H */

      em[0] = 0x00;
      em[1] = 0x01;
      memset(em + 2, 0xff, pslen);
      em[2 + pslen] = 0x00;
      memcpy(em + 3 + pslen, digestinfo_std, sizeof(digestinfo_std));
      memcpy(em + 3 + pslen + sizeof(digestinfo_std), hash, hashlen);
      return OK;
    }

  memcpy(em, hash, hashlen);
  em += hashlen;
  memcpy(em, digestinfo, sizeof(digestinfo));
  em += sizeof(digestinfo);
  *em++ = 0x00;
  memset(em, 0xff, pslen);
  em += pslen;
  *em++ = 0x01;
  *em = 0x00;
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int rsassa_pkcs15_sign(FAR struct cryptkop *krp, rsassa_prim_t prim)
{
  FAR struct crparam *src;
  FAR struct crparam *dst;
  FAR uint8_t *em;
  size_t len;
  int ret;

  /* Params: 0 = hash, 1 = n, 2 = e, 3 = d, 4 = p, 5 = q, 6 = dp,
   * 7 = dq, 8 = qp, last = signature.  The encoded message is built
   * in the output buffer and raised to d in place.
   */

  src = &krp->krp_param[0];
  dst = &krp->krp_param[krp->krp_iparams + krp->krp_oparams - 1];
  em = (FAR uint8_t *)dst->crp_p;
  len = dst->crp_nbits / 8;

  ret = rsassa_pkcs15_encode(em, len, (FAR const uint8_t *)src->crp_p,
                             src->crp_nbits / 8,
                             (krp->krp_flags &
                              CRYPTO_F_STD_ENCODING) != 0);
  if (ret < 0)
    {
      return ret;
    }

  ret = prim(krp, true, em, len, em, len);
  if (ret < 0)
    {
      return ret;
    }

  if (ret != (int)len)
    {
      return -EINVAL;
    }

  return OK;
}

int rsassa_pkcs15_verify(FAR struct cryptkop *krp, rsassa_prim_t prim)
{
  FAR struct crparam *sig = &krp->krp_param[0];
  FAR struct crparam *padding = &krp->krp_param[3];
  FAR struct crparam *hash = &krp->krp_param[4];
  FAR uint8_t *expect;
  FAR uint8_t *em;
  size_t hashlen = hash->crp_nbits / 8;
  size_t padlen = padding->crp_nbits / 8;
  size_t len;
  int ret;

  /* Params: 0 = signature, 1 = n, 2 = e, 3 = padding, 4 = hash.  The
   * signature is raised to e and the result, in the byte order of the
   * request, must match the encoded message the signer built.
   */

  em = kmm_malloc(2 * RSA_MAX_BYTES);
  if (em == NULL)
    {
      return -ENOMEM;
    }

  ret = prim(krp, false, (FAR const uint8_t *)sig->crp_p,
             sig->crp_nbits / 8, em, RSA_MAX_BYTES);
  if (ret < 0)
    {
      goto out;
    }

  len = ret;
  expect = em + RSA_MAX_BYTES;
  if (padding->crp_p != NULL && hash->crp_p != NULL &&
      padlen + hashlen == len)
    {
      if (krp->krp_flags & CRYPTO_F_STD_ENCODING)
        {
          memcpy(expect, padding->crp_p, padlen);
          memcpy(expect + padlen, hash->crp_p, hashlen);
        }
      else
        {
          memcpy(expect, hash->crp_p, hashlen);
          memcpy(expect + hashlen, padding->crp_p, padlen);
        }

      ret = OK;
    }
  else
    {
      ret = rsassa_pkcs15_encode(expect, len,
                                 (FAR const uint8_t *)hash->crp_p,
                                 hashlen,
                                 (krp->krp_flags &
                                  CRYPTO_F_STD_ENCODING) != 0);
    }

  if (ret == OK && timingsafe_bcmp(em, expect, len) != 0)
    {
      /* Not the signed hash: a bad signature, not a bad request */

      ret = -EBADMSG;
    }

out:
  kmm_free(em);
  return ret;
}

/* RSASSA-PSS with SHA-256, MGF1 and a 32-byte salt (RFC 8017 8.1).  The
 * encoding runs on big-endian strings as the RFC defines it; mHash comes
 * in byte-reversed and EM is reversed before the private operation.
 */

int rsassa_pss_sign(FAR struct cryptkop *krp, rsassa_prim_t prim)
{
  uint8_t m_prime[8 + 2 * SHA256_DIGEST_LENGTH];
  uint8_t hash[SHA256_DIGEST_LENGTH];
  FAR const uint8_t *mhash;
  FAR struct crparam *src;
  FAR struct crparam *dst;
  FAR uint8_t *salt;
  FAR uint8_t *em;
  size_t emlen;
  size_t dblen;
  size_t hlen;
  size_t i;
  SHA2_CTX ctx;
  int ret;

  /* Params: 0 = mHash, 1 = n, 2 = e, 3 = d, 4 = p, 5 = q, 6 = dp,
   * 7 = dq, 8 = qp, last = signature.
   */

  src = &krp->krp_param[0];
  dst = &krp->krp_param[krp->krp_iparams + krp->krp_oparams - 1];
  mhash = (FAR const uint8_t *)src->crp_p;
  em = (FAR uint8_t *)dst->crp_p;
  hlen = SHA256_DIGEST_LENGTH;
  emlen = dst->crp_nbits / 8;
  if (mhash == NULL || src->crp_nbits / 8 != hlen ||
      emlen < 2 * hlen + 2 || emlen > RSA_MAX_BYTES)
    {
      return -EINVAL;
    }

  /* H = Hash(0x00 * 8 || mHash || salt) */

  memset(m_prime, 0, 8);
  for (i = 0; i < hlen; i++)
    {
      m_prime[8 + i] = (krp->krp_flags & CRYPTO_F_STD_ENCODING) ?
                        mhash[i] : mhash[hlen - 1 - i];
    }

  salt = m_prime + 8 + hlen;
  arc4random_buf(salt, hlen);
  sha256init(&ctx);
  sha256update(&ctx, m_prime, sizeof(m_prime));
  sha256final(hash, &ctx);

  /* EM = (MGF1(H) ^ (PS || 0x01 || salt)) || H || 0xbc */

  dblen = emlen - hlen - 1;
  sha256_mgf1(hash, hlen, em, dblen);
  em[dblen - hlen - 1] ^= 0x01;
  for (i = 0; i < hlen; i++)
    {
      em[dblen - hlen + i] ^= salt[i];
    }

  em[0] &= 0x7f;
  memcpy(em + dblen, hash, hlen);
  em[emlen - 1] = 0xbc;
  if (!(krp->krp_flags & CRYPTO_F_STD_ENCODING))
    {
      rsassa_reverse(em, emlen);
    }

  ret = prim(krp, true, em, emlen, em, emlen);
  explicit_bzero(m_prime, sizeof(m_prime));
  if (ret < 0)
    {
      return ret;
    }

  if (ret != (int)emlen)
    {
      return -EINVAL;
    }

  return OK;
}

int rsassa_pss_verify(FAR struct cryptkop *krp, rsassa_prim_t prim)
{
  uint8_t m_prime[8 + 2 * SHA256_DIGEST_LENGTH];
  uint8_t hash[SHA256_DIGEST_LENGTH];
  FAR const uint8_t *mhash;
  FAR struct crparam *sig;
  FAR struct crparam *msg;
  FAR uint8_t *em;
  FAR uint8_t *db;
  size_t emlen;
  size_t dblen;
  size_t hlen;
  size_t i;
  SHA2_CTX ctx;
  int ret;

  /* Params: 0 = signature, 1 = n, 2 = e, 3 = mHash. */

  sig = &krp->krp_param[0];
  msg = &krp->krp_param[3];
  mhash = (FAR const uint8_t *)msg->crp_p;
  hlen = SHA256_DIGEST_LENGTH;
  if (mhash == NULL || msg->crp_nbits / 8 != hlen)
    {
      return -EINVAL;
    }

  em = kmm_malloc(2 * RSA_MAX_BYTES);
  if (em == NULL)
    {
      return -ENOMEM;
    }

  ret = prim(krp, false, (FAR const uint8_t *)sig->crp_p,
             sig->crp_nbits / 8, em, RSA_MAX_BYTES);
  if (ret < 0)
    {
      goto out;
    }

  emlen = ret;
  ret = -EINVAL;
  if (emlen < 2 * hlen + 2)
    {
      goto out;
    }

  ret = -EBADMSG;
  if (!(krp->krp_flags & CRYPTO_F_STD_ENCODING))
    {
      rsassa_reverse(em, emlen);
    }

  if (em[emlen - 1] != 0xbc || (em[0] & 0x80) != 0)
    {
      goto out;
    }

  /* DB = maskedDB ^ MGF1(H) must be PS || 0x01 || salt */

  dblen = emlen - hlen - 1;
  db = em + RSA_MAX_BYTES;
  sha256_mgf1(em + dblen, hlen, db, dblen);
  for (i = 0; i < dblen; i++)
    {
      db[i] ^= em[i];
    }

  db[0] &= 0x7f;
  for (i = 0; i < dblen - hlen - 1; i++)
    {
      if (db[i] != 0)
        {
          goto out;
        }
    }

  if (db[dblen - hlen - 1] != 0x01)
    {
      goto out;
    }

  memset(m_prime, 0, 8);
  for (i = 0; i < hlen; i++)
    {
      m_prime[8 + i] = (krp->krp_flags & CRYPTO_F_STD_ENCODING) ?
                        mhash[i] : mhash[hlen - 1 - i];
    }

  memcpy(m_prime + 8 + hlen, db + dblen - hlen, hlen);
  sha256init(&ctx);
  sha256update(&ctx, m_prime, sizeof(m_prime));
  sha256final(hash, &ctx);

  if (timingsafe_bcmp(hash, em + dblen, hlen) == 0)
    {
      ret = OK;
    }

out:
  explicit_bzero(m_prime, sizeof(m_prime));
  kmm_free(em);
  return ret;
}
