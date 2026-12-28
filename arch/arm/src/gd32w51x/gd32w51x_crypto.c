/****************************************************************************
 * arch/arm/src/gd32w51x/gd32w51x_crypto.c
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

#include <sys/param.h>
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>

#include <crypto/cryptodev.h>
#include <crypto/xform.h>
#include <nuttx/crypto/crypto.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>

#include "gd32w51x_cau.h"
#include "gd32w51x_hau.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The cryptodev driver of the CAU (AES) and of the HAU (MD5, SHA-1,
 * SHA-224, SHA-256 and their HMAC).  Both units are used by polling.
 *
 * AES: each request is handed to gd32_aes_cypher().  The chaining state of
 * a session (next CBC IV, CTR counter block and unused keystream bytes) is
 * kept here, so that requests flagged CRD_F_UPDATE continue the previous
 * one as the software driver does.  The AES-CTR counter block follows
 * RFC 3686: 4-byte nonce (the last 4 bytes of the key), 8-byte IV, 32-bit
 * big-endian block counter starting at 1.
 *
 * Hash: a session holds the state of its message, see gd32w51x_hau.c.  HMAC
 * is made of two plain hashes here: the HMAC mode of the HAU has a larger
 * state to save.
 */

#define HMAC_IPAD  0x36
#define HMAC_OPAD  0x5c

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_crypto_data
{
  int alg;                                   /* CRYPTO_* algorithm */
  union
    {
      struct
        {
          uint8_t iv[GD32_AES_BLOCK_SIZE];   /* CBC IV / CTR counter block */
          uint8_t ks[GD32_AES_BLOCK_SIZE];   /* CTR keystream block */
          uint8_t ksoff;                     /* First unused byte of ks */
          uint8_t key[32 + AESCTR_NONCESIZE];
          uint8_t klen;                      /* Key length in bytes */
        } aes;
      struct
        {
          struct gd32_hau_s hau;             /* Message in progress */
          uint32_t alg;                      /* HAU_CTL_ALGM_* */
          uint8_t key[GD32_HAU_BLOCK_SIZE];  /* HMAC key block */
          bool hmac;                         /* HMAC mode */
        } hash;
    } u;
  FAR struct gd32_crypto_data *next;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static mutex_t g_gd32_crypto_lock = NXMUTEX_INITIALIZER;
static FAR struct gd32_crypto_data **g_gd32_sessions;
static uint32_t g_gd32_sesnum;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_GD32W51X_CAU

/****************************************************************************
 * Name: gd32_aes_ctr_add
 *
 * Description:
 *   Add n to the 32-bit big-endian block counter of a CTR counter block,
 *   modulo 2^32, as the CAU does.
 *
 ****************************************************************************/

static void gd32_aes_ctr_add(FAR uint8_t *block, uint32_t n)
{
  uint32_t ctr;

  ctr = ((uint32_t)block[12] << 24) | (block[13] << 16) |
        (block[14] << 8) | block[15];
  ctr += n;
  block[12] = ctr >> 24;
  block[13] = ctr >> 16;
  block[14] = ctr >> 8;
  block[15] = ctr;
}

/****************************************************************************
 * Name: gd32_aes_cbc
 *
 * Description:
 *   AES-CBC request.  The IV of the request is used unless CRD_F_UPDATE is
 *   set, in which case the chain of the previous request is continued.
 *
 ****************************************************************************/

static int gd32_aes_cbc(FAR struct gd32_crypto_data *sw,
                        FAR struct cryptop *crp,
                        FAR struct cryptodesc *crd)
{
  FAR const uint8_t *src = (FAR const uint8_t *)crp->crp_buf +
                           crd->crd_skip;
  FAR uint8_t *dst = (FAR uint8_t *)crp->crp_dst;
  uint8_t next[GD32_AES_BLOCK_SIZE];
  bool encrypt = (crd->crd_flags & CRD_F_ENCRYPT) != 0;
  size_t len = crd->crd_len;
  int ret;

  if (dst == NULL || (len % GD32_AES_BLOCK_SIZE) != 0)
    {
      return -EINVAL;
    }

  if ((crd->crd_flags & CRD_F_UPDATE) == 0)
    {
      if (crp->crp_iv == NULL)
        {
          return -EINVAL;
        }

      memcpy(sw->u.aes.iv, crp->crp_iv, GD32_AES_BLOCK_SIZE);
    }

  if (len == 0)
    {
      return OK;
    }

  /* The next IV is the last ciphertext block: the input when decrypting
   * (save it now, the output may overwrite it), the output when
   * encrypting.
   */

  if (!encrypt)
    {
      memcpy(next, src + len - GD32_AES_BLOCK_SIZE, GD32_AES_BLOCK_SIZE);
    }

  ret = gd32_aes_cypher(dst, src, len, sw->u.aes.iv, sw->u.aes.key,
                        sw->u.aes.klen, GD32_AES_MODE_CBC, encrypt);
  if (ret < 0)
    {
      return ret;
    }

  if (encrypt)
    {
      memcpy(sw->u.aes.iv, dst + len - GD32_AES_BLOCK_SIZE,
             GD32_AES_BLOCK_SIZE);
    }
  else
    {
      memcpy(sw->u.aes.iv, next, GD32_AES_BLOCK_SIZE);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_aes_ctr
 *
 * Description:
 *   AES-CTR request (RFC 3686).  A request may end in the middle of a
 *   block: the rest of the keystream block is kept for the next request
 *   flagged CRD_F_UPDATE.
 *
 ****************************************************************************/

static int gd32_aes_ctr(FAR struct gd32_crypto_data *sw,
                        FAR struct cryptop *crp,
                        FAR struct cryptodesc *crd)
{
  FAR const uint8_t *src = (FAR const uint8_t *)crp->crp_buf +
                           crd->crd_skip;
  FAR uint8_t *dst = (FAR uint8_t *)crp->crp_dst;
  FAR const uint8_t *key = sw->u.aes.key;
  size_t keysize = sw->u.aes.klen - AESCTR_NONCESIZE;
  size_t len = crd->crd_len;
  size_t nbytes;
  int ret;

  if (dst == NULL)
    {
      return -EINVAL;
    }

  if ((crd->crd_flags & CRD_F_UPDATE) == 0)
    {
      if (crp->crp_iv == NULL)
        {
          return -EINVAL;
        }

      memcpy(sw->u.aes.iv, key + keysize, AESCTR_NONCESIZE);
      memcpy(sw->u.aes.iv + AESCTR_NONCESIZE, crp->crp_iv, AESCTR_IVSIZE);
      memset(sw->u.aes.iv + AESCTR_NONCESIZE + AESCTR_IVSIZE, 0, 4);
      gd32_aes_ctr_add(sw->u.aes.iv, 1);
      sw->u.aes.ksoff = GD32_AES_BLOCK_SIZE;
    }

  /* Use what is left of the keystream block of the previous request */

  while (len > 0 && sw->u.aes.ksoff < GD32_AES_BLOCK_SIZE)
    {
      *dst++ = *src++ ^ sw->u.aes.ks[sw->u.aes.ksoff++];
      len--;
    }

  /* Whole blocks */

  nbytes = len & ~(GD32_AES_BLOCK_SIZE - 1);
  if (nbytes > 0)
    {
      ret = gd32_aes_cypher(dst, src, nbytes, sw->u.aes.iv, key, keysize,
                            GD32_AES_MODE_CTR, true);
      if (ret < 0)
        {
          return ret;
        }

      gd32_aes_ctr_add(sw->u.aes.iv, nbytes / GD32_AES_BLOCK_SIZE);
      src += nbytes;
      dst += nbytes;
      len -= nbytes;
    }

  /* Partial last block: encrypt it padded with zeros, so that the bytes
   * after the message are the keystream bytes kept for the next request.
   */

  if (len > 0)
    {
      memset(sw->u.aes.ks, 0, GD32_AES_BLOCK_SIZE);
      memcpy(sw->u.aes.ks, src, len);
      ret = gd32_aes_cypher(sw->u.aes.ks, sw->u.aes.ks,
                            GD32_AES_BLOCK_SIZE, sw->u.aes.iv, key,
                            keysize, GD32_AES_MODE_CTR, true);
      if (ret < 0)
        {
          return ret;
        }

      memcpy(dst, sw->u.aes.ks, len);
      gd32_aes_ctr_add(sw->u.aes.iv, 1);
      sw->u.aes.ksoff = len;
    }

  return OK;
}

#endif /* CONFIG_GD32W51X_CAU */

#ifdef CONFIG_GD32W51X_HAU

/****************************************************************************
 * Name: gd32_hash_pad
 *
 * Description:
 *   Give the HMAC key block, XORed with a pad byte, to a message.
 *
 ****************************************************************************/

static int gd32_hash_pad(FAR struct gd32_crypto_data *sw, uint8_t pad)
{
  uint8_t block[GD32_HAU_BLOCK_SIZE];
  size_t i;
  int ret;

  for (i = 0; i < sizeof(block); i++)
    {
      block[i] = sw->u.hash.key[i] ^ pad;
    }

  ret = gd32_hau_update(&sw->u.hash.hau, block, sizeof(block));
  explicit_bzero(block, sizeof(block));
  return ret;
}

/****************************************************************************
 * Name: gd32_hash_start
 *
 * Description:
 *   Start a new message.
 *
 ****************************************************************************/

static int gd32_hash_start(FAR struct gd32_crypto_data *sw)
{
  gd32_hau_init(&sw->u.hash.hau, sw->u.hash.alg);
  return sw->u.hash.hmac ? gd32_hash_pad(sw, HMAC_IPAD) : OK;
}

/****************************************************************************
 * Name: gd32_hash_setkey
 *
 * Description:
 *   Set the HMAC key block: the key padded with zeros, or its digest if it
 *   is longer than a block.
 *
 ****************************************************************************/

static int gd32_hash_setkey(FAR struct gd32_crypto_data *sw,
                            FAR const uint8_t *key, size_t klen)
{
  int ret;

  if (klen <= GD32_HAU_BLOCK_SIZE)
    {
      memcpy(sw->u.hash.key, key, klen);
      return OK;
    }

  gd32_hau_init(&sw->u.hash.hau, sw->u.hash.alg);
  ret = gd32_hau_update(&sw->u.hash.hau, key, klen);
  if (ret < 0)
    {
      return ret;
    }

  return gd32_hau_final(&sw->u.hash.hau, sw->u.hash.key);
}

/****************************************************************************
 * Name: gd32_hash_final
 *
 * Description:
 *   End the message and write its digest to mac.
 *
 ****************************************************************************/

static int gd32_hash_final(FAR struct gd32_crypto_data *sw,
                           FAR uint8_t *mac)
{
  uint8_t digest[GD32_HAU_DIGEST_SIZE];
  size_t dsize = gd32_hau_digestsize(sw->u.hash.alg);
  int ret;

  ret = gd32_hau_final(&sw->u.hash.hau, digest);
  if (ret == OK && sw->u.hash.hmac)
    {
      gd32_hau_init(&sw->u.hash.hau, sw->u.hash.alg);
      ret = gd32_hash_pad(sw, HMAC_OPAD);
      if (ret == OK)
        {
          ret = gd32_hau_update(&sw->u.hash.hau, digest, dsize);
        }

      if (ret == OK)
        {
          ret = gd32_hau_final(&sw->u.hash.hau, digest);
        }
    }

  if (ret == OK && mac != NULL)
    {
      memcpy(mac, digest, dsize);
    }

  explicit_bzero(digest, sizeof(digest));
  return ret;
}

/****************************************************************************
 * Name: gd32_hash
 *
 * Description:
 *   Hash request, with the rules of the software driver: CRD_F_UPDATE adds
 *   data to the message; without it the request ends the message, with the
 *   data that it may carry, and the next request starts a new one.
 *
 ****************************************************************************/

static int gd32_hash(FAR struct gd32_crypto_data *sw,
                     FAR struct cryptop *crp,
                     FAR struct cryptodesc *crd)
{
  bool update = (crd->crd_flags & CRD_F_UPDATE) != 0;
  int ret = OK;
  int err;

  if (crd->crd_len > 0)
    {
      ret = gd32_hau_update(&sw->u.hash.hau,
                            (FAR const uint8_t *)crp->crp_buf +
                            crd->crd_skip, crd->crd_len);
    }

  if (ret == OK && !update)
    {
      ret = gd32_hash_final(sw, (FAR uint8_t *)crp->crp_mac);
    }

  if (ret < 0 || !update)
    {
      err = gd32_hash_start(sw);
      if (ret == OK)
        {
          ret = err;
        }
    }

  return ret;
}

#endif /* CONFIG_GD32W51X_HAU */

/****************************************************************************
 * Name: gd32_freesession_locked
 *
 * Description:
 *   Free all the algorithms of a session.  The lock must be held.
 *
 ****************************************************************************/

static int gd32_freesession_locked(uint32_t sid)
{
  FAR struct gd32_crypto_data *sw;

  if (sid == 0 || sid >= g_gd32_sesnum || g_gd32_sessions == NULL ||
      g_gd32_sessions[sid] == NULL)
    {
      return -EINVAL;
    }

  while ((sw = g_gd32_sessions[sid]) != NULL)
    {
      g_gd32_sessions[sid] = sw->next;

      explicit_bzero(sw, sizeof(*sw));
      kmm_free(sw);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_newalg
 *
 * Description:
 *   Check and set up one algorithm of a new session.
 *
 ****************************************************************************/

static int gd32_newalg(FAR struct gd32_crypto_data *sw,
                       FAR struct cryptoini *cri)
{
  uint32_t klen = cri->cri_klen / 8;
#ifdef CONFIG_GD32W51X_CAU
  uint32_t nonce = 0;
#endif
#ifdef CONFIG_GD32W51X_HAU
  int ret;
#endif

  if (klen > 0 && cri->cri_key == NULL)
    {
      return -EINVAL;
    }

  sw->alg = cri->cri_alg;

  switch (cri->cri_alg)
    {
#ifdef CONFIG_GD32W51X_CAU
      case CRYPTO_AES_CTR:

        /* The key is followed by the 4-byte nonce */

        nonce = AESCTR_NONCESIZE;

        /* Fall through */

      case CRYPTO_AES_CBC:
      case CRYPTO_AES_192_CBC:
      case CRYPTO_AES_256_CBC:
        if (klen != 16 + nonce && klen != 24 + nonce && klen != 32 + nonce)
          {
            return -EINVAL;
          }

        memcpy(sw->u.aes.key, cri->cri_key, klen);
        sw->u.aes.klen  = klen;
        sw->u.aes.ksoff = GD32_AES_BLOCK_SIZE;
        return OK;
#endif

#ifdef CONFIG_GD32W51X_HAU
      case CRYPTO_MD5_HMAC:
        sw->u.hash.hmac = true;

        /* Fall through */

      case CRYPTO_MD5:
        sw->u.hash.alg = HAU_CTL_ALGM_MD5;
        break;

      case CRYPTO_SHA1_HMAC:
        sw->u.hash.hmac = true;

        /* Fall through */

      case CRYPTO_SHA1:
        sw->u.hash.alg = HAU_CTL_ALGM_SHA1;
        break;

      case CRYPTO_SHA2_224_HMAC:
        sw->u.hash.hmac = true;

        /* Fall through */

      case CRYPTO_SHA2_224:
        sw->u.hash.alg = HAU_CTL_ALGM_SHA224;
        break;

      case CRYPTO_SHA2_256_HMAC:
        sw->u.hash.hmac = true;

        /* Fall through */

      case CRYPTO_SHA2_256:
        sw->u.hash.alg = HAU_CTL_ALGM_SHA256;
        break;
#endif

      default:
        return -EINVAL;
    }

#ifdef CONFIG_GD32W51X_HAU
  if (sw->u.hash.hmac)
    {
      ret = gd32_hash_setkey(sw, (FAR const uint8_t *)cri->cri_key, klen);
      if (ret < 0)
        {
          return ret;
        }
    }

  return gd32_hash_start(sw);
#endif
}

/****************************************************************************
 * Name: gd32_allocsid
 *
 * Description:
 *   Return a free session, or 0 if there is no memory.  Session 0 is never
 *   used.  The lock must be held.
 *
 ****************************************************************************/

static uint32_t gd32_allocsid(void)
{
  FAR struct gd32_crypto_data **swd;
  uint32_t sesnum;
  uint32_t i;

  for (i = 1; i < g_gd32_sesnum; i++)
    {
      if (g_gd32_sessions[i] == NULL)
        {
          return i;
        }
    }

  sesnum = g_gd32_sesnum == 0 ? CRYPTO_SW_SESSIONS : g_gd32_sesnum * 2;
  swd = kmm_zalloc(sesnum * sizeof(*swd));
  if (swd == NULL)
    {
      return 0;
    }

  if (g_gd32_sessions != NULL)
    {
      memcpy(swd, g_gd32_sessions, g_gd32_sesnum * sizeof(*swd));
      kmm_free(g_gd32_sessions);
    }

  g_gd32_sessions = swd;
  g_gd32_sesnum   = sesnum;
  return i;
}

/****************************************************************************
 * Name: gd32_newsession
 *
 * Description:
 *   Create a new session.
 *
 ****************************************************************************/

static int gd32_newsession(FAR uint32_t *sid, FAR struct cryptoini *cri)
{
  FAR struct gd32_crypto_data **swd;
  FAR struct gd32_crypto_data *sw;
  uint32_t i;
  int ret;

  if (sid == NULL || cri == NULL)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_gd32_crypto_lock);
  if (ret < 0)
    {
      return ret;
    }

  i = gd32_allocsid();
  if (i == 0)
    {
      ret = -ENOBUFS;
      goto out;
    }

  for (swd = &g_gd32_sessions[i]; cri != NULL; cri = cri->cri_next)
    {
      sw = kmm_zalloc(sizeof(*sw));
      if (sw == NULL)
        {
          ret = -ENOBUFS;
          break;
        }

      *swd = sw;
      swd  = &sw->next;

      ret = gd32_newalg(sw, cri);
      if (ret < 0)
        {
          break;
        }
    }

  if (ret < 0)
    {
      gd32_freesession_locked(i);
    }
  else
    {
      *sid = i;
    }

out:
  nxmutex_unlock(&g_gd32_crypto_lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_clonesession
 *
 * Description:
 *   Create a session with a copy of the state of another one.
 *
 ****************************************************************************/

static int gd32_clonesession(uint64_t tid, FAR uint32_t *sid)
{
  FAR const struct gd32_crypto_data *src;
  FAR struct gd32_crypto_data **swd;
  FAR struct gd32_crypto_data *sw;
  uint32_t old = tid & 0xffffffff;
  uint32_t i;
  int ret;

  ret = nxmutex_lock(&g_gd32_crypto_lock);
  if (ret < 0)
    {
      return ret;
    }

  if (old == 0 || old >= g_gd32_sesnum || g_gd32_sessions[old] == NULL)
    {
      ret = -EINVAL;
      goto out;
    }

  i = gd32_allocsid();
  if (i == 0)
    {
      ret = -ENOBUFS;
      goto out;
    }

  swd = &g_gd32_sessions[i];
  for (src = g_gd32_sessions[old]; src != NULL; src = src->next)
    {
      sw = kmm_malloc(sizeof(*sw));
      if (sw == NULL)
        {
          gd32_freesession_locked(i);
          ret = -ENOBUFS;
          goto out;
        }

      memcpy(sw, src, sizeof(*sw));
      sw->next = NULL;
      *swd     = sw;
      swd      = &sw->next;
    }

  *sid = i;

out:
  nxmutex_unlock(&g_gd32_crypto_lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_freesession
 *
 * Description:
 *   Free a session.
 *
 ****************************************************************************/

static int gd32_freesession(uint64_t tid)
{
  int ret;

  ret = nxmutex_lock(&g_gd32_crypto_lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32_freesession_locked(tid & 0xffffffff);
  nxmutex_unlock(&g_gd32_crypto_lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_process
 *
 * Description:
 *   Process a request.  As in the software driver, the result is reported
 *   in crp_etype and an asynchronous request is completed through its
 *   callback before returning.
 *
 ****************************************************************************/

static int gd32_process(FAR struct cryptop *crp)
{
  FAR struct gd32_crypto_data *sw;
  FAR struct cryptodesc *crd;
  uint32_t lid;
  int ret;

  if (crp == NULL)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_gd32_crypto_lock);
  if (ret < 0)
    {
      return ret;
    }

  lid = crp->crp_sid & 0xffffffff;
  if (crp->crp_desc == NULL)
    {
      ret = -EINVAL;
    }
  else if (lid == 0 || lid >= g_gd32_sesnum ||
           g_gd32_sessions[lid] == NULL)
    {
      ret = -ENOENT;
    }

  for (crd = crp->crp_desc; ret == OK && crd != NULL; crd = crd->crd_next)
    {
      /* Find the algorithm of the descriptor in the session */

      for (sw = g_gd32_sessions[lid];
           sw != NULL && sw->alg != crd->crd_alg;
           sw = sw->next);

      if (sw == NULL)
        {
          ret = -EINVAL;
          break;
        }

      switch (crd->crd_alg)
        {
#ifdef CONFIG_GD32W51X_CAU
          case CRYPTO_AES_CBC:
          case CRYPTO_AES_192_CBC:
          case CRYPTO_AES_256_CBC:
            ret = gd32_aes_cbc(sw, crp, crd);
            break;

          case CRYPTO_AES_CTR:
            ret = gd32_aes_ctr(sw, crp, crd);
            break;
#endif

#ifdef CONFIG_GD32W51X_HAU
          case CRYPTO_MD5:
          case CRYPTO_SHA1:
          case CRYPTO_SHA2_224:
          case CRYPTO_SHA2_256:
          case CRYPTO_MD5_HMAC:
          case CRYPTO_SHA1_HMAC:
          case CRYPTO_SHA2_224_HMAC:
          case CRYPTO_SHA2_256_HMAC:
            ret = gd32_hash(sw, crp, crd);
            break;
#endif

          default:
            ret = -EINVAL;
            break;
        }
    }

  nxmutex_unlock(&g_gd32_crypto_lock);

  crp->crp_etype = ret;
  if ((crp->crp_flags & CRYPTO_F_CBIMM) && crp->crp_callback != NULL)
    {
      crp->crp_callback(crp);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: hwcr_init
 *
 * Description:
 *   Register the CAU and HAU algorithms with the crypto framework.  Called
 *   by crypto_backends_init() when CONFIG_CRYPTO_CRYPTODEV_HARDWARE is
 *   enabled.
 *
 ****************************************************************************/

void hwcr_init(void)
{
  int algs[CRYPTO_ALGORITHM_MAX + 1];
  int hwcr_id;

  hwcr_id = crypto_get_driverid(0);
  DEBUGASSERT(hwcr_id >= 0);

  memset(algs, 0, sizeof(algs));

#ifdef CONFIG_GD32W51X_CAU
  algs[CRYPTO_AES_CBC]       = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_AES_192_CBC]   = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_AES_256_CBC]   = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_AES_CTR]       = CRYPTO_ALG_FLAG_SUPPORTED;
#endif

#ifdef CONFIG_GD32W51X_HAU
  algs[CRYPTO_MD5]           = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA1]          = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA2_224]      = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA2_256]      = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_MD5_HMAC]      = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA1_HMAC]     = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA2_224_HMAC] = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA2_256_HMAC] = CRYPTO_ALG_FLAG_SUPPORTED;
#endif

  crypto_register2(hwcr_id, algs, gd32_newsession, gd32_freesession,
                   gd32_process, gd32_clonesession);
}
