/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_crypto.c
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

#include "arm_internal.h"
#include "hardware/gd32h7_hau.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_cau.h"
#include "gd32h7_pkcau.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Number of polls of HAU_STAT before giving up.  A 512-bit block takes
 * well under a hundred HAU clock cycles; this is only a safety net.
 */

#define HAU_TIMEOUT_COUNT  100000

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
 * HAU: the message is fed to the hardware as it arrives, so the HAU holds
 * the state of one message.  A session takes the HAU at its first request
 * and releases it when it reads its digest (or is freed).  A request on
 * another session while one message is in progress fails with -EBUSY;
 * the context swap registers of the HAU are not used.
 */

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
        } aes;
      struct
        {
          uint32_t ctl;                      /* HAU_CTL configuration */
          uint32_t dsize;                    /* Digest size in bytes */
          uint32_t rdata;                    /* Bytes of a partial word */
          uint32_t rlen;                     /* Number of bytes in rdata */
          FAR uint8_t *key;                  /* HMAC key */
          uint32_t klen;                     /* HMAC key length in bytes */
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

#ifdef CONFIG_GD32H7_HAU
static FAR struct gd32_crypto_data *g_hau_owner;
static bool g_hau_initialized;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_GD32H7_CAU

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

  ctr = ((uint32_t)block[12] << 24) | ((uint32_t)block[13] << 16) |
        ((uint32_t)block[14] << 8) | (uint32_t)block[15];
  ctr += n;
  block[12] = (uint8_t)(ctr >> 24);
  block[13] = (uint8_t)(ctr >> 16);
  block[14] = (uint8_t)(ctr >> 8);
  block[15] = (uint8_t)ctr;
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

  ret = gd32_aes_cypher(dst, src, len, sw->u.aes.iv, crd->crd_key,
                        crd->crd_klen / 8, GD32_AES_MODE_CBC, encrypt);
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
  FAR const uint8_t *key = (FAR const uint8_t *)crd->crd_key;
  size_t keysize = crd->crd_klen / 8 - AESCTR_NONCESIZE;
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

  nbytes = len & ~(size_t)(GD32_AES_BLOCK_SIZE - 1);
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

#endif /* CONFIG_GD32H7_CAU */

#ifdef CONFIG_GD32H7_HAU

/****************************************************************************
 * Name: gd32_hau_reset
 *
 * Description:
 *   Enable the HAU clock and reset the HAU.
 *
 ****************************************************************************/

static void gd32_hau_reset(void)
{
  modifyreg32(GD32H7_RCU_AHB2EN, 0, RCU_AHB2EN_HAUEN);
  modifyreg32(GD32H7_RCU_AHB2RST, 0, RCU_AHB2RST_HAURST);
  modifyreg32(GD32H7_RCU_AHB2RST, RCU_AHB2RST_HAURST, 0);
}

/****************************************************************************
 * Name: gd32_hau_write
 *
 * Description:
 *   Feed message bytes to HAU_DI.  The HAU swaps the bytes of each word
 *   (DATAM = byte swapping), so the words are written in memory order.
 *   Bytes that do not fill a word are kept in rdata until the next call.
 *   A write to HAU_DI is stalled by the HAU while it processes a block.
 *
 ****************************************************************************/

static void gd32_hau_write(FAR struct gd32_crypto_data *sw,
                           FAR const uint8_t *buf, size_t len)
{
  uint32_t word;

  /* Complete the partial word of the previous call */

  while (sw->u.hash.rlen > 0 && sw->u.hash.rlen < 4 && len > 0)
    {
      sw->u.hash.rdata |= (uint32_t)*buf++ << (8 * sw->u.hash.rlen);
      sw->u.hash.rlen++;
      len--;
    }

  if (sw->u.hash.rlen == 4)
    {
      putreg32(sw->u.hash.rdata, GD32H7_HAU_DI);
      sw->u.hash.rdata = 0;
      sw->u.hash.rlen  = 0;
    }

  while (len >= 4)
    {
      memcpy(&word, buf, 4);
      putreg32(word, GD32H7_HAU_DI);
      buf += 4;
      len -= 4;
    }

  while (len > 0)
    {
      sw->u.hash.rdata |= (uint32_t)*buf++ << (8 * sw->u.hash.rlen);
      sw->u.hash.rlen++;
      len--;
    }
}

/****************************************************************************
 * Name: gd32_hau_calculate
 *
 * Description:
 *   End the current message: write the partial last word, set the number
 *   of valid bits of the last word (HAU_CFG.VBL, 0 = all 32), then start
 *   the calculation (CALEN) and wait until the HAU is no longer busy and,
 *   if flag is not zero, has set that flag (HAU_STAT_CCF when the final
 *   digest is ready).  The HMAC key and inner message phases pass flag 0
 *   and wait for BUSY only, as the GigaDevice library does: DIF is not
 *   set at the end of a phase shorter than one block (measured on a
 *   GD32H759, HAU_STAT = 0 after a 4-byte key).
 *
 ****************************************************************************/

static int gd32_hau_calculate(FAR struct gd32_crypto_data *sw,
                              uint32_t flag)
{
  uint32_t vbl = 8 * sw->u.hash.rlen;
  uint32_t stat;
  int i;

  if (sw->u.hash.rlen > 0)
    {
      putreg32(sw->u.hash.rdata, GD32H7_HAU_DI);
    }

  sw->u.hash.rdata = 0;
  sw->u.hash.rlen  = 0;

  /* CCF is cleared by writing 0 (writing 1 to DIF has no effect) */

  putreg32(~HAU_STAT_CCF, GD32H7_HAU_STAT);

  /* VBL is written before CALEN, not in the same write */

  putreg32(HAU_CFG_VBL(vbl), GD32H7_HAU_CFG);
  putreg32(HAU_CFG_VBL(vbl) | HAU_CFG_CALEN, GD32H7_HAU_CFG);

  for (i = 0; i < HAU_TIMEOUT_COUNT; i++)
    {
      stat = getreg32(GD32H7_HAU_STAT);
      if ((flag == 0 || (stat & flag) != 0) &&
          (stat & HAU_STAT_BUSY) == 0)
        {
          return OK;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: gd32_hau_release
 *
 * Description:
 *   Release the HAU.  After an error, reset it so that the next message
 *   does not start from an unknown state.
 *
 ****************************************************************************/

static void gd32_hau_release(FAR struct gd32_crypto_data *sw, int ret)
{
  if (ret < 0)
    {
      gd32_hau_reset();
    }

  sw->u.hash.rdata = 0;
  sw->u.hash.rlen  = 0;
  g_hau_owner = NULL;
}

/****************************************************************************
 * Name: gd32_hau_start
 *
 * Description:
 *   Take the HAU for a session and start a new message.  In HMAC mode the
 *   key is hashed first (inner key phase).
 *
 ****************************************************************************/

static int gd32_hau_start(FAR struct gd32_crypto_data *sw)
{
  int ret = OK;

  if (g_hau_owner == sw)
    {
      return OK;
    }

  if (g_hau_owner != NULL)
    {
      return -EBUSY;
    }

  if (!g_hau_initialized)
    {
      gd32_hau_reset();
      g_hau_initialized = true;
    }

  g_hau_owner = sw;
  sw->u.hash.rdata = 0;
  sw->u.hash.rlen  = 0;

  putreg32(sw->u.hash.ctl, GD32H7_HAU_CTL);
  putreg32(sw->u.hash.ctl | HAU_CTL_START, GD32H7_HAU_CTL);

  if (sw->u.hash.hmac)
    {
      gd32_hau_write(sw, sw->u.hash.key, sw->u.hash.klen);
      ret = gd32_hau_calculate(sw, 0);
      if (ret < 0)
        {
          gd32_hau_release(sw, ret);
        }
    }

  return ret;
}

/****************************************************************************
 * Name: gd32_hau_update
 ****************************************************************************/

static int gd32_hau_update(FAR struct gd32_crypto_data *sw,
                           FAR const uint8_t *buf, size_t len)
{
  int ret;

  ret = gd32_hau_start(sw);
  if (ret < 0)
    {
      return ret;
    }

  gd32_hau_write(sw, buf, len);
  return OK;
}

/****************************************************************************
 * Name: gd32_hau_final
 *
 * Description:
 *   End the message, read the digest into mac and release the HAU.  In
 *   HMAC mode the inner hash is calculated first, then the key is hashed
 *   again for the outer hash.
 *
 ****************************************************************************/

static int gd32_hau_final(FAR struct gd32_crypto_data *sw,
                          FAR uint8_t *mac)
{
  uint32_t word;
  uint32_t i;
  int ret;

  ret = gd32_hau_start(sw);
  if (ret < 0)
    {
      return ret;
    }

  if (sw->u.hash.hmac)
    {
      ret = gd32_hau_calculate(sw, 0);
      if (ret < 0)
        {
          goto out;
        }

      gd32_hau_write(sw, sw->u.hash.key, sw->u.hash.klen);
    }

  ret = gd32_hau_calculate(sw, HAU_STAT_CCF);
  if (ret < 0)
    {
      goto out;
    }

  /* HAU_DO0..4 follow HAU_CTL, HAU_DO5..7 are at 0x324 */

  for (i = 0; mac != NULL && i < sw->u.hash.dsize / 4; i++)
    {
      word = getreg32(i < 5 ? GD32H7_HAU_DO0 + 4 * i :
                              GD32H7_HAU_DO5 + 4 * (i - 5));
      word = __builtin_bswap32(word);
      memcpy(mac + 4 * i, &word, 4);
    }

out:
  gd32_hau_release(sw, ret);
  return ret;
}

#endif /* CONFIG_GD32H7_HAU */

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

#ifdef CONFIG_GD32H7_HAU
      if (g_hau_owner == sw)
        {
          gd32_hau_release(sw, OK);
        }
#endif

      switch (sw->alg)
        {
          case CRYPTO_MD5_HMAC:
          case CRYPTO_SHA1_HMAC:
          case CRYPTO_SHA2_224_HMAC:
          case CRYPTO_SHA2_256_HMAC:
            if (sw->u.hash.key != NULL)
              {
                explicit_bzero(sw->u.hash.key, sw->u.hash.klen);
                kmm_free(sw->u.hash.key);
              }
            break;

          default:
            break;
        }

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
#ifdef CONFIG_GD32H7_CAU
  uint32_t klen;
#endif

  sw->alg = cri->cri_alg;

  switch (cri->cri_alg)
    {
#ifdef CONFIG_GD32H7_CAU
      case CRYPTO_AES_CBC:
      case CRYPTO_AES_192_CBC:
      case CRYPTO_AES_256_CBC:
        klen = cri->cri_klen / 8;
        if (klen != 16 && klen != 24 && klen != 32)
          {
            return -EINVAL;
          }

        return OK;

      case CRYPTO_AES_CTR:

        /* The key is followed by the 4-byte nonce */

        klen = cri->cri_klen / 8;
        if (klen != 16 + AESCTR_NONCESIZE && klen != 24 + AESCTR_NONCESIZE &&
            klen != 32 + AESCTR_NONCESIZE)
          {
            return -EINVAL;
          }

        sw->u.aes.ksoff = GD32_AES_BLOCK_SIZE;
        return OK;
#endif

#ifdef CONFIG_GD32H7_HAU
      case CRYPTO_MD5:
      case CRYPTO_MD5_HMAC:
        sw->u.hash.ctl   = HAU_CTL_ALGM_MD5;
        sw->u.hash.dsize = 16;
        break;

      case CRYPTO_SHA1:
      case CRYPTO_SHA1_HMAC:
        sw->u.hash.ctl   = HAU_CTL_ALGM_SHA1;
        sw->u.hash.dsize = 20;
        break;

      case CRYPTO_SHA2_224:
      case CRYPTO_SHA2_224_HMAC:
        sw->u.hash.ctl   = HAU_CTL_ALGM_SHA224;
        sw->u.hash.dsize = 28;
        break;

      case CRYPTO_SHA2_256:
      case CRYPTO_SHA2_256_HMAC:
        sw->u.hash.ctl   = HAU_CTL_ALGM_SHA256;
        sw->u.hash.dsize = 32;
        break;
#endif

      default:
        return -EINVAL;
    }

#ifdef CONFIG_GD32H7_HAU
  sw->u.hash.ctl |= HAU_CTL_DATAM_BYTE;

  switch (cri->cri_alg)
    {
      case CRYPTO_MD5_HMAC:
      case CRYPTO_SHA1_HMAC:
      case CRYPTO_SHA2_224_HMAC:
      case CRYPTO_SHA2_256_HMAC:
        sw->u.hash.hmac = true;
        sw->u.hash.klen = cri->cri_klen / 8;
        sw->u.hash.ctl |= HAU_CTL_HMS;
        if (sw->u.hash.klen > 64)
          {
            sw->u.hash.ctl |= HAU_CTL_KLM;
          }

        if (sw->u.hash.klen > 0)
          {
            sw->u.hash.key = kmm_malloc(sw->u.hash.klen);
            if (sw->u.hash.key == NULL)
              {
                return -ENOBUFS;
              }

            memcpy(sw->u.hash.key, cri->cri_key, sw->u.hash.klen);
          }
        break;

      default:
        break;
    }

  return OK;
#endif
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
  uint32_t sesnum;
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

  /* Find a free session; session 0 is never used */

  for (i = 1; i < g_gd32_sesnum; i++)
    {
      if (g_gd32_sessions[i] == NULL)
        {
          break;
        }
    }

  if (g_gd32_sessions == NULL || i >= g_gd32_sesnum)
    {
      sesnum = g_gd32_sessions == NULL ? CRYPTO_SW_SESSIONS :
                                         g_gd32_sesnum * 2;
      swd = kmm_zalloc(sesnum * sizeof(*swd));
      if (swd == NULL)
        {
          ret = -ENOBUFS;
          goto out;
        }

      if (g_gd32_sessions != NULL)
        {
          memcpy(swd, g_gd32_sessions, g_gd32_sesnum * sizeof(*swd));
          kmm_free(g_gd32_sessions);
        }
      else
        {
          i = 1;
        }

      g_gd32_sessions = swd;
      g_gd32_sesnum   = sesnum;
    }

  swd = &g_gd32_sessions[i];

  for (; cri != NULL; cri = cri->cri_next)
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
      if (g_gd32_sessions[i] != NULL)
        {
          gd32_freesession_locked(i);
        }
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

  ret = gd32_freesession_locked((uint32_t)(tid & 0xffffffff));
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
#ifdef CONFIG_GD32H7_HAU
  FAR const uint8_t *buf;
#endif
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

#ifdef CONFIG_GD32H7_HAU
      buf = (FAR const uint8_t *)crp->crp_buf + crd->crd_skip;
#endif

      switch (crd->crd_alg)
        {
#ifdef CONFIG_GD32H7_CAU
          case CRYPTO_AES_CBC:
          case CRYPTO_AES_192_CBC:
          case CRYPTO_AES_256_CBC:
            ret = gd32_aes_cbc(sw, crp, crd);
            break;

          case CRYPTO_AES_CTR:
            ret = gd32_aes_ctr(sw, crp, crd);
            break;
#endif

#ifdef CONFIG_GD32H7_HAU
          case CRYPTO_MD5:
          case CRYPTO_SHA1:
          case CRYPTO_SHA2_224:
          case CRYPTO_SHA2_256:

            /* As in the software driver, the request that reads the
             * digest does not add data.
             */

            if ((crd->crd_flags & CRD_F_UPDATE) != 0)
              {
                ret = gd32_hau_update(sw, buf, crd->crd_len);
              }
            else
              {
                ret = gd32_hau_final(sw, (FAR uint8_t *)crp->crp_mac);
              }
            break;

          case CRYPTO_MD5_HMAC:
          case CRYPTO_SHA1_HMAC:
          case CRYPTO_SHA2_224_HMAC:
          case CRYPTO_SHA2_256_HMAC:
            ret = gd32_hau_update(sw, buf, crd->crd_len);
            if (ret == OK && (crd->crd_flags & CRD_F_UPDATE) == 0)
              {
                ret = gd32_hau_final(sw, (FAR uint8_t *)crp->crp_mac);
              }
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
 *   Register the CAU and HAU algorithms, and the PKCAU key operations,
 *   with the crypto framework.  Called by crypto_backends_init() when
 *   CONFIG_CRYPTO_CRYPTODEV_HARDWARE is enabled.
 *
 ****************************************************************************/

void hwcr_init(void)
{
  int algs[CRYPTO_ALGORITHM_MAX + 1];
  int hwcr_id;

  hwcr_id = crypto_get_driverid(0);
  DEBUGASSERT(hwcr_id >= 0);

  memset(algs, 0, sizeof(algs));

#ifdef CONFIG_GD32H7_CAU
  algs[CRYPTO_AES_CBC]       = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_AES_192_CBC]   = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_AES_256_CBC]   = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_AES_CTR]       = CRYPTO_ALG_FLAG_SUPPORTED;
#endif

#ifdef CONFIG_GD32H7_HAU
  algs[CRYPTO_MD5]           = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA1]          = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA2_224]      = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA2_256]      = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_MD5_HMAC]      = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA1_HMAC]     = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA2_224_HMAC] = CRYPTO_ALG_FLAG_SUPPORTED;
  algs[CRYPTO_SHA2_256_HMAC] = CRYPTO_ALG_FLAG_SUPPORTED;
#endif

  crypto_register(hwcr_id, algs, gd32_newsession, gd32_freesession,
                  gd32_process);

#ifdef CONFIG_GD32H7_PKCAU
  /* The PKCAU is a driver of its own, for the key operations */

  DEBUGVERIFY(gd32_pkcau_register());
#endif
}
