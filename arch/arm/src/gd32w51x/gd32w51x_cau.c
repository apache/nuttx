/****************************************************************************
 * arch/arm/src/gd32w51x/gd32w51x_cau.c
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
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <errno.h>

#include <nuttx/mutex.h>
#include <nuttx/crypto/crypto.h>

#include "arm_internal.h"
#include "hardware/gd32w51x_cau.h"
#include "hardware/gd32w51x_rcu.h"
#include "gd32w51x_cau.h"

#ifdef CONFIG_GD32W51X_CAU

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Number of polls of CAU_STAT0/CAU_CTL before giving up.  One AES block
 * takes a few tens of CAU clock cycles, so this is a safety net against a
 * stuck unit, not a real time budget.
 */

#define CAU_TIMEOUT_COUNT  100000

/* The data words are fed in memory order and the CAU swaps the bytes of
 * each word (DATAM = byte swapping), as in the GigaDevice AES examples.
 * The key and the initialization vector registers hold the big-endian
 * words of the byte strings: they are not affected by DATAM.
 *
 * The procedure follows the "Operating modes" section of the CAU chapter
 * of the user manual and gd32w51x_cau_aes.c of the vendor library:
 *
 *   - The CAU is disabled (CAUEN = 0) while the key size, the key, the
 *     mode and the IV are written.
 *   - AES-ECB and AES-CBC decryption first derive the decryption key
 *     schedule: ALGM = 0111, CAUEN = 1, then wait for BUSY = 0 and
 *     CAUEN = 0 (the CAU clears CAUEN by itself at the end).
 *   - The FIFOs are flushed, the CAU is enabled and each block is written
 *     as four words to CAU_DI; the four result words are read from CAU_DO
 *     once ONE (output FIFO not empty) is set.
 *
 * In CTR mode the CAU ignores CAUDIR (encryption and decryption are the
 * same operation) and only increments the 32 least significant bits of
 * the counter block.
 */

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Shared with the Wi-Fi library, which resets the CAU and turns its clock
 * off: nothing is kept in the CAU between two calls.
 */

static rmutex_t g_cau_lock = NXRMUTEX_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_cau_reset
 *
 * Description:
 *   Enable the CAU clock and reset the CAU, so that it starts from a known
 *   state (empty FIFOs, no key).
 *
 ****************************************************************************/

static void gd32_cau_reset(void)
{
  modifyreg32(GD32W51X_RCU_AHB2EN, 0, RCU_AHB2EN_CAUEN);
  modifyreg32(GD32W51X_RCU_AHB2RST, 0, RCU_AHB2RST_CAURST);
  modifyreg32(GD32W51X_RCU_AHB2RST, RCU_AHB2RST_CAURST, 0);
}

/****************************************************************************
 * Name: gd32_cau_getbe32
 *
 * Description:
 *   Return the big-endian 32-bit word at an unaligned address.
 *
 ****************************************************************************/

static uint32_t gd32_cau_getbe32(const uint8_t *p)
{
  return ((uint32_t)p[0] << 24) | (p[1] << 16) |
         (p[2] << 8) | p[3];
}

/****************************************************************************
 * Name: gd32_cau_setkey
 *
 * Description:
 *   Write the key registers.  An AES-128 key goes in KEY2H..KEY3L, an
 *   AES-192 key in KEY1H..KEY3L and an AES-256 key in KEY0H..KEY3L, most
 *   significant word first; the registers that are not used are cleared.
 *
 ****************************************************************************/

static void gd32_cau_setkey(const uint8_t *key, size_t keysize)
{
  uintptr_t regaddr = GD32W51X_CAU_KEY0H;
  size_t unused = (32 - keysize) / 4;
  size_t i;

  for (i = 0; i < unused; i++, regaddr += 4)
    {
      putreg32(0, regaddr);
    }

  for (i = 0; i < keysize; i += 4, regaddr += 4)
    {
      putreg32(gd32_cau_getbe32(&key[i]), regaddr);
    }
}

/****************************************************************************
 * Name: gd32_cau_setiv
 *
 * Description:
 *   Write the 16-byte initialization vector (or counter block) into
 *   IV0H, IV0L, IV1H and IV1L, most significant word first.
 *
 ****************************************************************************/

static void gd32_cau_setiv(const uint8_t *iv)
{
  putreg32(gd32_cau_getbe32(&iv[0]), GD32W51X_CAU_IV0H);
  putreg32(gd32_cau_getbe32(&iv[4]), GD32W51X_CAU_IV0L);
  putreg32(gd32_cau_getbe32(&iv[8]), GD32W51X_CAU_IV1H);
  putreg32(gd32_cau_getbe32(&iv[12]), GD32W51X_CAU_IV1L);
}

/****************************************************************************
 * Name: gd32_cau_waitstat
 *
 * Description:
 *   Wait until the CAU_STAT0 bits selected by mask are equal to value.
 *
 ****************************************************************************/

static int gd32_cau_waitstat(uint32_t mask, uint32_t value)
{
  int i;

  for (i = 0; i < CAU_TIMEOUT_COUNT; i++)
    {
      if ((getreg32(GD32W51X_CAU_STAT0) & mask) == value)
        {
          return OK;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: gd32_cau_keyprep
 *
 * Description:
 *   Derive the decryption key schedule from the key in the key registers
 *   (needed by AES-ECB and AES-CBC decryption only).
 *
 ****************************************************************************/

static int gd32_cau_keyprep(uint32_t ctl)
{
  int i;

  ctl |= CAU_CTL_ALGM_AES_KEY | CAU_CTL_CAUDIR;
  putreg32(ctl, GD32W51X_CAU_CTL);
  putreg32(ctl | CAU_CTL_CAUEN, GD32W51X_CAU_CTL);

  /* The CAU clears CAUEN when the key derivation is finished */

  for (i = 0; i < CAU_TIMEOUT_COUNT; i++)
    {
      if ((getreg32(GD32W51X_CAU_CTL) & CAU_CTL_CAUEN) == 0 &&
          (getreg32(GD32W51X_CAU_STAT0) & CAU_STAT0_BUSY) == 0)
        {
          return OK;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: gd32_cau_block
 *
 * Description:
 *   Process one 16-byte block.  in and out may overlap.
 *
 ****************************************************************************/

static int gd32_cau_block(uint8_t *out, const uint8_t *in)
{
  uint32_t data[4];
  int ret;
  int i;

  memcpy(data, in, sizeof(data));

  ret = gd32_cau_waitstat(CAU_STAT0_IEM, CAU_STAT0_IEM);
  if (ret < 0)
    {
      return ret;
    }

  for (i = 0; i < 4; i++)
    {
      putreg32(data[i], GD32W51X_CAU_DI);
    }

  for (i = 0; i < 4; i++)
    {
      ret = gd32_cau_waitstat(CAU_STAT0_ONE, CAU_STAT0_ONE);
      if (ret < 0)
        {
          return ret;
        }

      data[i] = getreg32(GD32W51X_CAU_DO);
    }

  memcpy(out, data, sizeof(data));
  explicit_bzero(data, sizeof(data));
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_cau_mutex
 *
 * Description:
 *   See gd32w51x_cau.h.
 *
 ****************************************************************************/

rmutex_t *gd32_cau_mutex(void)
{
  return &g_cau_lock;
}

/****************************************************************************
 * Name: gd32_aes_cypher
 *
 * Description:
 *   See gd32w51x_cau.h.
 *
 ****************************************************************************/

int gd32_aes_cypher(void *out, const void *in, size_t size,
                    const void *iv, const void *key, size_t keysize,
                    int mode, bool encrypt)
{
  const uint8_t *src = in;
  uint8_t *dst = out;
  uint8_t block[GD32_AES_BLOCK_SIZE];
  uint32_t ctl;
  size_t nbytes;
  int ret;

  switch (keysize)
    {
      case 16:
        ctl = CAU_CTL_KEYM_128;
        break;

      case 24:
        ctl = CAU_CTL_KEYM_192;
        break;

      case 32:
        ctl = CAU_CTL_KEYM_256;
        break;

      default:
        return -EINVAL;
    }

  if (key == NULL || (size > 0 && (in == NULL || out == NULL)))
    {
      return -EINVAL;
    }

  switch (mode)
    {
      case GD32_AES_MODE_ECB:
      case GD32_AES_MODE_CBC:
        if ((size % GD32_AES_BLOCK_SIZE) != 0 ||
            (mode == GD32_AES_MODE_CBC && iv == NULL))
          {
            return -EINVAL;
          }
        break;

      case GD32_AES_MODE_CTR:
        if (iv == NULL)
          {
            return -EINVAL;
          }
        break;

      default:
        return -EINVAL;
    }

  if (size == 0)
    {
      return OK;
    }

  ret = nxrmutex_lock(&g_cau_lock);
  if (ret < 0)
    {
      return ret;
    }

  gd32_cau_reset();

  /* The CAU must be disabled while it is configured */

  putreg32(ctl, GD32W51X_CAU_CTL);
  gd32_cau_setkey(key, keysize);

  if (!encrypt && mode != GD32_AES_MODE_CTR)
    {
      ret = gd32_cau_keyprep(ctl);
      if (ret < 0)
        {
          goto errout;
        }
    }

  switch (mode)
    {
      case GD32_AES_MODE_ECB:
        ctl |= CAU_CTL_ALGM_AES_ECB;
        break;

      case GD32_AES_MODE_CBC:
        ctl |= CAU_CTL_ALGM_AES_CBC;
        break;

      default:
        ctl |= CAU_CTL_ALGM_AES_CTR;
        break;
    }

  ctl |= CAU_CTL_DATAM_BYTE;
  if (!encrypt)
    {
      ctl |= CAU_CTL_CAUDIR;
    }

  putreg32(ctl, GD32W51X_CAU_CTL);

  if (mode != GD32_AES_MODE_ECB)
    {
      gd32_cau_setiv(iv);
    }

  putreg32(ctl | CAU_CTL_FFLUSH, GD32W51X_CAU_CTL);
  putreg32(ctl | CAU_CTL_CAUEN, GD32W51X_CAU_CTL);

  while (size > 0)
    {
      if (size >= GD32_AES_BLOCK_SIZE)
        {
          ret = gd32_cau_block(dst, src);
          nbytes = GD32_AES_BLOCK_SIZE;
        }
      else
        {
          /* Last block of a CTR message: pad with zeros and keep only the
           * bytes of the message.
           */

          memset(block, 0, sizeof(block));
          memcpy(block, src, size);
          ret = gd32_cau_block(block, block);
          memcpy(dst, block, size);
          explicit_bzero(block, sizeof(block));
          nbytes = size;
        }

      if (ret < 0)
        {
          goto errout;
        }

      src  += nbytes;
      dst  += nbytes;
      size -= nbytes;
    }

errout:

  /* The reset clears the key registers and the FIFOs */

  gd32_cau_reset();
  modifyreg32(GD32W51X_RCU_AHB2EN, RCU_AHB2EN_CAUEN, 0);
  nxrmutex_unlock(&g_cau_lock);
  return ret;
}

/****************************************************************************
 * Name: aes_cypher
 *
 * Description:
 *   The AES interface of include/nuttx/crypto/crypto.h, used for example
 *   by the crypto self test (CONFIG_CRYPTO_ALGTEST) and by the BCH
 *   encryption layer.  Only the ECB, CBC and CTR modes are supported.
 *
 ****************************************************************************/

#ifdef CONFIG_CRYPTO_AES
int aes_cypher(void *out, const void *in, size_t size,
               const void *iv, const void *key, size_t keysize,
               int mode, int encrypt)
{
  int gdmode;

  switch (mode)
    {
      case AES_MODE_ECB:
        gdmode = GD32_AES_MODE_ECB;
        break;

      case AES_MODE_CBC:
        gdmode = GD32_AES_MODE_CBC;
        break;

      case AES_MODE_CTR:
        gdmode = GD32_AES_MODE_CTR;
        break;

      default:
        return -EINVAL;
    }

  return gd32_aes_cypher(out, in, size, iv, key, keysize, gdmode,
                         encrypt != CYPHER_DECRYPT);
}
#endif

#endif /* CONFIG_GD32W51X_CAU */
