/****************************************************************************
 * arch/arm/src/gd32w51x/gd32w51x_hau.c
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

/* Hash accelerator: MD5, SHA-1, SHA-224 and SHA-256.
 *
 * The Wi-Fi library uses the HAU too, and resets it each time.  No message
 * stays in the HAU between two calls: the context registers are saved at the
 * end of a call and restored by the next one (user manual, "HAU suspended
 * mode").  They can only be read when no block is being processed and there
 * is room for a new one, which is the case one word after the end of a
 * block.  The message is therefore given in a first piece of 17 words and
 * then in pieces of 16, and the last bytes are kept until gd32_hau_final().
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>

#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <errno.h>

#include <nuttx/mutex.h>

#include "arm_internal.h"
#include "hardware/gd32w51x_rcu.h"
#include "gd32w51x_hau.h"

#ifdef CONFIG_GD32W51X_HAU

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Polls of HAU_STAT: a block takes less than a hundred clock cycles, this is
 * only a safety net.
 */

#define HAU_TIMEOUT_COUNT  100000

/****************************************************************************
 * Private Data
 ****************************************************************************/

static rmutex_t g_hau_lock = NXRMUTEX_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_hau_wait
 *
 * Description:
 *   Wait until the HAU is not busy and has set a flag of HAU_STAT.
 *
 ****************************************************************************/

static int gd32_hau_wait(uint32_t flag)
{
  uint32_t stat;
  int i;

  for (i = 0; i < HAU_TIMEOUT_COUNT; i++)
    {
      stat = getreg32(GD32W51X_HAU_STAT);
      if ((stat & (flag | HAU_STAT_BUSY)) == flag)
        {
          return OK;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: gd32_hau_write
 *
 * Description:
 *   Write bytes to HAU_DI, the last word padded with zeros.  The HAU
 *   swaps the bytes of each word, and stalls the write while it is busy.
 *
 ****************************************************************************/

static void gd32_hau_write(const uint8_t *data, size_t len)
{
  uint32_t word;
  size_t n;

  for (; len > 0; data += n, len -= n)
    {
      n    = MIN(len, 4);
      word = 0;
      memcpy(&word, data, n);
      putreg32(word, GD32W51X_HAU_DI);
    }
}

/****************************************************************************
 * Name: gd32_hau_acquire
 *
 * Description:
 *   Take the HAU and put the state of a message in it.
 *
 ****************************************************************************/

static int gd32_hau_acquire(const struct gd32_hau_s *hau)
{
  uint32_t ctl = hau->ctl | HAU_CTL_DATAM_BYTE;
  int ret;
  int i;

  ret = nxrmutex_lock(&g_hau_lock);
  if (ret < 0)
    {
      return ret;
    }

  modifyreg32(GD32W51X_RCU_AHB2EN, 0, RCU_AHB2EN_HAUEN);
  modifyreg32(GD32W51X_RCU_AHB2RST, 0, RCU_AHB2RST_HAURST);
  modifyreg32(GD32W51X_RCU_AHB2RST, RCU_AHB2RST_HAURST, 0);

  putreg32(ctl, GD32W51X_HAU_CTL);
  putreg32(ctl | HAU_CTL_START, GD32W51X_HAU_CTL);

  if (hau->started)
    {
      for (i = 0; i < GD32_HAU_NCTXS; i++)
        {
          putreg32(hau->ctxs[i], GD32W51X_HAU_CTXS(i));
        }
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_hau_release
 *
 * Description:
 *   Clear the HAU, turn its clock off and release it.
 *
 ****************************************************************************/

static void gd32_hau_release(void)
{
  modifyreg32(GD32W51X_RCU_AHB2RST, 0, RCU_AHB2RST_HAURST);
  modifyreg32(GD32W51X_RCU_AHB2RST, RCU_AHB2RST_HAURST, 0);
  modifyreg32(GD32W51X_RCU_AHB2EN, RCU_AHB2EN_HAUEN, 0);
  nxrmutex_unlock(&g_hau_lock);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_hau_mutex
 *
 * Description:
 *   See gd32w51x_hau.h.
 *
 ****************************************************************************/

rmutex_t *gd32_hau_mutex(void)
{
  return &g_hau_lock;
}

/****************************************************************************
 * Name: gd32_hau_digestsize
 *
 * Description:
 *   See gd32w51x_hau.h.
 *
 ****************************************************************************/

size_t gd32_hau_digestsize(uint32_t alg)
{
  switch (alg)
    {
      case HAU_CTL_ALGM_MD5:
        return 16;

      case HAU_CTL_ALGM_SHA1:
        return 20;

      case HAU_CTL_ALGM_SHA224:
        return 28;

      default:
        return 32;
    }
}

/****************************************************************************
 * Name: gd32_hau_init
 *
 * Description:
 *   See gd32w51x_hau.h.
 *
 ****************************************************************************/

void gd32_hau_init(struct gd32_hau_s *hau, uint32_t alg)
{
  explicit_bzero(hau, sizeof(*hau));
  hau->ctl = alg;
}

/****************************************************************************
 * Name: gd32_hau_update
 *
 * Description:
 *   See gd32w51x_hau.h.
 *
 ****************************************************************************/

int gd32_hau_update(struct gd32_hau_s *hau, const void *data, size_t len)
{
  const uint8_t *src = data;
  size_t piece = hau->started ? GD32_HAU_BLOCK_SIZE : GD32_HAU_FIRST_SIZE;
  size_t n;
  int ret;
  int i;

  /* A piece is given to the HAU only when there are bytes after it, so that
   * gd32_hau_final() always writes the last word of the message.
   */

  if (hau->buflen + len > piece)
    {
      ret = gd32_hau_acquire(hau);
      if (ret < 0)
        {
          return ret;
        }

      while (hau->buflen + len > piece)
        {
          if (hau->buflen > 0)
            {
              n = piece - hau->buflen;
              memcpy(hau->buf + hau->buflen, src, n);
              gd32_hau_write(hau->buf, piece);
              hau->buflen = 0;
            }
          else
            {
              n = piece;
              gd32_hau_write(src, piece);
            }

          src  += n;
          len  -= n;
          piece = GD32_HAU_BLOCK_SIZE;
        }

      ret = gd32_hau_wait(HAU_STAT_DIF);
      if (ret == OK)
        {
          for (i = 0; i < GD32_HAU_NCTXS; i++)
            {
              hau->ctxs[i] = getreg32(GD32W51X_HAU_CTXS(i));
            }

          hau->started = true;
        }

      gd32_hau_release();
      if (ret < 0)
        {
          return ret;
        }
    }

  if (len > 0)
    {
      memcpy(hau->buf + hau->buflen, src, len);
      hau->buflen += len;
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_hau_final
 *
 * Description:
 *   See gd32w51x_hau.h.
 *
 ****************************************************************************/

int gd32_hau_final(struct gd32_hau_s *hau, uint8_t *digest)
{
  uint32_t vbl = HAU_CFG_VBL(8 * (hau->buflen % 4));
  uint32_t word;
  size_t i;
  int ret;

  ret = gd32_hau_acquire(hau);
  if (ret < 0)
    {
      return ret;
    }

  gd32_hau_write(hau->buf, hau->buflen);

  /* VBL is written before CALEN, not in the same write */

  putreg32(vbl, GD32W51X_HAU_CFG);
  putreg32(vbl | HAU_CFG_CALEN, GD32W51X_HAU_CFG);

  ret = gd32_hau_wait(HAU_STAT_CCF);
  if (ret == OK)
    {
      /* HAU_DO0..4 follow HAU_CFG, HAU_DO5..7 are at 0x324 */

      for (i = 0; i < gd32_hau_digestsize(hau->ctl) / 4; i++)
        {
          word = getreg32(i < 5 ? GD32W51X_HAU_DO0 + 4 * i :
                                  GD32W51X_HAU_DO5 + 4 * (i - 5));
          word = __builtin_bswap32(word);
          memcpy(digest + 4 * i, &word, 4);
        }
    }

  gd32_hau_release();
  return ret;
}

#endif /* CONFIG_GD32W51X_HAU */
