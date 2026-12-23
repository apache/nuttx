/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_efuse.c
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

/* EFUSE of the GD32H73x/75x as an efuse device.
 *
 * The efuse macro gives the user 384 bits in five parameters: user control
 * (32 bits), MCU reserved (32), debug password (64), AES key (128) and user
 * data (128) (hardware/gd32h73x_75x_efuse.h).  Each parameter is loaded
 * into its registers at reset.  A read operation loads a parameter again;
 * a program operation programs the bits that are 1 in the registers of a
 * byte range of one parameter (GD32H73x_75x user manual, 4.3).
 *
 * A bit goes from 0 to 1 once and never back.  The user control word holds
 * the security protection, the secure area, the debug access and the lock
 * bits, and the MCU reserved word the DCRP area and the firmware image
 * verification: a wrong value can make the chip unusable for good.
 * Programming is therefore refused unless the configuration allows the
 * bits that change:
 *
 *   CONFIG_GD32H7_EFUSE_WRITE_USER    user data
 *   CONFIG_GD32H7_EFUSE_WRITE_KEYS    debug password and AES key
 *   CONFIG_GD32H7_EFUSE_WRITE_CONFIG  defined bits of the user control and
 *                                     MCU reserved words
 *
 * The reserved bits and MCU_RSV[5:0] are never programmed.  The AES key
 * cannot be read: it is checked by the CRC-8 that the controller computes.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/crc8.h>
#include <nuttx/mutex.h>
#include <nuttx/efuse/efuse.h>

#include "arm_internal.h"
#include "hardware/gd32h73x_75x_efuse.h"
#include "gd32h7_efuse.h"

#ifdef CONFIG_GD32H7_EFUSE

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define EFUSE_STATC_ALL     (EFUSE_STATC_IAERRIC | EFUSE_STATC_PGIC | \
                             EFUSE_STATC_RDIC | EFUSE_STATC_PVIC)

/* Polls of EFUSE_STAT */

#define EFUSE_TIMEOUT       0x01000000

/* Defined bits of the MCU reserved word, without MCU_RSV[5:0] */

#define EFUSE_MCU_RSV_DEFINED 0xffff03c1

#define EFUSE_WORD_MASK     0xffffffff
#define EFUSE_AES_KEY_BYTES (EFUSE_AES_KEY_NWORDS * 4)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One parameter of the efuse */

struct efuse_area_s
{
  uint8_t word;    /* First 32-bit word */
  uint8_t nwords;  /* Number of words */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int efuse_read_field(FAR struct efuse_lowerhalf_s *lower,
                            FAR const efuse_desc_t *field[],
                            FAR uint8_t *data, size_t bit_size);
static int efuse_write_field(FAR struct efuse_lowerhalf_s *lower,
                             FAR const efuse_desc_t *field[],
                             FAR const uint8_t *data, size_t bit_size);
static int efuse_ioctl(FAR struct efuse_lowerhalf_s *lower, int cmd,
                       unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct efuse_area_s g_efuse_areas[] =
{
  { EFUSE_USER_CTL_WORD,  EFUSE_USER_CTL_NWORDS  },
  { EFUSE_MCU_RSV_WORD,   EFUSE_MCU_RSV_NWORDS   },
  { EFUSE_DP_WORD,        EFUSE_DP_NWORDS        },
  { EFUSE_AES_KEY_WORD,   EFUSE_AES_KEY_NWORDS   },
  { EFUSE_USER_DATA_WORD, EFUSE_USER_DATA_NWORDS },
};

static const struct efuse_ops_s g_efuse_ops =
{
  .read_field  = efuse_read_field,
  .write_field = efuse_write_field,
  .ioctl       = efuse_ioctl,
};

static struct efuse_lowerhalf_s g_efuse_lower =
{
  .ops = &g_efuse_ops,
};

static mutex_t g_efuse_lock = NXMUTEX_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efuse_area
 *
 * Description:
 *   The parameter that holds a word.
 *
 ****************************************************************************/

static FAR const struct efuse_area_s *efuse_area(unsigned int word)
{
  FAR const struct efuse_area_s *area;
  size_t i;

  for (i = 0; i < nitems(g_efuse_areas); i++)
    {
      area = &g_efuse_areas[i];
      if (word >= area->word && word < area->word + area->nwords)
        {
          return area;
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: efuse_allowed
 *
 * Description:
 *   The bits of a word that the configuration allows to program.
 *
 ****************************************************************************/

static uint32_t efuse_allowed(unsigned int word)
{
  uint32_t allowed = 0;

  if (word >= EFUSE_USER_DATA_WORD)
    {
#ifdef CONFIG_GD32H7_EFUSE_WRITE_USER
      allowed = EFUSE_WORD_MASK;
#endif
    }
  else if (word >= EFUSE_DP_WORD)
    {
#ifdef CONFIG_GD32H7_EFUSE_WRITE_KEYS
      allowed = EFUSE_WORD_MASK;
#endif
    }
  else
    {
#ifdef CONFIG_GD32H7_EFUSE_WRITE_CONFIG
      allowed = word == EFUSE_USER_CTL_WORD ? EFUSE_USER_CTL_DEFINED :
                                              EFUSE_MCU_RSV_DEFINED;
#endif
    }

  return allowed;
}

/****************************************************************************
 * Name: efuse_readable
 *
 * Description:
 *   The AES key cannot be read, and the debug password cannot while DPLK
 *   is set and the debug is secure JTAG or off (user manual 4.3.2).
 *
 ****************************************************************************/

static bool efuse_readable(unsigned int word)
{
  uint32_t uctl;

  if (word >= EFUSE_AES_KEY_WORD && word < EFUSE_USER_DATA_WORD)
    {
      return false;
    }

  if (word >= EFUSE_DP_WORD && word < EFUSE_AES_KEY_WORD)
    {
      uctl = getreg32(GD32H7_EFUSE_USER_CTL);
      return (uctl & EFUSE_USER_CTL_DPLK) == 0 ||
             (uctl & EFUSE_USER_CTL_JTAGNSW) == 0 ||
             (uctl & EFUSE_USER_CTL_NDBG0) == 0;
    }

  return true;
}

/****************************************************************************
 * Name: efuse_locked
 *
 * Description:
 *   True if a lock bit protects the bits "set" of a word.
 *
 ****************************************************************************/

static bool efuse_locked(unsigned int word, uint32_t set)
{
  uint32_t uctl = getreg32(GD32H7_EFUSE_USER_CTL);
  uint32_t mrsv = getreg32(GD32H7_EFUSE_MCU_RSV);

  if (word == EFUSE_USER_CTL_WORD)
    {
      return ((set & 0x0000ffff) != 0 &&
              (uctl & EFUSE_USER_CTL_UCLK) != 0) ||
             ((set & 0xffff0000) != 0 &&
              (uctl & EFUSE_USER_CTL_SCRLK) != 0);
    }

  if (word == EFUSE_MCU_RSV_WORD)
    {
      return ((set & 0x0000ffff) != 0 &&
              (mrsv & EFUSE_MCU_RSV_MCURSVLK) != 0) ||
             ((set & 0xffff0000) != 0 &&
              (mrsv & EFUSE_MCU_RSV_DCRPLK) != 0);
    }

  if (word < EFUSE_AES_KEY_WORD)
    {
      return (uctl & EFUSE_USER_CTL_DPLK) != 0;
    }

  if (word < EFUSE_USER_DATA_WORD)
    {
      return (uctl & EFUSE_USER_CTL_AESEN) != 0;
    }

  return (uctl & EFUSE_USER_CTL_UDLK) != 0;
}

/****************************************************************************
 * Name: efuse_check
 *
 * Description:
 *   Check that a word can go from current to value.
 *
 ****************************************************************************/

static int efuse_check(unsigned int word, uint32_t current, uint32_t value)
{
  uint32_t set = value & ~current;

  if ((current & ~value) != 0)
    {
      ferr("ERROR: efuse word %u: bits %08" PRIx32 " cannot go back to 0\n",
           word, current & ~value);
      return -EINVAL;
    }

  if ((set & ~efuse_allowed(word)) != 0)
    {
      ferr("ERROR: efuse word %u: bits %08" PRIx32 " are not allowed\n",
           word, set & ~efuse_allowed(word));
      return -EPERM;
    }

  if (set != 0 && efuse_locked(word, set))
    {
      ferr("ERROR: efuse word %u is locked\n", word);
      return -EACCES;
    }

  return OK;
}

/****************************************************************************
 * Name: efuse_wait
 *
 * Description:
 *   Wait for the end of a read (RDIF) or program (PGIF) operation.
 *
 ****************************************************************************/

static int efuse_wait(uint32_t done)
{
  uint32_t timeout = EFUSE_TIMEOUT;
  uint32_t stat;

  for (; ; )
    {
      stat = getreg32(GD32H7_EFUSE_STAT);
      if ((stat & (done | EFUSE_STAT_IAERRIF | EFUSE_STAT_PVIF)) != 0)
        {
          break;
        }

      if (--timeout == 0)
        {
          return -ETIMEDOUT;
        }
    }

  if ((stat & (EFUSE_STAT_IAERRIF | EFUSE_STAT_PVIF)) != 0)
    {
      ferr("ERROR: EFUSE_STAT %08" PRIx32 "\n", stat);
      return -EIO;
    }

  return OK;
}

/****************************************************************************
 * Name: efuse_start
 *
 * Description:
 *   Run an operation on "size" bytes from the efuse bit "addr".
 *
 ****************************************************************************/

static int efuse_start(uint32_t ctl, unsigned int addr, unsigned int size)
{
  putreg32(EFUSE_STATC_ALL, GD32H7_EFUSE_STATC);
  modifyreg32(GD32H7_EFUSE_CTL, EFUSE_CTL_EFRW | EFUSE_CTL_MPVEN, ctl);
  putreg32((size << EFUSE_ADDR_EFSIZE_SHIFT) |
           (addr << EFUSE_ADDR_EFADDR_SHIFT), GD32H7_EFUSE_ADDR);
  modifyreg32(GD32H7_EFUSE_CTL, 0, EFUSE_CTL_EFSTR);

  return efuse_wait((ctl & EFUSE_CTL_EFRW) != 0 ? EFUSE_STAT_PGIF :
                                                  EFUSE_STAT_RDIF);
}

/****************************************************************************
 * Name: efuse_load
 *
 * Description:
 *   Load a parameter again from the efuse macro into its registers.  The
 *   user control word cannot be read this way (illegal access): it is
 *   loaded at reset only.  Called with g_efuse_lock held.
 *
 ****************************************************************************/

static int efuse_load(FAR const struct efuse_area_s *area)
{
  if (area->word == EFUSE_USER_CTL_WORD)
    {
      return OK;
    }

  return efuse_start(0, area->word * GD32H7_EFUSE_WORD_BITS,
                     area->nwords * 4);
}

/****************************************************************************
 * Name: efuse_aes_crc_ok
 *
 * Description:
 *   Compare the CRC-8 that the controller computed over the key written to
 *   EFUSE_AES_KEYx with the one of the key (CRC-8 with the polynomial 0x07,
 *   no initial value and no final XOR; key byte 0 is AESKEY[7:0]).
 *
 ****************************************************************************/

static bool efuse_aes_crc_ok(FAR const uint32_t *value)
{
  uint8_t key[EFUSE_AES_KEY_BYTES];
  uint8_t crc;
  int i;

  for (i = 0; i < EFUSE_AES_KEY_BYTES; i++)
    {
      key[i] = value[i / 4] >> (8 * (i % 4));
    }

  crc = crc8smbus(key, sizeof(key));
  memset(key, 0, sizeof(key));

  if (crc != gd32h7_efuse_aes_key_crc())
    {
      ferr("ERROR: AES key CRC %02x, the controller computed %02x\n",
           crc, gd32h7_efuse_aes_key_crc());
      return false;
    }

  return true;
}

/****************************************************************************
 * Name: efuse_field_bits / efuse_check_field
 ****************************************************************************/

static size_t efuse_field_bits(FAR const efuse_desc_t *field[])
{
  size_t bits = 0;
  int i;

  for (i = 0; field[i] != NULL; i++)
    {
      bits += field[i]->bit_count;
    }

  return bits;
}

static int efuse_check_field(FAR const efuse_desc_t *field[])
{
  int i;

  for (i = 0; field[i] != NULL; i++)
    {
      if ((size_t)field[i]->bit_offset + field[i]->bit_count >
          GD32H7_EFUSE_TOTAL_BITS)
        {
          return -EINVAL;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: efuse_read_field
 *
 * Description:
 *   Read the bits of a field list: the first bit of the first descriptor
 *   goes to bit 0 of data[0], the next to bit 1, and so on.
 *
 ****************************************************************************/

static int efuse_read_field(FAR struct efuse_lowerhalf_s *lower,
                            FAR const efuse_desc_t *field[],
                            FAR uint8_t *data, size_t bit_size)
{
  unsigned int cached = EFUSE_NWORDS;
  uint32_t value = 0;
  size_t done = 0;
  size_t request;
  size_t bit;
  int ret;
  int i;

  if (field == NULL || data == NULL)
    {
      return -EINVAL;
    }

  ret = efuse_check_field(field);
  if (ret < 0)
    {
      return ret;
    }

  request = efuse_field_bits(field);
  if (bit_size != 0 && bit_size < request)
    {
      request = bit_size;
    }

  memset(data, 0, (request + 7) / 8);

  for (i = 0; field[i] != NULL && done < request; i++)
    {
      for (bit = 0; bit < field[i]->bit_count && done < request;
           bit++, done++)
        {
          size_t flat = field[i]->bit_offset + bit;
          unsigned int word = flat / GD32H7_EFUSE_WORD_BITS;

          if (word != cached)
            {
              ret = gd32h7_efuse_read(word, &value);
              if (ret < 0)
                {
                  return ret;
                }

              cached = word;
            }

          if ((value & (UINT32_C(1) << (flat % GD32H7_EFUSE_WORD_BITS))) !=
              0)
            {
              data[done / 8] |= 1 << (done % 8);
            }
        }
    }

  return OK;
}

/****************************************************************************
 * Name: efuse_write_field
 *
 * Description:
 *   Program the bits of a field list, from data in the layout of
 *   efuse_read_field().  The bits of the list are gathered per parameter
 *   and every parameter is checked before any of them is programmed.  The
 *   AES key must be given whole.
 *
 ****************************************************************************/

static int efuse_write_field(FAR struct efuse_lowerhalf_s *lower,
                             FAR const efuse_desc_t *field[],
                             FAR const uint8_t *data, size_t bit_size)
{
  FAR const struct efuse_area_s *area;
  uint32_t value[EFUSE_NWORDS];
  uint32_t mask[EFUSE_NWORDS];
  uint32_t current;
  bool pending[nitems(g_efuse_areas)];
  size_t done = 0;
  size_t request;
  size_t bit;
  size_t a;
  unsigned int w;
  int ret;
  int i;

  if (field == NULL || data == NULL)
    {
      return -EINVAL;
    }

  ret = efuse_check_field(field);
  if (ret < 0)
    {
      return ret;
    }

  request = efuse_field_bits(field);
  if (bit_size != 0 && bit_size < request)
    {
      request = bit_size;
    }

  memset(value, 0, sizeof(value));
  memset(mask, 0, sizeof(mask));

  for (i = 0; field[i] != NULL && done < request; i++)
    {
      for (bit = 0; bit < field[i]->bit_count && done < request;
           bit++, done++)
        {
          size_t flat = field[i]->bit_offset + bit;
          uint32_t wordbit = UINT32_C(1) << (flat % GD32H7_EFUSE_WORD_BITS);

          w = flat / GD32H7_EFUSE_WORD_BITS;
          mask[w] |= wordbit;
          if ((data[done / 8] & (1 << (done % 8))) != 0)
            {
              value[w] |= wordbit;
            }
        }
    }

  /* Merge each parameter with its content and check all of them */

  for (a = 0; a < nitems(g_efuse_areas); a++)
    {
      area = &g_efuse_areas[a];
      pending[a] = false;

      for (w = area->word; w < area->word + area->nwords; w++)
        {
          pending[a] |= mask[w] != 0;
        }

      if (!pending[a])
        {
          continue;
        }

      for (w = area->word; w < area->word + area->nwords; w++)
        {
          if (!efuse_readable(w))
            {
              if (mask[w] != EFUSE_WORD_MASK)
                {
                  return -EACCES;
                }

              current = 0;
            }
          else
            {
              ret = gd32h7_efuse_read(w, &current);
              if (ret < 0)
                {
                  return ret;
                }
            }

          value[w] = (current & ~mask[w]) | (value[w] & mask[w]);
          ret = efuse_check(w, current, value[w]);
          if (ret < 0)
            {
              return ret;
            }
        }
    }

  for (a = 0; a < nitems(g_efuse_areas); a++)
    {
      area = &g_efuse_areas[a];
      if (pending[a])
        {
          ret = gd32h7_efuse_program(area->word, area->nwords,
                                     &value[area->word]);
          if (ret < 0)
            {
              return ret;
            }
        }
    }

  return OK;
}

/****************************************************************************
 * Name: efuse_ioctl
 ****************************************************************************/

static int efuse_ioctl(FAR struct efuse_lowerhalf_s *lower, int cmd,
                       unsigned long arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_efuse_read
 ****************************************************************************/

int gd32h7_efuse_read(unsigned int word, FAR uint32_t *value)
{
  int ret;

  if (word >= EFUSE_NWORDS || value == NULL)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_efuse_lock);
  if (ret < 0)
    {
      return ret;
    }

  if (!efuse_readable(word))
    {
      ret = -EACCES;
    }
  else
    {
      ret = efuse_load(efuse_area(word));
      if (ret >= 0)
        {
          *value = getreg32(GD32H7_EFUSE_WORD(word));
        }
    }

  nxmutex_unlock(&g_efuse_lock);
  return ret;
}

/****************************************************************************
 * Name: gd32h7_efuse_program
 ****************************************************************************/

int gd32h7_efuse_program(unsigned int word, unsigned int nwords,
                         FAR const uint32_t *value)
{
  FAR const struct efuse_area_s *area = efuse_area(word);
  uint32_t current[EFUSE_NWORDS];
  uint32_t set[EFUSE_NWORDS];
  unsigned int first = EFUSE_NWORDS * 4;
  unsigned int last = 0;
  unsigned int byte;
  unsigned int w;
  bool aes;
  bool readable;
  int ret;

  if (area == NULL || value == NULL || nwords == 0 ||
      word + nwords > area->word + area->nwords)
    {
      return -EINVAL;
    }

  aes = area->word == EFUSE_AES_KEY_WORD;
  if (aes && (word != area->word || nwords != area->nwords))
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_efuse_lock);
  if (ret < 0)
    {
      return ret;
    }

  readable = efuse_readable(word);
  if (!readable && !aes)
    {
      ret = -EACCES;
      goto out;
    }

  ret = readable ? efuse_load(area) : OK;
  if (ret < 0)
    {
      goto out;
    }

  /* The bits to set, and the byte range of the parameter that holds
   * them: a program operation programs the bits that are 1 in the
   * registers, and a byte range keeps the half of a word that its lock
   * bit protects out of the operation.
   */

  memset(set, 0, sizeof(set));
  for (w = word; w < word + nwords; w++)
    {
      current[w] = readable ? getreg32(GD32H7_EFUSE_WORD(w)) : 0;
      ret = efuse_check(w, current[w], value[w - word]);
      if (ret < 0)
        {
          goto out;
        }

      set[w] = aes ? value[w - word] : value[w - word] & ~current[w];
      for (byte = 0; byte < 4; byte++)
        {
          if (((set[w] >> (8 * byte)) & 0xff) != 0 || aes)
            {
              unsigned int index = (w - area->word) * 4 + byte;

              first = index < first ? index : first;
              last  = index > last ? index : last;
            }
        }
    }

  if (first > last)
    {
      goto out;  /* Nothing to program */
    }

  /* Put the bits in the registers: the whole user control word, which the
   * controller never programs twice and which cannot be loaded again, the
   * new bits only for the others, which are loaded again afterwards.
   */

  if (area->word == EFUSE_USER_CTL_WORD)
    {
      putreg32(current[word] | set[word], GD32H7_EFUSE_USER_CTL);
    }
  else
    {
      for (w = area->word; w < area->word + area->nwords; w++)
        {
          putreg32(w >= word && w < word + nwords ? set[w] : 0,
                   GD32H7_EFUSE_WORD(w));
        }
    }

  if (aes && !efuse_aes_crc_ok(value))
    {
      ret = -EIO;
    }
  else
    {
      ret = efuse_start(EFUSE_CTL_EFRW | EFUSE_CTL_MPVEN,
                        area->word * GD32H7_EFUSE_WORD_BITS + first * 8,
                        last - first + 1);
    }

  modifyreg32(GD32H7_EFUSE_CTL, EFUSE_CTL_EFRW | EFUSE_CTL_MPVEN, 0);

  /* Bring the registers back to the content of the efuse and check it */

  if (area->word == EFUSE_USER_CTL_WORD)
    {
      if (ret < 0)
        {
          putreg32(current[word], GD32H7_EFUSE_USER_CTL);
        }
    }
  else if (aes)
    {
      if (ret < 0)
        {
          for (w = area->word; w < area->word + area->nwords; w++)
            {
              putreg32(0, GD32H7_EFUSE_WORD(w));
            }
        }
    }
  else
    {
      int ret2 = efuse_load(area);

      if (ret >= 0)
        {
          ret = ret2;
        }

      for (w = word; ret >= 0 && w < word + nwords; w++)
        {
          if (getreg32(GD32H7_EFUSE_WORD(w)) != value[w - word])
            {
              ret = -EIO;
            }
        }
    }

out:
  nxmutex_unlock(&g_efuse_lock);

  if (ret < 0)
    {
      ferr("ERROR: efuse words %u..%u failed: %d\n", word,
           word + nwords - 1, ret);
    }

  return ret;
}

/****************************************************************************
 * Name: gd32h7_efuse_aes_key_crc
 ****************************************************************************/

uint8_t gd32h7_efuse_aes_key_crc(void)
{
  return (getreg32(GD32H7_EFUSE_CTL) & EFUSE_CTL_AES_KEY_CRC_MASK) >>
         EFUSE_CTL_AES_KEY_CRC_SHIFT;
}

/****************************************************************************
 * Name: gd32h7_efuse_initialize
 ****************************************************************************/

int gd32h7_efuse_initialize(FAR const char *devpath)
{
  if (efuse_register(devpath, &g_efuse_lower) == NULL)
    {
      ferr("ERROR: The efuse was not registered at %s\n", devpath);
      return -ENODEV;
    }

  return OK;
}

#endif /* CONFIG_GD32H7_EFUSE */
