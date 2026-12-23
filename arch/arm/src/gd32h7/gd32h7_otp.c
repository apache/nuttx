/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_otp.c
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

/* OTP of the GD32H77x/78x as an efuse device.
 *
 * The OTP holds 208 words of 16 bits at 0x1fff0000, one every 32 bytes
 * (hardware/gd32h77x_78x_nvmc.h).  A word is read with a 16-bit load and
 * programmed with a 16-bit store while the PG bit of NVMC_CNVM_CTL is set;
 * the end and the errors are in NVMC_OTP_STAT (GD32H77x_78x firmware
 * library, nvmc_otp_halfword_program()).
 *
 * The OTP starts at 0 and a bit that is not locked can be programmed again,
 * to 1 or back to 0.  A lock bit set to 1 never goes back, and some
 * configuration bits (security protection, secure area, debug, image
 * verification) set their own lock when they are set (AN310 2.2.5).  Each
 * word of user data has 8 data bits and their 8 lock bits (user manual
 * 7.3.16).  The configuration words decide the security level, the debug
 * access and the boot of the chip: a wrong value can make the chip
 * unusable for good.  Programming is therefore refused unless the
 * configuration allows the word and the bits that change:
 *
 *   CONFIG_GD32H7_OTP_WRITE_USER          data bits of the user data
 *                                         (words 38..207)
 *   CONFIG_GD32H7_OTP_WRITE_USER_LOCK     lock bits of the user data words
 *                                         allowed by WRITE_USER or
 *                                         WRITE_KEYS
 *   CONFIG_GD32H7_OTP_WRITE_KEYS          debug password, AES key and the
 *                                         data bits of the public key
 *                                         hash (words 22..37)
 *   CONFIG_GD32H7_OTP_WRITE_CONFIG        data bits of NVMC_OTP_USER_CTL1
 *                                         (flash repair, DIE, OTA), with
 *                                         their lock bits left alone
 *   CONFIG_GD32H7_OTP_WRITE_IRREVERSIBLE  every defined bit of
 *                                         NVMC_OTP_USER_CTL0..4
 *
 * The reserved words of NVMC_OTP_USER_CTL5 are never programmed.  The
 * debug password and the AES key cannot be read.  A word is programmed only
 * with the VCORE undervoltage detector and the core power-down reset on,
 * as the user manual asks (CONFIG_GD32H7_VCORE_UVD).
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/cache.h>
#include <nuttx/irq.h>
#include <nuttx/efuse/efuse.h>

#include "arm_internal.h"
#include "hardware/gd32h7_memorymap.h"
#include "hardware/gd32h77x_78x_nvmc.h"
#include "hardware/gd32h7_pmu.h"
#include "gd32h7_progmem.h"
#include "gd32h7_otp.h"

#ifdef CONFIG_GD32H7_OTP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define OTP_ADDR(w)         (GD32H7_OTP_BASE + (w) * NVMC_OTP_STRIDE)

#define OTP_STAT_ERRORS     (NVMC_OTP_STAT_PGSERR | \
                             NVMC_OTP_STAT_MULTI_DATAERRF | \
                             NVMC_OTP_STAT_DATAERRF | \
                             NVMC_OTP_STAT_PGLKERRF)

/* Polls of NVMC_OTP_STAT, the count of the firmware library */

#define OTP_TIMEOUT         0x01000000

/* Defined bits of the configuration words: data bits in the low byte and
 * their lock bits in the high byte (NVMC_OTP_USER_CTL0, 1 and 5), the
 * secure and DCRP areas (2 and 3, locked by NVMC_OTP_USER_CTL4), and the
 * lock bits of NVMC_OTP_USER_CTL4.
 */

#define OTP_CTL0_LO_BITS    0x0707  /* VFALL, VFIMG, DISLFI and locks */
#define OTP_CTL0_HI_BITS    0xffff  /* NDBG .. DCRP_EFFCTL and locks */
#define OTP_CTL1_LO_DATA    0x007f  /* UPDATE_DISABLE .. ECNVM_DIE_DISABLE */
#define OTP_CTL1_LO_BITS    0x7f7f  /* The same and their locks */
#define OTP_AREA_LO_BITS    0xe1ff  /* Area start, region enables */
#define OTP_AREA_HI_BITS    0x01ff  /* Area end */
#define OTP_CTL4_LO_BITS    0x1c7f  /* Lock bits */

#define OTP_WORD_MASK       0xffff

/* Bits of a user data word that the configuration allows */

#ifdef CONFIG_GD32H7_OTP_WRITE_USER_LOCK
#  define OTP_USER_BITS     (NVMC_OTP_USER_DATA_MASK | \
                             NVMC_OTP_USER_LOCK_MASK)
#else
#  define OTP_USER_BITS     NVMC_OTP_USER_DATA_MASK
#endif

/* VCORE undervoltage detector at 0.8 V with the core power-down reset */

#define OTP_PMU_MASK        (PMU_CTL0_VUVDEN | PMU_CTL0_COREPDREN | \
                             PMU_CTL0_VUVDVC_MASK)
#define OTP_PMU_MONITOR     (PMU_CTL0_VUVDEN | PMU_CTL0_COREPDREN)

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int otp_read_field(FAR struct efuse_lowerhalf_s *lower,
                          FAR const efuse_desc_t *field[],
                          FAR uint8_t *data, size_t bit_size);
static int otp_write_field(FAR struct efuse_lowerhalf_s *lower,
                           FAR const efuse_desc_t *field[],
                           FAR const uint8_t *data, size_t bit_size);
static int otp_ioctl(FAR struct efuse_lowerhalf_s *lower, int cmd,
                     unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct efuse_ops_s g_otp_ops =
{
  .read_field  = otp_read_field,
  .write_field = otp_write_field,
  .ioctl       = otp_ioctl,
};

static struct efuse_lowerhalf_s g_otp_lower =
{
  .ops = &g_otp_ops,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: otp_write_only
 *
 * Description:
 *   The debug password and the AES key can be programmed but not read.
 *
 ****************************************************************************/

static bool otp_write_only(unsigned int word)
{
  return word >= NVMC_OTP_DBGPSWD_WORD && word < NVMC_OTP_USER_WORD;
}

/****************************************************************************
 * Name: otp_allowed
 *
 * Description:
 *   The bits of a word that the configuration allows to program.
 *
 ****************************************************************************/

static uint16_t otp_allowed(unsigned int word)
{
  uint16_t allowed = 0;

  if (word >= NVMC_OTP_HASH_WORD + NVMC_OTP_HASH_NWORDS)
    {
#ifdef CONFIG_GD32H7_OTP_WRITE_USER
      allowed = OTP_USER_BITS;
#endif
      return allowed;
    }

  if (word >= NVMC_OTP_HASH_WORD)
    {
#ifdef CONFIG_GD32H7_OTP_WRITE_KEYS
      allowed = OTP_USER_BITS;
#endif
      return allowed;
    }

  if (otp_write_only(word))
    {
#ifdef CONFIG_GD32H7_OTP_WRITE_KEYS
      allowed = OTP_WORD_MASK;
#endif
      return allowed;
    }

#ifdef CONFIG_GD32H7_OTP_WRITE_CONFIG
  if (word == NVMC_OTP_CFG_CTL1_LO)
    {
      allowed = OTP_CTL1_LO_DATA;
    }
#endif

#ifdef CONFIG_GD32H7_OTP_WRITE_IRREVERSIBLE
  switch (word)
    {
      case NVMC_OTP_CFG_CTL0_LO:
        allowed = OTP_CTL0_LO_BITS;
        break;

      case NVMC_OTP_CFG_CTL0_HI:
        allowed = OTP_CTL0_HI_BITS;
        break;

      case NVMC_OTP_CFG_CTL1_LO:
        allowed = OTP_CTL1_LO_BITS;
        break;

      case NVMC_OTP_CFG_CTL2_LO:
      case NVMC_OTP_CFG_CTL3_LO:
        allowed = OTP_AREA_LO_BITS;
        break;

      case NVMC_OTP_CFG_CTL2_HI:
      case NVMC_OTP_CFG_CTL3_HI:
        allowed = OTP_AREA_HI_BITS;
        break;

      case NVMC_OTP_CFG_CTL4_LO:
        allowed = OTP_CTL4_LO_BITS;
        break;

      default:
        break;
    }
#endif

  return allowed;
}

/****************************************************************************
 * Name: otp_wait
 *
 * Description:
 *   Wait for the end of a program operation of the OTP.
 *
 ****************************************************************************/

static int otp_wait(void)
{
  uint32_t timeout = OTP_TIMEOUT;
  uint32_t stat;

  for (; ; )
    {
      stat = getreg32(GD32H7_NVMC_OTP_STAT);
      if ((stat & NVMC_OTP_STAT_BUSY) == 0 &&
          (stat & (NVMC_OTP_STAT_ENDF | OTP_STAT_ERRORS)) != 0)
        {
          break;
        }

      if (--timeout == 0)
        {
          return -ETIMEDOUT;
        }
    }

  if ((stat & OTP_STAT_ERRORS) != 0)
    {
      ferr("ERROR: OTP_STAT %08" PRIx32 " (program at lock: word %"
           PRIu32 ")\n", stat,
           ((stat & NVMC_OTP_STAT_PGLKERR_ADDR_MASK) >>
            NVMC_OTP_STAT_PGLKERR_ADDR_SHIFT) / NVMC_OTP_STRIDE);
      return -EIO;
    }

  return OK;
}

/****************************************************************************
 * Name: otp_field_bits / otp_check_field
 ****************************************************************************/

static size_t otp_field_bits(FAR const efuse_desc_t *field[])
{
  size_t bits = 0;
  int i;

  for (i = 0; field[i] != NULL; i++)
    {
      bits += field[i]->bit_count;
    }

  return bits;
}

static int otp_check_field(FAR const efuse_desc_t *field[])
{
  int i;

  for (i = 0; field[i] != NULL; i++)
    {
      if ((size_t)field[i]->bit_offset + field[i]->bit_count >
          GD32H7_OTP_TOTAL_BITS)
        {
          return -EINVAL;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: otp_read_field
 *
 * Description:
 *   Read the bits of a field list: the first bit of the first descriptor
 *   goes to bit 0 of data[0], the next to bit 1, and so on.
 *
 ****************************************************************************/

static int otp_read_field(FAR struct efuse_lowerhalf_s *lower,
                          FAR const efuse_desc_t *field[],
                          FAR uint8_t *data, size_t bit_size)
{
  unsigned int cached = NVMC_OTP_NWORDS;
  uint16_t value = 0;
  size_t done = 0;
  size_t request;
  size_t bit;
  int ret;
  int i;

  if (field == NULL || data == NULL)
    {
      return -EINVAL;
    }

  ret = otp_check_field(field);
  if (ret < 0)
    {
      return ret;
    }

  request = otp_field_bits(field);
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
          unsigned int word = flat / GD32H7_OTP_WORD_BITS;

          if (word != cached)
            {
              ret = gd32h7_otp_read(word, &value);
              if (ret < 0)
                {
                  return ret;
                }

              cached = word;
            }

          if ((value & (1 << (flat % GD32H7_OTP_WORD_BITS))) != 0)
            {
              data[done / 8] |= 1 << (done % 8);
            }
        }
    }

  return OK;
}

/****************************************************************************
 * Name: otp_flush
 *
 * Description:
 *   Program the bits of mask in a word with value, keeping the others.  A
 *   write only word must be given whole.
 *
 ****************************************************************************/

static int otp_flush(unsigned int word, uint16_t value, uint16_t mask)
{
  uint16_t current;
  int ret;

  if (mask == 0)
    {
      return OK;
    }

  if (mask != OTP_WORD_MASK)
    {
      if (otp_write_only(word))
        {
          return -EACCES;
        }

      ret = gd32h7_otp_read(word, &current);
      if (ret < 0)
        {
          return ret;
        }

      value = (current & ~mask) | (value & mask);
    }

  return gd32h7_otp_write(word, value);
}

/****************************************************************************
 * Name: otp_write_field
 *
 * Description:
 *   Program the bits of a field list, from data in the layout of
 *   otp_read_field().  Every word of the list must be allowed before any of
 *   them is programmed.
 *
 ****************************************************************************/

static int otp_write_field(FAR struct efuse_lowerhalf_s *lower,
                           FAR const efuse_desc_t *field[],
                           FAR const uint8_t *data, size_t bit_size)
{
  unsigned int word = NVMC_OTP_NWORDS;
  uint16_t value = 0;
  uint16_t mask = 0;
  size_t done = 0;
  size_t request;
  size_t bit;
  int ret;
  int i;

  if (field == NULL || data == NULL)
    {
      return -EINVAL;
    }

  ret = otp_check_field(field);
  if (ret < 0)
    {
      return ret;
    }

  request = otp_field_bits(field);
  if (bit_size != 0 && bit_size < request)
    {
      request = bit_size;
    }

  /* Refuse the whole list if one of its words is not allowed at all */

  for (i = 0; field[i] != NULL && done < request; i++)
    {
      for (bit = 0; bit < field[i]->bit_count && done < request;
           bit++, done++)
        {
          if (otp_allowed((field[i]->bit_offset + bit) /
                          GD32H7_OTP_WORD_BITS) == 0)
            {
              return -EPERM;
            }
        }
    }

  done = 0;
  for (i = 0; field[i] != NULL && done < request; i++)
    {
      for (bit = 0; bit < field[i]->bit_count && done < request;
           bit++, done++)
        {
          size_t flat = field[i]->bit_offset + bit;
          unsigned int next = flat / GD32H7_OTP_WORD_BITS;
          uint16_t wordbit = 1 << (flat % GD32H7_OTP_WORD_BITS);

          if (next != word)
            {
              if (word < NVMC_OTP_NWORDS)
                {
                  ret = otp_flush(word, value, mask);
                  if (ret < 0)
                    {
                      return ret;
                    }
                }

              word  = next;
              value = 0;
              mask  = 0;
            }

          mask |= wordbit;
          if ((data[done / 8] & (1 << (done % 8))) != 0)
            {
              value |= wordbit;
            }
        }
    }

  return word < NVMC_OTP_NWORDS ? otp_flush(word, value, mask) : OK;
}

/****************************************************************************
 * Name: otp_ioctl
 ****************************************************************************/

static int otp_ioctl(FAR struct efuse_lowerhalf_s *lower, int cmd,
                     unsigned long arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_otp_read
 ****************************************************************************/

int gd32h7_otp_read(unsigned int word, FAR uint16_t *value)
{
  uintptr_t addr = OTP_ADDR(word);
  uint32_t stat;
  int ret;

  if (word >= NVMC_OTP_NWORDS || value == NULL)
    {
      return -EINVAL;
    }

  if (otp_write_only(word))
    {
      return -EACCES;
    }

  ret = gd32h7_nvmc_take(false);
  if (ret < 0)
    {
      return ret;
    }

  if ((getreg32(GD32H7_NVMC_OTP_STAT) & NVMC_OTP_STAT_BUSY) != 0)
    {
      gd32h7_nvmc_give(false);
      return -EBUSY;
    }

  putreg32(NVMC_OTP_STAT_ENDF | OTP_STAT_ERRORS, GD32H7_NVMC_OTP_STAT);
  up_invalidate_dcache(addr, addr + NVMC_OTP_STRIDE);
  *value = getreg16(addr);
  stat = getreg32(GD32H7_NVMC_OTP_STAT);
  gd32h7_nvmc_give(false);

  if ((stat & NVMC_OTP_STAT_MULTI_DATAERRF) != 0)
    {
      ferr("ERROR: OTP word %u: uncorrectable error\n", word);
      return -EIO;
    }

  if ((stat & NVMC_OTP_STAT_DATAERRF) != 0)
    {
      fwarn("WARNING: OTP word %u: corrected error\n", word);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32h7_otp_write
 ****************************************************************************/

int gd32h7_otp_write(unsigned int word, uint16_t value)
{
  uintptr_t addr = OTP_ADDR(word);
  bool readable = !otp_write_only(word);
  uint16_t changed = OTP_WORD_MASK;
  uint16_t current;
  irqstate_t flags;
  int ret;

  if (word >= NVMC_OTP_NWORDS)
    {
      return -EINVAL;
    }

  if (readable)
    {
      ret = gd32h7_otp_read(word, &current);
      if (ret < 0)
        {
          return ret;
        }

      changed = current ^ value;
      if (changed == 0)
        {
          return OK;
        }
    }

  if ((changed & ~otp_allowed(word)) != 0)
    {
      ferr("ERROR: OTP word %u: bits %04x are not allowed\n", word,
           changed & ~otp_allowed(word));
      return -EPERM;
    }

  /* The user manual (7.3.16) asks for a monitored supply while the OTP is
   * programmed: gd32h7_pmu_vcore_protect() sets it at boot.
   */

  if ((getreg32(GD32H7_PMU_CTL0) & OTP_PMU_MASK) != OTP_PMU_MONITOR)
    {
      ferr("ERROR: OTP word %u: VCORE monitor off (PMU_CTL0 %08" PRIx32
           ")\n", word, getreg32(GD32H7_PMU_CTL0));
      return -EIO;
    }

  ret = gd32h7_nvmc_take(true);
  if (ret < 0)
    {
      return ret;
    }

  if ((getreg32(GD32H7_NVMC_OTP_STAT) & NVMC_OTP_STAT_BUSY) != 0)
    {
      ret = -EBUSY;
    }
  else
    {
      putreg32(NVMC_OTP_STAT_ENDF | OTP_STAT_ERRORS, GD32H7_NVMC_OTP_STAT);
      modifyreg32(GD32H7_NVMC_CNVM_CTL, 0, NVMC_CNVM_CTL_PG);
      UP_MB();

      flags = enter_critical_section();
      putreg16(value, addr);
      UP_DSB();
      leave_critical_section(flags);

      ret = otp_wait();
      modifyreg32(GD32H7_NVMC_CNVM_CTL, NVMC_CNVM_CTL_PG, 0);
    }

  gd32h7_nvmc_give(true);
  up_invalidate_dcache(addr, addr + NVMC_OTP_STRIDE);

  if (ret >= 0 && readable)
    {
      ret = gd32h7_otp_read(word, &current);
      if (ret >= 0 && current != value)
        {
          ret = -EIO;
        }
    }

  if (ret < 0)
    {
      ferr("ERROR: OTP word %u <- %04x failed: %d\n", word, value, ret);
    }

  return ret;
}

/****************************************************************************
 * Name: gd32h7_otp_initialize
 ****************************************************************************/

int gd32h7_otp_initialize(FAR const char *devpath)
{
  if (efuse_register(devpath, &g_otp_lower) == NULL)
    {
      ferr("ERROR: The OTP was not registered at %s\n", devpath);
      return -ENODEV;
    }

  return OK;
}

#endif /* CONFIG_GD32H7_OTP */
