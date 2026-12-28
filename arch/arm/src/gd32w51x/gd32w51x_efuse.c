/****************************************************************************
 * arch/arm/src/gd32w51x/gd32w51x_efuse.c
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

/* EFUSE of the GD32W51x as a read-only efuse device.
 *
 * The efuse macro holds 256 bytes, split into parameters.  Each parameter
 * has its own registers (hardware/gd32w51x_efuse.h).  The control bytes and
 * the product UID are loaded into them at reset; the RoTPK key, the RF data
 * and the user data need a read operation first, or are read from the
 * registers only once their lock bit is set.  The RF data are read one byte
 * per operation (a read of the whole parameter ends with OBERIF), the others
 * as a whole.
 *
 * The bit offset of an efuse field is that of the efuse macro: byte * 8 +
 * bit.  A field that touches a secret (AES key, debug password, IAK/GSSA,
 * hardware unique key) or a reserved byte is refused with EACCES.
 *
 * A bit goes from 0 to 1 once and never back.  Only the user data can be
 * programmed, and only with CONFIG_GD32W51X_EFUSE_WRITE_USER; the last two
 * bytes hold the factory calibration of VREFINT and are always refused.  So
 * are the control bytes: they can close the debug port or stop the chip
 * from booting.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>

#include <inttypes.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/mutex.h>
#include <nuttx/efuse/efuse.h>

#include "arm_internal.h"
#include "hardware/gd32w51x_rcu.h"
#include "gd32w51x_efuse.h"

#ifdef CONFIG_GD32W51X_EFUSE

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Polls of EFUSE_CS */

#define EFUSE_TIMEOUT       1000000

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One readable parameter of the efuse */

struct gd32_efuse_area_s
{
  uint8_t  byte;     /* First byte in the efuse macro */
  uint8_t  nbytes;   /* Number of bytes */
  uint8_t  chunk;    /* Bytes per read operation, 0: loaded at reset */
  uint8_t  lockbit;  /* Lock bit, in the register below */
  uint32_t lockreg;  /* Register of the lock bit */
  uint32_t reg;      /* First register */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32_efuse_read_field(struct efuse_lowerhalf_s *lower,
                                 const efuse_desc_t *field[],
                                 uint8_t *data, size_t bit_size);
static int gd32_efuse_write_field(struct efuse_lowerhalf_s *lower,
                                  const efuse_desc_t *field[],
                                  const uint8_t *data, size_t bit_size);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct gd32_efuse_area_s g_efuse_areas[] =
{
  {
    EFUSE_CTL_BYTE, EFUSE_CTL_NBYTES, 0, 0, 0,
    GD32W51X_EFUSE_CTL
  },
  {
    EFUSE_TZCTL_BYTE, EFUSE_TZCTL_NBYTES, 0, 0, 0,
    GD32W51X_EFUSE_TZCTL
  },
  {
    EFUSE_FPCTL_BYTE, EFUSE_FPCTL_NBYTES, 0, 0, 0,
    GD32W51X_EFUSE_FPCTL
  },
  {
    EFUSE_USERCTL_BYTE, EFUSE_USERCTL_NBYTES, 0, 0, 0,
    GD32W51X_EFUSE_USERCTL
  },
  {
    EFUSE_ROTPK_BYTE, EFUSE_ROTPK_NBYTES, EFUSE_ROTPK_NBYTES,
    EFUSE_TZCTL_ROTLK, GD32W51X_EFUSE_TZCTL,
    GD32W51X_EFUSE_ROTPK
  },
  {
    EFUSE_PUID_BYTE, EFUSE_PUID_NBYTES, 0, 0, 0,
    GD32W51X_EFUSE_PUID
  },
  {
    EFUSE_RFDATA_BYTE, EFUSE_RFDATA_NBYTES, 1,
    EFUSE_TZCTL_RFLK, GD32W51X_EFUSE_TZCTL,
    GD32W51X_EFUSE_RFDATA
  },
  {
    EFUSE_USER_BYTE, EFUSE_USER_NBYTES, EFUSE_USER_NBYTES,
    EFUSE_USERCTL_UDLK, GD32W51X_EFUSE_USERCTL,
    GD32W51X_EFUSE_USER
  },
};

static const struct efuse_ops_s g_efuse_ops =
{
  .read_field  = gd32_efuse_read_field,
  .write_field = gd32_efuse_write_field,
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
 * Name: gd32_efuse_area
 *
 * Description:
 *   Return the readable parameter that holds a byte of the efuse, or NULL.
 *
 ****************************************************************************/

static const struct gd32_efuse_area_s *gd32_efuse_area(size_t byte)
{
  size_t i;

  for (i = 0; i < nitems(g_efuse_areas); i++)
    {
      if (byte >= g_efuse_areas[i].byte &&
          byte < g_efuse_areas[i].byte + g_efuse_areas[i].nbytes)
        {
          return &g_efuse_areas[i];
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: gd32_efuse_start
 *
 * Description:
 *   Run one read (rw is 0) or program (rw is EFUSE_CS_EFRW) operation of
 *   "nbytes" bytes from "byte".
 *
 ****************************************************************************/

static int gd32_efuse_start(uint32_t rw, uint32_t byte, uint32_t nbytes)
{
  uint32_t flag = rw != 0 ? EFUSE_CS_PGIF : EFUSE_CS_RDIF;
  uint32_t clear = EFUSE_CS_PGIC | EFUSE_CS_RDIC | EFUSE_CS_OBERIC;
  uint32_t timeout = EFUSE_TIMEOUT;
  uint32_t cs;

  modifyreg32(GD32W51X_EFUSE_CS, EFUSE_CS_EFRW, clear);
  modifyreg32(GD32W51X_EFUSE_CS, clear, rw);
  putreg32((nbytes << EFUSE_ADDR_EFSIZE_SHIFT) |
           (byte << EFUSE_ADDR_EFADDR_SHIFT), GD32W51X_EFUSE_ADDR);
  modifyreg32(GD32W51X_EFUSE_CS, 0, EFUSE_CS_EFSTR);

  do
    {
      cs = getreg32(GD32W51X_EFUSE_CS);
      if ((cs & EFUSE_CS_OBERIF) != 0)
        {
          ferr("ERROR: EFUSE_CS %08" PRIx32 "\n", cs);
          return -EIO;
        }

      if ((cs & flag) != 0)
        {
          return OK;
        }
    }
  while (--timeout > 0);

  ferr("ERROR: Timeout, EFUSE_CS %08" PRIx32 "\n", cs);
  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: gd32_efuse_load
 *
 * Description:
 *   Load a parameter from the efuse macro into its registers.  Called with
 *   g_efuse_lock held.
 *
 ****************************************************************************/

static int gd32_efuse_load(const struct gd32_efuse_area_s *area)
{
  uint32_t offset;
  int ret;

  if (area->chunk == 0 ||
      (getreg32(area->lockreg) & area->lockbit) != 0)
    {
      return OK;
    }

  for (offset = 0; offset < area->nbytes; offset += area->chunk)
    {
      ret = gd32_efuse_start(0, area->byte + offset, area->chunk);
      if (ret < 0)
        {
          return ret;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_efuse_program
 *
 * Description:
 *   Program the bits "set" of one word of the user data and read them back.
 *   Called with g_efuse_lock held.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32W51X_EFUSE_WRITE_USER
static int gd32_efuse_program(const struct gd32_efuse_area_s *area,
                              uint32_t word, uint32_t set)
{
  uint32_t reg = area->reg + word * 4;
  uint32_t bgpu;
  int ret;

  /* The vendor library powers the bandgap up to program */

  bgpu = getreg32(GD32W51X_RCU_CFG1) & RCU_CFG1_BGPU;
  modifyreg32(GD32W51X_RCU_CFG1, 0, RCU_CFG1_BGPU);

  putreg32(set, reg);
  ret = gd32_efuse_start(EFUSE_CS_EFRW, area->byte + word * 4, 4);
  modifyreg32(GD32W51X_EFUSE_CS, EFUSE_CS_EFRW, 0);

  if (bgpu == 0)
    {
      modifyreg32(GD32W51X_RCU_CFG1, RCU_CFG1_BGPU, 0);
    }

  if (ret < 0)
    {
      return ret;
    }

  /* Clear the register, so that the check sees the efuse macro */

  putreg32(0, reg);
  ret = gd32_efuse_load(area);
  if (ret < 0)
    {
      return ret;
    }

  if ((getreg32(reg) & set) != set)
    {
      ferr("ERROR: User word %" PRIu32 " did not keep the bits\n", word);
      return -EIO;
    }

  return OK;
}
#endif

/****************************************************************************
 * Name: gd32_efuse_read_field
 *
 * Description:
 *   Read the bits of a field list: the first bit of the first descriptor
 *   goes to bit 0 of data[0], the next to bit 1, and so on.  The whole list
 *   is checked before anything is read.
 *
 ****************************************************************************/

static int gd32_efuse_read_field(struct efuse_lowerhalf_s *lower,
                                 const efuse_desc_t *field[],
                                 uint8_t *data, size_t bit_size)
{
  const struct gd32_efuse_area_s *loaded = NULL;
  const struct gd32_efuse_area_s *area;
  size_t request = 0;
  size_t done = 0;
  size_t bit;
  size_t end;
  size_t offset;
  uint32_t value;
  int ret;
  int i;

  if (field == NULL || data == NULL)
    {
      return -EINVAL;
    }

  for (i = 0; field[i] != NULL; i++)
    {
      end = field[i]->bit_offset + field[i]->bit_count;
      if (end > EFUSE_NBYTES * 8)
        {
          return -EINVAL;
        }

      for (bit = field[i]->bit_offset; bit < end; bit++)
        {
          if (gd32_efuse_area(bit / 8) == NULL)
            {
              return -EACCES;
            }
        }

      request += field[i]->bit_count;
    }

  if (bit_size != 0 && bit_size < request)
    {
      request = bit_size;
    }

  ret = gd32_efuse_lock();
  if (ret < 0)
    {
      return ret;
    }

  memset(data, 0, (request + 7) / 8);

  for (i = 0; field[i] != NULL && done < request; i++)
    {
      end = field[i]->bit_offset + field[i]->bit_count;
      for (bit = field[i]->bit_offset; bit < end && done < request;
           bit++, done++)
        {
          area = gd32_efuse_area(bit / 8);
          if (area != loaded)
            {
              ret = gd32_efuse_load(area);
              if (ret < 0)
                {
                  goto out;
                }

              loaded = area;
            }

          offset = bit - area->byte * 8;
          value  = getreg32(area->reg + offset / 32 * 4);
          if ((value & (UINT32_C(1) << (offset % 32))) != 0)
            {
              data[done / 8] |= 1 << (done % 8);
            }
        }
    }

out:
  gd32_efuse_unlock();
  return ret;
}

/****************************************************************************
 * Name: gd32_efuse_write_field
 *
 * Description:
 *   Program the bits of a field list, from data in the layout of
 *   gd32_efuse_read_field().  The whole list is checked before anything is
 *   programmed, and every word is read back.  Programming is permanent.
 *
 ****************************************************************************/

static int gd32_efuse_write_field(struct efuse_lowerhalf_s *lower,
                                  const efuse_desc_t *field[],
                                  const uint8_t *data, size_t bit_size)
{
#ifdef CONFIG_GD32W51X_EFUSE_WRITE_USER
  const struct gd32_efuse_area_s *area = gd32_efuse_area(EFUSE_USER_BYTE);
  uint32_t set[EFUSE_USER_NBYTES / 4];
  size_t request = 0;
  size_t done = 0;
  size_t bit;
  size_t end;
  size_t offset;
  uint32_t current;
  uint32_t mask;
  int ret;
  int i;

  if (field == NULL || data == NULL)
    {
      return -EINVAL;
    }

  for (i = 0; field[i] != NULL; i++)
    {
      end = field[i]->bit_offset + field[i]->bit_count;
      if (end > EFUSE_NBYTES * 8)
        {
          return -EINVAL;
        }

      if (field[i]->bit_offset < EFUSE_USER_BYTE * 8 ||
          end > EFUSE_VREFINT_BYTE * 8)
        {
          return -EPERM;
        }

      request += field[i]->bit_count;
    }

  if (bit_size != 0 && bit_size < request)
    {
      request = bit_size;
    }

  ret = gd32_efuse_lock();
  if (ret < 0)
    {
      return ret;
    }

  if ((getreg32(area->lockreg) & area->lockbit) != 0)
    {
      ret = -EACCES;
      goto out;
    }

  ret = gd32_efuse_load(area);
  if (ret < 0)
    {
      goto out;
    }

  /* Gather the bits that go from 0 to 1 */

  memset(set, 0, sizeof(set));

  for (i = 0; field[i] != NULL && done < request; i++)
    {
      end = field[i]->bit_offset + field[i]->bit_count;
      for (bit = field[i]->bit_offset; bit < end && done < request;
           bit++, done++)
        {
          offset  = bit - EFUSE_USER_BYTE * 8;
          mask    = UINT32_C(1) << (offset % 32);
          current = getreg32(area->reg + offset / 32 * 4) & mask;

          if ((data[done / 8] & (1 << (done % 8))) == 0)
            {
              if (current != 0)
                {
                  ret = -EINVAL;
                  goto out;
                }
            }
          else if (current == 0)
            {
              set[offset / 32] |= mask;
            }
        }
    }

  for (offset = 0; offset < nitems(set) && ret == OK; offset++)
    {
      if (set[offset] != 0)
        {
          ret = gd32_efuse_program(area, offset, set[offset]);
        }
    }

out:
  gd32_efuse_unlock();
  return ret;
#else
  return -EPERM;
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_efuse_lock / gd32_efuse_unlock
 *
 * Description:
 *   Take and release the efuse controller.
 *
 ****************************************************************************/

int gd32_efuse_lock(void)
{
  return nxmutex_lock(&g_efuse_lock);
}

void gd32_efuse_unlock(void)
{
  nxmutex_unlock(&g_efuse_lock);
}

/****************************************************************************
 * Name: gd32_efuse_initialize
 *
 * Description:
 *   Register the efuse as an efuse character device.
 *
 ****************************************************************************/

int gd32_efuse_initialize(const char *devpath)
{
  if (efuse_register(devpath, &g_efuse_lower) == NULL)
    {
      ferr("ERROR: The efuse was not registered at %s\n", devpath);
      return -ENODEV;
    }

  return OK;
}

#endif /* CONFIG_GD32W51X_EFUSE */
