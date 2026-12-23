/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_rtdec.c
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
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>

#include "arm_internal.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_rtdec.h"
#include "gd32h7_rtdec.h"

#ifdef CONFIG_GD32H7_RTDEC

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32h7_rtdec_s
{
  uintptr_t base;      /* RTDEC registers */
  uintptr_t winbase;   /* OSPI memory-mapped window */
  size_t    winsize;   /* Size of the external memory */
  uint32_t  clken;     /* Clock enable bit in RCU_AHB3EN */
  int       irq;       /* RTDEC interrupt */
  bool      present;   /* The OSPI in front is enabled */
  bool      init;      /* Clock on, interrupt attached */
  uint32_t  errors;    /* Error flags seen by the interrupt */
  mutex_t   lock;      /* Serializes the register updates */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gd32h7_rtdec_s g_rtdec[2] =
{
  {
    .base    = GD32H7_RTDEC0_BASE,
    .winbase = GD32H7_OSPI0_MEM_BASE,
#ifdef CONFIG_GD32H7_RTDEC0
    .winsize = (size_t)1 << CONFIG_GD32H7_OSPI0_SIZE_LOG2,
    .present = true,
#endif
    .clken   = RCU_AHB3EN_RTDEC0EN,
    .irq     = GD32H7_IRQ_RTDEC0,
    .lock    = NXMUTEX_INITIALIZER,
  },
  {
    .base    = GD32H7_RTDEC1_BASE,
    .winbase = GD32H7_OSPI1_MEM_BASE,
#ifdef CONFIG_GD32H7_RTDEC1
    .winsize = (size_t)1 << CONFIG_GD32H7_OSPI1_SIZE_LOG2,
    .present = true,
#endif
    .clken   = RCU_AHB3EN_RTDEC1EN,
    .irq     = GD32H7_IRQ_RTDEC1,
    .lock    = NXMUTEX_INITIALIZER,
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_rtdec_interrupt
 *
 * Description:
 *   Record and clear the error flags.  Only the kind of error is logged,
 *   never a key, a nonce or an address.
 *
 ****************************************************************************/

static int gd32h7_rtdec_interrupt(int irq, void *context, void *arg)
{
  struct gd32h7_rtdec_s *priv = arg;
  uint32_t flags;

  flags = getreg32(GD32H7_RTDEC_INTF(priv->base)) & RTDEC_INT_ALL;
  putreg32(flags, GD32H7_RTDEC_INTC(priv->base));
  priv->errors |= flags;

  _err("RTDEC%d error%s%s%s\n", priv == &g_rtdec[0] ? 0 : 1,
       (flags & RTDEC_INT_SEC) ? " security" : "",
       (flags & RTDEC_INT_ECON) ? " mode" : "",
       (flags & RTDEC_INT_KE) ? " key" : "");
  return OK;
}

/****************************************************************************
 * Name: gd32h7_rtdec_get
 *
 * Description:
 *   Check the arguments, take the lock of the instance and turn it on the
 *   first time.  The RTDEC is not reset: a key loaded by an earlier boot
 *   stage stays in place.
 *
 ****************************************************************************/

static struct gd32h7_rtdec_s *gd32h7_rtdec_get(int rtdec, int area,
                                               int *ret)
{
  struct gd32h7_rtdec_s *priv;

  if (rtdec < 0 || rtdec > 1 || area < 0 || area >= GD32H7_RTDEC_NAREAS ||
      !g_rtdec[rtdec].present)
    {
      *ret = -EINVAL;
      return NULL;
    }

  priv = &g_rtdec[rtdec];
  *ret = nxmutex_lock(&priv->lock);
  if (*ret < 0)
    {
      return NULL;
    }

  if (!priv->init)
    {
      modifyreg32(GD32H7_RCU_AHB3EN, 0, priv->clken);

      *ret = irq_attach(priv->irq, gd32h7_rtdec_interrupt, priv);
      if (*ret < 0)
        {
          nxmutex_unlock(&priv->lock);
          return NULL;
        }

      putreg32(RTDEC_INT_ALL, GD32H7_RTDEC_INTC(priv->base));
      putreg32(RTDEC_INT_ALL, GD32H7_RTDEC_INTEN(priv->base));
      up_enable_irq(priv->irq);
      priv->init = true;
    }

  return priv;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_rtdec_setkey
 ****************************************************************************/

int gd32h7_rtdec_setkey(int rtdec, int area, enum gd32h7_rtdec_mode_e mode,
                        const uint8_t *key, uint8_t crc)
{
  struct gd32h7_rtdec_s *priv;
  uint32_t regval;
  uint32_t word;
  int ret;
  int i;

  if (key == NULL || (unsigned int)mode > GD32H7_RTDEC_MODE_BOTH)
    {
      return -EINVAL;
    }

  priv = gd32h7_rtdec_get(rtdec, area, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  regval = getreg32(GD32H7_RTDEC_ARECFG(priv->base, area));
  if ((regval & (RTDEC_ARECFG_KLK | RTDEC_ARECFG_CFGLK)) != 0)
    {
      ret = -EPERM;
      goto out;
    }

  /* The mode first: writing it clears the key and its CRC */

  regval &= ~(RTDEC_ARECFG_MODE_MASK | RTDEC_ARECFG_EN);
  regval |= (uint32_t)mode << RTDEC_ARECFG_MODE_SHIFT;
  putreg32(regval, GD32H7_RTDEC_ARECFG(priv->base, area));

  /* KEY0 to KEY3 in this order, each word in little endian order */

  for (i = 0; i < 4; i++)
    {
      word = (uint32_t)key[4 * i] |
             ((uint32_t)key[4 * i + 1] << 8) |
             ((uint32_t)key[4 * i + 2] << 16) |
             ((uint32_t)key[4 * i + 3] << 24);
      putreg32(word, GD32H7_RTDEC_AREKEY(priv->base, area, i));
    }

  explicit_bzero(&word, sizeof(word));

  regval = getreg32(GD32H7_RTDEC_ARECFG(priv->base, area));
  if (((regval & RTDEC_ARECFG_KCRC_MASK) >> RTDEC_ARECFG_KCRC_SHIFT) != crc)
    {
      ret = -EIO;
    }

out:
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32h7_rtdec_keycrc
 ****************************************************************************/

int gd32h7_rtdec_keycrc(int rtdec, int area)
{
  struct gd32h7_rtdec_s *priv;
  uint32_t regval;
  int ret;

  priv = gd32h7_rtdec_get(rtdec, area, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  regval = getreg32(GD32H7_RTDEC_ARECFG(priv->base, area));
  nxmutex_unlock(&priv->lock);

  return (int)((regval & RTDEC_ARECFG_KCRC_MASK) >> RTDEC_ARECFG_KCRC_SHIFT);
}

/****************************************************************************
 * Name: gd32h7_rtdec_keycrc_calc
 ****************************************************************************/

uint8_t gd32h7_rtdec_keycrc_calc(const uint8_t *key)
{
  uint32_t strobe;
  uint32_t word;
  uint8_t crc = 0;
  int bit;
  int i;
  int j;

  for (j = 0; j < 4; j++)
    {
      word = (uint32_t)key[4 * j] |
             ((uint32_t)key[4 * j + 1] << 8) |
             ((uint32_t)key[4 * j + 2] << 16) |
             ((uint32_t)key[4 * j + 3] << 24);

      /* Each word after the first is mixed with the CRC of the previous
       * ones and with a strobe of 0x03, 0x18 and 0xc0.
       */

      if (j == 0)
        {
          word ^= 0xaa55aa55;
        }
      else
        {
          strobe = 0x03 << (3 * (j - 1));
          word  ^= (strobe << 24) | ((uint32_t)crc << 16) |
                   (strobe << 8) | crc;
        }

      /* CRC-8, x^8 + x^2 + x + 1, most significant bit first */

      crc = 0;
      for (i = 31; i >= 0; i--)
        {
          bit = ((crc >> 7) ^ (word >> i)) & 1;
          crc = (uint8_t)(crc << 1);
          if (bit != 0)
            {
              crc ^= 0x07;
            }
        }

      crc ^= 0x55;
    }

  explicit_bzero(&word, sizeof(word));
  return crc;
}

/****************************************************************************
 * Name: gd32h7_rtdec_config
 ****************************************************************************/

int gd32h7_rtdec_config(int rtdec, int area,
                        const struct gd32h7_rtdec_area_s *cfg)
{
  struct gd32h7_rtdec_s *priv;
  uint32_t regval;
  int ret;

  if (cfg == NULL || cfg->size == 0 ||
      (cfg->start % GD32H7_RTDEC_GRANULE) != 0 ||
      (cfg->size % GD32H7_RTDEC_GRANULE) != 0)
    {
      return -EINVAL;
    }

  priv = gd32h7_rtdec_get(rtdec, area, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  if (cfg->start < priv->winbase ||
      cfg->size > priv->winsize ||
      cfg->start - priv->winbase > priv->winsize - cfg->size)
    {
      ret = -ERANGE;
      goto out;
    }

  regval = getreg32(GD32H7_RTDEC_ARECFG(priv->base, area));
  if ((regval & RTDEC_ARECFG_CFGLK) != 0)
    {
      ret = -EPERM;
      goto out;
    }

  /* Keep the mode as it is: changing it would clear the key */

  regval &= ~RTDEC_ARECFG_FMVER_MASK;
  regval |= (uint32_t)cfg->version << RTDEC_ARECFG_FMVER_SHIFT;
  putreg32(regval, GD32H7_RTDEC_ARECFG(priv->base, area));

  putreg32(cfg->nonce[0], GD32H7_RTDEC_ARENONCE0(priv->base, area));
  putreg32(cfg->nonce[1], GD32H7_RTDEC_ARENONCE1(priv->base, area));
  putreg32((uint32_t)cfg->start, GD32H7_RTDEC_ARESADDR(priv->base, area));
  putreg32((uint32_t)(cfg->start + cfg->size - 1),
           GD32H7_RTDEC_AREEADDR(priv->base, area));

out:
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32h7_rtdec_enable
 ****************************************************************************/

int gd32h7_rtdec_enable(int rtdec, int area, bool enable)
{
  struct gd32h7_rtdec_s *priv;
  uint32_t regval;
  uint32_t start;
  uint32_t end;
  int ret;

  priv = gd32h7_rtdec_get(rtdec, area, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  regval = getreg32(GD32H7_RTDEC_ARECFG(priv->base, area));
  if ((regval & RTDEC_ARECFG_CFGLK) != 0)
    {
      ret = -EPERM;
      goto out;
    }

  if (enable)
    {
      regval |= RTDEC_ARECFG_EN;
    }
  else
    {
      regval &= ~RTDEC_ARECFG_EN;
    }

  putreg32(regval, GD32H7_RTDEC_ARECFG(priv->base, area));

  /* The cached lines of the area hold the old view of the memory */

  start = getreg32(GD32H7_RTDEC_ARESADDR(priv->base, area));
  end   = getreg32(GD32H7_RTDEC_AREEADDR(priv->base, area));
  if (end > start)
    {
      up_invalidate_dcache(start, end + 1);
    }

  up_invalidate_icache_all();

out:
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32h7_rtdec_lock
 ****************************************************************************/

int gd32h7_rtdec_lock(int rtdec, int area, unsigned int flags)
{
  struct gd32h7_rtdec_s *priv;
  uint32_t setbits = 0;
  int ret;

  if ((flags & GD32H7_RTDEC_LOCK_KEY) != 0)
    {
      setbits |= RTDEC_ARECFG_KLK;
    }

  if ((flags & GD32H7_RTDEC_LOCK_CONFIG) != 0)
    {
      setbits |= RTDEC_ARECFG_CFGLK;
    }

  if (setbits == 0 ||
      (flags & ~(GD32H7_RTDEC_LOCK_KEY | GD32H7_RTDEC_LOCK_CONFIG)) != 0)
    {
      return -EINVAL;
    }

  priv = gd32h7_rtdec_get(rtdec, area, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  modifyreg32(GD32H7_RTDEC_ARECFG(priv->base, area), 0, setbits);
  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: gd32h7_rtdec_status
 ****************************************************************************/

int gd32h7_rtdec_status(int rtdec, uint32_t *errors)
{
  struct gd32h7_rtdec_s *priv;
  irqstate_t flags;
  int ret;

  if (errors == NULL)
    {
      return -EINVAL;
    }

  priv = gd32h7_rtdec_get(rtdec, 0, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  flags = enter_critical_section();
  *errors = priv->errors;
  priv->errors = 0;
  leave_critical_section(flags);

  nxmutex_unlock(&priv->lock);
  return OK;
}

#endif /* CONFIG_GD32H7_RTDEC */
