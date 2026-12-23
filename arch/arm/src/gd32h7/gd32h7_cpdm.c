/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_cpdm.c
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
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>

#include <arch/chip/cpdm.h>

#include "arm_internal.h"
#include "hardware/gd32h7_cpdm.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_cpdm.h"

#ifdef CONFIG_GD32H7_CPDM

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define GD32H7_CPDM_NINST   4
#else
#  define GD32H7_CPDM_NINST   2
#endif

/* Time allowed for one delay line length sample */

#define CPDM_SAMPLE_TIMEOUT_US  1000

/* Calls of the clock function per step when one is set */

#define CPDM_SAMPLE_CLOCK_TRIES 8

/* DLLEN bits 10 and 11 set together: the line is longer than a period */

#define CPDM_DLLEN_LOW_MASK     0x07ff
#define CPDM_DLLEN_HIGH_MASK    0x0c00

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32h7_cpdm_s
{
  uintptr_t base;      /* CPDM registers */
  uintptr_t clkreg;    /* RCU register of the controller clock */
  uint32_t  clkbit;    /* Clock enable bit of the controller */
  mutex_t   lock;      /* Serializes the register updates */
  FAR void *arg;       /* Argument of clock */

  /* Makes the input clock run, see gd32h7_cpdm_setclock() */

  CODE void (*clock)(FAR void *arg);
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32h7_cpdm_ioctl(struct file *filep, int cmd,
                             unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gd32h7_cpdm_s g_cpdm[GD32H7_CPDM_NINST] =
{
  {
    .base   = GD32H7_CPDM_SDIO0_BASE,
    .clkreg = GD32H7_RCU_AHB3EN,
    .clkbit = RCU_AHB3EN_SDIO0EN,
    .lock   = NXMUTEX_INITIALIZER,
  },
  {
    .base   = GD32H7_CPDM_SDIO1_BASE,
    .clkreg = GD32H7_RCU_AHB2EN,
    .clkbit = RCU_AHB2EN_SDIO1EN,
    .lock   = NXMUTEX_INITIALIZER,
  },
#ifdef CONFIG_GD32H7_GD32H77X_78X
  {
    .base   = GD32H7_CPDM_OSPI0_BASE,
    .clkreg = GD32H7_RCU_AHB3EN,
    .clkbit = RCU_AHB3EN_OSPI0EN,
    .lock   = NXMUTEX_INITIALIZER,
  },
  {
    .base   = GD32H7_CPDM_OSPI1_BASE,
    .clkreg = GD32H7_RCU_AHB3EN,
    .clkbit = RCU_AHB3EN_OSPI1EN,
    .lock   = NXMUTEX_INITIALIZER,
  },
#endif
};

static const struct file_operations g_cpdm_fops =
{
  .ioctl = gd32h7_cpdm_ioctl,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_cpdm_get
 *
 * Description:
 *   Check the instance and take its lock.  The CPDM registers answer only
 *   while the controller in front of the CPDM is clocked.
 *
 ****************************************************************************/

static struct gd32h7_cpdm_s *gd32h7_cpdm_get(int id, int *ret)
{
  struct gd32h7_cpdm_s *priv;

  if (id < 0 || id >= GD32H7_CPDM_NINST)
    {
      *ret = -ENODEV;
      return NULL;
    }

  priv = &g_cpdm[id];
  if ((getreg32(priv->clkreg) & priv->clkbit) == 0)
    {
      *ret = -ENODEV;
      return NULL;
    }

  *ret = nxmutex_lock(&priv->lock);
  return *ret < 0 ? NULL : priv;
}

/****************************************************************************
 * Name: gd32h7_cpdm_putcfg
 *
 * Description:
 *   Change CPDM_CFG.  A write completes only on edges of the input clock,
 *   and a write that comes while another is pending is ignored.  With a
 *   clock function the input clock runs before the write, to finish a
 *   pending one, and after it, so that this one is done and the line is
 *   sampled with it; the write is repeated if the register does not show
 *   it.  Without a clock function the register is written once.
 *
 ****************************************************************************/

static int gd32h7_cpdm_putcfg(struct gd32h7_cpdm_s *priv,
                              uint32_t clrbits, uint32_t setbits)
{
  const uint32_t mask = CPDM_CFG_CPSEL_MASK | CPDM_CFG_DLSTCNT_MASK;
  uint32_t expect;
  int i;

  if (priv->clock == NULL)
    {
      modifyreg32(GD32H7_CPDM_CFG(priv->base), clrbits, setbits);
      return OK;
    }

  expect = ((getreg32(GD32H7_CPDM_CFG(priv->base)) & ~clrbits) | setbits) &
           mask;

  for (i = 0; i < CPDM_SAMPLE_CLOCK_TRIES; i++)
    {
      priv->clock(priv->arg);
      modifyreg32(GD32H7_CPDM_CFG(priv->base), clrbits, setbits);
      if ((getreg32(GD32H7_CPDM_CFG(priv->base)) & mask) == expect)
        {
          priv->clock(priv->arg);
          return OK;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: gd32h7_cpdm_change
 *
 * Description:
 *   Change fields of CPDM_CFG.  The phase and the step count can only be
 *   changed with the delay line sampling on; the CPDM is then left on or
 *   off as it was.
 *
 ****************************************************************************/

static int gd32h7_cpdm_change(struct gd32h7_cpdm_s *priv,
                              uint32_t clrbits, uint32_t setbits)
{
  uint32_t ctl = getreg32(GD32H7_CPDM_CTL(priv->base)) & CPDM_CTL_CPDMEN;
  int ret;

  putreg32(CPDM_CTL_CPDMEN | CPDM_CTL_DLSEN, GD32H7_CPDM_CTL(priv->base));
  ret = gd32h7_cpdm_putcfg(priv, clrbits, setbits);
  putreg32(ctl, GD32H7_CPDM_CTL(priv->base));
  return ret;
}

/****************************************************************************
 * Name: gd32h7_cpdm_ioctl
 ****************************************************************************/

static int gd32h7_cpdm_ioctl(struct file *filep, int cmd,
                             unsigned long arg)
{
  int id = (int)(uintptr_t)filep->f_inode->i_private;

  switch (cmd)
    {
      case CPDMIOC_ENABLE:
        return gd32h7_cpdm_enable(id, arg != 0);

      case CPDMIOC_CALIBRATE:
        return gd32h7_cpdm_calibrate(id,
                                     (struct cpdm_calib_s *)(uintptr_t)arg);

      case CPDMIOC_SETPHASE:
        return gd32h7_cpdm_setphase(id, (unsigned int)arg);

      case CPDMIOC_SETSTEP:
        return gd32h7_cpdm_setstep(id, (unsigned int)arg);

      case CPDMIOC_GETSTATUS:
        return gd32h7_cpdm_status(id,
                                  (struct cpdm_status_s *)(uintptr_t)arg);

      default:
        return -ENOTTY;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_cpdm_enable
 ****************************************************************************/

int gd32h7_cpdm_enable(int id, bool enable)
{
  struct gd32h7_cpdm_s *priv;
  int ret;

  priv = gd32h7_cpdm_get(id, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  putreg32(enable ? CPDM_CTL_CPDMEN : 0, GD32H7_CPDM_CTL(priv->base));
  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: gd32h7_cpdm_calibrate
 ****************************************************************************/

int gd32h7_cpdm_calibrate(int id, struct cpdm_calib_s *calib)
{
  struct gd32h7_cpdm_s *priv;
  uint32_t phase;
  uint32_t regval = 0;
  uint32_t dllen = 0;
  unsigned int step = 0;
  unsigned int units;
  unsigned int us;
  int ret;

  if (calib == NULL)
    {
      return -EINVAL;
    }

  priv = gd32h7_cpdm_get(id, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  phase = getreg32(GD32H7_CPDM_CFG(priv->base)) & CPDM_CFG_CPSEL_MASK;

  /* Sample with the longest phase selected */

  putreg32(0, GD32H7_CPDM_CTL(priv->base));
  putreg32(CPDM_CTL_CPDMEN | CPDM_CTL_DLSEN, GD32H7_CPDM_CTL(priv->base));
  ret = gd32h7_cpdm_putcfg(priv, CPDM_CFG_CPSEL_MASK,
                           CPDM_CFG_CPSEL_MAX << CPDM_CFG_CPSEL_SHIFT);
  if (ret < 0)
    {
      goto restore;
    }

  ret = -ETIMEDOUT;
  for (step = 0; step <= CPDM_CFG_DLSTCNT_MAX; step++)
    {
      if (priv->clock != NULL)
        {
          /* gd32h7_cpdm_putcfg() runs the input clock after the write:
           * DLLENF and DLLEN then belong to this step, not the last one.
           */

          ret = gd32h7_cpdm_putcfg(priv, CPDM_CFG_DLSTCNT_MASK,
                                   step << CPDM_CFG_DLSTCNT_SHIFT);
          if (ret < 0)
            {
              break;
            }

          ret = -ETIMEDOUT;
          for (us = 0; us < CPDM_SAMPLE_CLOCK_TRIES; us++)
            {
              regval = getreg32(GD32H7_CPDM_CFG(priv->base));
              if ((regval & CPDM_CFG_DLLENF) != 0)
                {
                  break;
                }

              priv->clock(priv->arg);
            }

          if (us >= CPDM_SAMPLE_CLOCK_TRIES)
            {
              break;
            }
        }
      else
        {
          modifyreg32(GD32H7_CPDM_CFG(priv->base), CPDM_CFG_DLSTCNT_MASK,
                      step << CPDM_CFG_DLSTCNT_SHIFT);

          for (us = 0; us < CPDM_SAMPLE_TIMEOUT_US; us++)
            {
              regval = getreg32(GD32H7_CPDM_CFG(priv->base));
              if ((regval & CPDM_CFG_DLLENF) != 0)
                {
                  break;
                }

              up_udelay(1);
            }

          if (us >= CPDM_SAMPLE_TIMEOUT_US)
            {
              break;
            }
        }

      /* One period fits in the line when some of DLLEN[10:0] is set but
       * not both DLLEN[10] and DLLEN[11].
       */

      dllen = (regval & CPDM_CFG_DLLEN_MASK) >> CPDM_CFG_DLLEN_SHIFT;
      if ((dllen & CPDM_DLLEN_LOW_MASK) != 0 &&
          (dllen & CPDM_DLLEN_HIGH_MASK) != CPDM_DLLEN_HIGH_MASK)
        {
          ret = OK;
          break;
        }
    }

  /* Restore the phase and output the clock */

restore:
  putreg32(0, GD32H7_CPDM_CTL(priv->base));
  putreg32(CPDM_CTL_CPDMEN | CPDM_CTL_DLSEN, GD32H7_CPDM_CTL(priv->base));
  if (gd32h7_cpdm_putcfg(priv, CPDM_CFG_CPSEL_MASK, phase) < 0 &&
      ret == OK)
    {
      ret = -ETIMEDOUT;
    }

  putreg32(CPDM_CTL_CPDMEN, GD32H7_CPDM_CTL(priv->base));
  nxmutex_unlock(&priv->lock);

  if (ret == OK)
    {
      /* The highest of DLLEN[10:0] set is the number of unit delays */

      for (units = 10; units > 0; units--)
        {
          if ((dllen & (1 << units)) != 0)
            {
              break;
            }
        }

      calib->step  = (uint8_t)step;
      calib->units = (uint8_t)units;
      calib->dllen = (uint16_t)dllen;
    }

  return ret;
}

/****************************************************************************
 * Name: gd32h7_cpdm_setclock
 ****************************************************************************/

int gd32h7_cpdm_setclock(int id, CODE void (*clock)(FAR void *arg),
                         FAR void *arg)
{
  struct gd32h7_cpdm_s *priv;
  int ret;

  if (id < 0 || id >= GD32H7_CPDM_NINST)
    {
      return -ENODEV;
    }

  priv = &g_cpdm[id];
  ret  = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  priv->clock = clock;
  priv->arg   = arg;
  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: gd32h7_cpdm_setphase
 ****************************************************************************/

int gd32h7_cpdm_setphase(int id, unsigned int phase)
{
  struct gd32h7_cpdm_s *priv;
  int ret;

  if (phase > CPDM_CFG_CPSEL_MAX)
    {
      return -EINVAL;
    }

  priv = gd32h7_cpdm_get(id, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  ret = gd32h7_cpdm_change(priv, CPDM_CFG_CPSEL_MASK,
                           phase << CPDM_CFG_CPSEL_SHIFT);
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32h7_cpdm_setstep
 ****************************************************************************/

int gd32h7_cpdm_setstep(int id, unsigned int step)
{
  struct gd32h7_cpdm_s *priv;
  int ret;

  if (step > CPDM_CFG_DLSTCNT_MAX)
    {
      return -EINVAL;
    }

  priv = gd32h7_cpdm_get(id, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  ret = gd32h7_cpdm_change(priv, CPDM_CFG_DLSTCNT_MASK,
                           step << CPDM_CFG_DLSTCNT_SHIFT);
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32h7_cpdm_status
 ****************************************************************************/

int gd32h7_cpdm_status(int id, struct cpdm_status_s *status)
{
  struct gd32h7_cpdm_s *priv;
  uint32_t ctl;
  uint32_t cfg;
  int ret;

  if (status == NULL)
    {
      return -EINVAL;
    }

  priv = gd32h7_cpdm_get(id, &ret);
  if (priv == NULL)
    {
      return ret;
    }

  ctl = getreg32(GD32H7_CPDM_CTL(priv->base));
  cfg = getreg32(GD32H7_CPDM_CFG(priv->base));
  nxmutex_unlock(&priv->lock);

  status->enabled  = (ctl & CPDM_CTL_CPDMEN) != 0;
  status->sampling = (ctl & CPDM_CTL_DLSEN) != 0;
  status->valid    = (cfg & CPDM_CFG_DLLENF) != 0;
  status->phase    = (cfg & CPDM_CFG_CPSEL_MASK) >> CPDM_CFG_CPSEL_SHIFT;
  status->step     = (cfg & CPDM_CFG_DLSTCNT_MASK) >>
                     CPDM_CFG_DLSTCNT_SHIFT;
  status->dllen    = (cfg & CPDM_CFG_DLLEN_MASK) >> CPDM_CFG_DLLEN_SHIFT;
  return OK;
}

/****************************************************************************
 * Name: gd32h7_cpdm_register
 ****************************************************************************/

int gd32h7_cpdm_register(int id, const char *path)
{
  if (id < 0 || id >= GD32H7_CPDM_NINST || path == NULL)
    {
      return -EINVAL;
    }

  return register_driver(path, &g_cpdm_fops, 0666,
                         (void *)(uintptr_t)id);
}

#endif /* CONFIG_GD32H7_CPDM */
