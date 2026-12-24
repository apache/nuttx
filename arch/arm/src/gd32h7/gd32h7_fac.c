/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_fac.c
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

/* The filter arithmetic accelerator (FAC) runs an FIR or an IIR filter on
 * samples in its local memory of 256 words.  The memory holds three
 * buffers, laid out by this driver one after the other:
 *
 *   X1: the coefficients, nb feed-forward then na feedback (base 0);
 *   X0: the input samples, a circular buffer of nb + x0extra words;
 *   Y:  the output samples, a circular buffer of na + yextra words.
 *
 * The CPU writes the input samples to WDATA and reads the outputs from
 * RDATA, with polling: X0BFF tells that X0 is full and YBEF that Y is
 * empty, both with a watermark of one word.  The filter computes one
 * output per input sample once nb samples are in X0, so after ninput samples
 * ninput - nb + 1 outputs exist.  The driver counts both to know when every
 * output of the samples written so far has been read.
 */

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
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>

#include <arch/chip/fac.h>

#include "chip.h"
#include "arm_internal.h"
#include "gd32h7_fac.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_fac.h"

#ifdef CONFIG_GD32H7_FAC

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The longest wait without progress.  One output of a 127 tap FIR takes
 * about 130 cycles of the 300 MHz AHB, so this only catches a stalled
 * unit.
 */

#define FAC_TIMEOUT        MSEC2TICK(10)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_fac_s
{
  mutex_t  lock;       /* Serializes the ioctl calls */
  bool     configured; /* FACIOC_CONFIGURE done */
  bool     coeffs;     /* FACIOC_LOADCOEFFS done */
  bool     running;    /* FACIOC_START done */
  bool     flt;        /* Floating point samples */
  uint8_t  func;       /* FAC_FUNC_FIR or FAC_FUNC_IIR */
  uint8_t  nb;         /* Feed-forward taps */
  uint8_t  na;         /* Feedback taps */
  uint8_t  gain;       /* Output gain exponent */
  uint8_t  x0size;     /* Size of the X0 buffer */
  uint64_t ninput;     /* Samples written to X0 since the start */
  uint64_t noutput;    /* Samples read from Y since the start */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int fac_ioctl(FAR struct file *filep, int cmd, unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_fac_fops =
{
  .ioctl = fac_ioctl,
};

static struct gd32_fac_s g_fac =
{
  .lock = NXMUTEX_INITIALIZER,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: fac_samplesize
 ****************************************************************************/

static inline size_t fac_samplesize(FAR struct gd32_fac_s *priv)
{
  return priv->flt ? sizeof(float) : sizeof(int16_t);
}

/****************************************************************************
 * Name: fac_write
 *
 * Description:
 *   Write one sample from an unaligned buffer to WDATA.  A q1.15 sample
 *   goes to the low half of the word.
 *
 ****************************************************************************/

static void fac_write(FAR struct gd32_fac_s *priv, FAR const uint8_t *src)
{
  uint32_t word;
  int16_t  q15;

  if (priv->flt)
    {
      memcpy(&word, src, sizeof(word));
    }
  else
    {
      memcpy(&q15, src, sizeof(q15));
      word = (uint16_t)q15;
    }

  putreg32(word, GD32H7_FAC_WDATA);
}

/****************************************************************************
 * Name: fac_read
 ****************************************************************************/

static void fac_read(FAR struct gd32_fac_s *priv, FAR uint8_t *dest)
{
  uint32_t word = getreg32(GD32H7_FAC_RDATA);
  int16_t  q15;

  if (priv->flt)
    {
      memcpy(dest, &word, sizeof(word));
    }
  else
    {
      q15 = (int16_t)(word & 0xffff);
      memcpy(dest, &q15, sizeof(q15));
    }
}

/****************************************************************************
 * Name: fac_load
 *
 * Description:
 *   Run a load function: the hardware takes the next count writes to WDATA
 *   into the buffer and clears EXE when it has them all.
 *
 ****************************************************************************/

static int fac_load(FAR struct gd32_fac_s *priv, uint32_t paracfg,
                    FAR const uint8_t *data, unsigned int count)
{
  size_t size = fac_samplesize(priv);
  clock_t start;
  unsigned int i;

  putreg32(paracfg | FAC_PARACFG_EXE, GD32H7_FAC_PARACFG);

  for (i = 0; i < count; i++)
    {
      fac_write(priv, data + i * size);
    }

  start = clock_systime_ticks();
  while ((getreg32(GD32H7_FAC_PARACFG) & FAC_PARACFG_EXE) != 0)
    {
      if (clock_systime_ticks() - start > FAC_TIMEOUT)
        {
          return -ETIMEDOUT;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: fac_stop
 *
 * Description:
 *   Stop the filter.  RST clears EXE, PARACFG, the status flags and the
 *   buffer pointers; the buffer configuration and the coefficients stay.
 *
 ****************************************************************************/

static void fac_stop(FAR struct gd32_fac_s *priv)
{
  modifyreg32(GD32H7_FAC_CTL, 0, FAC_CTL_RST);
  modifyreg32(GD32H7_FAC_CTL, FAC_CTL_RST, 0);

  priv->running = false;
  priv->ninput  = 0;
  priv->noutput = 0;
}

/****************************************************************************
 * Name: fac_configure
 ****************************************************************************/

static int fac_configure(FAR struct gd32_fac_s *priv,
                         FAR const struct fac_config_s *cfg)
{
  unsigned int x1size;
  unsigned int x0size;
  unsigned int ysize;
  uint32_t ctl;

  if (cfg == NULL || cfg->format > FAC_FORMAT_FLOAT || cfg->gain > 7 ||
      cfg->x0extra == 0 || cfg->yextra == 0 || cfg->nb < 2)
    {
      return -EINVAL;
    }

  if (cfg->func == FAC_FUNC_FIR)
    {
      if (cfg->nb > FAC_FIR_MAXTAPS || cfg->na != 0)
        {
          return -EINVAL;
        }
    }
  else if (cfg->func == FAC_FUNC_IIR)
    {
      if (cfg->nb > FAC_IIR_MAXTAPS || cfg->na == 0 || cfg->na >= cfg->nb)
        {
          return -EINVAL;
        }
    }
  else
    {
      return -EINVAL;
    }

  x1size = cfg->nb + cfg->na;
  x0size = cfg->nb + cfg->x0extra;
  ysize  = cfg->na + cfg->yextra;

  if (x1size + x0size + ysize > FAC_MEMORY_WORDS)
    {
      return -E2BIG;
    }

  /* Reset the unit and lay the buffers out: X1, X0, then Y */

  modifyreg32(GD32H7_RCU_AHB2RST, 0, RCU_AHB2RST_FACRST);
  modifyreg32(GD32H7_RCU_AHB2RST, RCU_AHB2RST_FACRST, 0);

  putreg32(FAC_BCFG_ADDR(0) | FAC_BCFG_SIZE(x1size), GD32H7_FAC_X1BCFG);
  putreg32(FAC_BCFG_ADDR(x1size) | FAC_BCFG_SIZE(x0size) | FAC_BCFG_WB_1,
           GD32H7_FAC_X0BCFG);
  putreg32(FAC_BCFG_ADDR(x1size + x0size) | FAC_BCFG_SIZE(ysize) |
           FAC_BCFG_WB_1, GD32H7_FAC_YBCFG);

  ctl = 0;
  if (cfg->clip)
    {
      ctl |= FAC_CTL_CPEN;
    }

  if (cfg->format == FAC_FORMAT_FLOAT)
    {
      ctl |= FAC_CTL_FLTEN;
    }

  putreg32(ctl, GD32H7_FAC_CTL);

  priv->func       = cfg->func;
  priv->flt        = cfg->format == FAC_FORMAT_FLOAT;
  priv->nb         = cfg->nb;
  priv->na         = cfg->na;
  priv->gain       = cfg->gain;
  priv->x0size     = x0size;
  priv->configured = true;
  priv->coeffs     = false;
  priv->running    = false;
  priv->ninput     = 0;
  priv->noutput    = 0;
  return OK;
}

/****************************************************************************
 * Name: fac_loadcoeffs
 ****************************************************************************/

static int fac_loadcoeffs(FAR struct gd32_fac_s *priv,
                          FAR const struct fac_coeffs_s *coeffs)
{
  size_t size = fac_samplesize(priv);
  unsigned int i;
  clock_t start;

  if (!priv->configured || priv->running)
    {
      return -EBUSY;
    }

  if (coeffs == NULL || coeffs->b == NULL ||
      (priv->na != 0 && coeffs->a == NULL))
    {
      return -EINVAL;
    }

  /* One load function takes nb + na words: b[] then a[] */

  putreg32(FAC_PARACFG_FUN_LOADX1 | FAC_PARACFG_IPP(priv->nb) |
           FAC_PARACFG_IPQ(priv->na) | FAC_PARACFG_EXE, GD32H7_FAC_PARACFG);

  for (i = 0; i < priv->nb; i++)
    {
      fac_write(priv, (FAR const uint8_t *)coeffs->b + i * size);
    }

  for (i = 0; i < priv->na; i++)
    {
      fac_write(priv, (FAR const uint8_t *)coeffs->a + i * size);
    }

  start = clock_systime_ticks();
  while ((getreg32(GD32H7_FAC_PARACFG) & FAC_PARACFG_EXE) != 0)
    {
      if (clock_systime_ticks() - start > FAC_TIMEOUT)
        {
          return -ETIMEDOUT;
        }
    }

  priv->coeffs = true;
  return OK;
}

/****************************************************************************
 * Name: fac_preload
 ****************************************************************************/

static int fac_preload(FAR struct gd32_fac_s *priv,
                       FAR const struct fac_preload_s *pre)
{
  int ret;

  if (!priv->configured || priv->running)
    {
      return -EBUSY;
    }

  if (pre == NULL || pre->data == NULL || pre->count == 0)
    {
      return -EINVAL;
    }

  if (pre->buffer == FAC_BUFFER_X0)
    {
      if (pre->count > priv->x0size)
        {
          return -EINVAL;
        }

      ret = fac_load(priv, FAC_PARACFG_FUN_LOADX0 |
                     FAC_PARACFG_IPP(pre->count), pre->data, pre->count);
      if (ret >= 0)
        {
          priv->ninput = pre->count;
        }

      return ret;
    }

  if (pre->buffer == FAC_BUFFER_Y && priv->func == FAC_FUNC_IIR)
    {
      if (pre->count > priv->na)
        {
          return -EINVAL;
        }

      return fac_load(priv, FAC_PARACFG_FUN_LOADY |
                      FAC_PARACFG_IPP(pre->count), pre->data, pre->count);
    }

  return -EINVAL;
}

/****************************************************************************
 * Name: fac_start
 ****************************************************************************/

static int fac_start(FAR struct gd32_fac_s *priv)
{
  uint32_t fun;

  if (!priv->coeffs)
    {
      return -EINVAL;
    }

  if (priv->running)
    {
      return -EBUSY;
    }

  fun = priv->func == FAC_FUNC_IIR ? FAC_PARACFG_FUN_IIR :
                                     FAC_PARACFG_FUN_FIR;

  putreg32(fun | FAC_PARACFG_IPP(priv->nb) | FAC_PARACFG_IPQ(priv->na) |
           FAC_PARACFG_IPR(priv->gain) | FAC_PARACFG_EXE,
           GD32H7_FAC_PARACFG);

  priv->running = true;
  priv->noutput = 0;
  return OK;
}

/****************************************************************************
 * Name: fac_process
 *
 * Description:
 *   Read the outputs that are ready and write the input samples while X0
 *   has room, until every input is written and every output it gives is
 *   read, or until the output buffer is full.
 *
 ****************************************************************************/

static int fac_process(FAR struct gd32_fac_s *priv,
                       FAR struct fac_process_s *p)
{
  FAR const uint8_t *in;
  FAR uint8_t *out;
  size_t size = fac_samplesize(priv);
  uint64_t expected;
  uint32_t stat;
  clock_t start;
  bool canread;
  bool canwrite;

  if (!priv->running)
    {
      return -EINVAL;
    }

  if (p == NULL || (p->ninput > 0 && p->in == NULL) ||
      (p->noutput > 0 && p->out == NULL))
    {
      return -EINVAL;
    }

  in         = p->in;
  out        = p->out;
  p->inused  = 0;
  p->outdone = 0;
  start      = clock_systime_ticks();

  for (; ; )
    {
      stat = getreg32(GD32H7_FAC_STAT);
      if ((stat & (FAC_STAT_OFEF | FAC_STAT_UFEF)) != 0)
        {
          return -EIO;
        }

      expected = priv->ninput >= priv->nb ? priv->ninput - priv->nb + 1 : 0;
      canread  = p->outdone < p->noutput && priv->noutput < expected;
      canwrite = p->inused < p->ninput;

      if (canread && (stat & FAC_STAT_YBEF) == 0)
        {
          fac_read(priv, out + p->outdone * size);
          p->outdone++;
          priv->noutput++;
          start = clock_systime_ticks();
        }
      else if (canwrite && (stat & FAC_STAT_X0BFF) == 0)
        {
          fac_write(priv, in + p->inused * size);
          p->inused++;
          priv->ninput++;
          start = clock_systime_ticks();
        }
      else if (!canread && (!canwrite || p->outdone == p->noutput))
        {
          /* Everything is read, or the input waits for output room */

          return OK;
        }
      else if (clock_systime_ticks() - start > FAC_TIMEOUT)
        {
          return -ETIMEDOUT;
        }
    }
}

/****************************************************************************
 * Name: fac_ioctl
 ****************************************************************************/

static int fac_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct gd32_fac_s *priv = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case FACIOC_CONFIGURE:
        ret = fac_configure(priv,
                            (FAR const struct fac_config_s *)(uintptr_t)arg);
        break;

      case FACIOC_LOADCOEFFS:
        ret = fac_loadcoeffs(priv,
                       (FAR const struct fac_coeffs_s *)(uintptr_t)arg);
        break;

      case FACIOC_PRELOAD:
        ret = fac_preload(priv,
                          (FAR const struct fac_preload_s *)(uintptr_t)arg);
        break;

      case FACIOC_START:
        ret = fac_start(priv);
        break;

      case FACIOC_STOP:
        if (priv->configured)
          {
            fac_stop(priv);
          }

        ret = OK;
        break;

      case FACIOC_PROCESS:
        ret = fac_process(priv, (FAR struct fac_process_s *)(uintptr_t)arg);
        break;

      case FACIOC_GETSTATUS:
        {
          FAR uint32_t *status = (FAR uint32_t *)(uintptr_t)arg;

          if (status == NULL)
            {
              ret = -EINVAL;
              break;
            }

          *status = getreg32(GD32H7_FAC_STAT) & FAC_STAT_ERRORS;
          ret = OK;
        }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_fac_register
 ****************************************************************************/

int gd32_fac_register(FAR const char *path)
{
  modifyreg32(GD32H7_RCU_AHB2EN, 0, RCU_AHB2EN_FACEN);
  modifyreg32(GD32H7_RCU_AHB2RST, 0, RCU_AHB2RST_FACRST);
  modifyreg32(GD32H7_RCU_AHB2RST, RCU_AHB2RST_FACRST, 0);

  return register_driver(path, &g_fac_fops, 0666, &g_fac);
}

#endif /* CONFIG_GD32H7_FAC */
