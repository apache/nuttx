/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_edout.c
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

/* The encoder divided output (EDOUT) outputs a location as the A, B and Z
 * pulses of an incremental encoder.  The location counts edges, 0 to
 * LOCMAX (edges per turn - 1).  The hardware works by update periods,
 * started by a trigger that TRIGSEL routes to it: at each trigger it takes
 * the edge count (EDGC) and the phase difference (PDC, in PCLK2 cycles)
 * of the output counter register and outputs the edges one PDC apart.
 *
 * The driver keeps the location it last asked for and, for a new
 * position, writes the difference, by the shortest way around the turn,
 * as described in the GD32H73x_75x User Manual (EDOUT update processing).
 * The trigger is either a basic timer that the driver programs or a
 * source that the board routes to TRIGSEL_OUTPUT_EDOUT_TRG.
 */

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

#include <arch/board/board.h>
#include <arch/chip/edout.h>

#include "chip.h"
#include "arm_internal.h"
#include "gd32h7_gpio.h"
#include "gd32h7_edout.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_edout.h"

#ifdef CONFIG_GD32H7_EDOUT_TIMTRIG
#  include "gd32h7_trigsel.h"
#  include "hardware/gd32h7_trigsel.h"
#endif

#ifdef CONFIG_GD32H7_EDOUT

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef GPIO_EDOUT_A
#  error "GPIO_EDOUT_A must be defined in board.h"
#endif

#ifndef GPIO_EDOUT_B
#  error "GPIO_EDOUT_B must be defined in board.h"
#endif

#ifdef CONFIG_GD32H7_EDOUT_TIMTRIG
#  ifdef CONFIG_GD32H7_EDOUT_TIMTRIG_TIMER6
#    define EDOUT_TIMER   6
#    define EDOUT_TRGO    TRIGSEL_INPUT_TIMER6_TRGO0
#  else
#    define EDOUT_TIMER   5
#    define EDOUT_TRGO    TRIGSEL_INPUT_TIMER5_TRGO0
#  endif

#  if (EDOUT_TIMER == 5 && defined(CONFIG_GD32H7_TIMER5)) || \
      (EDOUT_TIMER == 6 && defined(CONFIG_GD32H7_TIMER6))
#    error "The EDOUT trigger timer is in use as a timer or oneshot"
#  endif
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_edout_s
{
  mutex_t  lock;       /* Serializes the ioctl calls */
  bool     configured; /* EDOUTIOC_CONFIGURE done */
  bool     running;    /* EDOUTIOC_START done */
  uint32_t edges;      /* Edges per turn */
  uint32_t resolution; /* Positions per turn of EDOUTIOC_SETPOS */
  uint32_t rate;       /* Update periods per second */
  uint32_t ticks;      /* PCLK2 cycles per update period */
  uint32_t location;   /* Location asked for, 0..edges - 1 */
  uint32_t zcr;        /* Value of the Z-phase configuration register */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int edout_ioctl(FAR struct file *filep, int cmd, unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_edout_fops =
{
  .ioctl = edout_ioctl,
};

static struct gd32_edout_s g_edout =
{
  .lock = NXMUTEX_INITIALIZER,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: edout_tolocation
 *
 * Description:
 *   Convert a position, 0 to resolution - 1, to a location in edges.
 *
 ****************************************************************************/

static uint32_t edout_tolocation(FAR struct gd32_edout_s *priv,
                                 uint32_t position)
{
  return (uint32_t)((uint64_t)position * priv->edges / priv->resolution);
}

/****************************************************************************
 * Name: edout_output
 *
 * Description:
 *   Write the edges of the next update period, with the phase difference
 *   that spreads them over the period.
 *
 ****************************************************************************/

static int edout_output(FAR struct gd32_edout_s *priv, int32_t edges)
{
  uint32_t absedges;
  uint32_t pdc;

  if (edges < -EDOUT_OCNT_EDGC_MAX || edges > EDOUT_OCNT_EDGC_MAX)
    {
      return -ERANGE;
    }

  absedges = edges < 0 ? -edges : edges;
  if (absedges == 0)
    {
      pdc = EDOUT_OCNT_PDC_MAX;
    }
  else
    {
      /* At least two PCLK2 cycles per edge (PDC >= 2) */

      if (absedges > priv->ticks / 2)
        {
          return -ERANGE;
        }

      pdc = priv->ticks / absedges;
      if (pdc > EDOUT_OCNT_PDC_MAX)
        {
          pdc = EDOUT_OCNT_PDC_MAX;
        }
    }

  putreg32(EDOUT_OCNT_EDGC(edges) | EDOUT_OCNT_PDC(pdc), GD32H7_EDOUT_OCNT);
  return OK;
}

/****************************************************************************
 * Name: edout_configure
 ****************************************************************************/

static int edout_configure(FAR struct gd32_edout_s *priv,
                           FAR const struct edout_config_s *cfg)
{
  uint32_t resolution;

  if (cfg == NULL)
    {
      return -EINVAL;
    }

  if (priv->running)
    {
      return -EBUSY;
    }

  resolution = cfg->resolution != 0 ? cfg->resolution : cfg->edges;

  if (cfg->edges < EDOUT_EDGES_MIN || cfg->edges > EDOUT_EDGES_MAX ||
      cfg->edges % EDOUT_LOC_LOCMAX_STEP != 0 ||
      cfg->position >= resolution || cfg->rate == 0 ||
      cfg->rate > BOARD_PCLK2_FREQUENCY / 2 ||
      cfg->polarity > EDOUT_POL_NEGATIVE)
    {
      return -EINVAL;
    }

  priv->edges      = cfg->edges;
  priv->resolution = resolution;
  priv->rate       = cfg->rate;
  priv->ticks      = BOARD_PCLK2_FREQUENCY / cfg->rate;
  priv->location   = edout_tolocation(priv, cfg->position);
  priv->zcr        = 0;

  putreg32(cfg->polarity == EDOUT_POL_NEGATIVE ? EDOUT_CTL_POL : 0,
           GD32H7_EDOUT_CTL);
  putreg32(EDOUT_LOC_LOCMAX(cfg->edges - 1), GD32H7_EDOUT_LOC);

  /* While EDOUT is stopped the outputs take the state of the location at
   * once.
   */

  putreg32(EDOUT_LCNT_LOCCNT(priv->location), GD32H7_EDOUT_LCNT);

  priv->configured = true;
  return OK;
}

/****************************************************************************
 * Name: edout_setz
 ****************************************************************************/

static int edout_setz(FAR struct gd32_edout_s *priv,
                      FAR const struct edout_zconfig_s *zcfg)
{
  if (zcfg == NULL || zcfg->mode > EDOUT_ZMODE_EDGES || !priv->configured)
    {
      return -EINVAL;
    }

  if (zcfg->mode == EDOUT_ZMODE_LOCATION && zcfg->start >= priv->edges)
    {
      return -EINVAL;
    }

  priv->zcr = EDOUT_ZCR_ZOSP(zcfg->start) | EDOUT_ZCR_ZOWH(zcfg->width) |
              (zcfg->mode == EDOUT_ZMODE_EDGES ? EDOUT_ZCR_ZOMD : 0);

  /* The Z output only works with a value written while EDOUT runs */

  if (priv->running)
    {
      putreg32(priv->zcr, GD32H7_EDOUT_ZCR);
    }

  return OK;
}

/****************************************************************************
 * Name: edout_start
 ****************************************************************************/

static int edout_start(FAR struct gd32_edout_s *priv)
{
  int ret;

  if (!priv->configured)
    {
      return -EINVAL;
    }

  if (priv->running)
    {
      return -EBUSY;
    }

#ifdef CONFIG_GD32H7_EDOUT_TIMTRIG
  ret = gd32_trgtimer_setup(EDOUT_TIMER, priv->rate);
  if (ret >= 0)
    {
      ret = gd32_trigsel_connect(TRIGSEL_OUTPUT_EDOUT_TRG, EDOUT_TRGO);
    }

  if (ret < 0)
    {
      return ret;
    }
#endif

  /* No edges in the first update period; LOCMAX is taken now */

  ret = edout_output(priv, 0);
  if (ret < 0)
    {
      return ret;
    }

  putreg32(EDOUT_ENABLE_EDOUTEN, GD32H7_EDOUT_ENABLE);
  putreg32(priv->zcr, GD32H7_EDOUT_ZCR);

#ifdef CONFIG_GD32H7_EDOUT_TIMTRIG
  gd32_trgtimer_start(EDOUT_TIMER);
#endif

  priv->running = true;
  return OK;
}

/****************************************************************************
 * Name: edout_stop
 ****************************************************************************/

static void edout_stop(FAR struct gd32_edout_s *priv)
{
#ifdef CONFIG_GD32H7_EDOUT_TIMTRIG
  gd32_trgtimer_stop(EDOUT_TIMER);
#endif

  putreg32(0, GD32H7_EDOUT_ENABLE);

  /* Go on from where the outputs are, which can lag the location asked
   * for if the last edges were not output.
   */

  priv->location = getreg32(GD32H7_EDOUT_LCNT) & EDOUT_LCNT_LOCCNT_MASK;
  priv->running  = false;
}

/****************************************************************************
 * Name: edout_setpos
 ****************************************************************************/

static int edout_setpos(FAR struct gd32_edout_s *priv, uint32_t position)
{
  uint32_t location;
  int32_t edges;
  int ret;

  if (!priv->configured || position >= priv->resolution)
    {
      return -EINVAL;
    }

  location = edout_tolocation(priv, position);

  if (!priv->running)
    {
      putreg32(EDOUT_LCNT_LOCCNT(location), GD32H7_EDOUT_LCNT);
      priv->location = location;
      return OK;
    }

  /* The shortest way around the turn */

  edges = (int32_t)location - (int32_t)priv->location;
  if (edges > (int32_t)(priv->edges / 2))
    {
      edges -= priv->edges;
    }
  else if (edges < -(int32_t)(priv->edges / 2))
    {
      edges += priv->edges;
    }

  ret = edout_output(priv, edges);
  if (ret >= 0)
    {
      priv->location = location;
    }

  return ret;
}

/****************************************************************************
 * Name: edout_move
 ****************************************************************************/

static int edout_move(FAR struct gd32_edout_s *priv, int32_t edges)
{
  int32_t location;
  int ret;

  if (!priv->running)
    {
      return -EINVAL;
    }

  ret = edout_output(priv, edges);
  if (ret < 0)
    {
      return ret;
    }

  /* |edges| is at most 32767 here, so the sum does not overflow */

  location = ((int32_t)priv->location + edges) % (int32_t)priv->edges;
  if (location < 0)
    {
      location += priv->edges;
    }

  priv->location = location;
  return OK;
}

/****************************************************************************
 * Name: edout_ioctl
 ****************************************************************************/

static int edout_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct gd32_edout_s *priv = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case EDOUTIOC_CONFIGURE:
        ret = edout_configure(priv,
                       (FAR const struct edout_config_s *)(uintptr_t)arg);
        break;

      case EDOUTIOC_SETZ:
        ret = edout_setz(priv,
                       (FAR const struct edout_zconfig_s *)(uintptr_t)arg);
        break;

      case EDOUTIOC_START:
        ret = edout_start(priv);
        break;

      case EDOUTIOC_STOP:
        if (priv->running)
          {
            edout_stop(priv);
          }

        ret = OK;
        break;

      case EDOUTIOC_SETPOS:
        ret = edout_setpos(priv, (uint32_t)arg);
        break;

      case EDOUTIOC_MOVE:
        ret = edout_move(priv, (int32_t)arg);
        break;

      case EDOUTIOC_GETPOS:
        {
          FAR uint32_t *location = (FAR uint32_t *)(uintptr_t)arg;

          if (location == NULL)
            {
              ret = -EINVAL;
              break;
            }

          *location = getreg32(GD32H7_EDOUT_LCNT) & EDOUT_LCNT_LOCCNT_MASK;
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
 * Name: gd32_edout_register
 ****************************************************************************/

int gd32_edout_register(FAR const char *path)
{
  modifyreg32(GD32H7_RCU_APB2EN, 0, RCU_APB2EN_EDOUTEN);
  modifyreg32(GD32H7_RCU_APB2RST, 0, RCU_APB2RST_EDOUTRST);
  modifyreg32(GD32H7_RCU_APB2RST, RCU_APB2RST_EDOUTRST, 0);

  gd32_gpio_config(GPIO_EDOUT_A);
  gd32_gpio_config(GPIO_EDOUT_B);
#ifdef GPIO_EDOUT_Z
  gd32_gpio_config(GPIO_EDOUT_Z);
#endif

  return register_driver(path, &g_edout_fops, 0666, &g_edout);
}

#endif /* CONFIG_GD32H7_EDOUT */
