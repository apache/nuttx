/****************************************************************************
 * arch/risc-v/src/common/riscv_mtimer.c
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

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/timers/arch_alarm.h>

#include <errno.h>
#include <stdbool.h>

#include "riscv_mtimer.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_SMP
#  define RISCV_MTIMER_NCPUS CONFIG_NCPUS
#else
#  define RISCV_MTIMER_NCPUS 1
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This structure provides the private representation of the "lower-half"
 * driver state structure.  This structure must be cast-compatible with the
 * oneshot_lowerhalf_s structure.
 */

struct riscv_mtimer_lowerhalf_s
{
  struct oneshot_lowerhalf_s lower;
  int                        irq;
  uintreg_t                  mtime;
  uintreg_t                  mtimecmp;
  clkcnt_t                   deadline;
  bool                       active;
};

struct riscv_mtimer_config_s
{
  int       irq;
  uintreg_t mtime;
  uintreg_t mtimecmp;
  uint64_t  freq;
  bool      initialized;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static clkcnt_t riscv_mtime_max_delay(struct oneshot_lowerhalf_s *lower);
static clkcnt_t riscv_mtime_current(struct oneshot_lowerhalf_s *lower);
static void riscv_mtime_start_absolute(struct oneshot_lowerhalf_s *lower,
                                       clkcnt_t expected);
static void riscv_mtime_start(struct oneshot_lowerhalf_s *lower,
                              clkcnt_t delta);
static void riscv_mtime_cancel(struct oneshot_lowerhalf_s *lower);
static int riscv_mtime_cancel_remaining(
  struct oneshot_lowerhalf_s *lower, FAR clkcnt_t *remaining);
static void riscv_mtime_cancel_timer(
  struct oneshot_lowerhalf_s *lower, FAR clkcnt_t *remaining);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct oneshot_operations_s g_riscv_mtimer_ops =
{
  .current        = riscv_mtime_current,
  .start          = riscv_mtime_start,
  .start_absolute = riscv_mtime_start_absolute,
  .cancel         = riscv_mtime_cancel,
  .max_delay      = riscv_mtime_max_delay,
  .cancel_remaining = riscv_mtime_cancel_remaining,
};

static struct riscv_mtimer_config_s g_riscv_mtimer_config;
static struct riscv_mtimer_lowerhalf_s
  g_riscv_mtime_lowerhalf[RISCV_MTIMER_NCPUS];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static uint64_t riscv_mtimer_get_mtime(struct riscv_mtimer_lowerhalf_s *priv)
{
  return riscv_mtimer_get(priv->mtime);
}

static void riscv_mtimer_set_mtimecmp(struct riscv_mtimer_lowerhalf_s *priv,
                                      uint64_t value)
{
  riscv_mtimer_set(priv->mtime, priv->mtimecmp + 8 * up_cpu_index(), value);
}

static clkcnt_t riscv_mtime_max_delay(struct oneshot_lowerhalf_s *lower)
{
  return UINT64_MAX;
}

static clkcnt_t riscv_mtime_current(struct oneshot_lowerhalf_s *lower)
{
  struct riscv_mtimer_lowerhalf_s *priv =
    (struct riscv_mtimer_lowerhalf_s *)lower;

  return riscv_mtimer_get_mtime(priv);
}

static void riscv_mtime_start_absolute(struct oneshot_lowerhalf_s *lower,
                                       clkcnt_t expected)
{
  struct riscv_mtimer_lowerhalf_s *priv =
    (struct riscv_mtimer_lowerhalf_s *)lower;
  irqstate_t flags = up_irq_save();

  priv->deadline = expected;
  priv->active   = true;
  riscv_mtimer_set_mtimecmp(priv, expected);

  up_irq_restore(flags);
}

static void riscv_mtime_start(struct oneshot_lowerhalf_s *lower,
                              clkcnt_t delta)
{
  struct riscv_mtimer_lowerhalf_s *priv =
    (struct riscv_mtimer_lowerhalf_s *)lower;
  irqstate_t flags = up_irq_save();
  uint64_t   curr  = riscv_mtimer_get_mtime(priv);
  uint64_t   expected = curr + delta;

  priv->deadline = expected;
  priv->active   = true;
  riscv_mtimer_set_mtimecmp(priv, expected);

  up_irq_restore(flags);
}

static void riscv_mtime_cancel(struct oneshot_lowerhalf_s *lower)
{
  riscv_mtime_cancel_timer(lower, NULL);
}

static int riscv_mtime_cancel_remaining(
  struct oneshot_lowerhalf_s *lower, FAR clkcnt_t *remaining)
{
  if (remaining == NULL)
    {
      return -EINVAL;
    }

  riscv_mtime_cancel_timer(lower, remaining);
  return OK;
}

static void riscv_mtime_cancel_timer(
  struct oneshot_lowerhalf_s *lower, FAR clkcnt_t *remaining)
{
  struct riscv_mtimer_lowerhalf_s *priv =
    (struct riscv_mtimer_lowerhalf_s *)lower;
  irqstate_t flags = up_irq_save();
  uint64_t now;

  riscv_mtimer_set_mtimecmp(priv, UINT64_MAX);
  now = riscv_mtimer_get_mtime(priv);

  if (remaining != NULL)
    {
      if (priv->active && priv->deadline > now)
        {
          *remaining = priv->deadline - now;
        }
      else
        {
          *remaining = 0;
        }
    }

  priv->active = false;
  up_irq_restore(flags);
}

static int riscv_mtimer_interrupt(int irq, void *context, void *arg)
{
  struct riscv_mtimer_lowerhalf_s *priv =
    &g_riscv_mtime_lowerhalf[up_this_cpu()];
  irqstate_t flags = up_irq_save();
  bool expired;
  uint64_t now;

  riscv_mtimer_set_mtimecmp(priv, UINT64_MAX);
  now = riscv_mtimer_get_mtime(priv);
  expired = priv->active && priv->deadline <= now;
  if (expired)
    {
      priv->active = false;
    }
  else if (priv->active)
    {
      riscv_mtimer_set_mtimecmp(priv, priv->deadline);
    }

  up_irq_restore(flags);

  if (expired)
    {
      oneshot_process_callback(&priv->lower);
    }

  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: riscv_mtimer_oneshot_initialize_per_cpu
 *
 * Description:
 *   Initialize the riscv mtimer instance for the current CPU.
 *
 * Returned Value:
 *   The initialized lower-half instance for the current CPU.
 *
 ****************************************************************************/

static struct riscv_mtimer_lowerhalf_s *
riscv_mtimer_oneshot_initialize_per_cpu(void)
{
  unsigned int cpu = up_this_cpu();
  struct riscv_mtimer_lowerhalf_s *priv = &g_riscv_mtime_lowerhalf[cpu];
  irqstate_t flags;

  priv->irq      = g_riscv_mtimer_config.irq;
  priv->mtime    = g_riscv_mtimer_config.mtime;
  priv->mtimecmp = g_riscv_mtimer_config.mtimecmp;
  priv->lower.ops = &g_riscv_mtimer_ops;
  oneshot_count_init(&priv->lower, g_riscv_mtimer_config.freq);

  flags = up_irq_save();
  riscv_mtimer_set_mtimecmp(priv, UINT64_MAX);
  priv->deadline = UINT64_MAX;
  priv->active   = false;
  up_irq_restore(flags);

  up_enable_irq(priv->irq);
  return priv;
}

struct oneshot_lowerhalf_s *
riscv_mtimer_initialize(uintreg_t mtime, uintreg_t mtimecmp,
                        int irq, uint64_t freq)
{
  struct riscv_mtimer_lowerhalf_s *priv;

  if (!g_riscv_mtimer_config.initialized)
    {
      g_riscv_mtimer_config.irq      = irq;
      g_riscv_mtimer_config.mtime    = mtime;
      g_riscv_mtimer_config.mtimecmp = mtimecmp;
      g_riscv_mtimer_config.freq     = freq;

      irq_attach(irq, riscv_mtimer_interrupt, NULL);
      g_riscv_mtimer_config.initialized = true;
    }

  priv = riscv_mtimer_oneshot_initialize_per_cpu();

  return &priv->lower;
}

#ifdef CONFIG_SMP
void riscv_timer_secondary_init(void)
{
  struct riscv_mtimer_lowerhalf_s *priv =
    riscv_mtimer_oneshot_initialize_per_cpu();

  up_alarm_set_lowerhalf(&priv->lower);
}
#endif
