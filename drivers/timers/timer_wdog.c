/****************************************************************************
 * drivers/timers/timer_wdog.c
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

#include <stdint.h>
#include <stdio.h>
#include <nuttx/debug.h>
#include <sys/time.h>

#include <nuttx/spinlock.h>
#include <nuttx/kmalloc.h>
#include <nuttx/nuttx.h>
#include <nuttx/hrtimer.h>
#include <nuttx/timers/timer.h>

/****************************************************************************
 * Private Type Definitions
 ****************************************************************************/

struct timer_wdog_dev_s
{
  struct timer_lowerhalf_s lower;       /* Lower half operations */
  hrtimer_t                timer;       /* High-resolution timer */
  uint32_t                 period;      /* Period of the timer (in ticks) */
  spinlock_t               lock;
  tccb_t                   callback;    /* used for timer handler */
  FAR void                 *arg;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static uint64_t timer_wdog_handler(FAR const hrtimer_t *hrtimer,
                                   uint64_t expired);
static int timer_wdog_start(FAR struct timer_lowerhalf_s *lower);
static int timer_wdog_stop(FAR struct timer_lowerhalf_s *lower);
static void timer_wdog_setcallback(FAR struct timer_lowerhalf_s *lower,
                                   tccb_t callback, FAR void *arg);
static int timer_wdog_tick_getstatus(FAR struct timer_lowerhalf_s *lower,
                                     FAR struct timer_status_s *status);
static int timer_wdog_tick_settimeout(FAR struct timer_lowerhalf_s *lower,
                                      uint32_t timeout);
static int timer_wdog_tick_maxtimeout(FAR struct timer_lowerhalf_s *lower,
                                      FAR uint32_t *maxtimeout);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct timer_ops_s g_timer_wdog_ops =
{
  .start           = timer_wdog_start,
  .stop            = timer_wdog_stop,
  .setcallback     = timer_wdog_setcallback,
  .tick_getstatus  = timer_wdog_tick_getstatus,
  .tick_settimeout = timer_wdog_tick_settimeout,
  .tick_maxtimeout = timer_wdog_tick_maxtimeout,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: timer_wdog_start
 *
 * Description:
 *   start the timer
 *
 ****************************************************************************/

static int timer_wdog_start(FAR struct timer_lowerhalf_s *lower)
{
  FAR struct timer_wdog_dev_s *priv = (FAR struct timer_wdog_dev_s *)lower;
  irqstate_t flags;
  int ret = -EINVAL;

  DEBUGASSERT(priv);

  flags = spin_lock_irqsave(&priv->lock);
  if (priv->callback != NULL)
    {
      ret = hrtimer_start(&priv->timer, timer_wdog_handler,
                          TICK2NSEC((uint64_t)priv->period),
                           HRTIMER_MODE_REL);
    }

  spin_unlock_irqrestore(&priv->lock, flags);
  return ret;
}

/****************************************************************************
 * Name: timer_wdog_stop
 *
 * Description:
 *   stop the timer
 *
 ****************************************************************************/

static int timer_wdog_stop(FAR struct timer_lowerhalf_s *lower)
{
  FAR struct timer_wdog_dev_s *priv = (FAR struct timer_wdog_dev_s *)lower;
  irqstate_t flags;

  DEBUGASSERT(priv);

  flags = spin_lock_irqsave(&priv->lock);
  priv->callback = NULL;
  priv->arg      = NULL;
  spin_unlock_irqrestore(&priv->lock, flags);

  hrtimer_cancel_sync(&priv->timer);

  return 0;
}

/****************************************************************************
 * Name: timer_wdog_setcallback
 *
 * Description:
 *   set callback function of the timer
 *
 ****************************************************************************/

static void timer_wdog_setcallback(FAR struct timer_lowerhalf_s *lower,
                                   tccb_t callback, FAR void *arg)
{
  FAR struct timer_wdog_dev_s *priv = (FAR struct timer_wdog_dev_s *)lower;
  irqstate_t flags;

  DEBUGASSERT(priv);

  flags = spin_lock_irqsave(&priv->lock);
  priv->callback = callback;
  priv->arg      = arg;
  spin_unlock_irqrestore(&priv->lock, flags);
}

/****************************************************************************
 * Name: timer_wdog_getstatus
 *
 * Description:
 *   get status of the timer
 *
 ****************************************************************************/

static int timer_wdog_tick_getstatus(FAR struct timer_lowerhalf_s *lower,
                                     FAR struct timer_status_s *status)
{
  FAR struct timer_wdog_dev_s *priv = (FAR struct timer_wdog_dev_s *)lower;
  irqstate_t flags;
  uint64_t   timeleft;

  DEBUGASSERT(priv);

  status->flags = 0;

  flags    = spin_lock_irqsave(&priv->lock);
  timeleft = hrtimer_gettime(&priv->timer);
  if (timeleft != 0)
    {
      /* TIMER is running: hrtimer_gettime() reports a non-zero
       * remainder while the timer is armed; unlike the raw callback
       * pointer it stays cleared after the one-shot expired.
       */

      status->flags |= TCFLAGS_ACTIVE;
    }

  if (priv->callback != NULL)
    {
      /* TIMER has a user callback function to be called when
       * expiration happens
       */

      status->flags |= TCFLAGS_HANDLER;
    }

  status->timeout  = priv->period;
  status->timeleft = NSEC2TICK(timeleft);
  spin_unlock_irqrestore(&priv->lock, flags);

  return 0;
}

/****************************************************************************
 * Name: timer_wdog_settimeout
 *
 * Description:
 *   set timeout of the timer
 *
 ****************************************************************************/

static int timer_wdog_tick_settimeout(FAR struct timer_lowerhalf_s *lower,
                                      uint32_t timeout)
{
  FAR struct timer_wdog_dev_s *priv = (FAR struct timer_wdog_dev_s *)lower;
  irqstate_t flags;

  DEBUGASSERT(priv);

  flags = spin_lock_irqsave(&priv->lock);
  priv->period = timeout;
  spin_unlock_irqrestore(&priv->lock, flags);

  return 0;
}

/****************************************************************************
 * Name: timer_wdog_tick_maxtimeout
 *
 * Description:
 *   get the max timeout value (tick) of the timer
 *
 ****************************************************************************/

static int timer_wdog_tick_maxtimeout(FAR struct timer_lowerhalf_s *lower,
                                      FAR uint32_t *maxtimeout)
{
  *maxtimeout = UINT32_MAX;
  return 0;
}

/****************************************************************************
 * Name: timer_wdog_handler
 *
 * Description:
 *   wdog handler of the timer
 *
 ****************************************************************************/

static uint64_t timer_wdog_handler(FAR const hrtimer_t *hrtimer,
                                   uint64_t expired)
{
  FAR struct timer_wdog_dev_s *priv =
    container_of(hrtimer, struct timer_wdog_dev_s, timer);
  uint64_t   delay            = 0u;
  irqstate_t flags            = spin_lock_irqsave(&priv->lock);
  tccb_t     callback         = priv->callback;
  FAR void  *arg              = priv->arg;
  uint32_t   period_snapshot  = priv->period;
  uint32_t   interval         = period_snapshot;
  bool       valid            = hrtimer->expired == expired;

  spin_unlock_irqrestore(&priv->lock, flags);

  if (callback && valid)
    {
      if (callback(&interval, arg))
        {
          /* A settimeout() issued while the callback was running takes
           * precedence over the interval returned by the callback: the
           * user cannot know when the callback runs, so the value written
           * by settimeout() is the only one with a deterministic result.
           * A restart through timer_wdog_start() while the callback was
           * running is detected by the expiration time check and wins
           * over both.
           */

          flags = spin_lock_irqsave(&priv->lock);
          if (hrtimer->expired == expired)
            {
              if (interval != 0u && period_snapshot == priv->period)
                {
                  priv->period = interval;
                }
              else
                {
                  interval = priv->period;
                }

              delay = TICK2NSEC((uint64_t)interval);
            }

          spin_unlock_irqrestore(&priv->lock, flags);
        }
    }

  return delay;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: timer_wdog_initialize
 *
 * Description:
 *   initialize one timer which is implemented by watchdog
 *
 ****************************************************************************/

int timer_wdog_initialize(int timer_id)
{
  FAR struct timer_wdog_dev_s *dev;
  char name[64];
  int ret = OK;

  dev = kmm_zalloc(sizeof(struct timer_wdog_dev_s));
  if (dev == NULL)
    {
      tmrerr("zalloc failed for timer id = %d!\n", timer_id);
      ret = -ENOMEM;
    }
  else
    {
      dev->lower.ops = &g_timer_wdog_ops;
      dev->arg       = NULL;
      dev->period    = 0u;

      spin_lock_init(&dev->lock);

      snprintf(name, sizeof(name), "/dev/timer%d", timer_id);

      if (timer_register(name, &dev->lower) == NULL)
        {
          kmm_free(dev);
          ret = -EEXIST;
        }
    }

  return ret;
}
