/****************************************************************************
 * drivers/power/pm/stability_governor.c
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

#include <nuttx/clock.h>
#include <nuttx/config.h>
#include <nuttx/debug.h>
#include <nuttx/sched.h>

#include <nuttx/wdog.h>
#include <sys/types.h>
#include <stdbool.h>

#include <nuttx/power/pm.h>

#include "pm.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pm_stability_governor_domain_s
{
  /* The Idle is wakeup from the governor wdog itself */

  bool wdog_wakeup;

  /* This state has not been maintained long enough to meet the threshold. */

  enum pm_state_e state_pending;

#ifdef CONFIG_SMP

  /* Delayed CPU-call state for the current stability check */

  bool call_initialized;
  bool armed;
  int arm_cpu;
  struct cpu_call_delay_data_s call_data;
#else

  /* Timer to wakeup system, delay the sleep request */

  struct wdog_s wdog;
#endif
};

struct pm_stability_governor_s
{
  struct pm_stability_governor_domain_s domain[CONFIG_PM_NDOMAINS];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* PM governor methods */

static void stability_governor_statechanged(int domain,
                                            enum pm_state_e newstate);
static enum pm_state_e stability_governor_checkstate(int domain);
static void stability_governor_activity(int domain, int count);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct pm_governor_s g_stability_governor_ops =
{
  NULL,                            /* initialize */
  NULL,                            /* deinitialize */
  stability_governor_statechanged, /* statechanged */
  stability_governor_checkstate,   /* checkstate */
  stability_governor_activity,     /* activity */
  NULL                             /* priv */
};

#ifdef PM_GOVERNOR_STABILITY_THRESH
static const
clock_t g_stability_governor_thresh[CONFIG_PM_NDOMAINS][PM_COUNT] =
{
  PM_GOVERNOR_STABILITY_THRESH
};
#else
static const clock_t g_stability_governor_thresh[PM_COUNT] =
{
  0,
  CONFIG_PM_GOVERNOR_STABILITY_IDLE_THRESH,
  CONFIG_PM_GOVERNOR_STABILITY_STANDBY_THRESH,
  CONFIG_PM_GOVERNOR_STABILITY_SLEEP_THRESH
};
#endif

static struct pm_stability_governor_s g_stability_governor;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stability_governor_thresh
 *
 * Description:
 *   Return the stability threshold of a PM state in a domain.
 *
 ****************************************************************************/

static clock_t stability_governor_thresh(int domain, enum pm_state_e state)
{
#ifdef PM_GOVERNOR_STABILITY_THRESH
  return g_stability_governor_thresh[domain][state];
#else
  UNUSED(domain);
  return g_stability_governor_thresh[state];
#endif
}

/****************************************************************************
 * Name: stability_governor_cpu_call_cb
 ****************************************************************************/

#ifdef CONFIG_SMP
static int stability_governor_cpu_call_cb(void *arg)
{
  UNUSED(arg);
  return OK;
}
#else

/****************************************************************************
 * Name: stability_governor_timer_cb
 ****************************************************************************/

static void stability_governor_timer_cb(wdparm_t arg)
{
  UNUSED(arg);
}
#endif

/****************************************************************************
 * Name: stability_governor_statechanged
 ****************************************************************************/

static void stability_governor_statechanged(int domain,
                                            enum pm_state_e newstate)
{
  FAR struct pm_stability_governor_domain_s *gdom;

  gdom = &g_stability_governor.domain[domain];

  if (newstate == PM_RESTORE)
    {
#ifdef CONFIG_SMP
      if (gdom->armed)
        {
          uint64_t left;
          int ret;

          /* Save the current arm's expiry state before taking ownership. */

          left = hrtimer_gettime(&gdom->call_data.delay);
          ret = hrtimer_cancel_sync(&gdom->call_data.delay);
          if (ret < 0)
            {
              pwrerr("Failed to cancel stability timer: %d\n", ret);
            }
          else
            {
              gdom->armed = false;
              gdom->arm_cpu = -1;

              if (left == 0)
                {
                  gdom->wdog_wakeup = true;
                }
            }
        }
#else
      if (WDOG_ISACTIVE(&gdom->wdog))
        {
          clock_t left;

          /* The left tick from wdog, if >0 should be other irq source */

          left = wd_gettime(&gdom->wdog);
          if (left <= 0)
            {
              gdom->wdog_wakeup = true;
            }

          /* Don't have to execute callback if already wakeup by wdog
           * For SMP case, the wdog should cb should be executing when wokeup
           * so active wdog can always be canceled.
           */

          wd_cancel(&gdom->wdog);
        }
#endif
    }
  else
    {
      enum pm_state_e state;
      clock_t thresh;

      state = gdom->state_pending;
      thresh = stability_governor_thresh(domain, state);

      if (thresh > 0 && state != newstate)
        {
#ifdef CONFIG_SMP
          int cpu;
          int ret;

          if (gdom->armed)
            {
              return;
            }

          if (!gdom->call_initialized)
            {
              nxsched_cpu_call_delay_init(&gdom->call_data,
                                          stability_governor_cpu_call_cb,
                                          gdom);
              gdom->call_initialized = true;
              gdom->arm_cpu = -1;
            }

          cpu = this_cpu();
          ret = nxsched_cpu_call_single_delay(cpu, thresh,
                                              &gdom->call_data);
          if (ret < 0)
            {
              pwrerr("Failed to start stability timer: %d\n", ret);
            }
          else
            {
              gdom->armed = true;
              gdom->arm_cpu = cpu;
            }
#else
          wd_start(&gdom->wdog, thresh,
                   stability_governor_timer_cb, 0);
#endif
        }
    }
}

/****************************************************************************
 * Name: user_governor_checkstate
 ****************************************************************************/

static enum pm_state_e stability_governor_checkstate(int domain)
{
  FAR struct pm_stability_governor_domain_s *gdom;
  FAR struct pm_domain_s *pdom;
  enum pm_state_e state_pending;
  enum pm_state_e state;
  bool wdog_wakeup;

  gdom = &g_stability_governor.domain[domain];
  pdom = &g_pmdomains[domain];
  state = PM_NORMAL;

  /* Find the lowest power-level which is not locked. */

  while (dq_empty(&pdom->wakelock[state]) && state < (PM_COUNT - 1))
    {
      state++;
    }

  state_pending = gdom->state_pending;
  wdog_wakeup = gdom->wdog_wakeup;
  gdom->state_pending = state;
  gdom->wdog_wakeup = false;

  /* If pm stability check disabled state or pm stable enough, do nothing */

  if (stability_governor_thresh(domain, state) > 0 &&
     (!wdog_wakeup || state_pending != state))
    {
      state = pdom->state;
      if (stability_governor_thresh(domain, state) > 0)
        {
          /* The domain last state can not be backward, need to holding
           * to the lowest power-level with stability check disabled
           */

          for (; state > PM_NORMAL; state--)
            {
              if (stability_governor_thresh(domain, state) == 0)
                {
                  break;
                }
            }
        }
    }

  /* Return the found state */

  return state;
}

/****************************************************************************
 * Name: greedy_activity
 ****************************************************************************/

static void stability_governor_activity(int domain, int count)
{
  pm_staytimeout(domain, PM_NORMAL, (count ? count : 1) * 1000);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pm_stability_governor_initialize
 *
 * Description:
 *   Register the user_governor driver as the specified device.
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  Otherwise a negated errno value is
 *   returned to indicate the nature of the failure.
 *
 ****************************************************************************/

FAR const struct pm_governor_s *pm_stability_governor_initialize(void)
{
  return &g_stability_governor_ops;
}
