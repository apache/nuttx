/****************************************************************************
 * sched/wdog/wd_cancel.c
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
#include <assert.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/wdog.h>
#include <nuttx/sched_note.h>

#include "sched/sched.h"
#include "wdog/wdog.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: wd_cancel_internal
 *
 * Description:
 *   This function cancels a currently running watchdog timer. Watchdog
 *   timers may be canceled from the interrupt level.
 *
 * Input Parameters:
 *   wdog - ID of the watchdog to cancel.
 *
 * Returned Value:
 *   Zero (OK) is returned on success;  A negated errno value is returned to
 *   indicate the nature of any failure.
 *
 * Assumptions:
 *   The wdog and wdentry is not NULL.
 *
 ****************************************************************************/

__jumpfunc__ int wd_cancel_internal(FAR struct wdog_s *wdog)
{
  int              ret = -EINVAL;
  irqstate_t     flags = enter_critical_section();
  hrtimer_entry_t func = wdog->timer.func;
  uint64_t     expired = wdog->timer.expired;

  /* Make sure that the watchdog is valid and still active. */

  if (hrtimer_is_pending(&wdog->timer))
    {
      /* hrtimer_queue_remove already set timer.func to NULL, releasing
       * the queue membership (hrtimer_is_pending checks timer.func).
       */

      /* Update the expired time so that the cancelled timer reports no
       * time left, as hrtimer_cancel() does.  hrtimer_last_expired() is
       * only safe while the hrtimer lock is held, and the value is shared
       * by all CPUs unless CONFIG_BMP is set, so read it with the
       * sequence lock.
       */

      wdog->timer.expired = hrtimer_read_64(&g_hrtimer_last_expired);

      if (hrtimer_queue_remove(&g_wdqueue, &wdog->timer) &&
          !wd_in_callback())
        {
          /* If the watchdog was at the head of the queue, re-arm or
           * cancel the driver hrtimer as appropriate.
           */

          FAR hrtimer_t *first = hrtimer_queue_first(&g_wdqueue);

          if (first != NULL)
            {
              hrtimer_start_absolute(&g_wdtimer, wd_timer, first->expired);
            }
          else
            {
              hrtimer_cancel(&g_wdtimer);
            }
        }

      ret = OK;
    }

  leave_critical_section(flags);

  sched_note_wdog_cancel((FAR void *)func, (FAR void *)(uintptr_t)expired);

  return ret;
}
