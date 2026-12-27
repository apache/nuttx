/****************************************************************************
 * mm/heapguard/hg_autoscan.c
 *
 * hg_autoscan.c - periodic automatic leak scan for heapguard (proj64)
 *
 * Built only when CONFIG_HEAPGUARD_AUTOSCAN=y.  Uses the NuttX high-priority
 * work queue to call hg_leak_scan(1) every CONFIG_HEAPGUARD_AUTOSCAN_PERIOD
 * seconds.  Call hg_autoscan_init() once after hg_init() from board
 * bring-up.
 ***************************************************************************
 */

/****************************************************************************
 * Included Files
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#include <nuttx/config.h>

#if defined(CONFIG_HEAPGUARD) && defined(CONFIG_HEAPGUARD_AUTOSCAN)

#include <nuttx/wqueue.h>
#include <nuttx/irq.h>
#include <time.h>                    /* CLK_TCK */

#include <nuttx/heapguard.h>
#ifdef CONFIG_HEAPGUARD_MM_TRANSPARENT
#  include "hg_mm_hook.h"
#endif

#ifndef CONFIG_HEAPGUARD_AUTOSCAN_PERIOD
/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define CONFIG_HEAPGUARD_AUTOSCAN_PERIOD 60
#endif

/****************************************************************************
 * Private data
 ***************************************************************************
 */

static struct work_s g_hg_autoscan_work;
static bool g_hg_autoscan_active;

/****************************************************************************
 * hg_autoscan_worker
 ***************************************************************************
 */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void hg_autoscan_worker(void *arg)
{
  /* hg_leak_scan() takes the heapguard lock itself; safe from work queue. */

  hg_leak_scan(1);
#ifdef CONFIG_HEAPGUARD_MM_TRANSPARENT
  hg_mm_leak_scan(1);
#endif

  if (g_hg_autoscan_active)
    {
      /* Re-arm.  work_queue() on an already-run work item is legal. */

      work_queue(HPWORK, &g_hg_autoscan_work, hg_autoscan_worker, NULL,
                 CONFIG_HEAPGUARD_AUTOSCAN_PERIOD * CLK_TCK);
    }
}

/****************************************************************************
 * Public Functions
 ***************************************************************************
 */

/****************************************************************************
 * Name: hg_autoscan_init
 *
 * Description:
 *   Start the periodic leak scan.  Idempotent.  Call after hg_init().
 ***************************************************************************
 */

void hg_autoscan_init(void)
{
  if (g_hg_autoscan_active)
    {
      return;
    }

  g_hg_autoscan_active = true;
  work_queue(HPWORK, &g_hg_autoscan_work, hg_autoscan_worker, NULL,
             CONFIG_HEAPGUARD_AUTOSCAN_PERIOD * CLK_TCK);
}

/****************************************************************************
 * Name: hg_autoscan_stop
 ***************************************************************************
 */

void hg_autoscan_stop(void)
{
  g_hg_autoscan_active = false;
  work_cancel(HPWORK, &g_hg_autoscan_work);
}

#endif /* CONFIG_HEAPGUARD && CONFIG_HEAPGUARD_AUTOSCAN */
