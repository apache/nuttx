/****************************************************************************
 * boards/arm/gd32w51x/gd32w515p-eval/src/gd32_buttons.c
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
#include <stdbool.h>
#include <inttypes.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/board.h>
#include <nuttx/clock.h>
#include <nuttx/wqueue.h>
#include <arch/board/board.h>

#include "gd32w51x_gpio.h"
#include "gd32w51x_exti.h"
#ifdef CONFIG_GD32W51X_TSI
#  include "gd32w51x_tsi.h"
#endif
#include "gd32w515p-eval.h"

#ifdef CONFIG_ARCH_BUTTONS

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_GD32W51X_TSI

#ifndef CONFIG_SCHED_WORKQUEUE
#  error "The touch keys are sampled on a work queue (CONFIG_SCHED_WORKQUEUE)"
#endif

#ifdef CONFIG_SCHED_LPWORK
#  define TSI_WORK                LPWORK
#else
#  define TSI_WORK                HPWORK
#endif

/* Sampling period of the touch keys while a handler is attached */

#define TSI_PERIOD                MSEC2TICK(50)

/* Samples of the reference count (key not touched) at initialization */

#define TSI_CALIB_SAMPLES         8

/* A key is touched below TSI_TOUCH_PERCENT of its reference count and
 * released above TSI_RELEASE_PERCENT.  Untouched, TK1 counts about 1740
 * cycles and TK2 about 4850; a finger brings both to about 30 %.
 */

#define TSI_TOUCH_PERCENT         70
#define TSI_RELEASE_PERCENT       85

/* Weight of a new untouched sample in the reference (1 / 2^n), to follow
 * slow drifts (temperature, humidity)
 */

#define TSI_DRIFT_SHIFT           4

#define NTSIKEYS                  2

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_tsikey_s
{
  uint8_t  id;                    /* Button ID */
  uint8_t  pin;                   /* Electrode pin in BOARD_TSI_GROUP */
  bool     touched;               /* Current state of the key */
  uint32_t reference;             /* Untouched count, x 2^TSI_DRIFT_SHIFT */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gd32_tsikey_s g_tsikeys[NTSIKEYS] =
{
  {
    .id  = BUTTON_TK1,
    .pin = BOARD_TSI_TK1_PIN,
  },
  {
    .id  = BUTTON_TK2,
    .pin = BOARD_TSI_TK2_PIN,
  },
};

static bool g_tsi_ready;                    /* The TSI is initialized */
static xcpt_t g_tsi_handler[NTSIKEYS];      /* Attached handlers */
static void *g_tsi_arg[NTSIKEYS];           /* Their arguments */
static struct work_s g_tsi_work;            /* Periodic sampling */
#endif /* CONFIG_GD32W51X_TSI */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_GD32W51X_TSI

/****************************************************************************
 * Name: gd32_tsi_sample
 *
 * Description:
 *   Acquire a key once and update its state and reference.
 *
 ****************************************************************************/

static bool gd32_tsi_sample(struct gd32_tsikey_s *key)
{
  uint32_t reference = key->reference >> TSI_DRIFT_SHIFT;
  uint16_t count;

  if (gd32_tsi_acquire(BOARD_TSI_GROUP, key->pin, &count) < 0)
    {
      return key->touched;
    }

  if (key->touched)
    {
      if (count * 100 > reference * TSI_RELEASE_PERCENT)
        {
          key->touched = false;
        }
    }
  else if (count * 100 < reference * TSI_TOUCH_PERCENT)
    {
      key->touched = true;
    }
  else if (count * 100 > reference * TSI_RELEASE_PERCENT)
    {
      /* Untouched: follow the slow drifts of the reference */

      key->reference += count - reference;
    }

  return key->touched;
}

/****************************************************************************
 * Name: gd32_tsi_attached
 *
 * Description:
 *   Return true if a handler is attached to a touch key.
 *
 ****************************************************************************/

static bool gd32_tsi_attached(void)
{
  int i;

  for (i = 0; i < NTSIKEYS; i++)
    {
      if (g_tsi_handler[i] != NULL)
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Name: gd32_tsi_worker
 ****************************************************************************/

static void gd32_tsi_worker(void *arg)
{
  struct gd32_tsikey_s *key;
  irqstate_t flags;
  xcpt_t handler;
  void *handler_arg;
  bool touched;
  int i;

  for (i = 0; i < NTSIKEYS; i++)
    {
      key     = &g_tsikeys[i];
      touched = key->touched;

      if (gd32_tsi_sample(key) != touched)
        {
          flags       = enter_critical_section();
          handler     = g_tsi_handler[i];
          handler_arg = g_tsi_arg[i];
          leave_critical_section(flags);

          if (handler != NULL)
            {
              handler(0, NULL, handler_arg);
            }
        }
    }

  flags = enter_critical_section();
  if (gd32_tsi_attached() && work_available(&g_tsi_work))
    {
      work_queue(TSI_WORK, &g_tsi_work, gd32_tsi_worker, NULL,
                 TSI_PERIOD);
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_tsi_keys_initialize
 *
 * Description:
 *   Configure the touch keys and measure their reference counts.  The keys
 *   must not be touched at this time.
 *
 ****************************************************************************/

static void gd32_tsi_keys_initialize(void)
{
  struct gd32_tsikey_s *key;
  uint32_t reference;
  uint16_t count;
  int i;
  int n;

  gd32_gpio_config(GPIO_TSI_SAMPCAP);
  gd32_gpio_config(GPIO_TSI_TK1);
  gd32_gpio_config(GPIO_TSI_TK2);

  if (gd32_tsi_initialize(GD32W51X_TSI_PIN(BOARD_TSI_GROUP,
                                           BOARD_TSI_SAMPLE_PIN)) < 0)
    {
      ierr("ERROR: Failed to initialize the TSI\n");
      return;
    }

  for (i = 0; i < NTSIKEYS; i++)
    {
      key       = &g_tsikeys[i];
      reference = 0;

      /* Keep the highest count, in case a finger was near the key */

      for (n = 0; n < TSI_CALIB_SAMPLES; n++)
        {
          if (gd32_tsi_acquire(BOARD_TSI_GROUP, key->pin, &count) >= 0 &&
              count > reference)
            {
              reference = count;
            }
        }

      if (reference == 0)
        {
          ierr("ERROR: No TSI count on TK%d\n", i + 1);
          return;
        }

      iinfo("TK%d reference: %" PRIu32 "\n", i + 1, reference);
      key->reference = reference << TSI_DRIFT_SHIFT;
    }

  g_tsi_ready = true;
}
#endif /* CONFIG_GD32W51X_TSI */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_button_initialize
 *
 * Description:
 *   Configure the key pin (the board pulls it up, R8) and the touch keys.
 *
 ****************************************************************************/

uint32_t board_button_initialize(void)
{
  gd32_gpio_config(GPIO_BTN_KEY);

#ifdef CONFIG_GD32W51X_TSI
  gd32_tsi_keys_initialize();
  if (g_tsi_ready)
    {
      return NUM_BUTTONS;
    }
#endif

  /* The key only */

  return 1;
}

/****************************************************************************
 * Name: board_buttons
 *
 * Description:
 *   Return the state of the buttons: the key pin reads low while it is
 *   pressed.  While the touch keys are sampled periodically, their last
 *   state is returned.
 *
 ****************************************************************************/

uint32_t board_buttons(void)
{
  uint32_t buttons = gd32_gpio_read(GPIO_BTN_KEY) ? 0 : BUTTON_KEY_BIT;

#ifdef CONFIG_GD32W51X_TSI
  bool polled;
  int i;

  if (g_tsi_ready)
    {
      polled = gd32_tsi_attached();
      for (i = 0; i < NTSIKEYS; i++)
        {
          if (polled ? g_tsikeys[i].touched :
                       gd32_tsi_sample(&g_tsikeys[i]))
            {
              buttons |= 1 << g_tsikeys[i].id;
            }
        }
    }
#endif

  return buttons;
}

/****************************************************************************
 * Name: board_button_irq
 *
 * Description:
 *   Attach (or detach, with a NULL handler) the handler of a button: an
 *   interrupt on both edges of the key, and the periodic sampling of the
 *   touch keys.
 *
 ****************************************************************************/

#ifdef CONFIG_ARCH_IRQBUTTONS
int board_button_irq(int id, xcpt_t irqhandler, void *arg)
{
#ifdef CONFIG_GD32W51X_TSI
  irqstate_t flags;
  int i;
#endif

  if (id == BUTTON_KEY)
    {
#ifdef CONFIG_GD32W51X_GPIO_IRQ
      return gd32_gpio_setevent(GPIO_BTN_KEY, true, true, false,
                                irqhandler, arg);
#else
      return -ENOSYS;
#endif
    }

#ifdef CONFIG_GD32W51X_TSI
  for (i = 0; i < NTSIKEYS; i++)
    {
      if (g_tsikeys[i].id == id)
        {
          if (!g_tsi_ready)
            {
              return -ENODEV;
            }

          flags = enter_critical_section();
          g_tsi_handler[i] = irqhandler;
          g_tsi_arg[i]     = arg;

          if (gd32_tsi_attached())
            {
              if (work_available(&g_tsi_work))
                {
                  work_queue(TSI_WORK, &g_tsi_work, gd32_tsi_worker, NULL,
                             0);
                }
            }
          else
            {
              work_cancel(TSI_WORK, &g_tsi_work);
            }

          leave_critical_section(flags);
          return OK;
        }
    }
#endif

  return -EINVAL;
}
#endif

#endif /* CONFIG_ARCH_BUTTONS */
