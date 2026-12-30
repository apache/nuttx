/****************************************************************************
 * drivers/leds/userled_lower.c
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

#include <sys/types.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <inttypes.h>

#include <nuttx/board.h>
#include <nuttx/leds/userled.h>

#if CONFIG_USERLED_LOWER

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static userled_set_t
userled_supported(FAR const struct userled_lowerhalf_s *lower);
static void userled_setled(FAR const struct userled_lowerhalf_s *lower,
                           int led, bool ledon);
static void userled_setall(FAR const struct userled_lowerhalf_s *lower,
                           userled_set_t ledset);
#ifdef CONFIG_USERLED_LOWER_READSTATE
static void userled_getall(FAR const struct userled_lowerhalf_s *lower,
                           userled_set_t *ledset);
#endif
#ifdef CONFIG_USERLED_EFFECTS
static void userled_effect_sup(FAR const struct userled_lowerhalf_s *lower,
                               FAR struct userled_effect_sup_s *supp);
static int userled_effect_set(FAR const struct userled_lowerhalf_s *lower,
                              FAR struct userled_effect_set_s *effect);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static uint32_t g_lednum;

/* This is the user LED lower half driver interface */

static const struct userled_lowerhalf_s g_userled_lower =
{
  userled_supported,     /* ll_supported */
  userled_setled,        /* ll_setled */
  userled_setall,        /* ll_setall */
#ifdef CONFIG_USERLED_LOWER_READSTATE
  userled_getall,        /* ll_getall */
#endif
#ifdef CONFIG_USERLED_EFFECTS
  userled_effect_sup,    /* ll_effect_sup */
  userled_effect_set,    /* ll_effect_set */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: userled_supported
 *
 * Description:
 *   Return the set of LEDs supported by the board
 *
 ****************************************************************************/

static userled_set_t
userled_supported(FAR const struct userled_lowerhalf_s *lower)
{
  ledinfo("BOARD_NLEDS: %02" PRIx32 "\n", g_lednum);
  return (userled_set_t)((1 << g_lednum) - 1);
}

/****************************************************************************
 * Name: userled_setled
 *
 * Description:
 *   Set the current state of one LED
 *
 ****************************************************************************/

static void userled_setled(FAR const struct userled_lowerhalf_s *lower,
                           int led, bool ledon)
{
  board_userled(led, ledon);
}

/****************************************************************************
 * Name: userled_setall
 *
 * Description:
 *   Set the state of all LEDs
 *
 ****************************************************************************/

static void userled_setall(FAR const struct userled_lowerhalf_s *lower,
                           userled_set_t ledset)
{
  board_userled_all(ledset);
}

#ifdef CONFIG_USERLED_LOWER_READSTATE
/****************************************************************************
 * Name: userled_getall
 *
 * Description:
 *   Get the state of all LEDs
 *
 ****************************************************************************/

static void userled_getall(FAR const struct userled_lowerhalf_s *lower,
                           userled_set_t *ledset)
{
  board_userled_getall(ledset);
}
#endif

#ifdef CONFIG_USERLED_EFFECTS
/****************************************************************************
 * Name: board_userled_effect_sup
 *
 * Description:
 *   Report that the board supports no LED effect.  A board with LED
 *   effects provides its own definition.
 *
 ****************************************************************************/

void weak_function board_userled_effect_sup(FAR struct
                                            userled_effect_sup_s *supp)
{
  supp->int_on  = 0;
  supp->int_off = 0;
  supp->t_on    = 0;
  supp->t_off   = 0;
  supp->t_fade  = 0;
  supp->t_fall  = 0;
}

/****************************************************************************
 * Name: board_userled_effect_set
 *
 * Description:
 *   Reject every LED effect.  A board with LED effects provides its own
 *   definition.
 *
 ****************************************************************************/

int weak_function board_userled_effect_set(FAR const struct
                                           userled_effect_set_s *effect)
{
  return -ENOSYS;
}

/****************************************************************************
 * Name: userled_effect_sup
 *
 * Description:
 *   Return the LED effects supported by a given LED
 *
 ****************************************************************************/

static void userled_effect_sup(FAR const struct userled_lowerhalf_s *lower,
                               FAR struct userled_effect_sup_s *supp)
{
  board_userled_effect_sup(supp);
}

/****************************************************************************
 * Name: userled_effect_set
 *
 * Description:
 *   Set the effect of one LED
 *
 ****************************************************************************/

static int userled_effect_set(FAR const struct userled_lowerhalf_s *lower,
                              FAR struct userled_effect_set_s *effect)
{
  return board_userled_effect_set(effect);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: userled_lower_initialize
 *
 * Description:
 *   Initialize the generic LED lower half driver, bind it and register
 *   it with the upper half LED driver as devname.
 *
 ****************************************************************************/

int userled_lower_initialize(FAR const char *devname)
{
  g_lednum = board_userled_initialize();
  return userled_register(devname, &g_userled_lower);
}

#endif /* CONFIG_USERLED_LOWER */
