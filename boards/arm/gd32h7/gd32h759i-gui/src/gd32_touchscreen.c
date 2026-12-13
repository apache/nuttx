/****************************************************************************
 * boards/arm/gd32h7/gd32h759i-gui/src/gd32_touchscreen.c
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

#include <nuttx/irq.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/input/gt9xx.h>
#include <nuttx/signal.h>

#include "gd32h7_gpio.h"
#include "gd32h759i-gui.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* INT low at the reset release selects this address */

#define GT911_I2C_ADDR      0x5d

/* Reset low for 20 ms, then INT held low for 55 ms after the release */

#define GT911_RESET_DELAY   20000
#define GT911_ADDR_DELAY    55000

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_gt911_s
{
  struct gt9xx_board_s board;   /* Must be first */
  xcpt_t handler;               /* Driver interrupt handler */
  void *arg;                    /* Driver interrupt argument */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32_gt911_attach(const struct gt9xx_board_s *state,
                             xcpt_t handler, void *arg);
static void gd32_gt911_enable(const struct gt9xx_board_s *state,
                              bool enable);
static int gd32_gt911_power(const struct gt9xx_board_s *state, bool on);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gd32_gt911_s g_gt911 =
{
  .board =
  {
    .irq_attach = gd32_gt911_attach,
    .irq_enable = gd32_gt911_enable,
    .set_power  = gd32_gt911_power,
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int gd32_gt911_attach(const struct gt9xx_board_s *state,
                             xcpt_t handler, void *arg)
{
  struct gd32_gt911_s *priv = (struct gd32_gt911_s *)state;

  priv->handler = handler;
  priv->arg     = arg;
  return OK;
}

static void gd32_gt911_enable(const struct gt9xx_board_s *state,
                              bool enable)
{
  struct gd32_gt911_s *priv = (struct gd32_gt911_s *)state;

  gd32_gpio_setevent(GPIO_TOUCH_INT, true, false, false,
                     enable ? priv->handler : NULL,
                     enable ? priv->arg : NULL);
}

static int gd32_gt911_power(const struct gt9xx_board_s *state, bool on)
{
  /* The supply is not switched */

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_touchscreen_initialize
 *
 * Description:
 *   Reset the GT911 touch controller and register it as /dev/input0.
 *
 * Input Parameters:
 *   i2c - The I2C bus of the controller
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_touchscreen_initialize(struct i2c_master_s *i2c)
{
  /* Reset the controller with INT driven low to select its address */

  gd32_gpio_config(GPIO_TOUCH_RST);
  gd32_gpio_config(GPIO_TOUCH_INT_LOW);
  nxsig_usleep(GT911_RESET_DELAY);
  gd32_gpio_write(GPIO_TOUCH_RST, true);
  nxsig_usleep(GT911_ADDR_DELAY);
  gd32_gpio_config(GPIO_TOUCH_INT);

  return gt9xx_register("/dev/input0", i2c, GT911_I2C_ADDR,
                        &g_gt911.board);
}
