/****************************************************************************
 * boards/arm/rzv2h/rzv2h-rdk/src/rzv2h_gbeth.c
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
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "bsp_api.h"
#include "rzv2h_gbeth.h"
#include "rzv2h-rdk.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The PHY address and skews are from the RDK Linux device tree. */

static const struct rzv2h_gbeth_config_s g_rdk_gbeth =
{
  .phy =
    {
      .phyaddr = 0,
      .rxc_skew_ps = 1400,
      .txc_skew_ps = 1400,
      .zero_data_skew = true,
      .max_speed = CONFIG_RZV2H_GBETH_MAX_SPEED
    }
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_gbeth_initialize
 *
 * Description:
 *   Enable the ET0_TXC_TXCLK output pin like the Linux pinctrl node and
 *   register the GBETH0 driver with the RDK PHY configuration.  The driver
 *   brings up the clocks, reset and interrupt routing itself.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 * Assumptions:
 *   Called once from rzv2h_bringup().
 *
 ****************************************************************************/

int board_gbeth_initialize(void)
{
  /* OEN0 is active-low, so clear it before starting the MAC.  The BSP
   * helpers handle the PWPR write protection around the OEN register.
   */

  R_BSP_OENAccessEnable();
  R_GPIO->PFC_OEN &= ~R_GPIO_PFC_OEN_OEN0_Msk;
  R_BSP_OENAccessDisable();

  return rzv2h_gbeth_initialize(&g_rdk_gbeth);
}
