/****************************************************************************
 * arch/arm/src/rzv2h/rzv2h_gbeth.h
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

#ifndef __ARCH_ARM_SRC_RZV2H_RZV2H_GBETH_H
#define __ARCH_ARM_SRC_RZV2H_RZV2H_GBETH_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>
#include <nuttx/net/ksz9131.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Board-specific GBETH configuration passed to rzv2h_gbeth_initialize().
 * The clocks, reset and interrupt routing are handled by the driver.
 */

struct rzv2h_gbeth_config_s
{
  struct ksz9131_config_s phy;          /* PHY address, skews, max speed */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: rzv2h_gbeth_initialize
 *
 * Description:
 *   Bring up the GBETH0 clocks, reset and interrupt routing, register the
 *   GBETH0 MDIO bus and the 'eth0' network device and attach the interrupt
 *   handler.  The controller is started later, at ifup.
 *
 * Input Parameters:
 *   config - Board configuration.  Must remain valid for the life of the
 *            driver.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 * Assumptions:
 *   Called once from board bring-up.
 *
 ****************************************************************************/

int rzv2h_gbeth_initialize(
  const struct rzv2h_gbeth_config_s *config);

#endif
