/****************************************************************************
 * include/nuttx/net/ksz9131.h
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

#ifndef __INCLUDE_NUTTX_NET_KSZ9131_H
#define __INCLUDE_NUTTX_NET_KSZ9131_H

#ifdef CONFIG_NET_PHY_MICROCHIP_KSZ9131

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/compiler.h>

#include <stdbool.h>
#include <stdint.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* KSZ9131 PHY ID (OUI + model, revision masked out) */

#define KSZ9131_PHY_ID        0x00221640
#define KSZ9131_PHY_ID_MASK   0x00fffff0

/* Board-specific KSZ9131 configuration.  Pass it to
 * ksz9131_set_config() after phy_device_create() and before phy_connect();
 * it must remain valid for the life of the PHY device.
 */

struct phy_device_s;

struct ksz9131_config_s
{
  uint8_t  phyaddr;        /* PHY address on the MDIO bus (0-31) */
  uint16_t rxc_skew_ps;    /* RXC pad skew, 0-2400 ps in 100 ps steps */
  uint16_t txc_skew_ps;    /* TXC pad skew, 0-2400 ps in 100 ps steps */
  bool     zero_data_skew; /* Program 0 ps for RXDV, RXD0-3 and TXD0-3 */
  uint16_t max_speed;      /* Highest advertised speed in Mbps: 10, 100
                            * or 1000.  Zero means 1000 (no limit).
                            */
};

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: ksz9131_register
 *
 * Description:
 *   Register the KSZ9131 PHY driver with the PHYLIB framework.  Must be
 *   called from board/MAC initialization before creating a KSZ9131 PHY
 *   device.  Repeated registration is harmless.
 *
 * Returned Value:
 *   OK on success; negated errno on failure.
 *
 ****************************************************************************/

int ksz9131_register(void);

/****************************************************************************
 * Name: ksz9131_set_config
 *
 * Description:
 *   Attach the board configuration (RGMII skews, maximum speed) to a
 *   KSZ9131 PHY device.  Call it after phy_device_create() and before
 *   phy_connect(), which applies it in config_init.  Without it the skews
 *   keep their power-on values.
 *
 * Input Parameters:
 *   phydev - PHY device created by phy_device_create()
 *   config - Board configuration; must remain valid while phydev exists
 *
 * Returned Value:
 *   OK on success; -EINVAL for a NULL argument, -ENODEV if phydev is not
 *   a KSZ9131, -EBUSY if the PHY is already connected.
 *
 ****************************************************************************/

int ksz9131_set_config(FAR struct phy_device_s *phydev,
                       FAR const struct ksz9131_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* CONFIG_NET_PHY_MICROCHIP_KSZ9131 */
#endif /* __INCLUDE_NUTTX_NET_KSZ9131_H */
