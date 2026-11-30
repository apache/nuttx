/****************************************************************************
 * drivers/net/phy/microchip/ksz9131.c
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

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <unistd.h>

#include <nuttx/ethtool.h>
#include <nuttx/net/ksz9131.h>
#include <nuttx/net/mii.h>

#include "phy.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* KSZ9131 MMD2 RGMII registers.  The PHY address, skews and speed limit
 * are board data passed through phydev->priv (struct ksz9131_config_s).
 */

#define KSZ9131_MMD           2
#define KSZ9131_CLK_SKEW      8
#define KSZ9131_CTRL_SKEW     4
#define KSZ9131_RX_SKEW       5
#define KSZ9131_TX_SKEW       6
#define KSZ9131_RX_DLL        76
#define KSZ9131_TX_DLL        77
#define KSZ9131_DLL_DISABLE   (1 << 12)
#define KSZ9131_SKEW_MASK     0x03ff
#define KSZ9131_RESET_MS      1000

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int ksz9131_config_init(FAR struct phy_device_s *phydev);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct phy_driver_s g_ksz9131_driver =
{
  .name         = "Microchip KSZ9131",
  .phy_id       = KSZ9131_PHY_ID,
  .phy_id_mask  = KSZ9131_PHY_ID_MASK,
  .config_init  = ksz9131_config_init,
  .config_aneg  = genphy_config_aneg,
  .read_status  = genphy_read_status,
  .config_power = genphy_config_power,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ksz9131_mmd_select
 *
 * Description:
 *   Point the Clause 22 MMD access registers (13/14) at MMD2 register
 *   'reg'.  The caller holds the MDIO bus lock.
 *
 ****************************************************************************/

static int ksz9131_mmd_select(FAR struct phy_device_s *phydev,
                              uint16_t reg)
{
  int ret;

  ret = mdio_write_nolock(phydev->bus, phydev->mdio_addr, MII_MMDCONTROL,
                          MII_MMDCONTROL_FUNC_ADDR | KSZ9131_MMD);
  if (ret < 0)
    {
      return ret;
    }

  ret = mdio_write_nolock(phydev->bus, phydev->mdio_addr, MII_MMDADDRDATA,
                          reg);
  if (ret < 0)
    {
      return ret;
    }

  return mdio_write_nolock(phydev->bus, phydev->mdio_addr, MII_MMDCONTROL,
                           MII_MMDCONTROL_FUNC_NOINCR | KSZ9131_MMD);
}

/****************************************************************************
 * Name: ksz9131_mmd_modify
 *
 * Description:
 *   Read-modify-write MMD2 register 'reg' through the Clause 22 MMD access
 *   registers, atomically with respect to other users of the MDIO bus.
 *   With a mask of 0xffff this is a plain write.
 *
 ****************************************************************************/

static int ksz9131_mmd_modify(FAR struct phy_device_s *phydev,
                              uint16_t reg, uint16_t mask, uint16_t set)
{
  uint16_t val = 0;
  int ret;

  ret = mdio_lock(phydev->bus);
  if (ret < 0)
    {
      return ret;
    }

  ret = ksz9131_mmd_select(phydev, reg);
  if (ret >= 0 && mask != 0xffff)
    {
      ret = mdio_read_nolock(phydev->bus, phydev->mdio_addr,
                             MII_MMDADDRDATA, &val);
    }

  if (ret >= 0)
    {
      ret = mdio_write_nolock(phydev->bus, phydev->mdio_addr,
                              MII_MMDADDRDATA, (val & ~mask) | set);
    }

  mdio_unlock(phydev->bus);
  return ret;
}

/****************************************************************************
 * Name: ksz9131_soft_reset
 *
 * Description:
 *   Soft-reset the PHY and wait for the reset bit to self-clear.
 *
 ****************************************************************************/

static int ksz9131_soft_reset(FAR struct phy_device_s *phydev)
{
  int val;
  int i;

  val = phy_write(phydev, MII_MCR, MII_MCR_RESET);
  if (val < 0)
    {
      return val;
    }

  for (i = 0; i < KSZ9131_RESET_MS; i++)
    {
      usleep(1000);
      val = phy_read(phydev, MII_MCR);
      if (val < 0)
        {
          return val;
        }

      if (!(val & MII_MCR_RESET))
        {
          return OK;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: ksz9131_config_init
 *
 * Description:
 *   Reset the PHY, apply the board RGMII clock and pad skews, enable the
 *   internal RXC/TXC delay DLLs and limit the advertised speed.  Called by
 *   phy_connect().  Only RGMII interface modes are supported.  Without a
 *   configuration from ksz9131_set_config() the skews keep their power-on
 *   values.
 *
 ****************************************************************************/

static int ksz9131_config_init(FAR struct phy_device_s *phydev)
{
  FAR const struct ksz9131_config_s *config = phydev->priv;
  int ret;
  int i;

  switch (phydev->interface)
    {
      case PHY_INTERFACE_RGMII:
      case PHY_INTERFACE_RGMII_ID:
      case PHY_INTERFACE_RGMII_TXID:
      case PHY_INTERFACE_RGMII_RXID:
        break;

      default:
        return -EOPNOTSUPP;
    }

  if (config != NULL &&
      (config->rxc_skew_ps > 2400 || config->txc_skew_ps > 2400 ||
       (config->rxc_skew_ps % 100) != 0 ||
       (config->txc_skew_ps % 100) != 0 ||
       (config->max_speed != 0 && config->max_speed != 10 &&
        config->max_speed != 100 && config->max_speed != 1000)))
    {
      return -EINVAL;
    }

  ret = ksz9131_soft_reset(phydev);
  if (ret < 0)
    {
      return ret;
    }

  ret = genphy_config_init(phydev);
  if (ret < 0)
    {
      return ret;
    }

  if (config == NULL)
    {
      return OK;
    }

  /* The 5-bit skew field is (skew in ps + 700) / 100. */

  ret = ksz9131_mmd_modify(phydev, KSZ9131_CLK_SKEW, KSZ9131_SKEW_MASK,
                           (((config->txc_skew_ps + 700) / 100) << 5) |
                           ((config->rxc_skew_ps + 700) / 100));
  if (ret < 0)
    {
      return ret;
    }

  if (config->zero_data_skew)
    {
      /* 0 ps is encoded as 7.  Set RXDV and the eight data pads; TXEN
       * keeps its reset value.
       */

      ret = ksz9131_mmd_modify(phydev, KSZ9131_CTRL_SKEW, 0xf0, 0x70);
      if (ret < 0)
        {
          return ret;
        }

      ret = ksz9131_mmd_modify(phydev, KSZ9131_RX_SKEW, 0xffff, 0x7777);
      if (ret < 0)
        {
          return ret;
        }

      ret = ksz9131_mmd_modify(phydev, KSZ9131_TX_SKEW, 0xffff, 0x7777);
      if (ret < 0)
        {
          return ret;
        }
    }

  for (i = KSZ9131_RX_DLL; i <= KSZ9131_TX_DLL; i++)
    {
      ret = ksz9131_mmd_modify(phydev, i, KSZ9131_DLL_DISABLE, 0);
      if (ret < 0)
        {
          return ret;
        }
    }

  /* max_speed trims the advertised speeds.  Pause is never advertised by
   * genphy_config_aneg().
   */

  if (config->max_speed != 0 && config->max_speed < 1000)
    {
      phydev->advertising &= ~(SUPPORTED_1000BASET_HALF |
                               SUPPORTED_1000BASET_FULL);
    }

  if (config->max_speed != 0 && config->max_speed < 100)
    {
      phydev->advertising &= ~(SUPPORTED_100BASET_HALF |
                               SUPPORTED_100BASET_FULL);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ksz9131_register
 *
 * Description:
 *   Register the KSZ9131 PHY driver with the PHYLIB framework.  See
 *   include/nuttx/net/ksz9131.h.
 *
 ****************************************************************************/

int ksz9131_register(void)
{
  return phy_driver_register(&g_ksz9131_driver);
}

/****************************************************************************
 * Name: ksz9131_set_config
 *
 * Description:
 *   Attach the board configuration to a KSZ9131 PHY device.  See
 *   include/nuttx/net/ksz9131.h.
 *
 ****************************************************************************/

int ksz9131_set_config(FAR struct phy_device_s *phydev,
                       FAR const struct ksz9131_config_s *config)
{
  if (phydev == NULL || config == NULL)
    {
      return -EINVAL;
    }

  if (phydev->drv != &g_ksz9131_driver)
    {
      return -ENODEV;
    }

  if (phydev->state != PHY_DOWN)
    {
      return -EBUSY;
    }

  phydev->priv = (FAR void *)config;
  return OK;
}
