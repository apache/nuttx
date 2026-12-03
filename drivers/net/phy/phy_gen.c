/****************************************************************************
 * drivers/net/phy/phy_gen.c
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

#include <assert.h>
#include <debug.h>
#include <errno.h>
#include <nuttx/arch.h>

#include <nuttx/net/phy.h>
#include <nuttx/net/mii.h>
#include <nuttx/ethtool.h>

#include "phy.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The 10/100 and the 1000BASE-T ability bits of the MII registers are
 * contiguous and in the same order as the SUPPORTED_* bits, so a shift
 * converts between them.
 */

#define GENPHY_10_100  (SUPPORTED_10BASET_HALF | SUPPORTED_10BASET_FULL | \
                        SUPPORTED_100BASET_HALF | SUPPORTED_100BASET_FULL)
#define GENPHY_1000    (SUPPORTED_1000BASET_HALF | SUPPORTED_1000BASET_FULL)

#define GENPHY_MSR(r)       (((r) >> 11) & GENPHY_10_100)
#define GENPHY_LPA(r)       (((r) >> 5) & GENPHY_10_100)
#define GENPHY_ADV(s)       (((s) & GENPHY_10_100) << 5)
#define GENPHY_ESTATUS(r)   (((r) >> 8) & GENPHY_1000)
#define GENPHY_MSSTATUS(r)  (((r) >> 6) & GENPHY_1000)
#define GENPHY_MSCONTROL(s) (((s) & GENPHY_1000) << 4)

static_assert(GENPHY_MSR(MII_MSR_10BASETXHALF) == SUPPORTED_10BASET_HALF &&
              GENPHY_MSR(MII_MSR_100BASETXFULL) == SUPPORTED_100BASET_FULL,
              "MSR layout");
static_assert(GENPHY_LPA(MII_LPA_10BASETXHALF) == SUPPORTED_10BASET_HALF &&
              GENPHY_LPA(MII_LPA_100BASETXFULL) == SUPPORTED_100BASET_FULL,
              "LPA layout");
static_assert(GENPHY_ADV(SUPPORTED_10BASET_HALF) ==
              MII_ADVERTISE_10BASETXHALF &&
              GENPHY_ADV(SUPPORTED_100BASET_FULL) ==
              MII_ADVERTISE_100BASETXFULL, "ADVERTISE layout");
static_assert(GENPHY_ESTATUS(MII_ESTATUS_1000BASETHALF) ==
              SUPPORTED_1000BASET_HALF &&
              GENPHY_ESTATUS(MII_ESTATUS_1000BASETFULL) ==
              SUPPORTED_1000BASET_FULL, "ESTATUS layout");
static_assert(GENPHY_MSSTATUS(MII_MSSTATUS_LP1000BASETHALF) ==
              SUPPORTED_1000BASET_HALF &&
              GENPHY_MSSTATUS(MII_MSSTATUS_LP1000BASETFULL) ==
              SUPPORTED_1000BASET_FULL, "MSSTATUS layout");
static_assert(GENPHY_MSCONTROL(SUPPORTED_1000BASET_HALF) ==
              MII_MSCONTROL_1000BASETHALF &&
              GENPHY_MSCONTROL(SUPPORTED_1000BASET_FULL) ==
              MII_MSCONTROL_1000BASETFULL, "MSCONTROL layout");

/****************************************************************************
 * Public Data
 ****************************************************************************/

const struct phy_driver_s g_genphy_driver =
{
  .name         = "Generic PHY",
  .config_init  = genphy_config_init,
  .config_aneg  = genphy_config_aneg,
  .read_status  = genphy_read_status,
  .config_power = genphy_config_power,
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: genphy_config_init
 *
 * Description:
 *   Read MSR and ESTATUS to determine supported link modes.
 *
 * Input Parameters:
 *   phydev - Pointer to the PHY device structure
 *
 * Returned Value:
 *   OK on success; negated errno on failure.
 *
 ****************************************************************************/

int genphy_config_init(FAR struct phy_device_s *phydev)
{
  int msr;
  int estatus;
  uint32_t supported;

  msr = phy_read(phydev, MII_MSR);
  if (msr < 0)
    {
      return msr;
    }

  supported = GENPHY_MSR(msr);

  if (msr & MII_MSR_ANEGABLE)
    {
      supported |= SUPPORTED_AUTONEG;
    }

  /* Check for extended status register for 1000BASE-T */

  if (msr & MII_MSR_ESTATEN)
    {
      estatus = phy_read(phydev, MII_ESTATUS);
      if (estatus < 0)
        {
          return estatus;
        }

      supported |= GENPHY_ESTATUS(estatus);
    }

  supported |= SUPPORTED_TP | SUPPORTED_MII;

  phydev->supported = supported;
  phydev->advertising = supported;

  return OK;
}

/****************************************************************************
 * Name: genphy_config_aneg
 *
 * Description:
 *   Configure and restart auto-negotiation.
 *
 * Input Parameters:
 *   phydev - Pointer to the PHY device structure
 *
 * Returned Value:
 *   OK on success; negated errno on failure.
 *
 ****************************************************************************/

int genphy_config_aneg(FAR struct phy_device_s *phydev)
{
  uint16_t adv = MII_ADVERTISE_CSMA;
  int ret;

  /* Forced mode: set the speed and duplex mode in MCR.  1000BASE-T
   * needs auto-negotiation.
   */

  if (!phydev->autoneg)
    {
      uint16_t mcr = 0;

      if (phydev->speed == 100)
        {
          mcr |= MII_MCR_SPEED100;
        }
      else if (phydev->speed != 10)
        {
          return -EINVAL;
        }

      if (phydev->duplex == DUPLEX_FULL)
        {
          mcr |= MII_MCR_FULLDPLX;
        }

      return phy_modify(phydev, MII_MCR,
                        MII_MCR_ANENABLE | MII_MCR_SPEED100 |
                        MII_MCR_SPEED1000 | MII_MCR_FULLDPLX, mcr);
    }

  /* Build ADVERTISE register value from advertising bitmask */

  adv |= GENPHY_ADV(phydev->advertising);

  ret = phy_write(phydev, MII_ADVERTISE, adv);
  if (ret < 0)
    {
      return ret;
    }

  /* Write 1000BASE-T advertisement if supported */

  if (phydev->supported & GENPHY_1000)
    {
      ret = phy_write(phydev, MII_MSCONTROL,
                      GENPHY_MSCONTROL(phydev->advertising));
      if (ret < 0)
        {
          return ret;
        }
    }

  /* Restart auto-negotiation: set ANENABLE and ANRESTART in MCR */

  return phy_modify(phydev, MII_MCR,
                    MII_MCR_ANENABLE | MII_MCR_ANRESTART,
                    MII_MCR_ANENABLE | MII_MCR_ANRESTART);
}

/****************************************************************************
 * Name: genphy_read_status
 *
 * Description:
 *   Read PHY link status, speed, and duplex from MII registers.
 *
 * Input Parameters:
 *   phydev - Pointer to the PHY device structure
 *
 * Returned Value:
 *   OK on success; negated errno on failure.
 *
 ****************************************************************************/

int genphy_read_status(FAR struct phy_device_s *phydev)
{
  int msr;
  int lpa;
  int msstatus;
  int mcr;
  uint32_t common;
  int bit;

  /* Read MSR twice - link status is latched low */

  msr = phy_read(phydev, MII_MSR);
  if (msr < 0)
    {
      return msr;
    }

  msr = phy_read(phydev, MII_MSR);
  if (msr < 0)
    {
      return msr;
    }

  phydev->link = !!(msr & MII_MSR_LINKSTATUS);

  /* Forced mode: the speed and duplex mode are the ones set in MCR */

  if (!phydev->autoneg)
    {
      mcr = phy_read(phydev, MII_MCR);
      if (mcr < 0)
        {
          return mcr;
        }

      phydev->speed  = (mcr & MII_MCR_SPEED100) ? 100 : 10;
      phydev->duplex = (mcr & MII_MCR_FULLDPLX) ? DUPLEX_FULL : DUPLEX_HALF;
      return OK;
    }

  if ((msr & MII_MSR_ANEGCOMPLETE) == 0)
    {
      phydev->link = false;
    }

  if (!phydev->link)
    {
      phydev->speed = 0;
      phydev->duplex = DUPLEX_UNKNOWN;
      return OK;
    }

  /* Read link partner ability */

  lpa = phy_read(phydev, MII_LPA);
  if (lpa < 0)
    {
      return lpa;
    }

  phydev->lp_advertising = GENPHY_LPA(lpa);

  /* Check 1000BASE-T if supported */

  if (phydev->supported & GENPHY_1000)
    {
      msstatus = phy_read(phydev, MII_MSSTATUS);
      if (msstatus < 0)
        {
          return msstatus;
        }

      phydev->lp_advertising |= GENPHY_MSSTATUS(msstatus);
    }

  /* Resolve speed and duplex from common capabilities.  The highest
   * common bit is the best mode, odd bits are full duplex.
   */

  common = phydev->advertising & phydev->lp_advertising &
           (GENPHY_10_100 | GENPHY_1000);
  if (common == 0)
    {
      phydev->link = false;
      phydev->speed = 0;
      phydev->duplex = DUPLEX_UNKNOWN;
      return OK;
    }

  for (bit = 5; (common & (1 << bit)) == 0; bit--)
    {
    }

  phydev->speed = bit >= 4 ? 1000 : bit >= 2 ? 100 : 10;
  phydev->duplex = (bit & 1) ? DUPLEX_FULL : DUPLEX_HALF;

  return OK;
}

/****************************************************************************
 * Name: genphy_config_power
 *
 * Description:
 *   Power the PHY up or down via the power-down bit in MCR.
 *
 * Input Parameters:
 *   phydev - Pointer to the PHY device structure
 *   enable - true to power up (clear PDOWN); false to power down (set PDOWN)
 *
 * Returned Value:
 *   OK on success; negated errno on failure.
 *
 ****************************************************************************/

int genphy_config_power(FAR struct phy_device_s *phydev, bool enable)
{
  return phy_modify(phydev, MII_MCR, MII_MCR_PDOWN,
                    enable ? 0 : MII_MCR_PDOWN);
}
