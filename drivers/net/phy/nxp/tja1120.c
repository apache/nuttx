/****************************************************************************
 * drivers/net/phy/nxp/tja1120.c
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
#include <debug.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <nuttx/clock.h>
#include <nuttx/signal.h>
#include <nuttx/net/phy.h>
#include <nuttx/net/mii.h>
#include <nuttx/net/nxp_phy.h>
#include <nuttx/ethtool.h>

#include "phy.h"
#include "tja1120.h"
#include "tja1120_fw.h"

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int tja1120_config_init(FAR struct phy_device_s *phydev);
static int tja1120_read_status(FAR struct phy_device_s *phydev);
static int tja1120_config_intr(FAR struct phy_device_s *phydev, bool enable);
static int tja1120_handle_interrupt(FAR struct phy_device_s *phydev);

static int tja1120_write_seq(FAR struct phy_device_s *phydev,
                             FAR const struct tja1120_mmd_reg_s *seq,
                             size_t count);
static int tja1120_soft_reset(FAR struct phy_device_s *phydev);
static int tja1120_config_enable(FAR struct phy_device_s *phydev);
static int tja1120_errata(FAR struct phy_device_s *phydev);
static int tja1120_start_op(FAR struct phy_device_s *phydev);
static void tja1120_log_fusa(FAR struct phy_device_s *phydev);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct phy_driver_s g_tja1120_driver =
{
  .name             = "NXP TJA1120 1000BASE-T1",
  .phy_id           = TJA1120_PHY_ID,
  .phy_id_mask      = TJA1120_PHY_ID_MASK,
  .config_init      = tja1120_config_init,
  .config_aneg      = NULL,
  .read_status      = tja1120_read_status,
  .config_intr      = tja1120_config_intr,
  .handle_interrupt = tja1120_handle_interrupt,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tja1120_write_seq
 *
 * Description:
 *   Write an MMD register sequence.
 *
 ****************************************************************************/

static int tja1120_write_seq(FAR struct phy_device_s *phydev,
                             FAR const struct tja1120_mmd_reg_s *seq,
                             size_t count)
{
  size_t i;
  int ret;

  for (i = 0; i < count; i++)
    {
      ret = phy_write_mmd(phydev, seq[i].devad, seq[i].reg,
                          seq[i].value);
      if (ret < 0)
        {
          return ret;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: tja1120_soft_reset
 *
 * Description:
 *   Reset the device through DEVICE_CONTROL.DEVICE_RESET and wait for the
 *   reset bit to clear.
 *
 ****************************************************************************/

static int tja1120_soft_reset(FAR struct phy_device_s *phydev)
{
  uint32_t elapsed;
  int val;
  int ret;

  ret = phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                      TJA1120_DEVICE_CONTROL, TJA1120_DEVCTRL_RESET);
  if (ret < 0)
    {
      return ret;
    }

  nxsig_usleep(TJA1120_RESET_SETTLE_US);

  for (elapsed = 0; elapsed < TJA1120_RESET_TIMEOUT_US;
       elapsed += TJA1120_RESET_POLL_US)
    {
      val = phy_read_mmd(phydev, TJA1120_MMD_VEND1,
                         TJA1120_DEVICE_CONTROL);
      if (val < 0)
        {
          return val;
        }

      if ((val & TJA1120_DEVCTRL_RESET) == 0)
        {
          return OK;
        }

      nxsig_usleep(TJA1120_RESET_POLL_US);
    }

  nerr("ERROR: TJA1120 device reset timed out\n");
  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: tja1120_config_enable
 *
 * Description:
 *   Unlock the global, port, PHY and port-infrastructure configuration
 *   registers.
 *
 ****************************************************************************/

static int tja1120_config_enable(FAR struct phy_device_s *phydev)
{
  int ret;

  ret = phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                      TJA1120_DEVICE_CONTROL,
                      TJA1120_DEVCTRL_GLOBAL_EN |
                      TJA1120_DEVCTRL_SUPER_EN);
  if (ret < 0)
    {
      return ret;
    }

  nxsig_usleep(TJA1120_CONFIG_ENABLE_US);

  ret = phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                      TJA1120_PORT_CONTROL, TJA1120_CONFIG_EN);
  if (ret < 0)
    {
      return ret;
    }

  ret = phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                      TJA1120_PHY_CONTROL, TJA1120_CONFIG_EN);
  if (ret < 0)
    {
      return ret;
    }

  return phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                       TJA1120_PORT_INFRA_CTRL, TJA1120_CONFIG_EN);
}

/****************************************************************************
 * Name: tja1120_errata
 *
 * Description:
 *   Apply the TJA1120/TJA1121 ES errata sequences when the sample type and
 *   silicon version match.  Production parts return early.
 *
 ****************************************************************************/

static int tja1120_errata(FAR struct phy_device_s *phydev)
{
  bool macsec;
  bool sgmii;
  int silicon;
  int sample;
  int abil;
  int id3;
  int ret;

  id3 = phy_read_mmd(phydev, TJA1120_MMD_VEND1, TJA1120_DEVICE_ID3);
  if (id3 < 0)
    {
      return id3;
    }

  sample = TJA1120_ID3_SAMPLE_TYPE(id3);
  if (sample != TJA1120_SAMPLE_TYPE_ES)
    {
      return OK;
    }

  silicon = TJA1120_ID3_SILICON(id3);

  abil = phy_read_mmd(phydev, TJA1120_MMD_VEND1,
                      TJA1120_PORT_ABILITIES);
  if (abil < 0)
    {
      return abil;
    }

  macsec = (abil & TJA1120_ABIL_MACSEC) != 0;
  sgmii  = (abil & TJA1120_ABIL_SGMII) != 0;

  if ((!macsec && silicon == 2) || (macsec && silicon == 1))
    {
      if (macsec)
        {
          ret = tja1120_write_seq(phydev, g_tja1120_errata_macsec,
                                  g_tja1120_errata_macsec_len);
        }
      else
        {
          ret = tja1120_write_seq(phydev, g_tja1120_errata_nomacsec,
                                  g_tja1120_errata_nomacsec_len);
        }

      if (ret < 0)
        {
          return ret;
        }

      if (sgmii)
        {
          ret = phy_modify_mmd(phydev, TJA1120_MMD_VEND1,
                               TJA1120_SGMII_BASIC_CTRL,
                               TJA1120_SGMII_LPM, TJA1120_SGMII_LPM);
          if (ret < 0)
            {
              return ret;
            }

          ret = phy_modify_mmd(phydev, TJA1120_MMD_VEND1,
                               TJA1120_SGMII_BASIC_CTRL,
                               TJA1120_SGMII_LPM, 0);
          if (ret < 0)
            {
              return ret;
            }
        }
    }

  return OK;
}

/****************************************************************************
 * Name: tja1120_start_op
 *
 * Description:
 *   Exit STANDBY and start PHY operation.
 *
 ****************************************************************************/

static int tja1120_start_op(FAR struct phy_device_s *phydev)
{
  return phy_modify_mmd(phydev, TJA1120_MMD_VEND1, TJA1120_PHY_CONTROL,
                        TJA1120_PHYCTRL_START_OP,
                        TJA1120_PHYCTRL_START_OP);
}

/****************************************************************************
 * Name: tja1120_log_fusa
 *
 * Description:
 *   Report the global functional-safety check result.  DEV_BOOT_DONE only
 *   says the check completed; PASS/FAIL lives in GLOBAL_FUSA_STATUS.
 *
 ****************************************************************************/

static void tja1120_log_fusa(FAR struct phy_device_s *phydev)
{
  int fusa;
  int check;

  fusa = phy_read_mmd(phydev, TJA1120_MMD_VEND1,
                      TJA1120_GLOBAL_FUSA_STATUS);
  if (fusa < 0)
    {
      return;
    }

  check = (fusa & TJA1120_FUSA_MASK) >> TJA1120_FUSA_SHIFT;

  switch (check)
    {
      case TJA1120_FUSA_PASS:
        ninfo("TJA1120 global FuSa check: PASS\n");
        break;

      case TJA1120_FUSA_FAIL:
        nerr("ERROR: TJA1120 global FuSa check: FAIL\n");
        break;

      default:
        nwarn("WARNING: TJA1120 global FuSa check: 0x%x\n", check);
        break;
    }
}

/****************************************************************************
 * Name: tja1120_config_init
 *
 * Description:
 *   Initialize the TJA1120: soft reset, configuration unlock, optional
 *   SJA1110 workaround, ES errata, autonomous operation and start.
 *
 ****************************************************************************/

static int tja1120_config_init(FAR struct phy_device_s *phydev)
{
  int ret;

  ret = tja1120_soft_reset(phydev);
  if (ret < 0)
    {
      nerr("ERROR: TJA1120 soft reset failed: %d\n", ret);
      return ret;
    }

  ret = tja1120_config_enable(phydev);
  if (ret < 0)
    {
      nerr("ERROR: TJA1120 config enable failed: %d\n", ret);
      return ret;
    }

#ifdef CONFIG_NET_PHY_NXP_TJA1120_SJA1110_WA
  ret = tja1120_write_seq(phydev, g_tja1120_sja1110_unlock,
                          g_tja1120_sja1110_unlock_len);
  if (ret < 0)
    {
      nerr("ERROR: TJA1120 SJA1110 unlock failed: %d\n", ret);
      return ret;
    }
#endif

  ret = tja1120_errata(phydev);
  if (ret < 0)
    {
      nerr("ERROR: TJA1120 errata failed: %d\n", ret);
      return ret;
    }

  /* Let the PHY proceed to Normal mode autonomously after wake-up. */

  ret = phy_modify_mmd(phydev, TJA1120_MMD_VEND1, TJA1120_PHY_CONFIG,
                       TJA1120_PHYCFG_AUTO, TJA1120_PHYCFG_AUTO);
  if (ret < 0)
    {
      return ret;
    }

  phydev->supported   = SUPPORTED_1000BASET1_FULL |
                        SUPPORTED_TP | SUPPORTED_MII;
  phydev->advertising = phydev->supported;
  phydev->autoneg     = false;

#ifdef CONFIG_NET_PHY_NXP_TJA1120_START_OP
  ret = tja1120_start_op(phydev);
  if (ret < 0)
    {
      nerr("ERROR: TJA1120 start operation failed: %d\n", ret);
      return ret;
    }
#endif

  ninfo("TJA1120 configured: supported=0x%08" PRIx32 "\n",
        phydev->supported);
  return OK;
}

/****************************************************************************
 * Name: tja1120_read_status
 *
 * Description:
 *   Read PCS_STATUS1 twice (link status is latched-low) and report the
 *   fixed 1000BASE-T1 full-duplex link.
 *
 ****************************************************************************/

static int tja1120_read_status(FAR struct phy_device_s *phydev)
{
  int val;

  val = phy_read_mmd(phydev, TJA1120_MMD_PCS, TJA1120_PCS_STATUS1);
  if (val < 0)
    {
      return val;
    }

  val = phy_read_mmd(phydev, TJA1120_MMD_PCS, TJA1120_PCS_STATUS1);
  if (val < 0 || val == 0xffff)
    {
      return -EIO;
    }

  phydev->link = (val & TJA1120_PCS_LINK_STATUS) != 0;

  if (phydev->link)
    {
      phydev->speed  = 1000;
      phydev->duplex = DUPLEX_FULL;
    }
  else
    {
      phydev->speed  = 0;
      phydev->duplex = DUPLEX_UNKNOWN;
    }

  return OK;
}

/****************************************************************************
 * Name: tja1120_config_intr
 *
 * Description:
 *   Enable or disable the PHY interrupt output.  Both the link-status source
 *   and the device-level DEV_BOOT_DONE source are managed, matching Linux.
 *
 ****************************************************************************/

static int tja1120_config_intr(FAR struct phy_device_s *phydev, bool enable)
{
  int ret;

  if (enable)
    {
      /* The functional category is enabled by default; program it again
       * so a cleared register bank cannot mask the link source.
       */

      ret = phy_modify_mmd(phydev, TJA1120_MMD_VEND1,
                           TJA1120_PHY_CAT_IRQ_EN,
                           TJA1120_PHY_CAT_FUNC_EN,
                           TJA1120_PHY_CAT_FUNC_EN);
      if (ret < 0)
        {
          return ret;
        }

      ret = phy_modify_mmd(phydev, TJA1120_MMD_VEND1,
                           TJA1120_GLB_INFRA_IRQ_EN,
                           TJA1120_IRQ_DEV_BOOT_DONE,
                           TJA1120_IRQ_DEV_BOOT_DONE);
      if (ret < 0)
        {
          return ret;
        }

      return phy_modify_mmd(phydev, TJA1120_MMD_VEND1,
                            TJA1120_PHY_IRQ_ENABLES,
                            TJA1120_IRQ_LINK_STATUS,
                            TJA1120_IRQ_LINK_STATUS);
    }

  ret = phy_modify_mmd(phydev, TJA1120_MMD_VEND1,
                       TJA1120_GLB_INFRA_IRQ_EN,
                       TJA1120_IRQ_DEV_BOOT_DONE, 0);
  if (ret < 0)
    {
      return ret;
    }

  ret = phy_modify_mmd(phydev, TJA1120_MMD_VEND1,
                       TJA1120_PHY_IRQ_ENABLES,
                       TJA1120_IRQ_LINK_STATUS, 0);
  if (ret < 0)
    {
      return ret;
    }

  ret = phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                      TJA1120_PHY_IRQ_SOURCES,
                      TJA1120_IRQ_LINK_STATUS);
  if (ret < 0)
    {
      return ret;
    }

  return phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                       TJA1120_GLB_INFRA_IRQ_ACK,
                       TJA1120_IRQ_DEV_BOOT_DONE);
}

/****************************************************************************
 * Name: tja1120_handle_interrupt
 *
 * Description:
 *   Decode and acknowledge the PHY functional interrupts.  Return 1 when a
 *   link-relevant event was seen, 0 for a device-level event, or a negated
 *   errno when the PHY is unreachable.
 *
 ****************************************************************************/

static int tja1120_handle_interrupt(FAR struct phy_device_s *phydev)
{
  uint16_t extra;
  int ackret;
  int status;
  int infra;
  int ret;

  status = phy_read_mmd(phydev, TJA1120_MMD_VEND1,
                        TJA1120_PHY_IRQ_STATUS);
  if (status < 0 || status == 0xffff)
    {
      return -EIO;
    }

  ret = 0;

  if ((status & TJA1120_IRQ_LINK_STATUS) != 0)
    {
      ackret = phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                             TJA1120_PHY_IRQ_SOURCES,
                             TJA1120_IRQ_LINK_STATUS);
      if (ackret < 0)
        {
          return ackret;
        }

      ret = 1;
    }

  /* Acknowledge any unexpected enabled source so INT_N is released. */

  extra = status & TJA1120_IRQ_ALL & ~TJA1120_IRQ_LINK_STATUS;
  if (extra != 0)
    {
      nwarn("WARNING: TJA1120 unexpected IRQ status: 0x%04x\n", status);
      ackret = phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                             TJA1120_PHY_IRQ_SOURCES, extra);
      if (ackret < 0)
        {
          return ackret;
        }
    }

  /* DEV_BOOT_DONE is a device-level event: acknowledge it but do not
   * trigger a link re-read.
   */

  infra = phy_read_mmd(phydev, TJA1120_MMD_VEND1,
                       TJA1120_GLB_INFRA_IRQ_STAT);
  if (infra < 0 || infra == 0xffff)
    {
      nwarn("WARNING: TJA1120 infra IRQ read failed: %d\n", infra);
      return infra < 0 ? infra : -EIO;
    }

  if ((infra & TJA1120_IRQ_DEV_BOOT_DONE) != 0)
    {
      ackret = phy_write_mmd(phydev, TJA1120_MMD_VEND1,
                             TJA1120_GLB_INFRA_IRQ_ACK,
                             TJA1120_IRQ_DEV_BOOT_DONE);
      if (ackret < 0)
        {
          return ackret;
        }

      tja1120_log_fusa(phydev);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tja1120_register
 *
 * Description:
 *   Register the TJA1120 PHY driver with the phylib framework.
 *
 ****************************************************************************/

int tja1120_register(void)
{
  return phy_driver_register(&g_tja1120_driver);
}
