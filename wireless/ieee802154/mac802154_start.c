/****************************************************************************
 * wireless/ieee802154/mac802154_start.c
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

#include <stdlib.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>
#include <string.h>

#include "mac802154.h"
#include "mac802154_internal.h"

#include <nuttx/wireless/ieee802154/ieee802154_mac.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_req_start
 *
 * Description:
 *   The MLME-START.request primitive makes a request for the device to start
 *   using a new superframe configuration. Confirmation is returned
 *   via the struct mac802154_maccb_s->conf_start callback.
 *
 ****************************************************************************/

int mac802154_req_start(MACHANDLE mac,
                        FAR struct ieee802154_start_req_s *req)
{
  FAR struct ieee802154_privmac_s *priv =
    (FAR struct ieee802154_privmac_s *)mac;
  struct ieee802154_superframespec_s sfspec;
  union ieee802154_attr_u chan;
  uint8_t panid[IEEE802154_PANIDSIZE];
  uint8_t addrmode;
  uint8_t devmode;
  int ret;

  /* Get exclusive access to the MAC */

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* When the CoordRealignment parameter is set to TRUE, the coordinator
   * attempts to transmit a coordinator realignment command frame as
   * described in 5.1.2.3.2. If the transmission of the coordinator
   * realignment command fails due to a channel access failure, the MLME
   * will not make any changes to the superframe configuration. (i.e., no
   * PIB attributes will be changed).  If the coordinator realignment
   * command is successfully transmitted, the MLME updates the PIB
   * attributes BeaconOrder, SuperframeOrder, PANId, ChannelPage, and
   * ChannelNumber parameters. [1] pg. 106
   */

  if (req->coordrealign)
    {
      /* TODO: Finish the realignment functionality */

      ret = -ENOTTY;
      goto errout;
    }

  /* Check the parameters before any PIB attribute is changed.  The
   * SuperframeOrder range is 0 to BeaconOrder or 15 (IEEE 802.15.4-2003
   * 7.1.14.1.1).  A beacon start of a coordinator that is not the PAN
   * coordinator, at StartTime, is not supported.
   */

  if (req->beaconorder > 15 ||
      (req->beaconorder < 15 && req->superframeorder > req->beaconorder &&
       req->superframeorder != 15))
    {
      ret = -EINVAL;
      goto errout;
    }

  if (req->beaconorder < 15 && !req->pancoord)
    {
      ret = -ENOTTY;
      goto errout;
    }

  /* Keep the PIB attributes changed below, the start of a beacon-enabled
   * PAN can still fail.
   */

  IEEE802154_PANIDCOPY(panid, priv->addr.panid);
  priv->radio->getattr(priv->radio, IEEE802154_ATTR_PHY_CHAN, &chan);
  addrmode = priv->addr.mode;
  devmode  = priv->devmode;
  memcpy(&sfspec, &priv->sfspec, sizeof(struct ieee802154_superframespec_s));

  /* Set the PANID attribute */

  mac802154_setpanid(priv, req->panid);

  /* Tell the radio layer to set the channel number and channel page */

  priv->radio->setattr(priv->radio,
                       IEEE802154_ATTR_PHY_CHAN,
                       (FAR const union ieee802154_attr_u *)&req->chan);
  priv->radio->setattr(priv->radio,
                       IEEE802154_ATTR_PHY_CURRENT_PAGE,
                       (FAR const union ieee802154_attr_u *)&req->chpage);

  /* The address used in the Source Address field of the beacon frame shall
   * contain the value of macExtendedAddress if macShortAddress is equal to
   * 0xfffe or macShortAddress otherwise. [1] pg. 32
   */

  if (IEEE802154_SADDRCMP(priv->addr.saddr, &IEEE802154_SADDR_BCAST))
    {
      priv->addr.mode = IEEE802154_ADDRMODE_EXTENDED;
    }
  else
    {
      priv->addr.mode = IEEE802154_ADDRMODE_SHORT;
    }

  /* Set the beacon order */

  priv->sfspec.beaconorder = req->beaconorder;

  /* The SuperframeOrder parameter is ignored if macBeaconOrder is 15 and
   * macSuperframeOrder is set to 15 too (IEEE 802.15.4-2003 7.1.14.1.3).
   */

  if (priv->sfspec.beaconorder < 15)
    {
      /* Set the superframe order */

      priv->sfspec.sforder = req->superframeorder;
    }
  else
    {
      priv->sfspec.sforder = 15;
    }

  if (req->pancoord)
    {
      mac802154_setdevmode(priv, IEEE802154_DEVMODE_PANCOORD);
    }
  else
    {
      mac802154_setdevmode(priv, IEEE802154_DEVMODE_COORD);
    }

  priv->sfspec.pancoord = req->pancoord;

  if (priv->sfspec.beaconorder < 15)
    {
      /* If the BeaconOrder parameter is less than 15, the MLME sets
       * macBattLifeExt to the value of the BatteryLifeExtension parameter.
       * If the BeaconOrder parameter equals 15, the value of the
       * BatteryLifeExtension parameter is ignored.  [1] pg. 106
       */

      priv->sfspec.ble = req->battlifeext;

      /* For now we just set the CAP Slot to 15 */

      priv->sfspec.final_capslot = 15;

      /* If the PAN coordinator parameter is set to TRUE, the MLME ignores
       * the StartTime parameter and begins beacon transmissions immediately.
       */

      /* Update the beacon frame to start sending */

      mac802154_updatebeacon(priv);

      /* Tell the radio to start transmitting beacon frames.  If it
       * cannot, the superframe, device mode, address mode, channel and
       * PAN ID are restored.
       */

      ret = priv->radio->beaconstart(priv->radio, &priv->sfspec,
                                     &priv->beaconframe[priv->bf_ind]);
      if (ret < 0)
        {
          memcpy(&priv->sfspec, &sfspec,
                 sizeof(struct ieee802154_superframespec_s));
          mac802154_setdevmode(priv, devmode);
          priv->addr.mode = addrmode;
          priv->radio->setattr(priv->radio, IEEE802154_ATTR_PHY_CHAN,
                               &chan);
          mac802154_setpanid(priv, panid);
          goto errout;
        }
    }

  nxmutex_unlock(&priv->lock);
  return OK;

errout:
  nxmutex_unlock(&priv->lock);
  return ret;
}
