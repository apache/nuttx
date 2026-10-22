/****************************************************************************
 * wireless/ieee802154/mac802154_orphan.c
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

#include <nuttx/mm/iob.h>

#include "mac802154.h"
#include "mac802154_internal.h"
#include "mac802154_orphan.h"

#include <nuttx/wireless/ieee802154/ieee802154_mac.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_realignstatus
 *
 * Description:
 *   Report the result of a coordinator realignment to an orphaned device
 *   with MLME-COMM-STATUS.indication.
 *
 * Assumptions:
 *   Called with the MAC locked.
 *
 ****************************************************************************/

static void
mac802154_realignstatus(FAR struct ieee802154_privmac_s *priv,
                        FAR struct ieee802154_primitive_s *primitive,
                        enum ieee802154_status_e status,
                        FAR const uint8_t *orphan_addr)
{
  FAR struct ieee802154_commstatus_ind_s *ind = &primitive->u.commstatusind;

  memset(ind, 0, sizeof(struct ieee802154_commstatus_ind_s));

  primitive->type = IEEE802154_PRIMITIVE_IND_COMMSTATUS;
  ind->status = status;

  ind->src_addr.mode = IEEE802154_ADDRMODE_EXTENDED;
  IEEE802154_PANIDCOPY(ind->src_addr.panid, priv->addr.panid);
  IEEE802154_EADDRCOPY(ind->src_addr.eaddr, priv->addr.eaddr);

  ind->dest_addr.mode = IEEE802154_ADDRMODE_EXTENDED;
  IEEE802154_PANIDCOPY(ind->dest_addr.panid, IEEE802154_PANID_UNSPEC);
  IEEE802154_EADDRCOPY(ind->dest_addr.eaddr, orphan_addr);

  mac802154_notify(priv, primitive);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_resp_orphan
 *
 * Description:
 *   The MLME-ORPHAN.response primitive allows the next higher layer of a
 *   coordinator to respond to the MLME-ORPHAN.indication primitive.
 *   The result is reported with MLME-COMM-STATUS.indication.
 *
 ****************************************************************************/

int mac802154_resp_orphan(MACHANDLE mac,
                          FAR struct ieee802154_orphan_resp_s *resp)
{
  FAR struct ieee802154_privmac_s *priv =
    (FAR struct ieee802154_privmac_s *)mac;
  FAR struct ieee802154_txdesc_s *txdesc;
  union ieee802154_attr_u chan;
  FAR struct iob_s *iob;
  int ret;

  /* The primitive is ignored for a device that is not associated
   * (IEEE 802.15.4-2003 7.1.8.2.3)
   */

  if (!resp->assoc_member)
    {
      return OK;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Only a coordinator realigns a device */

  if (priv->devmode == IEEE802154_DEVMODE_ENDPOINT)
    {
      mac802154_realignstatus(priv, ieee802154_primitive_allocate(),
                              IEEE802154_STATUS_INVALID_PARAMETER,
                              resp->orphan_addr);
      nxmutex_unlock(&priv->lock);
      return OK;
    }

  iob = iob_alloc(false);
  DEBUGASSERT(iob != NULL);

  ret = mac802154_txdesc_alloc(priv, &txdesc);
  if (ret < 0)
    {
      /* The MAC is unlocked on failure */

      iob_free(iob);
      return ret;
    }

  /* Coordinator realignment command to an orphaned device
   * (IEEE 802.15.4-2003 7.3.2.5)
   */

  iob->io_data[0] = 0;
  iob->io_data[1] = 0;
  IEEE802154_SETACKREQ(iob->io_data, 0);
  IEEE802154_SETFTYPE(iob->io_data, 0, IEEE802154_FRAME_COMMAND);
  IEEE802154_SETDADDRMODE(iob->io_data, 0, IEEE802154_ADDRMODE_EXTENDED);
  IEEE802154_SETSADDRMODE(iob->io_data, 0, IEEE802154_ADDRMODE_EXTENDED);
  iob->io_len = 2;

  iob->io_data[iob->io_len++] = priv->dsn++;

  mac802154_putpanid(iob, IEEE802154_PANID_UNSPEC);
  mac802154_puteaddr(iob, resp->orphan_addr);
  mac802154_putpanid(iob, priv->addr.panid);
  mac802154_puteaddr(iob, priv->addr.eaddr);

  iob->io_data[iob->io_len++] = IEEE802154_CMD_COORD_REALIGN;

  mac802154_putpanid(iob, priv->addr.panid);
  mac802154_putsaddr(iob, priv->addr.saddr);
  priv->radio->getattr(priv->radio, IEEE802154_ATTR_PHY_CHAN, &chan);
  iob->io_data[iob->io_len++] = chan.phy.chan;
  mac802154_putsaddr(iob, resp->short_addr);

  txdesc->frame = iob;
  txdesc->frametype = IEEE802154_FRAME_COMMAND;
  txdesc->ackreq = true;

  txdesc->destaddr.mode = IEEE802154_ADDRMODE_EXTENDED;
  IEEE802154_PANIDCOPY(txdesc->destaddr.panid, IEEE802154_PANID_UNSPEC);
  IEEE802154_EADDRCOPY(txdesc->destaddr.eaddr, resp->orphan_addr);

  sq_addlast((FAR sq_entry_t *)txdesc, &priv->csma_queue);
  nxmutex_unlock(&priv->lock);

  priv->radio->txnotify(priv->radio, false);
  return OK;
}

/****************************************************************************
 * Internal MAC Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_txdone_realign
 *
 * Description:
 *   Report the transmission of the coordinator realignment command to an
 *   orphaned device with MLME-COMM-STATUS.indication.
 *
 * Assumptions:
 *   Called with the MAC locked.
 *
 ****************************************************************************/

void mac802154_txdone_realign(FAR struct ieee802154_privmac_s *priv,
                              FAR struct ieee802154_txdesc_s *txdesc)
{
  enum ieee802154_status_e status = txdesc->conf->status;

  mac802154_realignstatus(priv, mac802154_txdesc_takeconf(txdesc), status,
                          txdesc->destaddr.eaddr);
}

/****************************************************************************
 * Name: mac802154_rx_orphannot
 *
 * Description:
 *   Function called from the generic RX Frame worker to handle the
 *   reception of an Orphan Notification MAC command frame.
 *
 ****************************************************************************/

void mac802154_rx_orphannot(FAR struct ieee802154_privmac_s *priv,
                            FAR struct ieee802154_data_ind_s *ind)
{
  FAR struct ieee802154_primitive_s *primitive;

  /* The source address is extended (IEEE 802.15.4-2003 7.3.2.3.1) */

  if (ind->src.mode != IEEE802154_ADDRMODE_EXTENDED)
    {
      return;
    }

  nxmutex_lock(&priv->lock);

  /* Only a coordinator issues MLME-ORPHAN.indication */

  if (priv->devmode == IEEE802154_DEVMODE_ENDPOINT)
    {
      nxmutex_unlock(&priv->lock);
      return;
    }

  primitive = ieee802154_primitive_allocate();
  primitive->type = IEEE802154_PRIMITIVE_IND_ORPHAN;
  IEEE802154_EADDRCOPY(primitive->u.orphanind.orphan_addr, ind->src.eaddr);

  mac802154_notify(priv, primitive);
  nxmutex_unlock(&priv->lock);
}
