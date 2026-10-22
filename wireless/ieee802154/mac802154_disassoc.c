/****************************************************************************
 * wireless/ieee802154/mac802154_disassoc.c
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
#include "mac802154_disassoc.h"

#include <nuttx/wireless/ieee802154/ieee802154_mac.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_leavepan
 *
 * Description:
 *   Remove all references to the PAN (IEEE 802.15.4-2006 7.5.3.2).
 *
 * Assumptions:
 *   Called with the MAC locked.
 *
 ****************************************************************************/

static void mac802154_leavepan(FAR struct ieee802154_privmac_s *priv)
{
  priv->isassoc = false;
  mac802154_resetpanaddr(priv);
}

/****************************************************************************
 * Name: mac802154_disassocconf
 *
 * Description:
 *   Notify the next higher layer of the MLME-DISASSOCIATE.confirm.
 *
 * Assumptions:
 *   Called with the MAC locked.
 *
 ****************************************************************************/

static void
mac802154_disassocconf(FAR struct ieee802154_privmac_s *priv,
                       FAR struct ieee802154_primitive_s *primitive,
                       enum ieee802154_status_e status,
                       FAR const struct ieee802154_addr_s *dev_addr)
{
  primitive->type = IEEE802154_PRIMITIVE_CONF_DISASSOC;
  primitive->u.disassocconf.status = status;
  memcpy(&primitive->u.disassocconf.dev_addr, dev_addr,
         sizeof(struct ieee802154_addr_s));

  mac802154_notify(priv, primitive);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_req_disassociate
 *
 * Description:
 *   The MLME-DISASSOCIATE.request primitive is used by an associated device
 *   to notify the coordinator of its intent to leave the PAN. It is also
 *   used by the coordinator to instruct an associated device to leave the
 *   PAN.
 *   Confirmation is returned via the MLME-DISASSOCIATE.confirm primitive.
 *
 ****************************************************************************/

int mac802154_req_disassociate(MACHANDLE mac,
                               FAR struct ieee802154_disassoc_req_s *req)
{
  FAR struct ieee802154_privmac_s *priv =
    (FAR struct ieee802154_privmac_s *)mac;
  FAR struct ieee802154_txdesc_s *txdesc;
  FAR struct iob_s *iob;
  bool tocoord;
  int ret;

  /* The DeviceAddress is a short or an extended address (IEEE
   * 802.15.4-2006 7.1.4.1.1)
   */

  if (req->dev_addr.mode != IEEE802154_ADDRMODE_SHORT &&
      req->dev_addr.mode != IEEE802154_ADDRMODE_EXTENDED)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* The command goes from an associated device to its coordinator, or
   * from a coordinator to one of its devices.  Otherwise the request is
   * confirmed with INVALID_PARAMETER (IEEE 802.15.4-2006 7.1.4.1.3).
   */

  tocoord = priv->isassoc && mac802154_iscoord(priv, &req->dev_addr);
  if (!IEEE802154_PANIDCMP(req->dev_addr.panid, priv->addr.panid) ||
      (!tocoord && priv->devmode == IEEE802154_DEVMODE_ENDPOINT))
    {
      mac802154_disassocconf(priv, ieee802154_primitive_allocate(),
                             IEEE802154_STATUS_INVALID_PARAMETER,
                             &req->dev_addr);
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

  /* Disassociation notification command (IEEE 802.15.4-2006 7.3.3.1),
   * acknowledged, PAN ID compressed, to the address of the primitive, from
   * the extended address.
   */

  iob->io_data[0] = 0;
  iob->io_data[1] = 0;
  IEEE802154_SETACKREQ(iob->io_data, 0);
  IEEE802154_SETPANIDCOMP(iob->io_data, 0);
  IEEE802154_SETFTYPE(iob->io_data, 0, IEEE802154_FRAME_COMMAND);
  IEEE802154_SETDADDRMODE(iob->io_data, 0, req->dev_addr.mode);
  IEEE802154_SETSADDRMODE(iob->io_data, 0, IEEE802154_ADDRMODE_EXTENDED);
  iob->io_len = 2;

  iob->io_data[iob->io_len++] = priv->dsn++;

  mac802154_putpanid(iob, priv->addr.panid);

  if (req->dev_addr.mode == IEEE802154_ADDRMODE_SHORT)
    {
      mac802154_putsaddr(iob, req->dev_addr.saddr);
    }
  else
    {
      mac802154_puteaddr(iob, req->dev_addr.eaddr);
    }

  mac802154_puteaddr(iob, priv->addr.eaddr);

  iob->io_data[iob->io_len++] = IEEE802154_CMD_DISASSOC_NOT;
  iob->io_data[iob->io_len++] = (uint8_t)req->disassoc_reason;

  txdesc->frame = iob;
  txdesc->frametype = IEEE802154_FRAME_COMMAND;
  txdesc->ackreq = true;

  memcpy(&txdesc->destaddr, &req->dev_addr,
         sizeof(struct ieee802154_addr_s));

  /* A coordinator removing one of its devices may send indirect */

  if (!tocoord && req->tx_indirect)
    {
      mac802154_setupindirect(priv, txdesc);
      nxmutex_unlock(&priv->lock);
      return OK;
    }

  sq_addlast((FAR sq_entry_t *)txdesc, &priv->csma_queue);
  nxmutex_unlock(&priv->lock);

  priv->radio->txnotify(priv->radio, false);
  return OK;
}

/****************************************************************************
 * Internal MAC Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_txdone_disassoc
 *
 * Description:
 *   Handle the end of a disassociation notification command transaction:
 *   transmitted, failed or expired.
 *
 * Assumptions:
 *   Called with the MAC locked.
 *
 ****************************************************************************/

void mac802154_txdone_disassoc(FAR struct ieee802154_privmac_s *priv,
                               FAR struct ieee802154_txdesc_s *txdesc)
{
  enum ieee802154_status_e status = txdesc->conf->status;

  /* A device leaving the PAN is disassociated even without the
   * acknowledgment (IEEE 802.15.4-2006 7.5.3.2).  A command that was never
   * transmitted, CHANNEL_ACCESS_FAILURE, told the coordinator nothing.
   */

  if (mac802154_iscoord(priv, &txdesc->destaddr) &&
      status != IEEE802154_STATUS_CHANNEL_ACCESS_FAILURE)
    {
      mac802154_leavepan(priv);
    }

  mac802154_disassocconf(priv, mac802154_txdesc_takeconf(txdesc), status,
                         &txdesc->destaddr);
}

/****************************************************************************
 * Name: mac802154_rx_disassoc
 *
 * Description:
 *   Function called from the generic RX Frame worker to parse and handle the
 *   reception of a Disassociation Notification MAC command frame.
 *
 ****************************************************************************/

void mac802154_rx_disassoc(FAR struct ieee802154_privmac_s *priv,
                           FAR struct ieee802154_data_ind_s *ind)
{
  FAR struct iob_s *iob = ind->frame;
  FAR struct ieee802154_primitive_s *primitive;
  uint8_t reason;

  /* The source address is always extended (IEEE 802.15.4-2006 7.3.3.1) */

  if (ind->src.mode != IEEE802154_ADDRMODE_EXTENDED ||
      iob->io_offset >= iob->io_len)
    {
      return;
    }

  reason = iob->io_data[iob->io_offset++];

  nxmutex_lock(&priv->lock);

  /* From the coordinator of the device, or else to a coordinator that
   * passes it to the next higher layer, which has the list of associated
   * devices.  The command is ignored otherwise (IEEE 802.15.4-2006
   * 7.5.3.2).
   */

  if (IEEE802154_EADDRCMP(ind->src.eaddr, priv->pandesc.coordaddr.eaddr))
    {
      mac802154_leavepan(priv);
    }
  else if (priv->devmode == IEEE802154_DEVMODE_ENDPOINT)
    {
      nxmutex_unlock(&priv->lock);
      return;
    }

  primitive = ieee802154_primitive_allocate();
  primitive->type = IEEE802154_PRIMITIVE_IND_DISASSOC;
  memcpy(&primitive->u.disassocind.dev_addr, &ind->src,
         sizeof(struct ieee802154_addr_s));
  primitive->u.disassocind.disassoc_reason = reason;

  mac802154_notify(priv, primitive);
  nxmutex_unlock(&priv->lock);
}
