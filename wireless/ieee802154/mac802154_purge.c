/****************************************************************************
 * wireless/ieee802154/mac802154_purge.c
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

#include "mac802154.h"
#include "mac802154_internal.h"

#include <nuttx/wireless/ieee802154/ieee802154_mac.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_req_purge
 *
 * Description:
 *   The MCPS-PURGE.request primitive allows the next higher layer to purge
 *   an MSDU from the transaction queue.
 *
 *   NOTE: The standard specifies that confirmation should be indicated via
 *   the asynchronous MCPS-PURGE.confirm primitive.  However, in our
 *   implementation we synchronously return the status from the request.
 *   Therefore, we merge the functionality of the MCPS-PURGE.request and
 *   MCPS-PURGE.confirm primitives together.
 *
 * Returned Value:
 *   IEEE802154_STATUS_SUCCESS or IEEE802154_STATUS_INVALID_HANDLE
 *   (IEEE 802.15.4-2003 7.1.1.4.3),
 *   a negated errno value on failure.
 *
 ****************************************************************************/

int mac802154_req_purge(MACHANDLE mac, uint8_t msdu_handle)
{
  FAR struct ieee802154_privmac_s *priv =
    (FAR struct ieee802154_privmac_s *)mac;
  FAR struct ieee802154_txdesc_s *txdesc;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* The transaction queue holds the indirect transactions */

  txdesc = (FAR struct ieee802154_txdesc_s *)sq_peek(&priv->indirect_queue);
  while (txdesc != NULL)
    {
      if (txdesc->frametype == IEEE802154_FRAME_DATA &&
          txdesc->conf->handle == msdu_handle)
        {
          break;
        }

      txdesc = (FAR struct ieee802154_txdesc_s *)
                 sq_next((FAR sq_entry_t *)txdesc);
    }

  if (txdesc == NULL)
    {
      nxmutex_unlock(&priv->lock);
      return IEEE802154_STATUS_INVALID_HANDLE;
    }

  sq_rem((FAR sq_entry_t *)txdesc, &priv->indirect_queue);

  mac802154_txdesc_free(priv, txdesc);

  if (priv->sfspec.beaconorder < 15)
    {
      priv->beaconupdate = true;
    }

  nxmutex_unlock(&priv->lock);
  return IEEE802154_STATUS_SUCCESS;
}
