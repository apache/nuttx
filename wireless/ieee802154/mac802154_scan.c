/****************************************************************************
 * wireless/ieee802154/mac802154_scan.c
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
#include "mac802154_scan.h"

#include <nuttx/wireless/ieee802154/ieee802154_mac.h>

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void mac802154_scantimeout(FAR void *arg);
static void mac802154_scannext(FAR struct ieee802154_privmac_s *priv);
static void mac802154_scanchannel(FAR struct ieee802154_privmac_s *priv);

/****************************************************************************
 * Public MAC Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_req_scan
 *
 * Description:
 *   The MLME-SCAN.request primitive is used to initiate a channel scan over
 *   a given list of channels. A device can use a channel scan to measure the
 *   energy on the channel, search for the coordinator with which it
 *   associated, or search for all coordinators transmitting beacon frames
 *   within the POS of the scanning device. Scan results are returned
 *   via MULTIPLE calls to the struct mac802154_maccb_s->conf_scan callback.
 *   This is a difference with the official 802.15.4 specification,
 *   implemented here to save memory.
 *
 ****************************************************************************/

int mac802154_req_scan(MACHANDLE mac, FAR struct ieee802154_scan_req_s *req)
{
  FAR struct ieee802154_privmac_s *priv =
    (FAR struct ieee802154_privmac_s *)mac;
  union ieee802154_attr_u attrval;
  int ret;

  if (req->duration > 15 || req->numchan == 0 || req->numchan > 15 ||
      req->type > IEEE802154_SCANTYPE_ORPHAN)
    {
      ret = -EINVAL;
      goto errout;
    }

  wlinfo("MLME: SCAN.request received\n");

  /* Need to get access to the ops semaphore since operations are serial.
   * This must be done before locking the MAC so that we don't hold the MAC
   */

  ret = nxsem_wait_uninterruptible(&priv->opsem);
  if (ret < 0)
    {
      goto errout;
    }

  /* Get exclusive access to the MAC */

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      nxsem_post(&priv->opsem);
      goto errout;
    }

  priv->curr_op = MAC802154_OP_SCAN;

  /* Copy the request so we have a reference */

  memcpy(&priv->currscan, req, sizeof(struct ieee802154_scan_req_s));
  priv->scanindex = 0;
  priv->scanskip = 0;
  priv->scancmd = NULL;
  priv->npandesc = 0;

  priv->scansymdur = IEEE802154_BASE_SUPERFRAME_DURATION *
                     ((1 << req->duration) + 1);

  /* The channel is restored when the scan ends and beacon transmissions
   * are suspended for the duration of the scan (IEEE 802.15.4-2003
   * 7.5.2.1)
   */

  priv->radio->getattr(priv->radio, IEEE802154_ATTR_PHY_CHAN, &attrval);
  priv->chanbeforescan = attrval.phy.chan;

  if (priv->devmode == IEEE802154_DEVMODE_PANCOORD &&
      priv->sfspec.beaconorder < 15)
    {
      priv->radio->beaconstop(priv->radio);
    }

  switch (req->type)
    {
      case IEEE802154_SCANTYPE_ACTIVE:
      case IEEE802154_SCANTYPE_PASSIVE:
        {
          wlinfo("MLME: Starting %s Scan\n",
                 req->type == IEEE802154_SCANTYPE_ACTIVE ?
                 "Active" : "Passive");

          /* Before commencing an active or passive scan, the MAC sublayer
           * shall store the value of macPANId and then set it to 0xffff for
           * the duration of the scan. This enables the receive filter to
           * accept all beacons rather than just the beacons from its current
           * PAN, as described in 5.1.6.2. On completion of the scan, the MAC
           * sublayer shall restore the value of macPANId to the value stored
           * before the scan began. [1] pg. 24
           */

          IEEE802154_PANIDCOPY(priv->panidbeforescan, priv->addr.panid);
          mac802154_setpanid(priv,
                             (const uint8_t *) & IEEE802154_PANID_UNSPEC);

          /* Set the channel to the first channel in the list */

          mac802154_setchpage(priv, req->chpage);
          mac802154_setchannel(priv, req->channels[priv->scanindex]);
          mac802154_scanchannel(priv);
        }
        break;
      case IEEE802154_SCANTYPE_ED:
        {
          wlinfo("MLME: Starting Energy Scan\n");

          /* Set the channel to the first channel in the list, and trigger an
           * energy detect operation with the radio layer.
           */

          mac802154_setchpage(priv, req->chpage);
          mac802154_setchannel(priv, req->channels[priv->scanindex]);

          /* energydetect() can take the radio lock, which the radio holds
           * while it calls the MAC, so it starts after the MAC is released
           */

          nxmutex_unlock(&priv->lock);
          priv->radio->energydetect(priv->radio, priv->scansymdur);
          return OK;
        }
        break;
      case IEEE802154_SCANTYPE_ORPHAN:
        {
          wlinfo("MLME: Starting Orphan Scan\n");

          mac802154_setchpage(priv, req->chpage);
          mac802154_setchannel(priv, req->channels[priv->scanindex]);
          mac802154_scanchannel(priv);
        }
        break;
    }

  nxmutex_unlock(&priv->lock);
  return OK;

errout:
  return ret;
}

/****************************************************************************
 * Internal MAC Functions
 ****************************************************************************/

void mac802154_scanfinish(FAR struct ieee802154_privmac_s *priv,
                          enum ieee802154_status_e status)
{
  FAR struct ieee802154_primitive_s * primitive;
  FAR struct ieee802154_scan_conf_s *scanconf;
  int i;

  /* The scan can end before the timeout of the current channel, and
   * before its command was sent.  A command already taken by the radio
   * is dropped on its TX done.
   */

  mac802154_timercancel(priv);
  mac802154_oprxdisable(priv);

  if (priv->scancmd != NULL)
    {
      FAR sq_entry_t *entry;

      for (entry = sq_peek(&priv->csma_queue); entry != NULL;
           entry = sq_next(entry))
        {
          if (entry == (FAR sq_entry_t *)priv->scancmd)
            {
              sq_rem(entry, &priv->csma_queue);
              mac802154_txdesc_free(priv, priv->scancmd);
              break;
            }
        }

      priv->scancmd = NULL;
    }

  primitive = ieee802154_primitive_allocate();
  scanconf = &primitive->u.scanconf;

  primitive->type = IEEE802154_PRIMITIVE_CONF_SCAN;
  scanconf->type = priv->currscan.type;
  scanconf->chpage = priv->currscan.chpage;

  if (priv->currscan.type == IEEE802154_SCANTYPE_ED)
    {
      /* "The list of energy measurements, one for each channel searched
       *  during an ED scan. This parameter is null for active, passive,
       *  and orphan scans." [1]
       */

      memcpy(scanconf->edlist,
             priv->edlist,
             sizeof(scanconf->edlist));
      memcpy(scanconf->chlist,
             priv->currscan.channels,
             sizeof(scanconf->chlist));
      scanconf->numresults = priv->currscan.numchan;
    }

  else
    {
      /* "A list of the channels given in the request which were not
       *  scanned. This parameter is not valid for ED scans." [1]
       *  A channel is also not scanned if its scan command was not sent.
       */

      scanconf->numunscanned = 0;
      for (i = 0; i < priv->currscan.numchan; i++)
        {
          if (i >= priv->scanindex || (priv->scanskip & (1 << i)) != 0)
            {
              scanconf->chlist[scanconf->numunscanned++] =
                priv->currscan.channels[i];
            }
        }

      /* "The list of PAN descriptors, one for each beacon found during an
       *  active or passive scan if macAutoRequest is set to TRUE. This
       *  parameter is null for ED and orphan scans or when macAutoRequest
       *  is set to FALSE during an active or passive scan." [1]
       */

      if (priv->currscan.type != IEEE802154_SCANTYPE_ORPHAN && priv->autoreq)
        {
          memcpy(scanconf->pandescs, priv->pandescs,
                 sizeof(struct ieee802154_pandesc_s) * priv->npandesc);
          scanconf->numresults = priv->npandesc;
        }

      if (priv->currscan.type == IEEE802154_SCANTYPE_ACTIVE ||
          priv->currscan.type == IEEE802154_SCANTYPE_PASSIVE)
        {
          /* Reset the PAN ID to the setting before the scan started */

          mac802154_setpanid(priv, priv->panidbeforescan);
        }
    }

  /* Back on the channel before the scan unless a realignment set a new
   * one, then beacon transmissions recommence (7.5.2.1)
   */

  if (priv->currscan.type != IEEE802154_SCANTYPE_ORPHAN ||
      status != IEEE802154_STATUS_SUCCESS)
    {
      mac802154_setchannel(priv, priv->chanbeforescan);
    }

  if (priv->devmode == IEEE802154_DEVMODE_PANCOORD &&
      priv->sfspec.beaconorder < 15)
    {
      mac802154_updatebeacon(priv);
      priv->radio->beaconstart(priv->radio, &priv->sfspec,
                               &priv->beaconframe[priv->bf_ind]);
    }

  scanconf->status = status;

  priv->curr_op = MAC802154_OP_NONE;
  nxsem_post(&priv->opsem);

  mac802154_notify(priv, primitive);
}

/****************************************************************************
 * Name: mac802154_edscan_onresult
 *
 * Description:
 *   Function indirectly called from the radio layer via the radiocb
 *   edresult() call.
 *
 * Returned Value:
 *   true if the energy detect of the next channel must be started, the
 *   caller starts it after releasing the MAC.
 *
 * Assumptions:
 *   Called with the priv mac struct locked
 *
 ****************************************************************************/

bool mac802154_edscan_onresult(FAR struct ieee802154_privmac_s *priv,
                               uint8_t edval)
{
  DEBUGASSERT(priv->curr_op == MAC802154_OP_SCAN &&
              priv->currscan.type == IEEE802154_SCANTYPE_ED);

  /* Copy the energy value into our local list */

  priv->edlist[priv->scanindex] = edval;

  /* If we got here it means we are done scanning that channel */

  priv->scanindex++;

  /* Check to see if this was the last channel to scan */

  if (priv->scanindex == priv->currscan.numchan)
    {
      mac802154_scanfinish(priv, IEEE802154_STATUS_SUCCESS);
      return false;
    }

  /* Continue on with the next channel in the list */

  mac802154_setchannel(priv, priv->currscan.channels[priv->scanindex]);

  /* ...after switching to the channel for a passive scan, the device
   * shall enable its receiver for at most
   * [aBaseSuperframeDuration * (2 * n + 1)],
   * where n is the value of the ScanDuration parameter. [1] pg. 25
   */

  return true;
}

/****************************************************************************
 * Name: mac802154_txdone_scancmd
 *
 * Description:
 *   Handle the transmission of the beacon request command of an active
 *   scan or of the orphan notification command of an orphan scan.
 *
 * Assumptions:
 *   Called with the MAC locked.
 *
 ****************************************************************************/

void mac802154_txdone_scancmd(FAR struct ieee802154_privmac_s *priv,
                              FAR struct ieee802154_txdesc_s *txdesc)
{
  enum ieee802154_status_e status = txdesc->conf->status;

  /* A command of a finished scan is dropped */

  if (txdesc != priv->scancmd)
    {
      return;
    }

  priv->scancmd = NULL;

  if (status == IEEE802154_STATUS_SUCCESS)
    {
      /* The device shall then enable its receiver for at most
       * [aBaseSuperframeDuration * (2n + 1)] symbols, or aResponseWaitTime
       * symbols for an orphan scan (IEEE 802.15.4-2003 7.5.2.1.2,
       * 7.5.2.1.4).
       */

      mac802154_oprxenable(priv);

      if (priv->currscan.type == IEEE802154_SCANTYPE_ORPHAN)
        {
          mac802154_timerstart(priv, priv->resp_waittime *
                               IEEE802154_BASE_SUPERFRAME_DURATION,
                               mac802154_scantimeout);
        }
      else
        {
          mac802154_timerstart(priv, priv->scansymdur,
                               mac802154_scantimeout);
        }
    }
  else
    {
      priv->scanskip |= 1 << priv->scanindex;
      mac802154_scannext(priv);
    }
}

/****************************************************************************
 * Name: mac802154_rx_beaconreq
 *
 * Description:
 *   Function called from the generic RX Frame worker to handle the
 *   reception of a Beacon Request MAC command frame.
 *
 ****************************************************************************/

void mac802154_rx_beaconreq(FAR struct ieee802154_privmac_s *priv,
                            FAR struct ieee802154_data_ind_s *ind)
{
  FAR struct ieee802154_beaconframe_s *beacon;
  FAR struct ieee802154_txdesc_s *txdesc;
  FAR struct iob_s *iob;

  nxmutex_lock(&priv->lock);

  /* A coordinator of a nonbeacon-enabled PAN transmits a single beacon
   * frame using unslotted CSMA-CA, a coordinator of a beacon-enabled PAN
   * ignores the command (IEEE 802.15.4-2003 7.5.2.1.2).  No beacon
   * without a short address (7.5.2.4) or during a scan.
   */

  if (priv->devmode == IEEE802154_DEVMODE_ENDPOINT ||
      priv->curr_op == MAC802154_OP_SCAN ||
      priv->sfspec.beaconorder < 15 ||
      priv->addr.mode == IEEE802154_ADDRMODE_NONE ||
      IEEE802154_SADDRCMP(priv->addr.saddr, IEEE802154_SADDR_UNSPEC))
    {
      nxmutex_unlock(&priv->lock);
      return;
    }

  /* The answer is best effort, the scanning device repeats the request */

  iob = iob_tryalloc(false);
  if (iob == NULL)
    {
      nxmutex_unlock(&priv->lock);
      return;
    }

  if (mac802154_txdesc_tryalloc(priv, &txdesc) < 0)
    {
      iob_free(iob);
      nxmutex_unlock(&priv->lock);
      return;
    }

  /* The radio sets the beacon sequence number */

  mac802154_updatebeacon(priv);
  beacon = &priv->beaconframe[priv->bf_ind];

  memcpy(iob->io_data, beacon->bf_data, beacon->bf_len);
  iob->io_len = beacon->bf_len;

  txdesc->frame = iob;
  txdesc->frametype = IEEE802154_FRAME_BEACON;
  txdesc->ackreq = false;
  txdesc->destaddr.mode = IEEE802154_ADDRMODE_NONE;

  sq_addlast((FAR sq_entry_t *)txdesc, &priv->csma_queue);
  priv->radio->txnotify(priv->radio, false);

  nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Name: mac802154_rx_realign
 *
 * Description:
 *   Function called from the generic RX Frame worker to handle the
 *   reception of a Coordinator Realignment MAC command frame.  It ends an
 *   orphan scan and updates the MAC PIB with the PAN information
 *   (IEEE 802.15.4-2003 7.5.4.3).
 *
 ****************************************************************************/

void mac802154_rx_realign(FAR struct ieee802154_privmac_s *priv,
                          FAR struct ieee802154_data_ind_s *ind)
{
  FAR struct iob_s *iob = ind->frame;
  uint8_t panid[IEEE802154_PANIDSIZE];
  uint8_t coordsaddr[IEEE802154_SADDRSIZE];
  uint8_t saddr[IEEE802154_SADDRSIZE];
  uint8_t chan;

  /* A realignment to an orphaned device is sent to its extended address,
   * a broadcast one announces a change of the PAN configuration and is
   * not supported.  PAN Identifier, Coordinator Short Address, Logical
   * Channel and Short Address fields follow (IEEE 802.15.4-2003 7.3.2.5).
   */

  if (ind->src.mode != IEEE802154_ADDRMODE_EXTENDED ||
      ind->dest.mode != IEEE802154_ADDRMODE_EXTENDED ||
      !IEEE802154_EADDRCMP(ind->dest.eaddr, priv->addr.eaddr) ||
      iob->io_len - iob->io_offset < 7)
    {
      return;
    }

  nxmutex_lock(&priv->lock);

  /* Only an orphan scan waits for the realignment */

  if (priv->curr_op != MAC802154_OP_SCAN ||
      priv->currscan.type != IEEE802154_SCANTYPE_ORPHAN)
    {
      nxmutex_unlock(&priv->lock);
      return;
    }

  mac802154_takepanid(iob, panid);
  mac802154_takesaddr(iob, coordsaddr);
  chan = iob->io_data[iob->io_offset++];
  mac802154_takesaddr(iob, saddr);

  mac802154_setpanid(priv, panid);
  mac802154_setcoordsaddr(priv, coordsaddr);
  mac802154_setcoordeaddr(priv, ind->src.eaddr);
  mac802154_setsaddr(priv, saddr);

  if (IEEE802154_SADDRCMP(coordsaddr, IEEE802154_SADDR_BCAST))
    {
      priv->pandesc.coordaddr.mode = IEEE802154_ADDRMODE_EXTENDED;
    }
  else
    {
      priv->pandesc.coordaddr.mode = IEEE802154_ADDRMODE_SHORT;
    }

  IEEE802154_PANIDCOPY(priv->pandesc.coordaddr.panid, panid);

  if (IEEE802154_SADDRCMP(saddr, IEEE802154_SADDR_BCAST))
    {
      priv->addr.mode = IEEE802154_ADDRMODE_EXTENDED;
    }
  else
    {
      priv->addr.mode = IEEE802154_ADDRMODE_SHORT;
    }

  priv->isassoc = true;

  mac802154_setchannel(priv, chan);

  /* The orphan scan terminates, this channel was scanned */

  priv->scanindex++;
  mac802154_scanfinish(priv, IEEE802154_STATUS_SUCCESS);
  nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_scancmd
 *
 * Description:
 *   Send the beacon request command of an active scan, or the orphan
 *   notification command of an orphan scan (IEEE 802.15.4-2003 7.3.2.4,
 *   7.3.2.3).
 *
 * Returned Value:
 *   OK, or -EAGAIN if no tx descriptor is free.
 *
 * Assumptions:
 *   Called with the MAC locked.
 *
 ****************************************************************************/

static int mac802154_scancmd(FAR struct ieee802154_privmac_s *priv)
{
  FAR struct ieee802154_txdesc_s *txdesc;
  FAR struct iob_s *iob;

  if (mac802154_txdesc_tryalloc(priv, &txdesc) < 0)
    {
      return -EAGAIN;
    }

  iob = iob_alloc(false);
  DEBUGASSERT(iob != NULL);

  iob->io_data[0] = 0;
  iob->io_data[1] = 0;
  IEEE802154_SETFTYPE(iob->io_data, 0, IEEE802154_FRAME_COMMAND);
  IEEE802154_SETDADDRMODE(iob->io_data, 0, IEEE802154_ADDRMODE_SHORT);

  if (priv->currscan.type == IEEE802154_SCANTYPE_ORPHAN)
    {
      IEEE802154_SETSADDRMODE(iob->io_data, 0, IEEE802154_ADDRMODE_EXTENDED);
    }

  iob->io_len = 2;

  iob->io_data[iob->io_len++] = priv->dsn++;

  mac802154_putpanid(iob, IEEE802154_PANID_UNSPEC);
  mac802154_putsaddr(iob, IEEE802154_SADDR_UNSPEC);

  if (priv->currscan.type == IEEE802154_SCANTYPE_ORPHAN)
    {
      /* Both PAN IDs are the broadcast PAN ID, not compressed */

      mac802154_putpanid(iob, IEEE802154_PANID_UNSPEC);
      mac802154_puteaddr(iob, priv->addr.eaddr);
      iob->io_data[iob->io_len++] = IEEE802154_CMD_ORPHAN_NOT;
    }
  else
    {
      iob->io_data[iob->io_len++] = IEEE802154_CMD_BEACON_REQ;
    }

  txdesc->frame = iob;
  txdesc->frametype = IEEE802154_FRAME_COMMAND;
  txdesc->ackreq = false;

  txdesc->destaddr.mode = IEEE802154_ADDRMODE_SHORT;
  IEEE802154_PANIDCOPY(txdesc->destaddr.panid, IEEE802154_PANID_UNSPEC);
  IEEE802154_SADDRCOPY(txdesc->destaddr.saddr, IEEE802154_SADDR_UNSPEC);

  priv->scancmd = txdesc;
  sq_addlast((FAR sq_entry_t *)txdesc, &priv->csma_queue);
  priv->radio->txnotify(priv->radio, false);
  return OK;
}

/****************************************************************************
 * Name: mac802154_scanchannel
 *
 * Description:
 *   Scan the current channel of an active, passive or orphan scan.  A
 *   channel whose scan command is not sent is not scanned.
 *
 * Assumptions:
 *   Called with the MAC locked.
 *
 ****************************************************************************/

static void mac802154_scanchannel(FAR struct ieee802154_privmac_s *priv)
{
  if (priv->currscan.type == IEEE802154_SCANTYPE_ACTIVE ||
      priv->currscan.type == IEEE802154_SCANTYPE_ORPHAN)
    {
      /* The receiver is enabled once the command is sent */

      if (mac802154_scancmd(priv) < 0)
        {
          priv->scanskip |= 1 << priv->scanindex;
          mac802154_scannext(priv);
        }
    }
  else
    {
      /* ...after switching to the channel for a passive scan, the device
       * shall enable its receiver for at most
       * [aBaseSuperframeDuration * (2 * n + 1)],
       * where n is the value of the ScanDuration parameter. [1] pg. 25
       */

      mac802154_oprxenable(priv);
      mac802154_timerstart(priv, priv->scansymdur, mac802154_scantimeout);
    }
}

/****************************************************************************
 * Name: mac802154_scannext
 *
 * Description:
 *   Continue the scan on the next channel, or end it.
 *
 * Assumptions:
 *   Called with the MAC locked.
 *
 ****************************************************************************/

static void mac802154_scannext(FAR struct ieee802154_privmac_s *priv)
{
  priv->scanindex++;

  /* Check to see if this was the last channel to scan */

  if (priv->scanindex == priv->currscan.numchan)
    {
      if (priv->npandesc > 0)
        {
          mac802154_scanfinish(priv, IEEE802154_STATUS_SUCCESS);
        }
      else
        {
          mac802154_scanfinish(priv, IEEE802154_STATUS_NO_BEACON);
        }

      return;
    }

  mac802154_setchannel(priv, priv->currscan.channels[priv->scanindex]);
  mac802154_scanchannel(priv);
}

/****************************************************************************
 * Name: mac802154_scantimeout
 *
 * Description:
 *   Function registered with MAC timer that gets called via the work queue
 *   to handle a timeout for performing a scan operation.
 *
 ****************************************************************************/

static void mac802154_scantimeout(FAR void *arg)
{
  FAR struct ieee802154_privmac_s *priv =
             (FAR struct ieee802154_privmac_s *)arg;

  nxmutex_lock(&priv->lock);

  /* The scan may have finished while the timeout was pending */

  if (priv->curr_op != MAC802154_OP_SCAN)
    {
      nxmutex_unlock(&priv->lock);
      return;
    }

  /* If we got here it means we are done scanning that channel */

  mac802154_oprxdisable(priv);
  mac802154_scannext(priv);
  nxmutex_unlock(&priv->lock);
}
