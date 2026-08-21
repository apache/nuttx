/****************************************************************************
 * drivers/usbip/usbip_stub_tx.c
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

#include <debug.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>

#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbhost.h>

#include "usbip_common.h"
#include "usbip_stub.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_execute
 *
 * Description:
 *   Run one transfer against the device with the blocking usbhost methods,
 *   which every host controller implements.
 *
 * Returned Value:
 *   The number of bytes transferred, or a negated errno value.
 *
 ****************************************************************************/

static ssize_t usbip_stub_execute(FAR struct usbip_stub_dev_s *dev,
                                  FAR struct usbip_stub_xfer_s *xfer)
{
  FAR struct usbhost_hubport_s *hport = dev->usbclass.hport;
  FAR struct usbip_stub_ep_s *epinfo = xfer->epinfo;
  size_t chunk = CONFIG_USBIP_STUB_XFERSIZE;
  size_t done = 0;
  ssize_t result;
  int i;

  if (xfer->cancelled || dev->shutdown)
    {
      return -ECONNRESET;
    }

  if (xfer->npackets > 0)
    {
      /* One packet per transfer, each in the slice the peer assigned */

      for (i = 0; i < xfer->npackets; i++)
        {
          FAR struct usbip_iso_s *iso = &xfer->iso[i];

          result = xfer->cancelled || dev->shutdown ? -ECONNRESET :
                   DRVR_TRANSFER(hport->drvr, epinfo->ep,
                                 xfer->buffer + iso->offset, iso->length);

          iso->actual = result < 0 ? 0 : result;
          iso->status = result < 0 ? usbip_errno2status(result) : 0;
          done       += iso->actual;
        }

      return done;
    }

  if (epinfo == &dev->ep0)
    {
      /* The control methods report no transfer count, so success reports
       * the requested length.
       */

      if ((xfer->setup.type & USB_REQ_DIR_IN) != 0)
        {
          result = DRVR_CTRLIN(hport->drvr, epinfo->ep, &xfer->setup,
                               xfer->buffer);
        }
      else
        {
          result = DRVR_CTRLOUT(hport->drvr, epinfo->ep, &xfer->setup,
                                xfer->buffer);
        }

      return result < 0 ? result : xfer->buflen;
    }

  /* A peer may ask for more than the host controller takes in one
   * transfer, so it is issued in chunks of whole packets: a short packet
   * would end the transfer on the bus.
   */

  if (epinfo->maxpacket > 0 && chunk > epinfo->maxpacket)
    {
      chunk -= chunk % epinfo->maxpacket;
    }

  do
    {
      size_t len = MIN(xfer->buflen - done, chunk);

      result = DRVR_TRANSFER(hport->drvr, epinfo->ep, xfer->buffer + done,
                             len);
      if (result < 0)
        {
          return result;
        }

      done += result;
      if (result < len || xfer->cancelled || dev->shutdown)
        {
          break;
        }
    }
  while (done < xfer->buflen);

  /* The peer asked for an OUT transfer that fills its last packet to be
   * followed by an empty one.
   */

  if (xfer->zlp && done == xfer->buflen && epinfo->maxpacket > 0 &&
      done % epinfo->maxpacket == 0)
    {
      result = DRVR_TRANSFER(hport->drvr, epinfo->ep, xfer->buffer, 0);
      if (result < 0)
        {
          return result;
        }
    }

  return done;
}

/****************************************************************************
 * Name: usbip_stub_sendreply
 *
 * Description:
 *   Send the RET_SUBMIT or RET_UNLINK for a finished transfer and release
 *   its container and endpoint.
 *
 ****************************************************************************/

static void usbip_stub_sendreply(FAR struct usbip_stub_dev_s *dev,
                                 FAR struct usbip_stub_xfer_s *xfer,
                                 ssize_t result)
{
  struct usbip_hdr_s hdr;
  size_t paylen = 0;
  size_t packed = 0;
  bool more;
  int ret;
  int i;

  memset(&hdr, 0, sizeof(hdr));
  hdr.devid     = xfer->devid;
  hdr.direction = xfer->direction;
  hdr.ep        = xfer->ep;

  /* From here on the RX thread answers a CMD_UNLINK for this transfer
   * as having arrived too late.  The endpoint is released now, so that the
   * next transfer on it runs while this reply is on the wire.
   */

  nxmutex_lock(&dev->lock);
  xfer->replying          = true;
  xfer->epinfo->busy      = false;
  xfer->epinfo->cancelled = false;
  more                    = !sq_empty(&dev->pendq);
  nxmutex_unlock(&dev->lock);

  if (more)
    {
      nxsem_post(&dev->worksem);
    }

  if (xfer->cancelled)
    {
      hdr.command             = USBIP_RET_UNLINK;
      hdr.seqnum              = xfer->cancelseq;
      hdr.u.ret_unlink.status = -ECONNRESET;
    }
  else if (result < 0)
    {
      hdr.command             = USBIP_RET_SUBMIT;
      hdr.seqnum              = xfer->seqnum;
      hdr.u.ret_submit.status = usbip_errno2status(result);
    }
  else
    {
      hdr.command                    = USBIP_RET_SUBMIT;
      hdr.seqnum                     = xfer->seqnum;
      hdr.u.ret_submit.actual_length = result;

      if (xfer->direction == USBIP_DIR_IN)
        {
          paylen = result;
        }

      /* The packets of an isochronous IN transfer are sent back to back,
       * followed by the packet descriptors.
       */

      for (i = 0; i < xfer->npackets; i++)
        {
          FAR struct usbip_iso_s *iso = &xfer->iso[i];

          if (xfer->direction == USBIP_DIR_IN)
            {
              memmove(xfer->buffer + packed, xfer->buffer + iso->offset,
                      iso->actual);
              packed += iso->actual;
            }

          hdr.u.ret_submit.error_count += iso->status != 0;
        }

      for (i = 0; i < xfer->npackets; i++)
        {
          usbip_iso_encode(xfer->buffer + paylen, &xfer->iso[i]);
          paylen += USBIP_SIZEOF_ISODESC;
        }

      hdr.u.ret_submit.number_of_packets = xfer->npackets;
    }

  ret = usbip_stub_sendhdr(dev, &hdr, xfer->buffer, paylen);
  if (ret < 0)
    {
      /* The stream is broken; make the RX thread wind the export down */

      uerr("ERROR: %s reply failed: %d\n", dev->busid, ret);
      dev->shutdown = true;
      psock_shutdown(&dev->psock, SHUT_RDWR);
    }

  nxmutex_lock(&dev->lock);
  sq_rem(&xfer->entry, &dev->inflq);
  usbip_stub_xferfree(dev, xfer);
  nxmutex_unlock(&dev->lock);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_sendhdr
 ****************************************************************************/

int usbip_stub_sendhdr(FAR struct usbip_stub_dev_s *dev,
                       FAR const struct usbip_hdr_s *hdr,
                       FAR uint8_t *payload, size_t paylen)
{
  uint8_t buf[USBIP_SIZEOF_HEADER];
  FAR uint8_t *pdu = buf;
  int ret;

  /* A payload has room for the header in front of it, so that both leave
   * in one send.
   */

  if (paylen > 0)
    {
      pdu = payload - USBIP_SIZEOF_HEADER;
    }

  usbip_hdr_encode(pdu, hdr);

  ret = nxmutex_lock(&dev->txlock);
  if (ret < 0)
    {
      return ret;
    }

  ret = usbip_sendall(&dev->psock, pdu, USBIP_SIZEOF_HEADER + paylen);
  nxmutex_unlock(&dev->txlock);
  return ret;
}

/****************************************************************************
 * Name: usbip_stub_xferfree
 ****************************************************************************/

void usbip_stub_xferfree(FAR struct usbip_stub_dev_s *dev,
                        FAR struct usbip_stub_xfer_s *xfer)
{
  dev->bufbytes -= xfer->buflen;

  if (xfer->buffer != NULL)
    {
      kmm_free(xfer->buffer - USBIP_STUB_HEADROOM);
      xfer->buffer = NULL;
    }

  kmm_free(xfer->iso);
  xfer->iso = NULL;
  sq_addlast(&xfer->entry, &dev->freeq);
}

/****************************************************************************
 * Name: usbip_stub_worker
 ****************************************************************************/

int usbip_stub_worker(int argc, FAR char *argv[])
{
  FAR struct usbip_stub_dev_s *dev = &g_usbip_stub.devs[atoi(argv[1])];
  FAR struct usbip_stub_xfer_s *xfer;

  uinfo("%s worker started\n", dev->busid);

  while (nxsem_wait_uninterruptible(&dev->worksem) >= 0 && !dev->shutdown)
    {
      /* Take the oldest transfer whose endpoint is idle: waiting for a
       * busy one would let a single idle IN endpoint park every worker.
       */

      nxmutex_lock(&dev->lock);

      sq_for_every_entry(&dev->pendq, xfer, struct usbip_stub_xfer_s, entry)
        {
          if (!xfer->epinfo->busy)
            {
              xfer->epinfo->busy = true;
              sq_rem(&xfer->entry, &dev->pendq);
              sq_addlast(&xfer->entry, &dev->inflq);
              break;
            }
        }

      nxmutex_unlock(&dev->lock);

      if (xfer != NULL)
        {
          usbip_stub_sendreply(dev, xfer, usbip_stub_execute(dev, xfer));
        }
    }

  uinfo("%s worker exiting\n", dev->busid);
  nxsem_post(&dev->workerdone);
  return 0;
}
