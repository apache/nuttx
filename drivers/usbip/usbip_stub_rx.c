/****************************************************************************
 * drivers/usbip/usbip_stub_rx.c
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
#include <inttypes.h>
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
 * Name: usbip_stub_sendsimple
 *
 * Description:
 *   Send a payload-less reply to 'cmd' directly from the RX thread.
 *
 ****************************************************************************/

static int usbip_stub_sendsimple(FAR struct usbip_stub_dev_s *dev,
                                 FAR const struct usbip_hdr_s *cmd,
                                 uint32_t command, int32_t status)
{
  struct usbip_hdr_s hdr;

  memset(&hdr, 0, sizeof(hdr));
  hdr.command   = command;
  hdr.seqnum    = cmd->seqnum;
  hdr.devid     = cmd->devid;
  hdr.direction = cmd->direction;
  hdr.ep        = cmd->ep;

  /* 'status' is the first body field of both reply types */

  hdr.u.ret_submit.status = status;

  return usbip_stub_sendhdr(dev, &hdr, NULL, 0);
}

/****************************************************************************
 * Name: usbip_stub_nextep
 *
 * Description:
 *   Step through the endpoint descriptors of the cached configuration.
 *
 * Input Parameters:
 *   offset - Where to look next; zero to start.  Updated.
 *   ifdesc - Returns the interface descriptor the endpoint belongs to.
 *
 * Returned Value:
 *   The next endpoint descriptor, or NULL at the end.
 *
 ****************************************************************************/

static FAR const struct usb_epdesc_s *
usbip_stub_nextep(FAR struct usbip_stub_dev_s *dev, FAR int *offset,
                  FAR const struct usb_ifdesc_s **ifdesc)
{
  FAR const struct usb_desc_s *desc;

  while (*offset + 2 <= dev->cfglen)
    {
      desc = (FAR const struct usb_desc_s *)&dev->cfgdesc[*offset];
      if (desc->len < 2 || *offset + desc->len > dev->cfglen)
        {
          break;
        }

      *offset += desc->len;

      if (desc->type == USB_DESC_TYPE_INTERFACE &&
          desc->len >= USB_SIZEOF_IFDESC)
        {
          *ifdesc = (FAR const struct usb_ifdesc_s *)desc;
        }
      else if (desc->type == USB_DESC_TYPE_ENDPOINT &&
               desc->len >= USB_SIZEOF_EPDESC && *ifdesc != NULL)
        {
          return (FAR const struct usb_epdesc_s *)desc;
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: usbip_stub_getep
 *
 * Description:
 *   Resolve an endpoint number and direction to a usbhost endpoint,
 *   allocating it on first use from the cached configuration descriptor.
 *
 * Returned Value:
 *   The endpoint, or NULL when the alternate settings in use have no such
 *   endpoint.
 *
 ****************************************************************************/

static FAR struct usbip_stub_ep_s *
usbip_stub_getep(FAR struct usbip_stub_dev_s *dev, uint32_t epno, bool in)
{
  FAR struct usbhost_hubport_s *hport = dev->usbclass.hport;
  FAR const struct usb_ifdesc_s *ifdesc = NULL;
  FAR const struct usb_epdesc_s *epdesc;
  FAR struct usbip_stub_ep_s *epinfo;
  struct usbhost_epdesc_s allocdesc;
  int offset = 0;
  int ret;

  if (epno == 0)
    {
      return &dev->ep0;
    }

  if (epno >= USBIP_STUB_MAXEP)
    {
      return NULL;
    }

  if (dev->eps[in][epno] != NULL)
    {
      return dev->eps[in][epno];
    }

  for (; ; )
    {
      epdesc = usbip_stub_nextep(dev, &offset, &ifdesc);
      if (epdesc == NULL)
        {
          uwarn("WARNING: %s has no %s endpoint %" PRIu32 "\n",
                dev->busid, in ? "IN" : "OUT", epno);
          return NULL;
        }

      if (epdesc->addr == ((in ? USB_DIR_IN : USB_DIR_OUT) | epno) &&
          ifdesc->alt == (ifdesc->ifno < USBIP_STUB_MAXIF ?
                          dev->alt[ifdesc->ifno] : 0))
        {
          break;
        }
    }

  allocdesc.hport        = hport;
  allocdesc.addr         = epno;
  allocdesc.in           = in;
  allocdesc.xfrtype      = epdesc->attr & USB_EP_ATTR_XFERTYPE_MASK;
  allocdesc.interval     = epdesc->interval;
  allocdesc.mxpacketsize = GETUINT16(epdesc->mxpacketsize);

  epinfo = kmm_zalloc(sizeof(struct usbip_stub_ep_s));
  if (epinfo == NULL)
    {
      return NULL;
    }

  ret = DRVR_EPALLOC(hport->drvr, &allocdesc, &epinfo->ep);
  if (ret < 0)
    {
      uerr("ERROR: DRVR_EPALLOC for %s EP%" PRIu32 " failed: %d\n",
           dev->busid, epno, ret);
      kmm_free(epinfo);
      return NULL;
    }

  epinfo->isoc       = allocdesc.xfrtype == USB_EP_ATTR_XFER_ISOC;
  epinfo->maxpacket  = allocdesc.mxpacketsize & USB_EP_MAX_PACKET_MASK;
  dev->eps[in][epno] = epinfo;

  /* One worker per endpoint in use, so that a pending IN transfer cannot
   * hold up the others.
   */

  if (dev->nworkers < CONFIG_USBIP_STUB_NWORKERS)
    {
      usbip_stub_addworker(dev);
    }

  uinfo("%s EP%" PRIu32 " %s type %d allocated\n", dev->busid, epno,
        in ? "IN" : "OUT", allocdesc.xfrtype);
  return epinfo;
}

/****************************************************************************
 * Name: usbip_stub_hasalt
 *
 * Description:
 *   Tell whether the cached configuration has an alternate setting.
 *
 ****************************************************************************/

static bool usbip_stub_hasalt(FAR struct usbip_stub_dev_s *dev,
                              uint16_t ifno, uint16_t alt)
{
  FAR const struct usb_ifdesc_s *ifdesc;
  int offset = 0;

  while (offset + 2 <= dev->cfglen)
    {
      ifdesc = (FAR const struct usb_ifdesc_s *)&dev->cfgdesc[offset];
      if (ifdesc->len < 2 || offset + ifdesc->len > dev->cfglen)
        {
          break;
        }

      if (ifdesc->type == USB_DESC_TYPE_INTERFACE &&
          ifdesc->len >= USB_SIZEOF_IFDESC &&
          ifdesc->ifno == ifno && ifdesc->alt == alt)
        {
          return true;
        }

      offset += ifdesc->len;
    }

  return false;
}

/****************************************************************************
 * Name: usbip_stub_setalt
 *
 * Description:
 *   Record the alternate setting an interface is being switched to and
 *   release its endpoints, which are allocated again from the new setting
 *   when they are next used.
 *
 * Returned Value:
 *   False if an endpoint of the interface still has a transfer, or the
 *   interface has no such setting or cannot be tracked.
 *
 ****************************************************************************/

static bool usbip_stub_setalt(FAR struct usbip_stub_dev_s *dev,
                              uint16_t ifno, uint16_t alt)
{
  FAR struct usbhost_hubport_s *hport = dev->usbclass.hport;
  FAR const struct usb_ifdesc_s *ifdesc = NULL;
  FAR const struct usb_epdesc_s *epdesc;
  FAR struct usbip_stub_ep_s **slot;
  FAR struct usbip_stub_xfer_s *xfer;
  int offset = 0;
  bool idle;

  if (ifno >= USBIP_STUB_MAXIF || !usbip_stub_hasalt(dev, ifno, alt))
    {
      return false;
    }

  while ((epdesc = usbip_stub_nextep(dev, &offset, &ifdesc)) != NULL)
    {
      slot = &dev->eps[(epdesc->addr & USB_DIR_IN) != 0]
                      [epdesc->addr & USB_EP_ADDR_NUMBER_MASK];

      if (ifdesc->ifno != ifno || *slot == NULL)
        {
          continue;
        }

      /* A worker releases the endpoint before it sends the reply, so the
       * peer cannot see a reply for a transfer still holding it.
       */

      nxmutex_lock(&dev->lock);
      idle = !(*slot)->busy;

      sq_for_every_entry(&dev->pendq, xfer, struct usbip_stub_xfer_s, entry)
        {
          if (xfer->epinfo == *slot)
            {
              idle = false;
            }
        }

      nxmutex_unlock(&dev->lock);

      if (!idle)
        {
          return false;
        }

      DRVR_EPFREE(hport->drvr, (*slot)->ep);
      kmm_free(*slot);
      *slot = NULL;
    }

  dev->alt[ifno] = alt;
  return true;
}

/****************************************************************************
 * Name: usbip_stub_tweak
 *
 * Description:
 *   Answer the control requests that must not reach the device.
 *
 * Returned Value:
 *   True when the request was answered here.
 *
 ****************************************************************************/

static bool usbip_stub_tweak(FAR struct usbip_stub_dev_s *dev,
                             FAR const struct usbip_hdr_s *hdr)
{
  FAR const struct usb_ctrlreq_s *req =
                (FAR const struct usb_ctrlreq_s *)hdr->u.cmd_submit.setup;
  uint16_t value = GETUINT16(req->value);
  bool ok;

  if (hdr->ep != 0)
    {
      return false;
    }

  if (req->type == (USB_REQ_DIR_OUT | USB_REQ_RECIPIENT_DEVICE) &&
      req->req == USB_REQ_SETADDRESS)
    {
      /* The device's address belongs to this host */

      ok = true;
    }
  else if (req->type == (USB_REQ_DIR_OUT | USB_REQ_RECIPIENT_DEVICE) &&
           req->req == USB_REQ_SETCONFIGURATION)
    {
      /* Another configuration would invalidate the endpoints the local
       * stack allocated.
       */

      ok = value == ((FAR struct usb_cfgdesc_s *)dev->cfgdesc)->cfgvalue;
    }
  else if (req->type == (USB_REQ_DIR_OUT | USB_REQ_RECIPIENT_INTERFACE) &&
           req->req == USB_REQ_SETINTERFACE)
    {
      /* The device does the switch; the endpoints follow it */

      ok = usbip_stub_setalt(dev, GETUINT16(req->index), value);
      if (ok)
        {
          return false;
        }
    }
  else
    {
      return false;
    }

  uinfo("%s request %02x value %u %s\n", dev->busid, req->req, value,
        ok ? "acked" : "refused");
  usbip_stub_sendsimple(dev, hdr, USBIP_RET_SUBMIT, ok ? 0 : -EPIPE);
  return true;
}

/****************************************************************************
 * Name: usbip_stub_recv_submit
 *
 * Description:
 *   Decode one USBIP_CMD_SUBMIT and hand it to the worker pool.  Whatever
 *   follows the header is consumed even when the transfer is refused, or the
 *   stream desynchronizes.
 *
 * Returned Value:
 *   Zero (OK) while the stream is usable, or a negated errno value.
 *
 ****************************************************************************/

static int usbip_stub_recv_submit(FAR struct usbip_stub_dev_s *dev,
                                  FAR struct usbip_hdr_s *hdr)
{
  FAR const struct usb_ctrlreq_s *req =
                (FAR const struct usb_ctrlreq_s *)hdr->u.cmd_submit.setup;
  uint8_t buf[USBIP_STUB_ISOCHUNK * USBIP_SIZEOF_ISODESC];
  int32_t npackets = hdr->u.cmd_submit.number_of_packets;
  bool dirin = hdr->direction == USBIP_DIR_IN;
  FAR struct usbip_stub_xfer_s *xfer = NULL;
  FAR struct usbip_stub_ep_s *epinfo;
  FAR struct usbip_iso_s *iso = NULL;
  FAR uint8_t *buffer = NULL;
  size_t buflen;
  size_t outlen;
  size_t isolen;
  size_t total = 0;
  bool charged = false;
  int status = OK;
  int ret;
  int i;
  int j;

  if (hdr->u.cmd_submit.transfer_buffer_length < 0 ||
      npackets > USBIP_STUB_MAXISO)
    {
      return -EPROTO;
    }

  /* An OUT payload follows the header, then the isochronous packet
   * descriptors.
   */

  buflen = hdr->u.cmd_submit.transfer_buffer_length;
  outlen = dirin ? 0 : buflen;
  isolen = npackets > 0 ? npackets * USBIP_SIZEOF_ISODESC : 0;

  if (usbip_stub_tweak(dev, hdr))
    {
      return usbip_drain(&dev->psock, outlen + isolen);
    }

  epinfo = usbip_stub_getep(dev, hdr->ep, dirin);
  if (epinfo == NULL || (epinfo->isoc && npackets <= 0))
    {
      status = -EPIPE;
      goto refuse;
    }

  /* The host controller moves wLength bytes in the direction the setup
   * packet gives, so both must agree with the buffer the header describes.
   */

  if (epinfo == &dev->ep0 &&
      (GETUINT16(req->len) > buflen ||
       (GETUINT16(req->len) > 0 &&
        ((req->type & USB_REQ_DIR_IN) != 0) != dirin)))
    {
      uwarn("WARNING: %s inconsistent control request\n", dev->busid);
      status = -EPIPE;
      goto refuse;
    }

  if (!epinfo->isoc)
    {
      npackets = 0;
    }

  nxmutex_lock(&dev->lock);
  if (buflen > CONFIG_USBIP_STUB_BUFSIZE - dev->bufbytes)
    {
      status = -EOVERFLOW;
    }
  else
    {
      dev->bufbytes += buflen;
      charged        = true;
    }

  nxmutex_unlock(&dev->lock);

  if (status < 0)
    {
      uwarn("WARNING: %s refused a %zu byte transfer\n", dev->busid, buflen);
      goto refuse;
    }

  /* The reply's packet descriptors are built behind the data */

  if (buflen > 0 || npackets > 0)
    {
      buffer = kmm_memalign(USBIP_STUB_HEADROOM, USBIP_STUB_HEADROOM +
                            buflen + npackets * USBIP_SIZEOF_ISODESC);
      if (buffer != NULL)
        {
          buffer += USBIP_STUB_HEADROOM;
        }

      if (npackets > 0)
        {
          iso = kmm_malloc(npackets * sizeof(struct usbip_iso_s));
        }

      if (buffer == NULL || (iso == NULL && npackets > 0))
        {
          uerr("ERROR: No memory for a %zu byte transfer\n", buflen);
          status = -ENOMEM;
          goto refuse;
        }

      /* A short control IN is reported as full length, so its tail must
       * not carry heap contents.
       */

      if (epinfo == &dev->ep0 && dirin)
        {
          memset(buffer, 0, buflen);
        }

      ret = usbip_recvall(&dev->psock, buffer, outlen);
      if (ret < 0)
        {
          goto errout;
        }

      outlen = 0;
    }

  for (i = 0; i < npackets; i += j)
    {
      int chunk = MIN(npackets - i, USBIP_STUB_ISOCHUNK);

      ret = usbip_recvall(&dev->psock, buf, chunk * USBIP_SIZEOF_ISODESC);
      if (ret < 0)
        {
          goto errout;
        }

      isolen -= chunk * USBIP_SIZEOF_ISODESC;

      for (j = 0; j < chunk; j++)
        {
          usbip_iso_decode(&iso[i + j], buf + j * USBIP_SIZEOF_ISODESC);

          /* The reply packs the packets back to back, so together they
           * must fit the buffer too.
           */

          if (iso[i + j].offset > buflen ||
              iso[i + j].length > buflen - iso[i + j].offset ||
              iso[i + j].length > buflen - total)
            {
              status = -EPIPE;
            }
          else
            {
              total += iso[i + j].length;
            }
        }
    }

  if (status < 0)
    {
      goto refuse;
    }

  nxmutex_lock(&dev->lock);

  xfer = (FAR struct usbip_stub_xfer_s *)sq_remfirst(&dev->freeq);
  if (xfer != NULL)
    {
      xfer->seqnum    = hdr->seqnum;
      xfer->devid     = hdr->devid;
      xfer->direction = hdr->direction;
      xfer->ep        = hdr->ep;
      xfer->cancelseq = 0;
      xfer->epinfo    = epinfo;
      xfer->setup     = *req;
      xfer->buffer    = buffer;
      xfer->buflen    = buflen;
      xfer->npackets  = npackets;
      xfer->iso       = iso;
      xfer->cancelled = false;
      xfer->replying  = false;
      xfer->zlp       = !dirin &&
                        (hdr->u.cmd_submit.transfer_flags &
                         USBIP_XFER_ZLP) != 0;

      sq_addlast(&xfer->entry, &dev->pendq);
    }

  nxmutex_unlock(&dev->lock);

  if (xfer == NULL)
    {
      uerr("ERROR: %s out of transfer containers\n", dev->busid);
      status = -ENOMEM;
      goto refuse;
    }

  nxsem_post(&dev->worksem);
  return usbip_drain(&dev->psock, isolen);

refuse:
  ret = usbip_drain(&dev->psock, outlen + isolen);
  if (ret >= 0)
    {
      ret = usbip_stub_sendsimple(dev, hdr, USBIP_RET_SUBMIT, status);
    }

errout:
  if (charged)
    {
      nxmutex_lock(&dev->lock);
      dev->bufbytes -= buflen;
      nxmutex_unlock(&dev->lock);
    }

  if (buffer != NULL)
    {
      kmm_free(buffer - USBIP_STUB_HEADROOM);
    }

  kmm_free(iso);
  return ret;
}

/****************************************************************************
 * Name: usbip_stub_findxfer
 *
 * Description:
 *   Look up a transfer on a queue by sequence number.  Must be called with
 *   'lock' held.
 *
 ****************************************************************************/

static FAR struct usbip_stub_xfer_s *
usbip_stub_findxfer(FAR sq_queue_t *queue, uint32_t seqnum)
{
  FAR struct usbip_stub_xfer_s *xfer;

  sq_for_every_entry(queue, xfer, struct usbip_stub_xfer_s, entry)
    {
      if (xfer->seqnum == seqnum)
        {
          break;
        }
    }

  return xfer;
}

/****************************************************************************
 * Name: usbip_stub_recv_unlink
 *
 * Description:
 *   Handle one USBIP_CMD_UNLINK.  The reply status is -ECONNRESET when the
 *   transfer was cancelled and zero when it had already completed.  One
 *   that a worker is executing is answered by that worker, in place of
 *   its RET_SUBMIT.
 *
 ****************************************************************************/

static int usbip_stub_recv_unlink(FAR struct usbip_stub_dev_s *dev,
                                  FAR struct usbip_hdr_s *hdr)
{
  FAR struct usbip_stub_ep_s *epinfo = NULL;
  FAR struct usbip_stub_xfer_s *xfer;
  int32_t status = 0;

  nxmutex_lock(&dev->lock);

  xfer = usbip_stub_findxfer(&dev->pendq, hdr->u.cmd_unlink.seqnum);
  if (xfer != NULL)
    {
      /* Still queued for a worker: it never ran */

      sq_rem(&xfer->entry, &dev->pendq);
      usbip_stub_xferfree(dev, xfer);
      status = -ECONNRESET;
    }
  else
    {
      /* Once the worker has chosen its reply the transfer is complete */

      xfer = usbip_stub_findxfer(&dev->inflq, hdr->u.cmd_unlink.seqnum);
      if (xfer != NULL && !xfer->replying)
        {
          xfer->cancelled    = true;
          xfer->cancelseq   = hdr->seqnum;
          epinfo           = xfer->epinfo;
          epinfo->cancelled = true;

          /* The worker sends the RET_UNLINK.  DRVR_CANCEL makes a blocked
           * transfer return; a control transfer is left to finish.  It is
           * issued under 'lock', so that it cannot reach a later transfer.
           */

          if (epinfo != &dev->ep0)
            {
              DRVR_CANCEL(dev->usbclass.hport->drvr, epinfo->ep);
            }
        }
    }

  nxmutex_unlock(&dev->lock);

  if (epinfo == NULL)
    {
      return usbip_stub_sendsimple(dev, hdr, USBIP_RET_UNLINK, status);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_resetalt
 ****************************************************************************/

void usbip_stub_resetalt(FAR struct usbip_stub_dev_s *dev)
{
  FAR struct usbhost_hubport_s *hport = dev->usbclass.hport;
  struct usb_ctrlreq_s req;
  int ifno;

  for (ifno = 0; ifno < USBIP_STUB_MAXIF && dev->connected; ifno++)
    {
      if (dev->alt[ifno] != 0 && usbip_stub_setalt(dev, ifno, 0))
        {
          memset(&req, 0, sizeof(req));
          req.type     = USB_REQ_DIR_OUT | USB_REQ_RECIPIENT_INTERFACE;
          req.req      = USB_REQ_SETINTERFACE;
          req.index[0] = ifno;

          DRVR_CTRLOUT(hport->drvr, hport->ep0, &req, NULL);
        }
    }
}

/****************************************************************************
 * Name: usbip_stub_rxthread
 ****************************************************************************/

int usbip_stub_rxthread(int argc, FAR char *argv[])
{
  FAR struct usbip_stub_dev_s *dev = &g_usbip_stub.devs[atoi(argv[1])];
  uint8_t pdu[USBIP_SIZEOF_HEADER];
  struct usbip_hdr_s hdr;
  int ret = OK;

  uinfo("%s RX thread started\n", dev->busid);

  while (!dev->shutdown && ret >= 0)
    {
      ret = usbip_recvhdr(&dev->psock, pdu);
      if (ret == -EAGAIN)
        {
          /* A cancel issued just before a worker entered its transfer had
           * no effect, so a cancelled transfer is cancelled again.
           */

          usbip_stub_cancel(dev, false);
          ret = OK;
          continue;
        }

      if (ret < 0)
        {
          uinfo("%s receive ended: %d\n", dev->busid, ret);
          break;
        }

      usbip_hdr_decode(&hdr, pdu);

      switch (hdr.command)
        {
          case USBIP_CMD_SUBMIT:
            ret = usbip_stub_recv_submit(dev, &hdr);
            break;

          case USBIP_CMD_UNLINK:
            ret = usbip_stub_recv_unlink(dev, &hdr);
            break;

          default:
            uerr("ERROR: %s unexpected command %" PRIu32 "\n",
                 dev->busid, hdr.command);
            ret = -EPROTO;
            break;
        }
    }

  /* The RX thread owns the teardown, however the export ended */

  dev->shutdown = true;
  usbip_stub_teardown(dev);
  return 0;
}
