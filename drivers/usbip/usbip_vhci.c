/****************************************************************************
 * drivers/usbip/usbip_vhci.c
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
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/param.h>
#include <sys/socket.h>

#include <nuttx/kmalloc.h>
#include <nuttx/kthread.h>
#include <nuttx/lib/math32.h>
#include <nuttx/mutex.h>
#include <nuttx/net/net.h>
#include <nuttx/semaphore.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbhost.h>
#include <nuttx/usb/usbip.h>

#include "usbip_common.h"
#include "usbip_vhci.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Largest OUT payload copied behind its header and sent with it */

#define USBIP_VHCI_INLINE     64

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* USB host connection operations */

static int usbip_vhci_wait(FAR struct usbhost_connection_s *conn,
                           FAR struct usbhost_hubport_s **hport);
static int usbip_vhci_enumerate(FAR struct usbhost_connection_s *conn,
                                FAR struct usbhost_hubport_s *hport);

/* USB host driver operations */

static int usbip_vhci_ep0configure(FAR struct usbhost_driver_s *drvr,
                                   usbhost_ep_t ep0, uint8_t funcaddr,
                                   uint8_t speed, uint16_t maxpacketsize);
static int usbip_vhci_epalloc(FAR struct usbhost_driver_s *drvr,
                              FAR const struct usbhost_epdesc_s *epdesc,
                              FAR usbhost_ep_t *ep);
static int usbip_vhci_epfree(FAR struct usbhost_driver_s *drvr,
                             usbhost_ep_t ep);
static int usbip_vhci_alloc(FAR struct usbhost_driver_s *drvr,
                            FAR uint8_t **buffer, FAR size_t *maxlen);
static int usbip_vhci_free(FAR struct usbhost_driver_s *drvr,
                           FAR uint8_t *buffer);
static int usbip_vhci_ioalloc(FAR struct usbhost_driver_s *drvr,
                              FAR uint8_t **buffer, size_t buflen);
static int usbip_vhci_iofree(FAR struct usbhost_driver_s *drvr,
                             FAR uint8_t *buffer);
static int usbip_vhci_ctrlin(FAR struct usbhost_driver_s *drvr,
                             usbhost_ep_t ep0,
                             FAR const struct usb_ctrlreq_s *req,
                             FAR uint8_t *buffer);
static int usbip_vhci_ctrlout(FAR struct usbhost_driver_s *drvr,
                              usbhost_ep_t ep0,
                              FAR const struct usb_ctrlreq_s *req,
                              FAR const uint8_t *buffer);
static ssize_t usbip_vhci_transfer(FAR struct usbhost_driver_s *drvr,
                                   usbhost_ep_t ep, FAR uint8_t *buffer,
                                   size_t buflen);
#ifdef CONFIG_USBHOST_ASYNCH
static int usbip_vhci_asynch(FAR struct usbhost_driver_s *drvr,
                             usbhost_ep_t ep, FAR uint8_t *buffer,
                             size_t buflen, usbhost_asynch_t callback,
                             FAR void *arg);
#endif
static int usbip_vhci_cancel(FAR struct usbhost_driver_s *drvr,
                             usbhost_ep_t ep);
static void usbip_vhci_disconnect(FAR struct usbhost_driver_s *drvr,
                                  FAR struct usbhost_hubport_s *hport);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct usbhost_connection_s g_usbip_vhci_conn =
{
  .wait      = usbip_vhci_wait,
  .enumerate = usbip_vhci_enumerate,
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

struct usbip_vhci_s g_usbip_vhci;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_vhci_finish
 *
 * Description:
 *   Retire a transfer and deliver its result.  Called with 'lock' held,
 *   which is released before the callback runs.  With 'iso', each packet
 *   is reported in a callback of its own.
 *
 ****************************************************************************/

static void usbip_vhci_finish(FAR struct usbip_vhci_port_s *port,
                              FAR struct usbip_vhci_xfer_s *xfer,
                              ssize_t result,
                              FAR const struct usbip_iso_s *iso)
{
  usbhost_asynch_t callback = xfer->callback;
  FAR void *arg = xfer->arg;
  FAR struct usbip_vhci_waiter_s *waiter = xfer->waiters;
  FAR struct usbip_vhci_waiter_s *next;
  int npackets = xfer->npackets;
  int i;

  sq_rem(&xfer->entry, &port->pending);
  sq_addlast(&xfer->entry, &port->free);
  xfer->ep->inflight = false;

  nxmutex_unlock(&port->lock);

  if (iso == NULL)
    {
      callback(arg, result);
    }
  else
    {
      /* A failed packet is reported as an empty one: the class driver
       * drops what it was assembling and carries on with the next packet.
       */

      for (i = 0; i < npackets; i++)
        {
          callback(arg, iso[i].status != 0 ? 0 : iso[i].actual);
        }
    }

  /* Each canceller waits for its post, so cancel() returns after the
   * callback has run.  A waiter is gone once posted.
   */

  for (; waiter != NULL; waiter = next)
    {
      next = waiter->next;
      nxsem_post(&waiter->sem);
    }
}

/****************************************************************************
 * Name: usbip_vhci_nextseq
 *
 * Description:
 *   Return the next sequence number.  Zero is skipped: it means "none".
 *
 ****************************************************************************/

static uint32_t usbip_vhci_nextseq(FAR struct usbip_vhci_port_s *port)
{
  if (++port->seqnum == 0)
    {
      port->seqnum = 1;
    }

  return port->seqnum;
}

/****************************************************************************
 * Name: usbip_vhci_interval
 *
 * Description:
 *   Convert bInterval to the period the peer expects: frames on a low or
 *   full speed device, microframes above that.  Only a low or full speed
 *   interrupt endpoint states the period itself; other periodic endpoints
 *   state an exponent counted from one.
 *
 ****************************************************************************/

static uint16_t usbip_vhci_interval(uint8_t speed, uint8_t xfrtype,
                                    uint8_t binterval)
{
  if ((xfrtype != USB_EP_ATTR_XFER_INT &&
       xfrtype != USB_EP_ATTR_XFER_ISOC) ||
      ((speed == USB_SPEED_LOW || speed == USB_SPEED_FULL) &&
       xfrtype == USB_EP_ATTR_XFER_INT))
    {
      return binterval;
    }

  binterval = binterval < 1 ? 1 : binterval > 16 ? 16 : binterval;
  return 1 << (binterval - 1);
}

/****************************************************************************
 * Name: usbip_vhci_release
 *
 * Description:
 *   Record that no class driver holds the port any more.
 *
 ****************************************************************************/

static void usbip_vhci_release(FAR struct usbip_vhci_port_s *port)
{
  port->released = true;
  nxsem_post(&port->relsem);
}

/****************************************************************************
 * Name: usbip_vhci_syncdone
 *
 * Description:
 *   Completion callback used by the blocking transfer wrappers.
 *
 ****************************************************************************/

static void usbip_vhci_syncdone(FAR void *arg, ssize_t result)
{
  FAR struct usbip_vhci_ep_s *ep = arg;

  ep->xfrd = result;
  nxsem_post(&ep->iocsem);
}

/****************************************************************************
 * Name: usbip_vhci_submit
 *
 * Description:
 *   Build and transmit a USBIP_CMD_SUBMIT for one transfer.  The transfer is
 *   queued before it is sent, so that a fast reply finds it.
 *
 * Input Parameters:
 *   port     - The virtual port to submit on.
 *   ep       - The target endpoint.
 *   req      - The control request, or NULL for a data transfer.
 *   buffer   - The transfer buffer, borrowed for the life of the transfer.
 *   buflen   - Length of the transfer buffer.
 *   callback - Invoked on completion.
 *   arg      - Argument for the callback.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

static int usbip_vhci_submit(FAR struct usbip_vhci_port_s *port,
                             FAR struct usbip_vhci_ep_s *ep,
                             FAR const struct usb_ctrlreq_s *req,
                             FAR uint8_t *buffer, size_t buflen,
                             usbhost_asynch_t callback, FAR void *arg)
{
  uint8_t pdu[USBIP_SIZEOF_HEADER + USBIP_VHCI_INLINE];
  FAR struct usbip_vhci_xfer_s *xfer;
  struct usbip_hdr_s hdr;
  struct usbip_iso_s iso;
  size_t pdulen = USBIP_SIZEOF_HEADER;
  bool isoc = ep->xfrtype == USB_EP_ATTR_XFER_ISOC;
  bool orphan;
  bool dirin;
  int ret;
  int n;
  int i;

  /* A control transfer takes its direction from the setup packet */

  dirin = req != NULL ? (req->type & USB_REQ_DIR_IN) != 0 : ep->dirin;

  ret = nxmutex_lock(&port->txlock);
  if (ret < 0)
    {
      return ret;
    }

  ret = nxmutex_lock(&port->lock);
  if (ret < 0)
    {
      nxmutex_unlock(&port->txlock);
      return ret;
    }

  /* 'connected' is tested under 'lock': port_down() clears it before it
   * drains the pending list, so it always sees a transfer queued here.
   */

  if (!port->connected)
    {
      ret = -ENODEV;
      goto errout_with_locks;
    }

  /* The HCD interface allows one transfer per endpoint at a time */

  if (ep->inflight && !isoc)
    {
      ret = -EBUSY;
      goto errout_with_locks;
    }

  xfer = (FAR struct usbip_vhci_xfer_s *)sq_remfirst(&port->free);
  if (xfer == NULL)
    {
      uerr("ERROR: Port %d out of transfer containers\n",
           port->hport.hport.port);
      ret = -ENOMEM;
      goto errout_with_locks;
    }

  xfer->seqnum    = usbip_vhci_nextseq(port);
  xfer->cancelseq = 0;
  xfer->ep        = ep;
  xfer->buffer    = buffer;
  xfer->buflen    = buflen;
  xfer->callback  = callback;
  xfer->arg       = arg;
  xfer->receiving = false;
  xfer->sending   = true;
  xfer->dirin     = dirin;
  xfer->waiters   = NULL;
  xfer->npackets  = isoc ? div_round_up(buflen, ep->maxpacket) : 0;

  memset(&hdr, 0, sizeof(hdr));
  hdr.command   = USBIP_CMD_SUBMIT;
  hdr.seqnum    = xfer->seqnum;
  hdr.devid     = port->devid;
  hdr.direction = dirin ? USBIP_DIR_IN : USBIP_DIR_OUT;
  hdr.ep        = ep->epno;

  /* Peers may check the direction bit in transfer_flags too */

  hdr.u.cmd_submit.transfer_flags = (dirin ? USBIP_XFER_DIR_IN : 0) |
                                    (isoc ? USBIP_XFER_ISO_ASAP : 0);
  hdr.u.cmd_submit.transfer_buffer_length = buflen;
  hdr.u.cmd_submit.number_of_packets = xfer->npackets;
  hdr.u.cmd_submit.interval = ep->interval;

  if (req != NULL)
    {
      memcpy(hdr.u.cmd_submit.setup, req, USB_SIZEOF_CTRLREQ);
    }

  ep->inflight = true;
  n            = xfer->npackets;
  sq_addlast(&xfer->entry, &port->pending);

  nxmutex_unlock(&port->lock);

  usbip_hdr_encode(pdu, &hdr);

  /* A small OUT payload leaves in the same send as its header */

  if (!dirin && buflen > 0 && buflen <= USBIP_VHCI_INLINE)
    {
      memcpy(pdu + pdulen, buffer, buflen);
      pdulen += buflen;
      buflen  = 0;
    }

  ret = usbip_sendall(&port->psock, pdu, pdulen);
  if (ret >= 0 && !dirin && buflen > 0)
    {
      ret = usbip_sendall(&port->psock, buffer, buflen);
    }

  /* The packet descriptors follow: one packet per maxpacket slice of the
   * buffer, the last one shorter if the buffer ends inside it.
   */

  memset(&iso, 0, sizeof(iso));

  for (i = 0; i < n && ret >= 0; )
    {
      for (pdulen = 0; i < n && pdulen < sizeof(pdu); i++)
        {
          iso.length = MIN(ep->maxpacket, xfer->buflen - iso.offset);
          usbip_iso_encode(pdu + pdulen, &iso);
          iso.offset += ep->maxpacket;
          pdulen     += USBIP_SIZEOF_ISODESC;
        }

      ret = usbip_sendall(&port->psock, pdu, pdulen);
    }

  /* 'txlock' keeps the container from being reused until this is decided.
   * If the port failed during the send, port_down() left the transfer to
   * this thread.
   */

  nxmutex_lock(&port->lock);
  xfer->sending = false;
  orphan = (ret < 0 || !port->connected) && !xfer->receiving;
  if (orphan)
    {
      xfer->receiving = true;
    }

  nxmutex_unlock(&port->lock);
  nxmutex_unlock(&port->txlock);

  if (ret < 0)
    {
      uerr("ERROR: Port %d submit failed: %d\n",
           port->hport.hport.port, ret);
      usbip_vhci_port_down(port);
    }

  if (orphan)
    {
      nxmutex_lock(&port->lock);
      usbip_vhci_finish(port, xfer, -ESHUTDOWN, NULL);
    }

  return OK;

errout_with_locks:
  nxmutex_unlock(&port->lock);
  nxmutex_unlock(&port->txlock);
  return ret;
}

/****************************************************************************
 * Name: usbip_vhci_syncxfer
 *
 * Description:
 *   Submit a transfer and block until it completes, times out or fails.
 *   The blocking HCD methods are all layered on the asynchronous path.
 *
 * Returned Value:
 *   The number of bytes transferred, or a negated errno value.
 *
 ****************************************************************************/

static ssize_t usbip_vhci_syncxfer(FAR struct usbip_vhci_port_s *port,
                                   FAR struct usbip_vhci_ep_s *ep,
                                   FAR const struct usb_ctrlreq_s *req,
                                   FAR uint8_t *buffer, size_t buflen)
{
  int ret;

  ep->xfrd      = 0;
  ep->cancelled = false;

  ret = usbip_vhci_submit(port, ep, req, buffer, buflen,
                          usbip_vhci_syncdone, ep);
  if (ret < 0)
    {
      return ret;
    }

  ret = nxsem_tickwait_uninterruptible(&ep->iocsem,
          MSEC2TICK(CONFIG_USBIP_VHCI_XFER_TIMEOUT));
  if (ret < 0)
    {
      uinfo("Port %d EP%d transfer timed out\n",
            port->hport.hport.port, ep->epno);

      /* Every submitted transfer completes exactly once, so the callback is
       * waited for: after it 'buffer' is no longer referenced.
       */

      usbip_vhci_cancel(&port->drvr, ep);
      nxsem_wait_uninterruptible(&ep->iocsem);

      if (!ep->cancelled)
        {
          /* It completed, or the port went down, while being cancelled */

          return ep->xfrd;
        }

      /* An idle interrupt endpoint reports what a NAK does on a real
       * host controller.
       */

      return ep->xfrtype == USB_EP_ATTR_XFER_INT ? -EAGAIN : ret;
    }

  return ep->xfrd;
}

/****************************************************************************
 * Name: usbip_vhci_wait
 ****************************************************************************/

static int usbip_vhci_wait(FAR struct usbhost_connection_s *conn,
                           FAR struct usbhost_hubport_s **hport)
{
  int ret;
  int i;

  for (; ; )
    {
      for (i = 0; i < CONFIG_USBIP_VHCI_NPORTS; i++)
        {
          FAR struct usbip_vhci_port_s *port = &g_usbip_vhci.ports[i];
          FAR struct usbhost_hubport_s *connport = &port->hport.hport;

          if (connport->connected == port->connected)
            {
              continue;
            }

          connport->connected = port->connected;

          if (connport->connected)
            {
              nxmutex_lock(&g_usbip_vhci.lock);
              port->released = false;
              nxmutex_unlock(&g_usbip_vhci.lock);
            }
          else if (!connport->connected && connport->devclass != NULL)
            {
              /* usbhost_waiter() only enumerates; the disconnect side is
               * the HCD's responsibility.  The class driver releases the
               * port in DRVR_DISCONNECT once it is torn down.
               */

              CLASS_DISCONNECTED(connport->devclass);
              connport->devclass = NULL;
            }
          else if (!connport->connected)
            {
              usbip_vhci_release(port);
            }

          *hport = connport;
          return OK;
        }

      ret = nxsem_wait_uninterruptible(&g_usbip_vhci.pscsem);
      if (ret < 0)
        {
          return ret;
        }
    }
}

/****************************************************************************
 * Name: usbip_vhci_enumerate
 ****************************************************************************/

static int usbip_vhci_enumerate(FAR struct usbhost_connection_s *conn,
                                FAR struct usbhost_hubport_s *hport)
{
  FAR struct usbip_vhci_port_s *port;
  int ret;

  DEBUGASSERT(hport != NULL);
  port = (FAR struct usbip_vhci_port_s *)hport->drvr;

  uinfo("Enumerating port %d\n", hport->port);

  ret = usbhost_enumerate(hport, &hport->devclass);
  if (ret < 0)
    {
      uerr("ERROR: Enumeration of port %d failed: %d\n",
           hport->port, ret);
      usbip_vhci_port_down(port);
    }

  return ret;
}

/****************************************************************************
 * Name: usbip_vhci_ep0configure
 ****************************************************************************/

static int usbip_vhci_ep0configure(FAR struct usbhost_driver_s *drvr,
                                   usbhost_ep_t ep0, uint8_t funcaddr,
                                   uint8_t speed, uint16_t maxpacketsize)
{
  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_epalloc
 ****************************************************************************/

static int usbip_vhci_epalloc(FAR struct usbhost_driver_s *drvr,
                              FAR const struct usbhost_epdesc_s *epdesc,
                              FAR usbhost_ep_t *ep)
{
  FAR struct usbip_vhci_port_s *port =
                                (FAR struct usbip_vhci_port_s *)drvr;
  FAR struct usbip_vhci_ep_s *epinfo;

  DEBUGASSERT(drvr != NULL && epdesc != NULL && epdesc->hport != NULL &&
              ep != NULL);

  epinfo = kmm_zalloc(sizeof(struct usbip_vhci_ep_s));
  if (epinfo == NULL)
    {
      return -ENOMEM;
    }

  epinfo->epno     = epdesc->addr & USB_EP_ADDR_NUMBER_MASK;
  epinfo->dirin    = epdesc->in;
  epinfo->xfrtype  = epdesc->xfrtype;
  epinfo->interval = usbip_vhci_interval(port->hport.hport.speed,
                                         epdesc->xfrtype,
                                         epdesc->interval);

  /* A high-speed high-bandwidth endpoint carries up to three transactions
   * in one packet.
   */

  epinfo->maxpacket = (epdesc->mxpacketsize & USB_EP_MAX_PACKET_MASK) *
                      (USB_EP_MAX_PACKET_MULT(epdesc->mxpacketsize) + 1);
  nxsem_init(&epinfo->iocsem, 0, 0);

  uinfo("Port %d EP%d %s type %d interval %d\n",
        port->hport.hport.port, epinfo->epno,
        epinfo->dirin ? "IN" : "OUT", epinfo->xfrtype, epinfo->interval);

  *ep = epinfo;
  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_epfree
 ****************************************************************************/

static int usbip_vhci_epfree(FAR struct usbhost_driver_s *drvr,
                             usbhost_ep_t ep)
{
  FAR struct usbip_vhci_ep_s *epinfo = ep;

  DEBUGASSERT(drvr != NULL && epinfo != NULL);

  /* Reclaim any transfer still outstanding, otherwise the RX thread would
   * complete into freed memory.
   */

  usbip_vhci_cancel(drvr, ep);

  nxsem_destroy(&epinfo->iocsem);
  kmm_free(epinfo);
  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_alloc
 ****************************************************************************/

static int usbip_vhci_alloc(FAR struct usbhost_driver_s *drvr,
                            FAR uint8_t **buffer, FAR size_t *maxlen)
{
  DEBUGASSERT(drvr != NULL && buffer != NULL && maxlen != NULL);

  *buffer = kmm_malloc(CONFIG_USBIP_VHCI_DESCBUF);
  if (*buffer == NULL)
    {
      return -ENOMEM;
    }

  *maxlen = CONFIG_USBIP_VHCI_DESCBUF;
  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_free
 ****************************************************************************/

static int usbip_vhci_free(FAR struct usbhost_driver_s *drvr,
                           FAR uint8_t *buffer)
{
  DEBUGASSERT(drvr != NULL && buffer != NULL);

  kmm_free(buffer);
  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_ioalloc
 ****************************************************************************/

static int usbip_vhci_ioalloc(FAR struct usbhost_driver_s *drvr,
                              FAR uint8_t **buffer, size_t buflen)
{
  DEBUGASSERT(drvr != NULL && buffer != NULL && buflen > 0);

  *buffer = kumm_malloc(buflen);
  return *buffer != NULL ? OK : -ENOMEM;
}

/****************************************************************************
 * Name: usbip_vhci_iofree
 ****************************************************************************/

static int usbip_vhci_iofree(FAR struct usbhost_driver_s *drvr,
                             FAR uint8_t *buffer)
{
  DEBUGASSERT(drvr != NULL && buffer != NULL);

  kumm_free(buffer);
  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_ctrlin
 ****************************************************************************/

static int usbip_vhci_ctrlin(FAR struct usbhost_driver_s *drvr,
                             usbhost_ep_t ep0,
                             FAR const struct usb_ctrlreq_s *req,
                             FAR uint8_t *buffer)
{
  FAR struct usbip_vhci_port_s *port =
                                (FAR struct usbip_vhci_port_s *)drvr;
  FAR struct usbip_vhci_ep_s *ep = ep0;
  uint16_t len;
  ssize_t nxfrd;

  DEBUGASSERT(drvr != NULL && ep != NULL && req != NULL);

  len   = GETUINT16(req->len);
  nxfrd = usbip_vhci_syncxfer(port, ep, req, buffer, len);

  return nxfrd < 0 ? nxfrd : OK;
}

/****************************************************************************
 * Name: usbip_vhci_ctrlout
 ****************************************************************************/

static int usbip_vhci_ctrlout(FAR struct usbhost_driver_s *drvr,
                              usbhost_ep_t ep0,
                              FAR const struct usb_ctrlreq_s *req,
                              FAR const uint8_t *buffer)
{
  FAR struct usbip_vhci_port_s *port =
                                (FAR struct usbip_vhci_port_s *)drvr;
  FAR struct usbip_vhci_ep_s *ep = ep0;
  uint16_t len;
  ssize_t nxfrd;

  DEBUGASSERT(drvr != NULL && ep != NULL && req != NULL);

  if (req->req == USB_REQ_SETADDRESS &&
      req->type == (USB_REQ_DIR_OUT | USB_REQ_RECIPIENT_DEVICE))
    {
      /* The device keeps the address its real host controller gave it;
       * USB/IP addresses it by 'devid'.
       */

      uinfo("Port %d swallowed SET_ADDRESS\n", port->hport.hport.port);
      return OK;
    }

  len   = GETUINT16(req->len);
  nxfrd = usbip_vhci_syncxfer(port, ep, req, (FAR uint8_t *)buffer, len);

  return nxfrd < 0 ? nxfrd : OK;
}

/****************************************************************************
 * Name: usbip_vhci_transfer
 ****************************************************************************/

static ssize_t usbip_vhci_transfer(FAR struct usbhost_driver_s *drvr,
                                   usbhost_ep_t ep, FAR uint8_t *buffer,
                                   size_t buflen)
{
  FAR struct usbip_vhci_port_s *port =
                                (FAR struct usbip_vhci_port_s *)drvr;
  FAR struct usbip_vhci_ep_s *epinfo = ep;

  DEBUGASSERT(drvr != NULL && epinfo != NULL);

  /* An isochronous transfer completes once per packet */

  if (epinfo->xfrtype == USB_EP_ATTR_XFER_ISOC)
    {
      return -ENOTSUP;
    }

  return usbip_vhci_syncxfer(port, epinfo, NULL, buffer, buflen);
}

/****************************************************************************
 * Name: usbip_vhci_asynch
 ****************************************************************************/

#ifdef CONFIG_USBHOST_ASYNCH
static int usbip_vhci_asynch(FAR struct usbhost_driver_s *drvr,
                             usbhost_ep_t ep, FAR uint8_t *buffer,
                             size_t buflen, usbhost_asynch_t callback,
                             FAR void *arg)
{
  FAR struct usbip_vhci_port_s *port =
                                (FAR struct usbip_vhci_port_s *)drvr;
  FAR struct usbip_vhci_ep_s *epinfo = ep;

  DEBUGASSERT(drvr != NULL && epinfo != NULL && callback != NULL);

  if (epinfo->xfrtype == USB_EP_ATTR_XFER_ISOC &&
      (epinfo->maxpacket == 0 || buflen == 0))
    {
      return -EINVAL;
    }

  return usbip_vhci_submit(port, epinfo, NULL, buffer, buflen,
                           callback, arg);
}
#endif

/****************************************************************************
 * Name: usbip_vhci_cancel
 *
 * Description:
 *   Cancel the transfers outstanding on an endpoint, if any.  This blocks
 *   until they have been retired, because class drivers free their buffers
 *   as soon as cancel() returns.
 *
 ****************************************************************************/

static int usbip_vhci_cancel(FAR struct usbhost_driver_s *drvr,
                             usbhost_ep_t ep)
{
  FAR struct usbip_vhci_port_s *port =
                                (FAR struct usbip_vhci_port_s *)drvr;
  FAR struct usbip_vhci_ep_s *epinfo = ep;
  FAR struct usbip_vhci_xfer_s *xfer;
  uint8_t pdu[USBIP_SIZEOF_HEADER];
  struct usbip_vhci_waiter_s waiter;
  struct usbip_hdr_s hdr;
  bool first;
  int ret;

  DEBUGASSERT(drvr != NULL && epinfo != NULL);

  /* One transfer at a time: an isochronous endpoint may have several */

  for (; ; )
    {
      ret = nxmutex_lock(&port->lock);
      if (ret < 0)
        {
          return ret;
        }

      sq_for_every_entry(&port->pending, xfer, struct usbip_vhci_xfer_s,
                         entry)
        {
          if (xfer->ep == epinfo)
            {
              break;
            }
        }

      if (xfer == NULL)
        {
          nxmutex_unlock(&port->lock);
          return OK;
        }

      nxsem_init(&waiter.sem, 0, 0);
      first         = xfer->waiters == NULL;
      waiter.next   = xfer->waiters;
      xfer->waiters = &waiter;

      if (!first)
        {
          /* Another thread is cancelling it: wait for the same completion */

          nxmutex_unlock(&port->lock);
          nxsem_wait_uninterruptible(&waiter.sem);
          nxsem_destroy(&waiter.sem);
          continue;
        }

      memset(&hdr, 0, sizeof(hdr));

      /* A transfer whose reply is already arriving completes on its own;
       * only one still waiting for its reply is cancelled.
       */

      if (!xfer->receiving)
        {
          xfer->cancelseq = usbip_vhci_nextseq(port);

          hdr.command   = USBIP_CMD_UNLINK;
          hdr.seqnum    = xfer->cancelseq;
          hdr.devid     = port->devid;
          hdr.direction = epinfo->dirin ? USBIP_DIR_IN : USBIP_DIR_OUT;
          hdr.ep        = epinfo->epno;

          hdr.u.cmd_unlink.seqnum = xfer->seqnum;
        }

      nxmutex_unlock(&port->lock);

      if (hdr.command == USBIP_CMD_UNLINK)
        {
          usbip_hdr_encode(pdu, &hdr);

          ret = nxmutex_lock(&port->txlock);
          if (ret >= 0)
            {
              ret = port->connected ?
                    usbip_sendall(&port->psock, pdu, sizeof(pdu)) : -ENODEV;
              nxmutex_unlock(&port->txlock);
            }
        }

      if (ret >= 0)
        {
          ret = nxsem_tickwait_uninterruptible(&waiter.sem,
                  MSEC2TICK(CONFIG_USBIP_VHCI_CANCEL_TIMEOUT));
        }

      if (ret < 0)
        {
          /* The peer did not answer, so the connection is given up: that
           * retires the transfer, or makes the RX thread finish receiving
           * it.
           */

          uwarn("WARNING: Port %d EP%d cancel failed: %d\n",
                port->hport.hport.port, epinfo->epno, ret);

          usbip_vhci_port_down(port);
          nxsem_wait_uninterruptible(&waiter.sem);
        }

      nxsem_destroy(&waiter.sem);
    }
}

/****************************************************************************
 * Name: usbip_vhci_disconnect
 ****************************************************************************/

static void usbip_vhci_disconnect(FAR struct usbhost_driver_s *drvr,
                                  FAR struct usbhost_hubport_s *hport)
{
  DEBUGASSERT(hport != NULL);

  hport->devclass = NULL;
  usbip_vhci_release((FAR struct usbip_vhci_port_s *)drvr);
}

/****************************************************************************
 * Name: usbip_vhci_portinit
 *
 * Description:
 *   One-time initialization of a virtual port.
 *
 ****************************************************************************/

static void usbip_vhci_portinit(FAR struct usbip_vhci_port_s *port,
                                int portno)
{
  int i;

  port->drvr.ep0configure = usbip_vhci_ep0configure;
  port->drvr.epalloc      = usbip_vhci_epalloc;
  port->drvr.epfree       = usbip_vhci_epfree;
  port->drvr.alloc        = usbip_vhci_alloc;
  port->drvr.free         = usbip_vhci_free;
  port->drvr.ioalloc      = usbip_vhci_ioalloc;
  port->drvr.iofree       = usbip_vhci_iofree;
  port->drvr.ctrlin       = usbip_vhci_ctrlin;
  port->drvr.ctrlout      = usbip_vhci_ctrlout;
  port->drvr.transfer     = usbip_vhci_transfer;
#ifdef CONFIG_USBHOST_ASYNCH
  port->drvr.asynch       = usbip_vhci_asynch;
#endif
  port->drvr.cancel       = usbip_vhci_cancel;
  port->drvr.disconnect   = usbip_vhci_disconnect;

  port->hport.hport.drvr      = &port->drvr;
  port->hport.hport.ep0       = &port->ep0;
  port->hport.hport.port      = portno;
  port->hport.hport.speed     = USB_SPEED_HIGH;
  port->hport.hport.connected = false;
  port->hport.pdevgen         = &g_usbip_vhci.devgen;
#ifdef CONFIG_USBHOST_HUB
  port->hport.hport.parent    = NULL;
#endif

  port->ep0.epno     = 0;
  port->ep0.xfrtype  = USB_EP_ATTR_XFER_CONTROL;
  nxsem_init(&port->ep0.iocsem, 0, 0);

  nxmutex_init(&port->txlock);
  nxmutex_init(&port->lock);
  nxsem_init(&port->rxdone, 0, 0);
  nxsem_init(&port->relsem, 0, 0);
  port->released = true;

  sq_init(&port->pending);
  sq_init(&port->free);

  for (i = 0; i < CONFIG_USBIP_VHCI_NXFERS; i++)
    {
      sq_addlast(&port->xfers[i].entry, &port->free);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_vhci_complete
 ****************************************************************************/

void usbip_vhci_complete(FAR struct usbip_vhci_port_s *port,
                         FAR struct usbip_vhci_xfer_s *xfer, ssize_t result,
                         FAR const struct usbip_iso_s *iso)
{
  nxmutex_lock(&port->lock);
  usbip_vhci_finish(port, xfer, result, iso);
}

/****************************************************************************
 * Name: usbip_vhci_port_down
 ****************************************************************************/

void usbip_vhci_port_down(FAR struct usbip_vhci_port_s *port)
{
  FAR struct usbip_vhci_xfer_s *xfer;

  /* 'lock' makes this the only caller acting on the socket, and keeps
   * detach from closing it underneath.
   */

  nxmutex_lock(&port->lock);

  if (!port->connected)
    {
      nxmutex_unlock(&port->lock);
      return;
    }

  port->connected = false;

  /* Force the RX thread out of its receive */

  psock_shutdown(&port->psock, SHUT_RDWR);

  /* Complete everything outstanding, except a transfer the RX thread is
   * receiving into or one still being sent: their owners complete them.
   */

  for (; ; )
    {
      sq_for_every_entry(&port->pending, xfer, struct usbip_vhci_xfer_s,
                         entry)
        {
          if (!xfer->receiving && !xfer->sending)
            {
              break;
            }
        }

      if (xfer == NULL)
        {
          break;
        }

      usbip_vhci_finish(port, xfer, -ESHUTDOWN, NULL);
      nxmutex_lock(&port->lock);
    }

  nxmutex_unlock(&port->lock);

  /* Tell the connection waiter */

  nxsem_post(&g_usbip_vhci.pscsem);
}

/****************************************************************************
 * Name: usbip_vhci_attach
 ****************************************************************************/

int usbip_vhci_attach(FAR struct usbip_attach_s *attach)
{
  FAR struct usbip_vhci_port_s *port = NULL;
  FAR char *argv[2];
  char arg1[16];
  struct usbip_device_s dev;
  int portno;
  int ret;

  ret = nxmutex_lock(&g_usbip_vhci.lock);
  if (ret < 0)
    {
      return ret;
    }

  for (portno = 0; portno < CONFIG_USBIP_VHCI_NPORTS; portno++)
    {
      if (!g_usbip_vhci.ports[portno].inuse)
        {
          port = &g_usbip_vhci.ports[portno];
          port->inuse     = true;
          port->attaching = true;

          /* Released until usbip_vhci_wait() has seen the port connected.
           * The connection may be lost again before the waiter gets there,
           * and nobody would release the port then.
           */

          port->released  = true;
          nxsem_reset(&port->relsem, 0);
          break;
        }
    }

  nxmutex_unlock(&g_usbip_vhci.lock);

  if (port == NULL)
    {
      uerr("ERROR: No free virtual port\n");
      return -EBUSY;
    }

  attach->busid[USBIP_BUSID_SIZE - 1] = '\0';

  ret = usbip_vhci_import(&port->psock, &attach->addr, attach->busid,
                          &dev);
  if (ret < 0)
    {
      uerr("ERROR: Import of %s failed: %d\n", attach->busid, ret);
      goto errout_with_port;
    }

  ret = usbip_xfermode(&port->psock);
  if (ret < 0)
    {
      uerr("ERROR: Socket setup failed: %d\n", ret);
      psock_close(&port->psock);
      goto errout_with_port;
    }

  port->devid  = (dev.busnum << 16) | dev.devnum;
  port->vid    = dev.idvendor;
  port->pid    = dev.idproduct;
  port->seqnum = 0;
  strlcpy(port->busid, dev.busid, sizeof(port->busid));

  port->hport.hport.speed = dev.speed;

  snprintf(arg1, sizeof(arg1), "%d", portno);
  argv[0] = arg1;
  argv[1] = NULL;

  /* Set before the RX thread exists: the thread runs while it is set */

  port->connected = true;

  ret = kthread_create("usbip_rx", CONFIG_USBIP_VHCI_PRIO,
                       CONFIG_USBIP_VHCI_STACKSIZE, usbip_vhci_rxthread,
                       argv);
  if (ret < 0)
    {
      uerr("ERROR: Failed to start the RX thread: %d\n", ret);
      port->connected = false;
      psock_close(&port->psock);
      goto errout_with_port;
    }

  port->attaching = false;
  nxsem_post(&g_usbip_vhci.pscsem);

  uinfo("Attached %s to port %d, devid %08" PRIx32 " speed %" PRIu32
        "\n", port->busid, portno, port->devid, dev.speed);

  attach->port = portno;
  return OK;

errout_with_port:
  port->attaching = false;
  port->inuse     = false;
  return ret;
}

/****************************************************************************
 * Name: usbip_vhci_detach
 ****************************************************************************/

int usbip_vhci_detach(int portno)
{
  FAR struct usbip_vhci_port_s *port;

  if (portno < 0 || portno >= CONFIG_USBIP_VHCI_NPORTS)
    {
      return -EINVAL;
    }

  /* One detach at a time: the RX thread posts 'rxdone' only once */

  nxmutex_lock(&g_usbip_vhci.lock);

  port = &g_usbip_vhci.ports[portno];
  if (!port->inuse || port->attaching || port->detaching)
    {
      nxmutex_unlock(&g_usbip_vhci.lock);
      return port->inuse ? -EBUSY : -ENODEV;
    }

  port->detaching = true;
  nxmutex_unlock(&g_usbip_vhci.lock);

  usbip_vhci_port_down(port);

  /* Wait for the RX thread to leave the socket before closing it */

  nxsem_wait_uninterruptible(&port->rxdone);

  /* The old class instance must be gone before the port is reused */

  for (; ; )
    {
      bool released;

      nxmutex_lock(&g_usbip_vhci.lock);
      released = port->released;
      nxmutex_unlock(&g_usbip_vhci.lock);

      if (released)
        {
          break;
        }

      nxsem_wait_uninterruptible(&port->relsem);
    }

  /* A sender that passed its 'connected' test still holds 'txlock' */

  nxmutex_lock(&port->txlock);
  nxmutex_lock(&port->lock);
  psock_close(&port->psock);
  nxmutex_unlock(&port->lock);
  nxmutex_unlock(&port->txlock);

  nxmutex_lock(&g_usbip_vhci.lock);
  port->detaching = false;
  port->inuse     = false;
  nxmutex_unlock(&g_usbip_vhci.lock);

  uinfo("Detached port %d\n", portno);
  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_portinfo
 ****************************************************************************/

int usbip_vhci_portinfo(FAR struct usbip_portinfo_s *info)
{
  FAR struct usbip_vhci_port_s *port;
  int portno = info->port;

  if (portno < 0 || portno >= CONFIG_USBIP_VHCI_NPORTS)
    {
      return -EINVAL;
    }

  port = &g_usbip_vhci.ports[portno];

  memset(info, 0, sizeof(*info));
  info->port   = portno;
  info->status = USBIP_PORT_FREE;

  nxmutex_lock(&g_usbip_vhci.lock);

  if (port->inuse && !port->attaching)
    {
      info->status = USBIP_PORT_INUSE;
      info->devid  = port->devid;
      info->speed  = port->hport.hport.speed;
      info->vid    = port->vid;
      info->pid    = port->pid;
      strlcpy(info->busid, port->busid, sizeof(info->busid));
    }

  nxmutex_unlock(&g_usbip_vhci.lock);
  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_initialize
 ****************************************************************************/

int usbip_vhci_initialize(void)
{
  int ret;
  int i;

  nxmutex_init(&g_usbip_vhci.lock);
  nxsem_init(&g_usbip_vhci.pscsem, 0, 0);

  ret = usbhost_devaddr_initialize(&g_usbip_vhci.devgen);
  if (ret < 0)
    {
      uerr("ERROR: usbhost_devaddr_initialize failed: %d\n", ret);
      return ret;
    }

  for (i = 0; i < CONFIG_USBIP_VHCI_NPORTS; i++)
    {
      usbip_vhci_portinit(&g_usbip_vhci.ports[i], i);
    }

  ret = usbip_vhci_devinit();
  if (ret < 0)
    {
      return ret;
    }

  ret = usbhost_waiter_initialize(&g_usbip_vhci_conn);
  if (ret < 0)
    {
      uerr("ERROR: usbhost_waiter_initialize failed: %d\n", ret);
      unregister_driver(USBIP_VHCI_DEVPATH);
      return ret;
    }

  uinfo("USB/IP vhci ready with %d ports\n",
        CONFIG_USBIP_VHCI_NPORTS);
  return OK;
}
