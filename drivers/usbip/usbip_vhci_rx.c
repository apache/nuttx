/****************************************************************************
 * drivers/usbip/usbip_vhci_rx.c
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
#include <nuttx/net/net.h>
#include <nuttx/semaphore.h>

#include "usbip_common.h"
#include "usbip_vhci.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_vhci_findseq
 *
 * Description:
 *   Look up a pending transfer by the sequence number of its CMD_SUBMIT
 *   or, with 'cancel' set, of its CMD_UNLINK.  Must be called with 'lock'
 *   held.  Zero matches nothing.
 *
 ****************************************************************************/

static FAR struct usbip_vhci_xfer_s *
usbip_vhci_findseq(FAR struct usbip_vhci_port_s *port, uint32_t seqnum,
                   bool cancel)
{
  FAR struct usbip_vhci_xfer_s *xfer;

  sq_for_every_entry(&port->pending, xfer, struct usbip_vhci_xfer_s, entry)
    {
      if (seqnum != 0 && (cancel ? xfer->cancelseq : xfer->seqnum) == seqnum)
        {
          break;
        }
    }

  return xfer;
}

/****************************************************************************
 * Name: usbip_vhci_ret_iso
 *
 * Description:
 *   Finish the USBIP_RET_SUBMIT of an isochronous transfer, whose payload
 *   has been received: read the packet descriptors and move each packet,
 *   which arrives packed against the previous one, to its own slice of the
 *   buffer.
 *
 * Returned Value:
 *   Zero (OK) if the stream is still usable, or a negated errno value.
 *
 ****************************************************************************/

static int usbip_vhci_ret_iso(FAR struct usbip_vhci_port_s *port,
                              FAR struct usbip_vhci_xfer_s *xfer,
                              FAR struct usbip_hdr_s *hdr, size_t actual)
{
  uint8_t buf[USBIP_VHCI_ISOCHUNK * USBIP_SIZEOF_ISODESC];
  FAR struct usbip_iso_s *iso;
  size_t maxpacket = xfer->ep->maxpacket;
  size_t total = 0;
  int n = xfer->npackets;
  int ret = OK;
  int i;
  int j;

  if (hdr->u.ret_submit.number_of_packets != n)
    {
      uerr("ERROR: Port %d expected %d packets, got %" PRId32 "\n",
           port->hport.hport.port, n, hdr->u.ret_submit.number_of_packets);
      ret = -EPROTO;
    }

  if (ret >= 0 && n > port->niso)
    {
      iso = kmm_realloc(port->iso, n * sizeof(struct usbip_iso_s));
      if (iso == NULL)
        {
          ret = -ENOMEM;
        }
      else
        {
          port->iso  = iso;
          port->niso = n;
        }
    }

  if (ret < 0)
    {
      usbip_vhci_complete(port, xfer, ret, NULL);
      return -EPROTO;
    }

  iso = port->iso;

  for (i = 0; i < n && ret >= 0; i += j)
    {
      int chunk = MIN(n - i, USBIP_VHCI_ISOCHUNK);

      ret = usbip_recvall(&port->psock, buf, chunk * USBIP_SIZEOF_ISODESC);

      for (j = 0; j < chunk && ret >= 0; j++)
        {
          usbip_iso_decode(&iso[i + j], buf + j * USBIP_SIZEOF_ISODESC);

          /* Each packet must fit the slice it was given */

          if (iso[i + j].actual > MIN(maxpacket,
                                      xfer->buflen - (i + j) * maxpacket))
            {
              ret = -EPROTO;
            }

          total += iso[i + j].actual;
        }
    }

  if (ret >= 0 && xfer->dirin && total != actual)
    {
      ret = -EPROTO;
    }

  if (ret < 0)
    {
      usbip_vhci_complete(port, xfer, ret, NULL);
      return ret;
    }

  /* Last packet first: a packet moves up, never over one still to move */

  for (i = n - 1; i > 0 && xfer->dirin; i--)
    {
      total -= iso[i].actual;
      memmove(xfer->buffer + i * maxpacket, xfer->buffer + total,
              iso[i].actual);
    }

  if (hdr->u.ret_submit.status != 0)
    {
      usbip_vhci_complete(port, xfer,
                          usbip_status2errno(hdr->u.ret_submit.status),
                          NULL);
    }
  else
    {
      usbip_vhci_complete(port, xfer, 0, iso);
    }

  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_ret_submit
 *
 * Description:
 *   Handle one USBIP_RET_SUBMIT.
 *
 * Returned Value:
 *   Zero (OK) if the stream is still usable, or a negated errno value if
 *   the connection must be torn down.
 *
 ****************************************************************************/

static int usbip_vhci_ret_submit(FAR struct usbip_vhci_port_s *port,
                                 FAR struct usbip_hdr_s *hdr)
{
  FAR struct usbip_vhci_xfer_s *xfer;
  size_t actual;
  ssize_t result;
  int ret;

  if (hdr->u.ret_submit.actual_length < 0)
    {
      uerr("ERROR: Negative actual_length %" PRId32 "\n",
           hdr->u.ret_submit.actual_length);
      return -EPROTO;
    }

  actual = hdr->u.ret_submit.actual_length;

  nxmutex_lock(&port->lock);
  xfer = usbip_vhci_findseq(port, hdr->seqnum, false);
  if (xfer != NULL)
    {
      /* Nothing else may retire it while its payload is received */

      xfer->receiving = true;
    }

  nxmutex_unlock(&port->lock);

  if (xfer == NULL)
    {
      /* Only the transfer tells whether data follows: a reply's direction
       * field is not reliable.
       */

      uwarn("WARNING: Port %d unknown seqnum %" PRIu32 ", %zu bytes\n",
            port->hport.hport.port, hdr->seqnum, actual);
      return actual > 0 ? -EPROTO : OK;
    }

  if (xfer->dirin && actual > 0)
    {
      if (actual > xfer->buflen)
        {
          uerr("ERROR: Port %d overrun: %zu > %zu\n",
               port->hport.hport.port, actual, xfer->buflen);
          usbip_vhci_complete(port, xfer, -EOVERFLOW, NULL);
          return -EPROTO;
        }

      ret = usbip_recvall(&port->psock, xfer->buffer, actual);
      if (ret < 0)
        {
          usbip_vhci_complete(port, xfer, ret, NULL);
          return ret;
        }
    }

  if (xfer->npackets > 0)
    {
      return usbip_vhci_ret_iso(port, xfer, hdr, actual);
    }

  if (hdr->u.ret_submit.status != 0)
    {
      result = usbip_status2errno(hdr->u.ret_submit.status);
    }
  else
    {
      result = MIN(actual, xfer->buflen);
    }

  usbip_vhci_complete(port, xfer, result, NULL);
  return OK;
}

/****************************************************************************
 * Name: usbip_vhci_ret_unlink
 *
 * Description:
 *   Handle one USBIP_RET_UNLINK.  The sequence number in the header is that
 *   of our CMD_UNLINK, not of the transfer being cancelled.  The status is
 *   -ECONNRESET when the cancel took effect and zero when the transfer had
 *   already completed, in which case a RET_SUBMIT was sent for it and the
 *   transfer is already gone.
 *
 ****************************************************************************/

static void usbip_vhci_ret_unlink(FAR struct usbip_vhci_port_s *port,
                                  FAR struct usbip_hdr_s *hdr)
{
  FAR struct usbip_vhci_xfer_s *xfer;

  nxmutex_lock(&port->lock);
  xfer = usbip_vhci_findseq(port, hdr->seqnum, true);
  if (xfer != NULL)
    {
      /* From here on only this thread may retire it */

      xfer->receiving     = true;
      xfer->ep->cancelled = true;
    }

  nxmutex_unlock(&port->lock);

  if (xfer == NULL)
    {
      uinfo("Port %d cancel %" PRIu32 " raced a completion\n",
            port->hport.hport.port, hdr->seqnum);
      return;
    }

  usbip_vhci_complete(port, xfer, -ESHUTDOWN, NULL);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_vhci_rxthread
 ****************************************************************************/

int usbip_vhci_rxthread(int argc, FAR char *argv[])
{
  FAR struct usbip_vhci_port_s *port;
  uint8_t pdu[USBIP_SIZEOF_HEADER];
  struct usbip_hdr_s hdr;
  int portno;
  int ret;

  portno = atoi(argv[1]);
  port   = &g_usbip_vhci.ports[portno];

  uinfo("Port %d RX thread started\n", portno);

  while (port->connected)
    {
      ret = usbip_recvhdr(&port->psock, pdu);
      if (ret == -EAGAIN)
        {
          continue;
        }

      if (ret < 0)
        {
          uinfo("Port %d receive ended: %d\n", portno, ret);
          break;
        }

      usbip_hdr_decode(&hdr, pdu);

      switch (hdr.command)
        {
          case USBIP_RET_SUBMIT:
            ret = usbip_vhci_ret_submit(port, &hdr);
            if (ret < 0)
              {
                goto done;
              }
            break;

          case USBIP_RET_UNLINK:
            usbip_vhci_ret_unlink(port, &hdr);
            break;

          default:
            uerr("ERROR: Port %d unexpected command %" PRIu32 "\n",
                 portno, hdr.command);
            goto done;
        }
    }

done:
  usbip_vhci_port_down(port);

  kmm_free(port->iso);
  port->iso  = NULL;
  port->niso = 0;

  uinfo("Port %d RX thread exiting\n", portno);
  nxsem_post(&port->rxdone);
  return 0;
}
