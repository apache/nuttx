/****************************************************************************
 * drivers/usbip/usbip_vhci_op.c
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
#include <limits.h>
#include <netinet/in.h>
#include <sys/param.h>
#include <sys/socket.h>
#include <sys/time.h>

#include <nuttx/net/net.h>
#include <nuttx/usb/usbip.h>

#include "usbip_common.h"
#include "usbip_vhci.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_vhci_request
 *
 * Description:
 *   Connect to a server, send one "op" request and consume the reply
 *   header.  The socket is left open only on success.
 *
 ****************************************************************************/

static int usbip_vhci_request(FAR struct socket *psock,
                              FAR const struct sockaddr_storage *addr,
                              uint16_t req, FAR const char *busid)
{
  struct timeval tv;
  socklen_t addrlen;
  uint16_t code;
  int ret;

  addrlen = addr->ss_family == AF_INET6 ? sizeof(struct sockaddr_in6) :
                                          sizeof(struct sockaddr_in);

  ret = psock_socket(addr->ss_family, SOCK_STREAM, 0, psock);
  if (ret < 0)
    {
      return ret;
    }

  tv.tv_sec  = CONFIG_USBIP_VHCI_XFER_TIMEOUT / 1000;
  tv.tv_usec = (CONFIG_USBIP_VHCI_XFER_TIMEOUT % 1000) * 1000;
  psock_setsockopt(psock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  ret = psock_connect(psock, (FAR const struct sockaddr *)addr, addrlen);
  if (ret >= 0)
    {
      ret = usbip_send_op(psock, req, 0);
    }

  if (ret >= 0 && busid != NULL)
    {
      ret = usbip_send_busid(psock, busid);
    }

  if (ret >= 0)
    {
      ret = usbip_recv_op(psock, &code);
    }

  if (ret >= 0 && code != (req & ~USBIP_OP_REQUEST))
    {
      uerr("ERROR: Unexpected reply code 0x%04x\n", code);
      ret = -EPROTO;
    }

  if (ret < 0)
    {
      psock_close(psock);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_vhci_import
 ****************************************************************************/

int usbip_vhci_import(FAR struct socket *psock,
                      FAR const struct sockaddr_storage *addr,
                      FAR const char *busid, FAR struct usbip_device_s *dev)
{
  int ret;

  ret = usbip_vhci_request(psock, addr, USBIP_OP_REQ_IMPORT, busid);
  if (ret < 0)
    {
      return ret;
    }

  ret = usbip_recv_device(psock, dev, false);
  if (ret < 0)
    {
      psock_close(psock);
    }

  return ret;
}

/****************************************************************************
 * Name: usbip_vhci_devlist
 ****************************************************************************/

int usbip_vhci_devlist(FAR struct usbip_devlist_s *list)
{
  struct socket psock;
  uint32_t ndevs;
  int ret;
  int n;
  int i;

  ret = usbip_vhci_request(&psock, &list->addr, USBIP_OP_REQ_DEVLIST, NULL);
  if (ret < 0)
    {
      return ret;
    }

  ret = usbip_recv_ndevs(&psock, &ndevs);
  n   = ret < 0 ? 0 : MIN(ndevs, INT_MAX);

  /* Records beyond 'maxdevs' are left unread: the connection is closed */

  for (i = 0; ret >= 0 && i < n && i < list->maxdevs; i++)
    {
      ret = usbip_recv_device(&psock, &list->devs[i], true);
    }

  psock_close(&psock);

  if (ret >= 0)
    {
      list->ndevs = i;
    }

  return ret;
}
