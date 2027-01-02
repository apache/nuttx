/****************************************************************************
 * drivers/usbip/usbip_stub_srv.c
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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <netinet/in.h>
#include <sys/param.h>
#include <sys/socket.h>
#include <sys/time.h>

#include <nuttx/kthread.h>
#include <nuttx/mutex.h>
#include <nuttx/net/net.h>
#include <nuttx/signal.h>
#include <nuttx/usb/usbip.h>

#include "usbip_common.h"
#include "usbip_stub.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* One listener per address family: an AF_INET6 socket does not accept
 * IPv4 clients.
 */

static const sa_family_t g_usbip_stub_family[] =
{
#ifdef CONFIG_NET_IPv4
  AF_INET,
#endif
#ifdef CONFIG_NET_IPv6
  AF_INET6,
#endif
};

#define USBIP_STUB_NLISTEN  nitems(g_usbip_stub_family)

static struct socket g_usbip_stub_lsock[USBIP_STUB_NLISTEN];

/* The server threads handle one client at a time and share this record */

static mutex_t g_usbip_stub_srvlock = NXMUTEX_INITIALIZER;
static struct usbip_devinfo_s g_usbip_stub_info;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_devlist
 *
 * Description:
 *   Answer one OP_REQ_DEVLIST.
 *
 ****************************************************************************/

static int usbip_stub_devlist(FAR struct socket *conn)
{
  FAR struct usbip_devinfo_s *info = &g_usbip_stub_info;
  uint32_t ndevs = 0;
  int ret;
  int i;

  for (i = 0; i < CONFIG_USBIP_STUB_NDEVS; i++)
    {
      info->index = i;
      if (usbip_stub_devinfo(info) >= 0)
        {
          ndevs++;
        }
    }

  ret = usbip_send_op(conn, USBIP_OP_REP_DEVLIST, 0);
  if (ret >= 0)
    {
      ret = usbip_send_ndevs(conn, ndevs);
    }

  for (i = 0; ret >= 0 && i < CONFIG_USBIP_STUB_NDEVS && ndevs > 0; i++)
    {
      info->index = i;
      if (usbip_stub_devinfo(info) >= 0)
        {
          ret = usbip_send_device(conn, &info->dev, true);
          ndevs--;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: usbip_stub_import
 *
 * Description:
 *   Answer one OP_REQ_IMPORT and, on success, start serving the device on
 *   the connection.
 *
 ****************************************************************************/

static int usbip_stub_import(FAR struct socket *conn)
{
  FAR struct usbip_devinfo_s *info = &g_usbip_stub_info;
  FAR struct usbip_stub_dev_s *dev;
  char busid[USBIP_BUSID_SIZE];
  int ret;

  ret = usbip_recv_busid(conn, busid);
  if (ret < 0)
    {
      return ret;
    }

  /* Export before answering: the client must not be told that an import
   * succeeded when the device cannot be served.
   */

  dev = usbip_stub_finddev(busid);
  if (dev != NULL)
    {
      info->index = dev - g_usbip_stub.devs;
      ret = usbip_stub_devinfo(info);
    }
  else
    {
      ret = -ENODEV;
    }

  if (ret >= 0)
    {
      ret = usbip_stub_export(dev, conn);
    }

  if (ret < 0)
    {
      uerr("ERROR: Cannot export '%s': %d\n", busid, ret);
      usbip_send_op(conn, USBIP_OP_REP_IMPORT, 1);
      return ret;
    }

  ret = usbip_send_op(conn, USBIP_OP_REP_IMPORT, 0);
  if (ret >= 0)
    {
      ret = usbip_send_device(conn, &info->dev, false);
    }

  if (ret < 0)
    {
      usbip_stub_unexport(dev);
      return ret;
    }

  return OK;
}

/****************************************************************************
 * Name: usbip_stub_server
 *
 * Description:
 *   Accept connections and answer one "op" request on each.
 *
 ****************************************************************************/

static int usbip_stub_server(int argc, FAR char *argv[])
{
  FAR struct socket *lsock = &g_usbip_stub_lsock[atoi(argv[1])];
  struct socket conn;
  uint16_t code;
  struct timeval tv;
  int ret;

  for (; ; )
    {
      ret = psock_accept(lsock, NULL, NULL, &conn, 0);
      if (ret < 0)
        {
          if (ret != -EINTR && ret != -EAGAIN)
            {
              uerr("ERROR: psock_accept failed: %d\n", ret);
              nxsig_sleep(1);
            }

          continue;
        }

      /* A silent client must not hold up the next one */

      tv.tv_sec  = 5;
      tv.tv_usec = 0;
      psock_setsockopt(&conn, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
      psock_setsockopt(&conn, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

      nxmutex_lock(&g_usbip_stub_srvlock);

      ret = usbip_recv_op(&conn, &code);
      if (ret >= 0)
        {
          switch (code)
            {
              case USBIP_OP_REQ_DEVLIST:
                usbip_stub_devlist(&conn);
                break;

              case USBIP_OP_REQ_IMPORT:
                usbip_stub_import(&conn);
                break;

              default:
                uerr("ERROR: Unknown op 0x%04x\n", code);
                break;
            }
        }

      nxmutex_unlock(&g_usbip_stub_srvlock);

      /* An exported device serves its own clone of the connection */

      psock_close(&conn);
    }

  return OK;
}

/****************************************************************************
 * Name: usbip_stub_listen
 *
 * Description:
 *   Open, bind and listen on the wildcard address of one address family.
 *
 ****************************************************************************/

static int usbip_stub_listen(FAR struct socket *lsock, sa_family_t family,
                             uint16_t port)
{
  struct sockaddr_storage addr;
  socklen_t addrlen;
  int on = 1;
  int ret;

  ret = psock_socket(family, SOCK_STREAM, 0, lsock);
  if (ret < 0)
    {
      return ret;
    }

  psock_setsockopt(lsock, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));

  /* The wildcard address is all zeroes in both families */

  memset(&addr, 0, sizeof(addr));
  addr.ss_family = family;

  if (family == AF_INET6)
    {
      ((FAR struct sockaddr_in6 *)&addr)->sin6_port = htons(port);
      addrlen = sizeof(struct sockaddr_in6);
    }
  else
    {
      ((FAR struct sockaddr_in *)&addr)->sin_port = htons(port);
      addrlen = sizeof(struct sockaddr_in);
    }

  ret = psock_bind(lsock, (FAR struct sockaddr *)&addr, addrlen);
  if (ret >= 0)
    {
      ret = psock_listen(lsock, CONFIG_USBIP_STUB_NDEVS);
    }

  if (ret < 0)
    {
      psock_close(lsock);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_start
 ****************************************************************************/

int usbip_stub_start(uint16_t port)
{
  FAR char *argv[2];
  char arg1[4];
  int err = OK;
  int ret = OK;
  int i;

  if (port == 0)
    {
      port = USBIP_PORT;
    }

  nxmutex_lock(&g_usbip_stub.lock);

  if (g_usbip_stub.serving)
    {
      nxmutex_unlock(&g_usbip_stub.lock);
      return -EBUSY;
    }

  /* Bind every family before starting any thread, so that a busy port
   * leaves nothing running.
   */

  for (i = 0; i < USBIP_STUB_NLISTEN; i++)
    {
      ret = usbip_stub_listen(&g_usbip_stub_lsock[i],
                              g_usbip_stub_family[i], port);
      if (ret < 0)
        {
          break;
        }
    }

  if (ret < 0)
    {
      while (--i >= 0)
        {
          psock_close(&g_usbip_stub_lsock[i]);
        }

      nxmutex_unlock(&g_usbip_stub.lock);
      uerr("ERROR: Failed to start the server: %d\n", ret);
      return ret;
    }

  argv[0] = arg1;
  argv[1] = NULL;

  for (i = 0; i < USBIP_STUB_NLISTEN; i++)
    {
      snprintf(arg1, sizeof(arg1), "%d", i);

      ret = kthread_create("usbip_stub_srv", CONFIG_USBIP_STUB_PRIO,
                           CONFIG_USBIP_STUB_STACKSIZE,
                           usbip_stub_server, argv);
      if (ret < 0)
        {
          /* A thread already started cannot be stopped, so its family
           * keeps being served; the failure is still reported.
           */

          uerr("ERROR: Failed to start a server thread: %d\n", ret);
          psock_close(&g_usbip_stub_lsock[i]);
          err = ret;
        }
      else
        {
          g_usbip_stub.serving = true;
        }
    }

  nxmutex_unlock(&g_usbip_stub.lock);
  return err;
}
