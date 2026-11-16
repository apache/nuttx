/****************************************************************************
 * fs/v9fs/socket_9p.c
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

#include <sys/param.h>
#include <errno.h>
#include <stdbool.h>
#include <string.h>
#include <nuttx/kmalloc.h>
#include <arpa/inet.h>
#include <nuttx/net/net.h>
#include <nuttx/fs/fs.h>
#include <nuttx/sched.h>
#include <nuttx/semaphore.h>

#include "client.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define V9FS_HEADER_OFFSET 7
#define V9FS_DEAFULT_PORT ":563"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct socket_9p_priv_s
{
  struct v9fs_transport_s transport;
  struct socket psock;
  mutex_t lock;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int socket_9p_create(FAR struct v9fs_transport_s **transport,
                            FAR const char *args);
static int socket_9p_request(FAR struct v9fs_transport_s *transport,
                             FAR struct v9fs_payload_s *payload);
static void socket_9p_destroy(FAR struct v9fs_transport_s *transport);

/****************************************************************************
 * Public Data
 ****************************************************************************/

const struct v9fs_transport_ops_s g_socket_9p_transport_ops =
{
  socket_9p_create,  /* create */
  socket_9p_request, /* request */
  socket_9p_destroy, /* close */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: socket_9p_create
 ****************************************************************************/

static int socket_9p_create(FAR struct v9fs_transport_s **transport,
                            FAR const char *args)
{
  FAR struct socket_9p_priv_s *priv;
  struct sockaddr_in sin;
  FAR const char *port;
  FAR const char *addr;
  int ret;

  /* Parse IP and port */

  addr = strstr(args, "tag=");
  if (addr == NULL)
    {
      return -EINVAL;
    }

  addr += 4;
  port = strchr(addr, ':');
  if (port == NULL)
    {
      /* set default port */

      port = V9FS_DEAFULT_PORT;
    }

  priv = kmm_zalloc(sizeof(struct socket_9p_priv_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  ret = psock_socket(PF_INET, SOCK_STREAM, IPPROTO_TCP, &priv->psock);
  if (ret < 0)
    {
      kmm_free(priv);
      return ret;
    }

  sin.sin_family = PF_INET;
  sin.sin_port = htons(atoi(port + 1));
  sin.sin_addr.s_addr = inet_addr(addr);
  ret = psock_connect(&priv->psock, (FAR const struct sockaddr *)&sin,
                      sizeof(sin));
  if (ret < 0)
    {
      goto out;
    }

  nxmutex_init(&priv->lock);
  priv->transport.ops = &g_socket_9p_transport_ops;
  *transport = &priv->transport;
  return 0;

out:
  psock_close(&priv->psock);
  kmm_free(priv);
  return ret;
}

/****************************************************************************
 * Name: socket_9p_xfer
 *
 * Description:
 *   Move all the bytes of an iovec array over the socket.  A signal
 *   (-EINTR) or a short transfer does not end it: a 9P stream that stopped
 *   in the middle of a message would be out of step for every later
 *   request.
 *
 ****************************************************************************/

static int socket_9p_xfer(FAR struct socket *psock, FAR struct iovec *iov,
                          size_t count, bool send)
{
  struct msghdr msg;
  ssize_t ret;

  while (count > 0)
    {
      if (iov->iov_len == 0)
        {
          iov++;
          count--;
          continue;
        }

      memset(&msg, 0, sizeof(msg));
      msg.msg_iov    = iov;
      msg.msg_iovlen = count;

      ret = send ? psock_sendmsg(psock, &msg, 0) :
                   psock_recvmsg(psock, &msg, MSG_WAITALL);
      if (ret == -EINTR || ret == -EAGAIN)
        {
          continue;
        }

      if (ret < 0)
        {
          return ret;
        }

      if (ret == 0)
        {
          return -ECONNRESET;
        }

      while (ret > 0 && count > 0)
        {
          if (ret >= iov->iov_len)
            {
              ret -= iov->iov_len;
              iov->iov_len = 0;
              iov++;
              count--;
            }
          else
            {
              iov->iov_base = (FAR char *)iov->iov_base + ret;
              iov->iov_len -= ret;
              ret = 0;
            }
        }
    }

  return OK;
}

/****************************************************************************
 * Name: socket_9p_request
 ****************************************************************************/

static int socket_9p_request(FAR struct v9fs_transport_s *transport,
                             FAR struct v9fs_payload_s *payload)
{
  FAR struct socket_9p_priv_s *priv =
                              (FAR struct socket_9p_priv_s *)transport;
  FAR char *header = payload->riov[0].iov_base;
  size_t size = payload->riov[0].iov_len;
  FAR struct tcb_s *tcb;
  uint32_t flags;
  size_t index;
  size_t len;
  int ret;

  /* The request and its reply go over the socket whole, or the stream is
   * out of step for every later request of every process.  So no signal
   * and no cancellation ends a wait of the transfer (a cancellation acts
   * when the system call returns), as with virtio-9p.
   */

  NXSEM_SET_UNINTERRUPTIBLE(tcb, flags);
  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      goto errout;
    }

  ret = socket_9p_xfer(&priv->psock, payload->wiov, payload->wcount, true);
  if (ret < 0)
    {
      goto out;
    }

  /* The header gives the size of the reply.  riov[0] is set up for the
   * header, then for the rest of its buffer; its iov_base is put back at
   * the end for v9fs_transport_done(), which reads the header there.
   */

  payload->riov[0].iov_len = V9FS_HEADER_OFFSET;
  ret = socket_9p_xfer(&priv->psock, payload->riov, 1, false);
  if (ret < 0)
    {
      goto out;
    }

  len = v9fs_parse_size(header);
  len = len > V9FS_HEADER_OFFSET ? len - V9FS_HEADER_OFFSET : 0;

  /* The rest of the reply goes after the header, into the buffers of the
   * payload
   */

  payload->riov[0].iov_base = header + V9FS_HEADER_OFFSET;
  payload->riov[0].iov_len  = size - V9FS_HEADER_OFFSET;
  for (index = 0; index < payload->rcount; index++)
    {
      payload->riov[index].iov_len = MIN(len, payload->riov[index].iov_len);
      len -= payload->riov[index].iov_len;
    }

  ret = socket_9p_xfer(&priv->psock, payload->riov, payload->rcount, false);

  /* A reply longer than the buffers: read the rest and drop it, so that
   * the next reply starts at a message boundary
   */

  if (ret >= 0 && len > 0)
    {
      struct iovec iov;
      char drop[64];

      while (ret >= 0 && len > 0)
        {
          iov.iov_base = drop;
          iov.iov_len  = MIN(len, sizeof(drop));
          len -= iov.iov_len;
          ret = socket_9p_xfer(&priv->psock, &iov, 1, false);
        }

      if (ret >= 0)
        {
          ret = -EIO;
        }
    }

out:
  payload->riov[0].iov_base = header;
  nxmutex_unlock(&priv->lock);

errout:
  NXSEM_RESTORE_UNINTERRUPTIBLE(tcb, flags);
  v9fs_transport_done(payload, ret < 0 ? ret : 0);
  return 0;
}

/****************************************************************************
 * Name: socket_9p_destroy
 ****************************************************************************/

static void socket_9p_destroy(FAR struct v9fs_transport_s *transport)
{
  FAR struct socket_9p_priv_s *priv =
                              (FAR struct socket_9p_priv_s *)transport;

  psock_close(&priv->psock);
  nxmutex_destroy(&priv->lock);
  kmm_free(priv);
}
