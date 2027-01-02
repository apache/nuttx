/****************************************************************************
 * drivers/usbip/usbip_common.c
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
#include <string.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/param.h>
#include <sys/socket.h>
#include <sys/time.h>

#include <nuttx/net/net.h>

#include "usbip_common.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Size of the stack buffer used to discard an undeliverable payload */

#define USBIP_DRAIN_BUFSIZE  64

/* Which receive timeouts usbip_recv() retries */

#define USBIP_WAIT_NONE      0  /* None: a handshake must not hang */
#define USBIP_WAIT_REST      1  /* Those after the first byte of a PDU */
#define USBIP_WAIT_ALL       2  /* All: the rest of a PDU already begun */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_put16
 *
 * Description:
 *   Store a 16-bit value in network byte order.
 *
 ****************************************************************************/

static inline void usbip_put16(FAR uint8_t *dest, uint16_t value)
{
  dest[0] = value >> 8;
  dest[1] = value;
}

/****************************************************************************
 * Name: usbip_get16
 *
 * Description:
 *   Fetch a 16-bit value stored in network byte order.
 *
 ****************************************************************************/

static inline uint16_t usbip_get16(FAR const uint8_t *src)
{
  return (uint16_t)src[0] << 8 | src[1];
}

/****************************************************************************
 * Name: usbip_put32
 *
 * Description:
 *   Store a 32-bit value in network byte order.
 *
 ****************************************************************************/

static inline void usbip_put32(FAR uint8_t *dest, uint32_t value)
{
  dest[0] = value >> 24;
  dest[1] = value >> 16;
  dest[2] = value >> 8;
  dest[3] = value;
}

/****************************************************************************
 * Name: usbip_get32
 *
 * Description:
 *   Fetch a 32-bit value stored in network byte order.
 *
 ****************************************************************************/

static inline uint32_t usbip_get32(FAR const uint8_t *src)
{
  return (uint32_t)src[0] << 24 | (uint32_t)src[1] << 16 |
         (uint32_t)src[2] << 8 | src[3];
}

/****************************************************************************
 * Name: usbip_recv
 *
 * Description:
 *   Receive exactly 'len' bytes.  'wait' selects which receive timeouts
 *   are retried: none, those after the first byte, or all of them.
 *
 ****************************************************************************/

static int usbip_recv(FAR struct socket *psock, FAR void *buffer,
                      size_t len, int wait)
{
  FAR uint8_t *ptr = buffer;

  while (len > 0)
    {
      /* MSG_WAITALL: one wakeup for the whole buffer, not one per segment */

      ssize_t nrecvd = psock_recv(psock, ptr, len, MSG_WAITALL);

      if (nrecvd < 0)
        {
          if (nrecvd == -EINTR)
            {
              continue;
            }

          if (nrecvd == -EAGAIN &&
              (wait == USBIP_WAIT_ALL ||
               (wait == USBIP_WAIT_REST && ptr != buffer)))
            {
              /* Giving up inside a PDU would desynchronize the stream */

              continue;
            }

          return nrecvd;
        }

      if (nrecvd == 0)
        {
          /* The peer closed the connection.  A partial PDU must never be
           * mistaken for a complete one.
           */

          return -ECONNRESET;
        }

      ptr += nrecvd;
      len -= nrecvd;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_hdr_encode
 ****************************************************************************/

void usbip_hdr_encode(FAR uint8_t *dest, FAR const struct usbip_hdr_s *hdr)
{
  usbip_put32(dest +  0, hdr->command);
  usbip_put32(dest +  4, hdr->seqnum);
  usbip_put32(dest +  8, hdr->devid);
  usbip_put32(dest + 12, hdr->direction);
  usbip_put32(dest + 16, hdr->ep);

  memset(dest + USBIP_SIZEOF_BASIC, 0, USBIP_SIZEOF_BODY);

  switch (hdr->command)
    {
      case USBIP_CMD_SUBMIT:
        usbip_put32(dest + 20, hdr->u.cmd_submit.transfer_flags);
        usbip_put32(dest + 24, hdr->u.cmd_submit.transfer_buffer_length);
        usbip_put32(dest + 28, hdr->u.cmd_submit.start_frame);
        usbip_put32(dest + 32, hdr->u.cmd_submit.number_of_packets);
        usbip_put32(dest + 36, hdr->u.cmd_submit.interval);

        /* The setup packet is raw little-endian USB data, never swapped */

        memcpy(dest + 40, hdr->u.cmd_submit.setup, USB_SIZEOF_CTRLREQ);
        break;

      case USBIP_RET_SUBMIT:
        usbip_put32(dest + 20, hdr->u.ret_submit.status);
        usbip_put32(dest + 24, hdr->u.ret_submit.actual_length);
        usbip_put32(dest + 28, hdr->u.ret_submit.start_frame);
        usbip_put32(dest + 32,
                    hdr->u.ret_submit.number_of_packets);
        usbip_put32(dest + 36, hdr->u.ret_submit.error_count);
        break;

      case USBIP_CMD_UNLINK:
        usbip_put32(dest + 20, hdr->u.cmd_unlink.seqnum);
        break;

      case USBIP_RET_UNLINK:
        usbip_put32(dest + 20, hdr->u.ret_unlink.status);
        break;

      default:
        break;
    }
}

/****************************************************************************
 * Name: usbip_hdr_decode
 ****************************************************************************/

void usbip_hdr_decode(FAR struct usbip_hdr_s *hdr, FAR const uint8_t *src)
{
  memset(hdr, 0, sizeof(*hdr));

  hdr->command   = usbip_get32(src +  0);
  hdr->seqnum    = usbip_get32(src +  4);
  hdr->devid     = usbip_get32(src +  8);
  hdr->direction = usbip_get32(src + 12);
  hdr->ep        = usbip_get32(src + 16);

  switch (hdr->command)
    {
      case USBIP_CMD_SUBMIT:
        hdr->u.cmd_submit.transfer_flags         = usbip_get32(src + 20);
        hdr->u.cmd_submit.transfer_buffer_length = usbip_get32(src + 24);
        hdr->u.cmd_submit.start_frame            = usbip_get32(src + 28);
        hdr->u.cmd_submit.number_of_packets      = usbip_get32(src + 32);
        hdr->u.cmd_submit.interval               = usbip_get32(src + 36);
        memcpy(hdr->u.cmd_submit.setup, src + 40, USB_SIZEOF_CTRLREQ);
        break;

      case USBIP_RET_SUBMIT:
        hdr->u.ret_submit.status            = usbip_get32(src + 20);
        hdr->u.ret_submit.actual_length     = usbip_get32(src + 24);
        hdr->u.ret_submit.start_frame       = usbip_get32(src + 28);
        hdr->u.ret_submit.number_of_packets = usbip_get32(src + 32);
        hdr->u.ret_submit.error_count       = usbip_get32(src + 36);
        break;

      case USBIP_CMD_UNLINK:
        hdr->u.cmd_unlink.seqnum = usbip_get32(src + 20);
        break;

      case USBIP_RET_UNLINK:
        hdr->u.ret_unlink.status = usbip_get32(src + 20);
        break;

      default:
        break;
    }
}

/****************************************************************************
 * Name: usbip_iso_encode
 ****************************************************************************/

void usbip_iso_encode(FAR uint8_t *dest, FAR const struct usbip_iso_s *iso)
{
  usbip_put32(dest +  0, iso->offset);
  usbip_put32(dest +  4, iso->length);
  usbip_put32(dest +  8, iso->actual);
  usbip_put32(dest + 12, iso->status);
}

/****************************************************************************
 * Name: usbip_iso_decode
 ****************************************************************************/

void usbip_iso_decode(FAR struct usbip_iso_s *iso, FAR const uint8_t *src)
{
  iso->offset = usbip_get32(src +  0);
  iso->length = usbip_get32(src +  4);
  iso->actual = usbip_get32(src +  8);
  iso->status = usbip_get32(src + 12);
}

/****************************************************************************
 * Name: usbip_sendall
 ****************************************************************************/

int usbip_sendall(FAR struct socket *psock, FAR const void *buffer,
                  size_t len)
{
  FAR const uint8_t *ptr = buffer;

  while (len > 0)
    {
      ssize_t nsent = psock_send(psock, ptr, len, 0);

      if (nsent < 0)
        {
          if (nsent == -EINTR)
            {
              continue;
            }

          uerr("ERROR: psock_send failed: %zd\n", nsent);
          return nsent;
        }

      if (nsent == 0)
        {
          uerr("ERROR: psock_send returned 0\n");
          return -ECONNRESET;
        }

      ptr += nsent;
      len -= nsent;
    }

  return OK;
}

/****************************************************************************
 * Name: usbip_recvall
 ****************************************************************************/

int usbip_recvall(FAR struct socket *psock, FAR void *buffer,
                  size_t len)
{
  return usbip_recv(psock, buffer, len, USBIP_WAIT_ALL);
}

/****************************************************************************
 * Name: usbip_xfermode
 ****************************************************************************/

int usbip_xfermode(FAR struct socket *psock)
{
  struct timeval tv;
  int on = 1;
  int ret;

  /* Optional: not every TCP configuration supports it */

  psock_setsockopt(psock, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));

  /* Replace the handshake timeouts: sends never time out, receives wake
   * to poll for shutdown.
   */

  memset(&tv, 0, sizeof(tv));
  ret = psock_setsockopt(psock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  if (ret < 0)
    {
      return ret;
    }

  tv.tv_sec = 1;
  return psock_setsockopt(psock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
}

/****************************************************************************
 * Name: usbip_recvhdr
 ****************************************************************************/

int usbip_recvhdr(FAR struct socket *psock, FAR uint8_t *pdu)
{
  return usbip_recv(psock, pdu, USBIP_SIZEOF_HEADER, USBIP_WAIT_REST);
}

/****************************************************************************
 * Name: usbip_drain
 ****************************************************************************/

int usbip_drain(FAR struct socket *psock, size_t len)
{
  uint8_t scratch[USBIP_DRAIN_BUFSIZE];

  while (len > 0)
    {
      size_t chunk = MIN(len, sizeof(scratch));
      int ret = usbip_recvall(psock, scratch, chunk);

      if (ret < 0)
        {
          return ret;
        }

      len -= chunk;
    }

  return OK;
}

/****************************************************************************
 * Name: usbip_status2errno
 ****************************************************************************/

int usbip_status2errno(int32_t status)
{
  /* The status is a negated errno, numerically equal to the NuttX
   * one for these codes.  Anything else is folded to -EIO.
   */

  switch (status)
    {
      case 0:
        return OK;

      case -EPIPE:
      case -ENODEV:
      case -ENOENT:
      case -ENOMEM:
      case -EINVAL:
      case -EXDEV:
      case -EPROTO:
      case -EOVERFLOW:
      case -EILSEQ:
      case -ECONNRESET:
      case -ESHUTDOWN:
      case -ETIMEDOUT:
      case -EINPROGRESS:
      case -EREMOTEIO:
      case -ECANCELED:
        return status;

      default:
        uwarn("WARNING: Unmapped USB/IP status %" PRId32 "\n", status);
        return -EIO;
    }
}

/****************************************************************************
 * Name: usbip_errno2status
 ****************************************************************************/

int32_t usbip_errno2status(int err)
{
  if (err >= 0)
    {
      return 0;
    }

  switch (err)
    {
      case -EPIPE:
      case -ENODEV:
      case -ENOENT:
      case -ENOMEM:
      case -EINVAL:
      case -EXDEV:
      case -EPROTO:
      case -EOVERFLOW:
      case -EILSEQ:
      case -ECONNRESET:
      case -ESHUTDOWN:
      case -ETIMEDOUT:
      case -EREMOTEIO:
      case -ECANCELED:
        return err;

      default:

        /* Report anything else as a stall, which every USB stack handles */

        return -EPIPE;
    }
}

/****************************************************************************
 * Name: usbip_send_op
 ****************************************************************************/

int usbip_send_op(FAR struct socket *psock, uint16_t code,
                  uint32_t status)
{
  uint8_t buf[USBIP_SIZEOF_OP];

  usbip_put16(buf, USBIP_VERSION);
  usbip_put16(buf + 2, code);
  usbip_put32(buf + 4, status);

  return usbip_sendall(psock, buf, sizeof(buf));
}

/****************************************************************************
 * Name: usbip_recv_op
 ****************************************************************************/

int usbip_recv_op(FAR struct socket *psock, FAR uint16_t *code)
{
  uint8_t buf[USBIP_SIZEOF_OP];
  int ret;

  ret = usbip_recv(psock, buf, sizeof(buf), USBIP_WAIT_NONE);
  if (ret < 0)
    {
      return ret;
    }

  if (usbip_get16(buf) != USBIP_VERSION)
    {
      uerr("ERROR: Protocol version mismatch: peer 0x%04x\n",
           usbip_get16(buf));
      return -EPROTO;
    }

  if (usbip_get32(buf + 4) != 0)
    {
      uerr("ERROR: Request rejected, status %" PRIu32 "\n",
           usbip_get32(buf + 4));
      return -EINVAL;
    }

  *code = usbip_get16(buf + 2);
  return OK;
}

/****************************************************************************
 * Name: usbip_send_ndevs
 ****************************************************************************/

int usbip_send_ndevs(FAR struct socket *psock, uint32_t ndevs)
{
  uint8_t buf[4];

  usbip_put32(buf, ndevs);
  return usbip_sendall(psock, buf, sizeof(buf));
}

/****************************************************************************
 * Name: usbip_recv_ndevs
 ****************************************************************************/

int usbip_recv_ndevs(FAR struct socket *psock, FAR uint32_t *ndevs)
{
  uint8_t buf[4];
  int ret;

  ret = usbip_recv(psock, buf, sizeof(buf), USBIP_WAIT_NONE);
  if (ret < 0)
    {
      return ret;
    }

  *ndevs = usbip_get32(buf);
  return OK;
}

/****************************************************************************
 * Name: usbip_send_busid
 ****************************************************************************/

int usbip_send_busid(FAR struct socket *psock, FAR const char *busid)
{
  char buf[USBIP_BUSID_SIZE];

  memset(buf, 0, sizeof(buf));
  strlcpy(buf, busid, sizeof(buf));

  return usbip_sendall(psock, buf, sizeof(buf));
}

/****************************************************************************
 * Name: usbip_recv_busid
 ****************************************************************************/

int usbip_recv_busid(FAR struct socket *psock, FAR char *busid)
{
  int ret;

  ret = usbip_recv(psock, busid, USBIP_BUSID_SIZE, USBIP_WAIT_NONE);
  if (ret < 0)
    {
      return ret;
    }

  busid[USBIP_BUSID_SIZE - 1] = '\0';
  return OK;
}

/****************************************************************************
 * Name: usbip_send_device
 ****************************************************************************/

int usbip_send_device(FAR struct socket *psock,
                      FAR const struct usbip_device_s *dev, bool ifs)
{
  uint8_t buf[USBIP_SIZEOF_DEVICE];
  int ret;
  int i;

  memset(buf, 0, sizeof(buf));
  strlcpy((FAR char *)buf, dev->path, USBIP_PATH_SIZE);
  strlcpy((FAR char *)buf + USBIP_PATH_SIZE, dev->busid, USBIP_BUSID_SIZE);

  usbip_put32(buf + 288, dev->busnum);
  usbip_put32(buf + 292, dev->devnum);
  usbip_put32(buf + 296, dev->speed);
  usbip_put16(buf + 300, dev->idvendor);
  usbip_put16(buf + 302, dev->idproduct);
  usbip_put16(buf + 304, dev->bcddevice);

  buf[306] = dev->dclass;
  buf[307] = dev->dsubclass;
  buf[308] = dev->dproto;
  buf[309] = dev->cfgvalue;
  buf[310] = dev->ncfgs;
  buf[311] = dev->nifs;

  ret = usbip_sendall(psock, buf, sizeof(buf));
  if (ret < 0 || !ifs)
    {
      return ret;
    }

  for (i = 0; i < dev->nifs; i++)
    {
      uint8_t ifbuf[USBIP_SIZEOF_INTERFACE];

      ifbuf[0] = dev->ifs[i].iclass;
      ifbuf[1] = dev->ifs[i].isubclass;
      ifbuf[2] = dev->ifs[i].iproto;
      ifbuf[3] = 0;

      ret = usbip_sendall(psock, ifbuf, sizeof(ifbuf));
      if (ret < 0)
        {
          return ret;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: usbip_recv_device
 ****************************************************************************/

int usbip_recv_device(FAR struct socket *psock,
                      FAR struct usbip_device_s *dev, bool ifs)
{
  uint8_t buf[USBIP_SIZEOF_DEVICE];
  int ret;
  int i;

  ret = usbip_recv(psock, buf, sizeof(buf), USBIP_WAIT_NONE);
  if (ret < 0)
    {
      return ret;
    }

  memset(dev, 0, sizeof(*dev));

  /* strlcpy() needs terminated sources */

  buf[USBIP_PATH_SIZE - 1]                    = '\0';
  buf[USBIP_PATH_SIZE + USBIP_BUSID_SIZE - 1] = '\0';

  strlcpy(dev->path, (FAR char *)buf, sizeof(dev->path));
  strlcpy(dev->busid, (FAR char *)buf + USBIP_PATH_SIZE,
          sizeof(dev->busid));

  dev->busnum    = usbip_get32(buf + 288);
  dev->devnum    = usbip_get32(buf + 292);
  dev->speed     = usbip_get32(buf + 296);
  dev->idvendor  = usbip_get16(buf + 300);
  dev->idproduct = usbip_get16(buf + 302);
  dev->bcddevice = usbip_get16(buf + 304);
  dev->dclass    = buf[306];
  dev->dsubclass = buf[307];
  dev->dproto    = buf[308];
  dev->cfgvalue  = buf[309];
  dev->ncfgs     = buf[310];
  dev->nifs      = MIN(buf[311], USBIP_MAX_IFACES);

  if (!ifs)
    {
      return OK;
    }

  /* Every record is consumed; only the first USBIP_MAX_IFACES are kept */

  for (i = 0; i < buf[311]; i++)
    {
      uint8_t ifbuf[USBIP_SIZEOF_INTERFACE];

      ret = usbip_recv(psock, ifbuf, sizeof(ifbuf), USBIP_WAIT_NONE);
      if (ret < 0)
        {
          return ret;
        }

      if (i < USBIP_MAX_IFACES)
        {
          dev->ifs[i].iclass    = ifbuf[0];
          dev->ifs[i].isubclass = ifbuf[1];
          dev->ifs[i].iproto    = ifbuf[2];
        }
    }

  return OK;
}
