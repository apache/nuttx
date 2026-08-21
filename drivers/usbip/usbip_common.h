/****************************************************************************
 * drivers/usbip/usbip_common.h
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

#ifndef __DRIVERS_USBIP_USBIP_COMMON_H
#define __DRIVERS_USBIP_USBIP_COMMON_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>
#include <sys/types.h>

#include <nuttx/net/net.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbip.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Protocol version carried in every "op" header */

#define USBIP_VERSION             0x0111

/* "op" codes of the handshake */

#define USBIP_OP_REQUEST          0x8000
#define USBIP_OP_REQ_DEVLIST      0x8005
#define USBIP_OP_REP_DEVLIST      0x0005
#define USBIP_OP_REQ_IMPORT       0x8003
#define USBIP_OP_REP_IMPORT       0x0003

/* Commands, in the 'command' field of every PDU after the handshake */

#define USBIP_CMD_SUBMIT          0x00000001
#define USBIP_CMD_UNLINK          0x00000002
#define USBIP_RET_SUBMIT          0x00000003
#define USBIP_RET_UNLINK          0x00000004

/* Values of the 'direction' field */

#define USBIP_DIR_OUT             0x00000000
#define USBIP_DIR_IN              0x00000001

/* Bits of the 'transfer_flags' field */

#define USBIP_XFER_ISO_ASAP        0x00000002  /* Ignore 'start_frame' */
#define USBIP_XFER_ZLP             0x00000040  /* End OUT on a short packet */
#define USBIP_XFER_DIR_IN          0x00000200

/* Wire sizes.  The PDU is packed and unaligned on the wire, so it is always
 * serialized byte-by-byte rather than overlaid on a struct.
 */

#define USBIP_SIZEOF_BASIC        20   /* usbip_header_basic */
#define USBIP_SIZEOF_BODY         28   /* Any of the four command bodies */
#define USBIP_SIZEOF_HEADER       48   /* basic + body */
#define USBIP_SIZEOF_OP           8    /* version, code, status */
#define USBIP_SIZEOF_DEVICE       312  /* usbip_usb_device */
#define USBIP_SIZEOF_INTERFACE    4    /* usbip_usb_interface */
#define USBIP_SIZEOF_ISODESC      16   /* usbip_iso_packet_descriptor */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* A decoded USB/IP PDU header, in host byte order */

struct usbip_hdr_s
{
  /* usbip_header_basic */

  uint32_t command;                    /* One of the USBIP_CMD/RET codes */
  uint32_t seqnum;                     /* Sequence number of this request */
  uint32_t devid;                      /* (busnum << 16) | devnum */
  uint32_t direction;                  /* USBIP_DIR_IN or USBIP_DIR_OUT */
  uint32_t ep;                         /* Endpoint number, 0..15 */

  union
  {
    /* usbip_header_cmd_submit */

    struct
    {
      uint32_t transfer_flags;         /* USBIP_XFER_* */
      int32_t  transfer_buffer_length; /* Payload length */
      int32_t  start_frame;            /* Isochronous only, else 0 */
      int32_t  number_of_packets;      /* Isochronous only, else 0 */
      int32_t  interval;               /* Polling interval */
      uint8_t  setup[USB_SIZEOF_CTRLREQ];
    } cmd_submit;

    /* usbip_header_ret_submit */

    struct
    {
      int32_t  status;                 /* 0 or a negated errno */
      int32_t  actual_length;          /* Number of bytes transferred */
      int32_t  start_frame;            /* Isochronous only, else 0 */
      int32_t  number_of_packets;      /* Isochronous only, else 0 */
      int32_t  error_count;            /* Isochronous only, else 0 */
    } ret_submit;

    /* usbip_header_cmd_unlink */

    struct
    {
      uint32_t seqnum;                 /* Sequence number to cancel */
    } cmd_unlink;

    /* usbip_header_ret_unlink */

    struct
    {
      int32_t  status;                 /* 0 or a negated errno */
    } ret_unlink;
  } u;
};

/* One isochronous packet of a transfer, in host byte order */

struct usbip_iso_s
{
  uint32_t offset;                     /* Of the packet in the buffer */
  uint32_t length;                     /* Room for the packet */
  uint32_t actual;                     /* Bytes transferred */
  int32_t  status;                     /* 0 or a negated errno */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_hdr_encode
 *
 * Description:
 *   Serialize a decoded PDU header into the 48-byte big-endian wire form.
 *
 * Input Parameters:
 *   dest - A buffer of at least USBIP_SIZEOF_HEADER bytes.
 *   hdr  - The header to serialize.
 *
 ****************************************************************************/

void usbip_hdr_encode(FAR uint8_t *dest, FAR const struct usbip_hdr_s *hdr);

/****************************************************************************
 * Name: usbip_hdr_decode
 *
 * Description:
 *   Parse the 48-byte big-endian wire form into a decoded PDU header.
 *
 * Input Parameters:
 *   hdr - The header to populate.
 *   src - A buffer of at least USBIP_SIZEOF_HEADER bytes.
 *
 ****************************************************************************/

void usbip_hdr_decode(FAR struct usbip_hdr_s *hdr, FAR const uint8_t *src);

/****************************************************************************
 * Name: usbip_iso_encode / usbip_iso_decode
 *
 * Description:
 *   Convert one isochronous packet descriptor to and from its
 *   USBIP_SIZEOF_ISODESC byte wire form.
 *
 ****************************************************************************/

void usbip_iso_encode(FAR uint8_t *dest, FAR const struct usbip_iso_s *iso);
void usbip_iso_decode(FAR struct usbip_iso_s *iso, FAR const uint8_t *src);

/****************************************************************************
 * Name: usbip_sendall
 *
 * Description:
 *   Send exactly 'len' bytes on a connected socket, looping over short
 *   writes.  The caller must serialize concurrent senders on one socket.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int usbip_sendall(FAR struct socket *psock, FAR const void *buffer,
                  size_t len);

/****************************************************************************
 * Name: usbip_recvall
 *
 * Description:
 *   Receive exactly 'len' bytes from a connected socket, looping over short
 *   reads and receive timeouts.  For the part of a PDU that follows its
 *   header.  A clean peer close is reported as -ECONNRESET so that callers
 *   never mistake a truncated PDU for success.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int usbip_recvall(FAR struct socket *psock, FAR void *buffer,
                  size_t len);

/****************************************************************************
 * Name: usbip_xfermode
 *
 * Description:
 *   Prepare a socket for the transfer phase: no coalescing, no send
 *   timeout, and a receive timeout that lets the receive thread poll for
 *   shutdown.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_xfermode(FAR struct socket *psock);

/****************************************************************************
 * Name: usbip_recvhdr
 *
 * Description:
 *   Receive one USBIP_SIZEOF_HEADER byte transfer header.  A receive timeout
 *   before its first byte is reported as -EAGAIN so that the caller can
 *   poll for shutdown; once the header has begun it is received in full.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int usbip_recvhdr(FAR struct socket *psock, FAR uint8_t *pdu);

/****************************************************************************
 * Name: usbip_drain
 *
 * Description:
 *   Discard exactly 'len' bytes from a connected socket.  Used when a PDU
 *   carries a payload that cannot be delivered, since leaving it in the
 *   stream would desynchronize every subsequent PDU.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int usbip_drain(FAR struct socket *psock, size_t len);

/****************************************************************************
 * Name: usbip_status2errno
 *
 * Description:
 *   Convert a USB/IP status field (a negated errno) to the
 *   corresponding negated NuttX errno value.
 *
 ****************************************************************************/

int usbip_status2errno(int32_t status);

/****************************************************************************
 * Name: usbip_errno2status
 *
 * Description:
 *   Convert a negated NuttX errno value to the USB/IP status field value (a
 *   negated errno) to report to the peer.
 *
 ****************************************************************************/

int32_t usbip_errno2status(int err);

/****************************************************************************
 * Name: usbip_send_op / usbip_recv_op
 *
 * Description:
 *   Exchange an "op" header.  usbip_recv_op() returns the code, -EPROTO on
 *   a version mismatch and -EINVAL when the peer reports a non-zero status.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int usbip_send_op(FAR struct socket *psock, uint16_t code,
                  uint32_t status);
int usbip_recv_op(FAR struct socket *psock, FAR uint16_t *code);

/****************************************************************************
 * Name: usbip_send_ndevs / usbip_recv_ndevs
 *
 * Description:
 *   Exchange the device count that follows an OP_REP_DEVLIST header.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int usbip_send_ndevs(FAR struct socket *psock, uint32_t ndevs);
int usbip_recv_ndevs(FAR struct socket *psock, FAR uint32_t *ndevs);

/****************************************************************************
 * Name: usbip_send_busid / usbip_recv_busid
 *
 * Description:
 *   Exchange the bus ID that follows an OP_REQ_IMPORT header.  The receive
 *   buffer must hold USBIP_BUSID_SIZE bytes and is always terminated.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int usbip_send_busid(FAR struct socket *psock, FAR const char *busid);
int usbip_recv_busid(FAR struct socket *psock, FAR char *busid);

/****************************************************************************
 * Name: usbip_send_device / usbip_recv_device
 *
 * Description:
 *   Exchange one struct usbip_device_s as a usbip_usb_device record,
 *   followed by its interface records when 'ifs' is true.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int usbip_send_device(FAR struct socket *psock,
                      FAR const struct usbip_device_s *dev, bool ifs);
int usbip_recv_device(FAR struct socket *psock,
                      FAR struct usbip_device_s *dev, bool ifs);

#endif /* __DRIVERS_USBIP_USBIP_COMMON_H */
