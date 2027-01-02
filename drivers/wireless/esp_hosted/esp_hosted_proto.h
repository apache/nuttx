/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_proto.h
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

/* Wire format of the esp-hosted-mcu protocol (3.x, RPC V2): the frame header
 * shared by every interface, the endpoint TLVs that wrap a RPC message and
 * the event a co-processor sends at boot.  Everything is little endian.
 *
 * This layer only works on buffers.  It uses no OS service, so it can also
 * be built and tested on the host PC.
 */

#ifndef __DRIVERS_WIRELESS_ESP_HOSTED_ESP_HOSTED_PROTO_H
#define __DRIVERS_WIRELESS_ESP_HOSTED_ESP_HOSTED_PROTO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Frame size.  Over SPI every transaction has exactly this size. */

#define ESPH_FRAME_SIZE        1600
#define ESPH_HDR_SIZE          12
#define ESPH_MAX_PAYLOAD       (ESPH_FRAME_SIZE - ESPH_HDR_SIZE)

/* Interface types */

#define ESPH_IF_STA            1     /* Ethernet frame, station */
#define ESPH_IF_AP             2     /* Ethernet frame, soft AP */
#define ESPH_IF_SERIAL         3     /* RPC */
#define ESPH_IF_HCI            4     /* Bluetooth HCI */
#define ESPH_IF_PRIV           5     /* Boot event */

/* Header flags */

#define ESPH_FLAG_MORE_FRAG    (1 << 0)

/* Packet type of the boot event (header byte 11, ESPH_IF_PRIV) */

#define ESPH_PKT_EVENT         0x33
#define ESPH_EVENT_BOOT        0x22  /* First payload byte */

/* Endpoint TLVs: {1, 6, name} {2, length, data} */

#define ESPH_EP_LEN            6
#define ESPH_EP_RSP            "RPCRsp"
#define ESPH_EP_EVT            "RPCEvt"
#define ESPH_TLV_HDR_SIZE      (1 + 2 + ESPH_EP_LEN + 1 + 2)
#define ESPH_MAX_RPC           (ESPH_MAX_PAYLOAD - ESPH_TLV_HDR_SIZE)

/* Co-processor firmware version */

#define ESPH_VERSION(a,b,c)    (((uint32_t)(a) << 16) | ((b) << 8) | (c))
#define ESPH_VERSION_MAJOR(v)  (((v) >> 16) & 0xff)
#define ESPH_VERSION_MINOR(v)  (((v) >> 8) & 0xff)
#define ESPH_VERSION_PATCH(v)  ((v) & 0xff)

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct esph_hdr_s
{
  uint8_t  if_type;
  uint8_t  if_num;
  uint8_t  flags;
  uint8_t  pkt_type;
  uint8_t  credit;             /* UART only: receive credit */
  uint16_t len;                /* Bytes after the header */
  uint16_t checksum;
  uint16_t seq;
};

/* What the co-processor tells about itself at boot.  A field is zero when
 * its tag is missing.
 */

struct esph_boot_s
{
  uint32_t version;            /* See ESPH_VERSION() */
  uint32_t xfer_size;          /* Largest frame, header included */
  uint16_t credit_unit;        /* UART receive credit, in bytes */
  uint16_t credit_window;
  bool     sdio_stream;        /* SDIO: no padding between frames */
};

/* Reassembly of a RPC message split over several SERIAL frames */

struct esph_reasm_s
{
  FAR uint8_t *buf;
  size_t       size;
  size_t       len;
  bool         overflow;       /* Dropping the rest of a large message */
};

/* UART receive credit of the co-processor.  It reports how much it has taken
 * out of its receive ring, in units, modulo 64, in every frame it sends.
 * The counters are free running; unit 0 means that no credit was announced
 * and there is no limit.
 */

struct esph_credit_s
{
  uint16_t unit;
  uint16_t window;
  uint32_t sent;               /* Bytes */
  uint32_t taken;              /* Units */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: esph_checksum
 *
 * Description:
 *   Sum of all the bytes, modulo 65536.
 *
 ****************************************************************************/

uint16_t esph_checksum(FAR const uint8_t *buf, size_t len);

/****************************************************************************
 * Name: esph_hdr_build
 *
 * Description:
 *   Write the header of a frame whose payload is already in place, at
 *   frame + ESPH_HDR_SIZE.  The checksum is computed here, so the payload
 *   must be final.
 *
 * Input Parameters:
 *   frame - Frame buffer, ESPH_HDR_SIZE + hdr->len bytes at least
 *   hdr   - Header fields.  credit and checksum are ignored.
 *
 * Returned Value:
 *   Frame length on success; -EMSGSIZE if the payload is too large.
 *
 ****************************************************************************/

int esph_hdr_build(FAR uint8_t *frame, FAR const struct esph_hdr_s *hdr);

/****************************************************************************
 * Name: esph_hdr_parse
 *
 * Description:
 *   Decode and validate the header of a received frame.  The checksum is not
 *   checked: over SPI the co-processor may leave it zero.
 *
 * Input Parameters:
 *   frame - Received bytes
 *   avail - Number of bytes received
 *   hdr   - Decoded header
 *
 * Returned Value:
 *   OK if the header is valid; hdr->len may be zero.  -ENODATA for an all
 *   zero header (nothing to receive).  -EPROTO if it is not valid or if the
 *   payload does not fit in the received bytes.
 *
 ****************************************************************************/

int esph_hdr_parse(FAR const uint8_t *frame, size_t avail,
                   FAR struct esph_hdr_s *hdr);

/****************************************************************************
 * Name: esph_tlv_build
 *
 * Description:
 *   Write the endpoint TLVs in front of a RPC message of len bytes that is
 *   placed at payload + ESPH_TLV_HDR_SIZE.
 *
 * Returned Value:
 *   Payload length on success; -EMSGSIZE if the message is too large.
 *
 ****************************************************************************/

int esph_tlv_build(FAR uint8_t *payload, size_t len);

/****************************************************************************
 * Name: esph_tlv_parse
 *
 * Description:
 *   Find the RPC message in the payload of a SERIAL frame, or in a
 *   reassembled one.
 *
 * Input Parameters:
 *   payload - Endpoint TLVs
 *   len     - Payload length
 *   event   - True if it came from the event endpoint
 *   msg     - RPC message, inside payload
 *   msglen  - RPC message length
 *
 * Returned Value:
 *   OK on success; -EPROTO if the TLVs do not fit in the payload.
 *
 ****************************************************************************/

int esph_tlv_parse(FAR const uint8_t *payload, size_t len, FAR bool *event,
                   FAR const uint8_t **msg, FAR size_t *msglen);

/****************************************************************************
 * Name: esph_boot_parse
 *
 * Description:
 *   Decode the boot event, skipping the unknown tags.
 *
 * Returned Value:
 *   OK on success; -EPROTO if this is not a boot event or a tag is cut.
 *
 ****************************************************************************/

int esph_boot_parse(FAR const uint8_t *payload, size_t len,
                    FAR struct esph_boot_s *boot);

/****************************************************************************
 * Name: esph_reasm_add
 *
 * Description:
 *   Add the payload of one SERIAL frame to the message being reassembled.
 *
 * Input Parameters:
 *   r       - Reassembly state
 *   payload - Frame payload
 *   len     - Payload length
 *   more    - True if ESPH_FLAG_MORE_FRAG is set in the frame
 *
 * Returned Value:
 *   1 when the message is complete, in r->buf and r->len: call
 *   esph_reasm_reset() after using it.  0 if more frames are expected.
 *   -E2BIG if the message does not fit, reported once, at its last frame.
 *
 ****************************************************************************/

int esph_reasm_add(FAR struct esph_reasm_s *r, FAR const uint8_t *payload,
                   size_t len, bool more);

/****************************************************************************
 * Name: esph_reasm_reset
 *
 * Description:
 *   Drop the message being reassembled.
 *
 ****************************************************************************/

void esph_reasm_reset(FAR struct esph_reasm_s *r);

/****************************************************************************
 * Name: esph_stream_parse
 *
 * Description:
 *   Look for a frame at the start of a byte stream.  There is no framing on
 *   a UART link: a position holds a frame if its header makes sense and the
 *   checksum is right.
 *
 * Input Parameters:
 *   buf - Received bytes
 *   len - Number of bytes
 *   hdr - Decoded header, valid when a frame is found
 *
 * Returned Value:
 *   Frame length; its payload may be empty.  0 if more bytes are needed to
 *   tell.  -EPROTO if no frame starts here: drop one byte and try again.
 *
 ****************************************************************************/

int esph_stream_parse(FAR const uint8_t *buf, size_t len,
                      FAR struct esph_hdr_s *hdr);

/****************************************************************************
 * Name: esph_credit_start
 *
 * Description:
 *   Start counting from the credit of the boot event frame.
 *
 ****************************************************************************/

void esph_credit_start(FAR struct esph_credit_s *c, uint16_t unit,
                       uint16_t window, uint8_t credit);

/****************************************************************************
 * Name: esph_credit_update
 *
 * Description:
 *   Account the credit of a received frame.
 *
 * Returned Value:
 *   False if it says that more was taken than sent.  It is ignored: the
 *   next valid one catches up.
 *
 ****************************************************************************/

bool esph_credit_update(FAR struct esph_credit_s *c, uint8_t credit);

/****************************************************************************
 * Name: esph_credit_take
 *
 * Description:
 *   Account len bytes as sent, if they fit in the window.
 *
 * Returned Value:
 *   False if they do not fit.
 *
 ****************************************************************************/

bool esph_credit_take(FAR struct esph_credit_s *c, size_t len);

/****************************************************************************
 * Name: esph_credit_resync
 *
 * Description:
 *   Assume that nothing is in flight, because bytes were lost.
 *
 ****************************************************************************/

void esph_credit_resync(FAR struct esph_credit_s *c);

#endif /* __DRIVERS_WIRELESS_ESP_HOSTED_ESP_HOSTED_PROTO_H */
