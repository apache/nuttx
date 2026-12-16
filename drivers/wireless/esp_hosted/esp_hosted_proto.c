/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_proto.c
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

#include <errno.h>
#include <string.h>

#include "esp_hosted_proto.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Offsets in the frame header */

#define HDR_IF                 0     /* Type in bits 0-3, number in bits 4-7 */
#define HDR_FLAGS              1
#define HDR_LEN                2
#define HDR_OFFSET             4     /* Payload offset, always ESPH_HDR_SIZE */
#define HDR_CHECKSUM           6
#define HDR_SEQ                8
#define HDR_CREDIT             10    /* Throttle in bits 0-1, credit above */
#define HDR_PKT_TYPE           11

#define IF_TYPE_MAX            7
#define CREDIT_MASK            0x3f

#define TLV_ENDPOINT           1
#define TLV_DATA               2

/* Boot event: {type, length} and then a list of {tag, length, value} */

#define EVENT_BOOT             0x22
#define EVENT_HDR_SIZE         2

#define TAG_VERSION            0x17
#define TAG_XFER_SIZE          0x1c
#define TAG_UART_CREDIT        0x1d
#define TAG_SDIO_BUF           0x1b

/* TAG_SDIO_BUF: mode of the frames from the co-processor */

#define SDIO_MODE_STREAM       1

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static uint16_t get_le16(FAR const uint8_t *p)
{
  return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t get_le32(FAR const uint8_t *p)
{
  return get_le16(p) | ((uint32_t)get_le16(p + 2) << 16);
}

static void put_le16(FAR uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xff);
  p[1] = (uint8_t)(v >> 8);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_checksum
 *
 * Description:
 *   Sum of all the bytes, modulo 65536.
 *
 ****************************************************************************/

uint16_t esph_checksum(FAR const uint8_t *buf, size_t len)
{
  uint16_t sum = 0;

  while (len-- > 0)
    {
      sum += *buf++;
    }

  return sum;
}

/****************************************************************************
 * Name: esph_hdr_build
 *
 * Description:
 *   Write the header of a frame whose payload is already in place.
 *
 ****************************************************************************/

int esph_hdr_build(FAR uint8_t *frame, FAR const struct esph_hdr_s *hdr)
{
  size_t total = ESPH_HDR_SIZE + (size_t)hdr->len;

  if (total > ESPH_FRAME_SIZE)
    {
      return -EMSGSIZE;
    }

  memset(frame, 0, ESPH_HDR_SIZE);
  frame[HDR_IF]       = (hdr->if_type & 0x0f) | (hdr->if_num << 4);
  frame[HDR_FLAGS]    = hdr->flags;
  frame[HDR_PKT_TYPE] = hdr->pkt_type;
  put_le16(&frame[HDR_LEN], hdr->len);
  put_le16(&frame[HDR_OFFSET], ESPH_HDR_SIZE);
  put_le16(&frame[HDR_SEQ], hdr->seq);

  /* The sum covers the header too, with this field still zero */

  put_le16(&frame[HDR_CHECKSUM], esph_checksum(frame, total));
  return (int)total;
}

/****************************************************************************
 * Name: esph_hdr_parse
 *
 * Description:
 *   Decode and validate the header of a received frame.
 *
 ****************************************************************************/

int esph_hdr_parse(FAR const uint8_t *frame, size_t avail,
                   FAR struct esph_hdr_s *hdr)
{
  uint16_t offset;

  if (avail < ESPH_HDR_SIZE)
    {
      return -EPROTO;
    }

  hdr->if_type  = frame[HDR_IF] & 0x0f;
  hdr->if_num   = frame[HDR_IF] >> 4;
  hdr->flags    = frame[HDR_FLAGS];
  hdr->pkt_type = frame[HDR_PKT_TYPE];
  hdr->credit   = frame[HDR_CREDIT] >> 2;
  hdr->len      = get_le16(&frame[HDR_LEN]);
  hdr->checksum = get_le16(&frame[HDR_CHECKSUM]);
  hdr->seq      = get_le16(&frame[HDR_SEQ]);
  offset        = get_le16(&frame[HDR_OFFSET]);

  if (offset == 0 && hdr->len == 0)
    {
      return -ENODATA;
    }

  if (offset != ESPH_HDR_SIZE || hdr->len > ESPH_MAX_PAYLOAD ||
      hdr->len > avail - ESPH_HDR_SIZE)
    {
      return -EPROTO;
    }

  return OK;
}

/****************************************************************************
 * Name: esph_tlv_build
 *
 * Description:
 *   Write the endpoint TLVs in front of a RPC message of len bytes.
 *
 ****************************************************************************/

int esph_tlv_build(FAR uint8_t *payload, size_t len)
{
  if (len > ESPH_MAX_RPC)
    {
      return -EMSGSIZE;
    }

  /* The requests carry the name of the response endpoint too */

  payload[0] = TLV_ENDPOINT;
  put_le16(&payload[1], ESPH_EP_LEN);
  memcpy(&payload[3], ESPH_EP_RSP, ESPH_EP_LEN);
  payload[3 + ESPH_EP_LEN] = TLV_DATA;
  put_le16(&payload[4 + ESPH_EP_LEN], (uint16_t)len);

  return (int)(ESPH_TLV_HDR_SIZE + len);
}

/****************************************************************************
 * Name: esph_tlv_parse
 *
 * Description:
 *   Find the RPC message in the payload of a SERIAL frame.
 *
 ****************************************************************************/

int esph_tlv_parse(FAR const uint8_t *payload, size_t len, FAR bool *event,
                   FAR const uint8_t **msg, FAR size_t *msglen)
{
  size_t size;

  if (len < ESPH_TLV_HDR_SIZE || payload[0] != TLV_ENDPOINT ||
      get_le16(&payload[1]) != ESPH_EP_LEN ||
      payload[3 + ESPH_EP_LEN] != TLV_DATA)
    {
      return -EPROTO;
    }

  if (memcmp(&payload[3], ESPH_EP_EVT, ESPH_EP_LEN) == 0)
    {
      *event = true;
    }
  else if (memcmp(&payload[3], ESPH_EP_RSP, ESPH_EP_LEN) == 0)
    {
      *event = false;
    }
  else
    {
      return -EPROTO;
    }

  size = get_le16(&payload[4 + ESPH_EP_LEN]);
  if (size > len - ESPH_TLV_HDR_SIZE)
    {
      return -EPROTO;
    }

  *msg    = &payload[ESPH_TLV_HDR_SIZE];
  *msglen = size;
  return OK;
}

/****************************************************************************
 * Name: esph_boot_parse
 *
 * Description:
 *   Decode the boot event, skipping the unknown tags.
 *
 ****************************************************************************/

int esph_boot_parse(FAR const uint8_t *payload, size_t len,
                    FAR struct esph_boot_s *boot)
{
  FAR const uint8_t *p;
  size_t left;

  memset(boot, 0, sizeof(*boot));

  if (len < EVENT_HDR_SIZE || payload[0] != EVENT_BOOT)
    {
      return -EPROTO;
    }

  /* The length is written by the co-processor: bound it by what came */

  p    = payload + EVENT_HDR_SIZE;
  left = len - EVENT_HDR_SIZE;
  if (left > payload[1])
    {
      left = payload[1];
    }

  while (left >= 2)
    {
      uint8_t tag  = p[0];
      uint8_t size = p[1];

      p    += 2;
      left -= 2;
      if (size > left)
        {
          return -EPROTO;
        }

      if (tag == TAG_VERSION && size == 4)
        {
          boot->version = get_le32(p);
        }
      else if (tag == TAG_XFER_SIZE && size == 4)
        {
          boot->xfer_size = get_le32(p);
        }
      else if (tag == TAG_UART_CREDIT && size == 4)
        {
          boot->credit_unit   = get_le16(p);
          boot->credit_window = get_le16(p + 2);
        }
      else if (tag == TAG_SDIO_BUF && size == 5)
        {
          boot->sdio_stream = p[1] == SDIO_MODE_STREAM;
        }

      p    += size;
      left -= size;
    }

  return OK;
}

/****************************************************************************
 * Name: esph_reasm_add
 *
 * Description:
 *   Add the payload of one SERIAL frame to the message being reassembled.
 *
 ****************************************************************************/

int esph_reasm_add(FAR struct esph_reasm_s *r, FAR const uint8_t *payload,
                   size_t len, bool more)
{
  if (!r->overflow && len <= r->size - r->len)
    {
      memcpy(r->buf + r->len, payload, len);
      r->len += len;
      return more ? 0 : 1;
    }

  /* Skip up to the last frame of this message, to start clean on the next */

  r->overflow = true;
  if (more)
    {
      return 0;
    }

  esph_reasm_reset(r);
  return -E2BIG;
}

/****************************************************************************
 * Name: esph_reasm_reset
 *
 * Description:
 *   Drop the message being reassembled.
 *
 ****************************************************************************/

void esph_reasm_reset(FAR struct esph_reasm_s *r)
{
  r->len      = 0;
  r->overflow = false;
}

/****************************************************************************
 * Name: esph_stream_parse
 *
 * Description:
 *   Look for a frame at the start of a byte stream.
 *
 ****************************************************************************/

int esph_stream_parse(FAR const uint8_t *buf, size_t len,
                      FAR struct esph_hdr_s *hdr)
{
  uint16_t sum;
  size_t total;

  if (len < ESPH_HDR_SIZE)
    {
      return 0;
    }

  /* Validate the header alone: the payload may be still on its way */

  if ((buf[HDR_IF] & 0x0f) == 0 || (buf[HDR_IF] & 0x0f) > IF_TYPE_MAX ||
      get_le16(&buf[HDR_OFFSET]) != ESPH_HDR_SIZE ||
      get_le16(&buf[HDR_LEN]) > ESPH_MAX_PAYLOAD)
    {
      return -EPROTO;
    }

  total = ESPH_HDR_SIZE + get_le16(&buf[HDR_LEN]);
  if (len < total)
    {
      return 0;
    }

  /* The sum is computed with its own field as zero */

  sum = esph_checksum(buf, total) - buf[HDR_CHECKSUM] -
        buf[HDR_CHECKSUM + 1];
  if (sum != get_le16(&buf[HDR_CHECKSUM]) ||
      esph_hdr_parse(buf, len, hdr) < 0)
    {
      return -EPROTO;
    }

  return (int)total;
}

/****************************************************************************
 * Name: esph_credit_start
 *
 * Description:
 *   Start counting from the credit of the boot event frame.
 *
 ****************************************************************************/

void esph_credit_start(FAR struct esph_credit_s *c, uint16_t unit,
                       uint16_t window, uint8_t credit)
{
  c->unit   = unit;
  c->window = window;
  c->taken  = credit;
  c->sent   = c->taken * unit;
}

/****************************************************************************
 * Name: esph_credit_update
 *
 * Description:
 *   Account the credit of a received frame.
 *
 ****************************************************************************/

bool esph_credit_update(FAR struct esph_credit_s *c, uint8_t credit)
{
  uint32_t step = (credit - c->taken) & CREDIT_MASK;

  /* The bytes of an incomplete unit are not reported */

  if (step * c->unit > c->sent - c->taken * c->unit)
    {
      return false;
    }

  c->taken += step;
  return true;
}

/****************************************************************************
 * Name: esph_credit_take
 *
 * Description:
 *   Account len bytes as sent, if they fit in the window.
 *
 ****************************************************************************/

bool esph_credit_take(FAR struct esph_credit_s *c, size_t len)
{
  if (c->unit != 0 &&
      c->sent - c->taken * c->unit + len > c->window)
    {
      return false;
    }

  c->sent += len;
  return true;
}

/****************************************************************************
 * Name: esph_credit_resync
 *
 * Description:
 *   Assume that nothing is in flight, because bytes were lost.
 *
 ****************************************************************************/

void esph_credit_resync(FAR struct esph_credit_s *c)
{
  c->sent = c->taken * c->unit;
}
