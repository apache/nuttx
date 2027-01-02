/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_rpc.c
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

/* Commands to the co-processor.  A request is sent and the caller waits for
 * the response, one at a time.  The responses and the events come through
 * the transport thread.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <debug.h>
#include <errno.h>
#include <string.h>

#include <pb_decode.h>
#include <pb_encode.h>

#include "esp_hosted.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define RPC_TIMEOUT_MS         5000

#define RPC_TYPE_REQ           1
#define RPC_TYPE_RESP          2
#define RPC_TYPE_EVENT         3

/* Identifier of the response to a request */

#define RPC_RESP_ID(req)       ((req) + 256)

/* ESP-Hosted 1.4.1 bootstrap request IDs and response tags. */

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
#  define C6_REQ_MAC           257
#  define C6_REQ_MODE          260
#  define C6_REQ_INIT          278
#  define C6_REQ_START         280
#  define C6_REQ_STORAGE       313
#  define C6_REQ_VERSION       350
#  define C6_RESP_MAC          RPC_RESP_ID(C6_REQ_MAC)
#  define C6_RESP_VERSION      RPC_RESP_ID(C6_REQ_VERSION)
#endif

/* Results, esp_err_t */

#define ESP_OK                      0
#define ESP_ERR_NO_MEM              0x101
#define ESP_ERR_INVALID_ARG         0x102
#define ESP_ERR_INVALID_STATE       0x103
#define ESP_ERR_INVALID_SIZE        0x104
#define ESP_ERR_NOT_SUPPORTED       0x106
#define ESP_ERR_OTA_VALIDATE_FAILED 0x1503

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_rpc_errno
 *
 * Description:
 *   Convert the result of a command.
 *
 ****************************************************************************/

static int esph_rpc_errno(int32_t result)
{
  switch (result)
    {
      case ESP_OK:
        return OK;

      case ESP_ERR_NO_MEM:
        return -ENOMEM;

      case ESP_ERR_INVALID_ARG:
        return -EINVAL;

      case ESP_ERR_INVALID_STATE:
        return -EBUSY;

      case ESP_ERR_INVALID_SIZE:
        return -EFBIG;

      case ESP_ERR_NOT_SUPPORTED:
        return -EOPNOTSUPP;

      case ESP_ERR_OTA_VALIDATE_FAILED:
        return -EBADMSG;

      default:
        return -EIO;
    }
}

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
/****************************************************************************
 * Name: esph_c6_request
 *
 * Tell if a command belongs to the 1.4.1 bootstrap. An ioctl may call in
 * while the interface recovers, and must not join that sequence.
 ****************************************************************************/

static bool esph_c6_request(unsigned int id)
{
  return id == C6_REQ_VERSION || id == C6_REQ_INIT ||
         id == C6_REQ_STORAGE || id == C6_REQ_MODE ||
         id == C6_REQ_MAC || id == C6_REQ_START;
}

/****************************************************************************
 * Name: esph_c6_encode
 *
 * RPC v1 uses a different initialization message and MAC command.
 * Send explicit zeroes for RAM-only initialization and station index.
 ****************************************************************************/

static bool esph_c6_encode(pb_ostream_t *s, unsigned int id, uint32_t uid)
{
  static const uint8_t init[] =
  {
    10, 33, 8, 10, 16, 32, 24, 1, 40, 32, 48, 32, 64, 1, 72, 1,
    88, 0, 104, 6, 112, 0, 120, 240, 5, 128, 1, 32, 160, 1,
    207, 254, 188, 249, 1
  };

  static const uint8_t ram[] =
  {
    8, 1
  };

  static const uint8_t sta[] =
  {
    8, 0
  };

  FAR const uint8_t *body = ram;
  size_t size = sizeof(ram);

  switch (id)
    {
      case C6_REQ_VERSION:
      case C6_REQ_START:
        size = 0;
        break;

      case C6_REQ_INIT:
        body = init;
        size = sizeof(init);
        break;

      case C6_REQ_STORAGE:
      case C6_REQ_MODE:
        break;

      case C6_REQ_MAC:
        body = sta;
        break;

      default:
        return false;
    }

  return pb_encode_tag(s, PB_WT_VARINT, 1) &&
         pb_encode_varint(s, RPC_TYPE_REQ) &&
         pb_encode_tag(s, PB_WT_VARINT, 2) && pb_encode_varint(s, id) &&
         pb_encode_tag(s, PB_WT_VARINT, 3) && pb_encode_varint(s, uid) &&
         pb_encode_tag(s, PB_WT_STRING, id) &&
         pb_encode_string(s, body, size);
}

/****************************************************************************
 * Name: esph_c6_decode
 *
 * Check the response envelope, UID, single payload and firmware status.
 ****************************************************************************/

static int esph_c6_decode(pb_istream_t *s, unsigned int id, uint32_t uid,
                          FAR uint8_t *mac)
{
  pb_istream_t body = PB_ISTREAM_EMPTY;
  uint32_t header[4] =
  {
    0
  };

  uint32_t values[5] =
  {
    0
  };

  uint32_t seen = 0;
  uint32_t field;
  pb_wire_type_t type;
  bool eof;

  while (s->bytes_left)
    {
      if (!pb_decode_tag(s, &type, &field, &eof))
        {
          return -EPROTO;
        }

      if (type == PB_WT_VARINT && field >= 1 && field <= 3 &&
          !(seen & (1u << field)))
        {
          if (!pb_decode_varint32(s, &header[field]))
            {
              return -EPROTO;
            }

          seen |= 1u << field;
        }
      else if (type == PB_WT_STRING && field == id && !(seen & 1))
        {
          if (!pb_make_string_substream(s, &body))
            {
              return -EPROTO;
            }

          /* The input is an in-memory stream. Keep a bounded copy. */

          pb_istream_t skip = body;

          if (!pb_close_string_substream(s, &skip))
            {
              return -EPROTO;
            }

          seen |= 1;
        }
      else
        {
          return -EPROTO;
        }
    }

  if (seen != 15 || header[1] != RPC_TYPE_RESP ||
      header[2] != id || header[3] != uid)
    {
      return -EPROTO;
    }

  seen = 0;
  while (body.bytes_left)
    {
      if (!pb_decode_tag(&body, &type, &field, &eof) ||
          field < 1 || field > 4 || (seen & (1u << field)))
        {
          return -EPROTO;
        }

      seen |= 1u << field;
      if (id == C6_RESP_MAC && field == 1)
        {
          uint32_t len;

          if (type != PB_WT_STRING || !pb_decode_varint32(&body, &len) ||
              len != 6 || !pb_read(&body, mac, 6) || (mac[0] & 1) ||
              !(mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]))
            {
              return -EPROTO;
            }
        }
      else if (type != PB_WT_VARINT ||
               (id != C6_RESP_VERSION &&
                field != (id == C6_RESP_MAC ? 2 : 1)) ||
               !pb_decode_varint32(&body, &values[field]))
        {
          return -EPROTO;
        }
    }

  if (values[id == C6_RESP_MAC ? 2 : 1] != 0 ||
      (id == C6_RESP_MAC && !(seen & 2)))
    {
      return -EIO;
    }

  if (id == C6_RESP_VERSION &&
      (values[2] != 1 || values[3] != 4 || values[4] != 1))
    {
      return -EPROTONOSUPPORT;
    }

  return OK;
}
#endif

/****************************************************************************
 * Name: esph_rpc_send
 *
 * Description:
 *   Encode a request and hand it to the transport.  It takes the place of a
 *   previous one that was not sent in time.
 *
 ****************************************************************************/

static int esph_rpc_send(FAR struct esph_dev_s *dev,
                         FAR const esph_rpc_t *msg)
{
  pb_ostream_t stream;
  bool encoded;
  int ret;

  nxmutex_lock(&dev->rpctx_lock);

  stream = pb_ostream_from_buffer(dev->rpctx + ESPH_TLV_HDR_SIZE,
                                  ESPH_MAX_RPC);

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (dev->profile == ESPH_PROBING)
    {
      dev->caps_pending = msg->msg_id == C6_REQ_VERSION;
      encoded = esph_c6_encode(&stream, msg->msg_id, msg->uid);
    }
  else
#endif
    {
      encoded = pb_encode(&stream, ESPH_RPC_FIELDS, msg);
    }

  if (!encoded)
    {
      dev->rpctxlen = 0;
      ret = -EMSGSIZE;
    }
  else
    {
      ret = esph_tlv_build(dev->rpctx, stream.bytes_written);
      dev->rpctxlen = ret;
    }

  nxmutex_unlock(&dev->rpctx_lock);

  if (ret < 0)
    {
      return ret;
    }

  esph_transport_kick(dev);
  return OK;
}

/****************************************************************************
 * Name: esph_rpc_finish
 *
 * Description:
 *   End the command in progress, if any.
 *
 * Input Parameters:
 *   resp - Response, or NULL.  If it is the expected one, the caller of the
 *          command becomes the owner of its contents.
 *   ret  - Result of the command
 *
 * Returned Value:
 *   True if resp was taken.
 *
 ****************************************************************************/

static bool esph_rpc_finish(FAR struct esph_dev_s *dev,
                            FAR const esph_rpc_t *resp, int ret)
{
  bool taken = false;

  nxmutex_lock(&dev->rpc_ctx_lock);

  if (dev->rpc != NULL &&
      (resp == NULL ||
       (resp->uid == dev->rpc->uid &&
        resp->msg_id == RPC_RESP_ID(dev->rpc->msg_id))))
    {
      if (resp != NULL)
        {
          /* The contents of any other message would be misread */

          if (resp->which_payload == resp->msg_id)
            {
              *dev->rpc = *resp;
              taken = true;
            }
          else
            {
              ret = -EPROTO;
            }
        }

      dev->rpc_result = ret;
      dev->rpc = NULL;
      nxsem_post(&dev->rpc_sem);
    }

  nxmutex_unlock(&dev->rpc_ctx_lock);
  return taken;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_rpc_initialize
 *
 * Description:
 *   Initialize the state of the commands.
 *
 ****************************************************************************/

void esph_rpc_initialize(FAR struct esph_dev_s *dev)
{
  nxmutex_init(&dev->rpc_lock);
  nxmutex_init(&dev->rpc_ctx_lock);
  nxmutex_init(&dev->rpctx_lock);
  nxsem_init(&dev->rpc_sem, 0, 0);
}

/****************************************************************************
 * Name: esph_rpc_uninitialize
 *
 * Description:
 *   Release the resources of esph_rpc_initialize().
 *
 ****************************************************************************/

void esph_rpc_uninitialize(FAR struct esph_dev_s *dev)
{
  nxsem_destroy(&dev->rpc_sem);
  nxmutex_destroy(&dev->rpctx_lock);
  nxmutex_destroy(&dev->rpc_ctx_lock);
  nxmutex_destroy(&dev->rpc_lock);
}

/****************************************************************************
 * Name: esph_rpc_call
 *
 * Description:
 *   Send a command to the co-processor and wait for the response.
 *
 ****************************************************************************/

int esph_rpc_call(FAR struct esph_dev_s *dev, FAR esph_rpc_t *msg)
{
  int32_t result;
  int id = msg->which_payload;
  int timeout = RPC_TIMEOUT_MS;
  int ret;

  nxmutex_lock(&dev->rpc_lock);

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (dev->profile == ESPH_LEGACY && id == ESPH_RPC_REQ_WIFI_SCAN_START_TAG)
    {
      timeout = 18000;
    }
#endif

  msg->msg_type = RPC_TYPE_REQ;
  msg->msg_id   = id;
  msg->uid      = ++dev->rpc_uid;

  /* Wait for the response before sending: it may come right away */

  nxmutex_lock(&dev->rpc_ctx_lock);
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  /* Under this lock a reset or a rejection either is seen here, or finds
   * the command and cancels it.
   */

  if (dev->profile == ESPH_REJECTED || dev->profile == ESPH_UNSET ||
      (dev->profile == ESPH_PROBING && !esph_c6_request(id)))
    {
      ret = dev->profile == ESPH_REJECTED ? -EPROTONOSUPPORT : -ECONNRESET;
      nxmutex_unlock(&dev->rpc_ctx_lock);
      nxmutex_unlock(&dev->rpc_lock);
      return ret;
    }
#endif

  nxsem_reset(&dev->rpc_sem, 0);
  dev->rpc = msg;
  nxmutex_unlock(&dev->rpc_ctx_lock);

  ret = esph_rpc_send(dev, msg);
  if (ret < 0)
    {
      esph_rpc_finish(dev, NULL, ret);
    }
  else if (nxsem_tickwait_uninterruptible(&dev->rpc_sem,
                                          MSEC2TICK(timeout)) < 0)
    {
      /* No effect if the response came in the meantime */

      esph_rpc_finish(dev, NULL, -ETIMEDOUT);
    }

  ret = dev->rpc_result;
  nxmutex_unlock(&dev->rpc_lock);

  if (ret < 0)
    {
      wlerr("ERROR: command %d failed: %d\n", id, ret);
      return ret;
    }

  /* The result is the first member of every response */

  result = msg->payload.resp_wifi_init.resp;
  if (result != ESP_OK)
    {
      wlerr("ERROR: command %d refused: 0x%" PRIx32 "\n", id, result);
      esph_rpc_release(msg);
      return esph_rpc_errno(result);
    }

  return OK;
}

/****************************************************************************
 * Name: esph_rpc_release
 *
 * Description:
 *   Release the memory of a response.
 *
 ****************************************************************************/

void esph_rpc_release(FAR esph_rpc_t *msg)
{
  pb_release(ESPH_RPC_FIELDS, msg);
}

/****************************************************************************
 * Name: esph_rpc_cancel
 *
 * Description:
 *   End the command in progress, whose response will not come.
 *
 ****************************************************************************/

void esph_rpc_cancel(FAR struct esph_dev_s *dev)
{
  nxmutex_lock(&dev->rpctx_lock);
  dev->rpctxlen = 0;
  nxmutex_unlock(&dev->rpctx_lock);

  esph_rpc_finish(dev, NULL, -ECONNRESET);
}

/****************************************************************************
 * Name: esph_rpc_rx
 *
 * Description:
 *   Handle a message from the co-processor.
 *
 ****************************************************************************/

void esph_rpc_rx(FAR struct esph_dev_s *dev, FAR const uint8_t *buf,
                 size_t len)
{
  FAR esph_rpc_t *msg = &dev->rpcmsg;
  pb_istream_t stream = pb_istream_from_buffer(buf, len);

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (dev->profile == ESPH_PROBING)
    {
      nxmutex_lock(&dev->rpc_ctx_lock);
      if (dev->rpc != NULL)
        {
          dev->rpc_result = esph_c6_decode(&stream,
            RPC_RESP_ID(dev->rpc->msg_id), dev->rpc->uid, dev->legacy_mac);
          dev->rpc = NULL;
          nxsem_post(&dev->rpc_sem);
        }

      nxmutex_unlock(&dev->rpc_ctx_lock);
      return;
    }
#endif

  /* In case of error pb_decode() releases what it allocated */

  if (!pb_decode(&stream, ESPH_RPC_FIELDS, msg))
    {
      dev->stats.rpcbad++;
      return;
    }

  dev->stats.rpcrx++;

  if (msg->msg_type == RPC_TYPE_RESP)
    {
      if (esph_rpc_finish(dev, msg, OK))
        {
          return;
        }

      dev->stats.rpclate++;
    }
  else if (msg->msg_type == RPC_TYPE_EVENT &&
           msg->which_payload == msg->msg_id)
    {
      esph_netdev_event(dev, msg);
    }

  esph_rpc_release(msg);
}

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
/****************************************************************************
 * Name: esph_c6_reset
 *
 * The driver is about to reset the companion. The profile must be found
 * again from the next boot event. A rejected profile stays rejected, and a
 * native one is checked by the boot event. Called by the transport thread.
 ****************************************************************************/

void esph_c6_reset(FAR struct esph_dev_s *dev)
{
  nxmutex_lock(&dev->rpc_ctx_lock);
  if (dev->profile == ESPH_PROBING || dev->profile == ESPH_LEGACY)
    {
      dev->profile = ESPH_UNSET;
      dev->seq     = 0;
    }

  nxmutex_unlock(&dev->rpc_ctx_lock);
  esph_rpc_cancel(dev);
}

/****************************************************************************
 * Name: esph_c6_start
 *
 * Version confirmation must precede init, RAM storage, station mode,
 * station MAC retrieval and start. Use the normal single-flight RPC lock.
 *
 * A registered interface recovers from a lost link: -ETIMEDOUT and
 * -ECONNRESET do not reject the firmware then, and the companion is reset
 * to run the sequence again from the start.
 ****************************************************************************/

int esph_c6_start(FAR struct esph_dev_s *dev, FAR uint8_t *mac)
{
  static const uint16_t ids[] =
  {
    C6_REQ_VERSION, C6_REQ_INIT, C6_REQ_STORAGE,
    C6_REQ_MODE, C6_REQ_MAC, C6_REQ_START
  };

  uint32_t boots = dev->stats.boots;
  esph_rpc_t msg;
  unsigned int i;
  bool current;
  int ret = OK;

  for (i = 0; i < sizeof(ids) / sizeof(ids[0]) && ret >= 0; i++)
    {
      memset(&msg, 0, sizeof(msg));
      msg.which_payload = ids[i];
      ret = esph_rpc_call(dev, &msg);
    }

  /* Only judge the boot that answered, not one that came meanwhile */

  nxmutex_lock(&dev->rpc_ctx_lock);
  current = dev->profile == ESPH_PROBING && dev->stats.boots == boots;
  if (ret >= 0 && !current)
    {
      ret = -ECONNRESET;
    }
  else if (ret >= 0)
    {
      memcpy(mac, dev->legacy_mac, 6);
      dev->boot.version = ESPH_VERSION(1, 4, 1);
      dev->profile = ESPH_LEGACY;
    }
  else if (dev->netdev == NULL ||
           (current && ret != -ETIMEDOUT && ret != -ECONNRESET))
    {
      dev->profile = ESPH_REJECTED;
    }

  nxmutex_unlock(&dev->rpc_ctx_lock);

  if (ret == -ETIMEDOUT && current && dev->netdev != NULL)
    {
      esph_transport_reset(dev);
    }

  return ret;
}
#endif
