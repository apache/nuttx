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
  int ret;

  nxmutex_lock(&dev->rpctx_lock);

  stream = pb_ostream_from_buffer(dev->rpctx + ESPH_TLV_HDR_SIZE,
                                  ESPH_MAX_RPC);
  if (!pb_encode(&stream, ESPH_RPC_FIELDS, msg))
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
  int ret;

  nxmutex_lock(&dev->rpc_lock);

  msg->msg_type = RPC_TYPE_REQ;
  msg->msg_id   = id;
  msg->uid      = ++dev->rpc_uid;

  /* Wait for the response before sending: it may come right away */

  nxmutex_lock(&dev->rpc_ctx_lock);
  nxsem_reset(&dev->rpc_sem, 0);
  dev->rpc = msg;
  nxmutex_unlock(&dev->rpc_ctx_lock);

  ret = esph_rpc_send(dev, msg);
  if (ret < 0)
    {
      esph_rpc_finish(dev, NULL, ret);
    }
  else if (nxsem_tickwait_uninterruptible(&dev->rpc_sem,
                                          MSEC2TICK(RPC_TIMEOUT_MS)) < 0)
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
