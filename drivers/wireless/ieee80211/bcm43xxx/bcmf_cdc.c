/****************************************************************************
 * drivers/wireless/ieee80211/bcm43xxx/bcmf_cdc.c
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
#include <nuttx/compiler.h>

#include <nuttx/debug.h>
#include <errno.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <inttypes.h>
#include <stddef.h>
#include <string.h>

#include "bcmf_driver.h"
#include "bcmf_ioctl.h"
#include "bcmf_utils.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Control header flags */

#define BCMF_CONTROL_ERROR    0x01      /* Command failure flag */
#define BCMF_CONTROL_SET      0x02      /* Command type: SET = 1, GET = 0 */
#define BCMF_CONTROL_INTERFACE_SHIFT 12
#define BCMF_CONTROL_REQID_SHIFT     16

#define BCMF_CONTROL_TIMEOUT_MS 10000

/* A response comes within 20 ms (WLC_UP, the slowest seen; most take
 * 0.3 ms).  The firmware sometimes never answers a request that comes
 * right after the response to the one before: one resend after this time.
 */

#define BCMF_CONTROL_RESEND_MS  1000

/****************************************************************************
 * Private Types
 ****************************************************************************/

begin_packed_struct struct bcmf_cdc_header
{
  uint32_t cmd;    /* Command to be sent */
  uint32_t len;    /* Size of command data */
  uint32_t flags;  /* cdc request flags, see above */
  uint32_t status; /* Returned status code from chip */
} end_packed_struct;

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static FAR struct bcmf_frame_s *bcmf_cdc_allocate_frame(
                                FAR struct bcmf_dev_s *priv, FAR char *name,
                                FAR uint8_t *data, uint32_t len);

static int bcmf_cdc_sendframe(FAR struct bcmf_dev_s *priv, uint32_t cmd,
                              int ifidx, bool set,
                              FAR struct bcmf_frame_s *frame);

static int bcmf_cdc_control_request(FAR struct bcmf_dev_s *priv,
                                    uint32_t ifidx, bool set, uint32_t cmd,
                                    FAR char *name, FAR uint8_t *data,
                                    FAR uint32_t *len);

static int bcmf_cdc_control_request_unsafe(FAR struct bcmf_dev_s *priv,
                                           uint32_t ifidx, bool set,
                                           uint32_t cmd, FAR char *name,
                                           FAR uint8_t *data,
                                           FAR uint32_t *len);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static FAR struct bcmf_frame_s *
bcmf_cdc_allocate_frame(FAR struct bcmf_dev_s *priv, FAR char *name,
                        FAR uint8_t *data, uint32_t len)
{
  uint32_t data_len;
  uint16_t name_len;
  FAR struct bcmf_frame_s *frame;

  if (name)
    {
      name_len = strlen(name) + 1;
    }
  else
    {
      name_len = 0;
    }

  if (data)
    {
      data_len = len;
    }
  else
    {
      data_len = 0;
    }

  /* Allocate control frame */

  frame = priv->bus->allocate_frame(priv,
                sizeof(struct bcmf_cdc_header) + data_len + name_len,
                true, true);

  if (!frame)
    {
      return NULL;
    }

  /* Copy name string and data */

  memcpy(frame->data + sizeof(struct bcmf_cdc_header), name, name_len);
  memcpy(frame->data + sizeof(struct bcmf_cdc_header)
                     + name_len, data, data_len);

  return frame;
}

int bcmf_cdc_sendframe(FAR struct bcmf_dev_s *priv, uint32_t cmd,
                       int ifidx, bool set, FAR struct bcmf_frame_s *frame)
{
  FAR struct bcmf_cdc_header *header =
      (FAR struct bcmf_cdc_header *)frame->data;
  uint32_t cdc_data_len;

  /* Setup control frame header */

  cdc_data_len = frame->len - (uint32_t)(frame->data - frame->base);

  header->cmd = cmd;
  header->len = cdc_data_len - sizeof(struct bcmf_cdc_header);
  header->status = 0;
  header->flags = priv->control_reqid << BCMF_CONTROL_REQID_SHIFT;
  header->flags |= ifidx << BCMF_CONTROL_INTERFACE_SHIFT;

  if (set)
    {
      header->flags |= BCMF_CONTROL_SET;
    }

  /* Send frame */

  return priv->bus->txframe(priv, frame, true);
}

int bcmf_cdc_control_request(FAR struct bcmf_dev_s *priv,
                             uint32_t ifidx, bool set, uint32_t cmd,
                             FAR char *name, FAR uint8_t *data,
                             FAR uint32_t *len)
{
  int ret;

  /* Take device control mutex */

  if ((ret = nxsem_wait_uninterruptible(&priv->control_mutex)) < 0)
    {
      return ret;
    }

  ret = bcmf_cdc_control_request_unsafe(priv, ifidx, set, cmd,
                                        name, data, len);

  nxsem_post(&priv->control_mutex);
  return ret;
}

int bcmf_cdc_control_request_unsafe(FAR struct bcmf_dev_s *priv,
                                    uint32_t ifidx, bool set, uint32_t cmd,
                                    FAR char *name, FAR uint8_t *data,
                                    FAR uint32_t *len)
{
  int ret;
  int attempt;
  bool answered;
  irqstate_t flags;
  FAR struct bcmf_frame_s *frame;
  FAR uint8_t *rxbuf = NULL;
  uint32_t out_len = *len;

  *len = 0;

  /* The bcmf thread receives the response.  It cannot write to the
   * caller's buffer, which may be in the address environment of a user
   * process: it writes to a buffer of the kernel, and the caller copies
   * from there.
   */

  if (!set && out_len > 0)
    {
      rxbuf = kmm_malloc(out_len);
      if (rxbuf == NULL)
        {
          return -ENOMEM;
        }
    }

  /* Prepare control frame */

  frame = bcmf_cdc_allocate_frame(priv, name, data, out_len);
  if (!frame)
    {
      wlerr("Cannot allocate cdc frame\n");
      kmm_free(rxbuf);
      return -ENOMEM;
    }

#ifdef CONFIG_DEBUG_WIRELESS_INFO
  if (cmd == WLC_SET_VAR  ||  cmd == WLC_GET_VAR)
    {
      wlinfo(">>> Sending control %d %d 0x%08lX [%d] %s %s \n",
             ifidx,
             set,
             cmd,
             out_len,
             set ? "set" : "get",
             name);
    }
  else
    {
      wlinfo(">>> Sending control %d %d 0x%08lX [%d] %s cmd: %d\n",
             ifidx,
             set,
             cmd,
             out_len,
             set ? "set" : "get",
             cmd);
    }
#endif

  for (attempt = 0; ; attempt++)
    {
      if (attempt > 0)
        {
          frame = bcmf_cdc_allocate_frame(priv, name, data, out_len);
          if (!frame)
            {
              wlerr("Cannot allocate cdc frame\n");
              ret = -ENOMEM;
              break;
            }
        }

      /* Setup buffer to store response, and a new request id: the
       * response to an earlier request is not taken for this one.
       */

      flags = enter_critical_section();
      priv->control_reqid++;
      priv->control_rxdata = rxbuf;
      priv->control_rxdata_len = out_len;
      priv->control_pending = true;
      leave_critical_section(flags);

      /* Send control frame. iovar buffer is freed when sent */

      ret = bcmf_cdc_sendframe(priv, cmd, ifidx, set, frame);
      if (ret == OK)
        {
          ret = nxsem_tickwait_uninterruptible(&priv->control_timeout,
                    MSEC2TICK(attempt == 0 ? BCMF_CONTROL_RESEND_MS :
                              BCMF_CONTROL_TIMEOUT_MS -
                              BCMF_CONTROL_RESEND_MS));
        }
      else
        {
          /* Free allocated iovar buffer */

          wlerr("cdc send frame failed: %d\n", ret);
          priv->bus->free_frame(priv, frame);
        }

      /* Take the buffer back from the bcmf thread: a response that comes
       * later is neither copied nor posted
       * (bcmf_cdc_process_control_frame()).  One that came as the wait
       * timed out has posted: take its post.
       */

      flags = enter_critical_section();
      answered = !priv->control_pending;
      priv->control_pending = false;
      priv->control_rxdata = NULL;
      leave_critical_section(flags);

      if (answered && ret == -ETIMEDOUT)
        {
          nxsem_trywait(&priv->control_timeout);
          ret = OK;
        }

      if (ret == -ETIMEDOUT && attempt == 0)
        {
          wlwarn("No response to control %" PRIu32 ", sent again\n", cmd);
          continue;
        }

      if (ret < 0)
        {
          wlerr("Error while waiting for control response %d\n", ret);
        }

      break;
    }

  if (ret == OK && rxbuf != NULL)
    {
      memcpy(data, rxbuf, priv->control_rxdata_len);
    }

  kmm_free(rxbuf);

  if (ret < 0)
    {
      return ret;
    }

  *len = priv->control_rxdata_len;

  /* Check frame status */

  if (priv->control_status != 0)
    {
      wlerr("Invalid cdc status 0x%" PRIx32 "\n", priv->control_status);
      return -EINVAL;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int bcmf_cdc_iovar_request(FAR struct bcmf_dev_s *priv,
                           uint32_t ifidx, bool set, FAR char *name,
                           FAR uint8_t *data, FAR uint32_t *len)
{
  return bcmf_cdc_control_request(priv, ifidx, set,
                                  set ? WLC_SET_VAR : WLC_GET_VAR, name,
                                  data, len);
}

int bcmf_cdc_iovar_request_unsafe(FAR struct bcmf_dev_s *priv,
                                  uint32_t ifidx, bool set, FAR char *name,
                                  FAR uint8_t *data, FAR uint32_t *len)
{
  return bcmf_cdc_control_request_unsafe(priv, ifidx, set,
                                         set ? WLC_SET_VAR : WLC_GET_VAR,
                                         name, data, len);
}

int bcmf_cdc_ioctl(FAR struct bcmf_dev_s *priv, uint32_t ifidx, bool set,
                   uint32_t cmd, FAR uint8_t *data, FAR uint32_t *len)
{
  return bcmf_cdc_control_request(priv, ifidx, set, cmd, NULL, data, len);
}

/****************************************************************************
 * Name: bcmf_cdc_process_control_frame
 ****************************************************************************/

int bcmf_cdc_process_control_frame(FAR struct bcmf_dev_s *priv,
                                   FAR struct bcmf_frame_s *frame)
{
  unsigned int data_size;
  FAR struct bcmf_cdc_header *cdc_header;
  irqstate_t flags;

  /* Check frame */

  data_size = frame->len - (unsigned int)(frame->data - frame->base);

  if (data_size < sizeof(struct bcmf_cdc_header))
    {
      wlerr("Control frame too small\n");
      return -EINVAL;
    }

  cdc_header = (FAR struct bcmf_cdc_header *)frame->data;

  if (data_size < cdc_header->len ||
      data_size < sizeof(struct bcmf_cdc_header) + cdc_header->len)
    {
      wlerr("Invalid control frame size\n");
      return -EINVAL;
    }

  /* TODO check interface ? */

  flags = enter_critical_section();
  if (priv->control_pending &&
      cdc_header->flags >> BCMF_CONTROL_REQID_SHIFT == priv->control_reqid)
    {
      /* Expected frame received, send it back to user */

      priv->control_status = cdc_header->status;

      /* The buffer is the kernel's (bcmf_cdc_control_request_unsafe());
       * the requester takes it back in a critical section.  It is posted
       * once, in the critical section: a late response posts nothing.
       */

      if (priv->control_rxdata)
        {
          if (priv->control_rxdata_len > cdc_header->len)
            {
              wlerr("Not enough data %d %" PRId32 "\n",
                    priv->control_rxdata_len, cdc_header->len);
              priv->control_rxdata_len = cdc_header->len;
            }

          memcpy(priv->control_rxdata, (FAR uint8_t *)&cdc_header[1],
                 priv->control_rxdata_len);
        }

      priv->control_pending = false;
      nxsem_post(&priv->control_timeout);
      leave_critical_section(flags);
      return OK;
    }

  leave_critical_section(flags);
  wlinfo("Got unexpected control frame\n");
  return -EINVAL;
}
