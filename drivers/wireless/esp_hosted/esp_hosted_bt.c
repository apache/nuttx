/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_bt.c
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

/* Bluetooth controller of the co-processor.  Once it is started by commands
 * it exchanges HCI packets, that go along with the Ethernet frames.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <debug.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/circbuf.h>
#include <nuttx/kmalloc.h>
#include <nuttx/kthread.h>
#include <nuttx/nuttx.h>
#include <nuttx/wireless/bluetooth/bt_driver.h>
#include <nuttx/wireless/bluetooth/bt_hci.h>
#include <nuttx/wireless/bluetooth/bt_uart.h>
#include <nuttx/wqueue.h>

#include "esp_hosted.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Values of the feature control command */

#define FEATURE_BLUETOOTH      1

#define BT_CMD_INIT            1
#define BT_CMD_ENABLE          3
#define BT_CMD_DISABLE         4

/* How long a sender waits for the previous packet to go */

#define TX_TIMEOUT_MS          1000

/* Pause before trying again to start the controller */

#define RETRY_DELAY_MS         2000

/* Code of the hardware error event that tells the stack about a restart.
 * Its meaning is up to the vendor.
 */

#define HW_ERROR_RESTART       0xff

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct esph_bt_s
{
  struct bt_driver_s drv;      /* Interface with the Bluetooth stack */
  FAR struct esph_dev_s *core;

  /* Controller */

  mutex_t       lock;          /* Held to start and stop the controller */
  struct work_s work;          /* Starts it again after a restart */
  uint32_t      boots;         /* Boot of the co-processor it belongs to */
  bool          inited;
  bool          wanted;        /* The stack opened the device */
  volatile bool enabled;       /* The stack may receive packets */

  /* Packet to send, one at a time.  The length is zero if there is none. */

  sem_t             txfree;    /* Posted when the packet was sent */
  mutex_t           txlock;
  volatile uint16_t txlen;
  uint8_t           txtype;
  uint8_t           txbuf[ESPH_MAX_PAYLOAD];

  /* Received packets: a length, the H4 type and the packet.  The stack may
   * block waiting for buffers, what the transport thread cannot do: they are
   * given to it by another thread.
   */

  sem_t            rxsem;
  mutex_t          rxlock;
  struct circbuf_s rxring;
  uint8_t          rxbuf[ESPH_MAX_PAYLOAD];
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_bt_command
 *
 * Description:
 *   Send a command that controls the Bluetooth controller.
 *
 ****************************************************************************/

static int esph_bt_command(FAR struct esph_bt_s *priv, int command)
{
  esph_rpc_t msg;

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_FEATURE_CONTROL_TAG;
  msg.payload.req_feature_control.feature = FEATURE_BLUETOOTH;
  msg.payload.req_feature_control.command = command;
  return esph_rpc_call(priv->core, &msg);
}

/****************************************************************************
 * Name: esph_bt_init
 *
 * Description:
 *   Initialize the controller, if it was not since the last restart.
 *
 ****************************************************************************/

static int esph_bt_init(FAR struct esph_bt_s *priv)
{
  uint32_t boots = priv->core->stats.boots;
  int ret;

  if (priv->inited && priv->boots == boots)
    {
      return OK;
    }

  priv->inited = false;
  ret = esph_bt_command(priv, BT_CMD_INIT);
  if (ret < 0)
    {
      return ret;
    }

  priv->boots  = boots;
  priv->inited = true;
  return OK;
}

/****************************************************************************
 * Name: esph_bt_enable
 *
 * Description:
 *   Start the controller.
 *
 ****************************************************************************/

static int esph_bt_enable(FAR struct esph_bt_s *priv)
{
  int ret;

  ret = esph_bt_init(priv);
  if (ret < 0)
    {
      return ret;
    }

  ret = esph_bt_command(priv, BT_CMD_ENABLE);
  if (ret < 0)
    {
      return ret;
    }

  /* It may have restarted again after the last command */

  if (priv->core->stats.boots != priv->boots)
    {
      return -ECONNRESET;
    }

  /* Nothing received before this is for the stack */

  nxmutex_lock(&priv->rxlock);
  circbuf_reset(&priv->rxring);
  nxmutex_unlock(&priv->rxlock);

  priv->enabled = true;
  return OK;
}

/****************************************************************************
 * Name: esph_bt_worker
 *
 * Description:
 *   Start again the controller of a co-processor that restarted.  The state
 *   the stack left in it is lost: tell the stack.
 *
 ****************************************************************************/

static void esph_bt_worker(FAR void *arg)
{
  static const uint8_t event[] =
  {
    H4_EVT, BT_HCI_EVT_HARDWARE_ERROR, 1, HW_ERROR_RESTART
  };

  FAR struct esph_bt_s *priv = arg;
  int ret;

  nxmutex_lock(&priv->lock);

  if (priv->wanted && !priv->enabled)
    {
      ret = esph_bt_enable(priv);
      if (ret < 0)
        {
          work_queue(LPWORK, &priv->work, esph_bt_worker, priv,
                     MSEC2TICK(RETRY_DELAY_MS));
        }
      else
        {
          esph_bt_rx(priv->core, event, sizeof(event));
        }
    }

  nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Name: esph_bt_open
 *
 * Description:
 *   Start the controller.  Called by the Bluetooth stack.
 *
 ****************************************************************************/

static int esph_bt_open(FAR struct bt_driver_s *drv)
{
  FAR struct esph_bt_s *priv = container_of(drv, struct esph_bt_s, drv);
  int ret;

  nxmutex_lock(&priv->lock);
  ret = esph_bt_enable(priv);
  priv->wanted = ret >= 0;
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: esph_bt_close
 *
 * Description:
 *   Stop the controller.  Called by the Bluetooth stack.
 *
 ****************************************************************************/

static void esph_bt_close(FAR struct bt_driver_s *drv)
{
  FAR struct esph_bt_s *priv = container_of(drv, struct esph_bt_s, drv);

  nxmutex_lock(&priv->lock);

  priv->wanted = false;
  if (priv->enabled)
    {
      priv->enabled = false;
      esph_bt_command(priv, BT_CMD_DISABLE);
    }

  nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Name: esph_bt_send
 *
 * Description:
 *   Send a packet to the controller.  Called by the Bluetooth stack.
 *
 ****************************************************************************/

static int esph_bt_send(FAR struct bt_driver_s *drv, enum bt_buf_type_e type,
                        FAR void *data, size_t len)
{
  FAR struct esph_bt_s *priv = container_of(drv, struct esph_bt_s, drv);
  uint8_t h4type;
  int ret;

  switch (type)
    {
      case BT_CMD:
        h4type = H4_CMD;
        break;

      case BT_ACL_OUT:
        h4type = H4_ACL;
        break;

      case BT_ISO_OUT:
        h4type = H4_ISO;
        break;

      default:
        return -EINVAL;
    }

  if (len == 0 || len > sizeof(priv->txbuf))
    {
      return -EINVAL;
    }

  if (!priv->enabled)
    {
      return -ENETDOWN;
    }

  ret = nxsem_tickwait_uninterruptible(&priv->txfree,
                                       MSEC2TICK(TX_TIMEOUT_MS));
  if (ret < 0)
    {
      wlerr("ERROR: the last packet was not sent: %d\n", ret);
      return ret;
    }

  nxmutex_lock(&priv->txlock);
  memcpy(priv->txbuf, data, len);
  priv->txtype = h4type;
  priv->txlen  = len;
  nxmutex_unlock(&priv->txlock);

  esph_transport_kick(priv->core);
  return len;
}

/****************************************************************************
 * Name: esph_bt_discardable
 *
 * Description:
 *   Tell if a packet may be dropped with no harm: advertising reports, that
 *   are many and repeat.
 *
 ****************************************************************************/

static bool esph_bt_discardable(FAR const uint8_t *pkt, size_t len)
{
  return len > 3 && pkt[0] == H4_EVT && pkt[1] == BT_HCI_EVT_LE_META_EVENT &&
         pkt[3] == BT_HCI_EVT_LE_ADVERTISING_REPORT;
}

/****************************************************************************
 * Name: esph_bt_deliver
 *
 * Description:
 *   Give the oldest received packet to the Bluetooth stack.
 *
 * Returned Value:
 *   False if there was none.
 *
 ****************************************************************************/

static bool esph_bt_deliver(FAR struct esph_bt_s *priv)
{
  enum bt_buf_type_e type;
  uint16_t len = 0;
  int ret;

  nxmutex_lock(&priv->rxlock);
  if (circbuf_read(&priv->rxring, &len, sizeof(len)) == sizeof(len))
    {
      circbuf_read(&priv->rxring, priv->rxbuf, len);
    }

  nxmutex_unlock(&priv->rxlock);

  if (len == 0)
    {
      return false;
    }

  switch (priv->rxbuf[0])
    {
      case H4_EVT:
        type = BT_EVT;
        break;

      case H4_ACL:
        type = BT_ACL_IN;
        break;

      case H4_ISO:
        type = BT_ISO_IN;
        break;

      default:
        wlerr("ERROR: unknown packet type %u\n", priv->rxbuf[0]);
        return true;
    }

  ret = bt_netdev_receive(&priv->drv, type, priv->rxbuf + H4_HEADER_SIZE,
                          len - H4_HEADER_SIZE);
  if (ret < 0)
    {
      wlwarn("WARNING: packet not accepted: %d\n", ret);
    }

  return true;
}

/****************************************************************************
 * Name: esph_bt_thread
 *
 * Description:
 *   Give the received packets to the Bluetooth stack.
 *
 ****************************************************************************/

static int esph_bt_thread(int argc, FAR char *argv[])
{
  FAR struct esph_bt_s *priv =
    (FAR struct esph_bt_s *)((uintptr_t)strtoul(argv[1], NULL, 16));

  for (; ; )
    {
      nxsem_wait_uninterruptible(&priv->rxsem);
      while (esph_bt_deliver(priv))
        {
        }
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_bt_rx
 *
 * Description:
 *   Handle a HCI packet from the controller.
 *
 ****************************************************************************/

void esph_bt_rx(FAR struct esph_dev_s *dev, FAR const uint8_t *pkt,
                size_t len)
{
  FAR struct esph_bt_s *priv = dev->bt;
  uint16_t hdr = len;
  size_t need = sizeof(hdr) + len;
  bool stored = false;

  if (priv == NULL || !priv->enabled || len <= H4_HEADER_SIZE ||
      len > sizeof(priv->rxbuf))
    {
      dev->stats.rxdrop++;
      return;
    }

  /* Keep room for the events that matter */

  if (esph_bt_discardable(pkt, len))
    {
      need += CONFIG_WL_ESP_HOSTED_BT_RXBUFSIZE / 2;
    }

  nxmutex_lock(&priv->rxlock);
  if (circbuf_space(&priv->rxring) >= need)
    {
      circbuf_write(&priv->rxring, &hdr, sizeof(hdr));
      circbuf_write(&priv->rxring, pkt, len);
      stored = true;
    }

  nxmutex_unlock(&priv->rxlock);

  if (stored)
    {
      nxsem_post(&priv->rxsem);
    }
  else
    {
      dev->stats.btnobuf++;
    }
}

/****************************************************************************
 * Name: esph_bt_txpending
 *
 * Description:
 *   Tell if there is any HCI packet to send.
 *
 ****************************************************************************/

bool esph_bt_txpending(FAR struct esph_dev_s *dev)
{
  return dev->bt != NULL && dev->bt->txlen > 0;
}

/****************************************************************************
 * Name: esph_bt_txnext
 *
 * Description:
 *   Copy the next HCI packet to send.
 *
 ****************************************************************************/

size_t esph_bt_txnext(FAR struct esph_dev_s *dev, FAR uint8_t *type,
                      FAR uint8_t *buf)
{
  FAR struct esph_bt_s *priv = dev->bt;
  size_t len;

  if (priv == NULL)
    {
      return 0;
    }

  nxmutex_lock(&priv->txlock);

  len = priv->txlen;
  if (len > 0)
    {
      memcpy(buf, priv->txbuf, len);
      *type = priv->txtype;

      priv->txlen = 0;
      nxsem_post(&priv->txfree);
    }

  nxmutex_unlock(&priv->txlock);
  return len;
}

/****************************************************************************
 * Name: esph_bt_restart
 *
 * Description:
 *   The co-processor restarted: start the Bluetooth controller again.
 *
 ****************************************************************************/

void esph_bt_restart(FAR struct esph_dev_s *dev)
{
  FAR struct esph_bt_s *priv = dev->bt;

  if (priv == NULL)
    {
      return;
    }

  /* A packet not sent yet is for the controller that is gone */

  priv->enabled = false;

  nxmutex_lock(&priv->txlock);
  if (priv->txlen > 0)
    {
      priv->txlen = 0;
      nxsem_post(&priv->txfree);
    }

  nxmutex_unlock(&priv->txlock);

  work_queue(LPWORK, &priv->work, esph_bt_worker, priv,
             MSEC2TICK(ESPH_READY_DELAY_MS));
}

/****************************************************************************
 * Name: esph_bt_register
 *
 * Description:
 *   Start the Bluetooth controller of the co-processor and register it.
 *
 ****************************************************************************/

int esph_bt_register(FAR struct esph_dev_s *dev)
{
  FAR struct esph_bt_s *priv;
  FAR char *argv[2];
  char arg[2 * sizeof(uintptr_t) + 1];
  int ret;

  priv = kmm_zalloc(sizeof(struct esph_bt_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->core      = dev;
  priv->drv.open  = esph_bt_open;
  priv->drv.send  = esph_bt_send;
  priv->drv.close = esph_bt_close;
  nxmutex_init(&priv->lock);
  nxmutex_init(&priv->txlock);
  nxmutex_init(&priv->rxlock);
  nxsem_init(&priv->txfree, 0, 1);
  nxsem_init(&priv->rxsem, 0, 0);

  /* This is how to know if the co-processor has Bluetooth */

  ret = esph_bt_init(priv);
  if (ret < 0)
    {
      goto errout;
    }

  ret = circbuf_init(&priv->rxring, NULL, CONFIG_WL_ESP_HOSTED_BT_RXBUFSIZE);
  if (ret < 0)
    {
      goto errout;
    }

  snprintf(arg, sizeof(arg), "%" PRIxPTR, (uintptr_t)priv);
  argv[0] = arg;
  argv[1] = NULL;

  ret = kthread_create("esp_hosted_bt", CONFIG_WL_ESP_HOSTED_NET_PRIORITY,
                       CONFIG_WL_ESP_HOSTED_BT_STACKSIZE, esph_bt_thread,
                       argv);
  if (ret < 0)
    {
      circbuf_uninit(&priv->rxring);
      goto errout;
    }

  /* The registration may already talk to the controller.  From here on the
   * threads use priv: it is not released.
   */

  dev->bt = priv;

  ret = bt_driver_register(&priv->drv);
  if (ret < 0)
    {
      wlerr("ERROR: failed to register the Bluetooth device: %d\n", ret);
      esph_bt_close(&priv->drv);
    }

  return ret;

errout:
  nxsem_destroy(&priv->rxsem);
  nxsem_destroy(&priv->txfree);
  nxmutex_destroy(&priv->rxlock);
  nxmutex_destroy(&priv->txlock);
  nxmutex_destroy(&priv->lock);
  kmm_free(priv);
  return ret;
}
