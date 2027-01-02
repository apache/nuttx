/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted_netdev.c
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

/* Network interface of the station.  The co-processor runs the Wi-Fi stack
 * and the WPA supplicant: here there are only Ethernet frames, commands and
 * events.
 *
 * The events come in the transport thread, which cannot send commands nor
 * take the network lock.  They change the state, wake up the caller that
 * waits for them and leave the rest to the work queue.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <debug.h>
#include <errno.h>
#include <stddef.h>
#include <string.h>
#include <sys/param.h>

#include <net/if.h>
#include <net/if_arp.h>

#include <nuttx/clock.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/net/ethernet.h>
#include <nuttx/net/netdev_lowerhalf.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/wireless/wireless.h>
#include <nuttx/wqueue.h>

#include "esp_hosted.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Packets waiting for the transport.  When the queue is full the network
 * keeps them.
 */

#define TXQ_MAX                8

#define SSID_MAX               32
#define PASSPHRASE_MAX         64
#define MAC_LEN                6

/* Values of the co-processor */

#define WIFI_IF_STA            0
#define WIFI_MODE_STA          1
#define WIFI_PS_NONE           0
#define WIFI_PS_MIN_MODEM      1
#define WIFI_AUTH_OPEN         0
#define WIFI_AUTH_WPA_PSK      2
#define WIFI_AUTH_WPA2_PSK     3
#define WIFI_AUTH_WPA3_PSK     6
#define WIFI_SAE_PWE_BOTH      2
#define WIFI_INIT_MAGIC        0x1f2f3f4f

/* Time limits */

#define SCAN_TIMEOUT_MS        10000

/* Time in each channel of a scan, in milliseconds.  With the default ones
 * of the co-processor a dual band scan takes 10 seconds, and wapi waits for
 * 5.  In the passive ones, wait for a beacon: there is one every 102.4 ms.
 */

#define SCAN_ACTIVE_MS         50
#define SCAN_PASSIVE_MS        110
#define SCAN_HOME_MS           30
#define LEAVE_TIMEOUT_MS       1000
#define CONNECT_TIMEOUT_MS     (CONFIG_WL_ESP_HOSTED_CONNECT_TIMEOUT * 1000)

/* Pause before joining again a network that was lost */

#define REJOIN_DELAY_MS        2000

/* Size of the description of a network in the list given to the user, with
 * the longest SSID, and largest size of the same in a response.
 */

#define IW_EVENT_SIZE(field) \
  (offsetof(struct iw_event, u) + sizeof(((FAR union iwreq_data *)0)->field))

#define SCAN_RECORD_SIZE \
  (IW_EVENT_SIZE(ap_addr) + IW_EVENT_SIZE(essid) + SSID_MAX + \
   IW_EVENT_SIZE(qual) + IW_EVENT_SIZE(mode) + IW_EVENT_SIZE(data) + \
   IW_EVENT_SIZE(freq))

#define RPC_RECORD_SIZE        128

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
/* Limit a legacy reply to the tested count. This is a host policy,
 * not a firmware limit on the number of visible access points.
 */

#  define C6_SCAN_LIMIT 8
#endif

#define SCAN_MAX_RECORDS \
  ((CONFIG_WL_ESP_HOSTED_RPC_BUFSIZE - 64) / RPC_RECORD_SIZE)

/****************************************************************************
 * Private Types
 ****************************************************************************/

enum esph_link_e
{
  LINK_STOPPED = 0,            /* The co-processor has to be initialized */
  LINK_IDLE,
  LINK_JOINING,
  LINK_UP,
  LINK_LEAVING
};

enum esph_scan_e
{
  SCAN_IDLE = 0,
  SCAN_RUNNING,
  SCAN_DONE,                   /* The list is in the co-processor */
  SCAN_FAILED,
  SCAN_READY                   /* The list is in scan_buf */
};

struct esph_netdev_s
{
  struct netdev_lowerhalf_s dev; /* Must be first */

  FAR struct esph_dev_s *core;
  mutex_t        lock;         /* Serializes the wireless operations */

  /* Data path */

  spinlock_t     qlock;
  netpkt_queue_t rxq;
  netpkt_queue_t txq;
  volatile uint8_t txcount;
  bool           up;           /* There is who takes the packets of rxq */

  /* Link */

  volatile uint8_t link;       /* enum esph_link_e */
  volatile bool  wanted;       /* Join again if the network is lost */
  volatile uint16_t reason;    /* Of the last disconnection */
  sem_t          linksem;      /* Posted when a join or a leave ends */
  struct work_s  carrierwork;
  struct work_s  joinwork;

  /* Station configuration */

  uint8_t        ssid[SSID_MAX];
  uint8_t        ssid_len;
  uint8_t        passphrase[PASSPHRASE_MAX];
  uint8_t        passphrase_len;
  uint8_t        bssid[MAC_LEN];
  bool           bssid_set;
  uint8_t        authmode;
  bool           powersave;

  /* Scan.  The results are a sequence of struct iw_event. */

  volatile uint8_t scan;       /* enum esph_scan_e */
  clock_t        scan_start;
  uint8_t        scan_ssid[SSID_MAX];
  uint8_t        scan_ssid_len;
  FAR uint8_t   *scan_buf;
  size_t         scan_len;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int esph_ifup(FAR struct netdev_lowerhalf_s *dev);
static int esph_ifdown(FAR struct netdev_lowerhalf_s *dev);
static int esph_transmit(FAR struct netdev_lowerhalf_s *dev,
                         FAR netpkt_t *pkt);
static FAR netpkt_t *esph_receive(FAR struct netdev_lowerhalf_s *dev);
static int esph_ioctl(FAR struct netdev_lowerhalf_s *dev, int cmd,
                      unsigned long arg);

static int esph_connect(FAR struct netdev_lowerhalf_s *dev);
static int esph_disconnect(FAR struct netdev_lowerhalf_s *dev);
static int esph_essid(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set);
static int esph_bssid(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set);
static int esph_passwd(FAR struct netdev_lowerhalf_s *dev,
                       FAR struct iwreq *iwr, bool set);
static int esph_mode(FAR struct netdev_lowerhalf_s *dev,
                     FAR struct iwreq *iwr, bool set);
static int esph_auth(FAR struct netdev_lowerhalf_s *dev,
                     FAR struct iwreq *iwr, bool set);
static int esph_freq(FAR struct netdev_lowerhalf_s *dev,
                     FAR struct iwreq *iwr, bool set);
static int esph_sensitivity(FAR struct netdev_lowerhalf_s *dev,
                            FAR struct iwreq *iwr, bool set);
static int esph_scan(FAR struct netdev_lowerhalf_s *dev,
                     FAR struct iwreq *iwr, bool set);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct netdev_ops_s g_esph_netdev_ops =
{
  .ifup        = esph_ifup,
  .ifdown      = esph_ifdown,
  .transmit    = esph_transmit,
  .receive     = esph_receive,
  .ioctl       = esph_ioctl,
};

static const struct wireless_ops_s g_esph_wireless_ops =
{
  .connect     = esph_connect,
  .disconnect  = esph_disconnect,
  .essid       = esph_essid,
  .bssid       = esph_bssid,
  .passwd      = esph_passwd,
  .mode        = esph_mode,
  .auth        = esph_auth,
  .freq        = esph_freq,
  .sensitivity = esph_sensitivity,
  .scan        = esph_scan,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_wifi_start
 *
 * Description:
 *   Initialize the Wi-Fi of the co-processor, as a station.
 *
 ****************************************************************************/

static int esph_wifi_start(FAR struct esph_netdev_s *priv)
{
  FAR esph_init_config_t *cfg;
  uint32_t boots = priv->core->stats.boots;
  esph_rpc_t msg;
  int ret;

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (priv->core->profile == ESPH_PROBING)
    {
      uint8_t mac[MAC_LEN];

      ret = esph_c6_start(priv->core, mac);
      if (ret < 0)
        {
          return ret;
        }

      /* Not fatal: the interface works with the default power save */

      memset(&msg, 0, sizeof(msg));
      msg.which_payload = ESPH_RPC_REQ_WIFI_SET_PS_TAG;
      msg.payload.req_wifi_set_ps.type = priv->powersave ?
                                         WIFI_PS_MIN_MODEM : WIFI_PS_NONE;
      if (esph_rpc_call(priv->core, &msg) < 0)
        {
          wlwarn("WARNING: failed to set the power save\n");
        }

      if (priv->core->profile != ESPH_LEGACY ||
          priv->core->stats.boots != boots)
        {
          return -ECONNRESET;
        }

      priv->link = LINK_IDLE;
      return OK;
    }
  else if (priv->core->profile != ESPH_NATIVE)
    {
      return priv->core->profile == ESPH_REJECTED ? -EPROTONOSUPPORT :
                                                    -ECONNRESET;
    }
#endif

  /* The Espressif firmware uses these values instead of the ones it was
   * built with.
   */

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_WIFI_INIT_TAG;
  msg.payload.req_wifi_init.has_cfg = true;

  cfg = &msg.payload.req_wifi_init.cfg;
  cfg->static_rx_buf_num      = 10;
  cfg->dynamic_rx_buf_num     = 32;
  cfg->tx_buf_type            = 1;
  cfg->dynamic_tx_buf_num     = 32;
  cfg->ampdu_rx_enable        = 1;
  cfg->ampdu_tx_enable        = 1;
  cfg->nvs_enable             = 1;
  cfg->rx_ba_win              = 6;
  cfg->beacon_max_len         = 752;
  cfg->mgmt_sbuf_num          = 32;
  cfg->feature_caps           = 1;
  cfg->sta_disconnected_pm    = true;
  cfg->espnow_max_encrypt_num = 7;
  cfg->magic                  = WIFI_INIT_MAGIC;
  cfg->rx_mgmt_buf_num        = 5;
  cfg->tx_hetb_queue_num      = 3;

  ret = esph_rpc_call(priv->core, &msg);
  if (ret < 0)
    {
      return ret;
    }

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_SET_WIFI_MODE_TAG;
  msg.payload.req_set_wifi_mode.mode = WIFI_MODE_STA;
  ret = esph_rpc_call(priv->core, &msg);
  if (ret < 0)
    {
      return ret;
    }

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_WIFI_START_TAG;
  ret = esph_rpc_call(priv->core, &msg);
  if (ret < 0)
    {
      return ret;
    }

  /* The power save of a co-processor may start enabled */

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_WIFI_SET_PS_TAG;
  msg.payload.req_wifi_set_ps.type = priv->powersave ? WIFI_PS_MIN_MODEM :
                                                       WIFI_PS_NONE;
  ret = esph_rpc_call(priv->core, &msg);
  if (ret < 0)
    {
      return ret;
    }

  /* It may have restarted again after the last command */

  if (priv->core->stats.boots != boots)
    {
      return -ECONNRESET;
    }

  priv->link = LINK_IDLE;
  return OK;
}

/****************************************************************************
 * Name: esph_get_mac
 *
 * Description:
 *   Read the MAC address of the station.
 *
 ****************************************************************************/

static int esph_get_mac(FAR struct esph_dev_s *core, FAR uint8_t *mac)
{
  FAR esph_resp_mac_t *resp;
  esph_rpc_t msg;
  int ret;

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_IFACE_MAC_ADDR_SET_GET_TAG;
  msg.payload.req_iface_mac_addr_set_get.type = WIFI_IF_STA;

  ret = esph_rpc_call(core, &msg);
  if (ret < 0)
    {
      return ret;
    }

  resp = &msg.payload.resp_iface_mac_addr_set_get;
  if (resp->mac.size != MAC_LEN)
    {
      return -EPROTO;
    }

  memcpy(mac, resp->mac.bytes, MAC_LEN);
  return OK;
}

/****************************************************************************
 * Name: esph_ap_info
 *
 * Description:
 *   Read the description of the access point the station is connected to.
 *
 ****************************************************************************/

static int esph_ap_info(FAR struct esph_netdev_s *priv,
                        FAR esph_ap_record_t *ap)
{
  esph_rpc_t msg;
  int ret;

  if (priv->link != LINK_UP)
    {
      return -ENOTCONN;
    }

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_WIFI_STA_GET_AP_INFO_TAG;
  ret = esph_rpc_call(priv->core, &msg);
  if (ret < 0)
    {
      return ret;
    }

  if (!msg.payload.resp_wifi_sta_get_ap_info.has_ap_record)
    {
      return -ENOTCONN;
    }

  *ap = msg.payload.resp_wifi_sta_get_ap_info.ap_record;
  return OK;
}

/****************************************************************************
 * Name: esph_carrier_worker
 *
 * Description:
 *   Tell the network about the state of the link.
 *
 ****************************************************************************/

static void esph_carrier_worker(FAR void *arg)
{
  FAR struct esph_netdev_s *priv = arg;

  if (priv->link == LINK_UP)
    {
      netdev_lower_carrier_on(&priv->dev);
    }
  else
    {
      netdev_lower_carrier_off(&priv->dev);
    }
}

/****************************************************************************
 * Name: esph_set_link
 *
 * Description:
 *   Change the state of the link and tell who depends on it.
 *
 ****************************************************************************/

static void esph_set_link(FAR struct esph_netdev_s *priv, uint8_t link)
{
  uint8_t old = priv->link;

  priv->link = link;
  if ((old == LINK_UP) != (link == LINK_UP))
    {
      work_queue(LPWORK, &priv->carrierwork, esph_carrier_worker, priv, 0);
    }
}

/****************************************************************************
 * Name: esph_move_link
 *
 * Description:
 *   Change the state of the link, unless an event changed it first.
 *
 * Returned Value:
 *   False if the link was not in the state from.
 *
 ****************************************************************************/

static bool esph_move_link(FAR struct esph_netdev_s *priv, uint8_t from,
                           uint8_t to)
{
  irqstate_t flags;
  bool moved;

  flags = spin_lock_irqsave(&priv->qlock);
  moved = priv->link == from;
  if (moved)
    {
      priv->link = to;
    }

  spin_unlock_irqrestore(&priv->qlock, flags);
  return moved;
}

/****************************************************************************
 * Name: esph_wait_link
 *
 * Description:
 *   Wait until the link is not in the given state.
 *
 ****************************************************************************/

static int esph_wait_link(FAR struct esph_netdev_s *priv, uint8_t link,
                          unsigned int timeout_ms)
{
  clock_t start = clock_systime_ticks();
  clock_t limit = MSEC2TICK(timeout_ms);
  clock_t elapsed;

  while (priv->link == link)
    {
      elapsed = clock_systime_ticks() - start;
      if (elapsed >= limit)
        {
          return -ETIMEDOUT;
        }

      nxsem_tickwait_uninterruptible(&priv->linksem, limit - elapsed);
    }

  return OK;
}

/****************************************************************************
 * Name: esph_leave
 *
 * Description:
 *   Leave the network.  The event of the disconnection is taken here, or it
 *   would look like the failure of the next join.
 *
 * Assumptions:
 *   priv->lock is held.
 *
 ****************************************************************************/

static int esph_leave(FAR struct esph_netdev_s *priv)
{
  esph_rpc_t msg;
  int ret;

  if (priv->link != LINK_UP && priv->link != LINK_JOINING)
    {
      return OK;
    }

  esph_set_link(priv, LINK_LEAVING);

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_WIFI_DISCONNECT_TAG;
  ret = esph_rpc_call(priv->core, &msg);
  if (ret >= 0)
    {
      esph_wait_link(priv, LINK_LEAVING, LEAVE_TIMEOUT_MS);
    }

  esph_move_link(priv, LINK_LEAVING, LINK_IDLE);
  return ret;
}

/****************************************************************************
 * Name: esph_join
 *
 * Description:
 *   Start joining the configured network.  The result comes as an event.
 *
 * Assumptions:
 *   priv->lock is held.
 *
 ****************************************************************************/

static int esph_join(FAR struct esph_netdev_s *priv)
{
  FAR esph_sta_config_t *sta;
  esph_rpc_t msg;
  int ret;

  if (priv->link == LINK_STOPPED)
    {
      ret = esph_wifi_start(priv);
      if (ret < 0)
        {
          return ret;
        }
    }

  esph_leave(priv);

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_WIFI_SET_CONFIG_TAG;
  msg.payload.req_wifi_set_config.iface       = WIFI_IF_STA;
  msg.payload.req_wifi_set_config.has_cfg     = true;
  msg.payload.req_wifi_set_config.cfg.which_u = ESPH_WIFI_CONFIG_STA_TAG;

  sta = &msg.payload.req_wifi_set_config.cfg.u.sta;
  sta->ssid.size = priv->ssid_len;
  memcpy(sta->ssid.bytes, priv->ssid, priv->ssid_len);

  if (priv->bssid_set)
    {
      sta->bssid_set  = true;
      sta->bssid.size = MAC_LEN;
      memcpy(sta->bssid.bytes, priv->bssid, MAC_LEN);
    }

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (priv->core->profile == ESPH_LEGACY)
    {
      if (priv->authmode != WIFI_AUTH_WPA2_PSK ||
          priv->passphrase_len < 8 || priv->passphrase_len > 63)
        {
          return -EOPNOTSUPP;
        }

      sta->threshold.rssi = -127;
      sta->has_pmf_cfg = true;
      sta->pmf_cfg.capable = true;
    }
#endif

  /* Do not accept a network weaker than the one asked for */

  sta->has_threshold      = true;
  sta->threshold.authmode = priv->authmode;

  if (priv->authmode != WIFI_AUTH_OPEN)
    {
      sta->password.size = priv->passphrase_len;
      memcpy(sta->password.bytes, priv->passphrase, priv->passphrase_len);
    }

  if (priv->authmode == WIFI_AUTH_WPA3_PSK)
    {
      sta->has_pmf_cfg     = true;
      sta->pmf_cfg.capable = true;
      sta->sae_pwe_h2e     = WIFI_SAE_PWE_BOTH;
    }

  ret = esph_rpc_call(priv->core, &msg);
  memset(&msg, 0, sizeof(msg));
  if (ret < 0)
    {
      return ret;
    }

  /* The result may come before the response to the command */

  if (!esph_move_link(priv, LINK_IDLE, LINK_JOINING))
    {
      return -ECONNRESET;
    }

  msg.which_payload = ESPH_RPC_REQ_WIFI_CONNECT_TAG;
  ret = esph_rpc_call(priv->core, &msg);
  if (ret < 0)
    {
      esph_move_link(priv, LINK_JOINING, LINK_IDLE);
    }

  return ret;
}

/****************************************************************************
 * Name: esph_join_worker
 *
 * Description:
 *   Initialize a co-processor that restarted and join again the network that
 *   was lost.  It does not wait for the result: if there is none, or if it
 *   is bad, the worker runs again.
 *
 ****************************************************************************/

static void esph_join_worker(FAR void *arg)
{
  FAR struct esph_netdev_s *priv = arg;
  int ret = OK;

  /* The user is changing something: look again later */

  if (nxmutex_trylock(&priv->lock) < 0)
    {
      work_queue(LPWORK, &priv->joinwork, esph_join_worker, priv,
                 MSEC2TICK(REJOIN_DELAY_MS));
      return;
    }

  if (priv->link == LINK_STOPPED)
    {
      ret = esph_wifi_start(priv);
    }

  if (ret >= 0 && priv->wanted && priv->link != LINK_UP)
    {
      /* Schedule the next attempt first: the event of a failure, which may
       * come before esph_join() returns, replaces it by a sooner one.
       */

      work_queue(LPWORK, &priv->joinwork, esph_join_worker, priv,
                 MSEC2TICK(CONNECT_TIMEOUT_MS));
      ret = esph_join(priv);
    }

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (priv->core->profile == ESPH_REJECTED)
    {
      /* This will not change without a restart of the host */

      work_cancel(LPWORK, &priv->joinwork);
      ret = OK;
    }
#endif

  if (ret < 0)
    {
      work_queue(LPWORK, &priv->joinwork, esph_join_worker, priv,
                 MSEC2TICK(REJOIN_DELAY_MS));
    }

  nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Name: esph_ifup
 *
 * Description:
 *   Bring up the interface.  The carrier follows the state of the link.
 *
 ****************************************************************************/

static int esph_ifup(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;

  priv->up = true;

  if (priv->link == LINK_UP)
    {
      netdev_lower_carrier_on(dev);
    }
  else
    {
      netdev_lower_carrier_off(dev);
    }

  return OK;
}

/****************************************************************************
 * Name: esph_ifdown
 *
 * Description:
 *   Leave the network and drop the packets.
 *
 ****************************************************************************/

static int esph_ifdown(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  irqstate_t flags;

  esph_disconnect(dev);

  flags = spin_lock_irqsave(&priv->qlock);
  priv->up = false;
  netpkt_free_queue(&priv->rxq);
  netpkt_free_queue(&priv->txq);
  priv->txcount = 0;
  spin_unlock_irqrestore(&priv->qlock, flags);
  return OK;
}

/****************************************************************************
 * Name: esph_transmit
 *
 * Description:
 *   Queue a packet for the transport thread.
 *
 ****************************************************************************/

static int esph_transmit(FAR struct netdev_lowerhalf_s *dev,
                         FAR netpkt_t *pkt)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  irqstate_t flags;
  int ret;

  if (priv->link != LINK_UP)
    {
      return -ENETDOWN;
    }

  flags = spin_lock_irqsave(&priv->qlock);
  if (priv->txcount >= TXQ_MAX)
    {
      ret = -EBUSY;
    }
  else
    {
      netpkt_add_queue(pkt, &priv->txq);
      priv->txcount++;
      ret = OK;
    }

  spin_unlock_irqrestore(&priv->qlock, flags);

  if (ret < 0)
    {
      /* With -EBUSY the packet waits for netdev_lower_txdone(), which comes
       * because the queue is not empty.
       */

      if (ret == -EBUSY)
        {
          priv->core->stats.txbusy++;
        }

      return ret;
    }

  esph_transport_kick(priv->core);
  return OK;
}

/****************************************************************************
 * Name: esph_receive
 *
 * Description:
 *   Take a received packet.
 *
 ****************************************************************************/

static FAR netpkt_t *esph_receive(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  FAR netpkt_t *pkt;
  irqstate_t flags;

  flags = spin_lock_irqsave(&priv->qlock);
  pkt = netpkt_remove_queue(&priv->rxq);
  spin_unlock_irqrestore(&priv->qlock, flags);

  return pkt;
}

/****************************************************************************
 * Name: esph_ioctl
 *
 * Description:
 *   Commands that are not in the wireless operations: the power save.
 *
 ****************************************************************************/

static int esph_ioctl(FAR struct netdev_lowerhalf_s *dev, int cmd,
                      unsigned long arg)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  FAR struct iwreq *iwr = (FAR struct iwreq *)((uintptr_t)arg);
  esph_rpc_t msg;
  int ret = OK;

  switch (cmd)
    {
      case SIOCSIWPWSAVE:
        nxmutex_lock(&priv->lock);
        priv->powersave = iwr->u.power.flags != 0;

        /* Without Wi-Fi it is set at the next start */

        if (priv->link != LINK_STOPPED)
          {
            memset(&msg, 0, sizeof(msg));
            msg.which_payload = ESPH_RPC_REQ_WIFI_SET_PS_TAG;
            msg.payload.req_wifi_set_ps.type =
              priv->powersave ? WIFI_PS_MIN_MODEM : WIFI_PS_NONE;
            ret = esph_rpc_call(priv->core, &msg);
          }

        nxmutex_unlock(&priv->lock);
        return ret;

      case SIOCGIWPWSAVE:
        memset(&msg, 0, sizeof(msg));
        msg.which_payload = ESPH_RPC_REQ_WIFI_GET_PS_TAG;
        ret = esph_rpc_call(priv->core, &msg);
        if (ret >= 0)
          {
            iwr->u.power.flags =
              msg.payload.resp_wifi_get_ps.type != WIFI_PS_NONE;
          }

        return ret;

      default:
        return -ENOTTY;
    }
}

/****************************************************************************
 * Name: esph_connect
 *
 * Description:
 *   Join the configured network and wait for the result.
 *
 ****************************************************************************/

static int esph_connect(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  int ret;

  nxmutex_lock(&priv->lock);

  priv->wanted = false;
  if (priv->ssid_len == 0 && !priv->bssid_set)
    {
      ret = -EINVAL;
      goto out;
    }

  ret = esph_join(priv);
  if (ret < 0)
    {
      goto out;
    }

  ret = esph_wait_link(priv, LINK_JOINING, CONNECT_TIMEOUT_MS);
  if (ret < 0)
    {
      esph_leave(priv);
    }
  else if (priv->link == LINK_UP)
    {
      priv->wanted = true;
    }
  else if (priv->link == LINK_STOPPED)
    {
      ret = -ECONNRESET;
    }
  else
    {
      wlerr("ERROR: failed to join the network, reason %u\n", priv->reason);
      ret = -ECONNREFUSED;
    }

out:
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: esph_disconnect
 *
 * Description:
 *   Leave the network, for good.
 *
 ****************************************************************************/

static int esph_disconnect(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  int ret;

  nxmutex_lock(&priv->lock);
  priv->wanted = false;
  ret = esph_leave(priv);
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: esph_essid
 *
 * Description:
 *   Set or get the name of the network.
 *
 ****************************************************************************/

static int esph_essid(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  FAR struct iw_point *essid = &iwr->u.essid;
  int ret = OK;

  if (essid->pointer == NULL)
    {
      return -EINVAL;
    }

  nxmutex_lock(&priv->lock);

  if (set)
    {
      if (essid->length > SSID_MAX)
        {
          ret = -EINVAL;
        }
      else
        {
          /* The access point chosen before belongs to the old network */

          memcpy(priv->ssid, essid->pointer, essid->length);
          priv->ssid_len  = essid->length;
          priv->bssid_set = false;
        }
    }
  else if (essid->length < priv->ssid_len)
    {
      ret = -E2BIG;
    }
  else
    {
      memcpy(essid->pointer, priv->ssid, priv->ssid_len);
      essid->length = priv->ssid_len;
      essid->flags  = priv->link == LINK_UP ? IW_ESSID_ON : IW_ESSID_OFF;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: esph_bssid
 *
 * Description:
 *   Choose an access point, or get the current one.
 *
 ****************************************************************************/

static int esph_bssid(FAR struct netdev_lowerhalf_s *dev,
                      FAR struct iwreq *iwr, bool set)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  esph_ap_record_t ap;

  if (set)
    {
      nxmutex_lock(&priv->lock);
      memcpy(priv->bssid, iwr->u.ap_addr.sa_data, MAC_LEN);
      priv->bssid_set = true;
      nxmutex_unlock(&priv->lock);
      return OK;
    }

  iwr->u.ap_addr.sa_family = ARPHRD_ETHER;
  if (esph_ap_info(priv, &ap) >= 0 && ap.bssid.size == MAC_LEN)
    {
      memcpy(iwr->u.ap_addr.sa_data, ap.bssid.bytes, MAC_LEN);
    }
  else
    {
      memset(iwr->u.ap_addr.sa_data, 0, MAC_LEN);
    }

  return OK;
}

/****************************************************************************
 * Name: esph_passwd
 *
 * Description:
 *   Set or get the passphrase.
 *
 ****************************************************************************/

static int esph_passwd(FAR struct netdev_lowerhalf_s *dev,
                       FAR struct iwreq *iwr, bool set)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  FAR struct iw_encode_ext *ext = iwr->u.encoding.pointer;
  int ret = OK;

  if (ext == NULL)
    {
      return -EINVAL;
    }

  nxmutex_lock(&priv->lock);

  if (set)
    {
      if (ext->alg == IW_ENCODE_ALG_NONE || ext->key_len == 0)
        {
          priv->passphrase_len = 0;
          priv->authmode       = WIFI_AUTH_OPEN;
        }
      else if (ext->alg == IW_ENCODE_ALG_WEP)
        {
          ret = -EOPNOTSUPP;
        }
      else if (ext->key_len > PASSPHRASE_MAX)
        {
          ret = -EINVAL;
        }
      else
        {
          memcpy(priv->passphrase, ext->key, ext->key_len);
          priv->passphrase_len = ext->key_len;
          if (priv->authmode == WIFI_AUTH_OPEN)
            {
              priv->authmode = WIFI_AUTH_WPA2_PSK;
            }
        }
    }
  else if (iwr->u.encoding.length < sizeof(*ext) + priv->passphrase_len)
    {
      ret = -E2BIG;
    }
  else
    {
      ext->alg     = priv->passphrase_len > 0 ? IW_ENCODE_ALG_CCMP :
                                                IW_ENCODE_ALG_NONE;
      ext->key_len = priv->passphrase_len;
      memcpy(ext->key, priv->passphrase, priv->passphrase_len);
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: esph_mode
 *
 * Description:
 *   Set or get the operation mode.
 *
 ****************************************************************************/

static int esph_mode(FAR struct netdev_lowerhalf_s *dev,
                     FAR struct iwreq *iwr, bool set)
{
  if (set)
    {
      return iwr->u.mode == IW_MODE_INFRA ? OK : -EOPNOTSUPP;
    }

  iwr->u.mode = IW_MODE_INFRA;
  return OK;
}

/****************************************************************************
 * Name: esph_auth
 *
 * Description:
 *   Set or get the security of the network.
 *
 ****************************************************************************/

static int esph_auth(FAR struct netdev_lowerhalf_s *dev,
                     FAR struct iwreq *iwr, bool set)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  FAR struct iw_param *param = &iwr->u.param;
  int index = param->flags & IW_AUTH_INDEX;

  if (set)
    {
      /* The co-processor chooses the ciphers */

      if (index != IW_AUTH_WPA_VERSION)
        {
          return OK;
        }

      switch (param->value)
        {
          case IW_AUTH_WPA_VERSION_DISABLED:
            priv->authmode = WIFI_AUTH_OPEN;
            return OK;

          case IW_AUTH_WPA_VERSION_WPA:
            priv->authmode = WIFI_AUTH_WPA_PSK;
            return OK;

          case IW_AUTH_WPA_VERSION_WPA2:
            priv->authmode = WIFI_AUTH_WPA2_PSK;
            return OK;

          case IW_AUTH_WPA_VERSION_WPA3:
            priv->authmode = WIFI_AUTH_WPA3_PSK;
            return OK;

          default:
            return -EINVAL;
        }
    }

  switch (index)
    {
      case IW_AUTH_WPA_VERSION:
        param->value =
          priv->authmode == WIFI_AUTH_OPEN ? IW_AUTH_WPA_VERSION_DISABLED :
          priv->authmode == WIFI_AUTH_WPA_PSK ? IW_AUTH_WPA_VERSION_WPA :
          priv->authmode == WIFI_AUTH_WPA2_PSK ? IW_AUTH_WPA_VERSION_WPA2 :
                                                 IW_AUTH_WPA_VERSION_WPA3;
        return OK;

      case IW_AUTH_CIPHER_PAIRWISE:
      case IW_AUTH_CIPHER_GROUP:
        param->value = priv->authmode == WIFI_AUTH_OPEN ?
                       IW_AUTH_CIPHER_NONE : IW_AUTH_CIPHER_CCMP;
        return OK;

      default:
        return -EOPNOTSUPP;
    }
}

/****************************************************************************
 * Name: esph_freq
 *
 * Description:
 *   Get the frequency of the network, in MHz.  The access point chooses it.
 *
 ****************************************************************************/

static int esph_freq(FAR struct netdev_lowerhalf_s *dev,
                     FAR struct iwreq *iwr, bool set)
{
  esph_ap_record_t ap;
  int ret;

  if (set)
    {
      return -EOPNOTSUPP;
    }

  ret = esph_ap_info((FAR struct esph_netdev_s *)dev, &ap);
  if (ret < 0)
    {
      return ret;
    }

  iwr->u.freq.m     = ap.primary == 14 ? 2484 : 2407 + 5 * ap.primary;
  iwr->u.freq.e     = 0;
  iwr->u.freq.i     = 0;
  iwr->u.freq.flags = IW_FREQ_FIXED;
  return OK;
}

/****************************************************************************
 * Name: esph_sensitivity
 *
 * Description:
 *   Get the signal strength of the access point, as the other drivers do.
 *
 ****************************************************************************/

static int esph_sensitivity(FAR struct netdev_lowerhalf_s *dev,
                            FAR struct iwreq *iwr, bool set)
{
  esph_ap_record_t ap;
  int ret;

  if (set)
    {
      return -EOPNOTSUPP;
    }

  ret = esph_ap_info((FAR struct esph_netdev_s *)dev, &ap);
  if (ret < 0)
    {
      return ret;
    }

  iwr->u.sens.value = -ap.rssi;
  return OK;
}

/****************************************************************************
 * Name: esph_scan_event
 *
 * Description:
 *   Add an event to the scan results.
 *
 ****************************************************************************/

static FAR struct iw_event *esph_scan_event(FAR struct esph_netdev_s *priv,
                                            uint16_t cmd, size_t len)
{
  FAR struct iw_event *iwe;

  iwe = (FAR struct iw_event *)(priv->scan_buf + priv->scan_len);
  memset(iwe, 0, len);
  iwe->cmd = cmd;
  iwe->len = len;
  priv->scan_len += len;
  return iwe;
}

/****************************************************************************
 * Name: esph_scan_record
 *
 * Description:
 *   Add a network to the scan results.
 *
 ****************************************************************************/

static void esph_scan_record(FAR struct esph_netdev_s *priv,
                             FAR const esph_ap_record_t *ap)
{
  FAR struct iw_event *iwe;
  size_t ssid_len;

  ssid_len = strnlen((FAR const char *)ap->ssid.bytes,
                     MIN(ap->ssid.size, SSID_MAX));

  if (ap->bssid.size != MAC_LEN ||
      (priv->scan_ssid_len > 0 &&
       (priv->scan_ssid_len != ssid_len ||
        memcmp(priv->scan_ssid, ap->ssid.bytes, ssid_len) != 0)))
    {
      return;
    }

  iwe = esph_scan_event(priv, SIOCGIWAP, IW_EVENT_SIZE(ap_addr));
  iwe->u.ap_addr.sa_family = ARPHRD_ETHER;
  memcpy(iwe->u.ap_addr.sa_data, ap->bssid.bytes, MAC_LEN);

  /* The pointer is the offset of the data that follows */

  iwe = esph_scan_event(priv, SIOCGIWESSID,
                        IW_EVENT_SIZE(essid) + ((ssid_len + 3) & ~3));
  iwe->u.essid.length  = ssid_len;
  iwe->u.essid.pointer = (FAR void *)sizeof(iwe->u.essid);
  memcpy(&iwe->u.essid + 1, ap->ssid.bytes, ssid_len);

  iwe = esph_scan_event(priv, IWEVQUAL, IW_EVENT_SIZE(qual));
  iwe->u.qual.level   = (uint8_t)ap->rssi;
  iwe->u.qual.updated = IW_QUAL_DBM | IW_QUAL_ALL_UPDATED;

  iwe = esph_scan_event(priv, SIOCGIWMODE, IW_EVENT_SIZE(mode));
  iwe->u.mode = IW_MODE_MASTER;

  iwe = esph_scan_event(priv, SIOCGIWENCODE, IW_EVENT_SIZE(data));
  iwe->u.data.flags = ap->authmode == WIFI_AUTH_OPEN ?
                      IW_ENCODE_DISABLED :
                      IW_ENCODE_ENABLED | IW_ENCODE_NOKEY;

  /* An exponent of zero means a channel number */

  iwe = esph_scan_event(priv, SIOCGIWFREQ, IW_EVENT_SIZE(freq));
  iwe->u.freq.m = ap->primary;
}

/****************************************************************************
 * Name: esph_scan_fetch
 *
 * Description:
 *   Read the list of networks from the co-processor.
 *
 * Assumptions:
 *   priv->lock is held.
 *
 ****************************************************************************/

static int esph_scan_fetch(FAR struct esph_netdev_s *priv)
{
  FAR esph_resp_ap_records_t *list;
  esph_rpc_t msg;
  int32_t count;
  pb_size_t i;
  int ret;

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_WIFI_SCAN_GET_AP_NUM_TAG;
  ret = esph_rpc_call(priv->core, &msg);
  if (ret < 0)
    {
      return ret;
    }

  count = MIN(msg.payload.resp_wifi_scan_get_ap_num.number,
              SCAN_MAX_RECORDS);
  priv->scan_len = 0;
  if (count <= 0)
    {
      return OK;
    }

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_WIFI_SCAN_GET_AP_RECORDS_TAG;
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (priv->core->profile == ESPH_LEGACY)
    {
      count = MIN(count, C6_SCAN_LIMIT);
    }
#endif

  msg.payload.req_wifi_scan_get_ap_records.number = count;
  ret = esph_rpc_call(priv->core, &msg);
  if (ret < 0)
    {
      return ret;
    }

  list = &msg.payload.resp_wifi_scan_get_ap_records;
  if (list->ap_records_count > 0)
    {
      priv->scan_buf = kmm_malloc(list->ap_records_count * SCAN_RECORD_SIZE);
      if (priv->scan_buf == NULL)
        {
          ret = -ENOMEM;
        }
      else
        {
          for (i = 0; i < list->ap_records_count; i++)
            {
              esph_scan_record(priv, &list->ap_records[i]);
            }
        }
    }

  esph_rpc_release(&msg);
  return ret;
}

/****************************************************************************
 * Name: esph_scan_begin
 *
 * Description:
 *   Start a scan.
 *
 * Assumptions:
 *   priv->lock is held.
 *
 ****************************************************************************/

static int esph_scan_begin(FAR struct esph_netdev_s *priv,
                           FAR struct iwreq *iwr)
{
  FAR const struct iw_scan_req *req = iwr->u.data.pointer;
  FAR esph_scan_config_t *cfg;
  esph_rpc_t msg;
  int ret;

  if (priv->scan == SCAN_RUNNING &&
      clock_systime_ticks() - priv->scan_start < MSEC2TICK(SCAN_TIMEOUT_MS))
    {
      return -EBUSY;
    }

  if (priv->link == LINK_STOPPED)
    {
      ret = esph_wifi_start(priv);
      if (ret < 0)
        {
          return ret;
        }
    }

  /* The list can be restricted to a network */

  priv->scan_ssid_len = 0;
  if (req != NULL && iwr->u.data.length >= sizeof(*req) &&
      (iwr->u.data.flags & IW_SCAN_THIS_ESSID) != 0 &&
      req->essid_len <= SSID_MAX)
    {
      memcpy(priv->scan_ssid, req->essid, req->essid_len);
      priv->scan_ssid_len = req->essid_len;
    }

  kmm_free(priv->scan_buf);
  priv->scan_buf   = NULL;
  priv->scan_start = clock_systime_ticks();
  priv->scan       = SCAN_RUNNING;

  memset(&msg, 0, sizeof(msg));
  msg.which_payload = ESPH_RPC_REQ_WIFI_SCAN_START_TAG;
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (priv->core->profile == ESPH_LEGACY)
    {
      msg.payload.req_wifi_scan_start.block = true;
      ret = esph_rpc_call(priv->core, &msg);
      priv->scan = ret < 0 ? SCAN_IDLE : SCAN_DONE;
      return ret;
    }
#endif

  msg.payload.req_wifi_scan_start.has_config = true;
  msg.payload.req_wifi_scan_start.config_set = 1;

  cfg = &msg.payload.req_wifi_scan_start.config;
  cfg->has_scan_time        = true;
  cfg->scan_time.has_active = true;
  cfg->scan_time.active.max = SCAN_ACTIVE_MS;
  cfg->scan_time.passive    = SCAN_PASSIVE_MS;
  cfg->home_chan_dwell_time = SCAN_HOME_MS;

  ret = esph_rpc_call(priv->core, &msg);
  if (ret < 0)
    {
      priv->scan = SCAN_IDLE;
    }

  return ret;
}

/****************************************************************************
 * Name: esph_scan_results
 *
 * Description:
 *   Give the scan results to the user, once.
 *
 * Assumptions:
 *   priv->lock is held.
 *
 ****************************************************************************/

static int esph_scan_results(FAR struct esph_netdev_s *priv,
                             FAR struct iwreq *iwr)
{
  int ret;

  switch (priv->scan)
    {
      case SCAN_RUNNING:
        if (clock_systime_ticks() - priv->scan_start <
            MSEC2TICK(SCAN_TIMEOUT_MS))
          {
            return -EAGAIN;
          }

        priv->scan = SCAN_IDLE;
        return -ETIMEDOUT;

      case SCAN_DONE:
        ret = esph_scan_fetch(priv);
        if (ret < 0)
          {
            priv->scan = SCAN_IDLE;
            return ret;
          }

        priv->scan = SCAN_READY;
        break;

      case SCAN_READY:
        break;

      case SCAN_FAILED:
        priv->scan = SCAN_IDLE;
        return -EIO;

      default:
        return -EINVAL;
    }

  /* Tell the size of the buffer needed */

  if (iwr->u.data.pointer == NULL || iwr->u.data.length < priv->scan_len)
    {
      iwr->u.data.length = priv->scan_len;
      return -E2BIG;
    }

  if (priv->scan_len > 0)
    {
      memcpy(iwr->u.data.pointer, priv->scan_buf, priv->scan_len);
    }

  iwr->u.data.length = priv->scan_len;
  kmm_free(priv->scan_buf);
  priv->scan_buf = NULL;
  priv->scan_len = 0;
  priv->scan     = SCAN_IDLE;
  return OK;
}

/****************************************************************************
 * Name: esph_scan
 *
 * Description:
 *   Start a scan or get its results.
 *
 ****************************************************************************/

static int esph_scan(FAR struct netdev_lowerhalf_s *dev,
                     FAR struct iwreq *iwr, bool set)
{
  FAR struct esph_netdev_s *priv = (FAR struct esph_netdev_s *)dev;
  int ret;

  nxmutex_lock(&priv->lock);
  ret = set ? esph_scan_begin(priv, iwr) : esph_scan_results(priv, iwr);
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: esph_netdev_rx
 *
 * Description:
 *   Give a received Ethernet frame to the network.
 *
 ****************************************************************************/

void esph_netdev_rx(FAR struct esph_dev_s *dev, FAR const uint8_t *frame,
                    size_t len)
{
  FAR struct esph_netdev_s *priv = dev->netdev;
  FAR netpkt_t *pkt;
  irqstate_t flags;
  int ret;

  if (priv == NULL || len < ETH_HDRLEN ||
      len > NETDEV_PKTSIZE(&priv->dev.netdev))
    {
      dev->stats.rxdrop++;
      return;
    }

  /* With the interface down nobody would take the packets, and they would
   * keep all the buffers of the network.
   */

  if (!priv->up)
    {
      dev->stats.rxdrop++;
      return;
    }

  pkt = netpkt_alloc(&priv->dev, NETPKT_RX);
  if (pkt == NULL)
    {
      dev->stats.rxnobuf++;
      return;
    }

  ret = netpkt_copyin(&priv->dev, pkt, frame, len, 0);
  if (ret >= 0)
    {
      flags = spin_lock_irqsave(&priv->qlock);
      if (priv->up)
        {
          netpkt_add_queue(pkt, &priv->rxq);
        }
      else
        {
          ret = -ENETDOWN;
        }

      spin_unlock_irqrestore(&priv->qlock, flags);
    }

  if (ret < 0)
    {
      dev->stats.rxnobuf++;
      netpkt_free(&priv->dev, pkt, NETPKT_RX);
      return;
    }

  netdev_lower_rxready(&priv->dev);
}

/****************************************************************************
 * Name: esph_netdev_txpending
 *
 * Description:
 *   Tell if there is any Ethernet frame to send.
 *
 ****************************************************************************/

bool esph_netdev_txpending(FAR struct esph_dev_s *dev)
{
  return dev->netdev != NULL && dev->netdev->txcount > 0;
}

/****************************************************************************
 * Name: esph_netdev_txnext
 *
 * Description:
 *   Copy the next Ethernet frame to send.
 *
 ****************************************************************************/

size_t esph_netdev_txnext(FAR struct esph_dev_s *dev, FAR uint8_t *buf)
{
  FAR struct esph_netdev_s *priv = dev->netdev;
  FAR netpkt_t *pkt;
  irqstate_t flags;
  size_t len = 0;

  while (len == 0 && esph_netdev_txpending(dev))
    {
      flags = spin_lock_irqsave(&priv->qlock);
      pkt = netpkt_remove_queue(&priv->txq);
      if (pkt != NULL)
        {
          priv->txcount--;
        }

      spin_unlock_irqrestore(&priv->qlock, flags);

      if (pkt == NULL)
        {
          break;
        }

      len = netpkt_getdatalen(&priv->dev, pkt);
      if (len > ESPH_MAX_PAYLOAD ||
          netpkt_copyout(&priv->dev, buf, pkt, len, 0) < 0)
        {
          len = 0;
        }

      netpkt_free(&priv->dev, pkt, NETPKT_TX);
      netdev_lower_txdone(&priv->dev);
    }

  return len;
}

/****************************************************************************
 * Name: esph_netdev_event
 *
 * Description:
 *   Handle an event of the Wi-Fi.
 *
 ****************************************************************************/

void esph_netdev_event(FAR struct esph_dev_s *dev, FAR const esph_rpc_t *msg)
{
  FAR struct esph_netdev_s *priv = dev->netdev;

  if (priv == NULL)
    {
      return;
    }

  wlinfo("event %d in link state %u\n", msg->which_payload, priv->link);

  switch (msg->which_payload)
    {
      case ESPH_RPC_EVENT_STA_SCAN_DONE_TAG:
        if (priv->scan == SCAN_RUNNING)
          {
            priv->scan =
              msg->payload.event_sta_scan_done.scan_done.status == 0 ?
              SCAN_DONE : SCAN_FAILED;
          }
        break;

      case ESPH_RPC_EVENT_STA_CONNECTED_TAG:
        if (priv->link == LINK_JOINING)
          {
            esph_set_link(priv, LINK_UP);
            nxsem_post(&priv->linksem);
          }
        break;

      case ESPH_RPC_EVENT_STA_DISCONNECTED_TAG:
        priv->reason =
          msg->payload.event_sta_disconnected.sta_disconnected.reason;

        wlinfo("disconnected, reason %u\n", priv->reason);

        if (priv->link == LINK_UP || priv->link == LINK_JOINING ||
            priv->link == LINK_LEAVING)
          {
            esph_set_link(priv, LINK_IDLE);
            nxsem_post(&priv->linksem);
            if (priv->wanted)
              {
                work_queue(LPWORK, &priv->joinwork, esph_join_worker, priv,
                           MSEC2TICK(REJOIN_DELAY_MS));
              }
          }
        break;

      default:
        break;
    }
}

/****************************************************************************
 * Name: esph_netdev_stop
 *
 * Description:
 *   The co-processor does not answer: drop the link.
 *
 ****************************************************************************/

void esph_netdev_stop(FAR struct esph_dev_s *dev)
{
  FAR struct esph_netdev_s *priv = dev->netdev;

  if (priv == NULL)
    {
      return;
    }

  if (priv->scan == SCAN_RUNNING || priv->scan == SCAN_DONE)
    {
      priv->scan = SCAN_FAILED;
    }

  esph_set_link(priv, LINK_STOPPED);
  nxsem_post(&priv->linksem);
}

/****************************************************************************
 * Name: esph_netdev_restart
 *
 * Description:
 *   The co-processor restarted: drop the link and start the Wi-Fi again.
 *
 ****************************************************************************/

void esph_netdev_restart(FAR struct esph_dev_s *dev)
{
  FAR struct esph_netdev_s *priv = dev->netdev;

  if (priv != NULL)
    {
      esph_netdev_stop(dev);
      work_queue(LPWORK, &priv->joinwork, esph_join_worker, priv,
                 MSEC2TICK(ESPH_READY_DELAY_MS));
    }
}

/****************************************************************************
 * Name: esph_netdev_register
 *
 * Description:
 *   Start the Wi-Fi of the co-processor and register the network interface.
 *
 ****************************************************************************/

int esph_netdev_register(FAR struct esph_dev_s *dev)
{
  FAR struct esph_netdev_s *priv;
  int ret;

  priv = kmm_zalloc(sizeof(struct esph_netdev_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->core = dev;
  nxmutex_init(&priv->lock);
  nxsem_init(&priv->linksem, 0, 0);
  spin_lock_init(&priv->qlock);

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (dev->profile == ESPH_PROBING)
    {
      ret = esph_wifi_start(priv);
      if (ret < 0)
        {
          goto errout;
        }

      memcpy(priv->dev.netdev.d_mac.ether.ether_addr_octet,
             dev->legacy_mac, MAC_LEN);
    }
  else
#endif
    {
      ret = esph_get_mac(dev, priv->dev.netdev.d_mac.ether.ether_addr_octet);
      if (ret < 0)
        {
          goto errout;
        }

      ret = esph_wifi_start(priv);
      if (ret < 0)
        {
          goto errout;
        }
    }

  priv->dev.ops      = &g_esph_netdev_ops;
  priv->dev.iw_ops   = &g_esph_wireless_ops;
  priv->dev.rxtype   = NETDEV_RX_THREAD;
  priv->dev.priority = CONFIG_WL_ESP_HOSTED_NET_PRIORITY;

  ret = netdev_lower_register(&priv->dev, NET_LL_IEEE80211);
  if (ret < 0)
    {
      goto errout;
    }

  dev->netdev = priv;
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  if (dev->profile == ESPH_UNSET || dev->profile == ESPH_PROBING)
    {
      /* It restarted before the boot event could find the interface */

      esph_netdev_restart(dev);
    }
#endif

  return OK;

errout:
  wlerr("ERROR: failed to start the network interface: %d\n", ret);
  nxsem_destroy(&priv->linksem);
  nxmutex_destroy(&priv->lock);
  kmm_free(priv);
  return ret;
}
