/****************************************************************************
 * arch/arm/src/gd32w51x/gdwifi/gdwifi_netdev.c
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

/* NuttX half of the GD32W51x Wi-Fi driver: the wlan0 network device, on top
 * of the SDK half (gdwifi_sdk.c).  The interface is driven with the standard
 * commands: ifup, wapi (scan, mode, psk, essid, freq), renew, ifconfig, and
 * dhcpd_start for the access point.
 *
 * The requests to the MAC library run on a kernel thread of the driver
 * (the control work queue), not in the task that issued the ioctl: when the
 * MAC switches between station and access point it is closed and reopened,
 * which deletes its tasks, and a user task may not delete kernel threads.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/wqueue.h>
#include <nuttx/net/netdev_lowerhalf.h>
#include <nuttx/wireless/wireless.h>

#include <net/if_arp.h>

#include "arm_internal.h"
#include "gd32w51x_wlan.h"
#include "gdwifi_sdk.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define GDWIFI_SCAN_TIMEOUT     MSEC2TICK(10000)
#define GDWIFI_CONNECT_TIMEOUT  MSEC2TICK(20000)
#define GDWIFI_SCAN_MAX         48    /* SUPPORT_MAX_AP_NUM of the SDK */

#define GDWIFI_AP_CHANNEL       6     /* Until "wapi freq" sets another */

/* Control work queue: requests to the MAC library */

#define GDWIFI_CTL_PRIO         100
#define GDWIFI_CTL_STACK        4096

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gdwifi_dev_s
{
  struct netdev_lowerhalf_s dev;       /* Must be first */

  netpkt_queue_t   rx_queue;
  spinlock_t       rx_lock;

  sem_t            scan_sem;
  volatile bool    scan_ok;

  sem_t            conn_sem;
  volatile int     conn_result;
  volatile bool    connecting;

  int              mode;               /* IW_MODE_INFRA or IW_MODE_MASTER */
  uint8_t          channel;            /* Of the access point */
  bool             ap;                 /* Access point running */
  char             essid[GDWIFI_SSID_MAX_LEN + 1];
  char             passwd[GDWIFI_PASSWD_MAX_LEN + 1];

  uint8_t          txbuf[CONFIG_NET_ETH_PKTSIZE];
};

/* A request run on the control work queue */

struct gdwifi_ctl_s
{
  struct work_s    work;
  sem_t            done;
  int            (*func)(struct gdwifi_dev_s *priv);
  int              ret;
};

/* Scan results collected for SIOCGIWSCAN */

struct gdwifi_scan_s
{
  struct gdwifi_ap_s ap[GDWIFI_SCAN_MAX];
  int                num;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gdwifi_dev_s g_gdwifi;
static struct kwork_wqueue_s *g_gdwifi_ctlwq;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Interrupts of the Wi-Fi MAC */

static int gdwifi_irq_rx(int irq, void *context, void *arg)
{
  gdwifi_sdk_irq_rx();
  return OK;
}

static int gdwifi_irq_tx(int irq, void *context, void *arg)
{
  gdwifi_sdk_irq_tx();
  return OK;
}

static int gdwifi_irq_common(int irq, void *context, void *arg)
{
  gdwifi_sdk_irq_common();
  return OK;
}

/* Control requests: run func on the control work queue and wait */

static void gdwifi_ctl_worker(void *arg)
{
  struct gdwifi_ctl_s *ctl = arg;

  ctl->ret = ctl->func(&g_gdwifi);
  nxsem_post(&ctl->done);
}

static int gdwifi_ctl_run(int (*func)(struct gdwifi_dev_s *priv))
{
  struct gdwifi_ctl_s ctl;
  int ret;

  memset(&ctl, 0, sizeof(ctl));
  nxsem_init(&ctl.done, 0, 0);
  ctl.func = func;

  ret = work_queue_wq(g_gdwifi_ctlwq, &ctl.work, gdwifi_ctl_worker, &ctl,
                      0);
  if (ret == OK)
    {
      nxsem_wait_uninterruptible(&ctl.done);
      ret = ctl.ret;
    }

  nxsem_destroy(&ctl.done);
  return ret;
}

static int gdwifi_ctl_connect(struct gdwifi_dev_s *priv)
{
  const char *passwd = priv->passwd[0] != '\0' ? priv->passwd : NULL;

  if (priv->mode == IW_MODE_MASTER)
    {
      return gdwifi_sdk_ap_start(priv->essid, passwd, priv->channel);
    }

  return gdwifi_sdk_connect(priv->essid, passwd);
}

static int gdwifi_ctl_disconnect(struct gdwifi_dev_s *priv)
{
  return priv->ap ? gdwifi_sdk_ap_stop() : gdwifi_sdk_disconnect();
}

static int gdwifi_ctl_scan(struct gdwifi_dev_s *priv)
{
  return gdwifi_sdk_scan();
}

/* netdev lowerhalf operations */

static int gdwifi_ifup(struct netdev_lowerhalf_s *dev)
{
  return OK;
}

static int gdwifi_ifdown(struct netdev_lowerhalf_s *dev)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;
  irqstate_t flags;

  flags = spin_lock_irqsave(&priv->rx_lock);
  netpkt_free_queue(&priv->rx_queue);
  spin_unlock_irqrestore(&priv->rx_lock, flags);
  return OK;
}

static int gdwifi_transmit(struct netdev_lowerhalf_s *dev, netpkt_t *pkt)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;
  unsigned int len = netpkt_getdatalen(dev, pkt);
  int ret;

  /* Nothing can be sent before the association: the IP stack starts
   * sending as soon as the interface is up.
   */

  if (!IFF_IS_RUNNING(dev->netdev.d_flags))
    {
      netpkt_free(dev, pkt, NETPKT_TX);
      return OK;
    }

  if (len > sizeof(priv->txbuf))
    {
      return -EINVAL;
    }

  /* The MAC copies the frame before it returns */

  netpkt_copyout(dev, priv->txbuf, pkt, len, 0);
  ret = gdwifi_sdk_xmit(priv->txbuf, len);
  if (ret == GDWIFI_XMIT_NOMEM)
    {
      return -ENOMEM;   /* Dropped by the upper half */
    }

  netpkt_free(dev, pkt, NETPKT_TX);
  return OK;
}

static netpkt_t *gdwifi_receive(struct netdev_lowerhalf_s *dev)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;
  irqstate_t flags;
  netpkt_t *pkt;

  flags = spin_lock_irqsave(&priv->rx_lock);
  pkt = netpkt_remove_queue(&priv->rx_queue);
  spin_unlock_irqrestore(&priv->rx_lock, flags);
  return pkt;
}

/* Wireless operations (wapi) */

static int gdwifi_connect(struct netdev_lowerhalf_s *dev)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;
  int ret;

  if (priv->essid[0] == '\0')
    {
      return -EINVAL;
    }

  /* Access point: the MAC is up once the start request returns */

  if (priv->mode == IW_MODE_MASTER)
    {
      netdev_lower_carrier_off(dev);
      ret = gdwifi_ctl_run(gdwifi_ctl_connect);
      if (ret < 0)
        {
          wlerr("ERROR: access point not started: %d\n", ret);
          priv->ap = false;
          return ret;
        }

      priv->ap = true;
      netdev_lower_carrier_on(dev);
      return OK;
    }

  /* Joining another network ends the current link or access point */

  netdev_lower_carrier_off(dev);
  priv->ap = false;

  nxsem_reset(&priv->conn_sem, 0);
  priv->connecting  = true;
  priv->conn_result = -1;

  ret = gdwifi_ctl_run(gdwifi_ctl_connect);
  if (ret < 0)
    {
      priv->connecting = false;
      return ret;
    }

  /* Wait for the association and the WPA handshake */

  ret = nxsem_tickwait_uninterruptible(&priv->conn_sem,
                                       GDWIFI_CONNECT_TIMEOUT);
  priv->connecting = false;
  if (ret < 0)
    {
      wlerr("ERROR: no answer to the connect request\n");
      return -ETIMEDOUT;
    }

  if (priv->conn_result != 0)
    {
      wlerr("ERROR: connect failed: %d\n", priv->conn_result);
      return -ECONNREFUSED;
    }

  return OK;
}

static int gdwifi_disconnect(struct netdev_lowerhalf_s *dev)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;

  netdev_lower_carrier_off(dev);
  gdwifi_ctl_run(gdwifi_ctl_disconnect);
  priv->ap = false;
  return OK;
}

static int gdwifi_essid(struct netdev_lowerhalf_s *dev, struct iwreq *iwr,
                        bool set)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;
  struct iw_point *essid = &iwr->u.essid;
  size_t len;

  if (set)
    {
      len = essid->length;
      if (len > GDWIFI_SSID_MAX_LEN || (len > 0 && essid->pointer == NULL))
        {
          return -EINVAL;
        }

      memcpy(priv->essid, essid->pointer, len);
      priv->essid[len] = '\0';
    }
  else
    {
      len = strlen(priv->essid);
      if (essid->pointer == NULL || essid->length < len)
        {
          essid->length = len;
          return -E2BIG;
        }

      memcpy(essid->pointer, priv->essid, len);
      essid->length = len;
      essid->flags  = IFF_IS_RUNNING(dev->netdev.d_flags) ? IW_ESSID_ON :
                                                            IW_ESSID_OFF;
    }

  return OK;
}

static int gdwifi_passwd(struct netdev_lowerhalf_s *dev, struct iwreq *iwr,
                         bool set)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;
  struct iw_encode_ext *ext = iwr->u.encoding.pointer;

  if (!set)
    {
      return -ENOTTY;
    }

  if (ext == NULL || iwr->u.encoding.length < sizeof(*ext) + ext->key_len)
    {
      return -EINVAL;
    }

  /* No key: open network or access point */

  if (ext->alg == IW_ENCODE_ALG_NONE)
    {
      priv->passwd[0] = '\0';
      return OK;
    }

  if (ext->key_len > GDWIFI_PASSWD_MAX_LEN)
    {
      return -EINVAL;
    }

  memcpy(priv->passwd, ext->key, ext->key_len);
  priv->passwd[ext->key_len] = '\0';
  return OK;
}

/* The MAC deduces the security mode from the beacon of the network */

static int gdwifi_auth(struct netdev_lowerhalf_s *dev, struct iwreq *iwr,
                       bool set)
{
  return OK;
}

static int gdwifi_mode(struct netdev_lowerhalf_s *dev, struct iwreq *iwr,
                       bool set)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;

  if (set)
    {
      /* Station or access point; the single interface of the MAC does
       * one at a time.
       */

      if (iwr->u.mode != IW_MODE_INFRA && iwr->u.mode != IW_MODE_MASTER)
        {
          return -EINVAL;
        }

      priv->mode = iwr->u.mode;
    }
  else
    {
      iwr->u.mode = priv->mode;
    }

  return OK;
}

/* Channel of the access point: a channel number (1..14) or a frequency */

static int gdwifi_freq(struct netdev_lowerhalf_s *dev, struct iwreq *iwr,
                       bool set)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;
  struct iw_freq *freq = &iwr->u.freq;
  int32_t mhz;
  int i;

  if (!set)
    {
      freq->m     = priv->channel;
      freq->e     = 0;
      freq->flags = IW_FREQ_FIXED;
      return OK;
    }

  if (freq->e == 0 && freq->m >= 1 && freq->m <= 14)
    {
      priv->channel = freq->m;
      return OK;
    }

  /* m * 10^e Hz, down to MHz */

  if (freq->e < 0 || freq->e > 9)
    {
      return -EINVAL;
    }

  mhz = freq->m;
  for (i = freq->e; i < 6 && mhz != 0; i++)
    {
      mhz /= 10;
    }

  for (; i > 6; i--)
    {
      mhz *= 10;
    }

  if (mhz == 2484)
    {
      priv->channel = 14;
    }
  else if (mhz >= 2412 && mhz <= 2472 && (mhz - 2407) % 5 == 0)
    {
      priv->channel = (mhz - 2407) / 5;
    }
  else
    {
      return -EINVAL;
    }

  return OK;
}

static void gdwifi_scan_collect(void *arg, const struct gdwifi_ap_s *ap)
{
  struct gdwifi_scan_s *scan = arg;

  if (scan->num < GDWIFI_SCAN_MAX)
    {
      scan->ap[scan->num++] = *ap;
    }
}

/* SIOCSIWSCAN runs a blocking scan; SIOCGIWSCAN returns the networks as a
 * packed array of struct iw_event, the format wapi expects.  When the user
 * buffer is too small, -E2BIG returns the size needed in u.data.length.
 */

static int gdwifi_scan(struct netdev_lowerhalf_s *dev, struct iwreq *iwr,
                       bool set)
{
  struct gdwifi_dev_s *priv = (struct gdwifi_dev_s *)dev;
  struct gdwifi_scan_s *scan;
  struct iw_event *iwe;
  uint8_t *buf;
  size_t need = 0;
  int ret;
  int i;

  if (set)
    {
      nxsem_reset(&priv->scan_sem, 0);
      priv->scan_ok = false;

      ret = gdwifi_ctl_run(gdwifi_ctl_scan);
      if (ret < 0)
        {
          return ret;
        }

      ret = nxsem_tickwait_uninterruptible(&priv->scan_sem,
                                           GDWIFI_SCAN_TIMEOUT);
      if (ret < 0)
        {
          return -ETIMEDOUT;
        }

      return priv->scan_ok ? OK : -EIO;
    }

  scan = kmm_zalloc(sizeof(*scan));
  if (scan == NULL)
    {
      return -ENOMEM;
    }

  ret = gdwifi_sdk_scan_results(gdwifi_scan_collect, scan);
  if (ret < 0)
    {
      kmm_free(scan);
      return ret;
    }

  for (i = 0; i < scan->num; i++)
    {
      need += IW_EV_LEN(ap_addr);
      need += IW_EV_LEN(essid) + ((scan->ap[i].ssid_len + 3) & ~3);
      need += IW_EV_LEN(qual);
      need += IW_EV_LEN(mode);
      need += IW_EV_LEN(data);
      need += IW_EV_LEN(freq);
    }

  if (iwr->u.data.pointer == NULL || iwr->u.data.length < need)
    {
      iwr->u.data.length = need;
      kmm_free(scan);
      return -E2BIG;
    }

  buf = iwr->u.data.pointer;
  for (i = 0; i < scan->num; i++)
    {
      struct gdwifi_ap_s *ap = &scan->ap[i];

      iwe = (struct iw_event *)buf;
      iwe->cmd = SIOCGIWAP;
      iwe->len = IW_EV_LEN(ap_addr);
      iwe->u.ap_addr.sa_family = ARPHRD_ETHER;
      memcpy(iwe->u.ap_addr.sa_data, ap->bssid, GDWIFI_MAC_LEN);
      buf += iwe->len;

      /* The SSID follows the event; the "pointer" carries its offset */

      iwe = (struct iw_event *)buf;
      iwe->cmd = SIOCGIWESSID;
      iwe->len = IW_EV_LEN(essid) + ((ap->ssid_len + 3) & ~3);
      iwe->u.essid.flags   = IW_ESSID_ON;
      iwe->u.essid.length  = ap->ssid_len;
      iwe->u.essid.pointer = (void *)sizeof(iwe->u.essid);
      memcpy(&iwe->u.essid + 1, ap->ssid, ap->ssid_len);
      buf += iwe->len;

      iwe = (struct iw_event *)buf;
      iwe->cmd = IWEVQUAL;
      iwe->len = IW_EV_LEN(qual);
      iwe->u.qual.qual    = 0;
      iwe->u.qual.level   = ap->rssi;
      iwe->u.qual.noise   = 0;
      iwe->u.qual.updated = IW_QUAL_DBM | IW_QUAL_ALL_UPDATED;
      buf += iwe->len;

      iwe = (struct iw_event *)buf;
      iwe->cmd = SIOCGIWMODE;
      iwe->len = IW_EV_LEN(mode);
      iwe->u.mode = IW_MODE_MASTER;
      buf += iwe->len;

      iwe = (struct iw_event *)buf;
      iwe->cmd = SIOCGIWENCODE;
      iwe->len = IW_EV_LEN(data);
      iwe->u.data.flags   = ap->security != GDWIFI_SEC_OPEN ?
                            (IW_ENCODE_ENABLED | IW_ENCODE_NOKEY) :
                            IW_ENCODE_DISABLED;
      iwe->u.data.length  = 0;
      iwe->u.data.pointer = NULL;
      buf += iwe->len;

      /* wapi shows this value in its "frequency" column: the channel */

      iwe = (struct iw_event *)buf;
      iwe->cmd = SIOCGIWFREQ;
      iwe->len = IW_EV_LEN(freq);
      iwe->u.freq.e     = 0;
      iwe->u.freq.flags = IW_FREQ_FIXED;
      iwe->u.freq.m     = ap->channel;
      buf += iwe->len;
    }

  iwr->u.data.length = need;
  kmm_free(scan);
  return OK;
}

static const struct netdev_ops_s g_gdwifi_ops =
{
  .ifup     = gdwifi_ifup,
  .ifdown   = gdwifi_ifdown,
  .transmit = gdwifi_transmit,
  .receive  = gdwifi_receive,
};

static const struct wireless_ops_s g_gdwifi_iw_ops =
{
  .connect    = gdwifi_connect,
  .disconnect = gdwifi_disconnect,
  .essid      = gdwifi_essid,
  .passwd     = gdwifi_passwd,
  .auth       = gdwifi_auth,
  .mode       = gdwifi_mode,
  .freq       = gdwifi_freq,
  .scan       = gdwifi_scan,
};

/****************************************************************************
 * Public Functions: called by gdwifi_sdk.c
 ****************************************************************************/

void gdwifi_netdev_input(uint8_t *const *frag, const uint16_t *frag_len,
                         int nfrags, uint16_t len)
{
  struct gdwifi_dev_s *priv = &g_gdwifi;
  struct netdev_lowerhalf_s *dev = &priv->dev;
  irqstate_t flags;
  netpkt_t *pkt;
  unsigned int offset = 0;
  int ret = OK;
  int i;

  if (len > CONFIG_NET_ETH_PKTSIZE || !IFF_IS_UP(dev->netdev.d_flags))
    {
      return;
    }

  pkt = netpkt_alloc(dev, NETPKT_RX);
  if (pkt == NULL)
    {
      return;
    }

  for (i = 0; i < nfrags && offset < len && ret >= 0; i++)
    {
      unsigned int n = frag_len[i];

      if (n > len - offset)
        {
          n = len - offset;
        }

      ret = netpkt_copyin(dev, pkt, frag[i], n, offset);
      offset += n;
    }

  if (ret < 0 || offset != len)
    {
      netpkt_free(dev, pkt, NETPKT_RX);
      return;
    }

  flags = spin_lock_irqsave(&priv->rx_lock);
  netpkt_add_queue(pkt, &priv->rx_queue);
  spin_unlock_irqrestore(&priv->rx_lock, flags);

  netdev_lower_rxready(dev);
}

void gdwifi_netdev_scan_done(bool success)
{
  g_gdwifi.scan_ok = success;
  nxsem_post(&g_gdwifi.scan_sem);
}

void gdwifi_netdev_connected(int result)
{
  struct gdwifi_dev_s *priv = &g_gdwifi;

  if (result == 0)
    {
      netdev_lower_carrier_on(&priv->dev);
    }

  if (priv->connecting)
    {
      priv->conn_result = result;
      nxsem_post(&priv->conn_sem);
    }
}

void gdwifi_netdev_disconnected(void)
{
  netdev_lower_carrier_off(&g_gdwifi.dev);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_wlan_initialize
 *
 * Description:
 *   Power the Wi-Fi up and register it as wlan0.
 *
 ****************************************************************************/

int gd32_wlan_initialize(void)
{
  struct gdwifi_dev_s *priv = &g_gdwifi;
  uint8_t mac[GDWIFI_MAC_LEN];
  int ret;

  nxsem_init(&priv->scan_sem, 0, 0);
  nxsem_init(&priv->conn_sem, 0, 0);
  spin_lock_init(&priv->rx_lock);
  IOB_QINIT(&priv->rx_queue);
  priv->mode    = IW_MODE_INFRA;
  priv->channel = GDWIFI_AP_CHANNEL;

  g_gdwifi_ctlwq = work_queue_create("gdwifi_ctl", GDWIFI_CTL_PRIO, NULL,
                                     GDWIFI_CTL_STACK, 1);
  if (g_gdwifi_ctlwq == NULL)
    {
      return -ENOMEM;
    }

  /* The library enables its interrupts itself when it opens the MAC */

  irq_attach(GD32W51X_IRQ_WIFI_INT0, gdwifi_irq_rx, NULL);
  irq_attach(GD32W51X_IRQ_WIFI_INT1, gdwifi_irq_tx, NULL);
  irq_attach(GD32W51X_IRQ_WIFI_INT2, gdwifi_irq_common, NULL);

  ret = gdwifi_sdk_initialize(mac);
  if (ret < 0)
    {
      wlerr("ERROR: Wi-Fi initialization failed: %d\n", ret);
      irq_detach(GD32W51X_IRQ_WIFI_INT0);
      irq_detach(GD32W51X_IRQ_WIFI_INT1);
      irq_detach(GD32W51X_IRQ_WIFI_INT2);
      work_queue_free(g_gdwifi_ctlwq);
      g_gdwifi_ctlwq = NULL;
      return ret;
    }

  wlinfo("MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
         mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  memcpy(priv->dev.netdev.d_mac.ether.ether_addr_octet, mac,
         GDWIFI_MAC_LEN);

  priv->dev.ops    = &g_gdwifi_ops;
  priv->dev.iw_ops = &g_gdwifi_iw_ops;
  priv->dev.rxtype = NETDEV_RX_WORK;

  /* Not a task priority: the work queue on which the upper half runs
   * receive() (HPWORK or LPWORK only).
   */

  priv->dev.priority = LPWORK;

  return netdev_lower_register(&priv->dev, NET_LL_IEEE80211);
}
