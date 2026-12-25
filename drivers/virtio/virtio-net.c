/****************************************************************************
 * drivers/virtio/virtio-net.c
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

#include <nuttx/debug.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#include <nuttx/compiler.h>
#include <nuttx/nuttx.h>
#include <nuttx/kmalloc.h>
#include <netinet/in.h>

#include <nuttx/mm/iob.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/ethernet.h>
#include <nuttx/net/netdev_lowerhalf.h>
#include <nuttx/percpu.h>
#include <nuttx/virtio/virtio.h>
#include <nuttx/net/wifi_sim.h>

#include "virtio-net.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Virtio net feature bits */

#define VIRTIO_NET_F_MAC      5

/* Virtio net header size and packet buffer size.  The num_buffers field at
 * the end of the header only exists when VIRTIO_F_VERSION_1 was negotiated.
 */

#define VIRTIO_NET_HDRSIZE    (sizeof(struct virtio_net_hdr_s))
#define VIRTIO_NET_HDRSIZE_LEGACY \
    (offsetof(struct virtio_net_hdr_s, num_buffers))

/* Largest frame the driver accepts on TX and posts room for on RX.  With
 * 802.1Q enabled, a VLAN device keeps the MTU of the real device and
 * inserts a 4-byte tag in front of the EtherType, so a full-sized tagged
 * frame is that many bytes longer than CONFIG_NET_ETH_PKTSIZE.
 */

#define VIRTIO_NET_BUFSIZE    (CONFIG_NET_ETH_PKTSIZE + \
                               VIRTIO_NET_ETH_HDRSIZE - ETH_HDRLEN + \
                               CONFIG_NET_GUARDSIZE)

/* Virtio net virtqueue index and number */

#define VIRTIO_NET_RX         0
#define VIRTIO_NET_TX         1
#define VIRTIO_NET_NUM        2

#define VIRTIO_NET_MAX_PKT_SIZE \
    (VIRTIO_NET_HDRSIZE + VIRTIO_NET_BUFSIZE)
#define VIRTIO_NET_MAX_NIOB \
    ((VIRTIO_NET_MAX_PKT_SIZE + CONFIG_IOB_BUFSIZE - 1) / CONFIG_IOB_BUFSIZE)

/* Ethernet header size: wider when 802.1Q VLAN tagging is enabled */

#ifdef CONFIG_NET_VLAN
#  define VIRTIO_NET_ETH_HDRSIZE  ETH_8021Q_HDRLEN
#else
#  define VIRTIO_NET_ETH_HDRSIZE  ETH_HDRLEN
#endif

/* Channel model for the ethtool combined channel bitmap.
 *
 * The device owns a single RX/TX virtqueue pair, so it has exactly one
 * channel and only bit 0 of the bitmap exists.  Every frame travels over
 * that queue pair whatever its VLAN priority, unlike a MAC with several
 * DMA channels that routes a frame to one of them by its Priority Code
 * Point and therefore takes a wider map.  A caller that seeds its bitmap
 * from what get_channels2() reports before writing it back only ever asks
 * for channel 0 here.
 */

#define VIRTIO_NET_NCHANNELS        1
#define VIRTIO_NET_CHN_MAP_MASK     ((1u << VIRTIO_NET_NCHANNELS) - 1)
#define VIRTIO_NET_CHN_MAP_DEFAULT  VIRTIO_NET_CHN_MAP_MASK

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Virtio net header, just define it here for further, now only use it
 * to calculate the virto net header size, see marco VIRTIO_NET_HDRSIZE
 */

begin_packed_struct struct virtio_net_hdr_s
{
  uint8_t  flags;
  uint8_t  gso_type;
  uint16_t hdr_len;
  uint16_t gso_size;
  uint16_t csum_start;
  uint16_t csum_offset;
  uint16_t num_buffers;
} end_packed_struct;

/* The definition of the struct virtio_net_config refers to the link
 * https://docs.oasis-open.org/virtio/virtio/v1.2/cs01/
 * virtio-v1.2-cs01.html#x1-2230004.
 */

begin_packed_struct struct virtio_net_config_s
{
  uint8_t  mac[IFHWADDRLEN];                 /* VIRTIO_NET_F_MAC */
  uint16_t status;                           /* VIRTIO_NET_F_STATUS */
  uint16_t max_virtqueue_pairs;              /* VIRTIO_NET_F_MQ */
  uint16_t mtu;                              /* VIRTIO_NET_F_MTU */
  uint32_t speed;                            /* VIRTIO_NET_F_SPEED_DUPLEX */
  uint8_t  duplex;
  uint8_t  rss_max_key_size;                 /* VIRTIO_NET_F_RSS */
  uint16_t rss_max_indirection_table_length;
  uint32_t supported_hash_types;
} end_packed_struct;

struct virtio_net_priv_s
{
#ifdef CONFIG_DRIVERS_WIFI_SIM
  /* wifi device information, which includes the netdev lowerhalf */

  struct wifi_sim_lowerhalf_s lower;
#else

  /* This holds the information visible to the NuttX network */

  struct netdev_lowerhalf_s lower;     /* The netdev lowerhalf */
#endif

  spinlock_t                lock[VIRTIO_NET_NUM];

  /* Virtio device information */

  FAR struct virtio_device *vdev;      /* Virtio device pointer */
  int                       bufnum;    /* TX and RX Buffer number */
  int                       rxnum;     /* RX buffers in the virtqueue */
  size_t                    hdrsize;   /* Virtio net header size */
#ifdef CONFIG_NETDEV_ETHTOOL_IOCTL
  /* Enabled channel bitmap.  Written by virtio_net_setchns() from the
   * ethtool ioctl in task context, and read on the TX path from the work
   * queue (netdev_upper_txavail_work()) and on the RX path from the
   * driver's own thread (netdev_upper_rxpoll_work()).  The accesses are
   * deliberately unlocked: the gate is best effort, so a frame already in
   * flight when the bitmap changes may still pass or be dropped, and
   * callers get the new state from the next frame onwards.  Writes and
   * reads are whole-word, aligned accesses to a uint32_t, so a reader
   * never observes a partially updated bitmap.
   */

  uint32_t                  chns_map;
#endif
};

/* The virtio net header is placed right before the ETH header, follow shows
 * the iob buffer layout:
 *
 * |<--- NET_LL_GUARDSIZE(dev) --->|
 * +---------------+---------------+------------+------+     +-------------+
 * | Virtio Header |  ETH Header   |    data    | free | --> | next netpkt |
 * +---------------+---------------+------------+------+     +-------------+
 * |               |<--------- datalen -------->|
 * ^base           ^data
 *
 * The virtio net header takes the last priv->hdrsize bytes before the ETH
 * header, and the netpkt is the cookie of the buffer in the virtqueue:
 *
 * NET_LL_GUARDSIZE(dev) >= VIRTIO_NET_HDRSIZE + VIRTIO_NET_ETH_HDRSIZE
 *                          = 12 + 14 or (18 for VLAN)
 *                          = 26 or (30 for VLAN)
 */

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int virtio_net_ifup(FAR struct netdev_lowerhalf_s *dev);
static int virtio_net_ifdown(FAR struct netdev_lowerhalf_s *dev);
static int virtio_net_send(FAR struct netdev_lowerhalf_s *dev,
                           FAR netpkt_t *pkt);
static netpkt_t *virtio_net_recv(FAR struct netdev_lowerhalf_s *dev);
#ifdef CONFIG_NET_MCASTGROUP
static int virtio_net_addmac(FAR struct netdev_lowerhalf_s *dev,
                             FAR const uint8_t *mac);
static int virtio_net_rmmac(FAR struct netdev_lowerhalf_s *dev,
                            FAR const uint8_t *mac);
#endif
#ifdef CONFIG_NETDEV_IOCTL
static int virtio_net_ioctl(FAR struct netdev_lowerhalf_s *dev,
                            int cmd, unsigned long arg);
#endif
#ifdef CONFIG_NETDEV_ETHTOOL_IOCTL
static int virtio_net_getchns(FAR struct netdev_lowerhalf_s *dev,
                              FAR struct ethtool_chns2 *chns);
static int virtio_net_setchns(FAR struct netdev_lowerhalf_s *dev,
                              FAR struct ethtool_chns2 *chns);
#endif
static void virtio_net_txfree(FAR struct netdev_lowerhalf_s *dev);
#ifdef CONFIG_NET_NETPOLL
static void virtio_net_poll(FAR struct netdev_lowerhalf_s *dev,
                            enum netpkt_type_e type);
#endif

static int  virtio_net_probe(FAR struct virtio_device *vdev);
static void virtio_net_remove(FAR struct virtio_device *vdev);
static void virtio_net_dump(FAR struct virtio_device *vdev);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static DEFINE_PER_CPU_BMP(struct virtio_driver, g_virtio_net_driver) =
{
  VIRTIO_ID_NETWORK, /* device id */
  virtio_net_probe,  /* probe */
  virtio_net_remove, /* remove */
  virtio_net_dump,   /* dump */
};
#define g_virtio_net_driver this_cpu_var_bmp(g_virtio_net_driver)

static const struct netdev_ops_s g_virtio_net_ops =
{
  virtio_net_ifup,
  virtio_net_ifdown,
  virtio_net_send,
  virtio_net_recv,
#ifdef CONFIG_NET_MCASTGROUP
  virtio_net_addmac,
  virtio_net_rmmac,
#endif
#ifdef CONFIG_NETDEV_IOCTL
  virtio_net_ioctl,
#endif
#ifdef CONFIG_NET_NETPOLL
  virtio_net_poll,    /* poll */
#endif
};

#ifdef CONFIG_NETDEV_ETHTOOL_IOCTL
static const struct ethtool_ops_s g_virtio_net_eth_ops =
{
  .get_channels2 = virtio_net_getchns,
  .set_channels2 = virtio_net_setchns,
};
#endif

#ifdef CONFIG_DRIVERS_WIFI_SIM
static DEFINE_PER_CPU_BMP(uint8_t, g_netdev_num);
#define g_netdev_num this_cpu_var_bmp(g_netdev_num)
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: virtio_net_addbuffer
 ****************************************************************************/

static int virtio_net_addbuffer(FAR struct netdev_lowerhalf_s *dev,
                                FAR struct virtqueue *vq, FAR netpkt_t *pkt,
                                unsigned int vq_id)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;
  FAR uint8_t *hdr;
  struct virtqueue_buf vb[VIRTIO_NET_MAX_NIOB + 1];
  struct iovec iov[VIRTIO_NET_MAX_NIOB];
  irqstate_t flags;
  int iov_cnt;
  int ret;
  int i;

  /* Convert netpkt to virtqueue_buf */

  iov_cnt = netpkt_to_iov(dev, pkt, iov, VIRTIO_NET_MAX_NIOB);

  /* Alloc net header from the link layer guard */

  hdr = (FAR uint8_t *)iov[0].iov_base - priv->hdrsize;
  DEBUGASSERT(hdr >= netpkt_getbase(pkt));
  memset(hdr, 0, priv->hdrsize);

  /* Prepare buffers depends on the feature VIRTIO_F_ANY_LAYOUT */

  if (virtio_has_feature(priv->vdev, VIRTIO_F_ANY_LAYOUT))
    {
      /* Append the virtio net header to the first buffer */

      vb[0].buf = hdr;
      vb[0].len = iov[0].iov_len + priv->hdrsize;

      /* The condition is a compile-time constant, so the loop disappears
       * when a packet always fits into a single buffer.  It is spelled as
       * C rather than #if because VIRTIO_NET_MAX_NIOB derives from sizeof()
       * expressions and cannot be evaluated by the preprocessor.
       */

      if (VIRTIO_NET_MAX_NIOB > 1)
        {
          for (i = 1; i < iov_cnt; i++)
            {
              vb[i].buf = iov[i].iov_base;
              vb[i].len = iov[i].iov_len;
            }
        }
    }
  else
    {
      /* Buffer 0 is only for virtio net header */

      vb[0].buf = hdr;
      vb[0].len = priv->hdrsize;

      for (i = 0; i < iov_cnt; i++)
        {
          vb[i + 1].buf = iov[i].iov_base;
          vb[i + 1].len = iov[i].iov_len;
        }

      iov_cnt++;
    }

  vrtinfo("Fill vq=%u, pkt=%p, count=%d\n", vq_id, pkt, iov_cnt);

  /* virtqueue_add_buffer() does not check the number of free descriptors,
   * so refuse the buffer here when it does not fit.
   */

  flags = spin_lock_irqsave(&priv->lock[vq_id]);
  if (vq->vq_free_cnt < iov_cnt)
    {
      ret = -ENOSPC;
    }
  else if (vq_id == VIRTIO_NET_RX)
    {
      ret = virtqueue_add_buffer(vq, vb, 0, iov_cnt, pkt);
    }
  else
    {
      ret = virtqueue_add_buffer(vq, vb, iov_cnt, 0, pkt);
    }

  spin_unlock_irqrestore(&priv->lock[vq_id], flags);
  return ret;
}

/****************************************************************************
 * Name: virtio_net_rxfill
 ****************************************************************************/

static void virtio_net_rxfill(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;
  FAR struct virtqueue *vq = priv->vdev->vrings_info[VIRTIO_NET_RX].vq;
  FAR netpkt_t *pkt;
  int i;

  /* Keep at most priv->bufnum RX buffers outstanding in the virtqueue.
   * The netpkt quota used to enforce this limit; now that it is gone from
   * the upper half, bound the refill here so that we do not drain the
   * shared IOB pool by filling the whole RX ring.
   */

  for (i = 0; i < priv->bufnum - priv->rxnum; i++)
    {
      /* IOB Offload, Alloc buffer from RX netpkt */

      pkt = netpkt_alloc(dev, NETPKT_RX);
      if (pkt == NULL)
        {
          vrtinfo("Has ran out of the RX buffer, i=%d\n", i);
          break;
        }

      /* Preserve data length */

      if (netpkt_setdatalen(dev, pkt, VIRTIO_NET_BUFSIZE) <
          VIRTIO_NET_BUFSIZE)
        {
          vrtwarn("No enough buffer to prepare RX buffer, i=%d\n", i);
          netpkt_free(dev, pkt, NETPKT_RX);
          break;
        }

      /* Add buffer to RX virtqueue */

      if (virtio_net_addbuffer(dev, vq, pkt, VIRTIO_NET_RX) < 0)
        {
          vrterr("Failed to add buffer to RX virtqueue, i=%d\n", i);
          netpkt_free(dev, pkt, NETPKT_RX);
          break;
        }

      priv->rxnum++;
    }

  if (i > 0)
    {
      virtqueue_kick_lock(vq, &priv->lock[VIRTIO_NET_RX]);
    }
}

/****************************************************************************
 * Name: virtio_net_txfree
 ****************************************************************************/

static void virtio_net_txfree(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;
  FAR struct virtqueue *vq = priv->vdev->vrings_info[VIRTIO_NET_TX].vq;
  FAR netpkt_t *pkt;

  while (1)
    {
      /* Get buffer from tx virtqueue */

      pkt = virtqueue_get_buffer_lock(vq, NULL, NULL,
                                      &priv->lock[VIRTIO_NET_TX]);
      if (pkt == NULL)
        {
          break;
        }

      vrtinfo("Free, pkt: %p\n", pkt);
      netpkt_free(dev, pkt, NETPKT_TX);
    }
}

/****************************************************************************
 * Name: virtio_net_free_vq_buffers
 *
 * Description:
 *   Reclaim and free all in-flight RX/TX netpkt buffers still queued in the
 *   virtqueues. Called after virtio_reset_device() so the device no longer
 *   accesses the buffers, and before virtio_delete_virtqueues() so the ring
 *   and virtqueue structures are still valid.
 *
 * Input Parameters:
 *   vdev - The virtio device
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void virtio_net_free_vq_buffers(FAR struct virtio_device *vdev)
{
  FAR struct virtio_net_priv_s *priv = vdev->priv;
  FAR struct netdev_lowerhalf_s *dev = (FAR struct netdev_lowerhalf_s *)priv;
  FAR struct virtqueue *vq;
  FAR netpkt_t *pkt;
  FAR void *buf;
  enum netpkt_type_e type;
  uint16_t idx;
  int i;

  for (i = 0; i < VIRTIO_NET_NUM; i++)
    {
      vq   = vdev->vrings_info[i].vq;
      type = (i == VIRTIO_NET_RX) ? NETPKT_RX : NETPKT_TX;

      while (1)
        {
          pkt = virtqueue_get_buffer_lock(vq, NULL, NULL,
                                           &priv->lock[i]);
          if (pkt == NULL)
            {
              break;
            }

          netpkt_free(dev, pkt, type);
        }

      /* virtio_reset_device does not return driver-submitted buffers, so
       * reclaim those still queued in the avail ring.
       */

      while (1)
        {
          buf = virtqueue_get_available_buffer_lock(vq, &idx, NULL,
                                                    &priv->lock[i]);
          if (buf == NULL)
            {
              break;
            }

          /* The netpkt is the cookie of the head descriptor */

          pkt = vq->vq_descx[idx].cookie;
          netpkt_free(dev, pkt, type);
        }
    }
}

/****************************************************************************
 * Name: virtio_net_poll
 ****************************************************************************/

#ifdef CONFIG_NET_NETPOLL
static void virtio_net_poll(FAR struct netdev_lowerhalf_s *dev,
                            enum netpkt_type_e type)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;
  FAR struct virtqueue *vq = priv->vdev->vrings_info[VIRTIO_NET_TX].vq;
  FAR netpkt_t *pkt;

  /* RX is self-contained: virtio_net_recv() pulls buffers off the RX
   * virtqueue directly and does not depend on the RX ISR, so nothing to
   * do for the RX direction here.
   */

  if (type != NETPKT_TX)
    {
      return;
    }

  /* Busy-poll until at least one TX buffer completes. */

  for (; ; )
    {
      pkt = virtqueue_get_buffer_lock(vq, NULL, NULL,
                                      &priv->lock[VIRTIO_NET_TX]);
      if (pkt != NULL)
        {
          netpkt_free(dev, pkt, NETPKT_TX);
          vrtinfo("TxPoll free, pkt: %p\n", pkt);
          break;
        }
    }
}
#endif

/****************************************************************************
 * Name: virtio_net_ifup
 ****************************************************************************/

static int virtio_net_ifup(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;

#ifdef CONFIG_NET_IPv4
  vrtinfo("Bringing up: %u.%u.%u.%u\n",
          ip4_addr1(dev->netdev.d_ipaddr), ip4_addr2(dev->netdev.d_ipaddr),
          ip4_addr3(dev->netdev.d_ipaddr), ip4_addr4(dev->netdev.d_ipaddr));
#endif
#ifdef CONFIG_NET_IPv6
  vrtinfo("Bringing up: %04x:%04x:%04x:%04x:%04x:%04x:%04x:%04x\n",
          dev->netdev.d_ipv6addr[0], dev->netdev.d_ipv6addr[1],
          dev->netdev.d_ipv6addr[2], dev->netdev.d_ipv6addr[3],
          dev->netdev.d_ipv6addr[4], dev->netdev.d_ipv6addr[5],
          dev->netdev.d_ipv6addr[6], dev->netdev.d_ipv6addr[7]);
#endif

  /* Prepare interrupt and packets for receiving */

  virtqueue_enable_cb_lock(priv->vdev->vrings_info[VIRTIO_NET_RX].vq,
                           &priv->lock[VIRTIO_NET_RX]);
  virtio_net_rxfill(dev);

#ifdef CONFIG_DRIVERS_WIFI_SIM
  if (priv->lower.wifi == NULL)
#endif
    {
      netdev_lower_carrier_on(dev);
    }

  return OK;
}

/****************************************************************************
 * Name: virtio_net_ifdown
 ****************************************************************************/

static int virtio_net_ifdown(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;
  FAR struct virtqueue *vq = priv->vdev->vrings_info[VIRTIO_NET_RX].vq;
  FAR netpkt_t *pkt;
  int i;

  /* Disable the Ethernet interrupt */

  for (i = 0; i < VIRTIO_NET_NUM; i++)
    {
      virtqueue_disable_cb_lock(priv->vdev->vrings_info[i].vq,
                                &priv->lock[i]);
    }

  /* Drain RX virtqueue to free netpkt buffers that are still queued
   * but not yet consumed.  Only the buffers the device has used come
   * back here; the ones still in the avail ring stay queued, so the
   * count is decremented per buffer instead of being reset.
   */

  while (1)
    {
      pkt = virtqueue_get_buffer_lock(vq, NULL, NULL,
                                      &priv->lock[VIRTIO_NET_RX]);
      if (pkt == NULL)
        {
          break;
        }

      netpkt_free(dev, pkt, NETPKT_RX);
      priv->rxnum--;
    }

  /* Drain TX virtqueue as well */

  virtio_net_txfree(dev);

#ifdef CONFIG_DRIVERS_WIFI_SIM
  if (priv->lower.wifi)
    {
      return dev->iw_ops->disconnect(dev);
    }
  else
#endif
    {
      netdev_lower_carrier_off(dev);
      return OK;
    }
}

/****************************************************************************
 * Name: virtio_net_send
 ****************************************************************************/

static int virtio_net_send(FAR struct netdev_lowerhalf_s *dev,
                           FAR netpkt_t *pkt)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;
  FAR struct virtqueue *vq = priv->vdev->vrings_info[VIRTIO_NET_TX].vq;
  int ret;

  /* Check the send length */

  if (netpkt_getdatalen(dev, pkt) > VIRTIO_NET_BUFSIZE)
    {
      vrterr("net send buffer too large\n");
      return -EINVAL;
    }

#ifdef CONFIG_NETDEV_ETHTOOL_IOCTL

  /* Software channel gating.  When the channel has been disabled via
   * ethtool, reject the transmit with -ECHRNG, so the upper half frees the
   * packet rather than treating it as queued.
   */

  if (priv->chns_map == 0)
    {
      return -ECHRNG;
    }
#endif

  /* Add buffer to vq and notify the other side */

  ret = virtio_net_addbuffer(dev, vq, pkt, VIRTIO_NET_TX);
  if (ret < 0)
    {
      /* The virtqueue has no room.  The packet was not queued, so it is
       * still owned (and will be recycled) by the upper-half.  Reclaim what
       * the other side has finished and retry before touching the
       * interrupt, so that a retry which succeeds does not needlessly arm
       * the TX done callback.
       */

      virtio_net_txfree(dev);
      ret = virtio_net_addbuffer(dev, vq, pkt, VIRTIO_NET_TX);
      if (ret < 0)
        {
          /* Still full.  Ask for a TX done callback and report a transient
           * failure, so that the upper half queues the packet and offers
           * it again instead of dropping it.
           */

          vrtinfo("net send busy: %d\n", ret);
          virtqueue_enable_cb_lock(vq, &priv->lock[VIRTIO_NET_TX]);
          return -EBUSY;
        }
    }

  virtqueue_kick_lock(vq, &priv->lock[VIRTIO_NET_TX]);

  /* Try return Netpkt TX buffer to upper-half. */

  virtio_net_txfree(dev);

  return OK;
}

/****************************************************************************
 * Name: virtio_net_recv
 ****************************************************************************/

static netpkt_t *virtio_net_recv(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;
  FAR struct virtqueue *vq = priv->vdev->vrings_info[VIRTIO_NET_RX].vq;
  FAR netpkt_t *pkt;
  irqstate_t flags;
  uint32_t len;

  /* Fill the free Netpkt RX buffer to the RX virtqueue */

  virtio_net_rxfill(dev);

  /* Get received buffer form RX virtqueue */

  flags = spin_lock_irqsave(&priv->lock[VIRTIO_NET_RX]);
  pkt = virtqueue_get_buffer(vq, &len, NULL);
  if (pkt == NULL)
    {
      /* If we have no buffer left, enable RX callback. */

      if (virtqueue_enable_cb(vq))
        {
          /* A buffer was received before the callback was enabled */

          virtqueue_disable_cb(vq);
          pkt = virtqueue_get_buffer(vq, &len, NULL);
        }
    }

  spin_unlock_irqrestore(&priv->lock[VIRTIO_NET_RX], flags);

  if (pkt == NULL)
    {
      vrtinfo("get NULL buffer\n");
      return NULL;
    }

  /* One RX buffer left the virtqueue; allow rxfill to replenish it. */

  priv->rxnum--;

  /* Set the received pkt length */

  netpkt_setdatalen(dev, pkt, len - priv->hdrsize);
  vrtinfo("Recv, pkt=%p, len=%" PRIu32 "\n", pkt, len);

#ifdef CONFIG_NETDEV_ETHTOOL_IOCTL

  /* Software channel gating on RX: when the channel has been disabled via
   * ethtool, drop the frame so the off state has an observable effect.
   *
   * Handle one frame per call and return NULL on a drop, the same way
   * e1000/igb/igc report a discarded frame.  Looping for the next frame
   * instead would let a peer keep this call busy for as long as it keeps
   * sending, because rxfill() replenishes every dropped buffer, so the
   * virtqueue never runs dry.
   *
   * Re-arm the RX callback as the empty-queue path above does, since the
   * upper half ends its receive() loop on this NULL.  If frames arrived
   * before the callback was enabled, no new notification is due for them;
   * disable the callback again and ask the upper half to poll once more.
   * netdev_lower_rxready() dispatches through either the work queue or the
   * dedicated RX thread according to the configured receive mode.
   */

  if (priv->chns_map == 0)
    {
      netpkt_free(dev, pkt, NETPKT_RX);

      if (virtqueue_enable_cb_lock(vq, &priv->lock[VIRTIO_NET_RX]))
        {
          virtqueue_disable_cb_lock(vq, &priv->lock[VIRTIO_NET_RX]);
          netdev_lower_rxready(dev);
        }

      return NULL;
    }
#endif

  return pkt;
}

#ifdef CONFIG_NET_MCASTGROUP
/****************************************************************************
 * Name: virtio_net_addmac
 ****************************************************************************/

static int virtio_net_addmac(FAR struct netdev_lowerhalf_s *dev,
                             FAR const uint8_t *mac)
{
  return -ENOSYS;
}

/****************************************************************************
 * Name: virtio_net_rmmac
 ****************************************************************************/

static int virtio_net_rmmac(FAR struct netdev_lowerhalf_s *dev,
                            FAR const uint8_t *mac)
{
  return -ENOSYS;
}
#endif

#ifdef CONFIG_NETDEV_IOCTL
/****************************************************************************
 * Name: virtio_net_ioctl
 ****************************************************************************/

static int virtio_net_ioctl(FAR struct netdev_lowerhalf_s *dev,
                            int cmd, unsigned long arg)
{
  return -ENOTTY;
}
#endif

#ifdef CONFIG_NETDEV_ETHTOOL_IOCTL
/****************************************************************************
 * Name: virtio_net_getchns
 *
 * Description:
 *   Get the enabled combined channel bitmap.
 *
 * Input Parameters:
 *   dev  - The netdev lower half.
 *   chns - Channel information to fill in.
 *
 * Returned Value:
 *   OK on success; negated errno on failure.
 *
 ****************************************************************************/

static int virtio_net_getchns(FAR struct netdev_lowerhalf_s *dev,
                              FAR struct ethtool_chns2 *chns)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;

  /* This is a combined-only model.  Clear the standalone RX/TX maps so a
   * caller that reuses the same ethtool_chns2 buffer for a subsequent
   * set_channels2() does not carry stale non-zero rx/tx bits, which
   * virtio_net_setchns() would reject with -EINVAL.
   */

  chns->rx_chns_map       = 0;
  chns->tx_chns_map       = 0;
  chns->combined_chns_map = priv->chns_map;
  return OK;
}

/****************************************************************************
 * Name: virtio_net_setchns
 *
 * Description:
 *   Set the enabled combined channel bitmap.  Only channel 0 exists, so
 *   bit 0 turns the single queue pair on or off; the bitmap drives the
 *   software gating in the TX/RX paths.
 *
 * Input Parameters:
 *   dev  - The netdev lower half.
 *   chns - Channel information with the requested bitmap.
 *
 * Returned Value:
 *   OK on success; negated errno on failure.
 *
 ****************************************************************************/

static int virtio_net_setchns(FAR struct netdev_lowerhalf_s *dev,
                              FAR struct ethtool_chns2 *chns)
{
  FAR struct virtio_net_priv_s *priv = (FAR struct virtio_net_priv_s *)dev;

  /* Reject the request while the interface is down.  The bitmap only takes
   * effect on the TX/RX paths, which are idle in that state, so accepting it
   * would silently defer the change to the next ifup.
   */

  if (!IFF_IS_UP(dev->netdev.d_flags))
    {
      vrterr("ERROR: interface is down!\n");
      return -ENETDOWN;
    }

  if ((chns->combined_chns_map & ~VIRTIO_NET_CHN_MAP_MASK) != 0)
    {
      vrterr("ERROR: channel map out of range!\n");
      return -ECHRNG;
    }

  /* Channels are modeled as combined only; there are no standalone RX or TX
   * channels, so a request carrying those maps cannot be honored.  Reject it
   * instead of reporting success for work that was not done.  A zero
   * combined map is valid: it turns every channel off.
   */

  if (chns->rx_chns_map != 0 || chns->tx_chns_map != 0)
    {
      vrterr("ERROR: only combined channels are supported!\n");
      return -EINVAL;
    }

  priv->chns_map = chns->combined_chns_map;
  return OK;
}
#endif

/****************************************************************************
 * Name: virtio_net_rxready
 ****************************************************************************/

static void virtio_net_rxready(FAR struct virtqueue *vq)
{
  FAR struct virtio_net_priv_s *priv = vq->vq_dev->priv;

  virtqueue_disable_cb_lock(vq, &priv->lock[VIRTIO_NET_RX]);
  netdev_lower_rxready((FAR struct netdev_lowerhalf_s *)priv);
}

/****************************************************************************
 * Name: virtio_net_txdone
 ****************************************************************************/

static void virtio_net_txdone(FAR struct virtqueue *vq)
{
  FAR struct virtio_net_priv_s *priv = vq->vq_dev->priv;

  virtqueue_disable_cb_lock(vq, &priv->lock[VIRTIO_NET_TX]);
  virtio_net_txfree((FAR struct netdev_lowerhalf_s *)priv);
  netdev_lower_txdone((FAR struct netdev_lowerhalf_s *)priv);
}

/****************************************************************************
 * Name: virtio_net_init
 ****************************************************************************/

static int virtio_net_init(FAR struct virtio_net_priv_s *priv,
                           FAR struct virtio_device *vdev)
{
  FAR const char *vqnames[VIRTIO_NET_NUM];
  vq_callback callbacks[VIRTIO_NET_NUM];
  int ret;

  spin_lock_init(&priv->lock[VIRTIO_NET_RX]);
  spin_lock_init(&priv->lock[VIRTIO_NET_TX]);
  priv->vdev = vdev;
  vdev->priv = priv;

  /* Initialize the virtio device */

  virtio_set_status(vdev, VIRTIO_CONFIG_STATUS_DRIVER);
  virtio_negotiate_features(vdev, (1UL << VIRTIO_NET_F_MAC) |
                                  (1UL << VIRTIO_F_ANY_LAYOUT), NULL);
  virtio_set_status(vdev, VIRTIO_CONFIG_FEATURES_OK);

  priv->hdrsize = virtio_has_feature(vdev, VIRTIO_F_VERSION_1) ?
                  VIRTIO_NET_HDRSIZE : VIRTIO_NET_HDRSIZE_LEGACY;

  vqnames[VIRTIO_NET_RX]   = "virtio_net_rx";
  vqnames[VIRTIO_NET_TX]   = "virtio_net_tx";
  callbacks[VIRTIO_NET_RX] = virtio_net_rxready;
  callbacks[VIRTIO_NET_TX] = virtio_net_txdone;
  ret = virtio_create_virtqueues(vdev, 0, VIRTIO_NET_NUM, vqnames,
                                 callbacks, NULL);
  if (ret < 0)
    {
      vrterr("virtio_device_create_virtqueue failed, ret=%d\n", ret);
      return ret;
    }

  virtio_set_status(vdev, VIRTIO_CONFIG_STATUS_DRIVER_OK);

#if CONFIG_DRIVERS_VIRTIO_NET_BUFNUM > 0
  priv->bufnum = CONFIG_DRIVERS_VIRTIO_NET_BUFNUM;
#else
  /* Calculate the virtio network buffer number:
   * 1/4 for the TX netpkts, 1/4 for the RX netpkts.
   */

  priv->bufnum = CONFIG_IOB_NBUFFERS / VIRTIO_NET_MAX_NIOB / 4;
#endif
  priv->bufnum = MIN(vdev->vrings_info[VIRTIO_NET_RX].info.num_descs /
                     (VIRTIO_NET_MAX_NIOB + 1), priv->bufnum);
  priv->bufnum = MIN(vdev->vrings_info[VIRTIO_NET_TX].info.num_descs /
                     (VIRTIO_NET_MAX_NIOB + 1), priv->bufnum);
  return OK;
}

static void virtio_net_set_macaddr(FAR struct virtio_net_priv_s *priv)
{
  FAR struct net_driver_s *dev =
                   &((FAR struct netdev_lowerhalf_s *)&priv->lower)->netdev;
  FAR struct virtio_device *vdev = priv->vdev;
  FAR uint8_t *mac = dev->d_mac.ether.ether_addr_octet;

  if (virtio_has_feature(vdev, VIRTIO_NET_F_MAC))
    {
      virtio_read_config_bytes(vdev,
                               offsetof(struct virtio_net_config_s, mac),
                               mac, IFHWADDRLEN);
    }
  else
    {
      /* Assign a random locally-created MAC address.
       *
       * TODO:  The generated MAC address should be checked to see if it
       *        conflicts with something else on the network.
       */

      mac[0] = 0x42;
      arc4random_buf(mac + 1, 5);
    }
}

/****************************************************************************
 * Name: virtio_net_probe
 ****************************************************************************/

static int virtio_net_probe(FAR struct virtio_device *vdev)
{
  FAR struct netdev_lowerhalf_s *netdev;
  FAR struct virtio_net_priv_s *priv;
  int ret;

  priv = kmm_zalloc(sizeof(*priv));
  if (priv == NULL)
    {
      vrterr("Virtio net driver priv alloc failed\n");
      return -ENOMEM;
    }

  ret = virtio_net_init(priv, vdev);
  if (ret < 0)
    {
      vrterr("virtio_net_init failed, ret=%d\n", ret);
      goto err_with_priv;
    }

  /* Initialize the netdev lower half */

  netdev = (FAR struct netdev_lowerhalf_s *)priv;
  netdev->ops = &g_virtio_net_ops;
  netdev->netdev.d_llguardsize = priv->hdrsize;

#ifdef CONFIG_NETDEV_ETHTOOL_IOCTL
  netdev->eth_ops = &g_virtio_net_eth_ops;
  priv->chns_map = VIRTIO_NET_CHN_MAP_DEFAULT;
#endif

#ifdef CONFIG_DRIVERS_WIFI_SIM
  /* If the WiFi interfaces has reached the setting value,
   * no more WiFi interfaces will be created.
   */

  if (g_netdev_num < CONFIG_WIFI_SIM_NUMBER)
    {
      ret = wifi_sim_init(&priv->lower);
      if (ret < 0)
        {
          goto err_with_virtqueues;
        }
    }

#endif

  /* Register the net device */

  ret = netdev_lower_register(netdev,
#ifdef CONFIG_DRIVERS_WIFI_SIM
                              g_netdev_num++ < CONFIG_WIFI_SIM_NUMBER ?
                              NET_LL_IEEE80211 : NET_LL_ETHERNET
#else
                              NET_LL_ETHERNET
#endif
                              );
  if (ret < 0)
    {
      vrterr("netdev_lower_register failed, ret=%d\n", ret);
#ifdef CONFIG_DRIVERS_WIFI_SIM
      wifi_sim_remove(&priv->lower);
      g_netdev_num--;
#endif
      goto err_with_virtqueues;
    }

  virtio_net_set_macaddr(priv);

  return ret;

err_with_virtqueues:
  virtio_reset_device(vdev);
  virtio_delete_virtqueues(vdev);
err_with_priv:
  kmm_free(priv);
  return ret;
}

/****************************************************************************
 * Name: virtio_net_remove
 ****************************************************************************/

static void virtio_net_remove(FAR struct virtio_device *vdev)
{
  FAR struct virtio_net_priv_s *priv = vdev->priv;

  netdev_lower_unregister((FAR struct netdev_lowerhalf_s *)priv);
  virtio_reset_device(vdev);
  virtio_net_free_vq_buffers(vdev);
  virtio_delete_virtqueues(vdev);
#ifdef CONFIG_DRIVERS_WIFI_SIM
  g_netdev_num--;
  wifi_sim_remove(&priv->lower);
#endif
  kmm_free(priv);
}

/****************************************************************************
 * Name: virtio_net_dump
 ****************************************************************************/

static void virtio_net_dump(FAR struct virtio_device *vdev)
{
  FAR struct virtio_net_priv_s *priv = vdev->priv;
  FAR struct netdev_lowerhalf_s *netdev =
    (FAR struct netdev_lowerhalf_s *)&priv->lower;
  FAR struct net_driver_s *dev = &netdev->netdev;
  FAR uint8_t *mac = dev->d_mac.ether.ether_addr_octet;

  _emerg("    name=%s, mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
         dev->d_ifname, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  _emerg("    bufnum=%d, iob_free=%d"
#ifdef CONFIG_NET_IPv4
         ", ipv4=%u.%u.%u.%u"
#endif
#ifdef CONFIG_NET_IPv6
         ", ipv6=%04x:%04x:%04x:%04x:%04x:%04x:%04x:%04x"
#endif
         "\n",
         priv->bufnum, iob_navail(false)
#ifdef CONFIG_NET_IPv4
         , ip4_addr1(dev->d_ipaddr), ip4_addr2(dev->d_ipaddr),
         ip4_addr3(dev->d_ipaddr), ip4_addr4(dev->d_ipaddr)
#endif
#ifdef CONFIG_NET_IPv6
         , dev->d_ipv6addr[0], dev->d_ipv6addr[1],
         dev->d_ipv6addr[2], dev->d_ipv6addr[3],
         dev->d_ipv6addr[4], dev->d_ipv6addr[5],
         dev->d_ipv6addr[6], dev->d_ipv6addr[7]
#endif
         );
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: virtio_register_net_driver
 ****************************************************************************/

int virtio_register_net_driver(void)
{
  return virtio_register_driver(&g_virtio_net_driver);
}
