/****************************************************************************
 * drivers/syslog/syslog_netdev.c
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

#include <sys/param.h>
#include <string.h>

#include <nuttx/init.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netpoll.h>
#include <nuttx/spinlock.h>
#include <nuttx/syslog/syslog_netdev.h>
#include <nuttx/wqueue.h>

/****************************************************************************
 * Pre-processor definitions
 ****************************************************************************/

#define SYSLOG_NETDEV_WORK_DELAY MSEC2TICK(CONFIG_SYSLOG_NETDEV_WORK_DELAY)

/* The number of full packets that can wait for the work.  Output that
 * does not fit in them is dropped.
 */

#define SYSLOG_NETDEV_NTXQ       2

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct syslog_netdev_s
{
  spinlock_t       lock;    /* Protects pkt, next, txq and ntxq */
  FAR netpkt_t    *pkt;     /* Packet being filled */
  size_t           next;    /* The next index (where data is added) */
  size_t           ntxq;    /* Number of full packets in txq */
  FAR netpkt_t    *txq[SYSLOG_NETDEV_NTXQ];
  struct work_s    work;    /* Used for deferred send */
  struct netpoll_s np;      /* Netpoll */
  bool             bound;   /* Netpoll is bound to a device */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct syslog_netdev_s g_syslog_netdev =
{
  .lock = SP_UNLOCKED
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: syslog_netdev_newpkt
 *
 * Description:
 *   Put the full packet in the send queue and start a new packet.  The
 *   caller holds priv->lock.  This does not call the driver, so it can run
 *   in any context.
 *
 * Returned Value:
 *   true if there is a new packet, false if the queue is full or no
 *   packet can be allocated.
 *
 ****************************************************************************/

static bool syslog_netdev_newpkt(FAR struct syslog_netdev_s *priv)
{
  FAR netpkt_t *pkt;

  if (priv->pkt != NULL && priv->ntxq >= SYSLOG_NETDEV_NTXQ)
    {
      return false;
    }

  pkt = netpkt_alloc(priv->np.lower, NETPKT_TX);
  if (pkt == NULL)
    {
      return false;
    }

  netpkt_setdatalen(priv->np.lower, pkt, priv->np.hdrlen);

  if (priv->pkt != NULL)
    {
      priv->txq[priv->ntxq++] = priv->pkt;
    }

  priv->pkt  = pkt;
  priv->next = 0;
  return true;
}

/****************************************************************************
 * Name: syslog_netdev_refill
 *
 * Description:
 *   Allocate a packet for syslog_netdev_write() if there is none.  The
 *   allocation can call the driver's txpoll(), so the caller holds
 *   netdev_lock().
 *
 ****************************************************************************/

static void syslog_netdev_refill(FAR struct syslog_netdev_s *priv)
{
  FAR netpkt_t *pkt;
  irqstate_t    flags;

  if (priv->pkt != NULL)
    {
      return;
    }

  pkt = netpoll_udp_pkt_alloc(&priv->np);
  if (pkt == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&priv->lock);
  if (priv->pkt == NULL)
    {
      priv->pkt  = pkt;
      priv->next = 0;
      pkt        = NULL;
    }

  spin_unlock_irqrestore(&priv->lock, flags);

  if (pkt != NULL)
    {
      netpkt_free(priv->np.lower, pkt, NETPKT_TX);
    }
}

/****************************************************************************
 * Name: syslog_netdev_transfer
 *
 * Description:
 *   Send the queued packets and the packet being filled, then allocate a
 *   new packet.  A packet that the driver refuses, for example because
 *   the interface is down, is freed.  The caller holds netdev_lock(), as
 *   netpoll_udp_pkt_send() requires, except on the panic path.
 *
 ****************************************************************************/

static void syslog_netdev_transfer(FAR struct syslog_netdev_s *priv)
{
  FAR netpkt_t *pkts[SYSLOG_NETDEV_NTXQ + 1];
  irqstate_t    flags;
  size_t        npkts;
  size_t        i;

  /* Detach the packets, so they are sent without priv->lock */

  flags = spin_lock_irqsave(&priv->lock);

  npkts = priv->ntxq;
  memcpy(pkts, priv->txq, npkts * sizeof(pkts[0]));
  priv->ntxq = 0;

  if (priv->pkt != NULL && priv->next > 0)
    {
      pkts[npkts++] = priv->pkt;
      priv->pkt     = NULL;
      priv->next    = 0;
    }

  spin_unlock_irqrestore(&priv->lock, flags);

  for (i = 0; i < npkts; i++)
    {
      if (netpoll_udp_pkt_send(&priv->np, pkts[i]) < 0)
        {
          netpkt_free(priv->np.lower, pkts[i], NETPKT_TX);
        }
    }

  syslog_netdev_refill(priv);
}

/****************************************************************************
 * Name: syslog_netdev_work
 *
 * Description:
 *   Send the buffered output.  The driver's transmit() is called with
 *   netdev_lock() held, the same lock the upper half holds when it calls
 *   transmit(), so the two never run in the driver at the same time.
 *
 ****************************************************************************/

static void syslog_netdev_work(FAR void *arg)
{
  FAR struct syslog_netdev_s *priv = arg;
  FAR struct net_driver_s    *dev  = &priv->np.lower->netdev;

  netdev_lock(dev);
  syslog_netdev_transfer(priv);
  netdev_unlock(dev);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: syslog_netdev_putc
 ****************************************************************************/

int syslog_netdev_putc(FAR syslog_channel_t *channel, int ch)
{
  char tmp = ch;

  syslog_netdev_write(channel, &tmp, 1);
  return ch;
}

/****************************************************************************
 * Name: syslog_netdev_flush
 *
 * Description:
 *   Send the buffered output at once.  On the panic path the work does
 *   not run anymore, so send here.
 *
 ****************************************************************************/

int syslog_netdev_flush(FAR syslog_channel_t *channel)
{
  FAR struct syslog_netdev_s *priv = &g_syslog_netdev;

  if (!priv->bound)
    {
      return OK;
    }

  if (OSINIT_IS_PANIC())
    {
      syslog_netdev_transfer(priv);
    }
  else
    {
      work_queue(HPWORK, &priv->work, syslog_netdev_work, priv, 0);
    }

  return OK;
}

/****************************************************************************
 * Name: syslog_netdev_write
 *
 * Description:
 *   Copy the data to the packet being filled.  This can be called from
 *   any context, also with netdev_lock() held or from an interrupt
 *   handler, so it never calls the driver: the work sends the packets.
 *   Data longer than one packet goes in more packets.  When the send
 *   queue is full, the rest of the data is dropped.
 *
 ****************************************************************************/

ssize_t syslog_netdev_write(FAR syslog_channel_t *channel,
                            FAR const char *buffer, size_t buflen)
{
  FAR struct syslog_netdev_s *priv     = &g_syslog_netdev;
  clock_t                     delay    = SYSLOG_NETDEV_WORK_DELAY;
  size_t                      nwritten = 0;
  size_t                      maxlen;
  size_t                      len;
  irqstate_t                  flags;

  flags = spin_lock_irqsave(&priv->lock);

  /* Ignore data if device is not ready */

  if (!priv->bound || buflen == 0)
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return buflen;
    }

  maxlen = netpoll_get_maxlen(&priv->np);

  while (nwritten < buflen)
    {
      if (priv->pkt == NULL || priv->next >= maxlen)
        {
          if (OSINIT_IS_PANIC())
            {
              /* The work does not run anymore, send at once */

              spin_unlock_irqrestore(&priv->lock, flags);
              syslog_netdev_transfer(priv);
              flags = spin_lock_irqsave(&priv->lock);
            }
          else if (!syslog_netdev_newpkt(priv))
            {
              break;
            }

          if (priv->pkt == NULL)
            {
              break;
            }
        }

      len = MIN(buflen - nwritten, maxlen - priv->next);
      if (netpoll_pkt_copy(&priv->np, priv->pkt, buffer + nwritten, len,
                           priv->next) < 0)
        {
          /* Out of IOBs: drop the data, and trim what was partly copied */

          netpkt_setdatalen(priv->np.lower, priv->pkt,
                            priv->np.hdrlen + priv->next);
          break;
        }

      priv->next += len;
      nwritten   += len;
    }

  /* Start work immediately when a packet is full, data was dropped, or
   * the packet is more than 75% full.
   */

  if (priv->ntxq > 0 || nwritten < buflen ||
      maxlen - priv->next < maxlen / 4)
    {
      delay = 0;
    }

  spin_unlock_irqrestore(&priv->lock, flags);

  if (!OSINIT_IS_PANIC() && (delay == 0 || work_available(&priv->work)))
    {
      work_queue(HPWORK, &priv->work, syslog_netdev_work, priv, delay);
    }

  return buflen;
}

/****************************************************************************
 * Name: syslog_netdev_init
 *
 * Description:
 *   Register a NETDEV syslog channel
 *
 * Input Parameters:
 *   dev - The lower half device driver structure to be registered.
 *
 * Returned Value:
 *   Zero on success. A negated errno value is returned on a failure.
 *
 ****************************************************************************/

int syslog_netdev_init(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct syslog_netdev_s *priv = &g_syslog_netdev;
  FAR netpkt_t               *pkt;
  irqstate_t                  flags;
  int                         ret;

  /* Bind only once: ifup calls this again after every ifdown, and the
   * packet with the buffered output stays valid.
   */

  if (priv->bound)
    {
      return priv->np.lower == dev ? OK : -EBUSY;
    }

  /* Initialize netpoll */

  ret = netpoll_udp_init(&priv->np, dev,
                         CONFIG_SYSLOG_NETDEV_PORT,
                         CONFIG_SYSLOG_NETDEV_IPADDR,
                         CONFIG_SYSLOG_NETDEV_PORT,
                         CONFIG_SYSLOG_NETDEV_MAC);
  if (ret < 0)
    {
      return ret;
    }

  /* Allocate packet */

  pkt = netpoll_udp_pkt_alloc(&priv->np);

  flags = spin_lock_irqsave(&priv->lock);
  priv->pkt   = pkt;
  priv->next  = 0;
  priv->bound = true;
  spin_unlock_irqrestore(&priv->lock, flags);

  return OK;
}
