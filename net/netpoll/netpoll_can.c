/****************************************************************************
 * net/netpoll/netpoll_can.c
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
#include <stddef.h>
#include <string.h>

#include <nuttx/init.h>
#include <nuttx/mutex.h>
#include <nuttx/net/netpoll.h>
#include <nuttx/net/can.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* `struct can_frame` and `struct canfd_frame` share the same 8-byte header
 * layout before data[]. netpoll reserves this many bytes at the front of
 * each packet via np->hdrlen so the header can be written in place
 * without touching the IOB guard space.
 */

#define CAN_HDR_SIZE offsetof(struct can_frame, data)

/* How many times to retry a frame the driver refuses with -EBUSY */

#define NETPOLL_CAN_TX_RETRY 8

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int netpoll_can_pkt_send(FAR struct netpoll_s *np, FAR netpkt_t *pkt,
                                canid_t can_id)
{
  FAR struct netdev_lowerhalf_s *lower = np->lower;
#ifdef CONFIG_NET_CAN_CANFD
  FAR struct canfd_frame        *frame;
  uint8_t                        wirelen;
#else
  FAR struct can_frame          *frame;
#endif
  uint8_t                        dlc;
  int                            retry;
  int                            ret;

  /* netpoll_queue_copyin reserves CAN_HDR_SIZE bytes at the front of each
   * queue entry (np->hdrlen == CAN_HDR_SIZE). The payload then sits at
   * io_data[io_offset + CAN_HDR_SIZE], so the total content length is
   * hdrlen + payload and dlc is simply io_pktlen - CAN_HDR_SIZE.
   */

  dlc = pkt->io_pktlen - CAN_HDR_SIZE;

#ifdef CONFIG_NET_CAN_CANFD
  frame = (FAR struct canfd_frame *)(pkt->io_data + pkt->io_offset);
  frame->can_id = can_id;
  frame->len    = dlc;
  frame->flags  = CANFD_FDF;
  frame->__res0 = 0;
  frame->__res1 = 0;

  wirelen = can_dlc2bytes(can_bytes2dlc(dlc));
  if (wirelen > dlc)
    {
      memset(&frame->data[dlc], 0, wirelen - dlc);
    }

  netpkt_setdatalen(lower, pkt, sizeof(struct canfd_frame));
#else
  frame = (FAR struct can_frame *)(pkt->io_data + pkt->io_offset);
  frame->can_id  = can_id;
  frame->can_dlc = dlc;
  frame->__pad   = 0;
  frame->__res0  = 0;
  frame->__res1  = 0;

  netpkt_setdatalen(lower, pkt, sizeof(struct can_frame));
#endif

  NETDEV_TXPACKETS(&lower->netdev);

  /* A full device refuses the frame with -EBUSY without consuming it:
   * release the finished transmissions and try again.
   */

  for (retry = 0; ; retry++)
    {
      ret = lower->ops->transmit(lower, pkt);
      if (ret != -EBUSY || retry >= NETPOLL_CAN_TX_RETRY)
        {
          break;
        }

      lower->ops->poll(lower, NETPKT_TX);
    }

  if (ret < 0)
    {
      NETDEV_TXERRORS(&lower->netdev);
      return ret;
    }

  NETDEV_TXDONE(&lower->netdev);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netpoll_can_init
 *
 * Description:
 *   Initialize netpoll with CAN.
 *
 * Input Parameters:
 *   np      - pointer to netpoll data
 *   lower   - pointer to netdev lower
 *   srcport - CAN ID used as source identifier
 *
 * Returned Value:
 *   Returns OK on success
 *
 ****************************************************************************/

int netpoll_can_init(FAR struct netpoll_s *np,
                     FAR struct netdev_lowerhalf_s *lower,
                     uint16_t srcport)
{
  if (lower->ops->poll == NULL)
    {
      return -EINVAL;
    }

  memset(np, 0, sizeof(struct netpoll_s));

  /* Parameters */

  np->srcport = srcport;

  /* Reserve CAN_HDR_SIZE bytes at the front of each queue entry so the
   * frame header can be written in place at io_data[io_offset].  maxlen
   * is the per-frame payload capacity (8 for classic CAN, 64 for CAN-FD);
   * NETDEV_PKTSIZE equals sizeof(can_frame) or sizeof(canfd_frame).
   */

  np->hdrlen = CAN_HDR_SIZE;
  np->maxlen = NETDEV_PKTSIZE(&lower->netdev) - CAN_HDR_SIZE;

  /* Set lower last */

  np->lower = lower;

  return OK;
}

/****************************************************************************
 * Name: netpoll_can_queue_send
 *
 * Description:
 *   Send all queued packets as CAN packets with netpoll.
 *
 *   Each queue entry holds a reserved CAN_HDR_SIZE-byte header slot
 *   followed by the payload. This function fills the header in place at
 *   io_data[io_offset] and hands the packet to the lower half.
 *
 *   CAN FD or classic CAN frames are emitted depending on whether
 *   CONFIG_NET_CAN_CANFD is enabled at compile time.
 *
 * Input Parameters:
 *   np  - pointer to netpoll data
 *   pktq - packet queue to send
 *
 * Returned Value:
 *   On success or partial transmit, returns the cumulative wire-byte count
 *   (sum of pkt->io_pktlen) of packets actually handed to the lower-half
 *   transmit().  On a transmit() failure midway through the queue, the
 *   already-transmitted prefix is reported and the remaining tail is
 *   freed.  A negative errno is only returned when no packet was
 *   transmitted at all (e.g. -ENODEV when the device is not running, or
 *   the first transmit() call failed).  The caller never has to free
 *   pktq; ownership is consumed on every path.
 *
 ****************************************************************************/

ssize_t netpoll_can_queue_send(FAR struct netpoll_s *np,
                               FAR netpkt_queue_t *pktq)
{
  FAR struct netdev_lowerhalf_s *lower = np->lower;
  FAR netpkt_t                  *pkt;
  canid_t                        can_id;
  ssize_t                        ret = 0;

  /* Same as netpoll_udp_pkt_send(): the caller holds netdev_lock(),
   * except on the final panic path.
   */

  DEBUGASSERT(OSINIT_IS_PANIC() ||
              nxrmutex_is_hold(&lower->netdev.d_lock));

  /* Don't send data if device is not ready */

  if (!IFF_IS_RUNNING(lower->netdev.d_flags))
    {
      iob_free_queue(pktq);
      return -ENODEV;
    }

  /* Fill CAN ID field */

  can_id = np->srcport;
#ifdef CONFIG_NET_CAN_EXTID
  can_id |= CAN_EFF_FLAG;
#endif

  while ((pkt = iob_remove_queue(pktq)) != NULL)
    {
      size_t pktlen = pkt->io_pktlen;
      int err = netpoll_can_pkt_send(np, pkt, can_id);

      if (err < 0)
        {
          netpkt_free(lower, pkt, NETPKT_TX);
          iob_free_queue(pktq);

          /* Preserve the original errno when nothing has been sent yet
           * so the caller can distinguish device errors; otherwise
           * report the already-transmitted prefix as a partial accept.
           */

          return ret > 0 ? ret : err;
        }

      ret += pktlen - np->hdrlen;
    }

  return ret;
}

/****************************************************************************
 * Name: netpoll_can_send
 *
 * Description:
 *   Send CAN packet with netpoll.
 *
 * Input Parameters:
 *   np  - pointer to netpoll data
 *   buf - data to send
 *   len - length of data to send
 *
 * Returned Value:
 *   On success or partial transmit, returns the cumulative payload byte
 *   count actually handed to the lower-half transmit().  A negative errno
 *   is only returned when no payload was transmitted at all.
 *
 ****************************************************************************/

ssize_t netpoll_can_send(FAR struct netpoll_s *np, FAR const void *buf,
                         size_t len)
{
  netpkt_queue_t pktq;
  int            ret;

  /* Snapshot source buffer into queued packets first, then transmit.
   * This avoids source-buffer mutation while TX is in progress.
   */

  IOB_QINIT(&pktq);

  ret = netpoll_queue_copyin(np, &pktq, buf, len);
  if (ret < 0)
    {
      iob_free_queue(&pktq);
      return ret;
    }

  return netpoll_can_queue_send(np, &pktq);
}
