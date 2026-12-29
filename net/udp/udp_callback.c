/****************************************************************************
 * net/udp/udp_callback.c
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
#if defined(CONFIG_NET) && defined(CONFIG_NET_UDP)

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <nuttx/debug.h>
#include <sys/time.h>

#include <nuttx/mm/iob.h>
#include <nuttx/net/netconfig.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/netstats.h>
#include <nuttx/net/udp.h>

#include "devif/devif.h"
#include "udp/udp.h"
#include "utils/utils.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: udp_readahead_full
 *
 * Description:
 *   Check if the read-ahead of the connection has no room for one more
 *   datagram.  The first datagram always has room.
 *
 *   A socket that nobody reads must not take the IOBs of all others.  So
 *   the IOBs in its read-ahead can only be as many as the ones that stay
 *   free: one socket gets at most a half of them, two sockets a third each,
 *   and there is always room for others, such as a TCP connection.
 *
 * Assumptions:
 *   The connection is locked.
 *
 ****************************************************************************/

static bool udp_readahead_full(FAR struct udp_conn_s *conn,
                               FAR struct iob_s *iob)
{
  if (conn->readahead == NULL)
    {
      return false;
    }

#if CONFIG_NET_RECV_BUFSIZE > 0
  if (conn->readahead->io_pktlen > conn->sconn.s_rcvbufs)
    {
      return true;
    }
#endif

  /* Count IOBs and not bytes: a short datagram can take a whole IOB */

  return iob_count(conn->readahead) + iob_count(iob) > iob_navail(true);
}

/****************************************************************************
 * Name: udp_datahandler
 *
 * Description:
 *   Handle the receipt of UDP data by adding the newly received packet to
 *   the UDP read-ahead buffer.
 *
 ****************************************************************************/

static uint16_t udp_datahandler(FAR struct net_driver_s *dev,
                                FAR struct udp_conn_s *conn,
                                FAR uint8_t *buffer, uint16_t buflen)
{
  struct udp_srcaddr_s src_addr;
  FAR struct iob_s *iob;
  int ret;

  uint8_t src_addr_size;
  uint8_t meta[UDP_READAHEAD_META_SIZE];
  int offset;
  int pos;

  conn_lock(&conn->sconn);
  if (udp_readahead_full(conn, dev->d_iob))
    {
      /* The read-ahead buffer is full, drop the datagram. */

      ninfo("Dropped %d bytes\n", dev->d_len);

#ifdef CONFIG_NET_STATISTICS
      g_netstats.udp.drop++;
#endif

      conn_unlock(&conn->sconn);
      netdev_iob_release(dev);
      return 0;
    }

  iob = dev->d_iob;

#ifdef CONFIG_NET_IPv6
#ifdef CONFIG_NET_IPv4
  if (IFF_IS_IPv6(dev->d_flags))
#endif
    {
      FAR struct udp_hdr_s *udp   = UDPIPv6BUF;
      FAR struct ipv6_hdr_s *ipv6 = IPv6BUF;

      src_addr.sa_family = AF_INET6;
      src_addr.sa_port   = udp->srcport;

      net_ipv6addr_copy(src_addr.sa_addr.in6, ipv6->srcipaddr);

      src_addr_size = UDP_SRCADDR_LEN(in6);
    }
#endif /* CONFIG_NET_IPv6 */

#ifdef CONFIG_NET_IPv4
#ifdef CONFIG_NET_IPv6
  else
#endif
    {
#ifdef CONFIG_NET_IPv6
      /* Hybrid dual-stack IPv6/IPv4 implementations recognize a special
       * class of addresses, the IPv4-mapped IPv6 addresses.
       */

      if (conn->domain == PF_INET6)
        {
          FAR struct udp_hdr_s *udp   = UDPIPv4BUF;
          FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;
          in_addr_t ipv4addr;

          /* Encode the IPv4 address as an IPv4-mapped IPv6 address */

          src_addr.sa_family = AF_INET6;
          src_addr.sa_port   = udp->srcport;

          ipv4addr = net_ip4addr_conv32(ipv4->srcipaddr);
          ip6_map_ipv4addr(ipv4addr, src_addr.sa_addr.in6);

          src_addr_size = UDP_SRCADDR_LEN(in6);
        }
      else
#endif
        {
          FAR struct udp_hdr_s *udp   = UDPIPv4BUF;
          FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;

          src_addr.sa_family = AF_INET;
          src_addr.sa_port   = udp->srcport;

          net_ipv4addr_copy(src_addr.sa_addr.in4,
                            net_ip4addr_conv32(ipv4->srcipaddr));

          src_addr_size = UDP_SRCADDR_LEN(in4);
        }
    }
#endif /* CONFIG_NET_IPv4 */

  /* Copy the meta info into the I/O buffer chain, just before data.
   * Layout: |datalen|ifindex|src_addr_size|src_addr|[timestamp]|data|
   */

  pos = 0;
  memcpy(&meta[pos], &buflen, sizeof(buflen));
  pos += sizeof(buflen);
#ifdef CONFIG_NETDEV_IFINDEX
  meta[pos++] = dev->d_ifindex;
#endif
  meta[pos++] = src_addr_size;

  offset = (dev->d_appdata - iob->io_data) - iob->io_offset;
  offset -= src_addr_size;
  ret = iob_trycopyin(iob, (FAR const uint8_t *)&src_addr, src_addr_size,
                      offset, true);
  if (ret < 0)
    {
      goto errout;
    }

  DEBUGASSERT(pos == UDP_READAHEAD_META_SIZE);
  offset -= sizeof(meta);
  ret = iob_trycopyin(iob, meta, sizeof(meta), offset, true);
  if (ret < 0)
    {
      goto errout;
    }

  /* Reset new offset to point at start point. */

  DEBUGASSERT(iob->io_offset + offset >= 0);
  iob_reserve(iob, iob->io_offset + offset);

  /* Concat the iob to readahead */

  net_iob_concat(&conn->readahead, &iob);
  conn_unlock(&conn->sconn);

#ifdef CONFIG_NET_UDP_NOTIFIER
  ninfo("Buffered %d bytes\n", buflen);

  /* Provided notification(s) that additional UDP read-ahead data is
   * available.
   */

  udp_readahead_signal(conn);
#endif

  netdev_iob_clear(dev);
  return buflen;

errout:
  nerr("ERROR: Failed to queue the I/O buffer chain: %d\n", ret);
  conn_unlock(&conn->sconn);

  netdev_iob_release(dev);
  return 0;
}

/****************************************************************************
 * Name: net_dataevent
 *
 * Description:
 *   Handling the network UDP_NEWDATA event.
 *
 ****************************************************************************/

static inline uint32_t
net_dataevent(FAR struct net_driver_s *dev, FAR struct udp_conn_s *conn,
              uint32_t flags)
{
  uint32_t ret;
  uint8_t *buffer = dev->d_appdata;
  int      buflen = dev->d_len;
  uint16_t recvlen;

  ret = (flags & ~UDP_NEWDATA);

  /* Is there new data?  With non-zero length?  (Certain connection events
   * can have zero-length with UDP_NEWDATA set just to cause an ACK).
   */

  ninfo("No receive on connection\n");

  /* Save as the packet data as in the read-ahead buffer.  NOTE that
   * partial packets will not be buffered.
   */

  recvlen = udp_datahandler(dev, conn, buffer, buflen);
  if (recvlen < buflen)
    {
      /* There is no handler to receive new data and there are no free
       * read-ahead buffers to retain the data -- drop the packet.
       */

      ninfo("Dropped %d bytes\n", dev->d_len);

#ifdef CONFIG_NET_STATISTICS
      g_netstats.udp.drop++;
#endif
    }

  /* In any event, the new data has now been handled */

  dev->d_len = 0;
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: udp_callback
 *
 * Description:
 *   Inform the application holding the UDP socket of a change in state.
 *
 * Returned Value:
 *   OK if packet has been processed, otherwise ERROR.
 *
 * Assumptions:
 *   This function must be called with the network locked.
 *
 ****************************************************************************/

uint32_t udp_callback(FAR struct net_driver_s *dev,
                      FAR struct udp_conn_s *conn, uint32_t flags)
{
  ninfo("flags: %" PRIx32 "\n", flags);

  /* Some sanity checking */

  if (conn)
    {
      /* Perform the callback */

      conn_lock(&conn->sconn);
      flags = devif_conn_event(dev, flags, conn->sconn.s_list);

      if ((flags & UDP_NEWDATA) != 0
#ifdef CONFIG_NET_TIMESTAMP
          && dev->d_iob->io_conn == NULL
#endif
         )
        {
          /* Data was not handled.. dispose of it appropriately */

          flags = net_dataevent(dev, conn, flags);
        }

      conn_unlock(&conn->sconn);
    }

  return flags;
}

/****************************************************************************
 * Name: udp_callback_cleanup
 *
 * Description:
 *   Cleanup data and cb when thread is canceled.
 *
 * Input Parameters:
 *   arg - A pointer with conn and callback struct.
 *
 ****************************************************************************/

void udp_callback_cleanup(FAR void *arg)
{
  FAR struct udp_callback_s *cb = (FAR struct udp_callback_s *)arg;

  nerr("ERROR: pthread is being canceled, need to cleanup cb\n");

  conn_dev_lock(&cb->conn->sconn, cb->dev);
  udp_callback_free(cb->dev, cb->conn, cb->udp_cb);
  if (cb->sem)
    {
      nxsem_destroy(cb->sem);
    }

  conn_dev_unlock(&cb->conn->sconn, cb->dev);
}

#endif /* CONFIG_NET && CONFIG_NET_UDP */
