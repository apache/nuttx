/****************************************************************************
 * net/icmp/icmp_input.c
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
#ifdef CONFIG_NET

#include <stdint.h>
#include <string.h>
#include <nuttx/debug.h>
#include <sys/time.h>

#include <net/if.h>
#include <arpa/inet.h>

#include <nuttx/net/netconfig.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/netstats.h>
#include <nuttx/net/ip.h>

#include "devif/devif.h"
#include "icmp/icmp.h"
#include "utils/utils.h"

#ifdef CONFIG_NET_ICMP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_NET_ICMP_SOCKET

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct icmp_deliver_s
{
  FAR struct net_driver_s *dev; /* Current network device */
  uint16_t iphdrlen;            /* The size of the IPv4 header */
  bool delivered;               /* Whether the message is delivered */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static bool icmp_filter(uint32_t filter, uint8_t type)
{
  if (type < 32)
    {
      return ((1u << type) & filter) != 0;
    }

  /* Do not block unknown ICMP types */

  return 0;
}

/****************************************************************************
 * Name: icmp_datahandler
 *
 * Description:
 *   Handle ICMP echo replies that are not accepted by the application.
 *
 * Input Parameters:
 *   dev    - Device instance only the input packet in d_buf, length = d_len;
 *   conn   - A pointer to the ICMP connection structure
 *   iphdrlen - The size of the IPv4 header
 *
 * Returned Value:
 *   The number of bytes actually buffered is returned.  This will be either
 *   zero or equal to buflen; partial packets are not buffered.
 *
 ****************************************************************************/

static uint16_t icmp_datahandler(FAR struct net_driver_s *dev,
                                 FAR struct icmp_conn_s *conn,
                                 uint16_t iphdrlen)
{
  FAR struct ipv4_hdr_s *ipv4;
  struct sockaddr_in inaddr;
  FAR struct iob_s *iob;
  uint16_t buflen;
  int ret;

  iob = netdev_iob_tryalloc(dev, CONFIG_IOB_BUFSIZE, false);
  if (iob == NULL)
    {
      return -ENOMEM;
    }

  /* Put the IPv4 address at the beginning of the read-ahead buffer */

  ipv4              = IPv4BUF;
  inaddr.sin_family = AF_INET;
  inaddr.sin_port   = 0;

  net_ipv4addr_copy(inaddr.sin_addr.s_addr,
                    net_ip4addr_conv32(ipv4->srcipaddr));
  memset(inaddr.sin_zero, 0, sizeof(inaddr.sin_zero));

  /* Copy the src address info into the front of I/O buffer chain which
   * overwrites the contents of the packet header field.
   */

  memcpy(iob->io_data, &inaddr, sizeof(struct sockaddr_in));

  iob_reserve(iob, sizeof(struct sockaddr_in));

  /* Copy the ICMP message into the I/O buffer chain (without waiting) */

  ret = iob_clone_partial(dev->d_iob, dev->d_iob->io_pktlen,
                          0, iob, 0, true, false);
  if (ret < 0)
    {
      nerr("ERROR: Failed to clone ICMP echo reply IOB: %d\n", ret);
      iob_free_chain(iob);
      return ret;
    }

  buflen = dev->d_len;

  /* Add the new I/O buffer chain to the tail of the read-ahead queue (again
   * without waiting).
   */

  conn_lock(&conn->sconn);
  iob_add_queue(iob, &conn->readahead);
  ninfo("Buffered %d bytes\n", buflen);
  conn_unlock(&conn->sconn);
  return buflen;
}

/****************************************************************************
 * Name: icmp_delivery_callback
 *
 * Description:
 *   Copy the icmp package to the application according to the filter
 *   conditions, but ICMP_ECHO_REPLY is a special message type, if there
 *   is an application waiting, it will also copy.
 *
 * Input Parameters:
 *   conn - A pointer to the ICMP connection structure.
 *   arg - The context information
 *
 ****************************************************************************/

static int icmp_delivery_callback(FAR struct icmp_conn_s *conn,
                                    FAR void *arg)
{
  FAR struct icmp_deliver_s *info = arg;
  FAR struct net_driver_s   *dev  = info->dev;
  FAR struct icmp_hdr_s     *icmp = IPBUF(info->iphdrlen);
  uint16_t                   len  = dev->d_len;

#ifdef CONFIG_NET_IGMP_SOCKET
  /* Raw IPPROTO_IGMP sockets do not receive ICMP packets */

  if (conn->proto != IPPROTO_ICMP)
    {
      return 0;
    }
#endif

  if (icmp_filter(conn->filter, icmp->type) &&
      (icmp->type != ICMP_ECHO_REPLY || conn->id != icmp->id ||
       conn->dev != dev))
    {
      return 0;
    }

  info->delivered = true;
  if (devif_conn_event(dev, ICMP_NEWDATA, conn->sconn.s_list) ==
      ICMP_NEWDATA)
    {
      icmp_datahandler(dev, conn, info->iphdrlen);
    }

  /* A receiver that was waiting marks the packet as consumed by setting
   * d_len to zero.  Restore the length, so that the next socket and the
   * ICMP protocol still get the whole packet.
   */

  dev->d_len = len;
  return 0;
}

/****************************************************************************
 * Name: icmp_deliver
 *
 * Description:
 *   Copy the icmp package to the application according to the filter
 *   conditions, but ICMP_ECHO_REPLY is a special message type, if there
 *   is an application waiting, it will also copy.
 *
 * Input Parameters:
 *   dev - Reference to a device driver structure.
 *   iphdrlen - The size of the IP header.  This may be larger than
 *              IPv4_HDRLEN if IP option are present.
 *
 ****************************************************************************/

static bool icmp_deliver(FAR struct net_driver_s *dev, uint16_t iphdrlen)
{
  struct icmp_deliver_s info;

  info.dev       = dev;
  info.iphdrlen  = iphdrlen;
  info.delivered = false;

  icmp_foreach(icmp_delivery_callback, &info);

  return info.delivered;
}

#ifdef CONFIG_NET_IGMP_SOCKET
/****************************************************************************
 * Name: icmp_igmp_callback
 *
 * Description:
 *   Copy an IGMP packet to one raw IPPROTO_IGMP socket.
 *
 * Input Parameters:
 *   conn - A pointer to the connection structure.
 *   arg - The context information
 *
 ****************************************************************************/

static int icmp_igmp_callback(FAR struct icmp_conn_s *conn, FAR void *arg)
{
  FAR struct icmp_deliver_s *info = arg;
  FAR struct net_driver_s   *dev  = info->dev;
  uint16_t                   len  = dev->d_len;

  if (conn->proto != IPPROTO_IGMP)
    {
      return 0;
    }

  info->delivered = true;
  if (devif_conn_event(dev, ICMP_NEWDATA, conn->sconn.s_list) ==
      ICMP_NEWDATA)
    {
      icmp_datahandler(dev, conn, info->iphdrlen);
    }

  /* A receiver that was waiting marks the packet as consumed.  Restore the
   * length for the next socket and for the IGMP protocol.
   */

  dev->d_len = len;
  return 0;
}
#endif
#endif

/****************************************************************************
 * Name: icmp_timestamp
 *
 * Description:
 *   Return milliseconds since midnight.
 *
 ****************************************************************************/

static uint32_t icmp_timestamp(void)
{
  struct timespec ts;
  uint32_t secs;
  uint32_t msecs;

  nxclock_gettime(CLOCK_REALTIME, &ts);

  /* Get secs since midnight. */

  secs = ts.tv_sec % 86400;

  /* Convert to msecs. */

  msecs = secs * MSEC_PER_SEC;

  /* Convert nsec to msec. */

  msecs += ts.tv_nsec / NSEC_PER_MSEC;

  /* Convert to network byte order. */

  return msecs;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: icmp_igmp_deliver
 *
 * Description:
 *   Copy a received IGMP packet, with its IP header, to every raw
 *   IPPROTO_IGMP socket.  The packet in the device buffer is not changed.
 *
 * Input Parameters:
 *   dev - The device driver structure containing the received IGMP
 *         packet
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IGMP_SOCKET
void icmp_igmp_deliver(FAR struct net_driver_s *dev)
{
  FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;
  struct icmp_deliver_s info;

  info.dev       = dev;
  info.iphdrlen  = (ipv4->vhl & IPv4_HLMASK) << 2;
  info.delivered = false;

  icmp_foreach(icmp_igmp_callback, &info);
}
#endif

/****************************************************************************
 * Name: icmp_input
 *
 * Description:
 *   Handle incoming ICMP input
 *
 * Input Parameters:
 *   dev - The device driver structure containing the received ICMP
 *         packet
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

void icmp_input(FAR struct net_driver_s *dev)
{
  FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;
  FAR struct icmp_hdr_s *icmp;
#ifdef CONFIG_NET_ICMP_CHECKSUMS
  uint16_t csum;
#endif
  /* Get the IP header length (accounting for possible options). */

  uint16_t iphdrlen = (ipv4->vhl & IPv4_HLMASK) << 2;
#ifdef CONFIG_NET_ICMP_SOCKET
  bool delivered = icmp_deliver(dev, iphdrlen);
#endif

#ifdef CONFIG_NET_STATISTICS
  g_netstats.icmp.recv++;
#endif

  /* The ICMP header immediately follows the IP header */

  icmp = IPBUF(iphdrlen);

#ifdef CONFIG_NET_ICMP_CHECKSUMS
  csum = icmp_chksum_iob(dev->d_iob);
  if (csum != 0xffff)
    {
      ninfo("ICMP checksum error\n");
#ifdef CONFIG_NET_STATISTICS
      g_netstats.icmp.csumerr++;
#endif
      goto drop;
    }
#endif

  /* ICMP echo (i.e., ping) processing. This is simple, we only change the
   * ICMP type from ECHO to ECHO_REPLY and adjust the ICMP checksum before
   * we return the packet.
   */

  if (icmp->type == ICMP_ECHO_REQUEST)
    {
      in_addr_t src_ipaddr;
      in_addr_t org_dest;

      /* According to RFC1122 section 3.2.2.6， an ICMP Echo Request
       * which has a broadcast/multicast ip address should be discarded
       */

      src_ipaddr = net_ip4addr_conv32(ipv4->srcipaddr);

      if (net_ipv4addr_cmp(src_ipaddr, INADDR_BROADCAST) ||
          IN_MULTICAST(NTOHL(src_ipaddr)))
        {
          ninfo("ICMP ECHO request from broadcast/multicast address\n");
          goto typeerr;
        }

      /* Change the ICMP type */

      icmp->type = ICMP_ECHO_REPLY;

      /* Swap IP addresses per RFC 792 / RFC 1122 Section 3.2.1.3:
       *   - Unicast destination: reply source MUST be the request's
       *     destination IP (the "specific-destination" of the request).
       *     Required for multi-interface deployments where the request
       *     was destined for an IP assigned to an interface other than
       *     the receiving one.
       *   - Broadcast/multicast destination: reply source MUST be a
       *     unicast address; fall back to the receiving device's
       *     unicast IP since broadcast/multicast addresses are
       *     forbidden as IP source per RFC 1122 Section 3.2.1.3.
       */

      org_dest = net_ip4addr_conv32(ipv4->destipaddr);

      net_ipv4addr_hdrcopy(ipv4->destipaddr, ipv4->srcipaddr);

      if (net_ipv4addr_cmp(org_dest, INADDR_BROADCAST) ||
          netdev_ipv4_is_broadcast(dev, org_dest) ||
          IN_MULTICAST(NTOHL(org_dest)))
        {
          in_addr_t srcaddr =
            netdev_ipv4_srcaddr(dev, net_ip4addr_conv32(ipv4->destipaddr));

          net_ipv4addr_hdrcopy(ipv4->srcipaddr, &srcaddr);
        }
      else
        {
          net_ipv4addr_hdrcopy(ipv4->srcipaddr, &org_dest);
        }

      /* Recalculate the ICMP checksum */

#if 0
      /* Get the IP header length (accounting for possible options). */

      iphdrlen = (ipv4->vhl & IPv4_HLMASK) << 2;

      /* The slow way... sum over the ICMP message */

      icmp->icmpchksum = 0;
      icmp->icmpchksum = ~icmp_chksum(dev,
                                     (((uint16_t)ipv4->len[0] << 8) |
                                       (uint16_t)ipv4->len[1]) - iphdrlen);
      if (icmp->icmpchksum == 0)
        {
          icmp->icmpchksum = 0xffff;
        }
#else
      /* The quick way -- Since only the type has changed, just adjust the
       * checksum for the change of type
       */
#ifdef CONFIG_NET_ICMP_CHECKSUMS
      if (icmp->icmpchksum > HTONS(0xffff - (ICMP_ECHO_REQUEST << 8)))
        {
          icmp->icmpchksum += HTONS(ICMP_ECHO_REQUEST << 8) + 1;
        }
      else
        {
          icmp->icmpchksum += HTONS(ICMP_ECHO_REQUEST << 8);
        }
#else
      icmp->icmpchksum = 0;
#endif

#endif

      ninfo("Outgoing ICMP packet length: %d (%d)\n",
            dev->d_len, (ipv4->len[0] << 8) | ipv4->len[1]);

#ifdef CONFIG_NET_STATISTICS
      g_netstats.icmp.sent++;
      g_netstats.ipv4.sent++;
#endif
    }

#if CONFIG_NET_ICMP_PMTU_ENTRIES > 0
  else if (icmp->type == ICMP_DEST_UNREACHABLE)
    {
      if (icmp->icode == ICMP_FRAG_NEEDED)
        {
          FAR struct icmp_pmtu_entry *entry;
          FAR struct ipv4_hdr_s *inner;
          int mtu;

          mtu = ntohs(icmp->data[0]) << 16 | ntohs(icmp->data[1]);
          if (mtu <= 0)
            {
              goto typeerr;
            }

          inner = (FAR struct ipv4_hdr_s *)(icmp + 1);
          entry = icmpv4_find_pmtu_entry(
                        net_ip4addr_conv32(inner->destipaddr));
          if (entry == NULL)
            {
              icmpv4_add_pmtu_entry(
                net_ip4addr_conv32(inner->destipaddr), mtu);
            }
          else
            {
              entry->pmtu = mtu;
            }

          goto icmp_send_nothing;
        }
      else
        {
          goto typeerr;
        }
    }
#endif
  else if (icmp->type == ICMP_TIMESTAMP_REQUEST)
    {
      uint16_t len = iphdrlen + sizeof(struct icmp_hdr_s) +
                     3 * sizeof(uint32_t);
      uint32_t timestamp;
      FAR uint8_t *buf;
      in_addr_t org_dest;
      in_addr_t srcaddr;

      /* Change the ICMP type */

      icmp->type = ICMP_TIMESTAMP_REPLY;

      /* Swap IP addresses. */

      org_dest = net_ip4addr_conv32(ipv4->destipaddr);
      net_ipv4addr_hdrcopy(ipv4->destipaddr, ipv4->srcipaddr);
      srcaddr = NETDEV_IS_MY_V4ADDR(dev, org_dest) ?
                org_dest :
                netdev_ipv4_srcaddr(dev,
                                    net_ip4addr_conv32(ipv4->destipaddr));
      net_ipv4addr_hdrcopy(ipv4->srcipaddr, &srcaddr);

      ipv4->len[0] = (len >> 8);
      ipv4->len[1] = (len & 0xff);

      ipv4->ipchksum = 0;
#ifdef CONFIG_NET_IPV4_CHECKSUMS
      ipv4->ipchksum = ~ipv4_chksum(ipv4);
#endif

      dev->d_len = len;

      /* Update device buffer length */

      iob_update_pktlen(dev->d_iob, dev->d_len, false);

      /* Set Receive Timestamp and Transmit Timestamp */

      buf = (FAR uint8_t *)(icmp + 1);
      timestamp = htonl(icmp_timestamp());
      memcpy(buf + 4, &timestamp, 4);
      memcpy(buf + 8, &timestamp, 4);

      /* Recalculate the ICMP checksum */

      icmp->icmpchksum = 0;
#ifdef CONFIG_NET_ICMP_CHECKSUMS
      icmp->icmpchksum = ~icmp_chksum_iob(dev->d_iob);
      if (icmp->icmpchksum == 0)
        {
          icmp->icmpchksum = 0xffff;
        }
#endif

      ninfo("Outgoing ICMP packet length: %d (%d)\n",
            dev->d_len, (ipv4->len[0] << 8) | ipv4->len[1]);

#ifdef CONFIG_NET_STATISTICS
      g_netstats.icmp.sent++;
      g_netstats.ipv4.sent++;
#endif
    }

  /* Otherwise the ICMP input was not processed */

  else
    {
#ifdef CONFIG_NET_ICMP_SOCKET
      if (delivered)
        {
          goto icmp_send_nothing;
        }
      else if (icmp->type == ICMP_ECHO_REQUEST)
        {
          goto drop;
        }
#endif

      nwarn("WARNING: Unknown ICMP cmd: %d\n", icmp->type);
      goto typeerr;
    }

  return;

typeerr:
#ifdef CONFIG_NET_STATISTICS
  g_netstats.icmp.typeerr++;
#endif

#if defined(CONFIG_NET_ICMP_SOCKET) || defined(CONFIG_NET_ICMP_CHECKSUMS)
drop:
#ifdef CONFIG_NET_STATISTICS
  g_netstats.icmp.drop++;
#endif
#endif

#if defined(CONFIG_NET_ICMP_SOCKET) || CONFIG_NET_ICMP_PMTU_ENTRIES > 0
icmp_send_nothing:
#endif

  dev->d_len = 0;
}

#endif /* CONFIG_NET_ICMP */
#endif /* CONFIG_NET */
