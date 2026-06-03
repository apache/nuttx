/****************************************************************************
 * net/devif/ipv4_input.c
 *
 * SPDX-License-Identifier: BSD-3-Clause
 * SPDX-FileCopyrightText: 2007-2009, 2013-2015, 2018-2019 Gregory Nutt.
 * SPDX-FileCopyrightText: 2001-2003 Adam Dunkels.
 * SPDX-FileContributor: Gregory Nutt <gnutt@nuttx.org>
 * SPDX-FileContributor: Adam Dunkels <adam@dunkels.com>
 *
 * Adapted for NuttX from logic in uIP which also has a BSD-like license:
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. The name of the author may not be used to endorse or promote
 *    products derived from this software without specific prior
 *    written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS
 * OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
 * GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/****************************************************************************
 * uIP is a small implementation of the IP, UDP and TCP protocols (as
 * well as some basic ICMP stuff). The implementation couples the IP,
 * UDP, TCP and the application layers very tightly. To keep the size
 * of the compiled code down, this code frequently uses the goto
 * statement. While it would be possible to break the ipv4_input()
 * function into many smaller functions, this would increase the code
 * size because of the overhead of parameter passing and the fact that
 * the optimizer would not be as efficient.
 *
 * The principle is that we have a small buffer, called the d_buf,
 * in which the device driver puts an incoming packet. The TCP/IP
 * stack parses the headers in the packet, and calls the
 * application. If the remote host has sent data to the application,
 * this data is present in the d_buf and the application read the
 * data from there. It is up to the application to put this data into
 * a byte stream if needed. The application will not be fed with data
 * that is out of sequence.
 *
 * If the application wishes to send data to the peer, it should put
 * its data into the d_buf. The d_appdata pointer points to the
 * first available byte. The TCP/IP stack will calculate the
 * checksums, and fill in the necessary header fields and finally send
 * the packet back to the peer.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#ifdef CONFIG_NET_IPv4

#include <sys/ioctl.h>
#include <stdint.h>
#include <stdbool.h>
#include <nuttx/debug.h>
#include <string.h>

#include <netinet/in.h>
#include <net/if.h>

#include <nuttx/net/netconfig.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/netstats.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/ipopt.h>

#include "arp/arp.h"
#include "inet/inet.h"
#include "tcp/tcp.h"
#include "udp/udp.h"
#include "pkt/pkt.h"
#include "icmp/icmp.h"
#include "igmp/igmp.h"

#include "netforward/netforward.h"
#include "netdev/netdev.h"
#include "devif/devif.h"
#include "nat/nat.h"
#include "ipfilter/ipfilter.h"
#include "ipfrag/ipfrag.h"
#include "utils/utils.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipv4_check_opt
 *
 * Description:
 *   Check the IP options length.
 *
 ****************************************************************************/

static int ipv4_check_opt(FAR struct ipv4_hdr_s *ipv4)
{
  FAR uint8_t *opt = (FAR uint8_t *)(ipv4 + 1);
  int optlen;

  optlen = ((ipv4->vhl & IPv4_HLMASK) << 2) - IPv4_HDRLEN;
  while (optlen > 0)
    {
      uint8_t type = opt[0];

      if (type == IPOPT_END_TYPE)
        {
          break;
        }
      else if (type == IPOPT_NOOP_TYPE)
        {
          opt++;
          optlen--;
        }
      else if (optlen > 1)
        {
          int len = opt[1];

          if (len < 2 || len > optlen)
            {
              return -EINVAL;
            }

          /* Validate the internal consistency of options that carry a
           * pointer field (RFC 791).  A malformed option (e.g. a Timestamp
           * option whose length / pointer are not aligned to the entry
           * size) MUST cause the datagram to be silently discarded.
           */

          if (type == IPOPT_TIMESTAMP_TYPE)
            {
              uint8_t ptr;
              uint8_t flag;
              int entry;

              if (len < IPOPT_TIMESTAMP_LEN_HDR)
                {
                  return -EINVAL;
                }

              ptr  = opt[2];
              flag = opt[3] & IPOPT_TIMESTAMP_FLAG_MASK;

              /* Only flags 0/1/3 are defined by RFC 791; reject others */

              if (flag != IPOPT_TIMESTAMP_FLAG_TSONLY &&
                  flag != IPOPT_TIMESTAMP_FLAG_TSADDR &&
                  flag != IPOPT_TIMESTAMP_FLAG_PRESPEC)
                {
                  return -EINVAL;
                }

              entry = flag == IPOPT_TIMESTAMP_FLAG_TSONLY ?
                      IPOPT_TIMESTAMP_LEN_ENTRY :
                      IPOPT_TIMESTAMP_LEN_ADDR_ENTRY;

              if (ptr < IPOPT_TIMESTAMP_MIN_POINTER || ptr >= len ||
                  ((len - IPOPT_TIMESTAMP_LEN_HDR) % entry) != 0 ||
                  ((ptr - IPOPT_TIMESTAMP_MIN_POINTER) % entry) != 0)
                {
                  return -EINVAL;
                }
            }
          else if (type == IPOPT_RR_TYPE ||
                   type == IPOPT_LSRR_TYPE ||
                   type == IPOPT_SSRR_TYPE)
            {
              uint8_t ptr;

              if (len < IPOPT_RR_LEN_HDR)
                {
                  return -EINVAL;
                }

              ptr = opt[2];
              if (ptr < IPOPT_RR_MIN_POINTER || ptr >= len ||
                  ((ptr - IPOPT_RR_MIN_POINTER) % IPOPT_RR_LEN_ENTRY) != 0)
                {
                  return -EINVAL;
                }
            }

          opt += len;
          optlen -= len;
        }
      else
        {
          return -EINVAL;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: ipv4_fragin_or_drop
 *
 * Description:
 *   Reassemble an incoming IPv4 fragment for local processing or drop it if
 *   fragment reassembly is not available.
 *
 ****************************************************************************/

static int ipv4_fragin_or_drop(FAR struct net_driver_s *dev)
{
#ifdef CONFIG_NET_IPFRAG
  if (ipv4_fragin(dev) == OK)
    {
      IFF_SET_IPNO(dev->d_flags);
      return OK;
    }
#endif

#ifdef CONFIG_NET_STATISTICS
  g_netstats.ipv4.drop++;
  g_netstats.ipv4.fragerr++;
#endif
  nwarn("WARNING: IP fragment dropped\n");

  dev->d_len = 0;
  return OK;
}

/****************************************************************************
 * Name: ipv4_in
 *
 * Description:
 *   Receive an IPv4 packet from the network device.  Verify and forward to
 *   L3 packet handling logic if the packet is destined for us.
 *
 *   This is the iob buffer version of ipv4_input(),
 *   this function will support send/receive iob vectors directly between
 *   the driver and l3/l4 stack to avoid unnecessary memory copies,
 *   especially on hardware that supports Scatter/gather, which can
 *   greatly improve performance
 *   this function will uses d_iob as packets input which used by some
 *   NICs such as celluler net driver.
 *
 * Input Parameters:
 *   dev   - The device on which the packet was received and which contains
 *           the IPv4 packet.
 *
 * Returned Value:
 *   OK    - The packet was processed (or dropped) and can be discarded.
 *   ERROR - Hold the packet and try again later.  There is a listening
 *           socket but no receive in place to catch the packet yet.  The
 *           device's d_len will be set to zero in this case as there is
 *           no outgoing data.
 *
 ****************************************************************************/

static int ipv4_in(FAR struct net_driver_s *dev)
{
  FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;
  in_addr_t destipaddr;
  in_addr_t srcipaddr;
  uint16_t totlen;
  bool isfrag;
#ifdef CONFIG_NET_IPFORWARD_MULTICAST
  bool mrouter = false;
#endif
  int ret = OK;

  /* This is where the input processing starts.
   *
   * Get the size of the packet minus the size of link layer header,
   * and make sure that all packet processing logic knows that there
   * is an IPv4 packet in the device buffer.
   */

  dev->d_len -= NET_LL_HDRLEN(dev);
  IFF_SET_IPv4(dev->d_flags);

#ifdef CONFIG_NET_TIMESTAMP
#ifdef NET_UDP_HAVE_STACK
  if (dev->d_iob->io_conn != NULL)
    {
      /* This is a TX timestamp clone looped back by the driver.
       * Skip all validation (dest IP, checksum, etc.) and deliver
       * it to the originating socket's error queue directly.
       */

      udp_ipv4_input(dev);
      goto drop;
    }
#endif

  if ((dev->d_features & NETDEV_RX_STAMP) == 0)
    {
      clock_gettime(CLOCK_REALTIME, &dev->d_iob->io_time);
    }
#endif

  /* Handle ARP on input then give the IPv4 packet to the network layer */

  arp_ipin(dev);

#ifdef CONFIG_NET_STATISTICS
  g_netstats.ipv4.recv++;
#endif

  /* Start of IP input header processing code.
   *
   * Check validity of the IP header.
   * REVISIT:  Does not account for varying IP header length due to the
   * presences of IPv4 options.  The header length is encoded as a number
   * 32-bit words in the HL nibble of the VHL.
   */

  if ((ipv4->vhl & IP_VERSION_MASK) != 0x40 ||
      (ipv4->vhl & IPv4_HLMASK) < 5)
    {
      /* IP version and header length. */

#ifdef CONFIG_NET_STATISTICS
      g_netstats.ipv4.drop++;
      g_netstats.ipv4.vhlerr++;
#endif
      nwarn("WARNING: Invalid IP version or header length: %02x\n",
            ipv4->vhl);
      goto drop;
    }

  if (((ipv4->vhl & IPv4_HLMASK) << 2) > dev->d_len)
    {
      nwarn("WARNING: Packet shorter than IPv4 header\n");
      goto drop;
    }

  /* Check the size of the packet.  If the size reported to us in d_len is
   * smaller the size reported in the IP header, we assume that the packet
   * has been corrupted in transit.  If the size of d_len is larger than the
   * size reported in the IP packet header, the packet has been padded and
   * we set d_len to the correct value.
   */

  totlen = (ipv4->len[0] << 8) + ipv4->len[1];
  if (totlen < dev->d_len)
    {
      iob_update_pktlen(dev->d_iob, totlen, false);
      dev->d_len = totlen;
    }
  else if (totlen > dev->d_len)
    {
#ifdef CONFIG_NET_STATISTICS
      g_netstats.ipv4.drop++;
#endif
      nwarn("WARNING: IP packet shorter than length in IP header\n");
      goto drop;
    }

  /* Check the fragment flag. */

  isfrag = (ipv4->ipoffset[0] & 0x3f) != 0 || ipv4->ipoffset[1] != 0;

  if (ipv4_check_opt(ipv4) != OK)
    {
#ifdef CONFIG_NET_STATISTICS
      g_netstats.ipv4.drop++;
#endif
      nwarn("WARNING: IP options error\n");
      goto drop;
    }

  srcipaddr = net_ip4addr_conv32(ipv4->srcipaddr);

  if (net_ipv4addr_cmp(srcipaddr, INADDR_BROADCAST) ||
      (net_ipv4addr_maskcmp(srcipaddr, dev->d_ipaddr, dev->d_netmask) &&
       net_ipv4addr_broadcast(srcipaddr, dev->d_netmask)) ||
      IN_MULTICAST(NTOHL(srcipaddr)))
    {
#ifdef CONFIG_NET_STATISTICS
      g_netstats.ipv4.drop++;
#endif
      nerr("WARNING: martian source error\n");
      goto drop;
    }

#if defined(CONFIG_NET_NAT44) || defined(CONFIG_NET_IPFILTER)
  if (isfrag)
    {
      return ipv4_fragin_or_drop(dev);
    }
#endif

#ifdef CONFIG_NET_NAT44
  /* Try NAT inbound, rule matching will be performed in NAT module. */

  ipv4_nat_inbound(dev, ipv4);
#endif

  /* Get the destination IP address in a friendlier form */

  destipaddr = net_ip4addr_conv32(ipv4->destipaddr);

  /* Keep the common local-unicast case on the fast path, then classify
   * non-local packets as broadcast, multicast, or forwardable unicast.
   */

  if (NETDEV_IS_MY_V4ADDR(dev, destipaddr))
    {
    }
  else if (net_ipv4addr_cmp(destipaddr, INADDR_BROADCAST) ||
           netdev_ipv4_is_broadcast(dev, destipaddr))
    {
#ifdef CONFIG_NET_IPFORWARD_BROADCAST
      bool forwarded = ipv4_forward_broadcast(dev, ipv4);
#endif

      if (isfrag)
        {
          return ipv4_fragin_or_drop(dev);
        }

#if defined(CONFIG_NET_BROADCAST) && defined(NET_UDP_HAVE_STACK)
      if (ipv4->proto == IP_PROTO_UDP)
        {
          ret = udp_ipv4_input(dev);
          goto done;
        }
#endif

#ifdef CONFIG_NET_IPFORWARD_BROADCAST
      if (!forwarded)
#endif
        {
#ifdef CONFIG_NET_STATISTICS
          g_netstats.ipv4.drop++;
#endif
        }

      goto drop;
    }
  else if (IN_MULTICAST(NTOHL(destipaddr)))
    {
#ifdef CONFIG_NET_IGMP
      if (igmp_grpfind(dev, &destipaddr) != NULL)
        {
#ifdef CONFIG_NET_IPFORWARD_BROADCAST
          ipv4_forward_broadcast(dev, ipv4);
#endif
        }
      else
#endif
        {
#ifdef CONFIG_NET_IPFORWARD_MULTICAST
          /* The group was not joined on this device, but the packet may
           * still have egress interfaces in the forwarding table.
           */

          bool forwarded = ipv4_forward_broadcast(dev, ipv4);

          /* A multicast router needs the reports of other hosts, which are
           * sent to groups that this host did not join.
           */

          mrouter = ipv4->proto == IP_PROTO_IGMP &&
                    netfwd_mcast_hasowner(AF_INET);

          if (!forwarded && !mrouter)
#endif
            {
#ifdef CONFIG_NET_STATISTICS
              g_netstats.ipv4.drop++;
#endif
            }

#ifdef CONFIG_NET_IPFORWARD_MULTICAST
          if (!mrouter)
#endif
            {
              goto drop;
            }
        }
    }
#ifdef CONFIG_NET_IPFORWARD
  else if (netdev_findby_ipv4addr(destipaddr) != NULL)
    {
      /* The destination IP belongs to another local interface.  In a
       * multi-interface configuration the packet may arrive on one
       * interface but be destined for an IP assigned to another local
       * interface.  Deliver it locally: forwarding such a packet via
       * ipv4_dev_forward() is incorrect and can cause a recursive assert
       * on some platforms.
       */
    }
#endif
  else
    {
#ifdef CONFIG_NET_IPFORWARD
      /* Try to forward the packet if device has a configured IP */

      if (NETDEV_HAS_V4ADDR(dev) &&
          ipv4_forward(dev, ipv4) >= 0)
        {
          /* The packet was forwarded.  Return success; d_len will
           * be set appropriately by the forwarding logic:  Cleared
           * if the packet is forward via another device or non-zero
           * if it will be forwarded by the same device that it was
           * received on.
           */

          goto done;
        }
      else
#endif
#if defined(NET_UDP_HAVE_STACK) && defined(CONFIG_NET_BINDTODEVICE)
      /* If the protocol specific socket option NET_BINDTODEVICE
       * is selected, then we must forward all UDP packets to the bound
       * socket.
       */

      if (ipv4->proto != IP_PROTO_UDP)
#endif
        {
          /* Not destined for us and not forwardable... Drop the
           * packet.
           */

          ninfo("WARNING: Not destined for us; not forwardable... "
                "Dropping!\n");

#ifdef CONFIG_NET_STATISTICS
          g_netstats.ipv4.drop++;
#endif
          goto drop;
        }
    }

  /* Forwarding has already had a chance to consume non-local unicast
   * fragments.  Any remaining fragments are for local input and must be
   * reassembled before the transport layer sees them.
   */

  if (isfrag)
    {
      return ipv4_fragin_or_drop(dev);
    }

#ifdef CONFIG_NET_IPV4_CHECKSUMS
  if (((dev->d_features & NETDEV_RX_CSUM) == 0)
      && (ipv4_chksum(IPv4BUF) != 0xffff))
    {
      /* Compute and check the IP header checksum. */

#ifdef CONFIG_NET_STATISTICS
      g_netstats.ipv4.drop++;
      g_netstats.ipv4.chkerr++;
#endif
      nwarn("WARNING: Bad IP checksum\n");
      goto drop;
    }
#endif

#ifdef CONFIG_NET_IPFILTER
  if (ipv4_filter_in(dev) != IPFILTER_TARGET_ACCEPT)
    {
      ninfo("Drop/Reject INPUT packet due to filter.\n");
      goto done;
    }
#endif

  /* Now process the incoming packet according to the protocol. */

  switch (ipv4->proto)
    {
#ifdef NET_TCP_HAVE_STACK
      case IP_PROTO_TCP:   /* TCP input */
        tcp_ipv4_input(dev);
        break;
#endif

#ifdef NET_UDP_HAVE_STACK
      case IP_PROTO_UDP:   /* UDP input */
        udp_ipv4_input(dev);
        break;
#endif

#ifdef NET_ICMP_HAVE_STACK
      /* Check for ICMP input */

      case IP_PROTO_ICMP:  /* ICMP input */
        icmp_input(dev);
        break;
#endif

#ifdef CONFIG_NET_IGMP
      /* Check for IGMP input */

      case IP_PROTO_IGMP:  /* IGMP input */
#ifdef CONFIG_NET_IPFORWARD_MULTICAST
        if (mrouter)
          {
            /* Only for the raw sockets: igmp_input() would add the group to
             * the groups of this host.
             */

            icmp_igmp_deliver(dev);
            goto drop;
          }
#endif

        igmp_input(dev);
        break;
#endif

      default:              /* Unrecognized/unsupported protocol */
#ifdef CONFIG_NET_STATISTICS
        g_netstats.ipv4.drop++;
        g_netstats.ipv4.protoerr++;
#endif

        nwarn("WARNING: Unrecognized IP protocol\n");
#if defined(CONFIG_NET_ICMP) && !defined(CONFIG_NET_ICMP_NO_STACK)
        icmp_reply(dev, ICMP_DEST_UNREACHABLE, ICMP_PROT_UNREACH);
        goto done;
#else
        goto drop;
#endif
    }

#ifdef CONFIG_NET_IPFILTER
  ipfilter_out(dev);
#endif

#if defined(CONFIG_NET_IPFORWARD) || defined(CONFIG_NET_IPFILTER) || \
    (defined(CONFIG_NET_BROADCAST) && defined(NET_UDP_HAVE_STACK)) || \
    defined(CONFIG_NET_ICMP) && !defined(CONFIG_NET_ICMP_NO_STACK)
done:
#endif

#ifdef CONFIG_NET_IPFRAG
  ip_fragout(dev);
#endif

  devif_out(dev);

  IFF_SET_IPNO(dev->d_flags);

  /* Return and let the caller do any pending transmission. */

  return ret;

  /* Drop the packet.  NOTE that OK is returned meaning that the
   * packet has been processed (although processed unsuccessfully).
   */

drop:
  IFF_SET_IPNO(dev->d_flags);
  dev->d_len = 0;
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipv4_input
 *
 * Description:
 *   Receive an IPv4 packet from the network device.  Verify and forward to
 *   L3 packet handling logic if the packet is destined for us.
 *
 * Input Parameters:
 *   dev   - The device on which the packet was received and which contains
 *           the IPv4 packet.
 *
 * Returned Value:
 *   OK    - The packet was processed (or dropped) and can be discarded.
 *   ERROR - Hold the packet and try again later.  There is a listening
 *           socket but no receive in place to catch the packet yet.  The
 *           device's d_len will be set to zero in this case as there is
 *           no outgoing data.
 *
 ****************************************************************************/

int ipv4_input(FAR struct net_driver_s *dev)
{
  FAR uint8_t *buf;
  int ret;

  netdev_lock(dev);

  if (dev->d_iob != NULL)
    {
      buf = dev->d_buf;

      /* Set the device buffer to l2 */

      dev->d_buf = NETLLBUF;
      ret = ipv4_in(dev);

      dev->d_buf = buf;

      netdev_unlock(dev);
      return ret;
    }

  ret = netdev_input(dev, ipv4_in, true);
  netdev_unlock(dev);
  return ret;
}

#endif /* CONFIG_NET_IPv4 */
