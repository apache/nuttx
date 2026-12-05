/****************************************************************************
 * net/devif/devif_poll.c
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

#include <nuttx/debug.h>

#include <nuttx/clock.h>
#include <nuttx/net/can.h>
#include <nuttx/net/netconfig.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/net.h>

#include "devif/devif.h"
#include "netdev/netdev.h"
#include "arp/arp.h"
#include "can/can.h"
#include "tcp/tcp.h"
#include "udp/udp.h"
#include "pkt/pkt.h"
#include "bluetooth/bluetooth.h"
#include "ieee802154/ieee802154.h"
#include "icmp/icmp.h"
#include "igmp/igmp.h"
#include "icmpv6/icmpv6.h"
#include "mld/mld.h"
#include "netforward/netforward.h"
#include "sixlowpan/sixlowpan.h"
#include "ipfilter/ipfilter.h"
#include "ipfrag/ipfrag.h"
#include "inet/inet.h"
#include "utils/utils.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

enum devif_packet_type
{
  DEVIF_PKT = 0,
  DEVIF_ICMP,
  DEVIF_IGMP,
  DEVIF_TCP,
  DEVIF_UDP,
  DEVIF_ICMP6
};

struct devif_poll_cursor_s
{
#ifdef NET_TCP_HAVE_STACK
  uint32_t tcp_id;
  bool     tcp_started;
#endif
#ifdef NET_UDP_HAVE_STACK
  uint32_t udp_id;
  bool     udp_started;
#endif
#if !defined(NET_TCP_HAVE_STACK) && !defined(NET_UDP_HAVE_STACK)
  uint8_t  unused;
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: devif_packet_conversion
 *
 * Description:
 *   Generic output conversion hook.  Only needed for IEEE802.15.4 (and
 *   other non-standard packet radios) for now but this is a point where
 *   support for other conversions may be provided.
 *
 *   TCP output comes through three different mechanisms.  Either from:
 *
 *   1. TCP socket output.  For the case of TCP output to a radio,
 *      the TCP output is caught in the socket send()/sendto() logic and
 *      redirected to 6LoWPAN logic.
 *   2. TCP output from the TCP state machine.  That will occur
 *      during TCP packet processing by the TCP state meachine.
 *   3. TCP output resulting from TX or timer polling
 *
 *   Cases 2 is handled here.  Logic here detected if (1) an attempt
 *   to return with d_len > 0 and (2) that the device is a radio
 *   network driver. Under those conditions, 6LoWPAN logic will be called
 *   to create the radio frames.
 *
 *   All outgoing ICMPv6 messages come through one of two mechanisms:
 *
 *   1. The output from internal ICMPv6 message passing.  These outgoing
 *      messages will use device polling and will be handled here.
 *   2. ICMPv6 output resulting from TX or timer polling.
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_6LOWPAN
static void devif_packet_conversion(FAR struct net_driver_s *dev,
                                    enum devif_packet_type pkttype)
{
  if (dev->d_len > 0)
    {
      /* Check if this is a device served by 6LoWPAN */

      if (dev->d_lltype == NET_LL_IEEE802154 ||
          dev->d_lltype == NET_LL_PKTRADIO)
        {
          FAR struct ipv6_hdr_s *ipv6 = (FAR struct ipv6_hdr_s *)dev->d_buf;

#ifdef CONFIG_NET_IPv4
          if ((ipv6->vtc & IP_VERSION_MASK) != IPv6_VERSION)
            {
              nerr("ERROR: IPv6 version error: %02x...  Packet dropped\n",
                   ipv6->vtc);
            }
          else
#endif
#ifdef CONFIG_NET_TCP
          if (pkttype == DEVIF_TCP)
            {
              /* This packet came from a response to TCP polling and is
               * directed to an radio driver using 6LoWPAN.  Verify that the
               * outgoing packet is IPv6 with TCP protocol.
               */

              if (ipv6->proto == IP_PROTO_TCP)
                {
                  /* Let 6LoWPAN convert IPv6 TCP output into radio frames. */

                  sixlowpan_tcp_send(dev, dev, ipv6);
                }
              else
                {
                  nerr("ERROR: TCP protocol error: %u...  Packet dropped\n",
                       ipv6->proto);
                }
            }
          else
#endif
#ifdef CONFIG_NET_ICMPv6
          if (pkttype == DEVIF_ICMP6)
            {
              /* This packet came from a response to ICMPv6 polling and is
               * directed to a radio using 6LoWPAN.  Verify that the outgoing
               * packet is IPv6 with TCP protocol.
               */

              if (ipv6->proto == IP_PROTO_ICMP6)
                {
                  /* Let 6LoWPAN convert IPv6 ICMPv6 output into radio
                   * frames.
                   */

                  sixlowpan_icmpv6_send(dev, dev, ipv6);
                }
              else
                {
                  nerr("ERROR: ICMPv6 protocol error: %u..."
                        "  Packet dropped\n",
                       ipv6->proto);
                }
            }
          else
#endif
            {
              nerr("ERROR: Unhandled packet dropped."
                    "  pkttype=%u protocol=%u\n",
                    pkttype, ipv6->proto);
            }

          UNUSED(ipv6);
          dev->d_len = 0;
        }
    }
}
#else
#  define devif_packet_conversion(dev,pkttype)
#endif /* CONFIG_NET_6LOWPAN */

/****************************************************************************
 * Name: devif_poll_local_out
 *
 * Description:
 *   Generic callback before device output to build L2 headers before sending
 *   with packet filter for TCP/UDP/ICMP(v6).
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPFILTER
static inline_function int
devif_poll_local_out(FAR struct net_driver_s *dev,
                     devif_poll_callback_t callback)
{
  /* Maybe we need to reply REJECT to ourself, so filter before loopback. */

  ipfilter_out(dev);
  return devif_poll_out(dev, callback);
}
#else
#  define devif_poll_local_out(dev, callback) devif_poll_out(dev, callback)
#endif /* CONFIG_NET_IPFILTER */

/****************************************************************************
 * Name: devif_poll_pkt_connections
 *
 * Description:
 *   Poll all packet connections for available packets to send.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_PKT
static inline_function int
devif_poll_pkt_connections(FAR struct net_driver_s *dev,
                           devif_poll_callback_t callback)
{
  FAR struct pkt_conn_s *pkt_conn = NULL;
  int bstop = 0;

  /* Traverse all of the allocated packet connections and perform the poll
   * action.
   */

  pkt_conn_list_lock();
  while (!bstop && (pkt_conn = pkt_nextconn(pkt_conn)))
    {
      /* Skip packet connections that are bound to other polling devices */

      if (dev->d_ifindex == pkt_conn->ifindex)
        {
          /* Perform the packet TX poll */

          pkt_poll(dev, pkt_conn);

          /* Perform any necessary conversions on outgoing packets */

          devif_packet_conversion(dev, DEVIF_PKT);

          /* Call back into the driver.  The loopback driver has no callback:
           * loop the frame back as devif_poll_out() does.
           */

          if (dev->d_len > 0)
            {
              bstop = callback != NULL ? callback(dev) : devif_loopback(dev);
            }

          /* pkt_poll() records the outgoing IOB in pkt_conn->pendiob so that
           * the TX tap run from the driver callback above can skip the
           * sending connection.  Drop the reference now that the callback
           * has returned: it must not outlive the buffer it points at, or a
           * later frame reusing the same IOB address would be withheld from
           * this connection.
           */

          pkt_conn->pendiob = NULL;
        }
    }

  pkt_conn_list_unlock();
  return bstop;
}
#endif /* CONFIG_NET_PKT */

/****************************************************************************
 * Name: can_loopback
 *
 * Description:
 *   Deliver a copy of a sent CAN frame to the local CAN sockets.  The
 *   device buffer state is saved and restored, so the driver and
 *   devif_poll() continue with the frame exactly as if there were no
 *   loopback.
 *
 * Input Parameters:
 *   dev - The CAN device that sent the frame
 *   iob - A copy of the sent frame, freed by this function
 *
 ****************************************************************************/

#ifdef CONFIG_NET_CAN
static void can_loopback(FAR struct net_driver_s *dev, FAR struct iob_s *iob)
{
  FAR struct iob_s *d_iob = dev->d_iob;
  FAR uint8_t *d_buf = dev->d_buf;
  uint16_t d_len = dev->d_len;
  uint16_t d_sndlen = dev->d_sndlen;

  dev->d_iob = iob;
  dev->d_buf = NETLLBUF;
  dev->d_len = iob->io_pktlen;

  can_input(dev);

  /* Free the copy unless a socket kept it */

  netdev_iob_release(dev);

  dev->d_iob    = d_iob;
  dev->d_buf    = d_buf;
  dev->d_len    = d_len;
  dev->d_sndlen = d_sndlen;
}
#endif /* CONFIG_NET_CAN */

/****************************************************************************
 * Name: devif_poll_can_connections
 *
 * Description:
 *   Poll all packet connections for available packets to send.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_CAN
static inline_function int
devif_poll_can_connections(FAR struct net_driver_s *dev,
                           devif_poll_callback_t callback)
{
  FAR struct can_conn_s *can_conn = NULL;
  int bstop = 0;

  /* Traverse all of the allocated packet connections and
   * perform the poll action
   */

  can_conn_list_lock();
  while (!bstop && (can_conn = can_conn_next(can_conn)))
    {
      /* Skip connections that are bound to other polling devices */

      if (dev == can_conn->dev)
        {
          /* Perform the packet TX poll */

          can_poll(dev, can_conn);

          /* Call back into the driver */

          if (dev->d_len > 0)
            {
              if (!IFF_IS_LOOPBACK(dev->d_flags)
#ifdef CONFIG_NET_CANPROTO_OPTIONS
                  && _SO_GETOPT(can_conn->sconn.s_options, CAN_RAW_LOOPBACK)
#endif
                 )
                {
                  FAR struct iob_s *iob = can_iob_clone(dev);

                  /* The frame is always sent: the callback either sends it
                   * or, for drivers with a flat buffer, leaves it in d_iob
                   * for devif_poll() to send.  Its return value only tells
                   * whether to stop the poll.
                   */

                  bstop = callback(dev);

                  if (iob != NULL)
                    {
                      can_loopback(dev, iob);
                    }
                }
              else
                {
                  bstop = callback(dev);
                }
            }
        }
    }

  can_conn_list_unlock();
  return bstop;
}
#endif /* CONFIG_NET_PKT */

/****************************************************************************
 * Name: devif_poll_bluetooth_connections
 *
 * Description:
 *   Poll all packet connections for available packets to send.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_BLUETOOTH
static inline_function int
devif_poll_bluetooth_connections(FAR struct net_driver_s *dev,
                                 devif_poll_callback_t callback)
{
  FAR struct bluetooth_conn_s *bluetooth_conn = NULL;
  int bstop = 0;

  /* Traverse all of the allocated packet connections and perform the poll
   * action.
   */

  bluetooth_conn_list_lock();
  while (!bstop && (bluetooth_conn = bluetooth_conn_next(bluetooth_conn)))
    {
      /* Perform the packet TX poll */

      bluetooth_poll(dev, bluetooth_conn);

      /* Call back into the driver */

      if (dev->d_len > 0)
        {
          bstop = callback(dev);
        }
    }

  bluetooth_conn_list_unlock();

  return bstop;
}
#endif /* CONFIG_NET_BLUETOOTH */

/****************************************************************************
 * Name: devif_poll_ieee802154_connections
 *
 * Description:
 *   Poll all packet connections for available packets to send.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IEEE802154
static inline_function int
devif_poll_ieee802154_connections(FAR struct net_driver_s *dev,
                                  devif_poll_callback_t callback)
{
  FAR struct ieee802154_conn_s *ieee802154_conn = NULL;
  int bstop = 0;

  /* Traverse all of the allocated packet connections and perform the poll
   * action.
   */

  ieee802154_conn_list_lock();
  while (!bstop && (ieee802154_conn = ieee802154_conn_next(ieee802154_conn)))
    {
      /* Perform the packet TX poll */

      ieee802154_poll(dev, ieee802154_conn);

      /* Call back into the driver */

      if (dev->d_len > 0)
        {
          bstop = callback(dev);
        }
    }

  ieee802154_conn_list_unlock();
  return bstop;
}
#endif /* CONFIG_NET_IEEE802154 */

/****************************************************************************
 * Name: devif_poll_icmp
 *
 * Description:
 *   Poll all of the connections waiting to send an ICMP ECHO request
 *
 ****************************************************************************/

#if defined(CONFIG_NET_ICMP) && defined(CONFIG_NET_ICMP_SOCKET)
static inline_function int devif_poll_icmp(FAR struct net_driver_s *dev,
                                           devif_poll_callback_t callback)
{
  FAR struct icmp_conn_s *conn = NULL;
  int bstop = 0;

  /* Traverse all of the allocated ICMP connections and perform the poll
   * action.
   */

  icmp_conn_list_lock();
  while (!bstop && (conn = icmp_nextconn(conn)) != NULL)
    {
      /* Skip ICMP connections that are bound to other polling devices */

      if (dev == conn->dev)
        {
          /* Perform the ICMP poll */

          icmp_poll(dev, conn);

          /* Perform any necessary conversions on outgoing packets */

          devif_packet_conversion(dev, DEVIF_ICMP);

          /* Call back into the driver */

          bstop = devif_poll_local_out(dev, callback);
        }
    }

  icmp_conn_list_unlock();
  return bstop;
}
#endif /* CONFIG_NET_ICMP && CONFIG_NET_ICMP_SOCKET */

/****************************************************************************
 * Name: devif_poll_icmpv6
 *
 * Description:
 *   Poll all of the connections waiting to send an ICMPv6 ECHO request
 *
 ****************************************************************************/

#if defined(CONFIG_NET_ICMPv6_SOCKET) || defined(CONFIG_NET_NEIGHBOR_SEND)
static inline_function int devif_poll_icmpv6(FAR struct net_driver_s *dev,
                                             devif_poll_callback_t callback)
{
  FAR struct icmpv6_conn_s *conn = NULL;
  int bstop = 0;

  /* Traverse all of the allocated ICMPv6 connections and perform the poll
   * action.
   */

  do
    {
      /* Skip ICMPv6 connections that are bound to other polling devices */

#ifdef CONFIG_NET_ICMPv6_SOCKET
      if (conn == NULL || dev == conn->dev)
#endif
        {
          /* Perform the ICMPV6 poll
           * Note: conn equal NULL in the first iteration means poll dev's
           * callback list since icmpv6_autoconfig and neighbor_send still
           * append it's callback into this list.
           */

          icmpv6_poll(dev, conn);

          /* Perform any necessary conversions on outgoing packets */

          devif_packet_conversion(dev, DEVIF_ICMP6);

          /* Call back into the driver */

          bstop = devif_poll_local_out(dev, callback);
        }
    }
  while (!bstop && (conn = icmpv6_nextconn(conn)) != NULL);

  return bstop;
}
#endif /* CONFIG_NET_ICMPv6_SOCKET || CONFIG_NET_NEIGHBOR_SEND*/

/****************************************************************************
 * Name: devif_poll_forward
 *
 * Description:
 *   Poll the device event to see if any task is waiting to forward a packet.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_FORWARD
static inline_function int devif_poll_forward(FAR struct net_driver_s *dev,
                                              devif_poll_callback_t callback)
{
  /* Perform the forwarding poll */

  netfwd_poll(dev);

  /* NOTE: that 6LoWPAN packet conversions are handled differently for
   * forwarded packets.  That is because we don't know what the packet
   * type is at this point; not within peeking into the device's d_buf.
   */

  /* Call back into the driver */

  return devif_poll_out(dev, callback);
}
#endif /* CONFIG_NET_ICMPv6_SOCKET || CONFIG_NET_NEIGHBOR_SEND*/

/****************************************************************************
 * Name: devif_poll_igmp
 *
 * Description:
 *   Poll all IGMP connections for available packets to send.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IGMP
static inline_function int devif_poll_igmp(FAR struct net_driver_s *dev,
                                           devif_poll_callback_t callback)
{
  /* Perform the IGMP TX poll */

  igmp_poll(dev);

  /* Perform any necessary conversions on outgoing packets */

  devif_packet_conversion(dev, DEVIF_IGMP);

  /* Call back into the driver */

  return devif_poll_out(dev, callback);
}
#endif /* CONFIG_NET_IGMP */

/****************************************************************************
 * Name: devif_poll_mld
 *
 * Description:
 *   Poll all MLD connections for available packets to send.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_MLD
static inline_function int devif_poll_mld(FAR struct net_driver_s *dev,
                                          devif_poll_callback_t callback)
{
  /* Perform the MLD TX poll */

  mld_poll(dev);

  /* Perform any necessary conversions on outgoing ICMPv6 packets */

  devif_packet_conversion(dev, DEVIF_ICMP6);

  /* Call back into the driver */

  return devif_poll_out(dev, callback);
}
#endif /* CONFIG_NET_MLD */

/****************************************************************************
 * Name: devif_poll_udp_connections
 *
 * Description:
 *   Poll all UDP connections for available packets to send.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef NET_UDP_HAVE_STACK
static inline_function int
devif_poll_udp_connections(FAR struct net_driver_s *dev,
                           devif_poll_callback_t callback,
                           FAR struct devif_poll_cursor_s *cursor)
{
  FAR struct udp_conn_s *conn;
  int bstop = 0;

  /* Traverse all of the allocated UDP connections starting from cursor,
   * releasing the list lock before invoking devif_poll_local_out().
   */

  while (!bstop)
    {
      udp_conn_list_lock();
      conn = NULL;
      while ((conn = udp_nextconn(conn)) != NULL)
        {
          if (
#ifdef CONFIG_NET_UDP_WRITE_BUFFERS
              dev == conn->dev &&
#endif
              (!cursor->udp_started ||
               NET_LISTID_AFTER(conn->listid, cursor->udp_id)))
            {
              break;
            }
        }

      if (conn == NULL)
        {
          udp_conn_list_unlock();
          cursor->udp_started = false;
          cursor->udp_id      = 0;
          break;
        }

      /* Perform the UDP TX poll */

      udp_poll(dev, conn);

      /* Perform any necessary conversions on outgoing packets */

      devif_packet_conversion(dev, DEVIF_UDP);

      cursor->udp_started = true;
      if (dev->d_len > 0)
        {
          cursor->udp_id = conn->listid - 1;
          udp_conn_list_unlock();

          /* Call back into the driver without holding udp_conn_list_lock() */

          bstop = devif_poll_local_out(dev, callback);
        }
      else
        {
          cursor->udp_id = conn->listid;
          udp_conn_list_unlock();
        }
    }

  return bstop;
}
#endif /* NET_UDP_HAVE_STACK */

/****************************************************************************
 * Name: devif_poll_tcp_connections
 *
 * Description:
 *   Poll all TCP connections for available packets to send.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef NET_TCP_HAVE_STACK
static inline_function int
devif_poll_tcp_connections(FAR struct net_driver_s *dev,
                           devif_poll_callback_t callback,
                           FAR struct devif_poll_cursor_s *cursor)
{
  FAR struct tcp_conn_s *conn;
  int bstop = 0;

  /* Traverse all of the active TCP connections starting from cursor,
   * releasing the list lock before invoking devif_poll_local_out().
   */

  while (!bstop)
    {
      tcp_conn_list_lock();
      conn = NULL;
      while ((conn = tcp_nextconn(conn)) != NULL)
        {
          if (dev == conn->dev &&
              (!cursor->tcp_started ||
               NET_LISTID_AFTER(conn->listid, cursor->tcp_id)))
            {
              break;
            }
        }

      if (conn == NULL)
        {
          tcp_conn_list_unlock();
          cursor->tcp_started = false;
          cursor->tcp_id      = 0;
          break;
        }

      /* Perform the TCP TX poll */

      tcp_poll(dev, conn);

      /* Perform any necessary conversions on outgoing packets */

      devif_packet_conversion(dev, DEVIF_TCP);

      cursor->tcp_started = true;
      if (dev->d_len > 0)
        {
          cursor->tcp_id = conn->listid - 1;
          tcp_conn_list_unlock();

          /* Call back into the driver without holding tcp_conn_list_lock() */

          bstop = devif_poll_local_out(dev, callback);
        }
      else
        {
          cursor->tcp_id = conn->listid;
          tcp_conn_list_unlock();
        }
    }

  return bstop;
}
#else
#  define devif_poll_tcp_connections(dev, callback, cursor) (0)
#endif

/****************************************************************************
 * Name: devif_poll_txready
 *
 * Description:
 *   Drain the per-device TX-ready connection queue in O(1) per packet.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with netdev_lock(dev)
 *   held.
 *
 ****************************************************************************/

#if defined(NET_TCP_HAVE_STACK) || defined(NET_UDP_HAVE_STACK)
static inline_function int
devif_poll_txready(FAR struct net_driver_s *dev,
                   devif_poll_callback_t callback)
{
  int bstop = 0;

  while (!bstop)
    {
      FAR dq_entry_t *node;
      FAR struct socket_conn_s *sconn;
      irqstate_t flags;
      uint8_t type = TXPOLL_NONE;

      /* Peek under d_txlock first, then lock the protocol connection list
       * before popping so tcp_free()/udp_free() cannot race with polling.
       */

      flags = spin_lock_irqsave(&dev->d_txlock);
      node = dq_peek(&dev->d_txready);
      if (node != NULL)
        {
          sconn = container_of(node, struct socket_conn_s, s_txnode);
          type  = sconn->s_txpoll;
        }
      else
        {
          dev->d_polltype &= ~TXREADY_POLL;
        }

      spin_unlock_irqrestore(&dev->d_txlock, flags);

      if (node == NULL)
        {
          break;
        }

#ifdef NET_TCP_HAVE_STACK
      if (type == TXPOLL_TCP)
        {
          FAR struct tcp_conn_s *conn;

          tcp_conn_list_lock();
          flags = spin_lock_irqsave(&dev->d_txlock);
          node = dq_peek(&dev->d_txready);
          if (node == NULL ||
              container_of(node, struct socket_conn_s, s_txnode)->s_txpoll !=
              TXPOLL_TCP)
            {
              spin_unlock_irqrestore(&dev->d_txlock, flags);
              tcp_conn_list_unlock();
              continue;
            }

          dq_remfirst(&dev->d_txready);
          sconn = container_of(node, struct socket_conn_s, s_txnode);
          sconn->s_txpoll = TXPOLL_NONE;
          sconn->s_txdev  = NULL;
          spin_unlock_irqrestore(&dev->d_txlock, flags);

          conn = (FAR struct tcp_conn_s *)sconn;
          if (dev == conn->dev)
            {
              tcp_poll(dev, conn);
              devif_packet_conversion(dev, DEVIF_TCP);
              if (dev->d_len > 0)
                {
                  flags = spin_lock_irqsave(&dev->d_txlock);
                  if (sconn->s_txpoll == TXPOLL_NONE)
                    {
                      sconn->s_txpoll = TXPOLL_TCP;
                      sconn->s_txdev  = dev;
                      dq_addlast(&sconn->s_txnode, &dev->d_txready);
                      dev->d_polltype |= TXREADY_POLL;
                    }

                  spin_unlock_irqrestore(&dev->d_txlock, flags);
                }
            }
          else
            {
              dev->d_len = 0;
            }

          tcp_conn_list_unlock();
          if (dev->d_len > 0)
            {
              bstop = devif_poll_local_out(dev, callback);
            }
        }
      else
#endif
#ifdef NET_UDP_HAVE_STACK
      if (type == TXPOLL_UDP)
        {
          FAR struct udp_conn_s *conn;

          udp_conn_list_lock();
          flags = spin_lock_irqsave(&dev->d_txlock);
          node = dq_peek(&dev->d_txready);
          if (node == NULL ||
              container_of(node, struct socket_conn_s, s_txnode)->s_txpoll !=
              TXPOLL_UDP)
            {
              spin_unlock_irqrestore(&dev->d_txlock, flags);
              udp_conn_list_unlock();
              continue;
            }

          dq_remfirst(&dev->d_txready);
          sconn = container_of(node, struct socket_conn_s, s_txnode);
          sconn->s_txpoll = TXPOLL_NONE;
          sconn->s_txdev  = NULL;
          spin_unlock_irqrestore(&dev->d_txlock, flags);

          conn = (FAR struct udp_conn_s *)sconn;
#ifdef CONFIG_NET_UDP_WRITE_BUFFERS
          if (dev == conn->dev)
#endif
            {
              udp_poll(dev, conn);
              devif_packet_conversion(dev, DEVIF_UDP);
              if (dev->d_len > 0)
                {
                  flags = spin_lock_irqsave(&dev->d_txlock);
                  if (sconn->s_txpoll == TXPOLL_NONE)
                    {
                      sconn->s_txpoll = TXPOLL_UDP;
                      sconn->s_txdev  = dev;
                      dq_addlast(&sconn->s_txnode, &dev->d_txready);
                      dev->d_polltype |= TXREADY_POLL;
                    }

                  spin_unlock_irqrestore(&dev->d_txlock, flags);
                }
            }
#ifdef CONFIG_NET_UDP_WRITE_BUFFERS
          else
            {
              dev->d_len = 0;
            }
#endif

          udp_conn_list_unlock();
          if (dev->d_len > 0)
            {
              bstop = devif_poll_local_out(dev, callback);
            }
        }
      else
#endif
        {
          flags = spin_lock_irqsave(&dev->d_txlock);
          node = dq_remfirst(&dev->d_txready);
          if (node != NULL)
            {
              sconn = container_of(node, struct socket_conn_s, s_txnode);
              sconn->s_txpoll = TXPOLL_NONE;
              sconn->s_txdev  = NULL;
            }

          spin_unlock_irqrestore(&dev->d_txlock, flags);
        }
    }

  return bstop;
}
#else
#  define devif_poll_txready(dev, callback) (0)
#endif

/****************************************************************************
 * Name: devif_poll_queue
 *
 * Description:
 *   Poll iob to send.
 *
 * Input Parameters:
 *   iobq - the iob queue to poll.
 *   dev - NIC Device instance.
 *   callback - the actual sending API provided by each NIC driver.
 *
 * Returned Value:
 *   Zero indicated the polling will continue, else stop the polling.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#if defined(CONFIG_NET_ARP_SEND_QUEUE) || defined(CONFIG_NET_IPFRAG) || \
    defined(CONFIG_NET_NEIGHBOR_SEND_QUEUE)
static int devif_poll_queue(FAR struct iob_queue_s *iobq,
                            FAR struct net_driver_s *dev,
                            devif_poll_callback_t callback)
{
  FAR struct iob_s *iob;
  bool reused = false;
  int bstop = false;

  while (!bstop)
    {
      /* Dequeue outgoing iob from iobq */

      iob = iob_remove_queue(iobq);
      if (iob == NULL)
        {
          break;
        }

      /* buffer could be reused for other protocols */

      reused = true;

      /* Replace original iob */

      netdev_iob_replace(dev, iob);

      /* build L2 headers */

      devif_out(dev);

      /* Call back into the driver, or loop back if there is no callback */

      if (dev->d_len > 0)
        {
          bstop = callback != NULL ? callback(dev) : devif_loopback(dev);
        }
    }

  /* Reuse iob buffer */

  if (!bstop && reused)
    {
      iob_update_pktlen(dev->d_iob, 0, false);
      netdev_iob_prepare(dev, true, 0);
    }

  return bstop;
}
#endif

/****************************************************************************
 * Name: devif_poll_ipfrag
 *
 * Description:
 *   Poll all ip fragments for available packets to send.
 *
 * Input Parameters:
 *   dev - NIC Device instance.
 *   callback - the actual sending API provided by each NIC driver.
 *
 * Returned Value:
 *   Zero indicated the polling will continue, else stop the polling.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_IPFRAG
static inline_function int devif_poll_ipfrag(FAR struct net_driver_s *dev,
                                             devif_poll_callback_t callback)
{
  return devif_poll_queue(&dev->d_fragout, dev, callback);
}
#endif

/****************************************************************************
 * Name: devif_poll_arp
 *
 * Description:
 *   Poll all queue iobs with arp finished to send.
 *
 * Input Parameters:
 *   dev - NIC Device instance.
 *   callback - the actual sending API provided by each NIC driver.
 *
 * Returned Value:
 *   Zero indicated the polling will continue, else stop the polling.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#if defined(CONFIG_NET_ARP_SEND_QUEUE) || defined(CONFIG_NET_ARP_SEND)
static inline_function int devif_poll_arp(FAR struct net_driver_s *dev,
                                          devif_poll_callback_t callback)
{
  int bstop;

#  ifdef CONFIG_NET_ARP_SEND
  bstop = arp_poll(dev, callback);
  if (!bstop)
#  endif
    {
#  ifdef CONFIG_NET_ARP_SEND_QUEUE
      bstop = devif_poll_queue(&dev->d_arpout, dev, callback);
#  endif
    }

  return bstop;
}
#endif

/****************************************************************************
 * Name: devif_poll_neighbor
 *
 * Description:
 *   Poll all queue iobs with neighbor discovery finished to send.
 *
 * Input Parameters:
 *   dev - NIC Device instance.
 *   callback - the actual sending API provided by each NIC driver.
 *
 * Returned Value:
 *   Zero indicated the polling will continue, else stop the polling.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_NEIGHBOR_SEND_QUEUE
static inline_function int devif_poll_neighbor(FAR struct net_driver_s *dev,
                                              devif_poll_callback_t callback)
{
  return devif_poll_queue(&dev->d_neighout, dev, callback);
}
#endif

/****************************************************************************
 * Name: devif_poll_connections
 *
 * Description:
 *   This function will traverse each active network connection structure and
 *   will perform network polling operations. devif_poll() may be called
 *   asynchronously with the network driver can accept another outgoing
 *   packet.
 *
 *   This function will call the provided callback function for every active
 *   connection. Polling will continue until all connections have been polled
 *   or until the user-supplied function returns a non-zero value (which it
 *   should do only if it cannot accept further write data).
 *
 *   When the callback function is called, there may be an outbound packet
 *   waiting for service in the device packet buffer, and if so the d_len
 *   field is set to a value larger than zero. The device driver should then
 *   send out the packet.
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

static int devif_poll_connections(FAR struct net_driver_s *dev,
                                  devif_poll_callback_t callback,
                                  FAR struct devif_poll_cursor_s *cursor)
{
  int bstop = false;
  int i;

  /* Reset device buffer length */

  UNUSED(cursor);
  dev->d_len = 0;

  /* Traverse all of the active packet connections and perform the poll
   * action.
   */

  while (!bstop)
    {
      uint32_t bit;

      if ((dev->d_polltype & TXREADY_POLL) != 0)
        {
          bit = TXREADY_POLL;
        }
      else
        {
          i = ffsl(dev->d_polltype);
          if (i == 0)
            {
              break;
            }

          bit = 1U << (i - 1);
        }

      switch (bit)
        {
#if defined(CONFIG_NET_ARP_SEND_QUEUE) || defined(CONFIG_NET_ARP_SEND)
          case ARP_POLL:

            /* Traverse all of arp request or arp send queue pending iobs
             * for available packets to transfer
             */

            bstop = devif_poll_arp(dev, callback);
            break;
#endif
#ifdef CONFIG_NET_IPFRAG
          case IPFRAG_POLL:

            /* Traverse all of ip fragments for available packets to
             * transfer
             */

            bstop = devif_poll_ipfrag(dev, callback);
            break;
#endif
#ifdef CONFIG_NET_PKT
          case PKT_POLL:

            /* Check for pending packet socket transfer */

            bstop = devif_poll_pkt_connections(dev, callback);
            break;
#endif
#ifdef CONFIG_NET_CAN
          case CAN_POLL:

            /* Check for pending CAN socket transfer */

            bstop = devif_poll_can_connections(dev, callback);
            break;
#endif
#ifdef CONFIG_NET_BLUETOOTH
          case BLUETOOTH_POLL:

            /* Check for pending PF_BLUETOOTH socket transfer */

            bstop = devif_poll_bluetooth_connections(dev, callback);
            break;
#endif
#ifdef CONFIG_NET_IEEE802154
          case IEEE802154_POLL:

            /* Check for pending PF_IEEE802154 socket transfer */

            bstop = devif_poll_ieee802154_connections(dev, callback);
            break;
#endif
#ifdef CONFIG_NET_IGMP
          case IGMP_POLL:

            /* Check for pending IGMP messages */

            bstop = devif_poll_igmp(dev, callback);
            break;
#endif
#ifdef CONFIG_NET_MLD
          case MLD_POLL:

            /* Check for pending MLD messages */

            bstop = devif_poll_mld(dev, callback);
            break;
#endif
#if defined(NET_TCP_HAVE_STACK) || defined(NET_UDP_HAVE_STACK)
          case TXREADY_POLL:

            /* Drain the O(1) per-device TX-ready connection queue */

            bstop = devif_poll_txready(dev, callback);
            break;
#endif
#ifdef NET_TCP_HAVE_STACK
          case TCP_POLL:

            /* Traverse all of the active TCP connections and perform the
             * poll action.
             */

            bstop = devif_poll_tcp_connections(dev, callback, cursor);
            break;
#endif
#ifdef NET_UDP_HAVE_STACK
          case UDP_POLL:

            /* Traverse all of the allocated UDP connections and perform
             * the poll action
             */

            bstop = devif_poll_udp_connections(dev, callback, cursor);
            break;
#endif
#if defined(CONFIG_NET_ICMP) && defined(CONFIG_NET_ICMP_SOCKET)
          case ICMP_POLL:

            /* Traverse all of the tasks waiting to send an ICMP ECHO
             * request.
             */

            bstop = devif_poll_icmp(dev, callback);
            break;
#endif
#if defined(CONFIG_NET_ICMPv6_SOCKET) || defined(CONFIG_NET_NEIGHBOR_SEND)
          case ICMPv6_POLL:

            /* Traverse all of the tasks waiting to send an ICMPv6 ECHO
             * request.
             */

            bstop = devif_poll_icmpv6(dev, callback);
#  ifdef CONFIG_NET_NEIGHBOR_SEND_QUEUE
            if (!bstop)
              {
                /* Poll the neighbor queue for packets waiting to be sent
                 * after neighbor discovery completes.
                 */

                bstop = devif_poll_neighbor(dev, callback);
              }
#  endif
            break;
#endif
#ifdef CONFIG_NET_FORWARD

          /* Traverse all of the tasks waiting to forward a packet to this
           * device.
           */

          case IPFWD_POLL:
            bstop = devif_poll_forward(dev, callback);
            break;
#endif
          default:
            nerr("ERROR: Unhandled poll type: %" PRIx32 "\n", bit);
            break;
        }

      if (!bstop && bit != TXREADY_POLL)
        {
          irqstate_t flags = spin_lock_irqsave(&dev->d_txlock);

          dev->d_polltype &= ~bit;
          spin_unlock_irqrestore(&dev->d_txlock, flags);
        }
    }

  return bstop;
}

/****************************************************************************
 * Name: devif_iob_poll
 *
 * Description:
 *   This function will traverse each active network connection structure and
 *   will perform network polling operations. devif_poll() may be called
 *   asynchronously with the network driver can accept another outgoing
 *   packet.
 *
 *   This function will call the provided callback function for every active
 *   connection. Polling will continue until all connections have been polled
 *   or until the user-supplied function returns a non-zero value (which it
 *   should do only if it cannot accept further write data).
 *
 *   When the callback function is called, there may be an outbound packet
 *   waiting for service in the device packet buffer, and if so the d_len
 *   field is set to a value larger than zero. The device driver should then
 *   send out the packet.
 *
 *   This is the iob buffer version of devif_input(),
 *   this function will support send/receive iob vectors directly between
 *   the driver and l3/l4 stack to avoid unnecessary memory copies,
 *   especially on hardware that supports Scatter/gather, which can
 *   greatly improve performance
 *   this function will uses d_iob as packets input which used by some
 *   NICs such as celluler net driver.
 *
 *   If NIC hardware support Scatter/gather transfer
 *
 *                  tcp_poll()/udp_poll()/pkt_poll()/...(l3/l4)
 *                             /           \
 *                            /             \
 *  devif_poll_[l3|l4]_connections()  devif_iob_send() (nocopy:udp/icmp/...)
 *             /                                \      (copy:tcp)
 *            /                                  \
 *    devif_iob_poll("NIC"_txpoll)             callback() // "NIC"_txpoll
 *
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

static inline_function int devif_iob_poll(FAR struct net_driver_s *dev,
                                          devif_poll_callback_t callback)
{
  struct devif_poll_cursor_s cursor =
  {
    0
  };

  int bstop;

  /* Perform all connections poll */

  bstop = devif_poll_connections(dev, callback, &cursor);

  /* Device polling completed, release iob */

  netdev_iob_release(dev);

  return bstop;
}

/****************************************************************************
 * Name: devif_poll_callback
 *
 * Description:
 *   This function will help us to gather multiple iob memory slices into a
 *   linear device buffer. if devices with small memory, this function will
 *   trigger a memory copy if net device start transmit the iob slices to
 *   flat buffer
 *
 ****************************************************************************/

static int devif_poll_callback(FAR struct net_driver_s *dev)
{
  if (dev->d_len > 0)
    {
      return true;
    }

  return false;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: devif_poll
 *
 * Description:
 *   This function will traverse each active network connection structure and
 *   will perform network polling operations. devif_poll() may be called
 *   asynchronously with the network driver can accept another outgoing
 *   packet.
 *
 *   This function will call the provided callback function for every active
 *   connection. Polling will continue until all connections have been polled
 *   or until the user-supplied function returns a non-zero value (which it
 *   should do only if it cannot accept further write data).
 *
 *   When the callback function is called, there may be an outbound packet
 *   waiting for service in the device packet buffer, and if so the d_len
 *   field is set to a value larger than zero. The device driver should then
 *   send out the packet.
 *
 *   Compatible with all old flat buffer NICs
 *
 *                 tcp_poll()/udp_poll()/pkt_poll()/...(l3|l4)
 *                            /              \
 *                           /                \
 * devif_poll_[l3|l4]_connections()     devif_iob_send() (nocopy:udp/icmp/..)
 *            /                                   \      (copy:tcp)
 *           /                                     \
 *   devif_iob_poll(devif_poll_callback())  devif_poll_callback()
 *        /                                           \
 *       /                                             \
 *  devif_poll("NIC"_txpoll)                     "NIC"_send()(dev->d_buf)
 *
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

int devif_poll(FAR struct net_driver_s *dev, devif_poll_callback_t callback)
{
  struct devif_poll_cursor_s cursor =
  {
    0
  };

  unsigned len;
  uint16_t llhdrlen;
  FAR uint8_t *buf;
  int bstop;

  netdev_lock(dev);
  if (dev->d_buf == NULL)
    {
      bstop = devif_iob_poll(dev, callback);
      netdev_unlock(dev);
      return bstop;
    }

  buf = dev->d_buf;

  llhdrlen = NET_LL_HDRLEN(dev);

  do
    {
      /* Perform all connections poll */

      bstop = devif_poll_connections(dev, devif_poll_callback, &cursor);
      if (dev->d_len > 0)
        {
          /* Copy iob to flat buffer */

          len = MAX(dev->d_len, dev->d_sndlen);
          iob_copyout(buf, dev->d_iob, len, -llhdrlen);

          /* Restore flat buffer pointer */

          dev->d_buf = buf;

          /* Call the real device callback */

          bstop = callback(dev);

          /* Flat buffer changed by NIC ? */

          if (dev->d_buf != buf)
            {
              buf = dev->d_buf;

              if (buf == NULL)
                {
                  break;
                }
            }
        }
      else
        {
          /* Not stopped by devif_poll_callback, just stop and return bstop */

          break;
        }
    }
  while (!bstop);

  /* Device polling completed, release iob */

  netdev_iob_release(dev);

  /* Restore the flat buffer */

  dev->d_buf = buf;
  netdev_unlock(dev);

  return bstop;
}

/****************************************************************************
 * Name: devif_out
 *
 * Description:
 *   Generic interface to build L2 headers
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

void devif_out(FAR struct net_driver_s *dev)
{
  if (dev->d_len == 0)
    {
      return;
    }

  switch (dev->d_lltype)
    {
#ifdef CONFIG_NET_ETHERNET
      case NET_LL_ETHERNET:
      case NET_LL_IEEE80211:
#  ifdef CONFIG_NET_IPv4
#    ifdef CONFIG_NET_IPv6
        if (IFF_IS_IPv4(dev->d_flags))
#    endif /* CONFIG_NET_IPv6 */
          {
            arp_out(dev);
          }
#  endif /* CONFIG_NET_IPv4 */
#  ifdef CONFIG_NET_IPv6
#    ifdef CONFIG_NET_IPv4
        else
#    endif /* CONFIG_NET_IPv4 */
          {
            neighbor_out(dev);
          }
#  endif /* CONFIG_NET_IPv6 */

        break;
#endif /* CONFIG_NET_ETHERNET */
      default:
        break;
    }
}

/****************************************************************************
 * Name: devif_poll_out
 *
 * Description:
 *   Generic callback before device output to build L2 headers before sending
 *
 * Assumptions:
 *   This function is called from the MAC device driver with the network
 *   locked.
 *
 ****************************************************************************/

int devif_poll_out(FAR struct net_driver_s *dev,
                   devif_poll_callback_t callback)
{
  int bstop;

  if (dev->d_len == 0)
    {
      return 0;
    }

  devif_out(dev);

  bstop = devif_loopback(dev);
  if (bstop || dev->d_len == 0)
    {
      return bstop;
    }

  if (callback)
    {
#ifdef CONFIG_NET_IPFRAG
      if (ip_fragout(dev) != OK)
        {
          netdev_iob_release(dev);
          return 1;
        }
      else if (iob_peek_queue(&dev->d_fragout) != NULL)
        {
          return devif_poll_ipfrag(dev, callback);
        }
#endif

      return callback(dev);
    }

  return 0;
}

/****************************************************************************
 * Name: devif_get_mtu
 *
 * Description:
 *   Get mtu
 *
 * Parameters:
 *   dev   Ethernet driver device structure
 *
 * Return:
 *   return (Maximum packet size - Link layer header size),
 *   if PMTUD enable return pmtu
 ****************************************************************************/

uint16_t devif_get_mtu(FAR struct net_driver_s *dev)
{
  if (dev->d_iob == NULL || dev->d_len == 0)
    {
      return dev->d_pktsize - dev->d_llhdrlen;
    }

#if (defined(CONFIG_NET_IPv6) && \
    defined(CONFIG_NET_ICMPv6) && \
    !defined(CONFIG_NET_ICMPv6_NO_STACK) && \
    CONFIG_NET_ICMPv6_PMTU_ENTRIES > 0)
  if (IFF_IS_IPv6(dev->d_flags))
    {
      FAR struct ipv6_hdr_s *ipv6 = IPv6BUF;

      if (!net_ipv6addr_cmp(ipv6->destipaddr, g_ipv6_unspecaddr))
        {
          FAR struct icmpv6_pmtu_entry *entry =
            icmpv6_find_pmtu_entry(ipv6->destipaddr);

          if (entry != NULL)
            {
              return entry->pmtu;
            }
        }
    }
#  endif

#if (defined(CONFIG_NET_IPv4) && \
    defined(CONFIG_NET_ICMP) && \
    !defined(CONFIG_NET_ICMP_NO_STACK) && \
    CONFIG_NET_ICMP_PMTU_ENTRIES > 0)
  if (IFF_IS_IPv4(dev->d_flags))
    {
      FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;

      if (!net_ipv4addr_cmp(ipv4->destipaddr, INADDR_ANY))
        {
          FAR struct icmp_pmtu_entry *entry =
            icmpv4_find_pmtu_entry(net_ip4addr_conv32(ipv4->destipaddr));

          if (entry != NULL)
            {
              return entry->pmtu;
            }
        }
    }
#  endif

  return dev->d_pktsize - dev->d_llhdrlen;
}

#endif /* CONFIG_NET */
