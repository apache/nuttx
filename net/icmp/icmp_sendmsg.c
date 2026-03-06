/****************************************************************************
 * net/icmp/icmp_sendmsg.c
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

#include <sys/types.h>
#include <sys/socket.h>
#include <limits.h>
#include <stdint.h>
#include <limits.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <netinet/in.h>
#include <net/if.h>
#include <arpa/inet.h>

#include <nuttx/semaphore.h>
#include <nuttx/mm/iob.h>
#include <nuttx/net/netconfig.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/netstats.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/icmp.h>
#ifdef CONFIG_NET_IGMP_SOCKET
#  include <nuttx/net/igmp.h>
#  include <nuttx/net/ipopt.h>
#endif

#include "utils/utils.h"
#include "socket/socket.h"
#include "netdev/netdev.h"
#include "devif/devif.h"
#include "inet/inet.h"
#include "arp/arp.h"
#include "icmp/icmp.h"

#ifdef CONFIG_NET_ICMP_SOCKET

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct icmp_sendto_s
{
  FAR struct devif_callback_s *snd_cb; /* Reference to callback instance */
  sem_t snd_sem;                       /* Use to manage the wait for send
                                        * complete */
  in_addr_t snd_toaddr;                /* The peer to send the request to */
  FAR const uint8_t *snd_buf;          /* ICMP header + data payload */
  uint16_t snd_buflen;                 /* Size of the ICMP header + data
                                        * payload */
  int16_t snd_result;                  /* 0: success; <0:negated errno on
                                        * fail */
#ifdef CONFIG_NET_IGMP_SOCKET
  bool snd_igmp;                       /* Raw IPPROTO_IGMP socket */
  uint8_t snd_ttl;                     /* TTL of an IGMP message */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sendto_request
 *
 * Description:
 *   Setup to send an ICMP request packet
 *
 * Input Parameters:
 *   dev    - The device driver structure to use in the send operation
 *   pstate - Reference to an instance of the ICMP sendto state structure
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

static void sendto_request(FAR struct net_driver_s *dev,
                           FAR struct icmp_sendto_s *pstate)
{
  FAR struct icmp_hdr_s *icmp;

#ifdef CONFIG_NET_JUMBO_FRAME
  netdev_iob_prepare_with_size(dev, pstate->snd_buflen + IPv4_HDRLEN,
                               true, UINT_MAX);
#endif

  /* Set-up to send that amount of data. */

  devif_send(dev, pstate->snd_buf, pstate->snd_buflen, IPv4_HDRLEN);
  if (dev->d_sndlen != pstate->snd_buflen)
    {
      return;
    }

  IFF_SET_IPv4(dev->d_flags);

  /* The total length to send is the size of the application data plus the
   * IP and ICMP headers (and, eventually, the Ethernet header)
   */

  dev->d_len = IPv4_HDRLEN + pstate->snd_buflen;

  /* Initialize the IP header. */

  ipv4_build_header(IPv4BUF, dev->d_len, IP_PROTO_ICMP,
                    &netdev_ipv4_srcifaddr(dev, pstate->snd_toaddr)->addr,
                    &pstate->snd_toaddr,
                    IP_TTL_DEFAULT, 0, NULL);

  /* Copy the ICMP header and payload into place after the IPv4 header */

  icmp = IPBUF(IPv4_HDRLEN);

  /* Calculate the ICMP checksum. */

  icmp->icmpchksum = 0;

#ifdef CONFIG_NET_ICMP_CHECKSUMS
  icmp->icmpchksum = ~icmp_chksum_iob(dev->d_iob);
  if (icmp->icmpchksum == 0)
    {
      icmp->icmpchksum = 0xffff;
    }
#endif

  ninfo("Outgoing ICMP packet length: %d\n", dev->d_len);

#ifdef CONFIG_NET_STATISTICS
  g_netstats.icmp.sent++;
  g_netstats.ipv4.sent++;
#endif
}

#ifdef CONFIG_NET_IGMP_SOCKET
/****************************************************************************
 * Name: sendto_igmp
 *
 * Description:
 *   Set up to send the IGMP message of a raw IPPROTO_IGMP socket.  The
 *   IPv4 header has the Router Alert option, as every IGMP message
 *   (RFC 2236 section 2, RFC 3376 section 4).  The application gives the
 *   whole IGMP message, its checksum included, as on Linux.
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

static void sendto_igmp(FAR struct net_driver_s *dev,
                        FAR struct icmp_sendto_s *pstate)
{
  uint32_t ra = HTONL(IPOPT_RA);
  struct ipv4_opt_s opt;

#ifdef CONFIG_NET_JUMBO_FRAME
  netdev_iob_prepare_with_size(dev, pstate->snd_buflen + IPv4_HDRLEN +
                               sizeof(ra), true, UINT_MAX);
#endif

  devif_send(dev, pstate->snd_buf, pstate->snd_buflen,
             IPv4_HDRLEN + sizeof(ra));
  if (dev->d_sndlen != pstate->snd_buflen)
    {
      return;
    }

  IFF_SET_IPv4(dev->d_flags);
  dev->d_len = IPv4_HDRLEN + sizeof(ra) + pstate->snd_buflen;

  memcpy(opt.data, &ra, sizeof(ra));
  opt.len = sizeof(ra);
  ipv4_build_header(IPv4BUF, dev->d_len, IP_PROTO_IGMP,
                    &dev->d_ipaddr, &pstate->snd_toaddr,
                    pstate->snd_ttl, 0, &opt);

  ninfo("Outgoing IGMP packet length: %d\n", dev->d_len);

#ifdef CONFIG_NET_STATISTICS
  g_netstats.ipv4.sent++;
#endif
}
#endif

/****************************************************************************
 * Name: sendto_eventhandler
 *
 * Description:
 *   This function is called with the network locked to perform the actual
 *   ECHO request and/or ECHO reply actions when polled by the lower, device
 *   interfacing layer.
 *
 * Input Parameters:
 *   dev        The structure of the network driver that generated the
 *              event.
 *   pvpriv     An instance of struct icmp_sendto_s cast to (void *)
 *   flags      Set of events describing why the callback was invoked
 *
 * Returned Value:
 *   Modified value of the input flags
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

static uint32_t sendto_eventhandler(FAR struct net_driver_s *dev,
                                    FAR void *pvpriv, uint32_t flags)
{
  FAR struct icmp_sendto_s *pstate = pvpriv;

  ninfo("flags: %" PRIx32 "\n", flags);

  if (pstate != NULL)
    {
      /* Check if the network is still up */

      if ((flags & NETDEV_DOWN) != 0)
        {
          nerr("ERROR: Interface is down\n");
          pstate->snd_result = -ENETUNREACH;
          goto end_wait;
        }

      /* Check:
       *   If the outgoing packet is available (it may have been claimed
       *   by a sendto event handler serving a different thread)
       * -OR-
       *   If the output buffer currently contains unprocessed incoming
       *   data.
       * -OR-
       *   If we have already sent the ECHO request
       *
       * In the first two cases, we will just have to wait for the next
       * polling cycle.
       */

      if (dev->d_sndlen <= 0 &&           /* Packet available */
          (flags & ICMP_NEWDATA) == 0)    /* No incoming data */
        {
          /* Send the ICMP echo request.  */

          ninfo("Send ICMP request\n");

#ifdef CONFIG_NET_IGMP_SOCKET
          if (pstate->snd_igmp)
            {
              sendto_igmp(dev, pstate);
            }
          else
#endif
            {
              sendto_request(dev, pstate);
            }

          if (dev->d_sndlen > 0)
            {
              pstate->snd_result = OK;
              goto end_wait;
            }
        }

      /* Continue waiting */
    }

  return flags;

end_wait:
  ninfo("Resuming\n");

  /* Do not allow any further callbacks */

  pstate->snd_cb->flags   = 0;
  pstate->snd_cb->priv    = NULL;
  pstate->snd_cb->event   = NULL;

  /* Wake up the waiting thread */

  nxsem_post(&pstate->snd_sem);
  return flags;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: icmp_sendmsg
 *
 * Description:
 *   Implements the sendmsg() operation for the case of the IPPROTO_ICMP
 *   socket.  The 'buf' parameter points to a block of memory that includes
 *   an ICMP request header, followed by any payload that accompanies the
 *   request.  The 'len' parameter includes both the size of the ICMP header
 *   and the following payload.
 *
 * Input Parameters:
 *   psock    A pointer to a NuttX-specific, internal socket structure
 *   msg      Message to send
 *   flags    Send flags
 *
 * Returned Value:
 *   On success, returns the number of characters sent.  On error, a negated
 *   errno value is returned (see sendmsg() for the list of appropriate error
 *   values.
 *
 ****************************************************************************/

ssize_t icmp_sendmsg(FAR struct socket *psock, FAR const struct msghdr *msg,
                     int flags)
{
  FAR const struct sockaddr *to;
  FAR const struct sockaddr_in *inaddr;
  FAR struct net_driver_s *dev;
  FAR struct icmp_conn_s *conn;
  FAR struct icmp_hdr_s *icmp;
  FAR const void *buf;
  socklen_t tolen;
  size_t len;
  struct icmp_sendto_s state;
  ssize_t ret;

  /* POSIX: fail with EMSGSIZE if msg_iovlen <= 0 or > IOV_MAX */

  if (msg->msg_iovlen == 0 || msg->msg_iovlen > IOV_MAX)
    {
      return -EMSGSIZE;
    }

  /* Validity check, only single iov supported */

  if (msg->msg_iovlen != 1)
    {
      nwarn("WARNING: ICMP sendmsg only supports single iov\n");
      return -ENOTSUP;
    }

  if (msg->msg_iov == NULL)
    {
      return -EINVAL;
    }

  buf   = msg->msg_iov[0].iov_base;
  len   = msg->msg_iov[0].iov_len;
  to    = msg->msg_name;
  tolen = msg->msg_namelen;

  if (len > 0 && buf == NULL)
    {
      return -EINVAL;
    }

  if (to == NULL)
    {
      /* icmp_send() */

      /* ICMP sockets cannot be bound and, hence, cannot support any
       * connection-oriented data transfer.
       */

      nwarn("WARNING: Destination address required for ICMP sendmsg\n");
      return -EDESTADDRREQ;
    }

  /* Some sanity checks */

  if (len < ICMP_HDRLEN || tolen < sizeof(struct sockaddr_in))
    {
      nwarn("WARNING: Invalid ICMP message length %zu or "
            "address length %d\n", len, tolen);
      return -EINVAL;
    }

  conn   = psock->s_conn;
  inaddr = (FAR const struct sockaddr_in *)to;

  /* Get the device that will be used to route this ICMP ECHO request */

#ifdef CONFIG_NET_BINDTODEVICE
  if (conn->sconn.s_boundto != 0)
    {
      dev = netdev_findbyindex(conn->sconn.s_boundto);
    }
  else
#endif
#ifdef CONFIG_NET_IGMP_SOCKET
  if (conn->proto == IPPROTO_IGMP && conn->mcast_ifindex != 0 &&
      IN_MULTICAST(NTOHL(inaddr->sin_addr.s_addr)))
    {
      /* IP_MULTICAST_IF of a raw IGMP socket */

      dev = netdev_findbyindex(conn->mcast_ifindex);
    }
  else
#endif
    {
      dev = netdev_findby_ripv4addr(INADDR_ANY, inaddr->sin_addr.s_addr);
    }

  if (dev == NULL)
    {
      nerr("ERROR: Not reachable\n");
      ret = -ENETUNREACH;
      goto errout;
    }

  /* Make sure the device carrier is up before sending */

  if (IFF_IS_RUNNING(dev->d_flags) == 0)
    {
      nwarn("WARNING: device is not RUNNING\n");
      ret = -EHOSTUNREACH;
      goto errout;
    }

#ifdef CONFIG_NET_IGMP_SOCKET
  /* An IGMP message is not fragmented: it must fit behind the IPv4 header
   * and the Router Alert option.
   */

  if (conn->proto == IPPROTO_IGMP &&
      len > NETDEV_PKTSIZE(dev) - (NET_LL_HDRLEN(dev) + IPv4_HDRLEN + 4))
    {
      return -EMSGSIZE;
    }

  /* As on Linux, multicast with TTL 0 does not leave the host.  NuttX does
   * not loop multicast back to local sockets, so nothing is sent.
   */

  if (conn->proto == IPPROTO_IGMP && conn->mcast_ttl == 0 &&
      IN_MULTICAST(NTOHL(inaddr->sin_addr.s_addr)))
    {
      return len;
    }
#endif

#ifndef CONFIG_NET_IPFRAG
  /* Sanity check if the request len is greater than the net payload len */

  if (len > NETDEV_PKTSIZE(dev) - (NET_LL_HDRLEN(dev) + IPv4_HDRLEN))
    {
      nerr("ERROR: Invalid packet length\n");
      return -EINVAL;
    }
#endif

  /* If we are no longer processing the same ping ID, then flush any pending
   * packets from the read-ahead buffer.
   *
   * REVISIT:  How to we free up any lingering responses if there are no
   * further pings?
   */

  icmp = (FAR struct icmp_hdr_s *)buf;
  if (psock->s_type != SOCK_RAW && (icmp->type != ICMP_ECHO_REQUEST ||
      icmp->id != conn->id || dev != conn->dev))
    {
      conn_lock(&conn->sconn);
      conn->id  = 0;
      conn->dev = NULL;

      iob_free_queue(&conn->readahead);
      conn_unlock(&conn->sconn);
    }

#ifdef CONFIG_NET_ARP_SEND
  /* Make sure that the IP address mapping is in the ARP table */

  ret = arp_send(inaddr->sin_addr.s_addr);
  if (ret < 0)
    {
      nerr("ERROR: Not reachable\n");
      goto errout;
    }
#endif

  /* Initialize the state structure */

  nxsem_init(&state.snd_sem, 0, 0);

  state.snd_result = -ENOMEM;                 /* Assume allocation failure */
  state.snd_toaddr = inaddr->sin_addr.s_addr; /* Address of the peer to send
                                               * the request */
  state.snd_buf    = buf;                     /* ICMP header + data payload */
  state.snd_buflen = len;                     /* Size of the ICMP header +
                                               * data payload */

#ifdef CONFIG_NET_IGMP_SOCKET
  /* IGMP: IP_MULTICAST_TTL (default 1) for a multicast address, else
   * IP_TTL
   */

  state.snd_igmp   = conn->proto == IPPROTO_IGMP;
  state.snd_ttl    = IN_MULTICAST(NTOHL(state.snd_toaddr)) ?
                     conn->mcast_ttl :
                     conn->ttl != 0 ? conn->ttl : IP_TTL_DEFAULT;
#endif

  conn_dev_lock(&conn->sconn, dev);

  /* Set up the callback */

  state.snd_cb = icmp_callback_alloc(dev, conn);
  if (state.snd_cb != NULL)
    {
      state.snd_cb->flags = (ICMP_POLL | NETDEV_DOWN);
      state.snd_cb->priv  = (FAR void *)&state;
      state.snd_cb->event = sendto_eventhandler;

      /* Setup to receive ICMP ECHO replies */

      if (psock->s_type != SOCK_RAW && icmp->type == ICMP_ECHO_REQUEST)
        {
          conn->id = icmp->id;
        }

      conn->dev = dev;

      /* Notify the device driver of the availability of TX data */

      netdev_txnotify(dev, ICMP_POLL);

      /* Wait for either the send to complete or for timeout to occur.
       * conn_dev_sem_timedwait will also terminate if a signal is received.
       */

      ret = conn_dev_sem_timedwait(&state.snd_sem, true,
                                   _SO_TIMEOUT(conn->sconn.s_sndtimeo),
                                   &conn->sconn, dev);
      if (ret < 0)
        {
          if (ret == -ETIMEDOUT)
            {
              /* Check if this device is on the same network as the
               * destination device.
               */

              if (!NETDEV_V4ADDR_ONLINK(dev, state.snd_toaddr))
                {
                  /* Destination address was not on the local network served
                   * by this device.  If a timeout occurs, then the most
                   * likely reason is that the destination address is not
                   * reachable.
                   */

                  ret = -ENETUNREACH;
                }
              else
                {
                  ret = -EAGAIN;
                }
            }

          state.snd_result = ret;
        }

      icmp_callback_free(dev, conn, state.snd_cb);
    }

  nxsem_destroy(&state.snd_sem);

  conn_dev_unlock(&conn->sconn, dev);

  /* Return the negated error number in the event of a failure, or the
   * number of bytes sent on success.
   */

  if (state.snd_result < 0)
    {
      nerr("ERROR: Return error=%d\n", state.snd_result);
      ret = state.snd_result;
      goto errout;
    }

  return len;

errout:
  conn_lock(&conn->sconn);
  conn->id  = 0;
  conn->dev = NULL;

  /* A datagram socket drops the replies of its last request.  A raw
   * socket keeps what it has received: the error is about this send.
   */

  if (psock->s_type != SOCK_RAW)
    {
      iob_free_queue(&conn->readahead);
    }

  conn_unlock(&conn->sconn);
  return ret;
}

#endif /* CONFIG_NET_ICMP_SOCKET */
