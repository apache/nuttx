/****************************************************************************
 * net/udp/udp_recvfrom.c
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

#include <string.h>
#include <errno.h>
#include <nuttx/debug.h>
#include <assert.h>

#include <sys/time.h>
#include <nuttx/semaphore.h>
#include <nuttx/net/net.h>
#include <nuttx/mm/mempool.h>
#include <nuttx/mm/iob.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/udp.h>
#include <nuttx/tls.h>
#include <netinet/in.h>

#include "netdev/netdev.h"
#include "devif/devif.h"
#include "udp/udp.h"
#include "socket/socket.h"
#include "utils/utils.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct udp_recvfrom_s
{
  FAR struct udp_conn_s   *ir_conn;      /* Connection associated with the socket */
  FAR struct devif_callback_s *ir_cb;    /* Reference to callback instance */
  FAR struct msghdr       *ir_msg;       /* Receive info and buffer */
  sem_t                    ir_sem;       /* Semaphore signals recv completion */
  ssize_t                  ir_recvlen;   /* The received length */
  int                      ir_result;    /* Success:OK, failure:negated errno */
  int                      ir_flags;     /* Flags on received message.  */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* This is the pool of pre-allocated UDP receive state structures. The pool
 * is defined for potential future use in managing UDP receive operations
 * that may require dynamic allocation of state information. Currently,
 * UDP receive operations use stack-allocated state structures.
 */

MEMPOOL_DEFINE(g_udp_state_infos, sizeof(struct udp_recvfrom_s),
               CONFIG_NET_UDP_PREALLOC_CONNS,
               CONFIG_NET_UDP_MAX_CONNS, CONFIG_NET_UDP_ALLOC_CONNS);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_NET_SOCKOPTS
static void udp_recvpktinfo(FAR struct udp_recvfrom_s *pstate,
                            FAR const struct udp_srcaddr_s *srcaddr,
                            uint8_t ifindex)
{
  FAR struct msghdr     *msg  = pstate->ir_msg;
  FAR struct udp_conn_s *conn = pstate->ir_conn;

#ifdef CONFIG_NET_IPv4
  if (conn->domain == PF_INET &&
      _SO_GETOPT(conn->sconn.s_options, IP_PKTINFO))
    {
      struct in_pktinfo pktinfo;

      pktinfo.ipi_ifindex         = ifindex;
      pktinfo.ipi_addr.s_addr     = srcaddr->sa_addr.in4;
      pktinfo.ipi_spec_dst.s_addr = conn->u.ipv4.laddr;

      cmsg_append(msg, IPPROTO_IP, IP_PKTINFO, &pktinfo, sizeof(pktinfo));
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (conn->domain == PF_INET6 &&
      _SO_GETOPT(conn->sconn.s_options, IPV6_RECVPKTINFO))
    {
      struct in6_pktinfo pktinfo;

      pktinfo.ipi6_ifindex = ifindex;
      net_ipv6addr_copy(&pktinfo.ipi6_addr, srcaddr->sa_addr.in6);

      cmsg_append(msg, IPPROTO_IPV6, IPV6_PKTINFO, &pktinfo,
                  sizeof(pktinfo));
    }
#endif
}
#else
#define udp_recvpktinfo(p, s, i) {(void)(p); (void)(s); (void)(i);}
#endif

/****************************************************************************
 * Name: udp_recvaddr
 *
 * Description:
 *   Report the source of a received datagram to the caller: rebuild the
 *   socket address from the compact form, store it in msghdr.msg_name and
 *   append the ancillary packet info.  The fields that the compact form does
 *   not carry (sin6_flowinfo, sin6_scope_id, sin_zero[]) are reported as
 *   zero.
 *
 ****************************************************************************/

static void udp_recvaddr(FAR struct udp_recvfrom_s *pstate,
                         FAR const struct udp_srcaddr_s *srcaddr,
                         uint8_t ifindex)
{
  FAR struct msghdr *msg = pstate->ir_msg;

  /* Only recvfrom()/recvmsg() with a msg_name buffer needs a socket address,
   * so keep the whole conversion out of the recv() path.
   */

  if (msg->msg_name != NULL)
    {
      union
      {
#ifdef CONFIG_NET_IPv4
        struct sockaddr_in  in4;
#endif
#ifdef CONFIG_NET_IPv6
        struct sockaddr_in6 in6;
#endif
      } from;

      socklen_t fromlen = 0;

      memset(&from, 0, sizeof(from));

#ifdef CONFIG_NET_IPv6
      if (srcaddr->sa_family == AF_INET6)
        {
          from.in6.sin6_family = AF_INET6;
          from.in6.sin6_port   = srcaddr->sa_port;
          net_ipv6addr_copy(from.in6.sin6_addr.s6_addr,
                            srcaddr->sa_addr.in6);
          fromlen = sizeof(struct sockaddr_in6);
        }
#endif

#ifdef CONFIG_NET_IPv4
      if (srcaddr->sa_family == AF_INET)
        {
          from.in4.sin_family = AF_INET;
          from.in4.sin_port   = srcaddr->sa_port;
          net_ipv4addr_copy(from.in4.sin_addr.s_addr, srcaddr->sa_addr.in4);
          fromlen = sizeof(struct sockaddr_in);
        }
#endif

      msg->msg_namelen = fromlen > msg->msg_namelen ?
                         msg->msg_namelen : fromlen;
      memcpy(msg->msg_name, &from, msg->msg_namelen);
    }

  udp_recvpktinfo(pstate, srcaddr, ifindex);
}

/****************************************************************************
 * Name: udp_recvfrom_newdata
 *
 * Description:
 *   Copy the read data from the packet
 *
 * Input Parameters:
 *   dev      The structure of the network driver that generated the event
 *   pstate   recvfrom state structure
 *
 * Returned Value:
 *   None.
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

static inline void udp_recvfrom_newdata(FAR struct net_driver_s *dev,
                                        FAR struct udp_recvfrom_s *pstate)
{
  ssize_t recvlen;
  int offset;

  /* Copy the new appdata into the user buffer */

  offset = dev->d_appdata - dev->d_iob->io_data - dev->d_iob->io_offset;

  recvlen = iob_copyout_iov(pstate->ir_msg->msg_iov,
                            pstate->ir_msg->msg_iovlen,
                            dev->d_iob, dev->d_len, offset);

  /* Update the size of the data read */

  pstate->ir_recvlen = recvlen;

  dev->d_len = 0;
}

static inline void udp_readahead(struct udp_recvfrom_s *pstate)
{
  FAR struct udp_conn_s *conn = pstate->ir_conn;
  FAR struct iob_s *iob;

  /* Check there is any UDP datagram already buffered in a read-ahead
   * buffer.
   */

  pstate->ir_recvlen = -1;

  if ((iob = conn->readahead) != NULL)
    {
      int recvlen;
      int offset = 0;
      int pos;
      uint16_t datalen = 0;
      uint8_t src_addr_size = 0;
      uint8_t ifindex;
      uint8_t meta[UDP_READAHEAD_META_SIZE];
      struct udp_srcaddr_s srcaddr;

      memset(&srcaddr, 0, sizeof(srcaddr));

      /* Unflatten saved connection information
       * Layout: |datalen|ifindex|src_addr_size|src_addr|[timestamp]|data|
       */

      recvlen = iob_copyout(meta, iob, sizeof(meta), offset);
      offset += sizeof(meta);
      DEBUGASSERT(recvlen == sizeof(meta));

      pos = 0;
      memcpy(&datalen, &meta[pos], sizeof(datalen));
      pos += sizeof(datalen);
#ifdef CONFIG_NETDEV_IFINDEX
      ifindex = meta[pos++];
#else
      ifindex = 1;
#endif
      src_addr_size = meta[pos++];
      DEBUGASSERT(pos == UDP_READAHEAD_META_SIZE);

      recvlen = iob_copyout((FAR uint8_t *)&srcaddr, iob, src_addr_size,
                            offset);
      offset += src_addr_size;
      DEBUGASSERT(recvlen == src_addr_size);

#ifdef CONFIG_NET_TIMESTAMP
      cmsg_store_timestamp(pstate->ir_msg, &iob->io_time,
                           conn->sconn.s_options);
#endif

      /* Copy to user buffer(s) */

      recvlen = iob_copyout_iov(pstate->ir_msg->msg_iov,
                                pstate->ir_msg->msg_iovlen,
                                iob, datalen, offset);

      /* Update the accumulated size of the data read */

      pstate->ir_recvlen = recvlen;

      ninfo("Received %d bytes (of %d, total %d)\n",
            recvlen, datalen, iob->io_pktlen);

      udp_recvaddr(pstate, &srcaddr, ifindex);

      /* Remove the packet from the head of the I/O buffer chain. */

      if (!(pstate->ir_flags & MSG_PEEK))
        {
          if (offset + datalen >= iob->io_pktlen)
            {
              iob_free_chain(iob);
              conn->readahead = NULL;
            }
          else
            {
              conn->readahead = iob_trimhead(iob, offset + datalen);
            }
        }
    }
}

/****************************************************************************
 * Name: udp_sender
 *
 * Description:
 *   Getting the sender's address from the UDP packet
 *
 * Input Parameters:
 *   dev    - The device driver data structure
 *   pstate - the recvfrom state structure
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

static inline void udp_sender(FAR struct net_driver_s *dev,
                              FAR struct udp_recvfrom_s *pstate)
{
  struct udp_srcaddr_s srcaddr;

  /* Get the family from the packet type, IP address from the IP header, and
   * the port number from the UDP header.
   */

#ifdef CONFIG_NET_IPv6
#ifdef CONFIG_NET_IPv4
  if (IFF_IS_IPv6(dev->d_flags))
#endif
    {
      FAR struct udp_hdr_s *udp   = UDPIPv6BUF;
      FAR struct ipv6_hdr_s *ipv6 = IPv6BUF;

      srcaddr.sa_family = AF_INET6;
      srcaddr.sa_port   = udp->srcport;

      net_ipv6addr_copy(srcaddr.sa_addr.in6, ipv6->srcipaddr);
    }
#endif /* CONFIG_NET_IPv6 */

#ifdef CONFIG_NET_IPv4
#ifdef CONFIG_NET_IPv6
  else
#endif
    {
#ifdef CONFIG_NET_IPv6
      FAR struct udp_conn_s *conn = pstate->ir_conn;

      if (conn->domain == PF_INET6)
        {
          /* Hybrid dual-stack IPv6/IPv4 implementations recognize a special
           * class of addresses, the IPv4-mapped IPv6 addresses.
           */

          FAR struct udp_hdr_s *udp   = UDPIPv4BUF;
          FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;
          in_addr_t ipv4addr;

          /* Encode the IPv4 address as an IPv4-mapped IPv6 address */

          srcaddr.sa_family = AF_INET6;
          srcaddr.sa_port   = udp->srcport;

          ipv4addr = net_ip4addr_conv32(ipv4->srcipaddr);
          ip6_map_ipv4addr(ipv4addr, srcaddr.sa_addr.in6);
        }
      else
#endif
        {
          FAR struct udp_hdr_s *udp   = UDPIPv4BUF;
          FAR struct ipv4_hdr_s *ipv4 = IPv4BUF;

          srcaddr.sa_family = AF_INET;
          srcaddr.sa_port   = udp->srcport;

          net_ipv4addr_copy(srcaddr.sa_addr.in4,
                            net_ip4addr_conv32(ipv4->srcipaddr));
        }
    }
#endif /* CONFIG_NET_IPv4 */

#ifdef CONFIG_NETDEV_IFINDEX
  udp_recvaddr(pstate, &srcaddr, dev->d_ifindex);
#else
  udp_recvaddr(pstate, &srcaddr, 1);
#endif
}

/****************************************************************************
 * Name: udp_terminate
 *
 * Description:
 *   Terminate the UDP transfer.
 *
 * Input Parameters:
 *   pstate - The recvfrom state structure
 *   result - The result of the operation
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void udp_terminate(FAR struct udp_recvfrom_s *pstate, int result)
{
  /* Don't allow any further UDP call backs. */

  pstate->ir_cb->flags = 0;
  pstate->ir_cb->priv  = NULL;
  pstate->ir_cb->event = NULL;

  /* Save the result of the transfer */

  pstate->ir_result    = result;

  /* Wake up the waiting thread, returning the number of bytes
   * actually read.
   */

  nxsem_post(&pstate->ir_sem);
}

/****************************************************************************
 * Name: udp_eventhandler
 *
 * Description:
 *   This function is called with the network locked to perform the actual
 *   UDP receive operation via by the lower, device interfacing layer.
 *
 * Input Parameters:
 *   dev      The structure of the network driver that generated the event.
 *   pvpriv   An instance of struct udp_recvfrom_s cast to void*
 *   flags    Set of events describing why the callback was invoked
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

static uint32_t udp_eventhandler(FAR struct net_driver_s *dev,
                                 FAR void *pvpriv, uint32_t flags)
{
  FAR struct udp_recvfrom_s *pstate = pvpriv;

  ninfo("flags: %" PRIx32 "\n", flags);

  /* 'priv' might be null in some race conditions (?) */

  if (pstate)
    {
      /* If the network device has gone down, then we will have terminate
       * the wait now with an error.
       */

      if ((flags & NETDEV_DOWN) != 0)
        {
          /* Terminate the transfer with an error. */

          nerr("ERROR: Network is down\n");
          udp_terminate(pstate, -ENETUNREACH);
        }

#ifdef CONFIG_NET_TIMESTAMP
      /* TX timestamp loopback packet: io_conn was set on the send
       * path.  Data is already in s_errahead (queued by udp_input).
       * Wake up MSG_ERRQUEUE waiter if present, otherwise ignore.
       * Must be checked before normal UDP_NEWDATA handling.
       */

      else if ((flags & UDP_NEWDATA) != 0 &&
               dev->d_iob->io_conn != NULL)
        {
          /* TX timestamp loopback packet: io_conn was set on the send
           * path.  Blocking recvfrom does not handle MSG_ERRQUEUE,
           * return -EAGAIN so the caller can retry.
           */

          udp_terminate(pstate, -EAGAIN);
        }
#endif

      /* If new data is available, then complete the read action. */

      else if ((flags & UDP_NEWDATA) != 0)
        {
          /* Save packet timestamp, if requested */

#ifdef CONFIG_NET_TIMESTAMP
          cmsg_store_timestamp(pstate->ir_msg, &dev->d_iob->io_time,
                               pstate->ir_conn->sconn.s_options);
#endif

          /* Save the sender's address in the caller's 'from' location */

          udp_sender(dev, pstate);

          /* Copy the data from the packet */

          udp_recvfrom_newdata(dev, pstate);

          /* We are finished. */

          ninfo("UDP done\n");

          /* Don't allow any further UDP call backs. */

          udp_terminate(pstate, OK);

          /* In read-ahead mode, UDP_NEWDATA and iob need to be reserved
           * and let udp_callback to call net_dataevent and put this packet
           * into conn->readahead
           */

          if (!(pstate->ir_flags & MSG_PEEK))
            {
              /* Indicate that the data has been consumed */

              flags &= ~UDP_NEWDATA;

              /* Indicate no data in the buffer */

              netdev_iob_release(dev);
            }
        }
    }

  return flags;
}

/****************************************************************************
 * Name: udp_recvfrom_initialize
 *
 * Description:
 *   Initialize the state structure
 *
 * Input Parameters:
 *   conn     The UDP connection of interest
 *   msg      Receive info and buffer for receive data
 *   pstate   A pointer to the state structure to be initialized
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

static void udp_recvfrom_initialize(FAR struct udp_conn_s *conn,
                                    FAR struct msghdr *msg,
                                    FAR struct udp_recvfrom_s *pstate,
                                    int flags)
{
  /* Initialize the state structure. */

  memset(pstate, 0, sizeof(struct udp_recvfrom_s));
  nxsem_init(&pstate->ir_sem, 0, 0); /* Doesn't really fail */

  pstate->ir_msg   = msg;
  pstate->ir_flags = flags;

  /* Set up the start time for the timeout */

  pstate->ir_conn = conn;
}

/* The only un-initialization that has to be performed is destroying the
 * semaphore.
 */

#define udp_recvfrom_uninitialize(s) nxsem_destroy(&(s)->ir_sem)

/****************************************************************************
 * Name: udp_recvfrom_result
 *
 * Description:
 *   Evaluate the result of the recv operations
 *
 * Input Parameters:
 *   result   The result of the conn_dev_sem_timedwait operation
 *            (may indicate EINTR)
 *   pstate   A pointer to the state structure to be initialized
 *
 * Returned Value:
 *   The result of the recv operation with errno set appropriately
 *
 * Assumptions:
 *
 ****************************************************************************/

static ssize_t udp_recvfrom_result(int result, struct udp_recvfrom_s *pstate)
{
  /* Check for a error/timeout detected by the event handler.  Errors are
   * signaled by negative errno values for the rcv length
   */

  if (pstate->ir_result < 0)
    {
      /* This might return EAGAIN on a timeout or ENOTCONN on loss of
       * connection (TCP only)
       */

      return pstate->ir_result;
    }

  /* If conn_dev_sem_timedwait failed, then we were probably reawakened by a
   * signal. In this case, conn_dev_sem_timedwait will have returned negated
   * errno appropriately.
   */

  if (result < 0)
    {
      return result;
    }

  return pstate->ir_recvlen;
}

/****************************************************************************
 * Name: udp_notify_recvcpu
 *
 * Description:
 *   This function will check current cpu id with conn->rcvcpu, if
 *   not same, then use netdev_notify_recvcpu to notify the new cpu id
 *
 * Input Parameters:
 *   conn    - A reference to UDP connection structure.
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   conn is not NULL.
 *
 ****************************************************************************/

#ifdef CONFIG_NETDEV_RSS
static void udp_notify_recvcpu(FAR struct udp_conn_s *conn)
{
  int cpu;

  if (!conn)
    {
      return;
    }

  cpu = this_cpu();
  if (cpu != conn->rcvcpu)
    {
      if (conn->domain == PF_INET)
        {
          netdev_notify_recvcpu(conn->dev, cpu, conn->domain,
                                &(conn->u.ipv4.laddr), conn->lport,
                                &(conn->u.ipv4.raddr), conn->rport);
        }
      else
        {
          netdev_notify_recvcpu(conn->dev, cpu, conn->domain,
                                &(conn->u.ipv6.laddr), conn->lport,
                                &(conn->u.ipv6.raddr), conn->rport);
        }

      conn->rcvcpu = cpu;
    }
}
#else
#  define udp_notify_recvcpu(c)
#endif /* CONFIG_NETDEV_RSS */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: psock_udp_recvfrom
 *
 * Description:
 *   Perform the recvfrom operation for a UDP SOCK_DGRAM
 *
 * Input Parameters:
 *   psock  Pointer to the socket structure for the SOCK_DRAM socket
 *   msg    Receive info and buffer for receive data
 *
 * Returned Value:
 *   On success, returns the number of characters received.  On  error,
 *   -errno is returned (see recvfrom for list of errnos).
 *
 * Assumptions:
 *
 ****************************************************************************/

ssize_t psock_udp_recvfrom(FAR struct socket *psock, FAR struct msghdr *msg,
                           int flags)
{
  FAR struct udp_conn_s *conn = psock->s_conn;
  FAR struct net_driver_s *dev;
  struct udp_callback_s info;
  FAR struct udp_recvfrom_s *state;
  ssize_t ret;

  /* Perform the UDP recvfrom() operation */

  if (msg->msg_iovlen == 0)
    {
      return -EMSGSIZE;
    }

  /* Initialize the state structure.  This is done with the network locked
   * because we don't want anything to happen until we are ready.
   */

  state = mempool_allocate(&g_udp_state_infos,
                           _SO_TIMEOUT(conn->sconn.s_rcvtimeo));

  if (state == NULL)
    {
      nerr("ERROR: Failed to allocate udp receive state\n");
      return -ENOMEM;
    }

  udp_recvfrom_initialize(conn, msg, state, flags);

  /* Get the device that will handle the packet transfers.  This may be
   * NULL if the UDP socket is bound to INADDR_ANY.  In that case, no
   * NETDEV_DOWN notifications will be received.
   */

  dev = udp_find_laddr_device(conn);

  conn_dev_lock(&conn->sconn, dev);

#ifdef CONFIG_NET_TIMESTAMP
  if (flags & MSG_ERRQUEUE)
    {
      if (!IOB_QEMPTY(&conn->sconn.s_errahead))
        {
          FAR struct iob_s *iob;
          struct timespec ts[3];

          iob = iob_remove_queue(&conn->sconn.s_errahead);
          DEBUGASSERT(iob != NULL);

          state->ir_recvlen = iob_copyout(msg->msg_iov->iov_base, iob,
                                          msg->msg_iov->iov_len, 0);

          memset(&ts, 0, sizeof(ts));
          ts[0].tv_sec  = iob->io_time.tv_sec;
          ts[0].tv_nsec = iob->io_time.tv_nsec;
          ts[2].tv_sec  = iob->io_time.tv_sec;
          ts[2].tv_nsec = iob->io_time.tv_nsec;

          cmsg_append(msg, SOL_SOCKET, SO_TIMESTAMPING, &ts, sizeof(ts));
          msg->msg_flags |= MSG_ERRQUEUE;

          iob_free_chain(iob);
          ret = state->ir_recvlen;
        }
      else
        {
          /* MSG_ERRQUEUE only supports non-blocking mode */

          ret = -EAGAIN;
        }

      goto errout_with_state;
    }
#endif

  /* Copy the read-ahead data from the packet */

  udp_readahead(state);

  /* The default return value is the number of bytes that we just copied
   * into the user buffer.  We will return this if the socket has become
   * disconnected or if the user request was completely satisfied with
   * data from the readahead buffers.
   */

  ret = state->ir_recvlen;

  /* Handle non-blocking UDP sockets */

  if (_SS_ISNONBLOCK(conn->sconn.s_flags) || (flags & MSG_DONTWAIT) != 0)
    {
      /* Return the number of bytes read from the read-ahead buffer if
       * something was received (already in 'ret'); EAGAIN if not.
       */

      if (ret < 0)
        {
          /* Nothing was received */

          ret = -EAGAIN;
        }
    }

  /* It is okay to block if we need to.  If there is space to receive
   * anything more, then we will wait to receive the data. Otherwise
   * return the number of bytes read from the read-ahead buffer
   * (already in 'ret').
   *
   * NOTE: that udp_readahead() may set state->ir_recvlen == -1.
   */

  else if (state->ir_recvlen <= 0)
    {
      /* Set up the callback in the connection */

      state->ir_cb = udp_callback_alloc(dev, conn);
      if (state->ir_cb)
        {
          /* Set up the callback in the connection */

          state->ir_cb->flags = (UDP_NEWDATA | NETDEV_DOWN);
          state->ir_cb->priv  = (FAR void *)state;
          state->ir_cb->event = udp_eventhandler;

          /* Push a cancellation point onto the stack.  This will be
           * called if the thread is canceled.
           */

          info.dev  = dev;
          info.conn = conn;
          info.udp_cb = state->ir_cb;
          info.sem = &state->ir_sem;
          tls_cleanup_push(tls_get_info(), udp_callback_cleanup, &info);

          /* Wait for either the receive to complete or for an error/timeout
           * to occur.  conn_dev_sem_timedwait will also terminate if a
           * signal is received.
           */

          ret = conn_dev_sem_timedwait(&state->ir_sem, true,
                                       _SO_TIMEOUT(conn->sconn.s_rcvtimeo),
                                       &conn->sconn, dev);
          tls_cleanup_pop(tls_get_info(), 0);
          if (ret == -ETIMEDOUT)
            {
              ret = -EAGAIN;
            }

          /* Make sure that no further events are processed */

          udp_callback_free(dev, conn, state->ir_cb);
          ret = udp_recvfrom_result(ret, state);
        }
      else
        {
          nwarn("WARNING: Failed to allocate UDP recv callback\n");
          ret = -EBUSY;
        }
    }

#ifdef CONFIG_NET_TIMESTAMP
errout_with_state:
#endif
  conn_dev_unlock(&conn->sconn, dev);
  udp_notify_recvcpu(conn);

  udp_recvfrom_uninitialize(state);
  mempool_release(&g_udp_state_infos, state);
  return ret;
}

#endif /* CONFIG_NET && CONFIG_NET_UDP */
