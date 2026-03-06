/****************************************************************************
 * net/pkt/pkt_recvmsg.c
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

#include <sys/types.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <limits.h>
#include <nuttx/debug.h>
#include <assert.h>

#include <arch/irq.h>

#include <nuttx/semaphore.h>
#include <nuttx/mm/iob.h>
#include <nuttx/mm/mempool.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/ethernet.h>

#include "netdev/netdev.h"
#include "devif/devif.h"
#include "pkt/pkt.h"
#include "socket/socket.h"
#include "utils/utils.h"
#include <netinet/if_ether.h>
#include <netpacket/packet.h>

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pkt_recvfrom_s
{
  FAR struct pkt_conn_s       *pr_conn;    /* Connection associated with the socket */
  FAR struct devif_callback_s *pr_cb;      /* Reference to callback instance */
  FAR struct msghdr           *pr_msg;     /* Receive info and buffer */
  sem_t                        pr_sem;     /* Semaphore signals recv completion */
  ssize_t                      pr_recvlen; /* The received length */
  int                          pr_result;  /* Success:OK, failure:negated errno */
  uint8_t                      pr_type;    /* Protocol type */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* This is the pool of pre-allocated pkt receive states.  The pool is used to
 * hold the state of an pkt receive until the connection receive a packet.
 * Avoid accessing stack memory across threads.
 */

MEMPOOL_DEFINE(g_pkt_state_infos, sizeof(struct pkt_recvfrom_s),
               CONFIG_NET_PKT_PREALLOC_CONNS,
               CONFIG_NET_PKT_MAX_CONNS, CONFIG_NET_PKT_ALLOC_CONNS);

/****************************************************************************
 * Name: pkt_add_recvlen
 *
 * Description:
 *   Update information about space available for new data and update size
 *   of data in buffer,  This logic accounts for the case where
 *   recvfrom_udpreadahead() sets state.pr_recvlen == -1 .
 *
 * Input Parameters:
 *   pstate   recvfrom state structure
 *   recvlen  size of new data appended to buffer
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static inline void pkt_add_recvlen(FAR struct pkt_recvfrom_s *pstate,
                                   size_t recvlen)
{
  if (pstate->pr_recvlen < 0)
    {
      pstate->pr_recvlen = 0;
    }

  pstate->pr_recvlen += recvlen;
}

/****************************************************************************
 * Name: pkt_recvfrom_newdata
 *
 * Description:
 *   Copy the read data from the packet
 *
 * Input Parameters:
 *   dev      The structure of the network driver that caused the event.
 *   pstate   recvfrom state structure
 *
 * Returned Value:
 *   None.
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

static void pkt_recvfrom_newdata(FAR struct net_driver_s *dev,
                                 FAR struct pkt_recvfrom_s *pstate)
{
  size_t pktlen = dev->d_len;
  ssize_t recvlen;
  int offset = 0;

#ifdef CONFIG_NET_TIMESTAMP
  cmsg_store_timestamp(pstate->pr_msg, &dev->d_iob->io_time,
                       pstate->pr_conn->sconn.s_options);
#endif

  /* Copy the new packet data into the user buffer */

  if (pstate->pr_type == SOCK_RAW)
    {
      offset = -NET_LL_HDRLEN(dev);
    }
  else
    {
      /* For SOCK_DGRAM, exclude the link-layer header */

      if (pktlen > NET_LL_HDRLEN(dev))
        {
          pktlen -= NET_LL_HDRLEN(dev);
        }
      else
        {
          pktlen = 0;
        }
    }

  if (pstate->pr_msg->msg_iov->iov_len < pktlen)
    {
      pstate->pr_msg->msg_flags |= MSG_TRUNC;
    }

  recvlen = MIN(pstate->pr_msg->msg_iov->iov_len, pktlen);

  recvlen = iob_copyout(pstate->pr_msg->msg_iov->iov_base,
                        dev->d_iob, recvlen, offset);

  if (recvlen <= 0)
    {
      return;
    }

  ninfo("Received %d bytes (of %d)\n", (int)recvlen, (int)pktlen);

  /* Update the accumulated size of the data read */

  pkt_add_recvlen(pstate, recvlen);
}

/****************************************************************************
 * Name: pkt_recvfrom_sender
 *
 * Description:
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 * Assumptions:
 *
 ****************************************************************************/

static inline void pkt_recvfrom_sender(int ifindex, FAR struct iob_s *iob,
                                       int l2offset, size_t framelen,
                                       FAR struct pkt_recvfrom_s *pstate)
{
  struct eth_hdr_s ethhdr;
  struct sockaddr_ll from;
  socklen_t copylen;

  if (pstate->pr_msg->msg_name != NULL)
    {
      memset(&from, 0, sizeof(from));
      from.sll_family   = AF_PACKET;
      from.sll_ifindex  = ifindex;
      from.sll_protocol = pstate->pr_type;
      from.sll_halen    = ETH_ALEN;

      if (iob != NULL && framelen >= sizeof(ethhdr) &&
          iob_copyout((FAR uint8_t *)&ethhdr, iob, sizeof(ethhdr),
                      l2offset) == sizeof(ethhdr))
        {
          memcpy(from.sll_addr, ethhdr.src, ETH_ALEN);
        }

      /* POSIX allows a too-small address buffer: copy at most the number
       * of bytes the caller provided (truncation), never more.
       */

      copylen = MIN(pstate->pr_msg->msg_namelen, sizeof(struct sockaddr_ll));
      memcpy(pstate->pr_msg->msg_name, &from, copylen);
      pstate->pr_msg->msg_namelen = sizeof(struct sockaddr_ll);
    }
}

/****************************************************************************
 * Name: pkt_recvfrom_eventhandler
 *
 * Description:
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 * Assumptions:
 *
 ****************************************************************************/

static uint32_t pkt_recvfrom_eventhandler(FAR struct net_driver_s *dev,
                                          FAR void *pvpriv, uint32_t flags)
{
  struct pkt_recvfrom_s *pstate = pvpriv;

  ninfo("flags: %" PRIx32 "\n", flags);

  /* 'priv' might be null in some race conditions (?) */

  if (pstate)
    {
      /* If a new packet is available, then complete the read action. */

#ifdef CONFIG_NET_TIMESTAMP
      if ((flags & PKT_NEWDATA) != 0 && dev->d_iob->io_conn != NULL)
        {
          pstate->pr_cb->flags = 0;
          pstate->pr_cb->priv  = NULL;
          pstate->pr_cb->event = NULL;
          pstate->pr_result    = -EAGAIN;
          nxsem_post(&pstate->pr_sem);
        }
      else
#endif

      if ((flags & PKT_NEWDATA) != 0)
        {
          /* Copy the packet */

          pkt_recvfrom_newdata(dev, pstate);

          /* We are finished. */

          ninfo("PKT done\n");

          /* Don't allow any further call backs. */

          pstate->pr_cb->flags = 0;
          pstate->pr_cb->priv  = NULL;
          pstate->pr_cb->event = NULL;

          /* Save the sender's address in the caller's 'from' location */

          pkt_recvfrom_sender(dev->d_ifindex, dev->d_iob,
                              -NET_LL_HDRLEN(dev), dev->d_len, pstate);

          /* indicate that the data has been consumed */

          flags &= ~PKT_NEWDATA;

          /* Wake up the waiting thread, returning the number of bytes
           * actually read.
           */

          nxsem_post(&pstate->pr_sem);
        }
    }

  return flags;
}

/****************************************************************************
 * Name: pkt_recvfrom_initialize
 *
 * Description:
 *   Initialize the state structure
 *
 * Input Parameters:
 *   conn     The PKT connection of interest
 *   msg      Receive info and buffer for receive data
 *   pstate   A pointer to the state structure to be initialized
 *   type     Protocol type
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

static void pkt_recvfrom_initialize(FAR struct pkt_conn_s *conn,
                                    FAR struct msghdr *msg,
                                    FAR struct pkt_recvfrom_s *pstate,
                                    uint8_t type)
{
  /* Initialize the state structure. */

  memset(pstate, 0, sizeof(struct pkt_recvfrom_s));
  nxsem_init(&pstate->pr_sem, 0, 0); /* Doesn't really fail */

  pstate->pr_conn = conn;
  pstate->pr_msg  = msg;
  pstate->pr_type = type;
}

/* The only un-initialization that has to be performed is destroying the
 * semaphore.
 */

#define pkt_recvfrom_uninitialize(s) nxsem_destroy(&(s)->pr_sem)

/****************************************************************************
 * Name: pkt_recvfrom_result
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

static ssize_t pkt_recvfrom_result(int result,
                                   FAR struct pkt_recvfrom_s *pstate)
{
  /* Check for a error/timeout detected by the event handler.  Errors are
   * signaled by negative errno values for the rcv length
   */

  if (pstate->pr_result < 0)
    {
      /* This might return EAGAIN on a timeout or ENOTCONN on loss of
       * connection (TCP only)
       */

      return pstate->pr_result;
    }

  /* If conn_dev_sem_timedwait failed, then we were probably reawakened by a
   * signal. In this case, conn_dev_sem_timedwait will have returned negated
   * errno appropriately.
   */

  if (result < 0)
    {
      return result;
    }

  return pstate->pr_recvlen;
}

/****************************************************************************
 * Name: pkt_readdata
 *
 * Description:
 *   Copy the buffered data to the user buffer based on the flag errmsg.
 *
 * Input Parameters:
 *   pstate       The state structure of the recv operation
 *
 * Returned Value:
 *   copy length or -ENODATA
 *
 * Assumptions:
 *   The network is locked.
 *
 ****************************************************************************/

static void append_timestamp(FAR struct pkt_recvfrom_s *pstate,
                             FAR struct iob_s *iob)
{
#ifdef CONFIG_NET_TIMESTAMP
  FAR struct pkt_conn_s *conn = pstate->pr_conn;
  cmsg_store_timestamp(pstate->pr_msg, &iob->io_time,
                       conn->sconn.s_options);
#endif
}

#ifdef CONFIG_NET_TIMESTAMP
static void append_timestamping(FAR struct pkt_recvfrom_s *pstate,
                                FAR struct iob_s *iob)
{
  struct timespec ts[3];

  memset(&ts, 0, sizeof(ts));

  ts[0].tv_sec = iob->io_time.tv_sec;
  ts[0].tv_nsec = iob->io_time.tv_nsec;
  ts[2].tv_sec = iob->io_time.tv_sec;
  ts[2].tv_nsec = iob->io_time.tv_nsec;

  cmsg_append(pstate->pr_msg, SOL_SOCKET, SO_TIMESTAMPING, &ts,
              sizeof(ts));
  pstate->pr_msg->msg_flags |= MSG_ERRQUEUE;
}
#endif

static inline int pkt_readdata(FAR struct pkt_recvfrom_s *pstate,
                            FAR struct iob_queue_s *iobq,
                            CODE void (*tsfunc)(FAR struct pkt_recvfrom_s *,
                                                FAR struct iob_s *))
{
  FAR struct pkt_conn_s *conn = pstate->pr_conn;
  FAR struct net_driver_s *dev;
  FAR struct iob_s *iob;
  int recvlen;
  int offset = 0;

  /* Check there is any packets already buffered in a read-ahead buffer. */

  pstate->pr_recvlen = -ENODATA;

  if ((iob = iob_remove_queue(iobq)) != NULL)
    {
      DEBUGASSERT(iob->io_pktlen > 0);

      /* Copy to user */

      dev = pkt_find_device(conn);

      if (pstate->pr_type == SOCK_DGRAM)
        {
          if (dev != NULL)
            {
              /* For SOCK_DGRAM, we need skip the l2 header */

              offset = NET_LL_HDRLEN(dev);
            }
          else
            {
              offset = sizeof(struct eth_hdr_s);
            }
        }

      if (iob->io_pktlen > offset &&
          pstate->pr_msg->msg_iov->iov_len < iob->io_pktlen - offset)
        {
          pstate->pr_msg->msg_flags |= MSG_TRUNC;
        }

      recvlen = iob_copyout(pstate->pr_msg->msg_iov->iov_base, iob,
                            pstate->pr_msg->msg_iov->iov_len, offset);

      /* Update the accumulated size of the data read */

      pstate->pr_recvlen = recvlen;

      ninfo("Received %d bytes (of %u)\n", recvlen, iob->io_pktlen);

      tsfunc(pstate, iob);

      /* Fill in the sender's address information if requested */

      if (dev != NULL && pstate->pr_msg->msg_name != NULL)
        {
          pkt_recvfrom_sender(dev->d_ifindex, iob, 0,
                              iob->io_pktlen, pstate);
        }

      /* And free the I/O buffer chain */

      iob_free_chain(iob);
    }

    return pstate->pr_recvlen;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pkt_recvmsg
 *
 * Description:
 *   Implements the socket recvmsg interface for the case of the AF_INET
 *   and AF_INET6 address families.  pkt_recvmsg() receives messages from
 *   a socket, and may be used to receive data on a socket whether or not it
 *   is connection-oriented.
 *
 *   If 'msg_name' is not NULL, and the underlying protocol provides the
 *   source address, this source address is filled in.  The argument
 *   'msg_namelen' is initialized to the size of the buffer associated with
 *   msg_name, and modified on return to indicate the actual size of the
 *   address stored there.
 *
 * Input Parameters:
 *   psock    A pointer to a NuttX-specific, internal socket structure
 *   msg      Buffer to receive the message
 *   flags    Receive flags
 *
 * Returned Value:
 *   On success, returns the number of characters received. If no data is
 *   available to be received and the peer has performed an orderly shutdown,
 *   recvmsg() will return 0.  Otherwise, on errors, a negated errno value is
 *   returned (see recvmsg() for the list of appropriate error values).
 *
 ****************************************************************************/

ssize_t pkt_recvmsg(FAR struct socket *psock, FAR struct msghdr *msg,
                    int flags)
{
  FAR struct sockaddr_ll *from = msg->msg_name;
  FAR socklen_t *fromlen = &msg->msg_namelen;
  FAR struct pkt_conn_s *conn = psock->s_conn;
  FAR struct net_driver_s *dev;
  struct pkt_recvfrom_s *state;
  ssize_t ret = 0;

  /* If a 'from' address has been provided, verify that it is large
   * enough to hold this address family.
   */

  if (from != NULL && *fromlen < sizeof(sa_family_t))
    {
      nerr("ERROR: pkt_recvmsg: 'from' buffer too small "
           "(%d < %zu)\n", *fromlen, sizeof(struct sockaddr_ll));
      return -EINVAL;
    }

  /* POSIX: fail with EMSGSIZE if msg_iovlen <= 0 or > IOV_MAX */

  if (msg->msg_iovlen == 0 || msg->msg_iovlen > IOV_MAX)
    {
      return -EMSGSIZE;
    }

  if (msg->msg_iovlen != 1)
    {
      nwarn("WARNING: pkt_recvmsg: "
            "multiple iovecs not supported (iovlen=%d)\n",
            (int)msg->msg_iovlen);
      return -ENOTSUP;
    }

  if (msg->msg_iov == NULL)
    {
      return -EINVAL;
    }

  if (msg->msg_iov[0].iov_len > 0 && msg->msg_iov[0].iov_base == NULL)
    {
      return -EINVAL;
    }

  if (psock->s_type != SOCK_DGRAM && psock->s_type != SOCK_RAW)
    {
      nerr("ERROR: Unsupported socket type: %d\n", psock->s_type);
      return -ENOSYS;
    }

  /* Clear flags that may be returned */

  msg->msg_flags = 0;

  /* Get the device driver that will service this transfer */

  dev  = pkt_find_device(conn);
  if (dev == NULL)
    {
      nerr("ERROR: pkt_recvmsg: no device found for connection\n");
      return -ENODEV;
    }

  /* Perform the packet recvfrom() operation */

  /* Initialize the state structure.  This is done with the network
   * locked because we don't want anything to happen until we are ready.
   */

  state = mempool_zallocate(&g_pkt_state_infos, UINT_MAX);

  if (state == NULL)
    {
      nerr("ERROR: Failed to allocate pkt receive state\n");
      return -ENOMEM;
    }

  pkt_recvfrom_initialize(conn, msg, state, psock->s_type);

  conn_dev_lock(&conn->sconn, dev);

#ifdef CONFIG_NET_TIMESTAMP
  if (flags & MSG_ERRQUEUE)
    {
      if (!IOB_QEMPTY(&conn->sconn.s_errahead))
        {
          ret = pkt_readdata(state, &conn->sconn.s_errahead,
                             append_timestamping);
        }
      else
        {
          ret = -EAGAIN;
        }
    }
  else
#endif

  /* Check if there is buffered read-ahead data for this socket.  We may have
   * already received the response to previous command.
   */

  if (!IOB_QEMPTY(&conn->readahead))
    {
      ret = pkt_readdata(state, &conn->readahead, append_timestamp);
    }
  else if (_SS_ISNONBLOCK(conn->sconn.s_flags) ||
           (flags & MSG_DONTWAIT) != 0)
    {
      /* Handle non-blocking PKT sockets */

      ret = -EAGAIN;
    }
  else
    {
      /* TODO pkt_recvfrom_initialize() expects from to be of type
       * sockaddr_in, but in our case is sockaddr_ll
       */

#if 0
      ret = pkt_connect(conn, NULL);
      if (ret < 0)
        {
          goto errout_with_state;
        }
#endif

      /* Set up the callback in the connection */

      state->pr_cb = pkt_callback_alloc(dev, conn);
      if (state->pr_cb)
        {
          state->pr_cb->flags  = (PKT_NEWDATA | PKT_POLL);
          state->pr_cb->priv   = (FAR void *)state;
          state->pr_cb->event  = pkt_recvfrom_eventhandler;

          /* Wait for either the receive to complete or for an error/timeout
           * to occur. NOTES:  (1) conn_dev_sem_timedwait will also terminate
           * if a signal is received, (2) the network is locked!  It will be
           * un-locked while the task sleeps and automatically re-locked when
           * the task restarts.
           */

          ret = conn_dev_sem_timedwait(&state->pr_sem, true,
                                       _SO_TIMEOUT(conn->sconn.s_rcvtimeo),
                                       &conn->sconn, dev);
          if (ret == -ETIMEDOUT)
            {
              /* A frame can come after the timeout and before the wait
               * gets the lock again.  Keep that frame.
               */

              ret = state->pr_recvlen > 0 ? OK : -EAGAIN;
            }

          /* Make sure that no further events are processed */

          pkt_callback_free(dev, conn, state->pr_cb);
          ret = pkt_recvfrom_result(ret, state);
        }
      else
        {
          nerr("ERROR: pkt_recvmsg: failed to allocate callback\n");
          ret = -EBUSY;
        }
    }

  conn_dev_unlock(&conn->sconn, dev);
  pkt_recvfrom_uninitialize(state);
  mempool_release(&g_pkt_state_infos, state);

  return ret;
}

#endif /* CONFIG_NET */
