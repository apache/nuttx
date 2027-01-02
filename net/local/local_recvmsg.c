/****************************************************************************
 * net/local/local_recvmsg.c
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
#include <sys/types.h>
#include <sys/socket.h>
#include <inttypes.h>
#include <unistd.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <fcntl.h>
#include <string.h>

#include <nuttx/kmalloc.h>
#include <nuttx/fs/fs.h>
#include <nuttx/net/net.h>

#include "socket/socket.h"
#include "local/local.h"
#include "utils/utils.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: psock_fifo_read
 *
 * Description:
 *   A thin layer around local_fifo_read that handles socket-related loss-of-
 *   connection events.  intr: a signal can end the wait for the first
 *   byte (the start of a message, not the rest of a datagram).
 *
 ****************************************************************************/

static int psock_fifo_read(FAR struct socket *psock, FAR void *buf,
                           size_t offset, FAR size_t *readlen,
                           int flags, bool once, bool intr)
{
  FAR struct local_conn_s *conn = psock->s_conn;
  int ret;

  if (flags & MSG_PEEK)
    {
      struct pipe_peek_s peek =
        {
          buf,
          offset,
          *readlen
        };

      ret = file_ioctl(&conn->lc_infile, PIPEIOC_PEEK,
                       (unsigned long)((uintptr_t)&peek));
      if (ret >= 0)
        {
          /* There can be less than what the caller wants */

          *readlen = ret;
        }
    }
  else
    {
      ret = local_fifo_read(&conn->lc_infile, buf, readlen, once, intr);
    }

  if (ret < 0)
    {
      /* -ECONNRESET is a special case.  We may or not have received
       * data, then the peer closed the connection.
       */

      if (ret == -ECONNRESET)
        {
          nerr("ERROR: Lost connection: %d\n", ret);

          /* Report an ungraceful loss of connection.  This should
           * eventually be reported as ENOTCONN.
           */

          conn->lc_conn.s_flags &= ~(_SF_CONNECTED | _SF_CLOSED);
          conn->lc_state = LOCAL_STATE_DISCONNECTED;

          /* Did we receive any data? */

          if (*readlen <= 0)
            {
              /* No.. return the ECONNRESET error now.  Otherwise,
               * process the received data and return ENOTCONN the
               * next time that psock_recvfrom() is called.
               */

              return ret;
            }
        }
      else
        {
          if (ret != -EAGAIN && ret != -EINTR)
            {
              nerr("ERROR: Failed to read packet: %d\n", ret);
            }

          return ret;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: local_recvctl
 *
 * Description:
 *   Handle the socket message control field.  Give the caller the files of
 *   the waiting messages.  If it cannot get all the files of the first one,
 *   close the rest of this message and set MSG_CTRUNC.
 *
 * Input Parameters:
 *   conn     Local connection instance
 *   msg      Buffer to receive the message
 *   flags    Receive flags
 *
 ****************************************************************************/

#ifdef CONFIG_NET_LOCAL_SCM
static void local_recvctl(FAR struct local_conn_s *conn,
                          FAR struct msghdr *msg, int flags)
{
  FAR struct file *files[LOCAL_NCONTROLFDS];
  FAR struct local_conn_s *peer;
  int fds[LOCAL_NCONTROLFDS];
  bool lost = false;
  int nfiles = 0;
  int nfds = 0;
  int space;
  int end;
  int fd;
  int i;

  local_lock();

  /* The files sent to a stream socket or to a socket pair wait in the
   * connection of the receiver, also after the peer has closed.  The ones
   * that an unconnected datagram socket sends stay in its own connection.
   */

  if (conn->lc_peer == NULL && conn->lc_proto == SOCK_DGRAM &&
      !conn->lc_pair)
    {
      peer = local_peerconn(conn);
      if (peer == NULL)
        {
          goto out;
        }
    }
  else
    {
      peer = conn;
    }

  /* The number of descriptors that fit into the buffer of the caller */

  space = LOCAL_NCONTROLFDS;
  while (space > 0 && CMSG_SPACE(sizeof(int) * space) > msg->msg_controllen)
    {
      space--;
    }

  /* Take whole messages: nfiles is the number of files taken, and end is the
   * end of the next message.
   */

  while (nfiles < peer->lc_cfpcount && !lost)
    {
      end = nfiles + 1;
      while (end < peer->lc_cfpcount && !peer->lc_cfirst[end])
        {
          end++;
        }

      if (nfiles > 0 && end > space)
        {
          /* This message can wait for the next call */

          break;
        }

      while (nfds < end && nfds < space)
        {
          fd = file_dup(peer->lc_cfps[nfds], 0,
                        flags & MSG_CMSG_CLOEXEC ? O_CLOEXEC : 0);
          if (fd < 0)
            {
              break;
            }

          fds[nfds++] = fd;
        }

      if (nfiles > 0 && nfds == nfiles)
        {
          /* No free descriptor: this message can wait, too */

          break;
        }

      lost   = nfds < end;
      nfiles = end;
    }

  if (flags & MSG_PEEK)
    {
      /* The next call gets the files again */

      nfiles = 0;
    }

  /* Remove the files from the queue */

  memcpy(files, peer->lc_cfps, sizeof(files[0]) * nfiles);
  peer->lc_cfpcount -= nfiles;
  memmove(&peer->lc_cfps[0], &peer->lc_cfps[nfiles],
          sizeof(peer->lc_cfps[0]) * peer->lc_cfpcount);
  memmove(&peer->lc_cfirst[0], &peer->lc_cfirst[nfiles],
          sizeof(peer->lc_cfirst[0]) * peer->lc_cfpcount);
  memset(&peer->lc_cfps[peer->lc_cfpcount], 0,
         sizeof(peer->lc_cfps[0]) * nfiles);

out:
  local_unlock();

  if (nfds > 0)
    {
      cmsg_append(msg, SOL_SOCKET, SCM_RIGHTS, fds, sizeof(int) * nfds);
    }

  if (lost)
    {
      msg->msg_flags |= MSG_CTRUNC;
    }

  /* Release the files without the lock: this can close them */

  for (i = 0; i < nfiles; i++)
    {
      file_put(files[i]);
    }
}
#endif /* CONFIG_NET_LOCAL_SCM */

/****************************************************************************
 * Name: psock_stream_recvfrom
 *
 * Description:
 *   psock_stream_recvfrom() receives messages from a local stream socket.
 *
 * Input Parameters:
 *   psock    A pointer to a NuttX-specific, internal socket structure
 *   msg      Buffer to receive the message
 *   flags    Receive flags
 *
 * Returned Value:
 *   On success, returns the number of characters received.  If no data is
 *   available to be received and the peer has performed an orderly shutdown,
 *   recv() will return 0.  Otherwise, on errors, -1 is returned, and errno
 *   is set appropriately (see receive from for the complete list).
 *
 ****************************************************************************/

#ifdef CONFIG_NET_LOCAL_STREAM
static inline ssize_t
psock_stream_recvfrom(FAR struct socket *psock, FAR struct msghdr *msg,
                      int flags)
{
  FAR struct local_conn_s *conn = psock->s_conn;
  FAR struct sockaddr *from = msg->msg_name;
  FAR socklen_t *fromlen = &msg->msg_namelen;
  size_t peek_offset = 0;
  ssize_t total_recv = 0;
  size_t iov_recv;
  size_t readlen;
  ssize_t ret = 0;
  int i;

  /* Make sure that receive is multi-thread safe */

  if ((flags & MSG_DONTWAIT) != 0 ||
      _SS_ISNONBLOCK(conn->lc_conn.s_flags))
    {
      ret = nxmutex_trylock(&conn->lc_recvlock);
      if (ret < 0)
        {
          return -EAGAIN;
        }
    }
  else
    {
      ret = nxmutex_lock(&conn->lc_recvlock);
      if (ret < 0)
        {
          return ret;
        }
    }

  /* Verify that this is a connected peer socket */

  if (conn->lc_state != LOCAL_STATE_CONNECTED)
    {
      nerr("ERROR: not connected\n");
      ret = -ENOTCONN;
      goto errout_with_lock;
    }

  /* Check shutdown state */

  if (conn->lc_infile.f_inode == NULL)
    {
      ret = 0;
      goto errout_with_lock;
    }

  /* The FIFO can be in blocking mode, so look for data before the read.
   * Without data, this is -EAGAIN, or 0 if the peer sends nothing more.
   */

  if (flags & MSG_DONTWAIT)
    {
      uint8_t byte;
      struct pipe_peek_s peek =
        {
          &byte,
          0,
          sizeof(byte)
        };

      ret = file_ioctl(&conn->lc_infile, PIPEIOC_PEEK,
                       (unsigned long)((uintptr_t)&peek));
      if (ret <= 0)
        {
          goto errout_with_lock;
        }

      ret = OK;
    }

  /* Read into user iovec buffers */

  for (i = 0; i < msg->msg_iovlen; i++)
    {
      if (msg->msg_iov[i].iov_len == 0 ||
          msg->msg_iov[i].iov_base == NULL)
        {
          continue;
        }

      /* If data has already been received and MSG_WAITALL is not
       * set, check if more data is available in the FIFO. If not,
       * do not block waiting for more data in subsequent iovs.
       */

      if (total_recv > 0 && !(flags & MSG_WAITALL))
        {
          int data_len = 0;
          int ioret;

          ioret = file_ioctl(&conn->lc_infile, FIONREAD, &data_len);
          if (ioret < 0 || data_len == 0)
            {
              break;
            }
        }

      iov_recv = 0;
      while (iov_recv < msg->msg_iov[i].iov_len)
        {
          readlen = msg->msg_iov[i].iov_len - iov_recv;
          ret = psock_fifo_read(psock,
                                (FAR uint8_t *)msg->msg_iov[i].iov_base +
                                iov_recv,
                                peek_offset, &readlen, flags, true, true);
          if (ret < 0)
            {
              break;
            }

          if (readlen == 0)
            {
              /* EOF */

              break;
            }

          iov_recv   += readlen;
          total_recv += readlen;
          if (flags & MSG_PEEK)
            {
              peek_offset += readlen;
            }

          /* If MSG_WAITALL is not set and we read less than requested,
           * return what we have so far without blocking further.
           */

          if (!(flags & MSG_WAITALL))
            {
              break;
            }
        }

      /* If an error occurred or EOF was reached, or if partial data was
       * received without MSG_WAITALL, stop processing subsequent iovecs.
       */

      if (ret < 0 || readlen == 0 ||
          (!(flags & MSG_WAITALL) && iov_recv < msg->msg_iov[i].iov_len))
        {
          break;
        }
    }

  /* If no data was received and an error occurred, return the error
   * without overwriting it with local_getaddr().
   */

  if (total_recv == 0 && ret < 0)
    {
      goto errout_with_lock;
    }

  /* Return the address family */

  if (from != NULL)
    {
      ret = local_getaddr(conn, from, fromlen);
      if (ret < 0)
        {
          goto errout_with_lock;
        }
    }

errout_with_lock:
  nxmutex_unlock(&conn->lc_recvlock);
  return total_recv > 0 ? total_recv : ret;
}
#endif /* CONFIG_NET_LOCAL_STREAM */

/****************************************************************************
 * Name: psock_fifo_discard
 *
 * Description:
 *   psock_fifo_discard() discard buffer from a local socket.
 *
 * Input Parameters:
 *   psock      A pointer to a NuttX-specific, internal socket structure
 *   len        Remaining length of buffer
 *   flags      Receive flags
 *
 * Returned Value:
 *   On success, returns OK.  Otherwise, on errors, errno is returned
 *
 ****************************************************************************/

#ifdef CONFIG_NET_LOCAL_DGRAM
static int psock_fifo_discard(FAR struct socket *psock, size_t len,
                              int flags)
{
  uint8_t bitbucket[256];
  size_t tmplen;
  int ret;

  if (flags & MSG_PEEK)
    {
      return OK;
    }

  while (len > 0)
    {
      /* Read 256 bytes into the bit bucket */

      tmplen = MIN(len, sizeof(bitbucket));
      ret = psock_fifo_read(psock, bitbucket, 0, &tmplen, flags, false,
                            false);
      if (ret < 0)
        {
          nerr("ERROR: Failed to get bitbucket : ret %d\n", ret);
          return ret;
        }

      /* Adjust the number of bytes len to be read from the packet */

      DEBUGASSERT(tmplen <= len);
      len -= tmplen;
    }

  return OK;
}

/****************************************************************************
 * Name: psock_dgram_recvfrom
 *
 * Description:
 *   psock_dgram_recvfrom() receives messages from a local datagram socket.
 *
 * Input Parameters:
 *   psock    A pointer to a NuttX-specific, internal socket structure
 *   buf      Buffer to receive data
 *   len      Length of buffer
 *   flags    Receive flags
 *   from     Address of source (may be NULL)
 *   fromlen  The length of the address structure
 *
 * Returned Value:
 *   On success, returns the number of characters received.  Otherwise, on
 *   errors, -1 is returned, and errno is set appropriately (see receive
 *   from for the complete list).
 *
 ****************************************************************************/

static inline ssize_t
psock_dgram_recvfrom(FAR struct socket *psock, FAR void *buf, size_t len,
                     int flags, FAR struct sockaddr *from,
                     FAR socklen_t *fromlen)
{
  FAR struct local_conn_s *conn = psock->s_conn;
  size_t readlen;
  size_t pathlen;
  bool bclose = false;
  lc_size_t addrlen;
  lc_size_t pktlen;
  int offset = 0;
  int ret;

  /* Verify that this is a bound, un-connected peer socket */

  if (conn->lc_state != LOCAL_STATE_BOUND &&
      conn->lc_state != LOCAL_STATE_CONNECTED)
    {
      /* Either not bound to address or it is connected */

      nerr("ERROR: Connected or not bound\n");
      return -EISCONN;
    }

  if (conn->lc_infile.f_inode == NULL)
    {
      bclose = true;

      /* Make sure that half duplex FIFO has been created */

      ret = local_create_halfduplex(conn, conn->lc_path, conn->lc_rcvsize);
      if (ret < 0)
        {
          nerr("ERROR: Failed to create FIFO for %s: %d\n",
               conn->lc_path, ret);
          return ret;
        }

      /* Open the receiving side of the transfer */

      ret = local_open_receiver(conn, (flags & MSG_DONTWAIT) != 0 ||
                                _SS_ISNONBLOCK(conn->lc_conn.s_flags));
      if (ret < 0)
        {
          nerr("ERROR: Failed to open FIFO for %s: %d\n",
               conn->lc_path, ret);
          goto errout_with_halfduplex;
        }
    }
  else if ((flags & MSG_DONTWAIT) != 0)
    {
      /* bind() opened the FIFO in the blocking mode of the socket, so a
       * read would wait even though the caller asked not to.  Check for
       * data first, as psock_stream_recvfrom() does.
       */

      int data_len = 0;

      ret = file_ioctl(&conn->lc_infile, FIONREAD, &data_len);
      if (ret < 0)
        {
          return ret;
        }

      if (data_len == 0)
        {
          return -EAGAIN;
        }
    }

  /* A signal ends the wait for a datagram (-EINTR).  When the first byte
   * is in, the datagram is read whole.
   */

  readlen = sizeof(addrlen);
  ret = psock_fifo_read(psock, &addrlen, offset, &readlen, flags, false,
                        true);
  if (ret < 0)
    {
      if (ret != -EAGAIN && ret != -EINTR)
        {
          nerr("ERROR: Failed to get path length: ret %d\n", ret);
        }

      goto errout_with_infd;
    }

  /* No data: the peer of a socket pair was closed.  Return 0, as for the
   * orderly shutdown of a peer.
   */

  if (readlen < sizeof(addrlen))
    {
      readlen = 0;
      goto errout_with_infd;
    }

  /* Sync to the start of the next packet in the stream and get the size of
   * the next packet.
   */

  readlen = sizeof(pktlen);
  offset += sizeof(addrlen);
  ret = psock_fifo_read(psock, &pktlen, offset, &readlen, flags, false,
                        false);
  if (ret < 0)
    {
      nerr("ERROR: Failed to get packet length: ret %d\n", ret);
      goto errout_with_infd;
    }

  readlen = addrlen;
  offset += sizeof(pktlen);

  /* The address has the family, the name and a NUL.  The address of an
   * unbound sender has the family only.
   */

  if (from && fromlen && *fromlen > sizeof(sa_family_t))
    {
      pathlen = MIN(*fromlen - sizeof(sa_family_t) - 1, readlen);
      ret = psock_fifo_read(psock, from->sa_data, offset,
                            &pathlen, flags, false, false);
      if (ret < 0)
        {
          nerr("ERROR: Failed to get path : ret %d\n", ret);
          goto errout_with_infd;
        }

      from->sa_family = AF_LOCAL;
      from->sa_data[pathlen] = '\0';
      *fromlen = sizeof(sa_family_t);
      if (addrlen > 0)
        {
          *fromlen += pathlen + 1;
        }

      readlen -= pathlen;
    }

  if (readlen)
    {
      ret = psock_fifo_discard(psock, readlen, flags);
      if (ret < 0)
        {
          nerr("ERROR: Failed to discard redunance address: ret %d\n", ret);
          goto errout_with_infd;
        }
    }

  /* Read the packet */

  readlen = MIN(pktlen, len);
  offset += addrlen;
  ret     = psock_fifo_read(psock, buf, offset, &readlen, flags, false,
                            false);
  if (ret < 0)
    {
      nerr("ERROR: Failed to get packet : ret %d\n", ret);
      goto errout_with_infd;
    }

  /* If there are unread bytes remaining in the packet, flush the remainder
   * of the packet to the bit bucket.
   */

  DEBUGASSERT(readlen <= pktlen);
  if (readlen < pktlen)
    {
      ret = psock_fifo_discard(psock, pktlen - readlen, flags);
    }

errout_with_infd:

  /* Close the read-only file descriptor */

  if (bclose)
    {
      /* Now we can close the read-only file descriptor */

      file_close(&conn->lc_infile);
      conn->lc_infile.f_inode = NULL;

errout_with_halfduplex:

      /* Release our reference to the half duplex FIFO */

      local_release_halfduplex(conn);
    }

  return ret < 0 ? ret : readlen;
}
#endif /* CONFIG_NET_LOCAL_DGRAM */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: local_recvmsg
 *
 * Description:
 *   recvmsg() receives messages from a local socket and may be used to
 *   receive data on a socket whether or not it is connection-oriented.
 *
 *   If from is not NULL, and the underlying protocol provides the source
 *   address, this source address is filled in. The argument fromlen
 *   initialized to the size of the buffer associated with from, and modified
 *   on return to indicate the actual size of the address stored there.
 *
 * Input Parameters:
 *   psock    A pointer to a NuttX-specific, internal socket structure
 *   msg      Buffer to receive the message
 *   flags    Receive flags (ignored for now)
 *
 * Returned Value:
 *   On success, returns the number of characters received. If no data is
 *   available to be received and the peer has performed an orderly shutdown,
 *   recvmsg() will return 0.  Otherwise, on errors, a negated errno value is
 *   returned (see recvmsg() for the list of appropriate error values).
 *
 ****************************************************************************/

ssize_t local_recvmsg(FAR struct socket *psock, FAR struct msghdr *msg,
                      int flags)
{
  ssize_t len;

  if (msg->msg_iovlen == 0)
    {
      return -EMSGSIZE;
    }

  /* Clear the flags of an earlier call */

  msg->msg_flags = 0;

  /* Check for a stream socket */

#ifdef CONFIG_NET_LOCAL_STREAM
  if (psock->s_type == SOCK_STREAM)
    {
      len = psock_stream_recvfrom(psock, msg, flags);
    }
  else
#endif

#ifdef CONFIG_NET_LOCAL_DGRAM
  if (psock->s_type == SOCK_DGRAM)
    {
      if (msg->msg_iovlen != 1)
        {
          return -ENOTSUP;
        }

      DEBUGASSERT(msg->msg_iov->iov_base);
      len = psock_dgram_recvfrom(psock, msg->msg_iov->iov_base,
                                 msg->msg_iov->iov_len, flags,
                                 msg->msg_name, &msg->msg_namelen);
    }
  else
#endif
    {
      DEBUGPANIC();
      nerr("ERROR: Unrecognized socket type: %" PRIu8 "\n", psock->s_type);
      len = -EINVAL;
    }

#ifdef CONFIG_NET_LOCAL_SCM
  /* Receive the control message */

  if (len >= 0 && msg->msg_control &&
      msg->msg_controllen > sizeof(struct cmsghdr))
    {
      local_recvctl(psock->s_conn, msg, flags);
    }
#endif /* CONFIG_NET_LOCAL_SCM */

  return len;
}
