/****************************************************************************
 * net/local/local_sendmsg.c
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
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/kmalloc.h>
#include <nuttx/net/net.h>

#include "socket/socket.h"
#include "local/local.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: local_sendctl
 *
 * Description:
 *   Handle the socket message conntrol field
 *
 * Input Parameters:
 *   conn     Local connection instance
 *   msg      Message to send
 *
 * Returned Value:
 *  On any failure, a negated errno value is returned
 *
 ****************************************************************************/

#ifdef CONFIG_NET_LOCAL_SCM
static int local_takectl(FAR struct local_conn_s *conn, int count,
                         FAR struct file **files)
{
  FAR struct local_conn_s *peer = conn->lc_peer;
  int nfiles = 0;

  if (peer == NULL)
    {
      peer = conn;
    }

  /* The receiver can take the files first */

  while (count-- > 0 && peer->lc_cfpcount > 0)
    {
      files[nfiles++] = peer->lc_cfps[--peer->lc_cfpcount];
      peer->lc_cfps[peer->lc_cfpcount] = NULL;
    }

  return nfiles;
}

static void local_putctl(FAR struct file **files, int count)
{
  while (count-- > 0)
    {
      file_put(files[count]);
    }
}

static int local_sendctl(FAR struct local_conn_s *conn,
                         FAR const struct msghdr *msg,
                         FAR struct local_conn_s **speer)
{
  FAR struct file *files[LOCAL_NCONTROLFDS];
  FAR struct local_conn_s *peer;
  FAR struct file *filep;
  FAR struct cmsghdr *cmsg;
  int count;
  int total = 0;
  FAR int *fds;
  int ret;
  int i;

  local_lock();
  *speer = conn->lc_peer;
  peer = conn->lc_peer;
  if (peer == NULL)
    {
      peer = conn;
    }

  for_each_cmsghdr(cmsg, msg)
    {
      if (!CMSG_OK(msg, cmsg) ||
          cmsg->cmsg_level != SOL_SOCKET ||
          cmsg->cmsg_type != SCM_RIGHTS)
        {
          ret = -EOPNOTSUPP;
          goto fail;
        }

      if (cmsg->cmsg_len < CMSG_LEN(0))
        {
          ret = -EINVAL;
          goto fail;
        }

      fds = (FAR int *)CMSG_DATA(cmsg);
      count = (cmsg->cmsg_len - CMSG_LEN(0)) / sizeof(int);

      if (count > LOCAL_NCONTROLFDS - peer->lc_cfpcount)
        {
          ret = -EMFILE;
          goto fail;
        }

      for (i = 0; i < count; i++)
        {
          ret = file_get(fds[i], &filep);
          if (ret < 0)
            {
              goto fail;
            }

          peer->lc_cfirst[peer->lc_cfpcount] = total == 0;
          peer->lc_cfps[peer->lc_cfpcount++] = filep;
          total++;
        }
    }

  local_unlock();
  return total;

fail:
  total = local_takectl(conn, total, files);
  local_unlock();
  local_putctl(files, total);
  return ret;
}
#endif /* CONFIG_NET_LOCAL_SCM */

/****************************************************************************
 * Name: local_pair_send
 *
 * Description:
 *   Send one datagram, whole or not at all, to the peer of a SOCK_DGRAM
 *   socket pair.  The frame has no address, so recvfrom() on the peer
 *   gives none.
 *
 * Input Parameters:
 *   conn     The connection of the sender
 *   buf      Data to send
 *   len      Number of entries in buf
 *   flags    Send flags
 *
 * Returned Value:
 *   The length of the datagram, or a negated errno value: EMSGSIZE when
 *   the datagram does not fit into the FIFO, ECONNREFUSED when the peer
 *   was closed.
 *
 * Assumptions:
 *   The caller holds lc_sendlock.
 *
 ****************************************************************************/

#ifdef CONFIG_NET_LOCAL_DGRAM
static ssize_t local_pair_send(FAR struct local_conn_s *conn,
                               FAR const struct iovec *buf, size_t len,
                               int flags)
{
  FAR const struct iovec *end = buf + len;
  FAR const struct iovec *iov;
  size_t rcvsize;
  size_t need;
  int space;
  int ret;

  ret = file_ioctl(&conn->lc_outfile, PIPEIOC_GETSIZE, 0);
  if (ret < 0)
    {
      return ret;
    }

  rcvsize = ret;

  /* The FIFO is in atomic mode, but it fails with -EAGAIN only when it is
   * open with O_NONBLOCK.  For MSG_DONTWAIT, check the space here.  Only
   * this socket writes to the FIFO and the caller holds lc_sendlock, so
   * the space cannot become smaller before the write.
   */

  if ((flags & MSG_DONTWAIT) != 0 &&
      (conn->lc_outfile.f_oflags & O_NONBLOCK) == 0)
    {
      need = 2 * sizeof(lc_size_t);
      for (iov = buf; iov != end; iov++)
        {
          need += iov->iov_len;
        }

      ret = file_ioctl(&conn->lc_outfile, FIONSPACE, &space);
      if (ret < 0)
        {
          return ret;
        }

      if (need <= rcvsize && space < need)
        {
          return -EAGAIN;
        }
    }

  ret = local_send_frame(conn, "", buf, len, rcvsize);

  /* -EPIPE: the peer was closed.  A datagram socket reports that as
   * Linux does, and without SIGPIPE.
   */

  return ret == -EPIPE ? -ECONNREFUSED : ret;
}
#endif /* CONFIG_NET_LOCAL_DGRAM */

/****************************************************************************
 * Name: local_sendto
 *
 * Description:
 *   This function implements the Unix domain-specific logic of the
 *   standard sendto() socket operation.
 *
 * Input Parameters:
 *   psock    A pointer to a NuttX-specific, internal socket structure
 *   buf      Data to send
 *   len      Length of data to send
 *   flags    Send flags
 *   to       Address of recipient
 *   tolen    The length of the address structure
 *
 *   NOTE: All input parameters were verified by sendto() before this
 *   function was called.
 *
 * Returned Value:
 *   On success, returns the number of characters sent.  On  error,
 *   a negated errno value is returned.  See the description in
 *   net/socket/sendto.c for the list of appropriate return value.
 *
 ****************************************************************************/

static ssize_t local_sendto(FAR struct socket *psock,
                            FAR const struct iovec *buf,
                            size_t len, int flags,
                            FAR const struct sockaddr *to,
                            socklen_t tolen)
{
#ifdef CONFIG_NET_LOCAL_DGRAM
  FAR struct local_conn_s *conn = psock->s_conn;
  FAR struct local_conn_s *server;
  FAR const struct sockaddr_un *unaddr;
  struct sockaddr_un kaddr;
  FAR const char *path;
  int32_t rcvsize;
  ssize_t ret;

  /* Verify that a valid address has been provided */

  if (tolen < sizeof(sa_family_t) || to->sa_family != AF_LOCAL)
    {
      nerr("ERROR: Unrecognized address family\n");
      return -EAFNOSUPPORT;
    }

  /* At present, only standard pathname type address are support */

  if (tolen < sizeof(sa_family_t) + 2)
    {
      /* EFAULT
       * - An invalid user space address was specified for a parameter
       */

      return -EFAULT;
    }

  local_copyaddr(&kaddr, to, tolen);
  unaddr = &kaddr;

  /* If this is a connected socket, then return EISCONN */

  if (psock->s_type != SOCK_DGRAM)
    {
      nerr("ERROR: Connected socket\n");
      return -EISCONN;
    }

  /* Verify that this is not a connected peer socket.  It need not be
   * bound, however.  If unbound, recvfrom will see this as a nameless
   * connection.  A DGRAM default peer set by connect() is not a state of
   * its own, so it never reaches this check.  A socketpair() is
   * LOCAL_STATE_CONNECTED with its outgoing FIFO already open, which the
   * DEBUGASSERT below would catch, so refuse it here as master does.
   */

  if (conn->lc_state != LOCAL_STATE_UNBOUND &&
      conn->lc_state != LOCAL_STATE_BOUND)
    {
      /* Either not bound to address or it is connected */

      nerr("ERROR: Connected state\n");
      return -EISCONN;
    }

  local_lock();

  server = local_findconn(conn, unaddr);
  if (server == NULL)
    {
      local_unlock();
      nerr("ERROR: No such file or directory\n");
      return -ENOENT;
    }

#ifdef CONFIG_NET_LOCAL_DGRAM
  /* POSIX: for a datagram socket the peer address set by connect() "limits
   * the remote sender for subsequent recv() functions".  Refuse to deliver
   * to a receiver that has connected to somebody else.
   */

  if (server->lc_dconnected &&
      strncmp(server->lc_daddr.sun_path +
              (server->lc_daddr.sun_path[0] == '\0' ? 1 : 0),
              conn->lc_path, UNIX_PATH_MAX - 1) != 0)
    {
      local_unlock();
      nerr("ERROR: Receiver is connected to another peer\n");
      return -EPERM;
    }
#endif

  rcvsize = server->lc_rcvsize;
  local_unlock();

  /* Make sure that dgram is sent safely */

  ret = nxmutex_lock(&conn->lc_sendlock);
  if (ret < 0)
    {
      /* May fail because the task was canceled. */

      nerr("ERROR: Failed to get localsocket sendlock: %zd\n", ret);
      return ret;
    }

  /* The outgoing FIFO should not be open */

  DEBUGASSERT(conn->lc_outfile.f_inode == NULL);

  /* An abstract address starts with a NUL, which local_findconn() skips.
   * Skip it here too so that the FIFO name matches the one the receiver
   * bound, instead of being the empty name.
   */

  path = &unaddr->sun_path[unaddr->sun_path[0] == '\0' ? 1 : 0];

  /* Make sure that half duplex FIFO has been created.
   * REVISIT:  Or should be just make sure that it already exists?
   */

  ret = local_create_halfduplex(conn, path, rcvsize);
  if (ret < 0)
    {
      nerr("ERROR: Failed to create FIFO for %s: %zd\n", path, ret);
      goto errout_with_lock;
    }

  /* Open the sending side of the transfer */

  ret = local_open_sender(conn, path,
                          _SS_ISNONBLOCK(conn->lc_conn.s_flags) ||
                          (flags & MSG_DONTWAIT) != 0);
  if (ret < 0)
    {
      nerr("ERROR: Failed to open FIFO for %s: %zd\n", path, ret);

      goto errout_with_halfduplex;
    }

  /* Send preamble and payload as one atomic frame */

  ret = local_send_frame(conn, conn->lc_path, buf, len, rcvsize);
  if (ret < 0)
    {
      nerr("ERROR: Failed to send the frame: %zd\n", ret);
    }

  /* Now we can close the write-only socket descriptor */

  file_close(&conn->lc_outfile);
  conn->lc_outfile.f_inode = NULL;

errout_with_halfduplex:

  /* Release our reference to the half duplex FIFO */

  local_release_halfduplex(conn);

errout_with_lock:

  /* Release localsocket sendlock */

  nxmutex_unlock(&conn->lc_sendlock);
  return ret;
#else
  return -EISCONN;
#endif /* CONFIG_NET_LOCAL_DGRAM */
}

/****************************************************************************
 * Name: local_send
 *
 * Description:
 *   Send a local packet as a stream.
 *
 * Input Parameters:
 *   psock    An instance of the internal socket structure.
 *   buf      Data to send
 *   len      Length of data to send
 *   flags    Send flags
 *
 * Returned Value:
 *   On success, returns the number of characters sent.  On  error,
 *   -1 is returned, and errno is set appropriately (see send() for the
 *   list of errno numbers).
 *
 ****************************************************************************/

static ssize_t local_send(FAR struct socket *psock,
                          FAR const struct iovec *buf,
                          size_t len, int flags)
{
  ssize_t ret;

  switch (psock->s_type)
    {
      case SOCK_STREAM:
        {
          FAR struct local_conn_s *conn = psock->s_conn;

          DEBUGASSERT(buf);

          if (conn->lc_state != LOCAL_STATE_CONNECTED)
            {
              nerr("ERROR: not connected\n");
              return -ENOTCONN;
            }

          if (conn->lc_outfile.f_inode == NULL)
            {
              return -EPIPE;
            }

          /* Serialize concurrent senders on the same socket */

          ret = (flags & MSG_DONTWAIT) != 0 ?
                nxmutex_trylock(&conn->lc_sendlock) :
                nxmutex_lock(&conn->lc_sendlock);
          if (ret < 0)
            {
              /* Another sender waits (-EAGAIN), or the task was canceled. */

              return ret;
            }

          ret = local_send_packet(&conn->lc_outfile, buf, len,
                                  (flags & MSG_DONTWAIT) != 0);
          nxmutex_unlock(&conn->lc_sendlock);

          /* A full FIFO that nobody reads anymore never has space again */

          if (ret == -EAGAIN && (conn->lc_shutdown & SHUT_WR) != 0)
            {
              ret = -EPIPE;
            }
        }
        break;

#ifdef CONFIG_NET_LOCAL_DGRAM
      case SOCK_DGRAM:
        {
          FAR struct local_conn_s *conn = psock->s_conn;

          /* One of a socket pair: the FIFO to the peer is open */

          if (conn->lc_state == LOCAL_STATE_CONNECTED)
            {
              if (conn->lc_outfile.f_inode == NULL)
                {
                  return -EPIPE;
                }

              ret = nxmutex_lock(&conn->lc_sendlock);
              if (ret < 0)
                {
                  return ret;
                }

              ret = local_pair_send(conn, buf, len, flags);
              nxmutex_unlock(&conn->lc_sendlock);
              break;
            }

          if (!conn->lc_dconnected)
            {
              return -EDESTADDRREQ;
            }

          ret = local_sendto(psock, buf, len, flags,
                  (FAR const struct sockaddr *)&conn->lc_daddr,
                  sizeof(conn->lc_daddr));

          /* connect() checked that the peer existed, so a peer that has
           * gone away since is a refused connection rather than a name
           * that was never there.
           */

          if (ret == -ENOENT)
            {
              ret = -ECONNREFUSED;
            }
        }
        break;
#endif /* CONFIG_NET_LOCAL_DGRAM */

      default:
        {
          ret = -EDESTADDRREQ;
        }
        break;
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: local_sendmsg
 *
 * Description:
 *   Implements the sendmsg() operation for the case of the local Unix socket
 *
 * Input Parameters:
 *   psock    A pointer to a NuttX-specific, internal socket structure
 *   msg      msg to send
 *   flags    Send flags
 *
 * Returned Value:
 *   On success, returns the number of characters sent.  On  error, a negated
 *   errno value is returned (see sendmsg() for the list of appropriate error
 *   values.
 *
 ****************************************************************************/

ssize_t local_sendmsg(FAR struct socket *psock, FAR const struct msghdr *msg,
                      int flags)
{
  FAR const struct sockaddr *to = msg->msg_name;
  FAR const struct iovec *buf = msg->msg_iov;
  socklen_t tolen = msg->msg_namelen;
  size_t iovlen = msg->msg_iovlen;
  ssize_t ret;

#ifdef CONFIG_NET_LOCAL_SCM
  FAR struct local_conn_s *conn = psock->s_conn;
  FAR struct local_conn_s *peer = NULL;
  FAR struct file *files[LOCAL_NCONTROLFDS];
  int count = 0;

  if (msg->msg_control &&
      msg->msg_controllen > sizeof(struct cmsghdr))
    {
      /* Stream sockets require data to be sent with control messages */

      if (psock->s_type == SOCK_STREAM)
        {
          size_t total = 0;
          size_t i;

          for (i = 0; i < iovlen; i++)
            {
              total += buf[i].iov_len;
            }

          if (total == 0)
            {
              return -EINVAL;
            }
        }

      count = local_sendctl(conn, msg, &peer);
      if (count < 0)
        {
          return count;
        }
    }

  ret = to ? local_sendto(psock, buf, iovlen, flags, to, tolen) :
             local_send(psock, buf, iovlen, flags);

  if (ret < 0 && count > 0)
    {
      /* A peer that closed during the send released the files itself */

      local_lock();
      count = conn->lc_peer == peer ?
              local_takectl(conn, count, files) : 0;
      local_unlock();
      local_putctl(files, count);
    }
#else
  ret = to ? local_sendto(psock, buf, iovlen, flags, to, tolen) :
             local_send(psock, buf, iovlen, flags);
#endif

  return ret;
}
