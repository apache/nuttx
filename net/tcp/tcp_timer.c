/****************************************************************************
 * net/tcp/tcp_timer.c
 *
 * SPDX-License-Identifier: BSD-3-Clause
 * SPDX-FileCopyrightText: 2007-2010, 2015-2016, 2018, 2020 Gregory Nutt.
 * SPDX-FileCopyrightText: 2001-2003, Adam Dunkels.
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
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#if defined(CONFIG_NET) && defined(CONFIG_NET_TCP)

#include <stdint.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <time.h>
#include <stdlib.h>

#include <nuttx/net/netconfig.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/netstats.h>
#include <nuttx/net/tcp.h>

#include "netdev/netdev.h"
#include "devif/devif.h"
#include "socket/socket.h"
#include "utils/utils.h"
#include "tcp/tcp.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tcp_get_timeout
 *
 * Description:
 *   Gets the time of the next timeout
 *
 * Input Parameters:
 *   conn - The TCP "connection" to poll for TX data
 *
 * Returned Value:
 *   int - The time required for the next expiry (units: deciseconds)
 *
 * Assumptions:
 *   conn is not NULL.
 *   The connection (conn) is bound to the polling device (dev).
 *
 ****************************************************************************/

static int tcp_get_timeout(FAR struct tcp_conn_s *conn)
{
  int timeout = conn->timer;

#ifdef CONFIG_NET_TCP_DELAYED_ACK
  if (timeout == 0 || (conn->rx_acktimer > 0 && timeout > conn->rx_acktimer))
    {
      timeout = conn->rx_acktimer;
    }
#endif

#ifdef CONFIG_NET_TCP_KEEPALIVE
  /* conn->keeptimer shares the decisecond unit with conn->timer, so no
   * conversion is required.  The previous half-second based code divided
   * by DSEC_PER_HSEC here, which truncated any keep-alive interval below
   * 500 ms to zero and caused tcp_update_timer() to cancel the timer
   * altogether.
   */

  if (timeout == 0 || (conn->keeptimer > 0 && timeout > conn->keeptimer))
    {
      timeout = conn->keeptimer;
    }
#endif

  /* Look for free buffers, in the states that can send */

  if ((conn->flags & TCP_NOBUFS) != 0 &&
      (timeout == 0 || timeout > TCP_NOBUFS_DSEC) &&
      ((conn->tcpstateflags & TCP_STATE_MASK) == TCP_ESTABLISHED ||
       (conn->tcpstateflags & TCP_STATE_MASK) == TCP_CLOSE_WAIT))
    {
      timeout = TCP_NOBUFS_DSEC;
    }

  return timeout;
}

/****************************************************************************
 * Name: tcp_timer_expiry
 *
 * Description:
 *   Handle a TCP timer expiration for the provided TCP connection
 *   Restart a TCP timer if need to
 *
 * Input Parameters:
 *   arg - The TCP "connection" to poll for TX data
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   arg is not NULL.
 *
 ****************************************************************************/

static void tcp_timer_expiry(FAR void *arg)
{
  FAR struct tcp_conn_s *conn = NULL;
  FAR struct net_driver_s *dev;

  tcp_conn_list_lock();

  while ((conn = tcp_nextconn(conn)) != NULL)
    {
      if (conn == arg)
        {
          dev = conn->dev;
          conn->timeout = true;
          tcp_conn_list_unlock();

          if (dev != NULL)
            {
              netdev_lock(dev);
              netdev_txnotify(dev, TCP_POLL);
              netdev_unlock(dev);
            }

          return;
        }
    }

  tcp_conn_list_unlock();
}

/****************************************************************************
 * Name: tcp_xmit_probe
 *
 * Description:
 *   TCP retransmission probe packet
 *
 * Input Parameters:
 *   dev    - The device driver structure to use in the send operation
 *   conn   - The TCP "connection" to poll for TX data
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   dev is not NULL.
 *   conn is not NULL.
 *
 ****************************************************************************/

static void tcp_xmit_probe(FAR struct net_driver_s *dev,
                           FAR struct tcp_conn_s *conn)
{
  /* And send the probe.
   * The packet we send must have these properties:
   *
   *   - TCP_ACK flag (only) is set.
   *   - Sequence number is the sequence number of
   *     previously ACKed data, i.e., the expected
   *     sequence number minus one.
   *
   * tcp_send() will send the TCP sequence number as
   * conn->sndseq.  Rather than creating a new
   * interface, we spoof tcp_end() here:
   */

  uint16_t hdrlen = tcpip_hdrsize(conn);
  uint32_t saveseq = tcp_getsequence(conn->sndseq);

  tcp_setsequence(conn->sndseq, saveseq - 1);

  tcp_send(dev, conn, TCP_ACK, hdrlen);

  tcp_setsequence(conn->sndseq, saveseq);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tcp_update_timer
 *
 * Description:
 *   Update the TCP timer for the provided TCP connection,
 *   The timeout is accurate
 *
 * Input Parameters:
 *   conn - The TCP "connection" to poll for TX data
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   conn is not NULL.
 *   The connection (conn) is bound to the polling device (dev).
 *
 ****************************************************************************/

void tcp_update_timer(FAR struct tcp_conn_s *conn)
{
  clock_t timeout = tcp_get_timeout(conn);

  if (timeout > 0)
    {
      clock_t left;

#ifdef CONFIG_NET_SOLINGER
      /* Re-update tcp timeout */

      if (conn->ltimeout != 0)
        {
          clock_t ticks = conn->ltimeout - clock_systime_ticks();

          if (ticks <= 0)
            {
              timeout = 0;
            }
          else if (timeout > TICK2DSEC(ticks))
            {
              timeout = TICK2DSEC(ticks);
            }
        }
#endif

      left = work_timeleft(&conn->work);
      if (work_available(&conn->work) || TICK2DSEC(left) != timeout)
        {
          work_queue(LPWORK, &conn->work, tcp_timer_expiry,
                     conn, DSEC2TICK(timeout));
        }
    }
  else
    {
      work_cancel(LPWORK, &conn->work);
    }
}

/****************************************************************************
 * Name: tcp_retry_timer
 *
 * Description:
 *   The timer expired, but there is no free I/O buffer to handle it.  Let
 *   it expire again after 100 ms.
 *
 * Input Parameters:
 *   conn - The TCP "connection" to poll for TX data
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void tcp_retry_timer(FAR struct tcp_conn_s *conn)
{
  conn->timeout = false;
  work_queue(LPWORK, &conn->work, tcp_timer_expiry, conn, DSEC2TICK(1));
}

/****************************************************************************
 * Name: tcp_update_retrantimer
 *
 * Description:
 *   Update the retransmit TCP timer for the provided TCP connection,
 *   The timeout is accurate
 *
 * Input Parameters:
 *   conn    - The TCP "connection" to poll for TX data
 *   timeout - Time for the next timeout
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   conn is not NULL.
 *   The connection (conn) is bound to the polling device (dev).
 *
 ****************************************************************************/

void tcp_update_retrantimer(FAR struct tcp_conn_s *conn, int timeout)
{
  conn->timer = timeout;
  tcp_update_timer(conn);
}

/****************************************************************************
 * Name: tcp_start_timewait
 *
 * Description:
 *   Start the TIME_WAIT timer for the provided TCP connection.
 *   Sets the connection timer and schedules the expiry handler.
 *
 * Input Parameters:
 *   conn    - The TCP "connection" entering TIME_WAIT state
 *   timeout - Timeout value in decisecond units
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   conn is not NULL.
 *   The connection (conn) is bound to the polling device (dev).
 *
 ****************************************************************************/

void tcp_start_timewait(FAR struct tcp_conn_s *conn, int timeout)
{
  conn->timer = timeout;
  work_queue(LPWORK, &conn->work, tcp_timer_expiry,
             conn, DSEC2TICK(timeout));
}

/****************************************************************************
 * Name: tcp_update_keeptimer
 *
 * Description:
 *   Update the keeplive TCP timer for the provided TCP connection,
 *   The timeout is accurate
 *
 * Input Parameters:
 *   conn    - The TCP "connection" to poll for TX data
 *   timeout - Time for the next timeout
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   conn is not NULL.
 *   The connection (conn) is bound to the polling device (dev).
 *
 ****************************************************************************/

#ifdef CONFIG_NET_TCP_KEEPALIVE
void tcp_update_keeptimer(FAR struct tcp_conn_s *conn, int timeout)
{
  conn->keeptimer = timeout;
  tcp_update_timer(conn);
}
#endif

/****************************************************************************
 * Name: tcp_update_delaytimer
 *
 * Description:
 *   Update the delayed ACK TCP timer for the provided TCP connection,
 *   The timeout is accurate
 *
 ****************************************************************************/

#ifdef CONFIG_NET_TCP_DELAYED_ACK
void tcp_update_delaytimer(FAR struct tcp_conn_s *conn, int timeout)
{
  conn->rx_acktimer = timeout;
  tcp_update_timer(conn);
}
#endif

/****************************************************************************
 * Name: tcp_stop_timer
 *
 * Description:
 *   Stop TCP timer for the provided TCP connection
 *   When the connection is closed
 *
 * Input Parameters:
 *   conn - The TCP "connection" to poll for TX data
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   conn is not NULL and is not in the active connection list.
 *
 ****************************************************************************/

void tcp_stop_timer(FAR struct tcp_conn_s *conn)
{
  /* Do not wait for a tcp_timer_expiry() that runs already.  It takes the
   * connection list lock and then the device lock, and the callers of
   * tcp_free() can hold either of them.  It uses the connection only when
   * it finds it in the active list, under the list lock, and tcp_free()
   * removes the connection from that list before it stops the timer.
   */

  work_cancel(LPWORK, &conn->work);
}

/****************************************************************************
 * Name: tcp_set_zero_probe
 *
 * Description:
 *   Update the TCP probe timer for the provided TCP connection,
 *   The timeout is accurate
 *
 * Input Parameters:
 *   conn   - The TCP "connection" to poll for TX data
 *   flags  - Set of connection events
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   conn is not NULL.
 *
 ****************************************************************************/

void tcp_set_zero_probe(FAR struct tcp_conn_s *conn, uint32_t flags)
{
  if ((conn->tcpstateflags & TCP_ESTABLISHED) &&
      ((flags & TCP_NEWDATA) == 0) && conn->tx_unacked <= 0 &&
      (flags & (TCP_POLL | TCP_REXMIT | TCP_ACKDATA)) &&
#ifdef CONFIG_NET_TCP_WRITE_BUFFERS
      !(sq_empty(&conn->write_q)) &&
#endif
      !conn->timeout && conn->zero_probe == 0)
    {
      conn->zero_probe = TCP_ZERO_PROBE_MIN;
      conn->nrtx = 0;
      tcp_update_retrantimer(conn, conn->zero_probe);
    }
}

/****************************************************************************
 * Name: tcp_timer
 *
 * Description:
 *   Handle a TCP timer expiration for the provided TCP connection
 *
 * Input Parameters:
 *   dev  - The device driver structure to use in the send operation
 *   conn - The TCP "connection" to poll for TX data
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   The network is locked.
 *   dev is not NULL.
 *   conn is not NULL.
 *   The connection (conn) is bound to the polling device (dev).
 *
 ****************************************************************************/

void tcp_timer(FAR struct net_driver_s *dev, FAR struct tcp_conn_s *conn)
{
  int dsec = tcp_get_timeout(conn);
  uint32_t result;
  uint8_t hdrlen;

  /* NOTE: It is important to decrease conn->timer at "dsec" pace,
   * not faster. Excessive (false) decrements of conn->timer are not allowed
   * here. Otherwise, it breaks TCP timings and leads to TCP spurious
   * retransmissions and other issues due to premature timeouts.
   *
   * "dsec" is the exact amount of time (in deciseconds) that the work
   * queue was armed with by tcp_update_timer(), so every timer that
   * shares that unit can be decremented by it directly.
   */

  DEBUGASSERT(dev != NULL && conn != NULL && dev == conn->dev);

  /* Set up for the callback.  We can't know in advance if the application
   * is going to send a IPv4 or an IPv6 packet, so this setup may not
   * actually be used.  Furthermore, the TCP logic is required to call
   * tcp_ip_select() prior to sending any packets.
   * We will try to set the correct value here basic on the binding of
   * the connection.
   */

  conn_lock(&conn->sconn);
  tcp_ip_select(conn);

  hdrlen = tcpip_hdrsize(conn);

  /* Increase the TCP sequence number */

  tcp_nextsequence();

  /* Reset the length variables. */

  dev->d_len    = 0;
  dev->d_sndlen = 0;

  if (conn->tcpstateflags == TCP_CLOSED)
    {
      /* Nothing to be done */

      conn_unlock(&conn->sconn);
      return;
    }

#ifdef CONFIG_NET_SOLINGER
  /* Send reset immediately if linger timeout.
   * Skip for TIME_WAIT -- by this state the four-way handshake is
   * complete, close() has returned, and the connection should simply
   * expire silently without sending RST.
   */

  if (conn->ltimeout != 0 &&
      conn->tcpstateflags != TCP_TIME_WAIT &&
      conn->ltimeout - clock_systime_ticks() <= 0)
    {
      conn->tcpstateflags = TCP_CLOSED;
      ninfo("TCP state: TCP_CLOSED\n");

      /* We call tcp_callback() with TCP_TIMEDOUT to
       * inform the application that the connection has
       * timed out.
       */

      tcp_callback(dev, conn, TCP_TIMEDOUT);

      /* We also send a reset packet to the remote host. */

      tcp_send(dev, conn, TCP_RST | TCP_ACK, hdrlen);

      goto done;
    }
  else
#endif

  /* Check if the connection is in a state in which we simply wait
   * for the connection to time out. If so, we increase the
   * connection's timer and remove the connection if it times
   * out.
   */

  if (conn->tcpstateflags == TCP_TIME_WAIT)
    {
#ifdef CONFIG_NET_TCP_DELAYED_ACK
      /* Flush pending delayed ACKs before checking the connection timer.
       * The timer expiry (dsec) may have been driven by rx_acktimer
       * rather than conn->timer, so we must handle delayed ACKs first.
       * Only FIN_WAIT_2 can have one pending here: rx_unackseg is set
       * solely in ESTABLISHED, FIN_WAIT_1 and FIN_WAIT_2, and every path
       * into TIME_WAIT sends an ACK first, which clears it.  Like
       * tcp_delack_timer_handler() in Linux, this keeps a pending delayed
       * ACK from being dropped during teardown.
       */

      if (conn->rx_unackseg > 0)
        {
          /* Do not pre-clear rx_unackseg here: tcp_sendcommon() clears both
           * rx_unackseg and rx_acktimer, but only when rx_unackseg is still
           * set.  Clearing it first would leave rx_acktimer armed, and
           * tcp_get_timeout() would then keep re-arming the work queue at
           * the delayed-ACK interval until FIN_WAIT_2 ends.
           */

          tcp_send(dev, conn, TCP_ACK, hdrlen);
          goto done;
        }
#endif

      /* Check if the timer exceeds the timeout value */

      if (conn->timer <= dsec)
        {
          /* Set the timer to zero value */

          conn->timer         = 0;
          conn->tcpstateflags = TCP_CLOSED;

          /* Notify upper layers about the timeout */

          tcp_callback(dev, conn, TCP_TIMEDOUT);

          ninfo("TCP state: TCP_CLOSED\n");
          goto done;
        }
      else
        {
          /* No timeout. Just update the decremented timer */

          conn->timer -= dsec;
        }
    }
  else if (conn->tcpstateflags != TCP_CLOSED)
    {
      /* If the connection has outstanding data, we increase the connection's
       * timer and see if it has reached the RTO value in which case we
       * retransmit.
       */

      if (conn->tx_unacked > 0)
        {
          /* The connection has outstanding data */

          if (conn->timer > dsec)
            {
              /* Will not yet decrement to zero */

              conn->timer -= dsec;
            }
          else
            {
              /* Will decrement to zero */

              conn->timer = 0;

              /* The first SYN of tcp_connect() is not a retransmission:
               * send it with the initial RTO and do not count it.
               */

              if ((conn->flags & TCP_SYNFIRST) != 0)
                {
                  conn->flags &= ~TCP_SYNFIRST;
                  if (conn->tcpstateflags == TCP_SYN_SENT)
                    {
                      tcp_setsequence(conn->sndseq, conn->rexmit_seq);
                      tcp_synack(dev, conn, TCP_SYN);
                      goto done;
                    }
                }

              /* Check for a timeout on connection in the TCP_SYN_RCVD state.
               * On such timeouts, we would normally resend the SYNACK until
               * the ACK is received, completing the 3-way handshake.  But if
               * the retry count elapsed, then we must assume that no ACK is
               * forthcoming and terminate the attempted connection.
               *
               * Send no reset: the peer never answered, and the source
               * address of the SYN can be spoofed.
               */

              if (conn->tcpstateflags == TCP_SYN_RCVD &&
                  conn->nrtx >= TCP_MAXSYNRTX)
                {
                  conn->tcpstateflags = TCP_CLOSED;
                  ninfo("TCP state: TCP_SYN_RCVD->TCP_CLOSED\n");

                  /* Notify the application that the connection has
                   * timed out. Only do this for active connect()
                   * (TCP_SYN_SENT → TCP_SYN_RCVD via simultaneous
                   * open), not for passive backlog connections.
                   *
                   * For the connecting case, let the callback handle
                   * cleanup and jump to done (matching TCP_SYN_SENT
                   * path).  For passive backlog, defer the free to
                   * avoid use-after-free when traversing the TCP
                   * connection list.
                   */

                  if (_SS_ISCONNECTING(conn->sconn.s_flags))
                    {
                      tcp_callback(dev, conn, TCP_TIMEDOUT);
                      goto done;
                    }

                  conn->crefs = 0;
                  conn->flags |= TCP_CLOSE_ARRANGED;
                  conn_unlock(&conn->sconn);
                  work_queue(LPWORK, &conn->clswork,
                             tcp_close_work, conn, 0);
                  return;
                }

              /* Otherwise, check for a timeout on an established connection.
               * If the retry count is exceeded in this case, we should
               * close the connection.
               */

              else if ((conn->tcpstateflags != TCP_SYN_SENT &&
                        conn->nrtx >= TCP_MAXRTX) ||
                       (conn->tcpstateflags == TCP_SYN_SENT &&
                        conn->nrtx >= TCP_MAXSYNRTX))
                {
                  conn->tcpstateflags = TCP_CLOSED;
                  ninfo("TCP state: TCP_CLOSED\n");

                  /* We send a reset packet to the remote host. */

                  tcp_send(dev, conn, TCP_RST | TCP_ACK, hdrlen);

                  /* We also call tcp_callback() with TCP_TIMEDOUT to
                   * inform the application that the connection has
                   * timed out.
                   */

                  tcp_callback(dev, conn, TCP_TIMEDOUT);
                  goto done;
                }

              /* Exponential backoff (RFC 6298 Section 5.5): double the
               * current RTO on every expiry, capped at TCP_RTO_MAX (at
               * least 60s as Section 2.5 requires).
               */

              conn->nrtx++;
#ifndef CONFIG_NET_TCP_FIXED_RTO
              conn->rto = MIN(conn->rto << 1, TCP_RTO_MAX);
#endif
              tcp_update_retrantimer(conn, conn->rto);

              /* Ok, so we need to retransmit. We do this differently
               * depending on which state we are in. In ESTABLISHED, we
               * call upon the application so that it may prepare the
               * data for the retransmit. In SYN_RCVD, we resend the
               * SYNACK that we sent earlier and in LAST_ACK we have to
               * retransmit our FINACK.
               */

#ifdef CONFIG_NET_STATISTICS
              g_netstats.tcp.rexmit++;
#endif
              switch (conn->tcpstateflags & TCP_STATE_MASK)
                {
                  case TCP_SYN_RCVD:

                    /* In the SYN_RCVD state, we should retransmit our
                     * SYNACK.
                     */

                    tcp_setsequence(conn->sndseq, conn->rexmit_seq);
                    tcp_synack(dev, conn, TCP_ACK | TCP_SYN);
                    goto done;

                  case TCP_SYN_SENT:

                    /* In the SYN_SENT state, we retransmit out SYN. */

                    tcp_setsequence(conn->sndseq, conn->rexmit_seq);
                    tcp_synack(dev, conn, TCP_SYN);
                    goto done;

                  case TCP_ESTABLISHED:
                  case TCP_CLOSE_WAIT:

                    /* In the ESTABLISHED state, we call upon the application
                     * to do the actual retransmit after which we jump into
                     * the code for sending out the packet.
                     */

                    result = tcp_callback(dev, conn, TCP_REXMIT);
                    tcp_rexmit(dev, conn, result);

#ifdef CONFIG_NET_TCP_CC_NEWRENO
                    /* If conn is TCP_INFR, it should enter to slow start */

                    if (conn->flags & TCP_INFR)
                      {
                        conn->flags &= ~TCP_INFR;
                      }

                    /* update the max_cwnd */

                    conn->max_cwnd = (conn->max_cwnd + 7 * conn->cwnd) >> 3;

                    /* reset cwnd and ssthresh, refers to RFC5681. */

                    conn->ssthresh = MAX(conn->cwnd / 2, 2 * conn->mss);
                    conn->cwnd = conn->mss;
#endif
                    goto done;

                  case TCP_FIN_WAIT_1:
                  case TCP_CLOSING:
                  case TCP_LAST_ACK:

                    /* In all these states we should retransmit a FINACK. */

                    tcp_setsequence(conn->sndseq, conn->rexmit_seq);
                    tcp_send(dev, conn, TCP_FIN | TCP_ACK, hdrlen);
                    goto done;
                }
            }
        }

      /* The connection does not have outstanding data.  Check if the TCP
       * connection has been established.
       */

      if ((conn->tcpstateflags & TCP_STATE_MASK) == TCP_ESTABLISHED ||
          (conn->tcpstateflags & TCP_STATE_MASK) == TCP_CLOSE_WAIT)
        {
#ifdef CONFIG_NET_TCP_KEEPALIVE
          /* Is this an established connected with KeepAlive enabled? */

          if (conn->keepalive)
            {
              /* Yes... has the idle period elapsed with no data or ACK
               * received from the remote peer?
               */

              if (conn->keeptimer > dsec)
                {
                  /* Will not yet decrement to zero */

                  conn->keeptimer -= dsec;
                }
              else
                {
                  /* Yes.. Has the retry count expired? */

                  if (conn->keepretries >= conn->keepcnt)
                    {
                      /* Yes... the peer is dead.  Close the connection
                       * as on a retransmission timeout.
                       */

                      conn->tcpstateflags = TCP_CLOSED;
                      ninfo("TCP state: TCP_CLOSED\n");

                      /* We send a reset packet to the remote host. */

                      tcp_send(dev, conn, TCP_RST | TCP_ACK, hdrlen);

                      /* We also call tcp_callback() with TCP_TIMEDOUT to
                       * inform all sockets and the connection monitor
                       * that the connection has timed out.
                       */

                      tcp_callback(dev, conn, TCP_TIMEDOUT);

                      /* Stop the timer work */

                      conn->keeptimer = 0;
                      conn->timer     = 0;
                    }
                  else
                    {
                      tcp_xmit_probe(dev, conn);

                      /* Update for the next probe */

                      conn->keeptimer = conn->keepintvl;
                      conn->keepretries++;
                    }

                  goto done;
                }
            }
#endif

          /* Is this an established connected with
           * Zero window probe enabled?
           */

          if (conn->zero_probe != 0)
            {
              if (conn->timer > dsec)
                {
                  /* Will not yet decrement to zero */

                  conn->timer -= dsec;
                }
              else
                {
                  /* Check how many probes have been sent since the last
                   * ACK.  Do this before transmitting so the last probe gets
                   * a full response interval.
                   */

                  if (conn->nrtx >= TCP_MAXRTX)
                    {
                      conn->zero_probe = 0;
                      conn->nrtx = 0;
                      conn->timer = 0;
                      conn->tcpstateflags = TCP_CLOSED;
                      ninfo("TCP state: TCP_CLOSED\n");

                      /* Notify the peer and application of the timeout. */

                      tcp_send(dev, conn, TCP_RST | TCP_ACK, hdrlen);
                      tcp_callback(dev, conn, TCP_TIMEDOUT);
                      goto done;
                    }

                  tcp_xmit_probe(dev, conn);
                  conn->nrtx++;

                  /* Back off the persist interval independently from the
                   * unanswered probe count.
                   */

                  if (conn->zero_probe < TCP_RTO_MAX)
                    {
                      conn->zero_probe =
                        MIN(conn->zero_probe << 1, TCP_RTO_MAX);
                    }

                  conn->timer = conn->zero_probe;
                  goto done;
                }
            }

#ifdef CONFIG_NET_TCP_DELAYED_ACK
          /* Handle delayed acknowledgments.  Is there a segment with a
           * delayed acknowledgment?
           */

          if (conn->rx_unackseg > 0)
            {
              tcp_send(dev, conn, TCP_ACK, hdrlen);
              goto done;
            }
#endif

          /* There was no need for a retransmission and there was no
           * need to probe the remote peer and there was no need to
           * send a delayed ACK.  We poll the application for new
           * outgoing data.
           */

          /* This poll ends the wait of tcp_wait_buffers().  A handler that
           * still finds no free buffer starts it again.  Do not look for
           * one here: it can become free between two looks.
           */

          if ((conn->flags & TCP_NOBUFS) != 0)
            {
              conn->flags &= ~TCP_NOBUFS;
              conn->flags |= TCP_BUFPOLL;
            }

          result = tcp_callback(dev, conn, TCP_POLL);
          conn->flags &= ~TCP_BUFPOLL;
          tcp_appsend(dev, conn, result);
          goto done;
        }

#ifdef CONFIG_NET_TCP_DELAYED_ACK
      /* Flush pending delayed ACKs for connections that have transitioned
       * out of ESTABLISHED/CLOSE_WAIT state (e.g., to FIN_WAIT_1) while a
       * delayed ACK was still pending.  FIN_WAIT_2 does not reach here; it
       * is served by the TIME_WAIT/FIN_WAIT_2 branch above.  Like
       * tcp_delack_timer_handler() in Linux, this keeps delayed ACKs from
       * being silently dropped during connection teardown.
       */

      if (conn->rx_unackseg > 0)
        {
          tcp_send(dev, conn, TCP_ACK, hdrlen);
          goto done;
        }
#endif
    }

  /* Nothing to be done */

  dev->d_len = 0;

done:
  tcp_update_timer(conn);
  conn_unlock(&conn->sconn);
}

#endif /* CONFIG_NET && CONFIG_NET_TCP */
