/****************************************************************************
 * drivers/net/netdev_gdbstub.c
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

#include <nuttx/gdbstub.h>
#include <nuttx/net/netdev_gdbstub.h>
#include <nuttx/net/netpoll.h>

#if defined(CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT) || \
    defined(CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH)
#  include <nuttx/wqueue.h>
#  include <nuttx/net/net.h>
#  include <nuttx/net/netdev.h>
#  include <nuttx/irq.h>
#endif

#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
#  include <debug.h>
#  include <poll.h>
#  include <string.h>
#  include <sys/socket.h>
#  include <netinet/in.h>
#  include <nuttx/net/net.h>
#endif

/****************************************************************************
 * Pre-processor definitions
 ****************************************************************************/

#ifdef CONFIG_SCHED_LPWORK
#  define NETDEV_GDBSTUB_WORK LPWORK
#else
#  define NETDEV_GDBSTUB_WORK HPWORK
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct netdev_gdbstub_s
{
  FAR struct gdb_state_s *state;
  struct netpoll_s        np;

#if defined(CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT) || \
    defined(CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH)
  struct work_s           work;
  int                     stopreason;
#endif

#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
  struct socket           psock;
  struct pollfd_s         fds;
#endif

  /* Send data via netpoll */

  CODE ssize_t (*send)(FAR struct netpoll_s *np,
                       FAR const void *buf, size_t len);

  /* Receive data via netpoll */

  CODE ssize_t (*recv)(FAR struct netpoll_s *np,
                       FAR void *buf, size_t len);
};

/****************************************************************************
 * Private Functions prototypes
 ****************************************************************************/

static ssize_t netdev_gdbstub_recv(FAR void *priv, FAR void *buf,
                                   size_t len);
static ssize_t netdev_gdbstub_send(FAR void *priv, FAR const char *buf,
                                   size_t len);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct netdev_gdbstub_s g_netdev_gdbstub;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_gdbstub_recv
 *
 * Description:
 *   This is gdbstub receive char function.
 *
 ****************************************************************************/

static ssize_t netdev_gdbstub_recv(FAR void *priv, FAR void *buf, size_t len)
{
  FAR struct netdev_gdbstub_s *gdbstub = priv;

  return gdbstub->recv(&gdbstub->np, buf, len);
}

/****************************************************************************
 * Name: netdev_gdbstub_send
 *
 * Description:
 *   This is gdbstub send char function.
 *
 ****************************************************************************/

static ssize_t netdev_gdbstub_send(FAR void *priv, FAR const char *buf,
                                   size_t len)
{
  FAR struct netdev_gdbstub_s *gdbstub = priv;

  return gdbstub->send(&gdbstub->np, buf, len);
}

#if defined(CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT) || \
    defined(CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH)
/****************************************************************************
 * Name: netdev_gdbstub_work
 *
 * Description:
 *   Enter the GDB stub on a work queue.
 *
 ****************************************************************************/

static void netdev_gdbstub_work(FAR void *arg)
{
  FAR struct netdev_gdbstub_s *gdbstub = arg;
  irqstate_t flags;

#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
  char buf[16];

  /* Drain anything the wake-up socket buffered. */

  while (psock_recvfrom(&gdbstub->psock, buf, sizeof(buf),
                        MSG_DONTWAIT, NULL, NULL) > 0);
#endif

  /* Upstream netpoll TX asserts netdev_lock() outside panic;
   * nxrmutex cannot be taken with interrupts disabled.
   */

  netdev_lock(&gdbstub->np.lower->netdev);
  flags = up_irq_save();
  gdb_process(gdbstub->state, gdbstub->stopreason, NULL);
  up_irq_restore(flags);
  netdev_unlock(&gdbstub->np.lower->netdev);
}
#endif

#ifdef CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT
/****************************************************************************
 * Name: netdev_gdbstub_notifier_setup
 *
 * Description:
 *   Schedule wait-for-connect when the bound interface is running; otherwise
 *   subscribe to the next carrier-up notification.  A scheduled session is
 *   one-shot and is not subscribed again.
 *
 ****************************************************************************/

static void netdev_gdbstub_notifier_setup(FAR void *arg)
{
  FAR struct netdev_gdbstub_s *gdbstub = arg;

  if (gdbstub->np.lower != NULL &&
      IFF_IS_RUNNING(gdbstub->np.lower->netdev.d_flags))
    {
      gdbstub->stopreason = GDB_STOPREASON_NONE;
      work_queue(NETDEV_GDBSTUB_WORK, &gdbstub->work,
                 netdev_gdbstub_work, gdbstub, 0);
    }
  else
    {
      netdev_notifier_setup(netdev_gdbstub_notifier_setup,
                            WORK_NET_UP, NULL, gdbstub);
    }
}
#endif

#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
/****************************************************************************
 * Name: netdev_gdbstub_poll
 *
 * Description:
 *   Wake-up socket poll callback.
 *
 ****************************************************************************/

static void netdev_gdbstub_poll(FAR struct pollfd_s *fds)
{
  FAR struct netdev_gdbstub_s *gdbstub = fds->arg;

  if ((fds->revents & POLLIN) != 0)
    {
      gdbstub->stopreason = GDB_STOPREASON_CTRLC;
      work_queue(NETDEV_GDBSTUB_WORK, &gdbstub->work,
                 netdev_gdbstub_work, gdbstub, 0);
    }

  fds->revents = 0;
}

/****************************************************************************
 * Name: netdev_gdbstub_attach
 *
 * Description:
 *   Open the wake-up socket on the gdbstub port.
 *
 ****************************************************************************/

static void netdev_gdbstub_attach(FAR void *arg)
{
  FAR struct netdev_gdbstub_s *gdbstub = arg;
  int ret;

#ifdef CONFIG_NET_UDP
  struct sockaddr_in addr;

  ret = psock_socket(AF_INET, SOCK_DGRAM, 0, &gdbstub->psock);
  if (ret < 0)
    {
      nerr("ERROR: gdbstub auto attach failed: %d\n", ret);
      return;
    }

  memset(&addr, 0, sizeof(addr));
  addr.sin_family      = AF_INET;
  addr.sin_port        = htons(CONFIG_GDBSTUB_NETDEV_PORT);
  addr.sin_addr.s_addr = htonl(INADDR_ANY);

  ret = psock_bind(&gdbstub->psock,
                   (FAR struct sockaddr *)&addr, sizeof(addr));
  if (ret >= 0)
    {
      gdbstub->fds.arg    = gdbstub;
      gdbstub->fds.events = POLLIN;
      gdbstub->fds.cb     = netdev_gdbstub_poll;

      ret = psock_poll(&gdbstub->psock, &gdbstub->fds, true);
    }

  if (ret < 0)
    {
      psock_close(&gdbstub->psock);
    }
#else
  ret = -ENOTSUP;
#endif

  if (ret < 0)
    {
      nerr("ERROR: gdbstub auto attach failed: %d\n", ret);
    }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_gdbstub_init
 *
 * Description:
 *   Register a NETDEV gdbstub channel
 *
 * Input Parameters:
 *   dev - The lower half device driver structure to be registered.
 *
 * Returned Value:
 *   Zero on success. A negated errno value is returned on a failure.
 *
 ****************************************************************************/

int netdev_gdbstub_init(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct netdev_gdbstub_s *gdbstub = &g_netdev_gdbstub;
  struct gdb_state_init_s      init;
  size_t                       pkt_size;
  int                          ret;

  /* Initialize netpoll based on link-layer type */

#ifdef CONFIG_NET_UDP
  if (dev->netdev.d_lltype == NET_LL_ETHERNET)
    {
      gdbstub->send = netpoll_udp_send;
      gdbstub->recv = netpoll_udp_recv;

      ret = netpoll_udp_init(&gdbstub->np, dev, CONFIG_GDBSTUB_NETDEV_PORT,
                             0, 0, NULL);
      if (ret < 0)
        {
          return ret;
        }

      /* UDP: one netpoll frame carries one gdb packet. */

      pkt_size = netpoll_get_maxlen(&gdbstub->np);
    }
  else
#endif

#ifdef CONFIG_NET_CAN
  if (dev->netdev.d_lltype == NET_LL_CAN)
    {
      gdbstub->send = netpoll_isotp_send;
      gdbstub->recv = netpoll_isotp_recv;

      ret = netpoll_isotp_init(&gdbstub->np, dev,
                               CONFIG_GDBSTUB_NETDEV_PORT,
                               CONFIG_GDBSTUB_NETDEV_PORT + 1);
      if (ret < 0)
        {
          return ret;
        }

      /* ISO-TP reassembles multi-frame messages up to 4095 bytes.
       * Netpoll's per-frame maxlen (8 or 64) would truncate gdb packets.
       * 0 tells gdbstub to use CONFIG_LIBC_GDBSTUB_PKTSIZE.
       */

      pkt_size = 0;
    }
  else
#endif

    {
      return -EINVAL;
    }

  /* Initialize GDB handler */

  init.send          = netdev_gdbstub_send;
  init.recv          = netdev_gdbstub_recv;
  init.monitor       = NULL;
  init.packet        = true;
  init.pkt_size      = pkt_size;
  init.wait          = false;
  init.priv          = gdbstub;
  init.panic_timeout = CONFIG_GDBSTUB_NETDEV_PANIC_TIMEOUT;

  gdbstub->state = gdb_state_init(&init);
  if (gdbstub->state == NULL)
    {
      return -ENOMEM;
    }

#ifdef CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT
  /* Wait for GDB connection through netdev notifier. */

  netdev_gdbstub_notifier_setup(gdbstub);
#endif

#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
  netdev_gdbstub_attach(gdbstub);
#endif

  return OK;
}
