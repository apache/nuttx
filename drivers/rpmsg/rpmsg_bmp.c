/****************************************************************************
 * drivers/rpmsg/rpmsg_bmp.c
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

#include <debug.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/param.h>

#include <nuttx/arch.h>
#include <nuttx/atomic.h>
#include <nuttx/clock.h>
#include <nuttx/crc32.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mpsc.h>
#include <nuttx/nuttx.h>
#include <nuttx/rpmsg/rpmsg.h>
#include <nuttx/reset/reset_ipc.h>
#include <nuttx/rpmsg/rpmsg_bmp.h>
#include <nuttx/semaphore.h>
#include <nuttx/wqueue.h>

#include <metal/mutex.h>

#include "rpmsg.h"
#include "rpmsg_bmp.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define rpmsg_bmp_from_rdev(d) \
  container_of(d, struct rpmsg_bmp_link_s, rdev)

#define RPMSG_BMP_CPUBIT(cpu)  ((cpu_set_t)1 << (cpu))
#define RPMSG_BMP_CPU(l)       ((l)->dev->bmp->cpu)
#define RPMSG_BMP_LBIT(l)      RPMSG_BMP_CPUBIT(RPMSG_BMP_CPU(l))
#define RPMSG_BMP_RBIT(l)      RPMSG_BMP_CPUBIT((l)->rcpu)

/* A channel's own RX pool, and the pool of a link's peer on it */

#define RPMSG_BMP_POOL(d)      ((d)->pools[(d)->bmp->cpu])
#define RPMSG_BMP_RPOOL(l)     ((l)->dev->pools[(l)->rcpu])

/* 64-byte (cache line) alignment avoids false sharing between cores */

#define RPMSG_BMP_CACHELINE    64
#define RPMSG_BMP_ALIGN(x)     ALIGN_UP(x, RPMSG_BMP_CACHELINE)

/* Longest single sleep of a sender waiting on the rpmsg work queue, before
 * it runs the works queued behind it (as rpmsg_virtio does)
 */

#define RPMSG_BMP_WAIT_MS      20

/* reset_ipc status pairs follow the last pool, one per CPU pair (lo, hi)
 * at [lo * ncpu + hi]: word 0 written by lo, the master, word 1 by hi.
 * Reserved even without RPMSG_BMP_RESET_IPC, so images built with and
 * without it still agree on the layout.
 */

#define RPMSG_BMP_STATUS_SIZE(ncpu) \
  RPMSG_BMP_ALIGN((ncpu) * (ncpu) * 2 * sizeof(uint32_t))

/* Each slot fuses the buf_s node and its buffer:
 *
 *   +----------------------+---------------------------------+
 *   | rpmsg_bmp_buf_s node | rpmsg_hdr + payload (buf_size)  |
 *   +----------------------+---------------------------------+
 */

#define RPMSG_BMP_BUF_HDR_SIZE \
  ALIGN_UP(sizeof(struct rpmsg_bmp_buf_s), 16)

#define RPMSG_BMP_BUF_SIZE(buf_size) \
  RPMSG_BMP_ALIGN(RPMSG_BMP_BUF_HDR_SIZE + (buf_size))

/* A pool's region: descriptor with its free queue slots, then the slots */

#define RPMSG_BMP_POOL_HDR_SIZE(n) \
  RPMSG_BMP_ALIGN(sizeof(struct rpmsg_bmp_pool_s) + \
                  (n) * RPMSG_BMP_MPMC_SLOT_SIZE(sizeof(FAR void *)))

#define RPMSG_BMP_POOL_SIZE(d) \
  (RPMSG_BMP_POOL_HDR_SIZE((d)->buf_num) + \
   (d)->buf_num * RPMSG_BMP_BUF_SIZE((d)->buf_size))

#define RPMSG_BMP_BUF_TO_HDR(buf) \
  ((FAR struct rpmsg_hdr *)((FAR char *)(buf) + RPMSG_BMP_BUF_HDR_SIZE))

#define RPMSG_BMP_HDR_TO_BUF(hdr, pool) \
  ((FAR struct rpmsg_bmp_buf_s *) \
   ((FAR char *)(hdr) - RPMSG_BMP_BUF_HDR_SIZE))

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct rpmsg_bmp_s;
struct rpmsg_bmp_dev_s;
struct rpmsg_bmp_link_s;

/* Fused into the front of each slot.  cpu is the sender, which the
 * receiver maps to its link through a private table.
 */

struct rpmsg_bmp_buf_s
{
  struct mpsc_node_s            node;   /* Intrusive MPSC node */
  uint8_t                       cpu;    /* Sender CPU id */
};

/* Per-pool descriptor.  Shared memory starts with the pool address table
 * (see rpmsg_bmp_pools_init), then each pool carved as:
 *
 *   rpmsg_bmp_pool_s + free_q slots       (64B aligned)
 *   buf_num x slot [buf_s | hdr+payload]  (64B aligned)
 *
 * Fields are grouped by writer, one cache line each.
 */

struct rpmsg_bmp_pool_s
{
  /* Set once by the owner.  ready MUST stay first: peers poll it before
   * the rest is set.
   */

  atomic_t                     ready;
  FAR char                    *buf_addr;   /* Base of fused slot region */
  uint32_t                     buf_size;   /* rpmsg_hdr + payload */
  uint32_t                     buf_num;    /* Must be power-of-2 */

  /* Vyukov MPSC data queue, producer and consumer on separate lines */

  struct mpsc_queue_s          data_q;

  /* Written by senders: bit N = CPU N is waiting for a buffer */

  atomic_t                     tx_wait aligned_data(RPMSG_BMP_CACHELINE);

  /* Written by the owner: non-zero while it drains, and bit N set once
   * its link towards CPU N is registered and may receive
   */

  atomic_t                     rx_suppress aligned_data(RPMSG_BMP_CACHELINE);
  atomic_t                     peers;

  /* Vyukov MPMC free queue.  MUST stay last: its slots follow the
   * header in the same carve (see rpmsg_bmp_mpmc_slot).
   */

  struct rpmsg_bmp_mpmc_s      free_q aligned_data(RPMSG_BMP_CACHELINE);
};

/* One link: a local channel towards one peer CPU.  It registers
 * /dev/rpmsg/<cpuname> and owns the rpmsg_device.
 */

struct rpmsg_bmp_link_s
{
  struct rpmsg_s                 rpmsg;
  struct rpmsg_device            rdev;
  FAR struct rpmsg_bmp_dev_s    *dev;    /* Owning RX channel */
  int                            rirq;   /* Raised to notify the peer */
  uint8_t                        rcpu;   /* Peer CPU id */

  sem_t                          wait;   /* Waits for a buffer in rpool */

  /* Threads counted on wait */

  atomic_t                       tx_nwait;
  struct work_s                  startwork;
};

/* One RX channel on this core.  It owns the channel's RX pool, which
 * every peer on this channel borrows from.  Both tables are indexed by
 * CPU id and hold NULL for a CPU that does not declare the channel.
 */

struct rpmsg_bmp_dev_s
{
  FAR struct rpmsg_bmp_s                   *bmp;    /* Owning context */
  FAR const struct rpmsg_bmp_dev_config_s  *cfg;    /* Its config entry */

  /* [ncpu] the channel's pool on each CPU, see RPMSG_BMP_POOL() */

  FAR struct rpmsg_bmp_pool_s             **pools;

  /* [ncpu] link to each peer.  MUST stay last: flexible array */

  FAR struct rpmsg_bmp_link_s              *links[];
};

/* Argument of one peer's RX irq: the irq says which peer raised it */

struct rpmsg_bmp_rx_s
{
  FAR struct rpmsg_bmp_s        *bmp;     /* NULL: no link with the peer */
  int                            irq;     /* Raised by the peer */
  uint8_t                        cpu;     /* Peer that raises this irq */

#ifdef CONFIG_RPMSG_BMP_RESET_IPC
  /* Panic/reset coordination with the peer: one channel per peer core */

  int                            rirq;    /* Raised to notify the peer */
  reset_ipc_callback_t           ipc_cb;  /* Run on each notification */
  struct reset_ipc_s             ipc;
#endif
};

/* Per-CPU private context, mirroring one rpmsg_bmp_config_s entry. */

struct rpmsg_bmp_s
{
  uint8_t                        cpu;     /* Logical id, from caller */
  FAR struct rpmsg_bmp_rx_s     *rx;      /* [ncpu] RX irq by sender */
  int                            ncpu;    /* max(cfgs[i].cpu) + 1 */
  int                            ndev;    /* == cfgs[cpu].ndev */

  /* This core's RX channels.  MUST stay last: flexible array. */

  FAR struct rpmsg_bmp_dev_s    *devs[];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static FAR void *
rpmsg_bmp_get_tx_payload_buffer(FAR struct rpmsg_device *rdev,
                                FAR uint32_t *len, int wait,
                                uint8_t priority);
static int rpmsg_bmp_send_offchannel_nocopy(FAR struct rpmsg_device *rdev,
                                            uint32_t src, uint32_t dst,
                                            FAR const void *data, int len);
static int rpmsg_bmp_send_offchannel_raw(FAR struct rpmsg_device *rdev,
                                         uint32_t src, uint32_t dst,
                                         FAR const void *data, int len,
                                         int wait, uint8_t priority);
static void rpmsg_bmp_hold_rx_buffer(FAR struct rpmsg_device *rdev,
                                     FAR void *rxbuf);
static void rpmsg_bmp_release_rx_buffer(FAR struct rpmsg_device *rdev,
                                        FAR void *rxbuf);
static int rpmsg_bmp_release_tx_buffer(FAR struct rpmsg_device *rdev,
                                       FAR void *txbuf);
static int rpmsg_bmp_get_rx_buffer_size(FAR struct rpmsg_device *rdev);
static int rpmsg_bmp_get_tx_buffer_size(FAR struct rpmsg_device *rdev);

static int rpmsg_bmp_wait(FAR struct rpmsg_s *rpmsg, clock_t delay);
static int rpmsg_bmp_post(FAR struct rpmsg_s *rpmsg);
static void rpmsg_bmp_dump(FAR struct rpmsg_s *rpmsg, bool verbose);
static FAR void *rpmsg_bmp_alloc_buf(FAR struct rpmsg_s *rpmsg,
                                     size_t size, size_t align);
static void rpmsg_bmp_free_buf(FAR struct rpmsg_s *rpmsg, FAR void *addr);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rpmsg_bmp_wait_pool
 *
 * Description:
 *   Wait until the peer pool is initialized, and check that the peer was
 *   built with the same table: ready holds the owner's table signature,
 *   and every invariant the RX path relies on (pool addresses, which CPU
 *   declares which channel) follows from that table.
 *
 * Returned Value:
 *   true when the link may start; false when the tables differ or this
 *   CPU is tearing the channel down (its own ready cleared)
 *
 ****************************************************************************/

static inline_function bool
rpmsg_bmp_wait_pool(FAR struct rpmsg_bmp_link_s *priv)
{
  FAR struct rpmsg_bmp_pool_s *lpool = RPMSG_BMP_POOL(priv->dev);
  FAR struct rpmsg_bmp_pool_s *rpool = RPMSG_BMP_RPOOL(priv);
  int lsig;
  int rsig;

  for (; ; )
    {
      lsig = atomic_read_acquire(&lpool->ready);
      if (lsig == 0)
        {
          return false;
        }

      rsig = atomic_read_acquire(&rpool->ready);
      if (rsig != 0)
        {
          break;
        }

      nxsig_usleep(USEC_PER_MSEC);
    }

  if (lsig != rsig)
    {
      rpmsgerr("cpu%d->cpu%d: config table differs (0x%x != 0x%x)\n",
               RPMSG_BMP_CPU(priv), priv->rcpu, lsig, rsig);
      return false;
    }

  return true;
}

/****************************************************************************
 * Name: rpmsg_bmp_wait_peer
 *
 * Description:
 *   Wait until the peer's link towards this CPU is registered.  Cannot
 *   deadlock between two live CPUs: both mark themselves ready before
 *   waiting.  A peer that never starts keeps this worker here until this
 *   CPU tears the channel down.
 *
 * Returned Value:
 *   true once the peer is registered; false on teardown
 *
 ****************************************************************************/

static inline_function bool
rpmsg_bmp_wait_peer(FAR struct rpmsg_bmp_link_s *priv)
{
  while ((atomic_read_acquire(&RPMSG_BMP_RPOOL(priv)->peers) &
          RPMSG_BMP_LBIT(priv)) == 0)
    {
      if (atomic_read_acquire(&RPMSG_BMP_POOL(priv->dev)->ready) == 0)
        {
          return false;
        }

      nxsig_usleep(USEC_PER_MSEC);
    }

  return true;
}

/****************************************************************************
 * Name: rpmsg_bmp_ns_callback
 ****************************************************************************/

static int rpmsg_bmp_ns_callback(FAR struct rpmsg_endpoint *ept,
                                 FAR void *data, size_t len,
                                 uint32_t src, FAR void *priv)
{
  struct rpmsg_ns_msg_max msg;

  /* The announcement has to be there and to fit in the local message */

  if (len < sizeof(struct rpmsg_ns_msg) || len > sizeof(msg))
    {
      return RPMSG_SUCCESS;
    }

  /* Copy out and release the buffer early to improve its utilization */

  memcpy(&msg, data, len);
  rpmsg_bmp_release_rx_buffer(priv, data);
  rpmsg_ns_handle_msg(priv, (FAR struct rpmsg_ns_msg *)&msg, len);

  return RPMSG_SUCCESS_BUFFER_RELEASED;
}

/****************************************************************************
 * Name: rpmsg_bmp_wait / rpmsg_bmp_post
 *
 * Description:
 *   rpmsg_tickwait() hooks.  A waiter running on an rpmsg work queue sleeps
 *   here, then runs the works queued behind it, so a sender blocked in a
 *   worker still processes the RX that returns its peer's buffers.
 *
 ****************************************************************************/

static int rpmsg_bmp_wait(FAR struct rpmsg_s *rpmsg, clock_t delay)
{
  FAR struct rpmsg_bmp_link_s *priv = (FAR struct rpmsg_bmp_link_s *)rpmsg;

  return nxsem_tickwait(&priv->wait,
                        MIN(delay, MSEC2TICK(RPMSG_BMP_WAIT_MS)));
}

static int rpmsg_bmp_post(FAR struct rpmsg_s *rpmsg)
{
  FAR struct rpmsg_bmp_link_s *priv = (FAR struct rpmsg_bmp_link_s *)rpmsg;
  int semcount = 0;

  nxsem_get_value(&priv->wait, &semcount);
  while (semcount++ < 1)
    {
      nxsem_post(&priv->wait);
    }

  return OK;
}

/****************************************************************************
 * Name: rpmsg_bmp_buf_get / rpmsg_bmp_buf_put
 *
 * Description:
 *   Take or drop a reference to a buffer.  The RX path, the application
 *   and rpmsg_bmp_release_tx_buffer() can drop one concurrently, so the
 *   count is updated atomically and put reports whether it dropped the
 *   last one, as rpmsg_port does.
 *
 ****************************************************************************/

/* struct rpmsg_hdr is packed, so &hdr->reserved is an unaligned pointer
 * that TASKING will not convert to an atomic one.  Land on the byte
 * address instead: a slot is 64-byte aligned and the count sits at a
 * 4-byte offset in the header, so the pointer is aligned at run time.
 */

#define RPMSG_BMP_HELD(hdr) \
  ((FAR atomic_t *)((FAR char *)(hdr) + \
                    offsetof(struct rpmsg_hdr, reserved)))

static inline_function void rpmsg_bmp_buf_get(FAR struct rpmsg_hdr *hdr)
{
  atomic_add(RPMSG_BMP_HELD(hdr), 1 << RPMSG_BUF_HELD_SHIFT);
}

static inline_function bool rpmsg_bmp_buf_put(FAR struct rpmsg_hdr *hdr)
{
  uint32_t reserved = atomic_sub(RPMSG_BMP_HELD(hdr),
                                 1 << RPMSG_BUF_HELD_SHIFT);

  return (reserved & RPMSG_BUF_HELD_MASK) == (1 << RPMSG_BUF_HELD_SHIFT);
}

/****************************************************************************
 * Name: rpmsg_bmp_get_tx_payload_buffer
 ****************************************************************************/

static FAR void *
rpmsg_bmp_get_tx_payload_buffer(FAR struct rpmsg_device *rdev,
                                FAR uint32_t *len, int wait,
                                uint8_t priority)
{
  FAR struct rpmsg_bmp_link_s *priv = rpmsg_bmp_from_rdev(rdev);
  FAR struct rpmsg_bmp_pool_s *pool = RPMSG_BMP_RPOOL(priv);
  FAR struct rpmsg_bmp_buf_s *buf;
  FAR struct rpmsg_hdr *hdr;

  for (; ; )
    {
      if (rpmsg_bmp_mpmc_dequeue(&pool->free_q, &buf, sizeof(buf)))
        {
          break;
        }

      if (!wait)
        {
          return NULL;
        }

      /* Count in before setting the bit: a waker that clears the bit then
       * posts for every waiter counted, including one not asleep yet,
       * whose wait then returns at once.  A spare post costs one extra
       * loop.  A waiter woken without a buffer counts in again here.
       */

      atomic_add(&priv->tx_nwait, 1);
      atomic_or(&pool->tx_wait, RPMSG_BMP_LBIT(priv));
      if (!rpmsg_bmp_mpmc_dequeue(&pool->free_q, &buf, sizeof(buf)))
        {
          rpmsg_tickwait(&rdev->ns_ept, &priv->wait,
                         MSEC2TICK(RPMSG_BMP_WAIT_MS));
          atomic_sub(&priv->tx_nwait, 1);
          continue;
        }

      atomic_sub(&priv->tx_nwait, 1);
      break;
    }

  /* Held by the caller, so rpmsg_bmp_release_tx_buffer() can return it
   * if the caller drops it unsent; sending resets the count.
   */

  hdr = RPMSG_BMP_BUF_TO_HDR(buf);
  rpmsg_bmp_buf_get(hdr);
  *len = pool->buf_size - sizeof(struct rpmsg_hdr);
  return RPMSG_LOCATE_DATA(hdr);
}

/****************************************************************************
 * Name: rpmsg_bmp_send_offchannel_nocopy
 ****************************************************************************/

static int rpmsg_bmp_send_offchannel_nocopy(FAR struct rpmsg_device *rdev,
                                            uint32_t src, uint32_t dst,
                                            FAR const void *data, int len)
{
  FAR struct rpmsg_bmp_link_s *priv = rpmsg_bmp_from_rdev(rdev);
  FAR struct rpmsg_hdr *hdr = RPMSG_LOCATE_HDR(data);
  FAR struct rpmsg_bmp_pool_s *rpool = RPMSG_BMP_RPOOL(priv);
  FAR struct rpmsg_bmp_buf_s *buf = RPMSG_BMP_HDR_TO_BUF(hdr, rpool);

  hdr->dst = dst;
  hdr->src = src;
  hdr->len = len;
  hdr->reserved = 0;
  hdr->flags = 0;

  buf->cpu = RPMSG_BMP_CPU(priv);

  /* data_q itself signals pending data, no separate flag is needed */

  mpsc_enqueue(&rpool->data_q, (FAR struct mpsc_node_s *)&buf->node);

  if (!atomic_read(&rpool->rx_suppress))
    {
      up_trigger_irq(priv->rirq, RPMSG_BMP_RBIT(priv));
    }

  return len;
}

/****************************************************************************
 * Name: rpmsg_bmp_send_offchannel_raw
 ****************************************************************************/

static int rpmsg_bmp_send_offchannel_raw(FAR struct rpmsg_device *rdev,
                                         uint32_t src, uint32_t dst,
                                         FAR const void *data, int len,
                                         int wait, uint8_t priority)
{
  uint32_t buflen;
  FAR void *buf;

  buf = rpmsg_bmp_get_tx_payload_buffer(rdev, &buflen, wait, priority);
  if (buf == NULL)
    {
      return RPMSG_ERR_NO_BUFF;
    }

  if (len >= buflen)
    {
      len = buflen;
    }

  memcpy(buf, data, len);

  return rpmsg_bmp_send_offchannel_nocopy(rdev, src, dst, buf, len);
}

/****************************************************************************
 * Name: rpmsg_bmp_hold_rx_buffer
 ****************************************************************************/

static void rpmsg_bmp_hold_rx_buffer(FAR struct rpmsg_device *rdev,
                                     FAR void *rxbuf)
{
  FAR struct rpmsg_hdr *hdr = RPMSG_LOCATE_HDR(rxbuf);

  rpmsg_bmp_buf_get(hdr);
}

/****************************************************************************
 * Name: rpmsg_bmp_wake_waiters
 *
 * Description:
 *   Wake every thread of this CPU waiting on priv for a buffer of pool.
 *   Each waiter is counted in tx_nwait before it sets the bit, so once
 *   the bit is seen and cleared, tx_nwait covers all of them, asleep or
 *   about to sleep.
 *
 ****************************************************************************/

static inline_function void
rpmsg_bmp_wake_waiters(FAR struct rpmsg_bmp_pool_s *pool,
                       FAR struct rpmsg_bmp_link_s *priv)
{
  int nwait;

  if ((atomic_and(&pool->tx_wait, ~RPMSG_BMP_LBIT(priv)) &
       RPMSG_BMP_LBIT(priv)) != 0)
    {
      nwait = atomic_read(&priv->tx_nwait);
      while (nwait-- > 0)
        {
          nxsem_post(&priv->wait);
        }
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_return_buffer_notify
 ****************************************************************************/

static inline_function void
rpmsg_bmp_return_buffer_notify(FAR struct rpmsg_bmp_pool_s *pool,
                               FAR struct rpmsg_bmp_link_s *priv)
{
  FAR struct rpmsg_bmp_dev_s *dev = priv->dev;
  cpu_set_t cpuset = (cpu_set_t)atomic_read(&pool->tx_wait);
  FAR struct rpmsg_bmp_link_s *peer;
  int i;

  if (cpuset == 0)
    {
      return;
    }

  if ((cpuset & RPMSG_BMP_LBIT(priv)) != 0)
    {
      rpmsg_bmp_wake_waiters(pool, priv);
    }

  cpuset &= ~RPMSG_BMP_LBIT(priv);

  /* A CPU waiting on this channel's pool declares the channel too, so it
   * is the peer of one of the channel's links.
   */

  for (i = 0; i < dev->bmp->ncpu; i++)
    {
      peer = dev->links[i];
      if (peer != NULL && (cpuset & RPMSG_BMP_RBIT(peer)) != 0)
        {
          up_trigger_irq(peer->rirq, RPMSG_BMP_RBIT(peer));
        }
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_return_buffer
 ****************************************************************************/

static inline_function void
rpmsg_bmp_return_buffer(FAR struct rpmsg_bmp_pool_s *pool,
                        FAR struct rpmsg_hdr *hdr,
                        FAR struct rpmsg_bmp_link_s *priv)
{
  FAR struct rpmsg_bmp_buf_s *buf = RPMSG_BMP_HDR_TO_BUF(hdr, pool);

  rpmsg_bmp_mpmc_enqueue(&pool->free_q, &buf, sizeof(buf));
  rpmsg_bmp_return_buffer_notify(pool, priv);
}

/****************************************************************************
 * Name: rpmsg_bmp_release_rx_buffer
 ****************************************************************************/

static void rpmsg_bmp_release_rx_buffer(FAR struct rpmsg_device *rdev,
                                        FAR void *rxbuf)
{
  FAR struct rpmsg_hdr *hdr = RPMSG_LOCATE_HDR(rxbuf);
  FAR struct rpmsg_bmp_link_s *priv = rpmsg_bmp_from_rdev(rdev);

  if (rpmsg_bmp_buf_put(hdr))
    {
      rpmsg_bmp_return_buffer(RPMSG_BMP_POOL(priv->dev), hdr, priv);
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_release_tx_buffer
 ****************************************************************************/

static int rpmsg_bmp_release_tx_buffer(FAR struct rpmsg_device *rdev,
                                       FAR void *txbuf)
{
  FAR struct rpmsg_bmp_link_s *priv = rpmsg_bmp_from_rdev(rdev);
  FAR struct rpmsg_hdr *hdr = RPMSG_LOCATE_HDR(txbuf);

  if (rpmsg_bmp_buf_put(hdr))
    {
      rpmsg_bmp_return_buffer(RPMSG_BMP_RPOOL(priv), hdr, priv);
    }

  return RPMSG_SUCCESS;
}

/****************************************************************************
 * Name: rpmsg_bmp_get_rx_buffer_size / rpmsg_bmp_get_tx_buffer_size
 ****************************************************************************/

static int rpmsg_bmp_get_rx_buffer_size(FAR struct rpmsg_device *rdev)
{
  FAR struct rpmsg_bmp_link_s *priv = rpmsg_bmp_from_rdev(rdev);

  return RPMSG_BMP_POOL(priv->dev)->buf_size - sizeof(struct rpmsg_hdr);
}

static int rpmsg_bmp_get_tx_buffer_size(FAR struct rpmsg_device *rdev)
{
  FAR struct rpmsg_bmp_link_s *priv = rpmsg_bmp_from_rdev(rdev);

  return RPMSG_BMP_RPOOL(priv)->buf_size - sizeof(struct rpmsg_hdr);
}

/****************************************************************************
 * Name: rpmsg_bmp_dump
 ****************************************************************************/

static void rpmsg_bmp_dump(FAR struct rpmsg_s *rpmsg, bool verbose)
{
  FAR struct rpmsg_bmp_link_s *priv =
    container_of(rpmsg, struct rpmsg_bmp_link_s, rpmsg);
  FAR struct rpmsg_bmp_pool_s *lpool = RPMSG_BMP_POOL(priv->dev);
  FAR struct rpmsg_bmp_pool_s *rpool = RPMSG_BMP_RPOOL(priv);

  _emerg("rpmsg_bmp link %s <-> %s:\n",
         priv->rpmsg.local_cpuname, priv->rpmsg.cpuname);
  _emerg("  lpool: size=%"PRIu32" num=%"PRIu32" empty=%d/%d\n",
         lpool->buf_size, lpool->buf_num,
         rpmsg_bmp_mpmc_count(&lpool->free_q) == 0,
         mpsc_empty(&lpool->data_q));
  _emerg("  rpool: size=%"PRIu32" num=%"PRIu32" empty=%d/%d\n",
         rpool->buf_size, rpool->buf_num,
         rpmsg_bmp_mpmc_count(&rpool->free_q) == 0,
         mpsc_empty(&rpool->data_q));
  _emerg("  rx_suppress=0x%"PRIx32" tx_wait=0x%"PRIx32"\n",
         (uint32_t)atomic_read(&lpool->rx_suppress),
         (uint32_t)atomic_read(&rpool->tx_wait));
  _emerg("  peers=0x%"PRIx32"/0x%"PRIx32"\n",
         (uint32_t)atomic_read(&lpool->peers),
         (uint32_t)atomic_read(&rpool->peers));

  if (verbose)
    {
      metal_mutex_acquire(&priv->rdev.lock);
      rpmsg_dump_epts(&priv->rdev);
      metal_mutex_release(&priv->rdev.lock);

      _emerg("  lpool data_q empty: %d\n", mpsc_empty(&lpool->data_q));
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_alloc_buf / rpmsg_bmp_free_buf
 ****************************************************************************/

static FAR void *rpmsg_bmp_alloc_buf(FAR struct rpmsg_s *rpmsg,
                                     size_t size, size_t align)
{
  return kmm_memalign(align, size);
}

static void rpmsg_bmp_free_buf(FAR struct rpmsg_s *rpmsg, FAR void *addr)
{
  kmm_free(addr);
}

/****************************************************************************
 * Name: rpmsg_bmp_process_rx_buffer
 ****************************************************************************/

static inline_function int
rpmsg_bmp_process_rx_buffer(FAR struct rpmsg_device *rdev,
                            FAR struct rpmsg_endpoint *ept,
                            FAR struct rpmsg_hdr *hdr)
{
  int status;

  if (ept->dest_addr == RPMSG_ADDR_ANY)
    {
      ept->dest_addr = hdr->src;
    }

  rpmsg_ept_incref(ept);
  metal_mutex_release(&rdev->lock);

  status = ept->cb(ept, RPMSG_LOCATE_DATA(hdr),
                   hdr->len, hdr->src, ept->priv);

  rpmsg_ept_decref(ept);
  metal_mutex_acquire(&rdev->lock);
  return status;
}

/****************************************************************************
 * Name: rpmsg_bmp_rx_worker
 ****************************************************************************/

static void rpmsg_bmp_rx_worker(FAR struct rpmsg_s *rpmsg, FAR void *arg)
{
  FAR struct rpmsg_bmp_link_s *priv =
    container_of(rpmsg, struct rpmsg_bmp_link_s, rpmsg);
  FAR struct rpmsg_device *rdev = &priv->rdev;
  FAR struct rpmsg_bmp_pool_s *pool = RPMSG_BMP_POOL(priv->dev);
  FAR struct rpmsg_hdr *hdr = arg;
  FAR struct rpmsg_endpoint *ept;
  int status = RPMSG_SUCCESS;

  metal_mutex_acquire(&rdev->lock);
  ept = rpmsg_get_ept_from_addr(rdev, hdr->dst);
  if (ept != NULL)
    {
      status = rpmsg_bmp_process_rx_buffer(rdev, ept, hdr);
    }

  if (status != RPMSG_SUCCESS_BUFFER_RELEASED)
    {
      if (rpmsg_bmp_buf_put(hdr))
        {
          rpmsg_bmp_return_buffer(pool, hdr, priv);
        }
    }

  metal_mutex_release(&rdev->lock);
}

/****************************************************************************
 * Name: rpmsg_bmp_drain_pool
 *
 * Description:
 *   Drain the pool's data queue and dispatch each buffer to its link.
 *   Called from the IRQ handler.
 *
 ****************************************************************************/

static void rpmsg_bmp_drain_pool(FAR struct rpmsg_bmp_dev_s *dev)
{
  FAR struct rpmsg_bmp_pool_s *pool = RPMSG_BMP_POOL(dev);
  FAR struct rpmsg_bmp_buf_s *buf;
  FAR struct rpmsg_bmp_link_s *priv = NULL;
  FAR struct rpmsg_device *rdev;
  FAR struct rpmsg_endpoint *ept;
  FAR struct rpmsg_hdr *hdr;
  bool release = false;
  int status;

  /* Only this core writes rx_suppress, so plain stores do */

  atomic_set(&pool->rx_suppress, 1);

  for (; ; )
    {
      buf = (FAR struct rpmsg_bmp_buf_s *)
              mpsc_dequeue_spin(&pool->data_q);
      if (buf == NULL)
        {
          /* Re-check after clearing, or a racing enqueue is lost.  The
           * barrier keeps the re-read after the clear.
           */

          atomic_set(&pool->rx_suppress, 0);
          UP_DSB();
          buf = (FAR struct rpmsg_bmp_buf_s *)
                  mpsc_dequeue_spin(&pool->data_q);
          if (buf == NULL)
            {
              break;
            }

          atomic_set(&pool->rx_suppress, 1);
        }

      /* A peer sends only after seeing its bit in pool->peers, which is
       * set once its link is registered, and only if both CPUs carry the
       * same table (rpmsg_bmp_wait_pool).  Teardown detaches the irq
       * before freeing the links.
       */

      DEBUGASSERT(buf->cpu < dev->bmp->ncpu);
      priv = dev->links[buf->cpu];
      DEBUGASSERT(priv != NULL);

      hdr  = RPMSG_BMP_BUF_TO_HDR(buf);
      rdev = &priv->rdev;

      rpmsg_bmp_buf_get(hdr);

      ept = rpmsg_get_ept_from_addr(rdev, hdr->dst);
      if (ept != NULL)
        {
          uint8_t priority = ept->priority;

          if (ept == &rdev->ns_ept)
            {
              FAR struct rpmsg_endpoint *ept_;
              FAR struct rpmsg_ns_msg *ns_msg;

              ns_msg = (FAR struct rpmsg_ns_msg *)RPMSG_LOCATE_DATA(hdr);
              ept_ = rpmsg_get_endpoint(rdev, ns_msg->name,
                                        RPMSG_ADDR_ANY, hdr->dst);

              /* ns_ept inherits only a non-RT priority, to avoid overflow */

              if (ept_ != NULL && ept_->priority != RPMSG_PRIO_RT)
                {
                  priority = ept_->priority;
                }
            }

          if (priority == RPMSG_PRIO_RT && ept != &rdev->ns_ept &&
              ept->dest_addr != RPMSG_ADDR_ANY)
            {
              /* RT: process directly in interrupt context */

              status = rpmsg_bmp_process_rx_buffer(rdev, ept, hdr);
            }
          else
            {
              /* Non-RT: defer to workqueue */

              rpmsg_queue_rx_work(&priv->rpmsg, priority,
                                  rpmsg_bmp_rx_worker, hdr);
              status = RPMSG_SUCCESS_BUFFER_RELEASED;
            }
        }
      else
        {
          status = RPMSG_SUCCESS;
        }

      if (status != RPMSG_SUCCESS_BUFFER_RELEASED)
        {
          if (rpmsg_bmp_buf_put(hdr))
            {
              buf = RPMSG_BMP_HDR_TO_BUF(hdr, pool);
              rpmsg_bmp_mpmc_enqueue(&pool->free_q, &buf,
                                     sizeof(buf));
              release = true;
            }
        }
    }

  if (release)
    {
      rpmsg_bmp_return_buffer_notify(pool, priv);
    }
}

/* Lock every link of a channel across its drain: the target link is
 * only known after dequeue.
 */

static inline_function void rpmsg_bmp_lock(FAR struct rpmsg_bmp_dev_s *dev)
{
  int cpu;

  for (cpu = 0; cpu < dev->bmp->ncpu; cpu++)
    {
      if (dev->links[cpu] != NULL)
        {
          metal_mutex_acquire(&dev->links[cpu]->rdev.lock);
        }
    }
}

static inline_function void
rpmsg_bmp_unlock(FAR struct rpmsg_bmp_dev_s *dev)
{
  int cpu;

  for (cpu = 0; cpu < dev->bmp->ncpu; cpu++)
    {
      if (dev->links[cpu] != NULL)
        {
          metal_mutex_release(&dev->links[cpu]->rdev.lock);
        }
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_interrupt
 *
 * Description:
 *   RX handler of one peer: drain the channels shared with it and wake
 *   links waiting on its pools.  Peers sharing one irq number are chained
 *   (IRQCHAIN), each with its own argument.
 *
 ****************************************************************************/

static int rpmsg_bmp_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct rpmsg_bmp_rx_s *rx = arg;
  FAR struct rpmsg_bmp_s *bmp = rx->bmp;
  FAR struct rpmsg_bmp_link_s *priv;
  FAR struct rpmsg_bmp_dev_s *dev;
  int i;

#ifdef CONFIG_RPMSG_BMP_RESET_IPC
  /* Before any link lock: on a peer panic this spins out the PAUSE and
   * then panics this core too.
   */

  if (rx->ipc_cb != NULL)
    {
      rx->ipc_cb(&rx->ipc);
    }
#endif

  for (i = 0; i < bmp->ndev; i++)
    {
      dev  = bmp->devs[i];
      priv = dev->links[rx->cpu];
      if (priv == NULL)
        {
          continue;
        }

      if (!mpsc_empty(&RPMSG_BMP_POOL(dev)->data_q))
        {
          rpmsg_bmp_lock(dev);
          rpmsg_bmp_drain_pool(dev);
          rpmsg_bmp_unlock(dev);
        }

      if (atomic_read(&RPMSG_BMP_RPOOL(priv)->tx_wait) &
          RPMSG_BMP_LBIT(priv))
        {
          rpmsg_bmp_wake_waiters(RPMSG_BMP_RPOOL(priv), priv);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: rpmsg_bmp_rdev_init
 ****************************************************************************/

static inline_function void
rpmsg_bmp_rdev_init(FAR struct rpmsg_device *rdev)
{
  memset(rdev, 0, sizeof(*rdev));
  metal_mutex_init(&rdev->lock);
  metal_list_init(&rdev->endpoints);

  rdev->ns_bind_extra_cb = rpmsg_ns_bind_extra;
  rdev->ns_unbind_cb = rpmsg_ns_unbind;
  rdev->support_ns = true;
  rdev->support_ack = true;

  rdev->ops.send_offchannel_raw = rpmsg_bmp_send_offchannel_raw;
  rdev->ops.hold_rx_buffer = rpmsg_bmp_hold_rx_buffer;
  rdev->ops.release_rx_buffer = rpmsg_bmp_release_rx_buffer;
  rdev->ops.get_tx_payload_buffer = rpmsg_bmp_get_tx_payload_buffer;
  rdev->ops.send_offchannel_nocopy = rpmsg_bmp_send_offchannel_nocopy;
  rdev->ops.release_tx_buffer = rpmsg_bmp_release_tx_buffer;
  rdev->ops.get_rx_buffer_size = rpmsg_bmp_get_rx_buffer_size;
  rdev->ops.get_tx_buffer_size = rpmsg_bmp_get_tx_buffer_size;

  rpmsg_register_endpoint(rdev, &rdev->ns_ept, "NS",
                          RPMSG_NS_EPT_ADDR, RPMSG_NS_EPT_ADDR,
                          rpmsg_bmp_ns_callback, NULL, rdev);
}

/****************************************************************************
 * Name: rpmsg_bmp_start_worker
 ****************************************************************************/

static void rpmsg_bmp_start_worker(FAR void *arg)
{
  static const struct rpmsg_ops_s g_rpmsg_bmp_ops =
  {
    rpmsg_bmp_wait,         /* wait */
    rpmsg_bmp_post,         /* post */
    NULL,                   /* ioctl */
    NULL,                   /* panic */
    rpmsg_bmp_dump,         /* dump */
    NULL,                   /* get_timestamp */
    rpmsg_bmp_alloc_buf,    /* alloc_buf */
    rpmsg_bmp_free_buf,     /* free_buf */
  };

  FAR struct rpmsg_bmp_link_s *priv = arg;
  char name[64];
  int ret;

  if (!rpmsg_bmp_wait_pool(priv))
    {
      return;
    }

  /* This CPU receives only buffers of its own pool, so that bounds the
   * buffers in flight on this link and thus its RX work slots.
   */

  snprintf(name, sizeof(name), "/dev/rpmsg/%s", priv->rpmsg.cpuname);
  ret = rpmsg_register(name, &priv->rpmsg, &g_rpmsg_bmp_ops,
                       RPMSG_BMP_POOL(priv->dev)->buf_num);
  if (ret < 0)
    {
      rpmsgerr("rpmsg_register failed for cpu%d->cpu%d: %d\n",
               RPMSG_BMP_CPU(priv), priv->rcpu, ret);
      return;
    }

  /* Mark this link ready only once it can receive: the peer may send as
   * soon as it sees the bit, and an NS message dropped here is never
   * retransmitted.
   */

  atomic_or(&RPMSG_BMP_POOL(priv->dev)->peers, RPMSG_BMP_RBIT(priv));

  if (!rpmsg_bmp_wait_peer(priv))
    {
      return;
    }

  /* Handle messages that arrived before this link started */

  rpmsg_bmp_lock(priv->dev);
  rpmsg_bmp_drain_pool(priv->dev);
  rpmsg_bmp_unlock(priv->dev);

  rpmsg_device_created(&priv->rpmsg);
}

/****************************************************************************
 * Name: rpmsg_bmp_find_dev
 *
 * Description:
 *   Index of the channel called name on pcfg, or -1 if none.
 *
 ****************************************************************************/

static inline_function int
rpmsg_bmp_find_dev(FAR const struct rpmsg_bmp_config_s *pcfg,
                   FAR const char *name)
{
  int i;

  for (i = 0; i < pcfg->ndev; i++)
    {
      if (strcmp(pcfg->devs[i].name, name) == 0)
        {
          return i;
        }
    }

  return -1;
}

/****************************************************************************
 * Name: rpmsg_bmp_is_base
 *
 * Description:
 *   A base channel registers /dev/rpmsg/<cpuname>, any other one
 *   /dev/rpmsg/<cpuname>_<name>.
 *
 ****************************************************************************/

static inline_function bool rpmsg_bmp_is_base(FAR const char *name)
{
  return strncmp(name, "base", 4) == 0;
}

/****************************************************************************
 * Name: rpmsg_bmp_get_ncpu
 *
 * Description:
 *   max(cfgs[i].cpu) + 1, so every core carves the same layout.
 *
 ****************************************************************************/

static inline_function int
rpmsg_bmp_get_ncpu(FAR const struct rpmsg_bmp_config_s *cfgs, int ncfg)
{
  int ncpu = 0;
  int i;

  for (i = 0; i < ncfg; i++)
    {
      ncpu = MAX(ncpu, cfgs[i].cpu + 1);
    }

  return ncpu;
}

/****************************************************************************
 * Name: rpmsg_bmp_validate
 *
 * Description:
 *   Validate the arguments and the table once, including that the table
 *   fits in len bytes of shared memory, so setup needs no config error
 *   paths.
 *
 * Returned Value:
 *   Bytes the table takes on success; -EINVAL for a bad argument or entry,
 *   -ENOMEM when len is too small
 *
 ****************************************************************************/

static ssize_t
rpmsg_bmp_validate(FAR void *base, size_t len,
                   FAR const struct rpmsg_bmp_config_s *cfgs, int ncfg)
{
  FAR const struct rpmsg_bmp_dev_config_s *d;
  size_t size = 0;
  int i;
  int j;
  int k;

  if (base == NULL || cfgs == NULL || ncfg <= 0)
    {
      return -EINVAL;
    }

  for (i = 0; i < ncfg; i++)
    {
      /* Each CPU is a bit of a cpu_set_t and of the atomic_t peer maps */

      if (cfgs[i].ndev <= 0 || cfgs[i].devs == NULL ||
          cfgs[i].cpuname == NULL || cfgs[i].irqs == NULL ||
          cfgs[i].cpu >= sizeof(cpu_set_t) * 8)
        {
          rpmsgerr("bad config entry %d\n", i);
          return -EINVAL;
        }

      for (j = 0; j < cfgs[i].ndev; j++)
        {
          d = &cfgs[i].devs[j];
          if (d->name == NULL || d->buf_size < sizeof(struct rpmsg_hdr) ||
              d->buf_num == 0 || (d->buf_num & (d->buf_num - 1)) != 0)
            {
              rpmsgerr("bad channel %d of cpu%d\n", j, cfgs[i].cpu);
              return -EINVAL;
            }

          for (k = 0; k < j; k++)
            {
              if (strcmp(d->name, cfgs[i].devs[k].name) == 0)
                {
                  rpmsgerr("channel %s twice on cpu%d\n", d->name,
                           cfgs[i].cpu);
                  return -EINVAL;
                }
            }

          size += RPMSG_BMP_POOL_SIZE(d);
        }
    }

  size += RPMSG_BMP_STATUS_SIZE(rpmsg_bmp_get_ncpu(cfgs, ncfg));
  if (size > len)
    {
      rpmsgerr("shared memory too small: %zu < %zu\n", len, size);
      return -ENOMEM;
    }

  return size;
}

/****************************************************************************
 * Name: rpmsg_bmp_get_cfgid
 *
 * Description:
 *   Index of this CPU's entry in cfgs[], or -1 when there is none.
 *
 ****************************************************************************/

static inline_function int
rpmsg_bmp_get_cfgid(FAR const struct rpmsg_bmp_config_s *cfgs, int ncfg,
                    uint8_t cpu)
{
  int i;

  for (i = 0; i < ncfg; i++)
    {
      if (cfgs[i].cpu == cpu)
        {
          return i;
        }
    }

  return -1;
}

/****************************************************************************
 * Name: rpmsg_bmp_get_sig
 *
 * Description:
 *   Signature of the table: CRC32 over everything that decides the shared
 *   layout and which CPUs link on which channel.  Never 0, which marks a
 *   pool as not (or no longer) initialized.
 *
 ****************************************************************************/

static int rpmsg_bmp_get_sig(FAR const struct rpmsg_bmp_config_s *cfgs,
                             int ncfg)
{
  FAR const struct rpmsg_bmp_dev_config_s *d;
  uint32_t crc = 0;
  int i;
  int j;

  for (i = 0; i < ncfg; i++)
    {
      crc = crc32part(&cfgs[i].cpu, sizeof(cfgs[i].cpu), crc);
      crc = crc32part((FAR const uint8_t *)cfgs[i].cpuname,
                      strlen(cfgs[i].cpuname), crc);

      for (j = 0; j < cfgs[i].ndev; j++)
        {
          d   = &cfgs[i].devs[j];
          crc = crc32part((FAR const uint8_t *)d->name, strlen(d->name),
                          crc);
          crc = crc32part((FAR const uint8_t *)&d->buf_size,
                          sizeof(d->buf_size), crc);
          crc = crc32part((FAR const uint8_t *)&d->buf_num,
                          sizeof(d->buf_num), crc);
        }
    }

  return crc != 0 ? (int)crc : 1;
}

/****************************************************************************
 * Name: rpmsg_bmp_pool_init
 *
 * Description:
 *   Initialize a pool owned by this CPU.  Publishing sig, the table
 *   signature, as ready lets each peer check it carries the same table.
 *
 ****************************************************************************/

static inline_function void
rpmsg_bmp_pool_init(FAR struct rpmsg_bmp_pool_s *pool,
                    FAR const struct rpmsg_bmp_dev_config_s *d, int sig)
{
  FAR struct rpmsg_bmp_mpmc_s *free_q = &pool->free_q;
  size_t slot_size = RPMSG_BMP_BUF_SIZE(d->buf_size);
  FAR struct rpmsg_bmp_buf_s *buf;
  uint32_t i;

  pool->buf_addr = (FAR char *)pool + RPMSG_BMP_POOL_HDR_SIZE(d->buf_num);
  pool->buf_size = d->buf_size;
  pool->buf_num  = d->buf_num;

  rpmsg_bmp_mpmc_init(free_q, d->buf_num, sizeof(buf));
  mpsc_init(&pool->data_q);

  atomic_set(&pool->tx_wait, 0);
  atomic_set(&pool->rx_suppress, 0);
  atomic_set(&pool->peers, 0);

  for (i = 0; i < d->buf_num; i++)
    {
      buf = (FAR struct rpmsg_bmp_buf_s *)(pool->buf_addr + i * slot_size);
      rpmsg_bmp_mpmc_enqueue(free_q, &buf, sizeof(buf));
    }

  atomic_set_release(&pool->ready, sig);
}

/****************************************************************************
 * Name: rpmsg_bmp_pool_addr
 *
 * Description:
 *   Address of the pool of channel devid on cfgs[cfgid].  Pools are carved
 *   back to back from base in table order, so every core computes the
 *   same address without a shared index.  The total size was checked by
 *   rpmsg_bmp_validate().
 *
 ****************************************************************************/

static FAR struct rpmsg_bmp_pool_s *
rpmsg_bmp_pool_addr(FAR void *base,
                    FAR const struct rpmsg_bmp_config_s *cfgs, int cfgid,
                    int devid)
{
  FAR char *mem = base;
  int i;
  int j;

  for (i = 0; i < cfgid; i++)
    {
      for (j = 0; j < cfgs[i].ndev; j++)
        {
          mem += RPMSG_BMP_POOL_SIZE(&cfgs[i].devs[j]);
        }
    }

  for (j = 0; j < devid; j++)
    {
      mem += RPMSG_BMP_POOL_SIZE(&cfgs[cfgid].devs[j]);
    }

  return (FAR struct rpmsg_bmp_pool_s *)mem;
}

/****************************************************************************
 * Name: rpmsg_bmp_link_init
 *
 * Description:
 *   Initialize the link of channel dev towards pcfg.
 *
 ****************************************************************************/

static int
rpmsg_bmp_link_init(FAR struct rpmsg_bmp_link_s *priv,
                    FAR struct rpmsg_bmp_dev_s *dev,
                    FAR const struct rpmsg_bmp_config_s *lcfg,
                    FAR const struct rpmsg_bmp_config_s *pcfg)
{
  FAR const char *name = dev->cfg->name;
  int ret;

  priv->dev   = dev;
  priv->rcpu  = pcfg->cpu;
  priv->rirq  = pcfg->irqs[lcfg->cpu];

  nxsem_init(&priv->wait, 0, 0);

  /* Before the irq is enabled: the handler takes rdev.lock */

  rpmsg_bmp_rdev_init(&priv->rdev);

  if (rpmsg_bmp_is_base(name))
    {
      strlcpy(priv->rpmsg.cpuname, pcfg->cpuname, RPMSG_NAME_SIZE);
      strlcpy(priv->rpmsg.local_cpuname, lcfg->cpuname, RPMSG_NAME_SIZE);
    }
  else
    {
      snprintf(priv->rpmsg.cpuname, RPMSG_NAME_SIZE, "%s_%s",
               pcfg->cpuname, name);
      snprintf(priv->rpmsg.local_cpuname, RPMSG_NAME_SIZE, "%s_%s",
               lcfg->cpuname, name);
    }

  ret = rpmsg_init_wqueues(&priv->rpmsg, dev->cfg->priority ?
                           dev->cfg->priority :
                           CONFIG_RPMSG_WQUEUE_PRIORITY);
  if (ret < 0)
    {
      rpmsgerr("rpmsg_init_wqueues cpu%d->cpu%d: %d\n",
               lcfg->cpu, priv->rcpu, ret);
      metal_mutex_deinit(&priv->rdev.lock);
      nxsem_destroy(&priv->wait);
    }

  return ret;
}

/****************************************************************************
 * Name: rpmsg_bmp_link_deinit
 ****************************************************************************/

static inline_function void
rpmsg_bmp_link_deinit(FAR struct rpmsg_bmp_link_s *priv)
{
  metal_mutex_deinit(&priv->rdev.lock);
  rpmsg_deinit_wqueues(&priv->rpmsg);
  nxsem_destroy(&priv->wait);
}

/****************************************************************************
 * Name: rpmsg_bmp_dev_deinit
 ****************************************************************************/

static inline_function void
rpmsg_bmp_dev_deinit(FAR struct rpmsg_bmp_dev_s *dev)
{
  int cpu;

  for (cpu = 0; cpu < dev->bmp->ncpu; cpu++)
    {
      if (dev->links[cpu] != NULL)
        {
          rpmsg_bmp_link_deinit(dev->links[cpu]);
          kmm_free(dev->links[cpu]);
        }
    }

  kmm_free(dev);
}

/****************************************************************************
 * Name: rpmsg_bmp_dev_init
 *
 * Description:
 *   Create channel devid of cfgs[cfgid] into bmp->devs[devid]: record the
 *   channel's pool on every CPU declaring the same name, initialize this
 *   CPU's own, and create a link towards each of the others.  The pools
 *   table follows links[] in the same allocation.
 *
 * Returned Value:
 *   0 on success; a negated errno value on failure
 *
 ****************************************************************************/

static int
rpmsg_bmp_dev_init(FAR struct rpmsg_bmp_s *bmp, FAR void *base,
                   FAR const struct rpmsg_bmp_config_s *cfgs, int ncfg,
                   int cfgid, int devid, int sig)
{
  FAR const struct rpmsg_bmp_config_s *cfg = &cfgs[cfgid];
  FAR const char *name = cfg->devs[devid].name;
  FAR struct rpmsg_bmp_pool_s *pool;
  FAR struct rpmsg_bmp_link_s *priv;
  FAR struct rpmsg_bmp_dev_s *dev;
  int rdevid;
  int ret;
  int i;

  dev = kmm_zalloc(sizeof(*dev) +
                   bmp->ncpu * (sizeof(*dev->links) + sizeof(*dev->pools)));
  if (dev == NULL)
    {
      return -ENOMEM;
    }

  dev->bmp   = bmp;
  dev->cfg   = &cfg->devs[devid];
  dev->pools = (FAR struct rpmsg_bmp_pool_s **)&dev->links[bmp->ncpu];

  for (i = 0; i < ncfg; i++)
    {
      rdevid = rpmsg_bmp_find_dev(&cfgs[i], name);
      if (rdevid < 0)
        {
          continue;
        }

      pool = rpmsg_bmp_pool_addr(base, cfgs, i, rdevid);
      dev->pools[cfgs[i].cpu] = pool;
      if (i == cfgid)
        {
          rpmsg_bmp_pool_init(pool, dev->cfg, sig);
          continue;
        }

      priv = kmm_zalloc(sizeof(*priv));
      if (priv == NULL)
        {
          ret = -ENOMEM;
          goto err;
        }

      ret = rpmsg_bmp_link_init(priv, dev, cfg, &cfgs[i]);
      if (ret < 0)
        {
          kmm_free(priv);
          goto err;
        }

      dev->links[cfgs[i].cpu] = priv;
    }

  bmp->devs[devid] = dev;
  return OK;

err:
  rpmsg_bmp_dev_deinit(dev);
  return ret;
}

/****************************************************************************
 * Name: rpmsg_bmp_get_peers
 *
 * Description:
 *   CPUs this CPU links with on any channel.
 *
 ****************************************************************************/

static cpu_set_t rpmsg_bmp_get_peers(FAR struct rpmsg_bmp_s *bmp)
{
  cpu_set_t peers = 0;
  int devid;
  int cpu;

  for (devid = 0; devid < bmp->ndev; devid++)
    {
      for (cpu = 0; cpu < bmp->ncpu; cpu++)
        {
          if (bmp->devs[devid]->links[cpu] != NULL)
            {
              peers |= RPMSG_BMP_CPUBIT(cpu);
            }
        }
    }

  return peers;
}

#ifdef CONFIG_RPMSG_BMP_RESET_IPC
/****************************************************************************
 * Name: rpmsg_bmp_ipc_notify / rpmsg_bmp_ipc_register_callback
 *
 * Description:
 *   reset_ipc transport ops.
 *
 ****************************************************************************/

static void rpmsg_bmp_ipc_notify(FAR struct reset_ipc_s *ipc)
{
  FAR struct rpmsg_bmp_rx_s *rx =
    container_of(ipc, struct rpmsg_bmp_rx_s, ipc);

  up_trigger_irq(rx->rirq, RPMSG_BMP_CPUBIT(rx->cpu));
}

static void
rpmsg_bmp_ipc_register_callback(FAR struct reset_ipc_s *ipc,
                                reset_ipc_callback_t callback)
{
  FAR struct rpmsg_bmp_rx_s *rx =
    container_of(ipc, struct rpmsg_bmp_rx_s, ipc);

  rx->ipc_cb = callback;
}

static const struct reset_ipc_ops_s g_rpmsg_bmp_ipc_ops =
{
  .notify            = rpmsg_bmp_ipc_notify,
  .register_callback = rpmsg_bmp_ipc_register_callback,
};

/****************************************************************************
 * Name: rpmsg_bmp_ipc_unregister
 ****************************************************************************/

static void rpmsg_bmp_ipc_unregister(FAR struct rpmsg_bmp_s *bmp)
{
  int cpu;

  /* A channel that never registered is left alone by reset_ipc */

  for (cpu = 0; cpu < bmp->ncpu; cpu++)
    {
      reset_ipc_unregister(&bmp->rx[cpu].ipc);
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_ipc_register
 *
 * Description:
 *   Register one reset_ipc channel per peer core, so a panic or reboot on
 *   this core brings its peers down too.  Must run before the RX irqs are
 *   attached.  The status pair sits in the table after the last pool, at
 *   the same address on both cores.
 *
 ****************************************************************************/

static int
rpmsg_bmp_ipc_register(FAR struct rpmsg_bmp_s *bmp, FAR void *base,
                       FAR const struct rpmsg_bmp_config_s *cfgs, int ncfg)
{
  FAR const struct rpmsg_bmp_config_s *pcfg;
  FAR struct rpmsg_bmp_rx_s *rx;
  cpu_set_t peers = rpmsg_bmp_get_peers(bmp);
  FAR uint32_t *status;
  int ret;
  int cpu;

  /* The end of the last pool: pool_addr() of the entry after the table */

  status = (FAR uint32_t *)rpmsg_bmp_pool_addr(base, cfgs, ncfg, 0);

  for (cpu = 0; cpu < bmp->ncpu; cpu++)
    {
      if ((peers & RPMSG_BMP_CPUBIT(cpu)) == 0)
        {
          continue;
        }

      pcfg     = &cfgs[rpmsg_bmp_get_cfgid(cfgs, ncfg, cpu)];
      rx       = &bmp->rx[cpu];
      rx->cpu  = cpu;
      rx->rirq = pcfg->irqs[bmp->cpu];

      ret = reset_ipc_register(&rx->ipc, &g_rpmsg_bmp_ipc_ops,
                               pcfg->cpuname,
                               (uintptr_t)&status[2 *
                               (MIN(bmp->cpu, cpu) * bmp->ncpu +
                                MAX(bmp->cpu, cpu))],
                               bmp->cpu < cpu);
      if (ret < 0)
        {
          rpmsgerr("reset_ipc_register cpu%d failed: %d\n", cpu, ret);
          rpmsg_bmp_ipc_unregister(bmp);
          return ret;
        }
    }

  return OK;
}
#else
#  define rpmsg_bmp_ipc_register(bmp, base, cfgs, ncfg) OK
#  define rpmsg_bmp_ipc_unregister(bmp)
#endif

/****************************************************************************
 * Name: rpmsg_bmp_detach_irqs
 ****************************************************************************/

static void rpmsg_bmp_detach_irqs(FAR struct rpmsg_bmp_s *bmp)
{
  int cpu;

  for (cpu = 0; cpu < bmp->ncpu; cpu++)
    {
      if (bmp->rx[cpu].bmp != NULL)
        {
          irqchain_detach(bmp->rx[cpu].irq, rpmsg_bmp_interrupt,
                          &bmp->rx[cpu]);
          bmp->rx[cpu].bmp = NULL;
        }
    }
}

/****************************************************************************
 * Name: rpmsg_bmp_attach_irqs
 *
 * Description:
 *   Attach one RX handler per peer this CPU links with, its argument
 *   naming the peer.  Peers sharing an irq number need IRQCHAIN.
 *
 ****************************************************************************/

static int rpmsg_bmp_attach_irqs(FAR struct rpmsg_bmp_s *bmp,
                                 FAR const int *irqs)
{
  cpu_set_t peers = rpmsg_bmp_get_peers(bmp);
  int ret;
  int cpu;

  for (cpu = 0; cpu < bmp->ncpu; cpu++)
    {
      if ((peers & RPMSG_BMP_CPUBIT(cpu)) == 0)
        {
          continue;
        }

      bmp->rx[cpu].irq = irqs[cpu];
      bmp->rx[cpu].cpu = cpu;

      ret = irq_attach(irqs[cpu], rpmsg_bmp_interrupt, &bmp->rx[cpu]);
      if (ret < 0)
        {
          rpmsgerr("irq_attach %d failed: %d\n", irqs[cpu], ret);
          rpmsg_bmp_detach_irqs(bmp);
          return ret;
        }

      bmp->rx[cpu].bmp = bmp;
      up_enable_irq(irqs[cpu]);
    }

  return OK;
}

/****************************************************************************
 * Name: rpmsg_bmp_start_links
 *
 * Description:
 *   Queue every link's handshake.  Must run after the RX irqs are enabled.
 *
 ****************************************************************************/

static inline_function void
rpmsg_bmp_start_links(FAR struct rpmsg_bmp_s *bmp)
{
  FAR struct rpmsg_bmp_link_s *priv;
  FAR struct rpmsg_bmp_dev_s *dev;
  int devid;
  int i;

  for (devid = 0; devid < bmp->ndev; devid++)
    {
      dev = bmp->devs[devid];

      for (i = 0; i < bmp->ncpu; i++)
        {
          priv = dev->links[i];
          if (priv != NULL &&
              rpmsg_queue_work(&priv->rpmsg, RPMSG_PRIO_DEFAULT,
                               &priv->startwork, rpmsg_bmp_start_worker,
                               priv) < 0)
            {
              rpmsgerr("cpu%d->cpu%d: link start not queued\n",
                       bmp->cpu, priv->rcpu);
            }
        }
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rpmsg_bmp_initialize
 ****************************************************************************/

FAR struct rpmsg_bmp_s *
rpmsg_bmp_initialize(FAR void *base, size_t len,
                     FAR const struct rpmsg_bmp_config_s *cfgs, int ncfg,
                     uint8_t cpu, FAR size_t *avail)
{
  FAR const struct rpmsg_bmp_config_s *cfg;
  FAR struct rpmsg_bmp_s *bmp;
  ssize_t size;
  int cfgid;
  int devid;
  int ncpu;
  int sig;
  int ret;

  size = rpmsg_bmp_validate(base, len, cfgs, ncfg);
  if (size < 0)
    {
      return NULL;
    }

  cfgid = rpmsg_bmp_get_cfgid(cfgs, ncfg, cpu);
  if (cfgid < 0)
    {
      rpmsgerr("no config entry for cpu%d\n", cpu);
      return NULL;
    }

  cfg  = &cfgs[cfgid];
  ncpu = rpmsg_bmp_get_ncpu(cfgs, ncfg);
  sig  = rpmsg_bmp_get_sig(cfgs, ncfg);
  bmp  = kmm_zalloc(sizeof(*bmp) + cfg->ndev * sizeof(bmp->devs[0]) +
                    ncpu * sizeof(*bmp->rx));
  if (bmp == NULL)
    {
      return NULL;
    }

  bmp->cpu    = cpu;
  bmp->ndev   = cfg->ndev;
  bmp->ncpu   = ncpu;
  bmp->rx     = (FAR struct rpmsg_bmp_rx_s *)&bmp->devs[cfg->ndev];

  for (devid = 0; devid < bmp->ndev; devid++)
    {
      ret = rpmsg_bmp_dev_init(bmp, base, cfgs, ncfg, cfgid, devid, sig);
      if (ret < 0)
        {
          rpmsgerr("dev_init cpu%d channel %d failed: %d\n", cpu, devid,
                   ret);
          goto err;
        }
    }

  ret = rpmsg_bmp_ipc_register(bmp, base, cfgs, ncfg);
  if (ret < 0)
    {
      goto err;
    }

  ret = rpmsg_bmp_attach_irqs(bmp, cfg->irqs);
  if (ret < 0)
    {
      rpmsg_bmp_ipc_unregister(bmp);
      goto err;
    }

  rpmsg_bmp_start_links(bmp);

  if (avail != NULL)
    {
      *avail = len - size;
    }

  return bmp;

err:
  for (devid = 0; devid < bmp->ndev && bmp->devs[devid] != NULL; devid++)
    {
      rpmsg_bmp_dev_deinit(bmp->devs[devid]);
    }

  kmm_free(bmp);
  return NULL;
}

/****************************************************************************
 * Name: rpmsg_bmp_uninitialize
 ****************************************************************************/

void rpmsg_bmp_uninitialize(FAR struct rpmsg_bmp_s *bmp)
{
  FAR struct rpmsg_bmp_dev_s *dev;
  FAR struct rpmsg_bmp_link_s *priv;
  char name[64];
  int devid;
  int i;

  if (bmp == NULL)
    {
      return;
    }

  rpmsg_bmp_detach_irqs(bmp);
  rpmsg_bmp_ipc_unregister(bmp);

  for (devid = 0; devid < bmp->ndev; devid++)
    {
      dev = bmp->devs[devid];

      /* A clear ready makes the start workers still waiting on this
       * channel's pool return, so cancelling them below cannot block.
       */

      atomic_set_release(&RPMSG_BMP_POOL(dev)->ready, 0);

      /* Any link's start worker drains the whole pool, queueing RX works
       * on every link, so stop them all before cancelling those.
       */

      for (i = 0; i < bmp->ncpu; i++)
        {
          priv = dev->links[i];
          if (priv != NULL)
            {
              rpmsg_cancel_work(&priv->rpmsg, RPMSG_PRIO_DEFAULT,
                                &priv->startwork);
            }
        }

      for (i = 0; i < bmp->ncpu; i++)
        {
          priv = dev->links[i];
          if (priv == NULL)
            {
              continue;
            }

          /* Withdraw readiness so the peer stops.  The irq is already
           * detached, so drain cannot run on a link about to be freed.
           * The bit is set only once rpmsg_register() succeeded: without
           * it there is no device to destroy nor name to unregister.
           */

          if ((atomic_and(&RPMSG_BMP_POOL(dev)->peers,
                          ~RPMSG_BMP_RBIT(priv)) &
               RPMSG_BMP_RBIT(priv)) != 0)
            {
              rpmsg_cancel_rx_works(&priv->rpmsg,
                                    RPMSG_BMP_POOL(dev)->buf_num);
              rpmsg_device_destroy(&priv->rpmsg);

              snprintf(name, sizeof(name), "/dev/rpmsg/%s",
                       priv->rpmsg.cpuname);
              rpmsg_unregister(name, &priv->rpmsg);
            }
        }

      rpmsg_bmp_dev_deinit(dev);
    }

  kmm_free(bmp);
}
