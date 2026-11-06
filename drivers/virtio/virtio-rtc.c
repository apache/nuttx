/****************************************************************************
 * drivers/virtio/virtio-rtc.c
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

#include <debug.h>
#include <errno.h>
#include <inttypes.h>
#include <sys/endian.h>
#include <time.h>

#include <nuttx/clock.h>
#include <nuttx/percpu.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/rtc.h>
#include <nuttx/virtio/virtio.h>
#include <nuttx/virtio/virtio-rtc.h>
#include <nuttx/wqueue.h>

#include "virtio-rtc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define VIRTIO_RTC_ALIGN         16
#define VIRTIO_RTC_SYNC_PERIOD   SEC2TICK(CONFIG_DRIVERS_VIRTIO_RTC_SYNC_PERIOD_S)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Static, because the RTC upper half keeps lower for the lifetime of the
 * system while probe and remove may come and go.
 */

struct virtio_rtc_priv_s
{
  struct rtc_lowerhalf_s       lower;    /* Must stay first */
  sem_t                        ready;    /* Posted while a device is bound */
  FAR struct virtio_device    *vdev;     /* NULL unless probed */
  spinlock_t                   lock;     /* Virtqueues */

  /* Pre-posted for the whole device lifetime, so the device always has
   * somewhere to write a notification.
   */

  FAR uint8_t                 *notifs;   /* One virtio_zalloc_buf() */

  /* Discovery and the periodic re-read never overlap, so they share this */

  struct work_s                work;
  uint16_t                     clock;    /* Settled by pick_clock() */

#ifdef CONFIG_RTC_ALARM
  /* Covered by priv->lock, because the alarmq callback consumes them from
   * interrupt context.  alarmcb is NULL while nothing is armed.
   */

  rtc_alarm_callback_t         alarmcb;
  FAR void                    *alarmarg;
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* RTC lower half operation functions */

static int  virtio_rtc_rdtime(FAR struct rtc_lowerhalf_s *lower,
                              FAR struct rtc_time *rtctime);
#ifdef CONFIG_RTC_ALARM
static int  virtio_rtc_setalarm(FAR struct rtc_lowerhalf_s *lower,
                                FAR const struct lower_setalarm_s *info);
static int  virtio_rtc_cancelalarm(FAR struct rtc_lowerhalf_s *lower,
                                   int alarmid);
static int  virtio_rtc_rdalarm(FAR struct rtc_lowerhalf_s *lower,
                               FAR struct lower_rdalarm_s *info);
#endif

/* Other functions */

static int  virtio_rtc_probe(FAR struct virtio_device *vdev);
static void virtio_rtc_remove(FAR struct virtio_device *vdev);
static void virtio_rtc_dump(FAR struct virtio_device *vdev);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static DEFINE_PER_CPU_BMP(struct virtio_driver, g_virtio_rtc_driver) =
{
  VIRTIO_ID_CLOCK,   /* device id, the name the specification uses */
  virtio_rtc_probe,  /* probe */
  virtio_rtc_remove, /* remove */
  virtio_rtc_dump,   /* dump */
};
#define g_virtio_rtc_driver this_cpu_var_bmp(g_virtio_rtc_driver)

static const struct rtc_ops_s g_virtio_rtc_ops =
{
  virtio_rtc_rdtime,       /* rdtime */
  NULL,                    /* settime */
  NULL,                    /* havesettime */
#ifdef CONFIG_RTC_ALARM
  virtio_rtc_setalarm,     /* setalarm */
  NULL,                    /* setrelative */
  virtio_rtc_cancelalarm,  /* cancelalarm */
  virtio_rtc_rdalarm,      /* rdalarm */
#endif
};

static DEFINE_PER_CPU_BMP(struct virtio_rtc_priv_s, g_virtio_rtc_priv) =
{
  .lower =
    {
      .ops = &g_virtio_rtc_ops
    },
  .ready = SEM_INITIALIZER(0),
  .lock  = SP_UNLOCKED
};
#define g_virtio_rtc_priv this_cpu_var_bmp(g_virtio_rtc_priv)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: virtio_rtc_errno
 ****************************************************************************/

static int virtio_rtc_errno(uint8_t status)
{
  switch (status)
    {
      case VIRTIO_RTC_S_OK:
        return OK;
      case VIRTIO_RTC_S_EOPNOTSUPP:
        return -EOPNOTSUPP;
      case VIRTIO_RTC_S_ENODEV:
        return -ENODEV;
      case VIRTIO_RTC_S_EINVAL:
        return -EINVAL;
      default:
        return -EIO;
    }
}

/****************************************************************************
 * Name: virtio_rtc_ns2time / virtio_rtc_time2ns
 ****************************************************************************/

static inline_function void
virtio_rtc_ns2time(int64_t ns, FAR struct rtc_time *rtctime)
{
  time_t sec = ns / NSEC_PER_SEC;
  int64_t rem = ns - sec * NSEC_PER_SEC;

  gmtime_r(&sec, (FAR struct tm *)rtctime);
  rtctime->tm_nsec = rem;
}

#ifdef CONFIG_RTC_ALARM
static inline_function int64_t
virtio_rtc_time2ns(FAR const struct rtc_time *rtctime)
{
  time_t sec = timegm((FAR struct tm *)rtctime);

  return sec * NSEC_PER_SEC + rtctime->tm_nsec;
}
#endif

/****************************************************************************
 * Name: virtio_rtc_send_recv
 *
 * Description:
 *   Send one request and wait for its response.  Both buffers belong to the
 *   caller, usually its stack, and virtio_map_buf() makes them reachable by
 *   the device: a no-op on MMIO/PCI, a bounce through shared memory on
 *   rptun.  The completion semaphore is the virtqueue cookie.
 *
 *   resp is mapped bidirectional rather than from-device, so that the
 *   poisoned status below survives the bounce: a device that completes the
 *   descriptor without writing would otherwise read as success, since
 *   VIRTIO_RTC_S_OK is zero.
 *
 *   Until discovery starts this blocks on priv->ready, which is why
 *   Kconfig keeps the driver to RTC_EXTERNAL: otherwise clock_initialize()
 *   would end up here from the idle task.  Neither wait has a timeout.
 *
 * Input Parameters:
 *   priv    - The driver state
 *   req     - Request in wire format
 *   reqlen  - Length of req
 *   resp    - Where the device writes the response
 *   resplen - Bytes the device may write, and the size of resp
 *
 * Returned Value:
 *   Zero on success, a negated errno otherwise.
 *
 ****************************************************************************/

static int virtio_rtc_send_recv(FAR struct virtio_rtc_priv_s *priv,
                                FAR void *req, uint32_t reqlen,
                                FAR struct virtio_rtc_resp_head_s *resp,
                                uint32_t resplen)
{
  FAR struct virtqueue *vq;
  struct virtqueue_buf vb[2];
  FAR void *reqmap;
  FAR void *respmap;
  irqstate_t flags;
  sem_t done;
  int ret;

  /* Taken and given straight back: every caller passes once the device is
   * probed, and remove() takes it away again.
   */

  nxsem_wait_uninterruptible(&priv->ready);
  nxsem_post(&priv->ready);

  resp->status = VIRTIO_RTC_S_EIO;

  ret = virtio_map_buf(priv->vdev, req, reqlen,
                       VIRTIO_DMA_TO_DEVICE, &reqmap);
  if (ret < 0)
    {
      return ret;
    }

  ret = virtio_map_buf(priv->vdev, resp, resplen,
                       VIRTIO_DMA_BIDIRECTIONAL, &respmap);
  if (ret < 0)
    {
      goto out_unmap_req;
    }

  nxsem_init(&done, 0, 0);

  vb[0].buf = reqmap;
  vb[0].len = reqlen;
  vb[1].buf = respmap;
  vb[1].len = resplen;

  flags = spin_lock_irqsave(&priv->lock);

  /* remove may have run while the buffers were being mapped, so vq is only
   * looked up here, after priv->vdev has been seen to still be set.
   */

  if (priv->vdev == NULL)
    {
      ret = -ENODEV;
    }
  else
    {
      vq  = priv->vdev->vrings_info[VIRTIO_RTC_VQ_REQUEST].vq;
      ret = virtqueue_add_buffer(vq, vb, 1, 1, &done);
      if (ret >= 0)
        {
          virtqueue_kick(vq);
        }
    }

  spin_unlock_irqrestore(&priv->lock, flags);

  if (ret >= 0)
    {
      nxsem_wait_uninterruptible(&done);
    }

  nxsem_destroy(&done);

  /* On rptun this copies the response back into the caller's buffer, so
   * the status may only be read afterwards.
   */

  virtio_unmap_buf(priv->vdev, resp, resplen,
                   VIRTIO_DMA_BIDIRECTIONAL, respmap);
  if (ret >= 0)
    {
      ret = virtio_rtc_errno(resp->status);
    }

out_unmap_req:
  virtio_unmap_buf(priv->vdev, req, reqlen,
                   VIRTIO_DMA_TO_DEVICE, reqmap);
  return ret;
}

/****************************************************************************
 * Name: virtio_rtc_read
 ****************************************************************************/

static int virtio_rtc_read(FAR struct virtio_rtc_priv_s *priv,
                           FAR int64_t *ns)
{
  struct virtio_rtc_req_clock_s req =
    {
      .head.msg_type = htole16(VIRTIO_RTC_REQ_READ),
      .clock_id      = htole16(priv->clock)
    };

  struct virtio_rtc_resp_read_s resp;
  int ret;

  ret = virtio_rtc_send_recv(priv, &req, sizeof(req), &resp.head,
                             sizeof(resp));
  if (ret >= 0)
    {
      *ns = le64toh(resp.clock_reading);
    }

  return ret;
}

/****************************************************************************
 * Name: virtio_rtc_sync
 *
 * Description:
 *   Read the device clock and adopt it as this core's system time.  The
 *   specification has no time change notification, so this is the only way
 *   to follow the device.
 *
 ****************************************************************************/

static int virtio_rtc_sync(FAR struct virtio_rtc_priv_s *priv)
{
  struct timespec tp;
  int64_t ns;
  int ret;

  ret = virtio_rtc_read(priv, &ns);
  if (ret < 0)
    {
      return ret;
    }

  tp.tv_sec  = ns / NSEC_PER_SEC;
  tp.tv_nsec = ns - tp.tv_sec * NSEC_PER_SEC;
  clock_synchronize(&tp);

  return OK;
}

#if CONFIG_DRIVERS_VIRTIO_RTC_SYNC_PERIOD_S != 0

/****************************************************************************
 * Name: virtio_rtc_sync_work
 *
 * Description:
 *   Periodic re-read, armed only when SYNC_PERIOD_S is non zero.
 *
 ****************************************************************************/

static void virtio_rtc_sync_work(FAR void *arg)
{
  FAR struct virtio_rtc_priv_s *priv = arg;
  int ret;

  /* A run that was already executing when remove() cancelled the work
   * re-queues itself.  It must not reach send_recv(): with no device bound
   * that would park HPWORK on priv->ready.
   */

  if (priv->vdev == NULL)
    {
      return;
    }

  ret = virtio_rtc_sync(priv);
  if (ret < 0)
    {
      vrtwarn("periodic sync failed, ret=%d\n", ret);
    }

  /* From the last expected time, so the read above does not add drift */

  work_queue_next(HPWORK, &priv->work, virtio_rtc_sync_work, priv,
                  VIRTIO_RTC_SYNC_PERIOD);
}

#endif

/****************************************************************************
 * Name: virtio_rtc_requestq_done
 *
 * Description:
 *   Runs in interrupt context, so it only releases the waiters.  The
 *   completion semaphore is the virtqueue cookie.
 *
 ****************************************************************************/

static void virtio_rtc_requestq_done(FAR struct virtqueue *vq)
{
  FAR struct virtio_rtc_priv_s *priv = vq->vq_dev->priv;
  irqstate_t flags;
  FAR sem_t *done;

  /* Held across the whole drain, so the virtqueue helpers below are the
   * nolock variants.
   */

  flags = spin_lock_irqsave(&priv->lock);
  virtqueue_disable_cb(vq);

  do
    {
      while ((done = virtqueue_get_buffer(vq, NULL, NULL)) != NULL)
        {
          /* The waiter unmaps its own buffers once released */

          nxsem_post(done);
        }
    }
  while (virtqueue_enable_cb(vq) != 0);

  spin_unlock_irqrestore(&priv->lock, flags);
}

/****************************************************************************
 * Name: virtio_rtc_pick_clock
 *
 * Description:
 *   Ask the device what it offers and settle on one UTC flavoured clock.
 *   UTC_SMEARED is preferred because it is what a leap second free RTC
 *   really is, then plain UTC, then MAYBE_SMEARED.
 *
 ****************************************************************************/

static int virtio_rtc_pick_clock(FAR struct virtio_rtc_priv_s *priv)
{
  struct virtio_rtc_req_head_s cfgreq =
    {
      .msg_type = htole16(VIRTIO_RTC_REQ_CFG)
    };

  struct virtio_rtc_resp_cfg_s cfgresp;
  int best = -1;
  int bestrank = 0;
  uint16_t nclocks;
  uint16_t i;
  int ret;

  ret = virtio_rtc_send_recv(priv, &cfgreq, sizeof(cfgreq), &cfgresp.head,
                             sizeof(cfgresp));
  if (ret < 0)
    {
      return ret;
    }

  nclocks = le16toh(cfgresp.num_clocks);
  for (i = 0; i < nclocks; i++)
    {
      struct virtio_rtc_req_clock_s req =
        {
          .head.msg_type = htole16(VIRTIO_RTC_REQ_CLOCK_CAP),
          .clock_id      = htole16(i)
        };

      struct virtio_rtc_resp_clock_cap_s resp;
      int rank = 0;

      ret = virtio_rtc_send_recv(priv, &req, sizeof(req), &resp.head,
                                 sizeof(resp));
      if (ret < 0)
        {
          continue;
        }

      switch (resp.type)
        {
          case VIRTIO_RTC_CLOCK_UTC_SMEARED:
            rank = 3;
            break;
          case VIRTIO_RTC_CLOCK_UTC:
            rank = 2;
            break;
          case VIRTIO_RTC_CLOCK_UTC_MAYBE_SMEARED:
            rank = 1;
            break;
          default:
            continue;
        }

      if (rank > bestrank)
        {
          bestrank = rank;
          best = i;
        }
    }

  if (best < 0)
    {
      vrterr("device offers no UTC clock, num_clocks=%" PRIu16 "\n",
             nclocks);
      return -ENODEV;
    }

  priv->clock = best;
  return OK;
}

/****************************************************************************
 * Name: virtio_rtc_discover
 *
 * Description:
 *   Deferred half of probe.  It cannot run inside probe: that holds the
 *   virtio bus lock, and on rptun the device side is only created once it
 *   observes DRIVER_OK.
 *
 ****************************************************************************/

static void virtio_rtc_discover(FAR void *arg)
{
  FAR struct virtio_rtc_priv_s *priv = arg;
  int ret;

  /* Before the first request, which waits on it like any other */

  nxsem_post(&priv->ready);

  ret = virtio_rtc_pick_clock(priv);
  if (ret < 0)
    {
      vrterr("clock discovery failed, ret=%d\n", ret);
      return;
    }

  ret = virtio_rtc_sync(priv);
  if (ret < 0)
    {
      vrterr("initial read failed, ret=%d\n", ret);
    }

  /* Keyed on the Kconfig seconds, SEC2TICK is not a constant expression */

#if CONFIG_DRIVERS_VIRTIO_RTC_SYNC_PERIOD_S != 0
  work_queue(HPWORK, &priv->work, virtio_rtc_sync_work, priv,
             VIRTIO_RTC_SYNC_PERIOD);
#endif

  vrtinfo("rtc ready: clock=%" PRIu16 "\n", priv->clock);
}

/****************************************************************************
 * Name: virtio_rtc_alarm_free
 ****************************************************************************/

static inline_function
void virtio_rtc_alarm_free(FAR struct virtio_rtc_priv_s *priv,
                           FAR struct virtio_device *vdev)
{
  /* vdev is explicit, remove drops priv->vdev before freeing the buffers */

  virtio_free_buf(vdev, priv->notifs);
  priv->notifs = NULL;
}

/****************************************************************************
 * Name: virtio_rtc_alarm_fill
 *
 * Description:
 *   Fill alarmq with notification buffers, so the device always has
 *   somewhere to write.
 *
 ****************************************************************************/

static int virtio_rtc_alarm_fill(FAR struct virtio_rtc_priv_s *priv)
{
  FAR struct virtqueue *vq;
  uint16_t i;

  if (!virtio_has_feature(priv->vdev, VIRTIO_RTC_F_ALARM))
    {
      return OK;
    }

  vq = priv->vdev->vrings_info[VIRTIO_RTC_VQ_ALARM].vq;

  priv->notifs = virtio_zalloc_buf(priv->vdev,
                                   vq->vq_nentries * VIRTIO_RTC_NOTIF_SIZE,
                                   VIRTIO_RTC_ALIGN);
  if (priv->notifs == NULL)
    {
      return -ENOMEM;
    }

  for (i = 0; i < vq->vq_nentries; i++)
    {
      struct virtqueue_buf vb;

      vb.buf = priv->notifs + i * VIRTIO_RTC_NOTIF_SIZE;
      vb.len = VIRTIO_RTC_NOTIF_SIZE;

      /* The buffer is its own cookie, so it comes back whole */

      if (virtqueue_add_buffer(vq, &vb, 0, 1, vb.buf) < 0)
        {
          virtio_rtc_alarm_free(priv, priv->vdev);
          return -ENOSPC;
        }
    }

  virtqueue_kick(vq);
  return OK;
}

/****************************************************************************
 * Name: virtio_rtc_rdtime
 ****************************************************************************/

static int virtio_rtc_rdtime(FAR struct rtc_lowerhalf_s *lower,
                             FAR struct rtc_time *rtctime)
{
  FAR struct virtio_rtc_priv_s *priv =
    (FAR struct virtio_rtc_priv_s *)lower;
  int64_t ns;
  int ret;

  ret = virtio_rtc_read(priv, &ns);
  if (ret >= 0)
    {
      virtio_rtc_ns2time(ns, rtctime);
    }

  return ret;
}

#ifdef CONFIG_RTC_ALARM

/****************************************************************************
 * Name: virtio_rtc_alarmq_ready
 *
 * Description:
 *   Drain alarmq, re-post the buffers and expire the local alarm if the
 *   notification was not superseded.  Interrupt context, which the RTC
 *   alarm callback allows.
 *
 ****************************************************************************/

static void virtio_rtc_alarmq_ready(FAR struct virtqueue *vq)
{
  FAR struct virtio_rtc_priv_s *priv = vq->vq_dev->priv;
  bool kick = false;
  irqstate_t flags;
  FAR void *buf;

  /* Held across the whole drain, so the virtqueue helpers below are the
   * nolock variants.
   */

  flags = spin_lock_irqsave_nopreempt(&priv->lock);
  virtqueue_disable_cb(vq);

  do
    {
      while ((buf = virtqueue_get_buffer(vq, NULL, NULL)) != NULL)
        {
          rtc_alarm_callback_t cb = priv->alarmcb;
          FAR void *arg = priv->alarmarg;
          struct virtqueue_buf vb;

          if (cb != NULL)
            {
              /* Consumed before the callback runs, so a notification that
               * arrives later in this same drain cannot expire it twice.
               */

              priv->alarmcb = NULL;
              cb(arg, 0);
            }

          /* NOTIF_SIZE long again whatever len the device reported */

          vb.buf = buf;
          vb.len = VIRTIO_RTC_NOTIF_SIZE;
          if (virtqueue_add_buffer(vq, &vb, 0, 1, buf) >= 0)
            {
              kick = true;
            }
        }
    }
  while (virtqueue_enable_cb(vq) != 0);

  if (kick)
    {
      virtqueue_kick(vq);
    }

  spin_unlock_irqrestore_nopreempt(&priv->lock, flags);
}

/****************************************************************************
 * Name: virtio_rtc_setalarm
 ****************************************************************************/

static int virtio_rtc_setalarm(FAR struct rtc_lowerhalf_s *lower,
                               FAR const struct lower_setalarm_s *info)
{
  FAR struct virtio_rtc_priv_s *priv =
    (FAR struct virtio_rtc_priv_s *)lower;
  struct virtio_rtc_req_set_alarm_s req =
    {
      .head.msg_type = htole16(VIRTIO_RTC_REQ_SET_ALARM),
      .alarm_time    = htole64(virtio_rtc_time2ns(&info->time)),
      .clock_id      = htole16(priv->clock),
      .flags         = VIRTIO_RTC_FLAG_ALARM_ENABLED
    };

  struct virtio_rtc_resp_head_s resp;
  irqstate_t flags;

  /* Published before the request, so a notification that races it finds
   * the new alarm.
   */

  flags          = spin_lock_irqsave(&priv->lock);
  priv->alarmcb  = info->cb;
  priv->alarmarg = info->priv;
  spin_unlock_irqrestore(&priv->lock, flags);

  return virtio_rtc_send_recv(priv, &req, sizeof(req), &resp, sizeof(resp));
}

/****************************************************************************
 * Name: virtio_rtc_cancelalarm
 ****************************************************************************/

static int virtio_rtc_cancelalarm(FAR struct rtc_lowerhalf_s *lower,
                                  int alarmid)
{
  FAR struct virtio_rtc_priv_s *priv =
    (FAR struct virtio_rtc_priv_s *)lower;

  /* Disarming leaves the alarm time alone, so SET_ALARM_ENABLED is enough */

  struct virtio_rtc_req_set_alarm_enabled_s req =
    {
      .head.msg_type = htole16(VIRTIO_RTC_REQ_SET_ALARM_ENABLED),
      .clock_id      = htole16(priv->clock),
      .flags         = 0
    };

  struct virtio_rtc_resp_head_s resp;

  /* Kconfig pins RTC_NALARMS to 1, so the id is always zero */

  UNUSED(alarmid);

  return virtio_rtc_send_recv(priv, &req, sizeof(req), &resp, sizeof(resp));
}

/****************************************************************************
 * Name: virtio_rtc_rdalarm
 ****************************************************************************/

static int virtio_rtc_rdalarm(FAR struct rtc_lowerhalf_s *lower,
                              FAR struct lower_rdalarm_s *info)
{
  FAR struct virtio_rtc_priv_s *priv =
    (FAR struct virtio_rtc_priv_s *)lower;
  struct virtio_rtc_req_clock_s req =
    {
      .head.msg_type = htole16(VIRTIO_RTC_REQ_READ_ALARM),
      .clock_id      = htole16(priv->clock)
    };

  struct virtio_rtc_resp_read_alarm_s resp;
  int ret;

  ret = virtio_rtc_send_recv(priv, &req, sizeof(req), &resp.head,
                             sizeof(resp));
  if (ret < 0)
    {
      return ret;
    }

  /* The device owns the armed state, so its flags decide */

  if ((resp.flags & VIRTIO_RTC_FLAG_ALARM_ENABLED) == 0)
    {
      return -ENODATA;
    }

  virtio_rtc_ns2time(le64toh(resp.alarm_time), info->time);
  return OK;
}
#endif /* CONFIG_RTC_ALARM */

/****************************************************************************
 * Name: virtio_rtc_probe
 ****************************************************************************/

static int virtio_rtc_probe(FAR struct virtio_device *vdev)
{
  FAR const char *vqnames[VIRTIO_RTC_VQ_NUM] =
  {
    [VIRTIO_RTC_VQ_REQUEST] = "requestq",
#ifdef CONFIG_RTC_ALARM
    [VIRTIO_RTC_VQ_ALARM]   = "alarmq",
#endif
  };

  vq_callback callbacks[VIRTIO_RTC_VQ_NUM] =
  {
    [VIRTIO_RTC_VQ_REQUEST] = virtio_rtc_requestq_done,
#ifdef CONFIG_RTC_ALARM
    [VIRTIO_RTC_VQ_ALARM]   = virtio_rtc_alarmq_ready,
#endif
  };

  FAR struct virtio_rtc_priv_s *priv = &g_virtio_rtc_priv;
  unsigned int nvqs = VIRTIO_RTC_VQ_NUM - 1;
  irqstate_t flags;
  int ret;

  /* One RTC per core, so the first device to turn up wins */

  flags = spin_lock_irqsave(&priv->lock);
  if (priv->vdev != NULL)
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      vrterr("virtio rtc is already probed\n");
      return -EBUSY;
    }

  priv->vdev = vdev;
  spin_unlock_irqrestore(&priv->lock, flags);

  vdev->priv = priv;

  virtio_set_status(vdev, VIRTIO_CONFIG_STATUS_DRIVER);
#ifdef CONFIG_RTC_ALARM
  virtio_negotiate_features(vdev, 1ULL << VIRTIO_RTC_F_ALARM, NULL);
#else
  virtio_negotiate_features(vdev, 0, NULL);
#endif
  virtio_set_status(vdev, VIRTIO_CONFIG_FEATURES_OK);

#ifdef CONFIG_RTC_ALARM

  /* The specification only creates alarmq with F_ALARM */

  if (virtio_has_feature(vdev, VIRTIO_RTC_F_ALARM))
    {
      nvqs = VIRTIO_RTC_VQ_NUM;
    }
#endif

  ret = virtio_create_virtqueues(vdev, 0, nvqs, vqnames, callbacks, NULL);
  if (ret < 0)
    {
      vrterr("virtio_create_virtqueues failed, ret=%d\n", ret);
      goto err_with_priv;
    }

  ret = virtio_rtc_alarm_fill(priv);
  if (ret < 0)
    {
      vrterr("buffer setup failed, ret=%d\n", ret);
      goto err_with_virtqueue;
    }

  virtio_set_status(vdev, VIRTIO_CONFIG_STATUS_DRIVER_OK);
  virtqueue_enable_cb(vdev->vrings_info[VIRTIO_RTC_VQ_REQUEST].vq);
  if (nvqs == VIRTIO_RTC_VQ_NUM)
    {
      virtqueue_enable_cb(vdev->vrings_info[VIRTIO_RTC_VQ_ALARM].vq);
    }

  ret = work_queue(HPWORK, &priv->work, virtio_rtc_discover, priv, 0);
  if (ret >= 0)
    {
      return OK;
    }

  vrterr("work_queue failed, ret=%d\n", ret);

err_with_virtqueue:
  virtio_reset_device(vdev);
  virtio_delete_virtqueues(vdev);
  virtio_rtc_alarm_free(priv, vdev);
err_with_priv:
  vdev->priv = NULL;
  priv->vdev = NULL;
  return ret;
}

/****************************************************************************
 * Name: virtio_rtc_remove
 ****************************************************************************/

static void virtio_rtc_remove(FAR struct virtio_device *vdev)
{
  FAR struct virtio_rtc_priv_s *priv = vdev->priv;
  irqstate_t flags;

  /* Cleared first, under the lock send_recv() checks it in, so a request
   * already past priv->ready fails instead of reaching the virtqueues
   * deleted below, and the periodic re-read stops re-queueing itself.
   */

  flags = spin_lock_irqsave(&priv->lock);
  priv->vdev = NULL;
#ifdef CONFIG_RTC_ALARM
  priv->alarmcb = NULL;
#endif
  spin_unlock_irqrestore(&priv->lock, flags);

  /* Before the reset, so a run still waiting on a response gets it */

  work_cancel_sync(HPWORK, &priv->work);

  virtqueue_disable_cb(vdev->vrings_info[VIRTIO_RTC_VQ_REQUEST].vq);
  if (vdev->vrings_num > VIRTIO_RTC_VQ_ALARM)
    {
      virtqueue_disable_cb(vdev->vrings_info[VIRTIO_RTC_VQ_ALARM].vq);
    }

  virtio_reset_device(vdev);

  /* Only after the reset: requestq_done() still reaches priv->lock through
   * vdev->priv while the work above waits on a response.
   */

  vdev->priv = NULL;

  /* Only after the work is gone: closed earlier, a run that had not yet
   * reached send_recv() would wait here forever and so would the cancel.
   */

  nxsem_reset(&priv->ready, 0);

  virtio_rtc_alarm_free(priv, vdev);
  virtio_delete_virtqueues(vdev);
}

/****************************************************************************
 * Name: virtio_rtc_dump
 ****************************************************************************/

static void virtio_rtc_dump(FAR struct virtio_device *vdev)
{
  FAR struct virtio_rtc_priv_s *priv = vdev->priv;

  _emerg("    rtc: features=0x%" PRIx64 " clock=%" PRIu16 " "
         "syncperiod=%ds\n",
         vdev->features, priv->clock,
         CONFIG_DRIVERS_VIRTIO_RTC_SYNC_PERIOD_S);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: virtio_rtc_initialize
 ****************************************************************************/

FAR struct rtc_lowerhalf_s *virtio_rtc_initialize(void)
{
  return &g_virtio_rtc_priv.lower;
}

/****************************************************************************
 * Name: virtio_register_rtc_driver
 ****************************************************************************/

int virtio_register_rtc_driver(void)
{
  return virtio_register_driver(&g_virtio_rtc_driver);
}
