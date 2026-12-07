/****************************************************************************
 * drivers/vhost/vhost-rtc.c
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

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/endian.h>
#include <sys/param.h>
#include <time.h>

#include <nuttx/atomic.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/percpu.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/rtc.h>
#include <nuttx/vhost/vhost.h>
#include <nuttx/virtio/virtio-rtc.h>
#include <nuttx/wqueue.h>

#include "vhost-rtc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The only clock this device offers.  UTC_SMEARED because that is what a
 * NuttX RTC without a leap second model is, and because Linux only creates
 * /dev/rtc for a smeared UTC clock.
 */

#define VHOST_RTC_CLOCK_ID    0
#define VHOST_RTC_NUM_CLOCKS  1

/* rtc_time only carries tm_nsec when the lower half can fill it */

#if defined(CONFIG_RTC_HIRES) || defined(CONFIG_ARCH_HAVE_RTC_SUBSECONDS)
#  define VHOST_RTC_HAVE_NSEC
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One peer core with a VIRTIO_ID_CLOCK device in the driver role.  The
 * local RTC is reached through its character device, the same way the I2C
 * and SPI backends reach their buses, and the alarm is a work of the
 * instance rather than the RTC's own, so there is no state shared between
 * peers.
 */

struct vhost_rtc_priv_s
{
  FAR struct vhost_device  *hdev;
  struct file               rtc;      /* Local RTC named in the config */
  struct work_s             work;     /* requestq service */

#ifdef CONFIG_RTC_ALARM
  spinlock_t                lock;     /* alarmq */
  bool                      alarm;    /* F_ALARM, so alarmq exists too */

  /* A notification that found no buffer, resent from the alarmq callback.
   * The specification gives the device only NOTIF_ALARM, so one owed
   * notification is all there can ever be.
   */

  atomic_t                  pending;
  struct work_s             alarmwork;  /* Queued while the alarm is armed */
  int64_t                   alarmtime;  /* As the peer last set it */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int vhost_rtc_probe(FAR struct vhost_device *hdev);
static void vhost_rtc_remove(FAR struct vhost_device *hdev);
static void vhost_rtc_dump(FAR struct vhost_device *hdev);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static DEFINE_PER_CPU_BMP(struct vhost_driver, g_vhost_rtc_driver) =
{
  VIRTIO_ID_CLOCK,  /* Device id, the name the specification uses */
  vhost_rtc_probe,  /* Probe */
  vhost_rtc_remove, /* Remove */
  vhost_rtc_dump,   /* Dump */
};
#define g_vhost_rtc_driver this_cpu_var_bmp(g_vhost_rtc_driver)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vhost_rtc_time2ns
 ****************************************************************************/

static int64_t vhost_rtc_time2ns(FAR const struct rtc_time *rtctime)
{
  int64_t ns = timegm((FAR struct tm *)rtctime) * NSEC_PER_SEC;

#ifdef VHOST_RTC_HAVE_NSEC
  ns += rtctime->tm_nsec;
#endif
  return ns;
}

/****************************************************************************
 * Name: vhost_rtc_read_time
 *
 * Description:
 *   Read the local RTC in the nanoseconds the wire uses.
 *
 ****************************************************************************/

static int vhost_rtc_read_time(FAR struct vhost_rtc_priv_s *priv,
                               FAR int64_t *ns)
{
  struct rtc_time rtctime;
  int ret;

  /* Not every lower half fills tm_nsec */

  memset(&rtctime, 0, sizeof(rtctime));
  ret = file_ioctl(&priv->rtc, RTC_RD_TIME, &rtctime);
  if (ret >= 0)
    {
      *ns = vhost_rtc_time2ns(&rtctime);
    }

  return ret;
}

#ifdef CONFIG_RTC_ALARM

/****************************************************************************
 * Name: vhost_rtc_send
 *
 * Description:
 *   Put one notification into a buffer the driver pre-posted on alarmq.  A
 *   device may not produce into an available ring, so without a posted
 *   buffer there is nothing to send on.  Any context.
 *
 * Returned Value:
 *   Zero on success, -ENOSPC when the driver offered no usable buffer.
 *
 ****************************************************************************/

static int vhost_rtc_send(FAR struct vhost_rtc_priv_s *priv,
                          FAR const void *msg, uint32_t len)
{
  FAR struct virtqueue *vq;
  irqstate_t flags;
  FAR void *buf;
  uint32_t buflen;
  uint16_t head;
  int ret = -ENOSPC;

  if (!priv->alarm)
    {
      return -ENOTSUP;
    }

  vq = priv->hdev->vrings_info[VIRTIO_RTC_VQ_ALARM].vq;

  /* The alarm work and the alarmq callback both send, from different
   * contexts, and a virtqueue does no locking of its own.
   */

  flags = spin_lock_irqsave(&priv->lock);

  buf = virtqueue_get_first_avail_buffer(vq, &head, &buflen);
  if (buf != NULL && buflen >= len)
    {
      memcpy(buf, msg, len);
      ret = OK;
    }

  if (buf != NULL)
    {
      /* Hand the buffer back either way rather than leaving the driver
       * short.  One too small carries nothing, so it is consumed empty.
       */

      virtqueue_add_consumed_buffer(vq, head, ret == OK ? len : 0);
      virtqueue_kick(vq);
    }

  spin_unlock_irqrestore(&priv->lock, flags);
  return ret;
}

/****************************************************************************
 * Name: vhost_rtc_alarm_delay
 ****************************************************************************/

static clock_t vhost_rtc_alarm_delay(FAR struct vhost_rtc_priv_s *priv,
                                     int64_t now)
{
  if (priv->alarmtime > now)
    {
      /* Unsigned, as the difference of two int64_t may not fit one */

      uint64_t left = priv->alarmtime;

      left -= now;
      return MIN(NSEC2TICK(left), WDOG_MAX_DELAY);
    }

  return 0;
}

/****************************************************************************
 * Name: vhost_rtc_alarm_work
 *
 * Description:
 *   The alarm work came due.  The tick count drifts from the RTC and a long
 *   delay was capped, so the alarm only expires once the RTC has reached
 *   the alarm time; with the RTC unreadable the delay is all there is.
 *
 ****************************************************************************/

static void vhost_rtc_alarm_work(FAR void *arg)
{
  FAR struct vhost_rtc_priv_s *priv = arg;
  struct virtio_rtc_notif_alarm_s notif;
  int64_t now;

  if (vhost_rtc_read_time(priv, &now) >= 0 && now < priv->alarmtime)
    {
      work_queue(LPWORK, &priv->alarmwork, vhost_rtc_alarm_work, priv,
                 vhost_rtc_alarm_delay(priv, now));
      return;
    }

  memset(&notif, 0, sizeof(notif));
  notif.head.msg_type = htole16(VIRTIO_RTC_NOTIF_ALARM);
  notif.clock_id      = htole16(VHOST_RTC_CLOCK_ID);

  if (vhost_rtc_send(priv, &notif, sizeof(notif)) < 0)
    {
      atomic_set(&priv->pending, true);
    }
}

/****************************************************************************
 * Name: vhost_rtc_queue_alarm
 *
 * Description:
 *   Queue the alarm work for when alarmtime comes due.  A work queue delay
 *   is capped at WDOG_MAX_DELAY ticks, the longest one work_queue()
 *   accepts, so a later alarm is queued for the cap and armed again from
 *   there.
 *
 ****************************************************************************/

static int vhost_rtc_queue_alarm(FAR struct vhost_rtc_priv_s *priv,
                                 int64_t now)
{
  return work_queue(LPWORK, &priv->alarmwork, vhost_rtc_alarm_work, priv,
                    vhost_rtc_alarm_delay(priv, now));
}

/****************************************************************************
 * Name: vhost_rtc_set_alarm
 *
 * Description:
 *   Apply a peer's alarm state.  The alarm is a delayed work of this
 *   instance, not the local RTC's alarm: the RTC upper half reports expiry
 *   only as a signal event, a user space facility, and SIGEV_THREAD runs
 *   on the user work queue in a protected build and does not exist in a
 *   kernel one.  A work of its own also gives each peer a separate alarm,
 *   and one that remove can cancel synchronously.
 *
 ****************************************************************************/

static int vhost_rtc_set_alarm(FAR struct vhost_rtc_priv_s *priv,
                               bool enable, int64_t when)
{
  int64_t now = 0;
  int ret;

  /* Read before changing anything, so a failure leaves the alarm as is */

  if (enable)
    {
      ret = vhost_rtc_read_time(priv, &now);
      if (ret < 0)
        {
          return ret;
        }
    }

  /* The alarm work reads alarmtime, so it has to be gone first */

  work_cancel_sync(LPWORK, &priv->alarmwork);
  priv->alarmtime = when;

  return enable ? vhost_rtc_queue_alarm(priv, now) : OK;
}
#endif /* CONFIG_RTC_ALARM */

/****************************************************************************
 * Name: vhost_rtc_handle
 *
 * Description:
 *   Handle one request and fill in its response.  Everything the peer
 *   sends is validated rather than asserted: it may be a Linux guest or any
 *   other implementation of the specification.
 *
 * Input Parameters:
 *   priv    - The device the request came from
 *   req     - Device readable segment
 *   reqlen  - Its length
 *   resp    - Device writable segment
 *   resplen - Its length
 *
 * Returned Value:
 *   Bytes written into resp, zero when not even a status byte fits.
 *
 ****************************************************************************/

static uint32_t vhost_rtc_handle(FAR struct vhost_rtc_priv_s *priv,
                                 FAR const void *req, uint32_t reqlen,
                                 FAR void *resp, uint32_t resplen)
{
  FAR const struct virtio_rtc_req_head_s *head = req;
  FAR struct virtio_rtc_resp_head_s *rhead = resp;
  uint32_t len = sizeof(*rhead);
  uint16_t msg_type;

  if (resp == NULL || resplen < sizeof(*rhead))
    {
      return 0;
    }

  memset(resp, 0, resplen);

  if (req == NULL || reqlen < sizeof(*head))
    {
      rhead->status = VIRTIO_RTC_S_EINVAL;
      return len;
    }

  rhead->status = VIRTIO_RTC_S_OK;
  msg_type = le16toh(head->msg_type);

  switch (msg_type)
    {
      case VIRTIO_RTC_REQ_CFG:
        {
          FAR struct virtio_rtc_resp_cfg_s *r = resp;

          if (resplen < sizeof(*r))
            {
              rhead->status = VIRTIO_RTC_S_EINVAL;
              break;
            }

          r->num_clocks = htole16(VHOST_RTC_NUM_CLOCKS);
          len = sizeof(*r);
        }
        break;

      case VIRTIO_RTC_REQ_CLOCK_CAP:
        {
          FAR const struct virtio_rtc_req_clock_s *q = req;
          FAR struct virtio_rtc_resp_clock_cap_s *r = resp;

          if (reqlen < sizeof(*q) || resplen < sizeof(*r))
            {
              rhead->status = VIRTIO_RTC_S_EINVAL;
              break;
            }

          if (le16toh(q->clock_id) != VHOST_RTC_CLOCK_ID)
            {
              rhead->status = VIRTIO_RTC_S_ENODEV;
              break;
            }

          r->type = VIRTIO_RTC_CLOCK_UTC_SMEARED;
          r->leap_second_smearing = VIRTIO_RTC_SMEAR_UNSPECIFIED;
#ifdef CONFIG_RTC_ALARM
          /* The local RTC is behind a character device, which reports no
           * alarm capability of its own, so F_ALARM in the resource table
           * is the board's statement that the RTC can do alarms.
           */

          if (priv->alarm)
            {
              r->flags |= VIRTIO_RTC_FLAG_ALARM_CAP;
            }
#endif

          len = sizeof(*r);
        }
        break;

      case VIRTIO_RTC_REQ_CROSS_CAP:
        {
          FAR const struct virtio_rtc_req_cross_s *q = req;
          FAR struct virtio_rtc_resp_cross_cap_s *r = resp;

          if (reqlen < sizeof(*q) || resplen < sizeof(*r))
            {
              rhead->status = VIRTIO_RTC_S_EINVAL;
              break;
            }

          if (le16toh(q->clock_id) != VHOST_RTC_CLOCK_ID)
            {
              rhead->status = VIRTIO_RTC_S_ENODEV;
              break;
            }

          /* Must answer S_OK with no CROSS_CAP flag rather than an error:
           * an error here makes the Linux driver fail PTP registration and
           * give up on the whole device.
           */

          len = sizeof(*r);
        }
        break;

      case VIRTIO_RTC_REQ_READ:
        {
          FAR const struct virtio_rtc_req_clock_s *q = req;
          FAR struct virtio_rtc_resp_read_s *r = resp;
          int64_t ns;

          if (reqlen < sizeof(*q) || resplen < sizeof(*r))
            {
              rhead->status = VIRTIO_RTC_S_EINVAL;
              break;
            }

          if (le16toh(q->clock_id) != VHOST_RTC_CLOCK_ID)
            {
              rhead->status = VIRTIO_RTC_S_ENODEV;
              break;
            }

          if (vhost_rtc_read_time(priv, &ns) < 0)
            {
              rhead->status = VIRTIO_RTC_S_EIO;
              break;
            }

          r->clock_reading = htole64(ns);
          len = sizeof(*r);
        }
        break;

#ifdef CONFIG_RTC_ALARM
      case VIRTIO_RTC_REQ_READ_ALARM:
        {
          FAR const struct virtio_rtc_req_clock_s *q = req;
          FAR struct virtio_rtc_resp_read_alarm_s *r = resp;

          if (!priv->alarm)
            {
              rhead->status = VIRTIO_RTC_S_EOPNOTSUPP;
              break;
            }

          if (reqlen < sizeof(*q) || resplen < sizeof(*r))
            {
              rhead->status = VIRTIO_RTC_S_EINVAL;
              break;
            }

          if (le16toh(q->clock_id) != VHOST_RTC_CLOCK_ID)
            {
              rhead->status = VIRTIO_RTC_S_ENODEV;
              break;
            }

          /* Armed is the alarm work being queued, so it reads disabled
           * again once the alarm has expired.
           */

          r->alarm_time = htole64(priv->alarmtime);
          r->flags = work_available(&priv->alarmwork) ?
                     0 : VIRTIO_RTC_FLAG_ALARM_ENABLED;
          len = sizeof(*r);
        }
        break;

      case VIRTIO_RTC_REQ_SET_ALARM:
        {
          FAR const struct virtio_rtc_req_set_alarm_s *q = req;

          if (!priv->alarm)
            {
              rhead->status = VIRTIO_RTC_S_EOPNOTSUPP;
              break;
            }

          if (reqlen < sizeof(*q))
            {
              rhead->status = VIRTIO_RTC_S_EINVAL;
              break;
            }

          if (le16toh(q->clock_id) != VHOST_RTC_CLOCK_ID)
            {
              rhead->status = VIRTIO_RTC_S_ENODEV;
              break;
            }

          if (vhost_rtc_set_alarm(priv,
                (q->flags & VIRTIO_RTC_FLAG_ALARM_ENABLED) != 0,
                le64toh(q->alarm_time)) < 0)
            {
              rhead->status = VIRTIO_RTC_S_EIO;
            }
        }
        break;

      case VIRTIO_RTC_REQ_SET_ALARM_ENABLED:
        {
          FAR const struct virtio_rtc_req_set_alarm_enabled_s *q = req;

          if (!priv->alarm)
            {
              rhead->status = VIRTIO_RTC_S_EOPNOTSUPP;
              break;
            }

          if (reqlen < sizeof(*q))
            {
              rhead->status = VIRTIO_RTC_S_EINVAL;
              break;
            }

          if (le16toh(q->clock_id) != VHOST_RTC_CLOCK_ID)
            {
              rhead->status = VIRTIO_RTC_S_ENODEV;
              break;
            }

          /* This request carries no time, so re-arming keeps the last one */

          if (vhost_rtc_set_alarm(priv,
                (q->flags & VIRTIO_RTC_FLAG_ALARM_ENABLED) != 0,
                priv->alarmtime) < 0)
            {
              rhead->status = VIRTIO_RTC_S_EIO;
            }
        }
        break;
#endif /* CONFIG_RTC_ALARM */

      /* Covers READ_CROSS and anything this device does not implement */

      default:
        rhead->status = VIRTIO_RTC_S_EOPNOTSUPP;
        break;
    }

  return len;
}

/****************************************************************************
 * Name: vhost_rtc_resp_writable
 *
 * Description:
 *   Check that the second descriptor of the chain is device writable, so a
 *   response may be written into it.
 *
 ****************************************************************************/

static bool vhost_rtc_resp_writable(FAR struct virtqueue *vq, uint16_t head)
{
  uint16_t next;

  if ((vq->vq_ring.desc[head].flags & VRING_DESC_F_NEXT) == 0)
    {
      return false;
    }

  next = vq->vq_ring.desc[head].next;
  if (next >= vq->vq_nentries)
    {
      return false;
    }

  return (vq->vq_ring.desc[next].flags & VRING_DESC_F_WRITE) != 0;
}

/****************************************************************************
 * Name: vhost_rtc_work
 *
 * Description:
 *   Serve requestq from thread context: the hardware lower half may be an
 *   I2C or SPI RTC, so it can sleep and must not be reached from the
 *   virtqueue callback.
 *
 ****************************************************************************/

static void vhost_rtc_work(FAR void *arg)
{
  FAR struct vhost_rtc_priv_s *priv = arg;
  FAR struct virtqueue *vq =
    priv->hdev->vrings_info[VIRTIO_RTC_VQ_REQUEST].vq;
  struct virtqueue_buf vb[2];
  size_t vbcnt;
  int head;

  /* Only this worker touches requestq, so no locking is needed */

  for (; ; )
    {
      uint32_t resplen = 0;

      head = vhost_get_vq_buffers(vq, vb, nitems(vb), &vbcnt);
      if (head < 0)
        {
          break;
        }

      /* The response segment has to be device writable: without
       * VRING_DESC_F_WRITE it belongs to the driver and writing it would
       * corrupt the peer's memory.  Hand such a chain back untouched.
       */

      if (vbcnt < 2)
        {
          vhosterr("request chain has %zu segments\n", vbcnt);
        }
      else if (!vhost_rtc_resp_writable(vq, head))
        {
          vhosterr("response segment is not device writable\n");
        }
      else
        {
          resplen = vhost_rtc_handle(priv, vb[0].buf, vb[0].len,
                                     vb[1].buf, vb[1].len);
        }

      virtqueue_add_consumed_buffer(vq, head, resplen);
    }

  virtqueue_kick(vq);
}

/****************************************************************************
 * Name: vhost_rtc_reqready
 ****************************************************************************/

static void vhost_rtc_reqready(FAR struct virtqueue *vq)
{
  FAR struct vhost_rtc_priv_s *priv = vq->vq_dev->priv;

  if (work_available(&priv->work))
    {
      work_queue(LPWORK, &priv->work, vhost_rtc_work, priv, 0);
    }
}

#ifdef CONFIG_RTC_ALARM

/****************************************************************************
 * Name: vhost_rtc_alarmq_avail
 *
 * Description:
 *   Fresh alarmq buffers arrived, so a notification that found none can go
 *   out now.
 *
 ****************************************************************************/

static void vhost_rtc_alarmq_avail(FAR struct virtqueue *vq)
{
  FAR struct vhost_rtc_priv_s *priv = vq->vq_dev->priv;

  if (atomic_xchg(&priv->pending, false))
    {
      struct virtio_rtc_notif_alarm_s notif;

      memset(&notif, 0, sizeof(notif));
      notif.head.msg_type = htole16(VIRTIO_RTC_NOTIF_ALARM);
      notif.clock_id      = htole16(VHOST_RTC_CLOCK_ID);

      if (vhost_rtc_send(priv, &notif, sizeof(notif)) < 0)
        {
          atomic_set(&priv->pending, true);
        }
    }
}
#endif /* CONFIG_RTC_ALARM */

/****************************************************************************
 * Name: vhost_rtc_probe
 ****************************************************************************/

static int vhost_rtc_probe(FAR struct vhost_device *hdev)
{
  FAR struct vhost_rtc_priv_s *priv;
  FAR const char *vqnames[VIRTIO_RTC_VQ_NUM];
  vq_callback callback[VIRTIO_RTC_VQ_NUM];
  struct vhost_rtc_config_s cfg;
  unsigned int nvqs = VIRTIO_RTC_VQ_REQUEST + 1;
  int ret;
#ifdef CONFIG_RTC_ALARM
  uint64_t features;
#endif

  priv = kmm_zalloc(sizeof(*priv));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->hdev = hdev;

  /* Open the local RTC device node named in the device config space */

  vhost_read_config(hdev, 0, &cfg, sizeof(cfg));
  cfg.path[sizeof(cfg.path) - 1] = '\0';

  ret = file_open(&priv->rtc, cfg.path, O_RDWR | O_CLOEXEC);
  if (ret < 0)
    {
      vhosterr("Failed to open %s: %d\n", cfg.path, ret);
      kmm_free(priv);
      return ret;
    }

  hdev->priv = priv;

#ifdef CONFIG_RTC_ALARM
  spin_lock_init(&priv->lock);

  /* The device role does not keep vdev->features.  Over rptun this
   * returns dfeatures & gfeatures.
   */

  ret = vhost_get_features(hdev, &features);
  if (ret < 0)
    {
      vhosterr("vhost_get_features failed, ret=%d\n", ret);
      goto err_with_inst;
    }

  /* alarmq exists only with F_ALARM */

  priv->alarm = (features & (1ULL << VIRTIO_RTC_F_ALARM)) != 0;
  if (priv->alarm)
    {
      nvqs = VIRTIO_RTC_VQ_NUM;
      vqnames[VIRTIO_RTC_VQ_ALARM]  = "alarmq";
      callback[VIRTIO_RTC_VQ_ALARM] = vhost_rtc_alarmq_avail;
    }
#endif

  vqnames[VIRTIO_RTC_VQ_REQUEST]  = "requestq";
  callback[VIRTIO_RTC_VQ_REQUEST] = vhost_rtc_reqready;
  ret = vhost_create_virtqueues(hdev, 0, nvqs, vqnames, callback, NULL);
  if (ret < 0)
    {
      vhosterr("vhost_create_virtqueues failed, ret=%d\n", ret);
      goto err_with_inst;
    }

  virtqueue_enable_cb(hdev->vrings_info[VIRTIO_RTC_VQ_REQUEST].vq);
#ifdef CONFIG_RTC_ALARM
  if (priv->alarm)
    {
      virtqueue_enable_cb(hdev->vrings_info[VIRTIO_RTC_VQ_ALARM].vq);
    }
#endif

  /* The driver set DRIVER_OK before this device existed, so its discovery
   * requests may already sit in the ring with no callback to come.  Nothing
   * is pushed from here: the only unsolicited message the specification
   * gives the device is the alarm notification.
   */

  vhost_rtc_work(priv);
  return OK;

err_with_inst:
  hdev->priv = NULL;
  file_close(&priv->rtc);
  kmm_free(priv);
  return ret;
}

/****************************************************************************
 * Name: vhost_rtc_remove
 ****************************************************************************/

static void vhost_rtc_remove(FAR struct vhost_device *hdev)
{
  FAR struct vhost_rtc_priv_s *priv = hdev->priv;

  virtqueue_disable_cb(hdev->vrings_info[VIRTIO_RTC_VQ_REQUEST].vq);

  /* The requestq worker is what arms the alarm, so it goes first: a
   * SET_ALARM still running would queue the alarm work again, and that
   * work lives in the priv freed below.
   */

  work_cancel_sync(LPWORK, &priv->work);

#ifdef CONFIG_RTC_ALARM
  if (priv->alarm)
    {
      work_cancel_sync(LPWORK, &priv->alarmwork);
      virtqueue_disable_cb(hdev->vrings_info[VIRTIO_RTC_VQ_ALARM].vq);
    }
#endif

  vhost_delete_virtqueues(hdev);
  hdev->priv = NULL;
  file_close(&priv->rtc);
  kmm_free(priv);
}

/****************************************************************************
 * Name: vhost_rtc_dump
 ****************************************************************************/

static void vhost_rtc_dump(FAR struct vhost_device *hdev)
{
#ifdef CONFIG_RTC_ALARM
  FAR struct vhost_rtc_priv_s *priv = hdev->priv;

  _emerg("    rtc: alarm=%d pending=%d\n",
         priv->alarm, atomic_read(&priv->pending) != 0);
#else
  _emerg("    rtc: requestq only\n");
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vhost_register_rtc_driver
 ****************************************************************************/

int vhost_register_rtc_driver(void)
{
  return vhost_register_driver(&g_vhost_rtc_driver);
}
