/****************************************************************************
 * drivers/rpmsg/rpmsg_ping.c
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
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/lib/lib.h>
#include <nuttx/signal.h>

#include <debug.h>
#include <inttypes.h>
#include <string.h>
#include <sys/param.h>
#include <time.h>
#include <syslog.h>

#include "rpmsg_ping.h"

/****************************************************************************
 * Pre-processor definitions
 ****************************************************************************/

#define RPMSG_PING_EPT_NAME         "rpmsg-ping"
#define RPMSG_PING_EPT_RT_NAME      "rpmsg-ping-rt"

#define RPMSG_PING_ACK_MASK         0x00000001
#define RPMSG_PING_CHECK_MASK       0x00000002
#define RPMSG_PING_RANDOMLEN_MASK   0x00000004
#define RPMSG_PING_RT_MASK          0x00000008

#define RPMSG_PING_CMD_MASK         0x000000f0
#  define RPMSG_PING_CMD_REQ        0x00000000
#  define RPMSG_PING_CMD_RSP        0x00000020

/****************************************************************************
 * Private Types
 ****************************************************************************/

begin_packed_struct struct rpmsg_ping_msg_s
{
  uint32_t cmd;
  uint32_t len;
  uint64_t cookie;
  uint8_t  data[1];
} end_packed_struct;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int rpmsg_ping_ept_cb(FAR struct rpmsg_endpoint *ept,
                             FAR void *data, size_t len, uint32_t src,
                             FAR void *priv)
{
  FAR struct rpmsg_ping_msg_s *msg = data;
  FAR sem_t *sem = (FAR sem_t *)(uintptr_t)msg->cookie;

  /* Handle the ping response */

  if ((msg->cmd & RPMSG_PING_CMD_MASK) == RPMSG_PING_CMD_RSP)
    {
      nxsem_post(sem);
      return 0;
    }

  /* Handle the ping request */

  if ((msg->cmd & RPMSG_PING_ACK_MASK) == 0)
    {
      return 0;
    }

  if ((msg->cmd & RPMSG_PING_CHECK_MASK) != 0)
    {
      size_t data_len;
      size_t i;

      data_len = msg->len - sizeof(struct rpmsg_ping_msg_s) + 1;
      for (i = 0; i < data_len; i++)
        {
          if (msg->data[i] != msg->data[0])
            {
              syslog(LOG_ERR, "receive data error at %zu of %zu\n",
                     i, data_len);
              break;
            }
        }
    }

  if ((msg->cmd & RPMSG_PING_CMD_MASK) == RPMSG_PING_CMD_REQ)
    {
      msg->len = len;
    }
  else
    {
      msg->len = sizeof(*msg);
    }

  msg->cmd = RPMSG_PING_CMD_RSP;
  rpmsg_send(ept, msg, msg->len);
  return 0;
}

static int rpmsg_ping_once(FAR struct rpmsg_endpoint *ept, int len,
                           int cmd, uint32_t *buf_len, unsigned char i)
{
  FAR struct rpmsg_ping_msg_s *msg;
  int ret;

  if (!is_rpmsg_ept_ready(ept))
    {
      return -ENOTCONN;
    }

  msg = rpmsg_get_tx_payload_buffer(ept, buf_len, true);
  if (!msg)
    {
      return -ENOMEM;
    }

  msg->cmd = cmd;

  if ((msg->cmd & RPMSG_PING_RANDOMLEN_MASK) != 0)
    {
      msg->len = nrand(len);
    }
  else
    {
      msg->len = len;
    }

  msg->len = MAX(msg->len, sizeof(struct rpmsg_ping_msg_s));
  msg->len = MIN(msg->len, *buf_len);

  if ((msg->cmd & RPMSG_PING_CHECK_MASK) != 0)
    {
      memset(msg->data, i, msg->len - sizeof(struct rpmsg_ping_msg_s) + 1);
    }
  else
    {
      memset(msg->data, 0, msg->len - sizeof(struct rpmsg_ping_msg_s) + 1);
    }

  if ((msg->cmd & RPMSG_PING_ACK_MASK) != 0)
    {
      sem_t sem;

      msg->cookie = (uintptr_t)&sem;
      nxsem_init(&sem, 0, 0);

      ret = rpmsg_sendto_nocopy(ept, msg, msg->len, ept->dest_addr);
      if (ret >= 0)
        {
          nxsem_wait_uninterruptible(&sem);
        }

      nxsem_destroy(&sem);
    }
  else
    {
      ret = rpmsg_sendto_nocopy(ept, msg, msg->len, ept->dest_addr);
    }

  if (ret < 0)
    {
      rpmsg_release_tx_buffer(ept, msg);
    }

  return ret;
}

static void rpmsg_ping_logout(FAR const char *s, clock_t value)
{
  struct timespec ts;

  perf_convert(value, &ts);

  _emerg("%s: %jd s, %ld ns\n",
         s, (intmax_t)ts.tv_sec, ts.tv_nsec);
}

static void rpmsg_ping_logout_rate(uint64_t len, clock_t avg)
{
  struct timespec ts;
  size_t ratebits;
  size_t rateint;
  size_t ratedec;

  /* Runs shorter than one tick must not divide by zero */

  perf_convert(MAX(avg, 1), &ts);

  ratebits = len * 8 * 1000000000 / (ts.tv_sec * NSEC_PER_SEC + ts.tv_nsec);
  rateint = ratebits / 1000000;
  ratedec = ratebits - rateint * 1000000;

  _emerg("rate: %zu.%06zu Mbits/sec\n", rateint, ratedec);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int rpmsg_ping(FAR struct rpmsg_ping_dev_s *dev,
               FAR const struct rpmsg_ping_s *ping)
{
  FAR struct rpmsg_endpoint *ept;
  clock_t min = CLOCK_MAX;
  clock_t max = 0;
  uint64_t total = 0;
  struct timespec ts;
  uint32_t buf_len = 0;
  int send_len = 0;
  int seq;
  int i;

  if (!dev || !ping || ping->times <= 0)
    {
      return -EINVAL;
    }

  if ((ping->cmd & RPMSG_PING_RT_MASK) != 0)
    {
      ept = &dev->ept_rt;
    }
  else
    {
      ept = &dev->ept;
    }

  seq = atomic_add(&dev->seq, 1) + 1;
  clock_systime_timespec(&ts);
  _emerg("ping #%d start at %" PRIu64 ".%09ld: %s <-> %s, "
         "times %d, len %d, cmd 0x%x, sleep %d ms\n", seq,
         (uint64_t)ts.tv_sec, ts.tv_nsec,
         rpmsg_get_local_cpuname(ept->rdev), rpmsg_get_cpuname(ept->rdev),
         ping->times, ping->len, ping->cmd, ping->sleep);

  for (i = 0; i < ping->times; i++)
    {
      clock_t tm = perf_gettime();

      send_len = rpmsg_ping_once(ept, ping->len, ping->cmd, &buf_len, i);
      if (send_len < 0)
        {
          goto out;
        }

      tm     = perf_gettime() - tm;
      min    = MIN(min, tm);
      max    = MAX(max, tm);
      total += tm;

      if (ping->sleep > 0)
        {
          nxsched_usleep(ping->sleep * USEC_PER_MSEC);
        }
    }

  _emerg("core info: %s <-> %s\n", rpmsg_get_local_cpuname(ept->rdev),
         rpmsg_get_cpuname(ept->rdev));
  _emerg("ping times: %d\n", ping->times);
  _emerg("buffer_len: %" PRIu32 ", send_len: %d\n",
                    buf_len, send_len);

  rpmsg_ping_logout("avg", total / ping->times);
  rpmsg_ping_logout("min", min);
  rpmsg_ping_logout("max", max);
  rpmsg_ping_logout_rate(send_len, total / ping->times);

out:
  clock_systime_timespec(&ts);
  _emerg("ping #%d end at %" PRIu64 ".%09ld: %d of %d done, "
         "ret %d\n", seq, (uint64_t)ts.tv_sec, ts.tv_nsec, i, ping->times,
         MIN(send_len, 0));
  return MIN(send_len, 0);
}

int rpmsg_ping_init(FAR struct rpmsg_device *rdev,
                    FAR struct rpmsg_ping_dev_s *dev)
{
  int ret;

  atomic_set(&dev->seq, 0);
  ret = rpmsg_create_ept(&dev->ept, rdev, RPMSG_PING_EPT_NAME,
                         RPMSG_ADDR_ANY, RPMSG_ADDR_ANY,
                         rpmsg_ping_ept_cb, NULL);
  if (ret < 0)
    {
      return ret;
    }

  rpmsg_set_priority(&dev->ept_rt, RPMSG_PRIO_RT);
  ret = rpmsg_create_ept(&dev->ept_rt, rdev, RPMSG_PING_EPT_RT_NAME,
                         RPMSG_ADDR_ANY, RPMSG_ADDR_ANY,
                         rpmsg_ping_ept_cb, NULL);
  if (ret < 0)
    {
      rpmsg_destroy_ept(&dev->ept);
    }

  return ret;
}

void rpmsg_ping_deinit(FAR struct rpmsg_ping_dev_s *dev)
{
  rpmsg_destroy_ept(&dev->ept_rt);
  rpmsg_destroy_ept(&dev->ept);
}
