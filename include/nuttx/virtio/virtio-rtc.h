/****************************************************************************
 * include/nuttx/virtio/virtio-rtc.h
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

#ifndef __INCLUDE_NUTTX_VIRTIO_VIRTIO_RTC_H
#define __INCLUDE_NUTTX_VIRTIO_VIRTIO_RTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>
#include <nuttx/virtio/virtio.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The device id is VIRTIO_ID_CLOCK from openamp, the name the specification
 * gave device 17 while it was still a draft.  Nothing is defined here for
 * it: the value goes on the wire, so it has to stay what openamp says to
 * interoperate with Linux virtio_rtc and vhost-device-rtc.
 */

/* Virtqueues.  alarmq only exists when F_ALARM is negotiated */

#define VIRTIO_RTC_VQ_REQUEST               0
#define VIRTIO_RTC_VQ_ALARM                 1
#define VIRTIO_RTC_VQ_NUM                   2

/* Feature bits.  The specification defines exactly one */

#define VIRTIO_RTC_F_ALARM                  0

/* Message types */

#define VIRTIO_RTC_REQ_READ                 0x0001
#define VIRTIO_RTC_REQ_READ_CROSS           0x0002
#define VIRTIO_RTC_REQ_CFG                  0x1000
#define VIRTIO_RTC_REQ_CLOCK_CAP            0x1001
#define VIRTIO_RTC_REQ_CROSS_CAP            0x1002
#define VIRTIO_RTC_REQ_READ_ALARM           0x1003
#define VIRTIO_RTC_REQ_SET_ALARM            0x1004
#define VIRTIO_RTC_REQ_SET_ALARM_ENABLED    0x1005
#define VIRTIO_RTC_NOTIF_ALARM              0x2000

/* Response status */

#define VIRTIO_RTC_S_OK                     0
#define VIRTIO_RTC_S_EOPNOTSUPP             2
#define VIRTIO_RTC_S_ENODEV                 3
#define VIRTIO_RTC_S_EINVAL                 4
#define VIRTIO_RTC_S_EIO                    5

/* Clock types and leap second smearing */

#define VIRTIO_RTC_CLOCK_UTC                0
#define VIRTIO_RTC_CLOCK_TAI                1
#define VIRTIO_RTC_CLOCK_MONOTONIC          2
#define VIRTIO_RTC_CLOCK_UTC_SMEARED        3
#define VIRTIO_RTC_CLOCK_UTC_MAYBE_SMEARED  4

#define VIRTIO_RTC_SMEAR_UNSPECIFIED        0
#define VIRTIO_RTC_SMEAR_NOON_LINEAR        1
#define VIRTIO_RTC_SMEAR_UTC_SLS            2

/* Hardware counters for READ_CROSS and CROSS_CAP */

/* Arm Generic Timer Counter-timer Virtual Count Register (CNTVCT_EL0) */

#define VIRTIO_RTC_COUNTER_ARM_VCT          0

/* x86 Time-Stamp Counter */

#define VIRTIO_RTC_COUNTER_X86_TSC          1

/* Invalid */

#define VIRTIO_RTC_COUNTER_INVALID          0xff

/* Flags */

#define VIRTIO_RTC_FLAG_ALARM_CAP           (1 << 0)
#define VIRTIO_RTC_FLAG_CROSS_CAP           (1 << 0)
#define VIRTIO_RTC_FLAG_ALARM_ENABLED       (1 << 0)

/* Size of the buffers pre-posted on alarmq.  No message the specification
 * defines exceeds 24 bytes, so any notification fits.
 */

#define VIRTIO_RTC_NOTIF_SIZE               24

/* Max length of the local RTC device node path in the device config space */

#define VHOST_RTC_PATH_MAX                  32

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Device-side private config space (the RTC specification defines none):
 * the path of the local RTC character device (e.g. "/dev/rtc0") this device
 * serves, filled by the resource table author and read back by the vhost
 * RTC backend, which opens it via file_open().
 */

begin_packed_struct struct vhost_rtc_config_s
{
  char path[VHOST_RTC_PATH_MAX];
} end_packed_struct;

/* All fields are little endian, times are signed nanoseconds */

begin_packed_struct struct virtio_rtc_req_head_s
{
  uint16_t msg_type;
  uint8_t  reserved[6];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_resp_head_s
{
  uint8_t  status;
  uint8_t  reserved[7];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_notif_head_s
{
  uint16_t msg_type;
  uint8_t  reserved[6];
} end_packed_struct;

/* READ, CLOCK_CAP and READ_ALARM share this request body */

begin_packed_struct struct virtio_rtc_req_clock_s
{
  struct virtio_rtc_req_head_s head;
  uint16_t                     clock_id;
  uint8_t                      reserved[6];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_resp_read_s
{
  struct virtio_rtc_resp_head_s head;
  int64_t                       clock_reading;
} end_packed_struct;

/* READ_CROSS and CROSS_CAP share this request body */

begin_packed_struct struct virtio_rtc_req_cross_s
{
  struct virtio_rtc_req_head_s head;
  uint16_t                     clock_id;
  uint8_t                      hw_counter;
  uint8_t                      reserved[5];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_resp_read_cross_s
{
  struct virtio_rtc_resp_head_s head;
  int64_t                       clock_reading;
  uint64_t                      counter_cycles;
} end_packed_struct;

begin_packed_struct struct virtio_rtc_resp_cross_cap_s
{
  struct virtio_rtc_resp_head_s head;
  uint8_t                       flags;
  uint8_t                       reserved[7];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_resp_cfg_s
{
  struct virtio_rtc_resp_head_s head;
  uint16_t                      num_clocks;
  uint8_t                       reserved[6];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_resp_clock_cap_s
{
  struct virtio_rtc_resp_head_s head;
  uint8_t                       type;
  uint8_t                       leap_second_smearing;
  uint8_t                       flags;
  uint8_t                       reserved[5];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_resp_read_alarm_s
{
  struct virtio_rtc_resp_head_s head;
  int64_t                       alarm_time;
  uint8_t                       flags;
  uint8_t                       reserved[7];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_req_set_alarm_s
{
  struct virtio_rtc_req_head_s head;
  int64_t                      alarm_time;
  uint16_t                     clock_id;
  uint8_t                      flags;
  uint8_t                      reserved[5];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_req_set_alarm_enabled_s
{
  struct virtio_rtc_req_head_s head;
  uint16_t                     clock_id;
  uint8_t                      flags;
  uint8_t                      reserved[5];
} end_packed_struct;

begin_packed_struct struct virtio_rtc_notif_alarm_s
{
  struct virtio_rtc_notif_head_s head;
  uint16_t                       clock_id;
  uint8_t                        reserved[6];
} end_packed_struct;

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

struct rtc_lowerhalf_s;

#ifdef CONFIG_DRIVERS_VIRTIO_RTC

/****************************************************************************
 * Name: virtio_rtc_initialize
 *
 * Description:
 *   Return the RTC lower half backed by the peer's VirtIO RTC device.  It
 *   may be handed to rtc_initialize() and up_rtc_set_lowerhalf() before any
 *   device shows up; every method blocks until a device has been probed.
 *
 * Returned Value:
 *   The lower half, never NULL.
 *
 ****************************************************************************/

FAR struct rtc_lowerhalf_s *virtio_rtc_initialize(void);

#endif

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_VIRTIO_VIRTIO_RTC_H */
