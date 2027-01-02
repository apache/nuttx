/****************************************************************************
 * arch/sim/src/sim/sim_camera.c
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

#include <sys/param.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <debug.h>

#include <nuttx/clock.h>
#include <nuttx/kmalloc.h>
#include <nuttx/nuttx.h>
#include <nuttx/wqueue.h>
#include <nuttx/video/v4l2_cap.h>
#include <nuttx/video/imgsensor.h>
#include <nuttx/video/imgdata.h>
#include <nuttx/video/video.h>

#include "sim_hostvideo.h"
#include "sim_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define SIM_CAMERA_PERIOD    MSEC2TICK(CONFIG_SIM_CAMERA_LOOP_INTERVAL)

/****************************************************************************
 * Private Types
 ****************************************************************************/

typedef struct sim_camera_priv_s sim_camera_priv_t;

struct sim_camera_priv_s
{
  struct imgdata_s data;
  struct imgsensor_s sensor;
  imgdata_capture_t capture_cb;
  void *capture_arg;
  uint32_t buf_size;
  uint8_t *next_buf;
  struct host_video_dev_s *vdev;
  struct work_s work;
  bool capture_started;
  int index;
  char devpath[32];

  /* Simulated sensor controls */

  int32_t brightness;
  int32_t exposure_time;
  int32_t gain;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Video image sensor operations */

static bool sim_camera_is_available(struct imgsensor_s *sensor);
static int sim_camera_init(struct imgsensor_s *sensor);
static int sim_camera_uninit(struct imgsensor_s *sensor);
static const char *sim_camera_get_driver_name(struct imgsensor_s *sensor);
static int sim_camera_validate_frame_setting(struct imgsensor_s *sensor,
                                             imgsensor_stream_type_t type,
                                             uint8_t nr_datafmt,
                                             imgsensor_format_t *datafmts,
                                             imgsensor_interval_t *interval);
static int sim_camera_start_capture(struct imgsensor_s *sensor,
                                    imgsensor_stream_type_t type,
                                    uint8_t nr_datafmt,
                                    imgsensor_format_t *datafmts,
                                    imgsensor_interval_t *interval);
static int sim_camera_stop_capture(struct imgsensor_s *sensor,
                                   imgsensor_stream_type_t type);

static int sim_camera_get_supported_value(struct imgsensor_s *sensor,
                                          uint32_t id,
                                          imgsensor_supported_value_t *val);
static int sim_camera_get_value(struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                imgsensor_value_t *val);
static int sim_camera_set_value(struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                imgsensor_value_t val);

/* Video image data operations */

static int sim_camera_data_init(struct imgdata_s *data);
static int sim_camera_data_uninit(struct imgdata_s *data);
static int
sim_camera_data_validate_frame_setting(struct imgdata_s *data,
                                       uint8_t nr_datafmt,
                                       imgdata_format_t *datafmt,
                                       imgdata_interval_t *interv);
static int sim_camera_data_start_capture(struct imgdata_s *data,
                                         uint8_t nr_datafmt,
                                         imgdata_format_t *datafmt,
                                         imgdata_interval_t *interval,
                                         imgdata_capture_t callback,
                                         void *arg);
static int sim_camera_data_stop_capture(struct imgdata_s *data);
static int sim_camera_data_set_buf(struct imgdata_s *data,
                                   uint8_t nr_datafmts,
                                   imgdata_format_t *datafmts,
                                   uint8_t *addr, uint32_t size);
static void sim_camera_work(void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct imgsensor_ops_s g_sim_camera_ops =
{
  .is_available           = sim_camera_is_available,
  .init                   = sim_camera_init,
  .uninit                 = sim_camera_uninit,
  .get_driver_name        = sim_camera_get_driver_name,
  .validate_frame_setting = sim_camera_validate_frame_setting,
  .start_capture          = sim_camera_start_capture,
  .stop_capture           = sim_camera_stop_capture,
  .get_supported_value    = sim_camera_get_supported_value,
  .get_value              = sim_camera_get_value,
  .set_value              = sim_camera_set_value,
};

static const struct imgdata_ops_s g_sim_camera_data_ops =
{
  .init                   = sim_camera_data_init,
  .uninit                 = sim_camera_data_uninit,
  .set_buf                = sim_camera_data_set_buf,
  .validate_frame_setting = sim_camera_data_validate_frame_setting,
  .start_capture          = sim_camera_data_start_capture,
  .stop_capture           = sim_camera_data_stop_capture,
};

static const struct v4l2_frmsizeenum g_frmsizes[] =
{
  {
    .type = V4L2_FRMSIZE_TYPE_DISCRETE,
    .discrete =
    {
      .width = 640,
      .height = 480,
    }
  }
};

static const struct v4l2_fmtdesc g_fmts[] =
{
  {
    .pixelformat = V4L2_PIX_FMT_YUV420,
    .description = "YUV420",
  },
  {
    .pixelformat = V4L2_PIX_FMT_JPEG,
    .description = "JPEG",
  }
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Helper functions */

static uint32_t imgdata_fmt_to_v4l2(uint32_t pixelformat)
{
  uint32_t fourcc;

  switch (pixelformat)
    {
      case IMGDATA_PIX_FMT_NV12:
        fourcc = V4L2_PIX_FMT_NV12;
        break;

      case IMGDATA_PIX_FMT_YUV420P:
        fourcc = V4L2_PIX_FMT_YUV420;
        break;

      case IMGDATA_PIX_FMT_YUYV:
        fourcc = V4L2_PIX_FMT_YUYV;
        break;

      case IMGDATA_PIX_FMT_JPEG_WITH_SUBIMG:
        fourcc = V4L2_PIX_FMT_JPEG;
        break;

      case IMGDATA_PIX_FMT_JPEG:
        fourcc = V4L2_PIX_FMT_JPEG;
        break;

      case IMGDATA_PIX_FMT_RGB565:
        fourcc = V4L2_PIX_FMT_RGB565;
        break;

      case IMGDATA_PIX_FMT_UYVY:
        fourcc = V4L2_PIX_FMT_UYVY;
        break;

      default:

      /* Unsupported format */

        fourcc = 0;
    }

  return fourcc;
}

/* Sensor op functions are mostly dummy */

static bool sim_camera_is_available(struct imgsensor_s *sensor)
{
  sim_camera_priv_t *priv = container_of(sensor, sim_camera_priv_t, sensor);

  return host_video_is_available(priv->devpath);
}

static int sim_camera_init(struct imgsensor_s *sensor)
{
  return 0;
}

static int sim_camera_uninit(struct imgsensor_s *sensor)
{
  return 0;
}

static const char *sim_camera_get_driver_name(struct imgsensor_s *sensor)
{
  return "V4L2 NuttX Sim Driver";
}

static int sim_camera_validate_frame_setting(struct imgsensor_s *sensor,
                                             imgsensor_stream_type_t type,
                                             uint8_t nr_fmt,
                                             imgsensor_format_t *fmt,
                                             imgsensor_interval_t *interval)
{
  sim_camera_priv_t *priv = container_of(sensor, sim_camera_priv_t, sensor);
  uint32_t v4l2_fmt;

  if (nr_fmt > 1)
    {
      return -ENOTSUP;
    }

  v4l2_fmt = imgdata_fmt_to_v4l2(fmt[IMGSENSOR_FMT_MAIN].pixelformat);
  if (v4l2_fmt == 0)
    {
      verr("sim_camera[%d]: unsupported sensor pixfmt=%" PRIu32 "\n",
           priv->index, fmt[IMGSENSOR_FMT_MAIN].pixelformat);
      return -EINVAL;
    }

  return host_video_try_fmt(priv->vdev, fmt[IMGSENSOR_FMT_MAIN].width,
                            fmt[IMGSENSOR_FMT_MAIN].height, v4l2_fmt,
                            interval->denominator, interval->numerator);
}

static int sim_camera_start_capture(struct imgsensor_s *sensor,
                                    imgsensor_stream_type_t type,
                                    uint8_t nr_fmt,
                                    imgsensor_format_t *fmt,
                                    imgsensor_interval_t *interval)
{
  return 0;
}

static int sim_camera_stop_capture(struct imgsensor_s *sensor,
                                   imgsensor_stream_type_t type)
{
  return 0;
}

static int sim_camera_get_supported_value(struct imgsensor_s *sensor,
                                          uint32_t id,
                                          imgsensor_supported_value_t *val)
{
  switch (id)
    {
      case IMGSENSOR_ID_BRIGHTNESS:
        val->type = IMGSENSOR_CTRL_TYPE_INTEGER;
        val->u.range.minimum = -100;
        val->u.range.maximum = 100;
        val->u.range.step = 1;
        val->u.range.default_value = 0;
        return 0;

      case IMGSENSOR_ID_EXPOSURE_ABSOLUTE:
        val->type = IMGSENSOR_CTRL_TYPE_INTEGER;
        val->u.range.minimum = 1;
        val->u.range.maximum = 10000;
        val->u.range.step = 1;
        val->u.range.default_value = 100;
        return 0;

      case IMGSENSOR_ID_EXPOSURE_AUTO:
        val->type = IMGSENSOR_CTRL_TYPE_INTEGER;
        val->u.range.minimum = 0;
        val->u.range.maximum = 3;
        val->u.range.step = 1;
        val->u.range.default_value = 0;
        return 0;

      default:
        return -EINVAL;
    }
}

static int sim_camera_get_value(struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                imgsensor_value_t *val)
{
  sim_camera_priv_t *priv = container_of(sensor, sim_camera_priv_t, sensor);

  switch (id)
    {
      case IMGSENSOR_ID_BRIGHTNESS:
        val->value32 = priv->brightness;
        return 0;

      case IMGSENSOR_ID_EXPOSURE_ABSOLUTE:
        val->value32 = priv->exposure_time;
        return 0;

      case IMGSENSOR_ID_EXPOSURE_AUTO:
        val->value32 = 0;
        return 0;

      default:
        return -EINVAL;
    }
}

static int sim_camera_set_value(struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                imgsensor_value_t val)
{
  sim_camera_priv_t *priv = container_of(sensor, sim_camera_priv_t, sensor);

  switch (id)
    {
      case IMGSENSOR_ID_BRIGHTNESS:
        priv->brightness = val.value32;
        return 0;

      case IMGSENSOR_ID_EXPOSURE_ABSOLUTE:
        priv->exposure_time = val.value32;
        return 0;

      case IMGSENSOR_ID_EXPOSURE_AUTO:
        return 0;

      default:
        return -EINVAL;
    }
}

/* Data op functions do all the real work */

static int sim_camera_data_init(struct imgdata_s *data)
{
  sim_camera_priv_t *priv = container_of(data, sim_camera_priv_t, data);

  if (priv->vdev == NULL)
    {
      priv->vdev = host_video_init(priv->devpath);
      if (priv->vdev == NULL)
        {
          return -ENODEV;
        }
    }

  return 0;
}

static int sim_camera_data_uninit(struct imgdata_s *data)
{
  sim_camera_priv_t *priv = container_of(data, sim_camera_priv_t, data);
  int ret = 0;

  if (priv->vdev != NULL)
    {
      ret = host_video_uninit(priv->vdev);
      priv->vdev = NULL;
    }

  return ret;
}

static int sim_camera_data_validate_buf(uint8_t *addr, uint32_t size)
{
  /* NULL addr is valid: signals drop-frame mode (size must be 0) */

  if (addr == NULL)
    {
      return size == 0 ? 0 : -EINVAL;
    }

  if ((uintptr_t)(addr) & 0x1f)
    {
      return -EINVAL;
    }

  return 0;
}

static int sim_camera_data_set_buf(struct imgdata_s *data,
                                   uint8_t nr_datafmts,
                                   imgdata_format_t *datafmts,
                                   uint8_t *addr, uint32_t size)
{
  sim_camera_priv_t *priv = container_of(data, sim_camera_priv_t, data);

  if (sim_camera_data_validate_buf(addr, size) < 0)
    {
      return -EINVAL;
    }

  priv->next_buf = addr;
  priv->buf_size = size;
  return 0;
}

static int sim_camera_data_validate_frame_setting(struct imgdata_s *data,
                                                  uint8_t nr_datafmt,
                                                  imgdata_format_t *datafmt,
                                                  imgdata_interval_t *interv)
{
  sim_camera_priv_t *priv = container_of(data, sim_camera_priv_t, data);
  uint32_t v4l2_fmt;

  if (nr_datafmt > 1)
    {
      return -ENOTSUP;
    }

  v4l2_fmt = imgdata_fmt_to_v4l2(datafmt->pixelformat);
  if (v4l2_fmt == 0)
    {
      verr("sim_camera[%d]: unsupported data pixfmt=%" PRIu32 "\n",
           priv->index, datafmt->pixelformat);
      return -EINVAL;
    }

  return host_video_try_fmt(priv->vdev, datafmt->width,
                            datafmt->height, v4l2_fmt, interv->denominator,
                            interv->numerator);
}

static int sim_camera_data_start_capture(struct imgdata_s *data,
                                         uint8_t nr_datafmt,
                                         imgdata_format_t *datafmt,
                                         imgdata_interval_t *interval,
                                         imgdata_capture_t callback,
                                         void *arg)
{
  sim_camera_priv_t *priv = container_of(data, sim_camera_priv_t, data);
  int ret;

  ret = host_video_set_fmt(priv->vdev,
                           datafmt[IMGDATA_FMT_MAIN].width,
                           datafmt[IMGDATA_FMT_MAIN].height,
                           imgdata_fmt_to_v4l2(
                             datafmt[IMGDATA_FMT_MAIN].pixelformat),
                           interval->denominator, interval->numerator);
  if (ret < 0 && ret != -EBUSY)
    {
      return ret;
    }

  priv->capture_cb = callback;
  priv->capture_arg = arg;

  ret = host_video_start_capture(priv->vdev);
  if (ret < 0)
    {
      priv->capture_cb = NULL;
      priv->capture_arg = NULL;
      return ret;
    }

  priv->capture_started = true;
  work_queue_wq(g_work_queue, &priv->work, sim_camera_work, priv,
                       SIM_CAMERA_PERIOD);
  return 0;
}

static int sim_camera_data_stop_capture(struct imgdata_s *data)
{
  sim_camera_priv_t *priv = container_of(data, sim_camera_priv_t, data);

  priv->capture_started = false;
  work_cancel_wq(g_work_queue, &priv->work);

  priv->capture_cb = NULL;
  priv->capture_arg = NULL;
  priv->next_buf = NULL;
  priv->buf_size = 0;
  host_video_stop_capture(priv->vdev);
  return 0;
}

static void sim_camera_work(void *arg)
{
  sim_camera_priv_t *priv = (sim_camera_priv_t *)arg;
  struct timespec ts;
  struct timeval tv;
  int ret;

  if (priv == NULL || priv->capture_cb == NULL)
    {
      return;
    }

  ret = host_video_dqbuf(priv->vdev, priv->next_buf, priv->buf_size);
  if (ret >= 0)
    {
      clock_gettime(CLOCK_MONOTONIC, &ts);
      TIMESPEC_TO_TIMEVAL(&tv, &ts);
      priv->capture_cb(0, priv->next_buf ? ret : 0,
                       &tv, priv->capture_arg);
    }

  if (priv->capture_started)
    {
      work_queue_next_wq(g_work_queue, &priv->work, sim_camera_work, priv,
                       SIM_CAMERA_PERIOD);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int sim_camera_initialize(void)
{
  sim_camera_priv_t *privs;
  int count;
  int first_error = 0;

  count = host_video_get_device_count();
  if (count < 0)
    {
      return count;
    }

  privs = kmm_zalloc(sizeof(sim_camera_priv_t) * count);
  if (privs == NULL)
    {
      return -ENOMEM;
    }

  for (int i = 0; i < count; i++)
    {
      sim_camera_priv_t *priv = &privs[i];
      struct imgsensor_s *sensor;
      int ret;

      priv->data.ops = &g_sim_camera_data_ops;
      priv->data.caps = IMGDATA_CAP_DROP_FRAME;
      priv->sensor.ops = &g_sim_camera_ops;
      priv->sensor.frmsizes_num = 1;
      priv->sensor.frmsizes = g_frmsizes;
      priv->sensor.fmtdescs_num = nitems(g_fmts);
      priv->sensor.fmtdescs = g_fmts;
      sensor = &priv->sensor;
      priv->index = i;
      snprintf(priv->devpath, sizeof(priv->devpath), "%s%d",
               CONFIG_SIM_CAMERA_DEV_PATH, i);

      ret = capture_register(priv->devpath, &priv->data, &sensor, 1);
      if (ret < 0 && first_error == 0)
        {
          first_error = ret;
        }
    }

  return first_error;
}
