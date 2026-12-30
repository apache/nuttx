/****************************************************************************
 * include/nuttx/video/imgdata.h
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

#ifndef __INCLUDE_NUTTX_VIDEO_IMGDATA_H
#define __INCLUDE_NUTTX_VIDEO_IMGDATA_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <sys/types.h>
#include <sys/time.h>
#include <sys/videoio.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Format definition for start_capture() and validate_frame_setting */

#define IMGDATA_FMT_MAX                  (2)
#define IMGDATA_FMT_MAIN                 (0)
#define IMGDATA_FMT_SUB                  (1)

/* Pixel formats are V4L2 fourcc codes */

#define IMGDATA_PIX_FMT_UYVY             V4L2_PIX_FMT_UYVY
#define IMGDATA_PIX_FMT_RGB565           V4L2_PIX_FMT_RGB565
#define IMGDATA_PIX_FMT_JPEG             V4L2_PIX_FMT_JPEG
#define IMGDATA_PIX_FMT_JPEG_WITH_SUBIMG V4L2_PIX_FMT_JPEG_WITH_SUBIMG
#define IMGDATA_PIX_FMT_SUBIMG_UYVY      V4L2_PIX_FMT_SUBIMG_UYVY
#define IMGDATA_PIX_FMT_SUBIMG_RGB565    V4L2_PIX_FMT_SUBIMG_RGB565
#define IMGDATA_PIX_FMT_YUYV             V4L2_PIX_FMT_YUYV
#define IMGDATA_PIX_FMT_YUV420P          V4L2_PIX_FMT_YUV420
#define IMGDATA_PIX_FMT_NV12             V4L2_PIX_FMT_NV12
#define IMGDATA_PIX_FMT_RGB565X          V4L2_PIX_FMT_RGB565X
#define IMGDATA_PIX_FMT_ENTROPY          V4L2_PIX_FMT_ENTROPY
#define IMGDATA_PIX_FMT_Z16              V4L2_PIX_FMT_Z16
#define IMGDATA_PIX_FMT_SRGGB10P         V4L2_PIX_FMT_SRGGB10P
#define IMGDATA_PIX_FMT_H264             V4L2_PIX_FMT_H264
#define IMGDATA_PIX_FMT_HEVC             V4L2_PIX_FMT_HEVC

/* Flags for imgdata_s.caps */

#define IMGDATA_CAP_DROP_FRAME           (1 << 0)

/* Method access helper macros */

#define IMGDATA_INIT(d) \
  ((d)->ops->init ? (d)->ops->init(d) : -ENOTTY)
#define IMGDATA_UNINIT(d) \
  ((d)->ops->uninit ? (d)->ops->uninit(d) : -ENOTTY)
#define IMGDATA_SET_BUF(d, n, f, a, s) \
  ((d)->ops->set_buf ? (d)->ops->set_buf(d, n, f, a, s) : -ENOTTY)
#define IMGDATA_VALIDATE_FRAME_SETTING(d, n, f, i) \
  ((d)->ops->validate_frame_setting ? \
   (d)->ops->validate_frame_setting(d, n, f, i) : -ENOTTY)
#define IMGDATA_START_CAPTURE(d, n, f, i, c, a) \
  ((d)->ops->start_capture ? \
   (d)->ops->start_capture(d, n, f, i, c, a) : -ENOTTY)
#define IMGDATA_STOP_CAPTURE(d) \
  ((d)->ops->stop_capture ? (d)->ops->stop_capture(d) : -ENOTTY)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Structure for validate_frame_setting() and start_capture() */

typedef struct imgdata_format_s
{
  uint16_t width;
  uint16_t height;
  uint32_t pixelformat;
} imgdata_format_t;

typedef struct imgdata_interval_s
{
  uint32_t numerator;
  uint32_t denominator;
} imgdata_interval_t;

/* Description of a completed frame, passed to imgdata_capture_t.
 *
 *   size  - Number of bytes captured. A driver that sets
 *           IMGDATA_CAP_DROP_FRAME reports a dropped frame with 0: it
 *           had no buffer (set_buf was called with addr=NULL) and
 *           consumed the frame without storing data. The upper layer
 *           re-supplies a buffer via set_buf when one becomes available.
 *   ts    - Timestamp of the captured frame
 *   flags - V4L2_BUF_FLAG_* bits describing the frame, such as
 *           KEYFRAME/PFRAME/BFRAME for a compressed stream; 0 when the
 *           driver has nothing to report
 */

typedef struct imgdata_frame_info_s
{
  uint32_t size;
  struct timespec ts;
  uint32_t flags;
} imgdata_frame_info_t;

/* Callback invoked by imgdata driver when a frame capture completes.
 *
 * Parameters:
 *   result - 0 on success, non-zero error code on failure
 *   info   - Description of the frame
 *   arg    - Opaque argument passed to start_capture
 */

typedef int (*imgdata_capture_t)(uint8_t result,
                                 FAR const imgdata_frame_info_t *info,
                                 FAR void *arg);

/* Structure for Data Control I/F */

struct imgdata_s;
struct imgdata_ops_s
{
  CODE int (*init)(FAR struct imgdata_s *data);
  CODE int (*uninit)(FAR struct imgdata_s *data);

  /* Set the buffer for the next frame capture.
   *
   * Only a driver that sets IMGDATA_CAP_DROP_FRAME gets addr NULL (size
   * 0). It then enters drop-frame mode: it continues consuming frames
   * from the hardware but invokes the capture callback with size=0 to
   * signal that no data was stored. The upper layer will call set_buf
   * again with a valid buffer once one becomes available.
   */

  CODE int (*set_buf)(FAR struct imgdata_s *data,
                      uint8_t nr_datafmts,
                      FAR imgdata_format_t *datafmts,
                      uint8_t *addr, uint32_t size);

  CODE int (*validate_frame_setting)(FAR struct imgdata_s *data,
                                     uint8_t nr_datafmts,
                                     FAR imgdata_format_t *datafmts,
                                     FAR imgdata_interval_t *interval);
  CODE int (*start_capture)(FAR struct imgdata_s *data,
                            uint8_t nr_datafmts,
                            FAR imgdata_format_t *datafmts,
                            FAR imgdata_interval_t *interval,
                            FAR imgdata_capture_t callback,
                            FAR void *arg);
  CODE int (*stop_capture)(FAR struct imgdata_s *data);

  /* This is a pair of user define frame memory allocation interface.
   * If both are NULL, just using system memory operations.
   */

  CODE void *(*alloc)(FAR struct imgdata_s *data,
                           uint32_t align_size, uint32_t size);
  CODE void (*free)(FAR struct imgdata_s *data, void *addr);
};

/* Image data private data.  This structure only defines the initial fields
 * of the structure visible to the client.  The specific implementation may
 * add additional, device specific fields after the vtable.
 */

struct imgdata_s
{
  FAR const struct imgdata_ops_s *ops;
  uint32_t caps;

  /* Max buffers passed via set_buf() ahead of completion (0 means 1).
   * With more than 1, set_buf() also comes from thread context while a
   * frame is in flight, for a buffer queued after the frame end.
   */

  uint8_t max_inflight;
};

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* Register image data operations. */

void imgdata_register(FAR struct imgdata_s *data);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_VIDEO_IMGDATA_H */
