/****************************************************************************
 * drivers/video/video_fake_stream.h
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

#ifndef __DRIVERS_VIDEO_VIDEO_FAKE_STREAM_H
#define __DRIVERS_VIDEO_VIDEO_FAKE_STREAM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/video/imgdata.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Frames per closed GOP: frame n is a key frame when n % GOP == 0. */

#define VIDEO_FAKE_STREAM_GOP     30

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* Streams are generated at run time for any even width and height: a grey
 * picture with a square that moves one macroblock per frame.  format is
 * IMGDATA_PIX_FMT_H264 or IMGDATA_PIX_FMT_HEVC.
 */

bool video_fake_stream_supported(uint32_t format, uint16_t width,
                                 uint16_t height);

/* Upper bound on the size of any frame of the stream. */

uint32_t video_fake_stream_max_len(uint32_t format, uint16_t width,
                                   uint16_t height);

/* Encode frame n into buf as an Annex B access unit and report its
 * V4L2_BUF_FLAG_KEYFRAME/PFRAME in *flags.  Returns the length, or 0 if
 * the stream is not supported or does not fit in size bytes.
 */

uint32_t video_fake_stream_encode(uint32_t format, uint16_t width,
                                  uint16_t height, uint32_t n,
                                  FAR uint8_t *buf, uint32_t size,
                                  FAR uint32_t *flags);

#endif /* __DRIVERS_VIDEO_VIDEO_FAKE_STREAM_H */
