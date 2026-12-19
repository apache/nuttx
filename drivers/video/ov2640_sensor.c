/****************************************************************************
 * drivers/video/ov2640_sensor.c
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

/* OV2640 image sensor with an 8-bit parallel bus, as a V4L2 image sensor
 * (struct imgsensor_s).  drivers/video/ov2640.c is an older driver that only
 * configures the sensor once.
 *
 * The sensor array runs in the SVGA mode (800x600), or in the UXGA mode
 * (1600x1200) for larger JPEG frames.  Its DSP crops the image to the aspect
 * ratio of the frame and scales it down.
 *
 * The initial register values come from the OV2640 driver of the Zephyr
 * Project (Apache-2.0, Copyright (c) 2021 Antmicro), and the values of the
 * SVGA, UXGA and JPEG modes from the esp_cam_sensor component of Espressif
 * (Apache-2.0, Copyright (c) 2024-2026 Espressif Systems (Shanghai) CO LTD).
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/debug.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/kmalloc.h>
#include <nuttx/nuttx.h>
#include <nuttx/reboot_notifier.h>
#include <nuttx/signal.h>
#include <nuttx/video/imgsensor.h>
#include <nuttx/video/ov2640.h>
#include <nuttx/video/video.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define OV2640_ADDR             0x30      /* 7-bit address */

/* Size of the sensor array in each mode and limits of the frame.  A JPEG
 * frame is a whole number of blocks of 16x8 pixels, and the DSP cuts the
 * right side of the smallest ones.
 */

#define OV2640_SVGA_WIDTH       800
#define OV2640_SVGA_HEIGHT      600
#define OV2640_UXGA_WIDTH       1600
#define OV2640_UXGA_HEIGHT      1200
#define OV2640_SVGA_LINES       672       /* With the vertical blanking */
#define OV2640_UXGA_LINES       1248
#define OV2640_MIN_WIDTH        160
#define OV2640_MIN_HEIGHT       120
#define OV2640_SIZE_STEP        4
#define OV2640_JPEG_MIN_WIDTH   320
#define OV2640_JPEG_MIN_HEIGHT  240
#define OV2640_JPEG_WIDTH_STEP  16
#define OV2640_JPEG_HEIGHT_STEP 8

/* Quantization scale of the JPEG frames: the lower, the better */

#define OV2640_JPEG_QS          0x0c

/* Time after the software reset */

#define OV2640_RESET_DELAY_US   10000

/* Widest RGB565 frame at the full rate */

#define OV2640_RGB_FULL_RATE_WIDTH 480

/* Register bank selection, in both banks */

#define OV2640_BANK             0xff
#define OV2640_BANK_DSP         0x00
#define OV2640_BANK_SENSOR      0x01

/* DSP bank */

#define OV2640_R_BYPASS         0x05      /* Bit 0: Bypass the DSP */
#define OV2640_QS               0x44      /* JPEG quantization scale */
#define OV2640_CTRLI            0x50
#define OV2640_HSIZE            0x51      /* Input window, in units of four */
#define OV2640_VSIZE            0x52
#define OV2640_XOFFL            0x53      /* Input offset in pixels */
#define OV2640_YOFFL            0x54
#define OV2640_VHYX             0x55      /* High bits of the four above */
#define OV2640_TEST             0x57
#define OV2640_ZMOW             0x5a      /* Output size, in units of four */
#define OV2640_ZMOH             0x5b
#define OV2640_ZMHH             0x5c      /* High bits of the two above */
#define OV2640_CTRL2            0x86
#define OV2640_SIZEL            0x8c
#define OV2640_HSIZE8           0xc0      /* Array size, in units of eight */
#define OV2640_VSIZE8           0xc1
#define OV2640_CTRL1            0xc3
#define OV2640_R_DVP_SP         0xd3      /* Divider of the pixel clock */
#define OV2640_IMAGE_MODE       0xda
#define OV2640_RESET            0xe0

#define OV2640_CTRLI_LP_DP      0x80
#define OV2640_CTRL2_SCALE      0x3d      /* DCW, SDE, UV and color matrix */
#define OV2640_CTRL1_AUTO       0xed      /* White balance, gamma and others */
#define OV2640_R_DVP_SP_AUTO    0x80
#define OV2640_IMAGE_MODE_JPEG  0x10
#define OV2640_IMAGE_MODE_RGB   0x08      /* RGB565 instead of YUV 4:2:2 */
#define OV2640_IMAGE_MODE_HREF  0x02      /* HREF of the JPEG output */
#define OV2640_IMAGE_MODE_SWAP  0x01      /* Low byte first */
#define OV2640_RESET_JPEG       0x10
#define OV2640_RESET_DVP        0x04

/* Sensor bank */

#define OV2640_GAIN             0x00
#define OV2640_REG04            0x04
#define OV2640_PIDH             0x0a
#define OV2640_AEC              0x10      /* Exposure in lines, bits 2-9 */
#define OV2640_CLKRC            0x11
#define OV2640_COM7             0x12
#define OV2640_COM8             0x13
#define OV2640_REG45            0x45

#define OV2640_REG45_AEC_MASK   0x3f      /* Bits 10-15 of the exposure */
#define OV2640_REG04_AEC_MASK   0x03      /* Bits 0-1 of the exposure */
#define OV2640_CLKRC_DIV2       0x01
#define OV2640_REG04_HFLIP      0x80
#define OV2640_REG04_VFLIP      0x50      /* Vertical flip and its VREF bit */
#define OV2640_PIDH_VALUE       0x26
#define OV2640_COM7_RESET       0x80
#define OV2640_COM7_UXGA        0x00
#define OV2640_COM7_SVGA        0x40
#define OV2640_COM7_COLORBAR    0x02
#define OV2640_COM8_AUTO        0x05      /* Automatic gain and exposure */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct ov2640_reg_s
{
  uint8_t addr;
  uint8_t val;
};

/* Mode of the sensor array */

struct ov2640_array_s
{
  const struct ov2640_reg_s *regs;
  size_t   nregs;
  uint16_t width;
  uint16_t height;
  uint16_t lines;
};

struct ov2640_dev_s
{
  struct imgsensor_s   sensor;       /* Must be the first member */
  struct i2c_master_s *i2c;
  struct notifier_block nb;          /* Called before a reboot */
  uint32_t             pixelformat;  /* Current frame, zero after init */
  uint16_t             width;
  uint16_t             height;
  bool                 active;       /* Between init and uninit */
  bool                 locked;       /* Exposure of the video in a picture */

  /* Current mode of the sensor array, or NULL if unknown */

  const struct ov2640_array_s *array;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static bool ov2640_is_available(struct imgsensor_s *sensor);
static int ov2640_init(struct imgsensor_s *sensor);
static int ov2640_uninit(struct imgsensor_s *sensor);
static const char *ov2640_get_driver_name(struct imgsensor_s *sensor);
static int ov2640_validate_frame_setting(struct imgsensor_s *sensor,
                                         imgsensor_stream_type_t type,
                                         uint8_t nr_datafmts,
                                         imgsensor_format_t *datafmts,
                                         imgsensor_interval_t *interval);
static int ov2640_start_capture(struct imgsensor_s *sensor,
                                imgsensor_stream_type_t type,
                                uint8_t nr_datafmts,
                                imgsensor_format_t *datafmts,
                                imgsensor_interval_t *interval);
static int ov2640_stop_capture(struct imgsensor_s *sensor,
                               imgsensor_stream_type_t type);
static int ov2640_get_supported_value(struct imgsensor_s *sensor,
                                      uint32_t id,
                                      imgsensor_supported_value_t *value);
static int ov2640_get_value(struct imgsensor_s *sensor, uint32_t id,
                            uint32_t size, imgsensor_value_t *value);
static int ov2640_set_value(struct imgsensor_s *sensor, uint32_t id,
                            uint32_t size, imgsensor_value_t value);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct ov2640_reg_s g_ov2640_init_regs[] =
{
  { 0xff, 0x00 },
  { 0x2c, 0xff },
  { 0x2e, 0xdf },
  { 0xff, 0x01 },
  { 0x3c, 0x32 },
  { OV2640_CLKRC, 0x00 },
  { 0x09, 0x02 },
  { 0x04, 0x28 },
  { OV2640_COM8, 0xe5 },
  { 0x14, 0x48 },
  { 0x15, 0x00 },
  { 0x2c, 0x0c },
  { 0x33, 0x78 },
  { 0x3a, 0x33 },
  { 0x3b, 0xfb },
  { 0x43, 0x11 },
  { 0x16, 0x10 },
  { 0x39, 0x02 },
  { 0x35, 0x88 },
  { 0x22, 0x0a },
  { 0x37, 0x40 },
  { 0x23, 0x00 },
  { 0x34, 0xa0 },
  { 0x06, 0x02 },
  { 0x06, 0x88 },
  { 0x07, 0xc0 },
  { 0x0d, 0xb7 },
  { 0x0e, 0x01 },
  { 0x4c, 0x00 },
  { 0x4a, 0x81 },
  { 0x21, 0x99 },
  { 0x24, 0x40 },
  { 0x25, 0x38 },
  { 0x26, 0x82 },
  { 0x48, 0x00 },
  { 0x49, 0x00 },
  { 0x5c, 0x00 },
  { 0x63, 0x00 },
  { 0x46, 0x00 },
  { 0x47, 0x00 },
  { 0x0c, 0x3a },
  { 0x5d, 0x55 },
  { 0x5e, 0x7d },
  { 0x5f, 0x7d },
  { 0x60, 0x55 },
  { 0x61, 0x70 },
  { 0x62, 0x80 },
  { 0x7c, 0x05 },
  { 0x20, 0x80 },
  { 0x28, 0x30 },
  { 0x6c, 0x00 },
  { 0x6d, 0x80 },
  { 0x6e, 0x00 },
  { 0x70, 0x02 },
  { 0x71, 0x94 },
  { 0x73, 0xc1 },
  { 0x3d, 0x34 },
  { 0x5a, 0x57 },
  { 0x4f, 0xbb },
  { 0x50, 0x9c },
  { 0xff, 0x00 },
  { 0xe5, 0x7f },
  { 0xf9, 0xc0 },
  { 0x41, 0x24 },
  { 0xe0, 0x14 },
  { 0x76, 0xff },
  { 0x33, 0xa0 },
  { 0x42, 0x20 },
  { 0x43, 0x18 },
  { 0x4c, 0x00 },
  { 0x87, 0xd0 },
  { 0x88, 0x3f },
  { 0xd7, 0x03 },
  { 0xd9, 0x10 },
  { 0xd3, 0x82 },
  { 0xc8, 0x08 },
  { 0xc9, 0x80 },
  { 0x7c, 0x00 },
  { 0x7d, 0x00 },
  { 0x7c, 0x03 },
  { 0x7d, 0x48 },
  { 0x7d, 0x48 },
  { 0x7c, 0x08 },
  { 0x7d, 0x20 },
  { 0x7d, 0x10 },
  { 0x7d, 0x0e },
  { 0x90, 0x00 },
  { 0x91, 0x0e },
  { 0x91, 0x1a },
  { 0x91, 0x31 },
  { 0x91, 0x5a },
  { 0x91, 0x69 },
  { 0x91, 0x75 },
  { 0x91, 0x7e },
  { 0x91, 0x88 },
  { 0x91, 0x8f },
  { 0x91, 0x96 },
  { 0x91, 0xa3 },
  { 0x91, 0xaf },
  { 0x91, 0xc4 },
  { 0x91, 0xd7 },
  { 0x91, 0xe8 },
  { 0x91, 0x20 },
  { 0x92, 0x00 },
  { 0x93, 0x06 },
  { 0x93, 0xe3 },
  { 0x93, 0x03 },
  { 0x93, 0x03 },
  { 0x93, 0x00 },
  { 0x93, 0x02 },
  { 0x93, 0x00 },
  { 0x93, 0x00 },
  { 0x93, 0x00 },
  { 0x93, 0x00 },
  { 0x93, 0x00 },
  { 0x93, 0x00 },
  { 0x93, 0x00 },
  { 0x96, 0x00 },
  { 0x97, 0x08 },
  { 0x97, 0x19 },
  { 0x97, 0x02 },
  { 0x97, 0x0c },
  { 0x97, 0x24 },
  { 0x97, 0x30 },
  { 0x97, 0x28 },
  { 0x97, 0x26 },
  { 0x97, 0x02 },
  { 0x97, 0x98 },
  { 0x97, 0x80 },
  { 0x97, 0x00 },
  { 0x97, 0x00 },
  { 0xa4, 0x00 },
  { 0xa8, 0x00 },
  { 0xc5, 0x11 },
  { 0xc6, 0x51 },
  { 0xbf, 0x80 },
  { 0xc7, 0x10 },
  { 0xb6, 0x66 },
  { 0xb8, 0xa5 },
  { 0xb7, 0x64 },
  { 0xb9, 0x7c },
  { 0xb3, 0xaf },
  { 0xb4, 0x97 },
  { 0xb5, 0xff },
  { 0xb0, 0xc5 },
  { 0xb1, 0x94 },
  { 0xb2, 0x0f },
  { 0xc4, 0x5c },
  { 0xa6, 0x00 },
  { 0xa7, 0x20 },
  { 0xa7, 0xd8 },
  { 0xa7, 0x1b },
  { 0xa7, 0x31 },
  { 0xa7, 0x00 },
  { 0xa7, 0x18 },
  { 0xa7, 0x20 },
  { 0xa7, 0xd8 },
  { 0xa7, 0x19 },
  { 0xa7, 0x31 },
  { 0xa7, 0x00 },
  { 0xa7, 0x18 },
  { 0xa7, 0x20 },
  { 0xa7, 0xd8 },
  { 0xa7, 0x19 },
  { 0xa7, 0x31 },
  { 0xa7, 0x00 },
  { 0xa7, 0x18 },
  { 0x7f, 0x00 },
  { 0xe5, 0x1f },
  { 0xe1, 0x77 },
  { 0xdd, 0x7f },
  { 0xc2, 0x0e },
  { OV2640_CTRL1, OV2640_CTRL1_AUTO },
};

/* The whole sensor array in the SVGA mode, as the input of the DSP.
 *
 * The last write clears bit 7 of the reserved register 0x3e, which resets to
 * 0x80.  The sensor gives no frames without it, but it must come after all
 * the others: early in g_ov2640_init_regs, as other drivers do it, it can
 * make the whole sensor bank read as zero until a power cycle if XVCLK was
 * left floating before, as during a reset of the MCU.
 */

static const struct ov2640_reg_s g_ov2640_svga_regs[] =
{
  { OV2640_BANK, OV2640_BANK_SENSOR },
  { OV2640_COM7, OV2640_COM7_SVGA },
  { 0x03, 0x0a },
  { 0x32, 0x09 },
  { 0x17, 0x11 },
  { 0x18, 0x43 },
  { 0x19, 0x00 },
  { 0x1a, 0x4b },
  { 0x4f, 0xca },
  { 0x50, 0xa8 },
  { 0x5a, 0x23 },
  { 0x6d, 0x00 },
  { 0x3d, 0x38 },
  { 0x39, 0x92 },
  { 0x35, 0xda },
  { 0x22, 0x1a },
  { 0x37, 0xc3 },
  { 0x23, 0x00 },
  { 0x34, 0xc0 },
  { 0x06, 0x88 },
  { 0x07, 0xc0 },
  { 0x0d, 0x87 },
  { 0x0e, 0x41 },
  { 0x42, 0x03 },
  { 0x4c, 0x00 },
  { OV2640_BANK, OV2640_BANK_DSP },
  { OV2640_RESET, OV2640_RESET_DVP },
  { OV2640_HSIZE8, OV2640_SVGA_WIDTH / 8 },
  { OV2640_VSIZE8, OV2640_SVGA_HEIGHT / 8 },
  { OV2640_SIZEL, 0x00 },
  { OV2640_CTRL2, OV2640_CTRL2_SCALE },
  { OV2640_CTRLI, OV2640_CTRLI_LP_DP },
  { OV2640_R_DVP_SP, OV2640_R_DVP_SP_AUTO | 2 },
  { OV2640_BANK, OV2640_BANK_SENSOR },
  { 0x3e, 0x00 },
};

/* The whole sensor array in the UXGA mode, at half the frame rate */

static const struct ov2640_reg_s g_ov2640_uxga_regs[] =
{
  { OV2640_BANK, OV2640_BANK_SENSOR },
  { OV2640_COM7, OV2640_COM7_UXGA },
  { 0x03, 0x0f },
  { 0x32, 0x36 },
  { 0x17, 0x11 },
  { 0x18, 0x75 },
  { 0x19, 0x01 },
  { 0x1a, 0x97 },
  { 0x3d, 0x34 },
  { 0x4f, 0xbb },
  { 0x50, 0x9c },
  { 0x5a, 0x57 },
  { 0x6d, 0x80 },
  { 0x39, 0x82 },
  { 0x23, 0x00 },
  { 0x07, 0xc0 },
  { 0x4c, 0x00 },
  { 0x35, 0x88 },
  { 0x22, 0x0a },
  { 0x37, 0x40 },
  { 0x34, 0xa0 },
  { 0x06, 0x02 },
  { 0x0d, 0xb7 },
  { 0x0e, 0x01 },
  { 0x42, 0x83 },
  { OV2640_BANK, OV2640_BANK_DSP },
  { OV2640_RESET, OV2640_RESET_DVP },
  { OV2640_HSIZE8, OV2640_UXGA_WIDTH / 8 },
  { OV2640_VSIZE8, OV2640_UXGA_HEIGHT / 8 },
  { OV2640_SIZEL, 0x00 },
  { OV2640_CTRL2, OV2640_CTRL2_SCALE },
  { OV2640_CTRLI, 0x00 },
  { OV2640_R_DVP_SP, OV2640_R_DVP_SP_AUTO },
};

static const struct ov2640_array_s g_ov2640_svga =
{
  .regs   = g_ov2640_svga_regs,
  .nregs  = nitems(g_ov2640_svga_regs),
  .width  = OV2640_SVGA_WIDTH,
  .height = OV2640_SVGA_HEIGHT,
  .lines  = OV2640_SVGA_LINES,
};

static const struct ov2640_array_s g_ov2640_uxga =
{
  .regs   = g_ov2640_uxga_regs,
  .nregs  = nitems(g_ov2640_uxga_regs),
  .width  = OV2640_UXGA_WIDTH,
  .height = OV2640_UXGA_HEIGHT,
  .lines  = OV2640_UXGA_LINES,
};

/* JPEG encoder of the DSP.  The other formats do not use these registers */

static const struct ov2640_reg_s g_ov2640_jpeg_regs[] =
{
  { OV2640_BANK, OV2640_BANK_DSP },
  { OV2640_RESET, OV2640_RESET_JPEG | OV2640_RESET_DVP },
  { 0xd7, 0x03 },
  { 0xd9, 0x10 },
  { 0xdf, 0x80 },
  { 0x33, 0x80 },
  { 0x3c, 0x10 },
  { 0xeb, 0x30 },
  { OV2640_QS, OV2640_JPEG_QS },
};

/* Size and format of the frame: ov2640_set_frame() fills in the values.  The
 * last ones start the output.
 */

static const struct ov2640_reg_s g_ov2640_frame_regs[] =
{
  { OV2640_BANK },
  { OV2640_RESET },
  { OV2640_IMAGE_MODE },
  { OV2640_HSIZE },
  { OV2640_VSIZE },
  { OV2640_XOFFL },
  { OV2640_YOFFL },
  { OV2640_VHYX },
  { OV2640_TEST },
  { OV2640_ZMOW },
  { OV2640_ZMOH },
  { OV2640_ZMHH },
  { OV2640_R_BYPASS, 0x00 },
  { OV2640_RESET, 0x00 },
};

static const struct imgsensor_ops_s g_ov2640_ops =
{
  .is_available           = ov2640_is_available,
  .init                   = ov2640_init,
  .uninit                 = ov2640_uninit,
  .get_driver_name        = ov2640_get_driver_name,
  .validate_frame_setting = ov2640_validate_frame_setting,
  .start_capture          = ov2640_start_capture,
  .stop_capture           = ov2640_stop_capture,
  .get_supported_value    = ov2640_get_supported_value,
  .get_value              = ov2640_get_value,
  .set_value              = ov2640_set_value,
};

static const struct v4l2_fmtdesc g_ov2640_fmtdescs[] =
{
  {
    .pixelformat = V4L2_PIX_FMT_RGB565,
    .description = "RGB565 (LE)",
  },
  {
    .pixelformat = V4L2_PIX_FMT_RGB565X,
    .description = "RGB565X (BE)",
  },
  {
    .pixelformat = V4L2_PIX_FMT_YUYV,
    .description = "YUV 4:2:2 (YUYV)",
  },
  {
    .pixelformat = V4L2_PIX_FMT_UYVY,
    .description = "YUV 4:2:2 (UYVY)",
  },
  {
    .pixelformat = V4L2_PIX_FMT_JPEG,
    .description = "JPEG",
  },
};

/* Common sizes.  Any other multiple of four within the limits works too, and
 * JPEG frames up to 1600x1200, which are not here because the other formats
 * do not have them.
 */

static const struct v4l2_frmsizeenum g_ov2640_frmsizes[] =
{
  {
    .type     = V4L2_FRMSIZE_TYPE_DISCRETE,
    .discrete =
    {
      .width  = 160,
      .height = 120,
    },
  },
  {
    .type     = V4L2_FRMSIZE_TYPE_DISCRETE,
    .discrete =
    {
      .width  = 176,
      .height = 144,
    },
  },
  {
    .type     = V4L2_FRMSIZE_TYPE_DISCRETE,
    .discrete =
    {
      .width  = 320,
      .height = 240,
    },
  },
  {
    .type     = V4L2_FRMSIZE_TYPE_DISCRETE,
    .discrete =
    {
      .width  = 352,
      .height = 288,
    },
  },
  {
    .type     = V4L2_FRMSIZE_TYPE_DISCRETE,
    .discrete =
    {
      .width  = 480,
      .height = 272,
    },
  },
  {
    .type     = V4L2_FRMSIZE_TYPE_DISCRETE,
    .discrete =
    {
      .width  = 640,
      .height = 480,
    },
  },
  {
    .type     = V4L2_FRMSIZE_TYPE_DISCRETE,
    .discrete =
    {
      .width  = 800,
      .height = 600,
    },
  },
};

static const struct v4l2_frmivalenum g_ov2640_frmintervals[] =
{
  {
    .type     = V4L2_FRMIVAL_TYPE_DISCRETE,
    .discrete =
    {
      .numerator   = 1,
      .denominator = 30,
    },
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ov2640_putreg
 ****************************************************************************/

static int ov2640_putreg(struct ov2640_dev_s *priv, uint8_t addr,
                         uint8_t val)
{
  struct i2c_msg_s msg;
  uint8_t buf[2];
  int ret;

  buf[0] = addr;
  buf[1] = val;

  msg.frequency = CONFIG_VIDEO_OV2640_SENSOR_I2C_FREQUENCY;
  msg.addr      = OV2640_ADDR;
  msg.flags     = 0;
  msg.buffer    = buf;
  msg.length    = sizeof(buf);

  ret = I2C_TRANSFER(priv->i2c, &msg, 1);
  if (ret < 0)
    {
      snerr("ERROR: Write to 0x%02x failed: %d\n", addr, ret);
    }

  return ret;
}

/****************************************************************************
 * Name: ov2640_getreg
 *
 * Description:
 *   The sensor does not accept a repeated start: the read is a transfer of
 *   its own.
 *
 ****************************************************************************/

static int ov2640_getreg(struct ov2640_dev_s *priv, uint8_t addr,
                         uint8_t *val)
{
  struct i2c_msg_s msg;
  int ret;

  msg.frequency = CONFIG_VIDEO_OV2640_SENSOR_I2C_FREQUENCY;
  msg.addr      = OV2640_ADDR;
  msg.flags     = 0;
  msg.buffer    = &addr;
  msg.length    = 1;

  ret = I2C_TRANSFER(priv->i2c, &msg, 1);
  if (ret >= 0)
    {
      msg.flags  = I2C_M_READ;
      msg.buffer = val;

      ret = I2C_TRANSFER(priv->i2c, &msg, 1);
    }

  if (ret < 0)
    {
      snerr("ERROR: Read of 0x%02x failed: %d\n", addr, ret);
    }

  return ret;
}

/****************************************************************************
 * Name: ov2640_putregs
 ****************************************************************************/

static int ov2640_putregs(struct ov2640_dev_s *priv,
                          const struct ov2640_reg_s *regs, size_t nregs)
{
  size_t i;
  int ret;

  for (i = 0; i < nregs; i++)
    {
      ret = ov2640_putreg(priv, regs[i].addr, regs[i].val);
      if (ret < 0)
        {
          return ret;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: ov2640_modreg
 *
 * Description:
 *   Change some bits of a register of the sensor bank.
 *
 ****************************************************************************/

static int ov2640_modreg(struct ov2640_dev_s *priv, uint8_t addr,
                         uint8_t clearbits, uint8_t setbits)
{
  uint8_t val;
  int ret;

  ret = ov2640_putreg(priv, OV2640_BANK, OV2640_BANK_SENSOR);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_getreg(priv, addr, &val);
  if (ret < 0)
    {
      return ret;
    }

  return ov2640_putreg(priv, addr, (val & ~clearbits) | setbits);
}

/****************************************************************************
 * Name: ov2640_set_array
 *
 * Description:
 *   Set the mode of the sensor array, and keep the test pattern, which is in
 *   the same register.
 *
 ****************************************************************************/

static int ov2640_set_array(struct ov2640_dev_s *priv,
                            const struct ov2640_array_s *array)
{
  uint8_t com7;
  int ret;

  if (priv->array == array)
    {
      return OK;
    }

  priv->array = NULL;

  ret = ov2640_putreg(priv, OV2640_BANK, OV2640_BANK_SENSOR);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_getreg(priv, OV2640_COM7, &com7);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_putregs(priv, array->regs, array->nregs);
  if (ret < 0)
    {
      return ret;
    }

  if ((com7 & OV2640_COM7_COLORBAR) != 0)
    {
      ret = ov2640_modreg(priv, OV2640_COM7, 0, OV2640_COM7_COLORBAR);
      if (ret < 0)
        {
          return ret;
        }
    }

  priv->array = array;
  return OK;
}

/****************************************************************************
 * Name: ov2640_set_frame
 *
 * Description:
 *   Set the size and the format of the frame.  The DSP crops the array to
 *   the aspect ratio of the frame, around its center, and scales the result
 *   to the frame.  The output is in reset during the change.
 *
 ****************************************************************************/

static int ov2640_set_frame(struct ov2640_dev_s *priv, uint8_t mode,
                            uint16_t width, uint16_t height)
{
  struct ov2640_reg_s regs[nitems(g_ov2640_frame_regs)];
  uint16_t cropw = priv->array->width;
  uint16_t croph = priv->array->height;
  uint16_t xoff;
  uint16_t yoff;
  int i = 0;

  if ((uint32_t)width * croph > (uint32_t)height * cropw)
    {
      croph = (uint32_t)height * cropw / width;
      croph = MAX(croph & ~(OV2640_SIZE_STEP - 1), height);
    }
  else
    {
      cropw = (uint32_t)width * croph / height;
      cropw = MAX(cropw & ~(OV2640_SIZE_STEP - 1), width);
    }

  xoff = (priv->array->width - cropw) / 2;
  yoff = (priv->array->height - croph) / 2;

  /* The values, in the order of the table */

  memcpy(regs, g_ov2640_frame_regs, sizeof(regs));

  regs[i++].val = OV2640_BANK_DSP;
  regs[i++].val = (mode & OV2640_IMAGE_MODE_JPEG) != 0 ?
                  OV2640_RESET_JPEG | OV2640_RESET_DVP : OV2640_RESET_DVP;
  regs[i++].val = mode;
  regs[i++].val = (cropw >> 2) & 0xff;
  regs[i++].val = (croph >> 2) & 0xff;
  regs[i++].val = xoff & 0xff;
  regs[i++].val = yoff & 0xff;
  regs[i++].val = ((croph >> 3) & 0x80) | ((yoff >> 4) & 0x70) |
                  ((cropw >> 7) & 0x08) | ((xoff >> 8) & 0x07);
  regs[i++].val = (cropw >> 4) & 0x80;
  regs[i++].val = (width >> 2) & 0xff;
  regs[i++].val = (height >> 2) & 0xff;
  regs[i++].val = ((height >> 8) & 0x04) | ((width >> 10) & 0x03);

  return ov2640_putregs(priv, regs, nitems(regs));
}

/****************************************************************************
 * Name: ov2640_get_exposure
 ****************************************************************************/

static int ov2640_get_exposure(struct ov2640_dev_s *priv, uint8_t *gain,
                               uint16_t *lines)
{
  uint8_t high;
  uint8_t mid;
  uint8_t low;
  int ret;

  ret = ov2640_putreg(priv, OV2640_BANK, OV2640_BANK_SENSOR);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_getreg(priv, OV2640_GAIN, gain);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_getreg(priv, OV2640_REG45, &high);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_getreg(priv, OV2640_AEC, &mid);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_getreg(priv, OV2640_REG04, &low);
  if (ret < 0)
    {
      return ret;
    }

  *lines = (high & OV2640_REG45_AEC_MASK) << 10 | mid << 2 |
           (low & OV2640_REG04_AEC_MASK);
  return OK;
}

/****************************************************************************
 * Name: ov2640_set_exposure
 *
 * Description:
 *   Set the gain and the exposure, with their automatic controls off.
 *
 ****************************************************************************/

static int ov2640_set_exposure(struct ov2640_dev_s *priv, uint8_t gain,
                               uint16_t lines)
{
  int ret;

  ret = ov2640_modreg(priv, OV2640_REG45, OV2640_REG45_AEC_MASK,
                      lines >> 10);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_putreg(priv, OV2640_AEC, (lines >> 2) & 0xff);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_modreg(priv, OV2640_REG04, OV2640_REG04_AEC_MASK,
                      lines & OV2640_REG04_AEC_MASK);
  if (ret < 0)
    {
      return ret;
    }

  return ov2640_putreg(priv, OV2640_GAIN, gain);
}

/****************************************************************************
 * Name: ov2640_reset
 ****************************************************************************/

static int ov2640_reset(struct ov2640_dev_s *priv)
{
  int ret;

  ret = ov2640_putreg(priv, OV2640_BANK, OV2640_BANK_SENSOR);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_putreg(priv, OV2640_COM7, OV2640_COM7_RESET);
  if (ret < 0)
    {
      return ret;
    }

  nxsig_usleep(OV2640_RESET_DELAY_US);
  return OK;
}

/****************************************************************************
 * Name: ov2640_is_available
 ****************************************************************************/

static bool ov2640_is_available(struct imgsensor_s *sensor)
{
  struct ov2640_dev_s *priv = (struct ov2640_dev_s *)sensor;
  uint8_t pid = 0;

  return ov2640_putreg(priv, OV2640_BANK, OV2640_BANK_SENSOR) >= 0 &&
         ov2640_getreg(priv, OV2640_PIDH, &pid) >= 0 &&
         pid == OV2640_PIDH_VALUE;
}

/****************************************************************************
 * Name: ov2640_init
 ****************************************************************************/

static int ov2640_init(struct imgsensor_s *sensor)
{
  struct ov2640_dev_s *priv = (struct ov2640_dev_s *)sensor;
  int ret;

  priv->pixelformat = 0;
  priv->array       = NULL;
  priv->locked      = false;
  priv->active      = true;

  ret = ov2640_reset(priv);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_putregs(priv, g_ov2640_init_regs, nitems(g_ov2640_init_regs));
  if (ret < 0)
    {
      return ret;
    }

  return ov2640_set_array(priv, &g_ov2640_svga);
}

/****************************************************************************
 * Name: ov2640_uninit
 *
 * Description:
 *   Return the sensor to its reset state.  The standby mode of COM2 is not
 *   used: it stops the control interface too, with the data line held low,
 *   and only a power cycle recovers the bus.
 *
 ****************************************************************************/

static int ov2640_uninit(struct imgsensor_s *sensor)
{
  struct ov2640_dev_s *priv = (struct ov2640_dev_s *)sensor;

  priv->active = false;
  return ov2640_reset(priv);
}

/****************************************************************************
 * Name: ov2640_reboot_notify
 *
 * Description:
 *   Return the sensor to its reset state before a reboot.  If its input
 *   clock is left floating during a capture, the sensor can ignore the
 *   register accesses until a power cycle, and the next boot does not find
 *   it.
 *
 ****************************************************************************/

static int ov2640_reboot_notify(struct notifier_block *nb,
                                unsigned long action, void *data)
{
  struct ov2640_dev_s *priv = container_of(nb, struct ov2640_dev_s, nb);

  if (action == SYS_RESTART && priv->active)
    {
      ov2640_reset(priv);
    }

  return OK;
}

/****************************************************************************
 * Name: ov2640_get_driver_name
 ****************************************************************************/

static const char *ov2640_get_driver_name(struct imgsensor_s *sensor)
{
  return "OV2640";
}

/****************************************************************************
 * Name: ov2640_validate_frame_setting
 ****************************************************************************/

static int ov2640_validate_frame_setting(struct imgsensor_s *sensor,
                                         imgsensor_stream_type_t type,
                                         uint8_t nr_datafmts,
                                         imgsensor_format_t *datafmts,
                                         imgsensor_interval_t *interval)
{
  const imgsensor_format_t *fmt = &datafmts[IMGSENSOR_FMT_MAIN];
  uint16_t maxwidth  = OV2640_SVGA_WIDTH;
  uint16_t maxheight = OV2640_SVGA_HEIGHT;
  uint16_t minwidth  = OV2640_MIN_WIDTH;
  uint16_t minheight = OV2640_MIN_HEIGHT;
  uint16_t wstep     = OV2640_SIZE_STEP;
  uint16_t hstep     = OV2640_SIZE_STEP;

  if (nr_datafmts != 1)
    {
      return -ENOTSUP;
    }

  switch (fmt->pixelformat)
    {
      case IMGSENSOR_PIX_FMT_RGB565:
      case IMGSENSOR_PIX_FMT_RGB565X:
      case IMGSENSOR_PIX_FMT_YUYV:
      case IMGSENSOR_PIX_FMT_UYVY:
        break;

      case IMGSENSOR_PIX_FMT_JPEG:
        maxwidth  = OV2640_UXGA_WIDTH;
        maxheight = OV2640_UXGA_HEIGHT;
        minwidth  = OV2640_JPEG_MIN_WIDTH;
        minheight = OV2640_JPEG_MIN_HEIGHT;
        wstep     = OV2640_JPEG_WIDTH_STEP;
        hstep     = OV2640_JPEG_HEIGHT_STEP;
        break;

      default:
        return -EINVAL;
    }

  if (fmt->width < minwidth || fmt->width > maxwidth ||
      fmt->height < minheight || fmt->height > maxheight ||
      fmt->width % wstep != 0 || fmt->height % hstep != 0)
    {
      return -EINVAL;
    }

  return OK;
}

/****************************************************************************
 * Name: ov2640_start_capture
 *
 * Description:
 *   Set the size and the format of the frame, if they changed.  The sensor
 *   sends frames from here on.
 *
 ****************************************************************************/

static int ov2640_start_capture(struct imgsensor_s *sensor,
                                imgsensor_stream_type_t type,
                                uint8_t nr_datafmts,
                                imgsensor_format_t *datafmts,
                                imgsensor_interval_t *interval)
{
  struct ov2640_dev_s *priv = (struct ov2640_dev_s *)sensor;
  const imgsensor_format_t *fmt = &datafmts[IMGSENSOR_FMT_MAIN];
  const struct ov2640_array_s *array = &g_ov2640_svga;
  uint8_t clkrc = 0;
  uint8_t curclk;
  uint8_t mode = 0;
  uint16_t lines = 0;
  uint8_t gain = 0;
  int ret;

  ret = ov2640_validate_frame_setting(sensor, type, nr_datafmts, datafmts,
                                      interval);
  if (ret < 0)
    {
      return ret;
    }

  if (fmt->pixelformat == priv->pixelformat && fmt->width == priv->width &&
      fmt->height == priv->height &&
      (type == IMGSENSOR_STREAM_TYPE_STILL || !priv->locked))
    {
      return OK;
    }

  if (fmt->pixelformat == IMGSENSOR_PIX_FMT_RGB565 ||
      fmt->pixelformat == IMGSENSOR_PIX_FMT_RGB565X)
    {
      mode |= OV2640_IMAGE_MODE_RGB;
    }

  if (fmt->pixelformat == IMGSENSOR_PIX_FMT_RGB565 ||
      fmt->pixelformat == IMGSENSOR_PIX_FMT_UYVY)
    {
      mode |= OV2640_IMAGE_MODE_SWAP;
    }

  if (fmt->pixelformat == IMGSENSOR_PIX_FMT_JPEG)
    {
      mode |= OV2640_IMAGE_MODE_JPEG | OV2640_IMAGE_MODE_HREF;
    }

  if (fmt->width > OV2640_SVGA_WIDTH || fmt->height > OV2640_SVGA_HEIGHT)
    {
      array = &g_ov2640_uxga;
    }

  /* At the full rate the sensor gets one bit wrong in some RGB565 pixels of
   * wide frames, but not in YUV 4:2:2.  Halve its clock for them.
   */

  if ((mode & OV2640_IMAGE_MODE_RGB) != 0 &&
      fmt->width > OV2640_RGB_FULL_RATE_WIDTH)
    {
      clkrc = OV2640_CLKRC_DIV2;
    }

  ret = ov2640_putreg(priv, OV2640_BANK, OV2640_BANK_SENSOR);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_getreg(priv, OV2640_CLKRC, &curclk);
  if (ret < 0)
    {
      return ret;
    }

  /* A new clock or mode of the array makes the automatic exposure start
   * again, which takes about 20 frames.  A picture cannot wait for it: it
   * keeps the clock of the video before it, if it is the slow one, and in a
   * new mode the exposure too, in the line period of that mode.  The video
   * after it turns the automatic exposure on again.
   */

  if (type == IMGSENSOR_STREAM_TYPE_STILL && priv->pixelformat != 0 &&
      curclk == OV2640_CLKRC_DIV2)
    {
      clkrc = curclk;
    }

  if (type == IMGSENSOR_STREAM_TYPE_STILL && priv->pixelformat != 0 &&
      array != priv->array)
    {
      ret = ov2640_get_exposure(priv, &gain, &lines);
      if (ret < 0)
        {
          return ret;
        }

      lines = (uint32_t)lines * array->lines / priv->array->lines;
      ret = ov2640_modreg(priv, OV2640_COM8, OV2640_COM8_AUTO, 0);
      if (ret < 0)
        {
          return ret;
        }

      priv->locked = true;
    }
  else if (priv->locked && (type != IMGSENSOR_STREAM_TYPE_STILL ||
                            priv->pixelformat == 0))
    {
      ret = ov2640_modreg(priv, OV2640_COM8, 0, OV2640_COM8_AUTO);
      if (ret < 0)
        {
          return ret;
        }

      priv->locked = false;
    }

  priv->pixelformat = 0;

  if (clkrc != curclk)
    {
      ret = ov2640_putreg(priv, OV2640_CLKRC, clkrc);
      if (ret < 0)
        {
          return ret;
        }
    }

  ret = ov2640_set_array(priv, array);
  if (ret < 0)
    {
      return ret;
    }

  if ((mode & OV2640_IMAGE_MODE_JPEG) != 0)
    {
      ret = ov2640_putregs(priv, g_ov2640_jpeg_regs,
                           nitems(g_ov2640_jpeg_regs));
      if (ret < 0)
        {
          return ret;
        }
    }

  ret = ov2640_set_frame(priv, mode, fmt->width, fmt->height);
  if (ret < 0)
    {
      return ret;
    }

  if (lines != 0)
    {
      ret = ov2640_set_exposure(priv, gain, lines);
      if (ret < 0)
        {
          return ret;
        }
    }

  priv->pixelformat = fmt->pixelformat;
  priv->width       = fmt->width;
  priv->height      = fmt->height;
  return OK;
}

/****************************************************************************
 * Name: ov2640_stop_capture
 *
 * Description:
 *   The sensor runs until uninit(): the image data driver stops the capture.
 *   This comes from the interrupt handler too, where the I2C is not usable.
 *
 ****************************************************************************/

static int ov2640_stop_capture(struct imgsensor_s *sensor,
                               imgsensor_stream_type_t type)
{
  return OK;
}

/****************************************************************************
 * Name: ov2640_get_supported_value
 ****************************************************************************/

static int ov2640_get_supported_value(struct imgsensor_s *sensor,
                                      uint32_t id,
                                      imgsensor_supported_value_t *value)
{
  switch (id)
    {
      case IMGSENSOR_ID_HFLIP_VIDEO:
      case IMGSENSOR_ID_VFLIP_VIDEO:
      case IMGSENSOR_ID_HFLIP_STILL:
      case IMGSENSOR_ID_VFLIP_STILL:
        value->type = IMGSENSOR_CTRL_TYPE_BOOLEAN;
        break;

      case IMGSENSOR_ID_TEST_PATTERN:
        value->type = IMGSENSOR_CTRL_TYPE_INTEGER;
        break;

      default:
        return -ENOTTY;
    }

  value->u.range.minimum       = 0;
  value->u.range.maximum       = 1;
  value->u.range.step          = 1;
  value->u.range.default_value = 0;
  return OK;
}

/****************************************************************************
 * Name: ov2640_control
 *
 * Description:
 *   Return the register and the bits of a control.
 *
 ****************************************************************************/

static int ov2640_control(uint32_t id, uint8_t *addr, uint8_t *bits)
{
  switch (id)
    {
      case IMGSENSOR_ID_HFLIP_VIDEO:
      case IMGSENSOR_ID_HFLIP_STILL:
        *addr = OV2640_REG04;
        *bits = OV2640_REG04_HFLIP;
        return OK;

      case IMGSENSOR_ID_VFLIP_VIDEO:
      case IMGSENSOR_ID_VFLIP_STILL:
        *addr = OV2640_REG04;
        *bits = OV2640_REG04_VFLIP;
        return OK;

      case IMGSENSOR_ID_TEST_PATTERN:
        *addr = OV2640_COM7;
        *bits = OV2640_COM7_COLORBAR;
        return OK;

      default:
        return -ENOTTY;
    }
}

/****************************************************************************
 * Name: ov2640_get_value
 ****************************************************************************/

static int ov2640_get_value(struct imgsensor_s *sensor, uint32_t id,
                            uint32_t size, imgsensor_value_t *value)
{
  struct ov2640_dev_s *priv = (struct ov2640_dev_s *)sensor;
  uint8_t addr;
  uint8_t bits;
  uint8_t val;
  int ret;

  ret = ov2640_control(id, &addr, &bits);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_putreg(priv, OV2640_BANK, OV2640_BANK_SENSOR);
  if (ret < 0)
    {
      return ret;
    }

  ret = ov2640_getreg(priv, addr, &val);
  if (ret < 0)
    {
      return ret;
    }

  value->value32 = (val & bits) != 0;
  return OK;
}

/****************************************************************************
 * Name: ov2640_set_value
 ****************************************************************************/

static int ov2640_set_value(struct imgsensor_s *sensor, uint32_t id,
                            uint32_t size, imgsensor_value_t value)
{
  struct ov2640_dev_s *priv = (struct ov2640_dev_s *)sensor;
  uint8_t addr;
  uint8_t bits;
  int ret;

  ret = ov2640_control(id, &addr, &bits);
  if (ret < 0)
    {
      return ret;
    }

  return ov2640_modreg(priv, addr, bits, value.value32 != 0 ? bits : 0);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ov2640_sensor_initialize
 *
 * Description:
 *   Return the OV2640 as an image sensor driver.  The board starts the input
 *   clock of the sensor (6 to 24 MHz) and registers the driver with
 *   imgsensor_register().
 *
 * Input Parameters:
 *   i2c - I2C bus of the sensor
 *
 * Returned Value:
 *   The image sensor; NULL on failure.
 *
 ****************************************************************************/

struct imgsensor_s *ov2640_sensor_initialize(struct i2c_master_s *i2c)
{
  struct ov2640_dev_s *priv;

  DEBUGASSERT(i2c != NULL);

  priv = kmm_zalloc(sizeof(struct ov2640_dev_s));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->i2c                     = i2c;
  priv->sensor.ops              = &g_ov2640_ops;
  priv->sensor.fmtdescs         = g_ov2640_fmtdescs;
  priv->sensor.fmtdescs_num     = nitems(g_ov2640_fmtdescs);
  priv->sensor.frmsizes         = g_ov2640_frmsizes;
  priv->sensor.frmsizes_num     = nitems(g_ov2640_frmsizes);
  priv->sensor.frmintervals     = g_ov2640_frmintervals;
  priv->sensor.frmintervals_num = nitems(g_ov2640_frmintervals);

  priv->nb.notifier_call = ov2640_reboot_notify;
  register_reboot_notifier(&priv->nb);

  return &priv->sensor;
}
