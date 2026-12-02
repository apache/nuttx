/****************************************************************************
 * arch/arm/src/stm32n6/stm32_dcmipp.c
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

/* DCMIPP capture interface for raw Bayer MIPI CSI-2 sensors.
 *
 * Pipe1 (the main pipe) gives the video:
 *
 *   CSI-2 VC0 -> black level -> exposure (white balance gains) ->
 *   demosaicing -> colour correction -> decimation -> downsize ->
 *   gamma -> RGB565 pixel packer -> memory
 *
 * With CONFIG_STM32_DCMIPP_PIPE2 pipe2 (the aux pipe) is a capture device
 * of its own, CONFIG_STM32_DCMIPP_PIPE2_DEVPATH.  It takes the output of
 * the colour correction of pipe1 and has a crop, decimation, downsize and
 * gamma of its own:
 *
 *   (pipe1 colour correction) -> decimation -> downsize -> gamma ->
 *   RGB888 or Y8 pixel packer -> memory
 *
 * It has frames only while pipe1 captures, at its rate; the application
 * gives it USERPTR buffers, as the capture framework sizes MMAP ones for
 * 16-bit pixels.  Unless CONFIG_STM32_DCMIPP_PIPE2_CPU, the driver
 * invalidates a buffer in the cache once, when it is given, and not after
 * the frames: an application that reads them with the CPU has to
 * invalidate them first.
 *
 * The raw sensor is not registered with V4L2 directly: the DCMIPP
 * registers an image sensor of its own that reports the RGB565 output
 * formats and sizes, forwards the other controls to the raw sensor and
 * implements V4L2_CID_EXPOSURE_AUTO and V4L2_CID_AUTO_WHITE_BALANCE.
 *
 * A monochrome sensor can also give 8-bit grey (V4L2_PIX_FMT_GREY): the
 * pixel goes through the exposure block and the downsizer to the Y8 pixel
 * packer, without demosaicing and colour conversion.
 *
 * The black level, colour matrix and initial white balance gains come
 * from the board.  The statistics unit averages R, G and B after the
 * demosaicing over the whole frame.  From these means a
 * worker adjusts the sensor exposure time and gain towards a target
 * luminance (CONFIG_STM32_DCMIPP_AE) and the red and blue gains for a grey
 * world (CONFIG_STM32_DCMIPP_AWB).
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <sys/video_controls.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <debug.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/video/video.h>
#include <nuttx/wqueue.h>
#include <nuttx/video/csi_sensor.h>
#include <nuttx/video/imgdata.h>
#include <nuttx/video/imgsensor.h>
#include <nuttx/video/v4l2_cap.h>

#include "arm_internal.h"
#include "chip.h"
#include "hardware/stm32n6xxx_dcmipp.h"
#include "hardware/stm32n6xxx_rcc.h"
#include "stm32_csi.h"
#include "stm32_dcmipp.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Maximum downsize factor; larger reductions use the decimation first */

#define DCMIPP_DSIZE_MAX         8

/* Demosaicing filter strengths: 0, no sensor specific tuning */

#define DCMIPP_DM_PEAK           0
#define DCMIPP_DM_LINEV          0
#define DCMIPP_DM_LINEH          0
#define DCMIPP_DM_EDGE           0

/* Bayer order of a monochrome sensor */

#define DCMIPP_BAYER_MONO        0xff

#if defined(CONFIG_STM32_DCMIPP_AE) || defined(CONFIG_STM32_DCMIPP_AWB)
#  define HAVE_DCMIPP_AUTO
#endif

/* Pipe1 interrupts: the frame start (vertical sync), the frame end and
 * the errors.
 */

#define DCMIPP_P1_ERRS           (DCMIPP_CMINT_ATXERR | DCMIPP_CMINT_P1OVR)
#define DCMIPP_P1_INTS           (DCMIPP_P1_ERRS | DCMIPP_CMINT_P1FRAME | \
                                  DCMIPP_CMINT_P1VSYNC)

/* Pipe2 interrupts; the AXI error is shared with pipe1 */

#define DCMIPP_P2_ERRS           (DCMIPP_CMINT_P2OVR | DCMIPP_CMINT_ATXERR)
#define DCMIPP_P2_INTS           (DCMIPP_P2_ERRS | DCMIPP_CMINT_P2FRAME | \
                                  DCMIPP_CMINT_P2VSYNC)

/* Largest frame width and height of pipe2 */

#define DCMIPP_P2_SIZE_MAX       4094

/* Automatic exposure: dead band around the target (8-bit luminance) and
 * limits of the exposure change in one step (Q8).  The sensor controls,
 * in the order of use: exposure time, analogue gain, digital gain.
 */

#define DCMIPP_AE_TOLERANCE      4
#define DCMIPP_AE_RATIO_MIN      64
#define DCMIPP_AE_RATIO_MAX      1024

#define DCMIPP_AE_EXP            0
#define DCMIPP_AE_AGAIN          1
#define DCMIPP_AE_NCTRLS         3

/* Automatic white balance: gain limits (128 = 1.0), usable green mean
 * (8-bit) and dead band (1/32 of the gain).
 */

#define DCMIPP_AWB_GAIN_MIN      64
#define DCMIPP_AWB_GAIN_MAX      512
#define DCMIPP_AWB_GREEN_MIN     8
#define DCMIPP_AWB_GREEN_MAX     224
#define DCMIPP_AWB_DEADBAND      32

/* Timeout waiting for the end of a capture, in milliseconds */

#define DCMIPP_STOP_TIMEOUT      100

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Buffers of a pipe, oldest first.  The pipe captures continuously while
 * requested; at a frame start it takes the shadowed address and request,
 * and the request for the frame after it is made during the frame.
 */

struct dcmipp_bufq_s
{
  uint32_t ar;                        /* PxPPM0AR1 */
  uint32_t fctcr;                     /* PxFCTCR */
  uint32_t vsync;                     /* Frame start flag in CMSR2 */
  bool cpu;                           /* Frames read by the CPU */
  uintptr_t addr[2];                  /* Buffers given, oldest first */
  uint8_t n;                          /* Number of buffers given */
  bool armed;                         /* addr[active] requested */
  bool late;                          /* Requested after a pending start */
  bool active;                        /* Frame being written to addr[0] */

  /* Buffers without cache lines, when not for the CPU */

  uintptr_t clean[V4L2_REQBUFS_COUNT_MAX];
  uint32_t cleansize[V4L2_REQBUFS_COUNT_MAX];
  uint8_t nclean;
};

struct stm32_dcmipp_s
{
  struct imgdata_s data;              /* Must be first */
  struct imgsensor_s isp;             /* Sensor seen by V4L2 */
  FAR const char *ispname;
  FAR imgsensor_mipi_csi_mode_t *ispmodes; /* Sensor frames as RGB565, Y8 */
  FAR struct v4l2_frmsizeenum *frmsizes;
  FAR struct imgsensor_s *sensor;     /* Raw sensor */
  FAR const struct stm32_dcmipp_config_s *config;
  bool mono;                          /* Monochrome sensor */
  uint8_t nopen;                      /* Open capture devices of the pipes */
  uint16_t srcw;                      /* Raw mode of the capture, the input */
  uint16_t srch;                      /* of both pipes; 0 before the start */
  imgdata_capture_t callback;         /* Frame completion callback */
  FAR void *arg;                      /* Callback argument */
  struct work_s stopwork;             /* Stop requested in the interrupt */
  volatile bool stopping;
  uint8_t stoptype;                   /* Stream type of the deferred stop */
  struct dcmipp_bufq_s q;             /* Buffers of the capture */
  uint32_t framesize;                 /* Bytes in one output frame */
  bool capturing;
  bool csiup;                         /* CSI-2 host started */
  uint8_t csilanes;                   /* Link of the started CSI-2 host */
  uint16_t csirate;
  uint8_t csibpp;
  bool frameerr;                      /* Error in the frame being written */
  uint32_t nvsync;                    /* Frame starts since the last report */
  uint32_t nframes;                   /* Frame ends */
  uint32_t nerrors;                   /* Overruns and AXI errors */
  uint32_t ndropped;                  /* Frames without a buffer requested */
  uint32_t nstarved;                  /* Stops for lack of a buffer */
#ifdef HAVE_DCMIPP_AUTO
  struct work_s work;                 /* Statistics processing */
  uint32_t stat[3];                   /* R, G, B sums / 256 */
  uint32_t statpixels;                /* Pixels in the statistics window */
  uint16_t gain[3];                   /* White balance gains, 128 = 1.0 */
  volatile uint8_t skip;              /* Frames before the next statistics */
  volatile bool busy;                 /* Statistics being processed */
#endif
#ifdef CONFIG_STM32_DCMIPP_AWB
  volatile bool awbauto;              /* V4L2_CID_AUTO_WHITE_BALANCE */
#endif
#ifdef CONFIG_STM32_DCMIPP_AE
  mutex_t aelock;                     /* AE against manual settings */
  volatile bool aeauto;               /* V4L2_CID_EXPOSURE_AUTO is auto */
  bool aectrl[DCMIPP_AE_NCTRLS];      /* Sensor controls available */
  int32_t aemin[DCMIPP_AE_NCTRLS];    /* Their ranges, gains in Q16 */
  int32_t aemax[DCMIPP_AE_NCTRLS];
#endif
};

#ifdef CONFIG_STM32_DCMIPP_PIPE2
/* Pipe2 as a capture device of its own.  It takes the frames that pipe1
 * makes of the sensor, after the ISP, and scales them to any smaller size
 * as RGB888 or Y8, so it only runs while pipe1 streams.
 */

struct stm32_dcmipp_p2_s
{
  struct imgdata_s data;              /* Must be first */
  struct imgsensor_s sensor;          /* Stand-in for the V4L2 framework */
  struct work_s stopwork;             /* Stop requested in the interrupt */
  volatile bool stopping;
  imgdata_capture_t callback;         /* Frame completion callback */
  FAR void *arg;                      /* Callback argument */
  struct dcmipp_bufq_s q;             /* Buffers of the capture */
  uint32_t framesize;                 /* Bytes in one output frame */
  uint32_t pixelformat;               /* Output format of the capture */
  uint16_t width;                     /* Output size of the capture */
  uint16_t height;
  bool capturing;                     /* Started by the framework */
  bool armed;                         /* Programmed and enabled */
  bool frameerr;                      /* Error in the frame being written */
  uint32_t nvsync;                    /* Frame starts since the last report */
  uint32_t nframes;                   /* Frame ends */
  uint32_t nerrors;                   /* Overruns */
  uint32_t ndropped;                  /* Frames without a buffer requested */
  uint32_t nstarved;                  /* Stops for lack of a buffer */
};
#endif

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int dcmipp_init(FAR struct imgdata_s *data);
static int dcmipp_uninit(FAR struct imgdata_s *data);
static int dcmipp_set_buf(FAR struct imgdata_s *data,
                          uint8_t nr_datafmts,
                          FAR imgdata_format_t *datafmts,
                          FAR uint8_t *addr, uint32_t size);
static int dcmipp_validate_frame_setting(FAR struct imgdata_s *data,
                                         uint8_t nr_datafmts,
                                         FAR imgdata_format_t *datafmts,
                                         FAR imgdata_interval_t *interval);
static int dcmipp_start_capture(FAR struct imgdata_s *data,
                                uint8_t nr_datafmts,
                                FAR imgdata_format_t *datafmts,
                                FAR imgdata_interval_t *interval,
                                FAR imgdata_capture_t callback,
                                FAR void *arg);
static int dcmipp_stop_capture(FAR struct imgdata_s *data);

static bool dcmipp_isp_is_available(FAR struct imgsensor_s *sensor);
static int dcmipp_isp_init(FAR struct imgsensor_s *sensor);
static int dcmipp_isp_uninit(FAR struct imgsensor_s *sensor);
static FAR const char *
dcmipp_isp_get_driver_name(FAR struct imgsensor_s *sensor);
static int
dcmipp_isp_validate_frame_setting(FAR struct imgsensor_s *sensor,
                                  imgsensor_stream_type_t type,
                                  uint8_t nr_datafmts,
                                  FAR imgsensor_format_t *fmts,
                                  FAR imgsensor_interval_t *ival);
static int dcmipp_isp_start_capture(FAR struct imgsensor_s *sensor,
                                    imgsensor_stream_type_t type,
                                    uint8_t nr_datafmts,
                                    FAR imgsensor_format_t *fmts,
                                    FAR imgsensor_interval_t *ival);
static int dcmipp_isp_stop_capture(FAR struct imgsensor_s *sensor,
                                   imgsensor_stream_type_t type);
static int
dcmipp_isp_get_supported_value(FAR struct imgsensor_s *sensor,
                               uint32_t id,
                               FAR imgsensor_supported_value_t *val);
static int dcmipp_isp_get_value(FAR struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                FAR imgsensor_value_t *value);
static int dcmipp_isp_set_value(FAR struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                imgsensor_value_t value);

#ifdef CONFIG_STM32_DCMIPP_PIPE2
static int dcmipp_p2_init(FAR struct imgdata_s *data);
static int dcmipp_p2_uninit(FAR struct imgdata_s *data);
static int dcmipp_p2_set_buf(FAR struct imgdata_s *data,
                             uint8_t nr_datafmts,
                             FAR imgdata_format_t *datafmts,
                             FAR uint8_t *addr, uint32_t size);
static int dcmipp_p2_validate_frame_setting(FAR struct imgdata_s *data,
                                            uint8_t nr_datafmts,
                                            FAR imgdata_format_t *datafmts,
                                            FAR imgdata_interval_t *ival);
static int dcmipp_p2_start_capture(FAR struct imgdata_s *data,
                                   uint8_t nr_datafmts,
                                   FAR imgdata_format_t *datafmts,
                                   FAR imgdata_interval_t *interval,
                                   FAR imgdata_capture_t callback,
                                   FAR void *arg);
static int dcmipp_p2_stop_capture(FAR struct imgdata_s *data);

static bool dcmipp_p2_sensor_is_available(FAR struct imgsensor_s *sensor);
static int dcmipp_p2_sensor_init(FAR struct imgsensor_s *sensor);
static int dcmipp_p2_sensor_uninit(FAR struct imgsensor_s *sensor);
static FAR const char *
dcmipp_p2_sensor_get_driver_name(FAR struct imgsensor_s *sensor);
static int
dcmipp_p2_sensor_validate_frame_setting(FAR struct imgsensor_s *sensor,
                                        imgsensor_stream_type_t type,
                                        uint8_t nr_datafmts,
                                        FAR imgsensor_format_t *fmts,
                                        FAR imgsensor_interval_t *ival);
static int dcmipp_p2_sensor_start_capture(FAR struct imgsensor_s *sensor,
                                          imgsensor_stream_type_t type,
                                          uint8_t nr_datafmts,
                                          FAR imgsensor_format_t *fmts,
                                          FAR imgsensor_interval_t *ival);
static int dcmipp_p2_sensor_stop_capture(FAR struct imgsensor_s *sensor,
                                         imgsensor_stream_type_t type);

static void dcmipp_p2_interrupt(uint32_t status);
static void dcmipp_p2_pipe1_started(void);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct imgdata_ops_s g_dcmipp_ops =
{
  .init                   = dcmipp_init,
  .uninit                 = dcmipp_uninit,
  .set_buf                = dcmipp_set_buf,
  .validate_frame_setting = dcmipp_validate_frame_setting,
  .start_capture          = dcmipp_start_capture,
  .stop_capture           = dcmipp_stop_capture,
};

static const struct imgsensor_ops_s g_dcmipp_isp_ops =
{
  .is_available           = dcmipp_isp_is_available,
  .init                   = dcmipp_isp_init,
  .uninit                 = dcmipp_isp_uninit,
  .get_driver_name        = dcmipp_isp_get_driver_name,
  .validate_frame_setting = dcmipp_isp_validate_frame_setting,
  .start_capture          = dcmipp_isp_start_capture,
  .stop_capture           = dcmipp_isp_stop_capture,
  .get_supported_value    = dcmipp_isp_get_supported_value,
  .get_value              = dcmipp_isp_get_value,
  .set_value              = dcmipp_isp_set_value,
};

/* Pipe1 output formats: RGB565 or, from a monochrome sensor, 8-bit grey */

static const struct v4l2_fmtdesc g_dcmipp_fmtdescs[] =
{
  {
    .pixelformat = V4L2_PIX_FMT_RGB565,
    .description = "RGB565",
  },
  {
    .pixelformat = V4L2_PIX_FMT_GREY,
    .description = "Y8",
  },
};

static struct stm32_dcmipp_s g_dcmipp =
{
  .data =
    {
      .ops = &g_dcmipp_ops,
      .max_inflight = 2,
    },
  .q =
    {
      .ar    = STM32_DCMIPP_P1PPM0AR1,
      .fctcr = STM32_DCMIPP_P1FCTCR,
      .vsync = DCMIPP_CMINT_P1VSYNC,
#ifdef CONFIG_STM32_DCMIPP_PIPE1_CPU
      .cpu   = true,
#endif
    },
};

#ifdef CONFIG_STM32_DCMIPP_PIPE2
static const struct imgdata_ops_s g_dcmipp_p2_ops =
{
  .init                   = dcmipp_p2_init,
  .uninit                 = dcmipp_p2_uninit,
  .set_buf                = dcmipp_p2_set_buf,
  .validate_frame_setting = dcmipp_p2_validate_frame_setting,
  .start_capture          = dcmipp_p2_start_capture,
  .stop_capture           = dcmipp_p2_stop_capture,
};

/* The sensor of pipe2 only checks the format: the raw sensor belongs to
 * the pipe1 device, and there are no controls.
 */

static const struct imgsensor_ops_s g_dcmipp_p2_sensor_ops =
{
  .is_available           = dcmipp_p2_sensor_is_available,
  .init                   = dcmipp_p2_sensor_init,
  .uninit                 = dcmipp_p2_sensor_uninit,
  .get_driver_name        = dcmipp_p2_sensor_get_driver_name,
  .validate_frame_setting = dcmipp_p2_sensor_validate_frame_setting,
  .start_capture          = dcmipp_p2_sensor_start_capture,
  .stop_capture           = dcmipp_p2_sensor_stop_capture,
};

/* Pipe2 output formats: 24-bit RGB or, from a monochrome sensor, 8-bit
 * grey.
 */

static const struct v4l2_fmtdesc g_dcmipp_p2_fmtdescs[] =
{
  {
    .pixelformat = V4L2_PIX_FMT_RGB24,
    .description = "RGB24",
  },
  {
    .pixelformat = V4L2_PIX_FMT_BGR24,
    .description = "BGR24",
  },
  {
    .pixelformat = V4L2_PIX_FMT_GREY,
    .description = "Y8",
  },
};

static const struct v4l2_frmsizeenum g_dcmipp_p2_frmsizes[] =
{
  {
    .type = V4L2_FRMSIZE_TYPE_STEPWISE,
    .stepwise =
      {
        .min_width   = 16,
        .max_width   = DCMIPP_P2_SIZE_MAX,
        .step_width  = 1,
        .min_height  = 16,
        .max_height  = DCMIPP_P2_SIZE_MAX,
        .step_height = 1,
      },
  },
};

/* Tells the capture framework to pass the fourcc as it is */

static const imgsensor_mipi_csi_mode_t g_dcmipp_p2_modes[] =
{
  {
    .pixelformat = V4L2_PIX_FMT_RGB24,
    .width       = 256,
    .height      = 256,
    .interval    =
      {
        1, 30
      },
  },
};

static struct stm32_dcmipp_p2_s g_dcmipp2 =
{
  .data =
    {
      .ops = &g_dcmipp_p2_ops,
      .max_inflight = 2,
    },
  .q =
    {
      .ar    = STM32_DCMIPP_P2PPM0AR1,
      .fctcr = STM32_DCMIPP_P2FCTCR,
      .vsync = DCMIPP_CMINT_P2VSYNC,
#ifdef CONFIG_STM32_DCMIPP_PIPE2_CPU
      .cpu   = true,
#endif
    },
};
#endif

#ifdef CONFIG_STM32_DCMIPP_AE
static const uint32_t g_dcmipp_aeids[DCMIPP_AE_NCTRLS] =
{
  IMGSENSOR_ID_EXPOSURE_ABSOLUTE,
  IMGSENSOR_ID_ANALOGUE_GAIN,
  IMGSENSOR_ID_DIGITAL_GAIN
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: dcmipp_gain
 *
 * Description:
 *   Convert a gain (128 = 1.0) to the exposure block shift and multiplier
 *   fields: gain = MULT * 2^SHF / 128 with MULT < 256.
 *
 ****************************************************************************/

static uint32_t dcmipp_gain(uint32_t gain, unsigned int multshift,
                            unsigned int shfshift)
{
  uint32_t shift = 0;

  while (gain >= 256 && shift < 7)
    {
      gain >>= 1;
      shift++;
    }

  return ((gain & 0xff) << multshift) | (shift << shfshift);
}

/****************************************************************************
 * Name: dcmipp_coef
 *
 * Description:
 *   Pack two signed colour conversion coefficients (256 = 1.0).
 *
 ****************************************************************************/

static uint32_t dcmipp_coef(int16_t low, int16_t high)
{
  uint32_t regval;

  regval  = ((uint32_t)low & DCMIPP_P1CC_COEF_MASK) << DCMIPP_P1CC_LOW_SHIFT;
  regval |= ((uint32_t)high & DCMIPP_P1CC_COEF_MASK) <<
            DCMIPP_P1CC_HIGH_SHIFT;
  return regval;
}

/****************************************************************************
 * Name: dcmipp_setwb
 *
 * Description:
 *   Program the white balance gains (128 = 1.0) of the exposure block.
 *
 ****************************************************************************/

static void dcmipp_setwb(FAR const uint16_t *gain)
{
  putreg32(dcmipp_gain(gain[1], DCMIPP_P1EXCR2_MULTG_SHIFT,
                       DCMIPP_P1EXCR2_SHFG_SHIFT) |
           dcmipp_gain(gain[2], DCMIPP_P1EXCR2_MULTB_SHIFT,
                       DCMIPP_P1EXCR2_SHFB_SHIFT),
           STM32_DCMIPP_P1EXCR2);
  putreg32(dcmipp_gain(gain[0], DCMIPP_P1EXCR1_MULTR_SHIFT,
                       DCMIPP_P1EXCR1_SHFR_SHIFT) | DCMIPP_P1EXCR1_ENABLE,
           STM32_DCMIPP_P1EXCR1);
}

/****************************************************************************
 * Name: dcmipp_configisp
 *
 * Description:
 *   Program the static pipe1 image processing.
 *
 ****************************************************************************/

static void dcmipp_configisp(FAR const struct stm32_dcmipp_config_s *cfg,
                             uint8_t bayer)
{
  uint32_t regval;

  /* Black level */

  if (cfg->blacklevel != 0)
    {
      regval = DCMIPP_P1BLCCR_ENABLE |
               ((uint32_t)cfg->blacklevel << DCMIPP_P1BLCCR_BLCR_SHIFT) |
               ((uint32_t)cfg->blacklevel << DCMIPP_P1BLCCR_BLCG_SHIFT) |
               ((uint32_t)cfg->blacklevel << DCMIPP_P1BLCCR_BLCB_SHIFT);
    }
  else
    {
      regval = 0;
    }

  putreg32(regval, STM32_DCMIPP_P1BLCCR);

  /* Demosaicing */

  putreg32(DCMIPP_P1DMCR_ENABLE |
           ((uint32_t)bayer << DCMIPP_P1DMCR_TYPE_SHIFT) |
           (DCMIPP_DM_PEAK << DCMIPP_P1DMCR_PEAK_SHIFT) |
           (DCMIPP_DM_LINEV << DCMIPP_P1DMCR_LINEV_SHIFT) |
           (DCMIPP_DM_LINEH << DCMIPP_P1DMCR_LINEH_SHIFT) |
           ((uint32_t)DCMIPP_DM_EDGE << DCMIPP_P1DMCR_EDGE_SHIFT),
           STM32_DCMIPP_P1DMCR);

  /* Colour correction matrix, no offsets and no clamping */

  putreg32(dcmipp_coef(cfg->ccm[0][0], cfg->ccm[0][1]),
           STM32_DCMIPP_P1CCRR1);
  putreg32(dcmipp_coef(cfg->ccm[0][2], 0), STM32_DCMIPP_P1CCRR2);
  putreg32(dcmipp_coef(cfg->ccm[1][0], cfg->ccm[1][1]),
           STM32_DCMIPP_P1CCGR1);
  putreg32(dcmipp_coef(cfg->ccm[1][2], 0), STM32_DCMIPP_P1CCGR2);
  putreg32(dcmipp_coef(cfg->ccm[2][0], cfg->ccm[2][1]),
           STM32_DCMIPP_P1CCBR1);
  putreg32(dcmipp_coef(cfg->ccm[2][2], 0), STM32_DCMIPP_P1CCBR2);
  putreg32(DCMIPP_P1CCCR_ENABLE, STM32_DCMIPP_P1CCCR);

  /* Gamma */

  putreg32(cfg->gamma ? DCMIPP_P1GMCR_ENABLE : 0, STM32_DCMIPP_P1GMCR);
}

#ifdef HAVE_DCMIPP_AUTO
/****************************************************************************
 * Name: dcmipp_configstats
 *
 * Description:
 *   Average R, G and B after the demosaicing over the whole sensor frame
 *   (average metering).  The 24-bit sums / 256 hold a full 5 MP frame.
 *
 ****************************************************************************/

static void dcmipp_configstats(FAR struct stm32_dcmipp_s *priv,
                               uint32_t width, uint32_t height)
{
  width  &= ~1;
  height &= ~1;

  putreg32(0, STM32_DCMIPP_P1STSTR);
  putreg32((width << DCMIPP_P1STSZR_HSIZE_SHIFT) |
           (height << DCMIPP_P1STSZR_VSIZE_SHIFT) | DCMIPP_P1STSZR_CROPEN,
           STM32_DCMIPP_P1STSZR);

  putreg32(DCMIPP_P1STCR_ENABLE | DCMIPP_P1STCR_SRC_POSTR |
           DCMIPP_P1STCR_AVER_ALL, STM32_DCMIPP_P1ST1CR);
  putreg32(DCMIPP_P1STCR_ENABLE | DCMIPP_P1STCR_SRC_POSTG |
           DCMIPP_P1STCR_AVER_ALL, STM32_DCMIPP_P1ST2CR);
  putreg32(DCMIPP_P1STCR_ENABLE | DCMIPP_P1STCR_SRC_POSTB |
           DCMIPP_P1STCR_AVER_ALL, STM32_DCMIPP_P1ST3CR);

  priv->statpixels = width * height;
}
#endif

#ifdef CONFIG_STM32_DCMIPP_AE
/****************************************************************************
 * Name: dcmipp_aetotal
 *
 * Description:
 *   Exposure time times the linear sensor gains, Q8.
 *
 ****************************************************************************/

static uint64_t dcmipp_aetotal(FAR struct stm32_dcmipp_s *priv,
                               FAR const int32_t *val)
{
  uint64_t total;
  int i;

  total = (uint64_t)MIN(MAX(val[DCMIPP_AE_EXP], priv->aemin[DCMIPP_AE_EXP]),
                        priv->aemax[DCMIPP_AE_EXP]) << 8;

  for (i = DCMIPP_AE_AGAIN; i < DCMIPP_AE_NCTRLS; i++)
    {
      if (priv->aectrl[i])
        {
          total = (total * MIN(MAX(val[i], priv->aemin[i]),
                               priv->aemax[i])) >> 16;
        }
    }

  return total;
}

/****************************************************************************
 * Name: dcmipp_aesplit
 *
 * Description:
 *   Split an exposure time times gain product (Q8) into the sensor
 *   settings: the exposure time first, then the analogue gain, and the
 *   digital gain only beyond it, as it adds more noise.
 *
 ****************************************************************************/

static void dcmipp_aesplit(FAR struct stm32_dcmipp_s *priv, uint64_t total,
                           FAR int32_t *val)
{
  uint64_t base;
  uint64_t g;
  int i;

  for (i = DCMIPP_AE_AGAIN; i < DCMIPP_AE_NCTRLS; i++)
    {
      val[i] = priv->aemin[i];
    }

  val[DCMIPP_AE_EXP] = priv->aemax[DCMIPP_AE_EXP];
  base = dcmipp_aetotal(priv, val);

  if (total <= base)
    {
      val[DCMIPP_AE_EXP] =
        MIN(MAX((int32_t)((total * val[DCMIPP_AE_EXP] + base / 2) / base),
                priv->aemin[DCMIPP_AE_EXP]),
            priv->aemax[DCMIPP_AE_EXP]);
      return;
    }

  /* Gain over the minimum gains at the longest exposure time, Q16 */

  g = (total << 16) / base;

  for (i = DCMIPP_AE_AGAIN; i < DCMIPP_AE_NCTRLS; i++)
    {
      if (priv->aectrl[i])
        {
          val[i] = MIN(((uint64_t)priv->aemin[i] * g) >> 16,
                       (uint64_t)priv->aemax[i]);
          g      = g * priv->aemin[i] / val[i];
        }
    }
}

/****************************************************************************
 * Name: dcmipp_aeset
 *
 * Description:
 *   Set the sensor controls that differ from the current values and read
 *   back the values the sensor took.  False if none changed.
 *
 ****************************************************************************/

static bool dcmipp_aeset(FAR struct stm32_dcmipp_s *priv, FAR int32_t *cur,
                         FAR const int32_t *val)
{
  imgsensor_value_t v;
  bool changed = false;
  int i;

  for (i = 0; i < DCMIPP_AE_NCTRLS; i++)
    {
      if (!priv->aectrl[i] || val[i] == cur[i])
        {
          continue;
        }

      v.value32 = val[i];
      IMGSENSOR_SET_VALUE(priv->sensor, g_dcmipp_aeids[i], sizeof(int32_t),
                          v);
      if (IMGSENSOR_GET_VALUE(priv->sensor, g_dcmipp_aeids[i],
                              sizeof(int32_t), &v) >= 0 &&
          v.value32 != cur[i])
        {
          cur[i]  = v.value32;
          changed = true;
        }
    }

  return changed;
}

/****************************************************************************
 * Name: dcmipp_ae
 *
 * Description:
 *   Move the sensor exposure half way to the one giving the target mean
 *   luminance.  Nothing changes inside the dead band.
 *
 ****************************************************************************/

static void dcmipp_ae(FAR struct stm32_dcmipp_s *priv,
                      FAR const uint32_t *avg)
{
  imgsensor_value_t v;
  uint32_t target = CONFIG_STM32_DCMIPP_AE_TARGET << 8;
  int32_t cur[DCMIPP_AE_NCTRLS];
  int32_t val[DCMIPP_AE_NCTRLS];
  uint64_t total;
  uint32_t ratio;
  uint32_t lum;
  int i;

  if (!priv->aectrl[DCMIPP_AE_EXP])
    {
      return;
    }

  /* BT.601 luminance of the means, 1/256 units */

  lum = (77 * avg[0] + 150 * avg[1] + 29 * avg[2]) >> 8;
  if (abs((int32_t)lum - (int32_t)target) <= (DCMIPP_AE_TOLERANCE << 8))
    {
      return;
    }

  for (i = 0; i < DCMIPP_AE_NCTRLS; i++)
    {
      cur[i] = 0;
      if (priv->aectrl[i])
        {
          if (IMGSENSOR_GET_VALUE(priv->sensor, g_dcmipp_aeids[i],
                                  sizeof(int32_t), &v) < 0)
            {
              return;
            }

          cur[i] = v.value32;
        }
    }

  /* Exposure ratio towards the target (Q8), limited.  Take half of it, or
   * all of it when half does not change the sensor settings.
   */

  ratio = lum > 0 ? (target << 8) / lum : DCMIPP_AE_RATIO_MAX;
  ratio = MIN(MAX(ratio, DCMIPP_AE_RATIO_MIN), DCMIPP_AE_RATIO_MAX);
  total = dcmipp_aetotal(priv, cur);

  dcmipp_aesplit(priv, (total * ((ratio + 256) / 2)) >> 8, val);
  if (!dcmipp_aeset(priv, cur, val))
    {
      dcmipp_aesplit(priv, (total * ratio) >> 8, val);
      dcmipp_aeset(priv, cur, val);
    }
}
#endif

#ifdef CONFIG_STM32_DCMIPP_AWB
/****************************************************************************
 * Name: dcmipp_awb
 *
 * Description:
 *   Grey world white balance: move the red and blue gains half way to the
 *   ones matching the red and blue means to the green one.  Dark and
 *   saturated frames are skipped.
 *
 ****************************************************************************/

static void dcmipp_awb(FAR struct stm32_dcmipp_s *priv,
                       FAR const uint32_t *avg)
{
  bool update = false;
  uint32_t target;
  uint32_t gain;
  int i;

  if (avg[1] < (DCMIPP_AWB_GREEN_MIN << 8) ||
      avg[1] > (DCMIPP_AWB_GREEN_MAX << 8))
    {
      return;
    }

  for (i = 0; i < 3; i += 2)
    {
      gain   = priv->gain[i];
      target = avg[i] > 0 ? gain * avg[1] / avg[i] : DCMIPP_AWB_GAIN_MAX;

      if (abs((int32_t)target - (int32_t)gain) * DCMIPP_AWB_DEADBAND <=
          gain)
        {
          continue;
        }

      gain = MIN(MAX((gain + target) / 2, DCMIPP_AWB_GAIN_MIN),
                 DCMIPP_AWB_GAIN_MAX);
      if (gain != priv->gain[i])
        {
          priv->gain[i] = gain;
          update        = true;
        }
    }

  if (update)
    {
      dcmipp_setwb(priv->gain);
    }
}
#endif

#ifdef HAVE_DCMIPP_AUTO
/****************************************************************************
 * Name: dcmipp_worker
 *
 * Description:
 *   Run the automatic exposure and white balance on the latest statistics.
 *
 ****************************************************************************/

static void dcmipp_worker(FAR void *arg)
{
  FAR struct stm32_dcmipp_s *priv = arg;
  uint32_t avg[3];
  int i;

  if (priv->capturing && priv->statpixels > 0)
    {
      /* Means of the 8-bit components, 1/256 units */

      for (i = 0; i < 3; i++)
        {
          avg[i] = ((uint64_t)priv->stat[i] << 16) / priv->statpixels;
        }

#ifdef CONFIG_STM32_DCMIPP_AE
      nxmutex_lock(&priv->aelock);
      if (priv->aeauto)
        {
          dcmipp_ae(priv, avg);
        }

      nxmutex_unlock(&priv->aelock);
#endif
#ifdef CONFIG_STM32_DCMIPP_AWB
      if (priv->awbauto)
        {
          dcmipp_awb(priv, avg);
        }
#endif
    }

  /* Wait for frames with the new settings */

  priv->skip = CONFIG_STM32_DCMIPP_ISP_INTERVAL;
  priv->busy = false;
}

/****************************************************************************
 * Name: dcmipp_stats
 *
 * Description:
 *   Latch the statistics of the previous frame at the vertical sync and
 *   defer their processing to the worker.
 *
 ****************************************************************************/

static void dcmipp_stats(FAR struct stm32_dcmipp_s *priv)
{
  if (priv->skip > 0)
    {
      priv->skip--;
      return;
    }

  if (priv->busy)
    {
      return;
    }

  priv->stat[0] = getreg32(STM32_DCMIPP_P1ST1SR) & DCMIPP_P1STSR_ACCU_MASK;
  priv->stat[1] = getreg32(STM32_DCMIPP_P1ST2SR) & DCMIPP_P1STSR_ACCU_MASK;
  priv->stat[2] = getreg32(STM32_DCMIPP_P1ST3SR) & DCMIPP_P1STSR_ACCU_MASK;
  priv->busy    = true;

  work_queue(LPWORK, &priv->work, dcmipp_worker, priv, 0);
}

/****************************************************************************
 * Name: dcmipp_autostart
 *
 * Description:
 *   Prepare the automatic exposure and white balance for a new capture.
 *
 ****************************************************************************/

static void dcmipp_autostart(FAR struct stm32_dcmipp_s *priv)
{
#ifdef CONFIG_STM32_DCMIPP_AE
  imgsensor_supported_value_t val;
  int i;

  /* Take the exposure time and gain ranges from the sensor */

  for (i = 0; i < DCMIPP_AE_NCTRLS; i++)
    {
      priv->aectrl[i] = priv->sensor != NULL &&
                        IMGSENSOR_GET_SUPPORTED_VALUE(priv->sensor,
                                                      g_dcmipp_aeids[i],
                                                      &val) >= 0 &&
                        val.u.range.maximum > val.u.range.minimum;
      if (priv->aectrl[i])
        {
          priv->aemin[i] = MAX(val.u.range.minimum, 1);
          priv->aemax[i] = val.u.range.maximum;
        }
    }
#endif

  /* The first frames come from the pipe start */

  priv->skip = CONFIG_STM32_DCMIPP_ISP_INTERVAL;
}
#endif

/****************************************************************************
 * Name: dcmipp_configscaler
 *
 * Description:
 *   Scale the sensor frame to the output size: crop its centre to the
 *   output aspect ratio, then decimate by powers of two until the
 *   remaining ratio fits the downsizer.  The offset is that of the pipe
 *   registers from pipe1: 0 or STM32_DCMIPP_PIPE2_OFFSET.
 *
 ****************************************************************************/

static void dcmipp_configscaler(uint32_t off, uint32_t srcw, uint32_t srch,
                                uint32_t width, uint32_t height)
{
  uint32_t hdec = 0;
  uint32_t vdec = 0;
  uint32_t hstart = 0;
  uint32_t vstart = 0;
  uint32_t hratio;
  uint32_t vratio;
  uint32_t hdiv;
  uint32_t vdiv;

  /* The crop also keeps extra lines or columns sent by the sensor out of
   * the memory.
   */

  if (srcw * height > width * srch)
    {
      hstart = (srcw - srch * width / height) / 2;
      srcw   = srch * width / height;
    }
  else
    {
      vstart = (srch - srcw * height / width) / 2;
      srch   = srcw * height / width;
    }

  putreg32((hstart << DCMIPP_P1CRSTR_HSTART_SHIFT) |
           (vstart << DCMIPP_P1CRSTR_VSTART_SHIFT),
           STM32_DCMIPP_P1CRSTR + off);
  putreg32((srcw << DCMIPP_P1CRSZR_HSIZE_SHIFT) |
           (srch << DCMIPP_P1CRSZR_VSIZE_SHIFT) | DCMIPP_P1CRSZR_ENABLE,
           STM32_DCMIPP_P1CRSZR + off);

  while (width * DCMIPP_DSIZE_MAX < srcw && hdec < 3)
    {
      hdec++;
      srcw /= 2;
    }

  while (height * DCMIPP_DSIZE_MAX < srch && vdec < 3)
    {
      vdec++;
      srch /= 2;
    }

  if (hdec != 0 || vdec != 0)
    {
      putreg32(DCMIPP_P1DCCR_ENABLE | DCMIPP_P1DCCR_HDEC(hdec) |
               DCMIPP_P1DCCR_VDEC(vdec), STM32_DCMIPP_P1DCCR + off);
    }
  else
    {
      putreg32(0, STM32_DCMIPP_P1DCCR + off);
    }

  if (srcw == width && srch == height)
    {
      putreg32(0, STM32_DCMIPP_P1DSCR + off);
      return;
    }

  /* Ratio: 8192 * src / dst; division factor: 1024 * dst / src */

  hratio = MIN(srcw * 8192 / width, 65535);
  vratio = MIN(srch * 8192 / height, 65535);
  hdiv   = MIN(width * 1024 / srcw, 1023);
  vdiv   = MIN(height * 1024 / srch, 1023);

  putreg32((hratio << DCMIPP_P1DSRTIOR_HRATIO_SHIFT) |
           (vratio << DCMIPP_P1DSRTIOR_VRATIO_SHIFT),
           STM32_DCMIPP_P1DSRTIOR + off);
  putreg32((width << DCMIPP_P1DSSZR_HSIZE_SHIFT) |
           (height << DCMIPP_P1DSSZR_VSIZE_SHIFT),
           STM32_DCMIPP_P1DSSZR + off);
  putreg32(DCMIPP_P1DSCR_ENABLE | (hdiv << DCMIPP_P1DSCR_HDIV_SHIFT) |
           (vdiv << DCMIPP_P1DSCR_VDIV_SHIFT), STM32_DCMIPP_P1DSCR + off);
}

/****************************************************************************
 * Name: dcmipp_disablepipe
 *
 * Description:
 *   Let the frame being captured end, then disable pipe1.
 *
 ****************************************************************************/

static void dcmipp_disablepipe(void)
{
  int i;

  for (i = 0; i < DCMIPP_STOP_TIMEOUT; i++)
    {
      if ((getreg32(STM32_DCMIPP_CMSR1) & DCMIPP_CMSR1_P1CPTACT) == 0)
        {
          break;
        }

      nxsig_usleep(1000);
    }

  modifyreg32(STM32_DCMIPP_P1FSCR, DCMIPP_P1FSCR_PIPEN, 0);
}

/****************************************************************************
 * Name: dcmipp_stopwork
 *
 * Description:
 *   Finish a stop requested from the frame interrupt.
 *
 ****************************************************************************/

static void dcmipp_stopwork(FAR void *arg)
{
  FAR struct stm32_dcmipp_s *priv = arg;

  dcmipp_disablepipe();
  IMGSENSOR_STOP_CAPTURE(priv->sensor, priv->stoptype);
  priv->stopping = false;
}

/****************************************************************************
 * Name: dcmipp_flushstop
 *
 * Description:
 *   Complete a deferred stop that has not run yet.
 *
 ****************************************************************************/

static void dcmipp_flushstop(FAR struct stm32_dcmipp_s *priv)
{
  work_cancel_sync(LPWORK, &priv->stopwork);
  if (priv->stopping)
    {
      dcmipp_stopwork(priv);
    }
}

/****************************************************************************
 * Name: dcmipp_qreset
 ****************************************************************************/

static void dcmipp_qreset(FAR struct dcmipp_bufq_s *q)
{
  q->n      = 0;
  q->armed  = false;
  q->late   = false;
  q->active = false;
}

/****************************************************************************
 * Name: dcmipp_qarm
 *
 * Description:
 *   Request the next frame into the first buffer not being written, unless
 *   a request is pending.  A frame start already flagged came before the
 *   request, and does not take it.
 *
 ****************************************************************************/

static void dcmipp_qarm(FAR struct dcmipp_bufq_s *q)
{
  uint8_t next = q->active ? 1 : 0;

  if (!q->armed && q->n > next)
    {
      q->late = (getreg32(STM32_DCMIPP_CMSR2) & q->vsync) != 0;
      putreg32(q->addr[next], q->ar);
      modifyreg32(q->fctcr, 0, DCMIPP_P1FCTCR_CPTREQ);
      q->armed = true;
    }
}

/****************************************************************************
 * Name: dcmipp_qadd
 *
 * Description:
 *   Add a buffer from set_buf().  During the capture it may come from the
 *   completion callback or from a buffer queued by the application.
 *
 ****************************************************************************/

static int dcmipp_qadd(FAR struct dcmipp_bufq_s *q, uintptr_t addr,
                       bool capturing)
{
  if (q->n >= nitems(q->addr))
    {
      return -EBUSY;
    }

  q->addr[q->n++] = addr;
  if (capturing)
    {
      dcmipp_qarm(q);
    }

  return OK;
}

/****************************************************************************
 * Name: dcmipp_qstart
 *
 * Description:
 *   At a frame start, with no frame being written: true if the frame goes
 *   to addr[0].  @p armed and @p late are the request state at the entry of
 *   the interrupt: a request made while handling it came after this start.
 *   The frame after this one is then requested, or the capture stops after
 *   it; either has the whole frame period.
 *
 ****************************************************************************/

static bool dcmipp_qstart(FAR struct dcmipp_bufq_s *q, bool armed,
                          bool late)
{
  if (!armed)
    {
      return false;
    }

  if (late)
    {
      q->late = false;
      return false;
    }

  q->armed  = false;
  q->active = true;
  modifyreg32(q->fctcr, DCMIPP_P1FCTCR_CPTREQ, 0);
  dcmipp_qarm(q);
  return true;
}

/****************************************************************************
 * Name: dcmipp_qprepare
 *
 * Description:
 *   No dirty line of a buffer may be evicted over its frame.  A buffer for
 *   the CPU is invalidated each time it is given, as the CPU may have
 *   written it; one for another bus master only the first time.
 *
 ****************************************************************************/

static void dcmipp_qprepare(FAR struct dcmipp_bufq_s *q, uintptr_t addr,
                            uint32_t size)
{
  unsigned int i;

  if (!q->cpu)
    {
      for (i = 0; i < nitems(q->clean); i++)
        {
          if (q->clean[i] == addr && q->cleansize[i] >= size)
            {
              return;
            }
        }

      i = q->nclean++ % nitems(q->clean);
      q->clean[i]     = addr;
      q->cleansize[i] = size;
    }

  up_invalidate_dcache(addr, addr + size);
}

/****************************************************************************
 * Name: dcmipp_qdone
 *
 * Description:
 *   The frame in addr[0] has ended, or was lost.
 *
 ****************************************************************************/

static void dcmipp_qdone(FAR struct dcmipp_bufq_s *q, uint32_t size)
{
  /* Drop the lines the CPU may have fetched during the transfer */

  if (q->cpu)
    {
      up_invalidate_dcache(q->addr[0], q->addr[0] + size);
    }

  q->addr[0] = q->addr[1];
  q->n--;
  q->active = false;
}

/****************************************************************************
 * Name: dcmipp_complete
 *
 * Description:
 *   Hand a frame to the capture framework.  Its callback gives the next
 *   buffer with set_buf() or stops the capture.
 *
 ****************************************************************************/

static void dcmipp_complete(FAR struct stm32_dcmipp_s *priv, bool err)
{
  struct timespec ts;
  struct timeval tv;

  if (priv->callback == NULL)
    {
      return;
    }

  clock_systime_timespec(&ts);
  tv.tv_sec  = ts.tv_sec;
  tv.tv_usec = ts.tv_nsec / 1000;

  priv->callback(err ? EIO : 0, err ? 0 : priv->framesize, &tv, priv->arg);
}

/****************************************************************************
 * Name: dcmipp_done
 *
 * Description:
 *   The frame in the oldest buffer has ended, or is @p lost.  The callback
 *   may give another buffer with set_buf() or stop the capture.
 *
 ****************************************************************************/

static void dcmipp_done(FAR struct stm32_dcmipp_s *priv, bool lost)
{
  uintptr_t written;
  bool err = lost || priv->frameerr;

  if (!lost)
    {
      priv->nframes++;

      /* The pipe tells which buffer it wrote last */

      written = getreg32(STM32_DCMIPP_P1STM0AR);
      if (written != priv->q.addr[0])
        {
          verr("ERROR: DCMIPP frame in %08lx, expected %08lx\n",
               (unsigned long)written, (unsigned long)priv->q.addr[0]);
          err = true;
        }

      if (stm32_csi_errors())
        {
          err = true;
        }
    }

  dcmipp_qdone(&priv->q, priv->framesize);
  dcmipp_complete(priv, err);
}

/****************************************************************************
 * Name: dcmipp_interrupt
 *
 * Description:
 *   Each frame is requested during the frame before it (see
 *   dcmipp_qstart()), so a buffer has a whole frame period to be given
 *   after the frame before it has begun.  A frame that finds no request is
 *   not captured, so the DCMIPP never writes a buffer handed back to the
 *   application.
 *
 ****************************************************************************/

static int dcmipp_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct stm32_dcmipp_s *priv = arg;
  bool armed = priv->q.armed;
  bool late = priv->q.late;
  uint32_t status;

  status = getreg32(STM32_DCMIPP_CMSR2) & getreg32(STM32_DCMIPP_CMIER);
  putreg32(status, STM32_DCMIPP_CMFCR);

  if ((status & DCMIPP_P1_ERRS) != 0)
    {
      priv->frameerr = true;
      priv->nerrors++;
      verr("ERROR: DCMIPP %s\n", (status & DCMIPP_CMINT_ATXERR) != 0 ?
           "AXI transfer error" : "pipe1 overrun");
    }

  if ((status & DCMIPP_CMINT_P1VSYNC) != 0)
    {
      priv->nvsync++;
    }

#ifdef HAVE_DCMIPP_AUTO
  if ((status & DCMIPP_CMINT_P1VSYNC) != 0 && priv->capturing &&
      !priv->mono)
    {
      dcmipp_stats(priv);
    }
#endif

  /* The frame end in this status precedes the frame start */

  if ((status & DCMIPP_CMINT_P1FRAME) != 0 && priv->capturing &&
      priv->q.active)
    {
      dcmipp_done(priv, false);
    }

  if ((status & DCMIPP_CMINT_P1VSYNC) != 0 && priv->capturing)
    {
      /* A frame without frame end until the next start is lost */

      if (priv->q.active)
        {
          dcmipp_done(priv, true);
        }

      if (priv->capturing && dcmipp_qstart(&priv->q, armed, late))
        {
          priv->frameerr = false;

          /* Drop the CSI-2 errors seen before this frame */

          stm32_csi_errors();
        }
      else if (priv->capturing)
        {
          priv->ndropped++;
        }
    }

#ifdef CONFIG_STM32_DCMIPP_PIPE2
  if ((status & DCMIPP_P2_INTS) != 0)
    {
      dcmipp_p2_interrupt(status);
    }
#endif

  return OK;
}

/****************************************************************************
 * Name: dcmipp_rawfmt
 *
 * Description:
 *   Bayer order and bits per pixel of a raw sensor fourcc.  A monochrome
 *   fourcc has the order DCMIPP_BAYER_MONO.
 *
 ****************************************************************************/

static int dcmipp_rawfmt(uint32_t fourcc, FAR uint8_t *bayer,
                         FAR uint8_t *bpp)
{
  switch (fourcc)
    {
      case V4L2_PIX_FMT_GREY:
      case V4L2_PIX_FMT_Y10:
      case V4L2_PIX_FMT_Y12:
        *bayer = DCMIPP_BAYER_MONO;
        break;
      case V4L2_PIX_FMT_SRGGB8:
      case V4L2_PIX_FMT_SRGGB10:
      case V4L2_PIX_FMT_SRGGB12:
        *bayer = STM32_DCMIPP_BAYER_RGGB;
        break;

      case V4L2_PIX_FMT_SGRBG8:
      case V4L2_PIX_FMT_SGRBG10:
      case V4L2_PIX_FMT_SGRBG12:
        *bayer = STM32_DCMIPP_BAYER_GRBG;
        break;

      case V4L2_PIX_FMT_SGBRG8:
      case V4L2_PIX_FMT_SGBRG10:
      case V4L2_PIX_FMT_SGBRG12:
        *bayer = STM32_DCMIPP_BAYER_GBRG;
        break;

      case V4L2_PIX_FMT_SBGGR8:
      case V4L2_PIX_FMT_SBGGR10:
      case V4L2_PIX_FMT_SBGGR12:
        *bayer = STM32_DCMIPP_BAYER_BGGR;
        break;

      default:
        return -ENOTSUP;
    }

  switch (fourcc)
    {
      case V4L2_PIX_FMT_SRGGB8:
      case V4L2_PIX_FMT_SGRBG8:
      case V4L2_PIX_FMT_SGBRG8:
      case V4L2_PIX_FMT_SBGGR8:
      case V4L2_PIX_FMT_GREY:
        *bpp = 8;
        break;

      case V4L2_PIX_FMT_SRGGB10:
      case V4L2_PIX_FMT_SGRBG10:
      case V4L2_PIX_FMT_SGBRG10:
      case V4L2_PIX_FMT_SBGGR10:
      case V4L2_PIX_FMT_Y10:
        *bpp = 10;
        break;

      default:
        *bpp = 12;
        break;
    }

  return OK;
}

/****************************************************************************
 * Name: dcmipp_findmode
 *
 * Description:
 *   The smallest raw sensor mode that holds an output size and that the
 *   pipe can scale to it, or NULL.
 *
 ****************************************************************************/

static FAR const imgsensor_mipi_csi_mode_t *
dcmipp_findmode(FAR struct stm32_dcmipp_s *priv, uint32_t width,
                uint32_t height)
{
  FAR const imgsensor_mipi_csi_mode_t *best = NULL;
  FAR const imgsensor_mipi_csi_mode_t *m;
  uint8_t bayer;
  uint8_t bpp;
  size_t i;

  for (i = 0; i < priv->sensor->mipi_csi_modes_num; i++)
    {
      m = &priv->sensor->mipi_csi_modes[i];

      /* At most 1/64 of the sensor size (1/8 decimation and 1/8 downsize) */

      if (dcmipp_rawfmt(m->pixelformat, &bayer, &bpp) == OK &&
          m->width >= width && m->height >= height &&
          width * 64 >= m->width && height * 64 >= m->height &&
          (best == NULL ||
           (uint32_t)m->width * m->height <
           (uint32_t)best->width * best->height))
        {
          best = m;
        }
    }

  return best;
}

/****************************************************************************
 * Name: dcmipp_bypp
 *
 * Description:
 *   Bytes per pixel of an output format.
 *
 ****************************************************************************/

static uint32_t dcmipp_bypp(uint32_t pixelformat)
{
  return pixelformat == V4L2_PIX_FMT_GREY ? 1 : 2;
}

/****************************************************************************
 * Name: dcmipp_selectmode
 *
 * Description:
 *   The raw sensor mode that delivers an output format and size, or NULL.
 *   RGB565, and Y8 from a monochrome sensor, are any size that pipe1 can
 *   scale to.
 *
 ****************************************************************************/

static FAR const imgsensor_mipi_csi_mode_t *
dcmipp_selectmode(FAR struct stm32_dcmipp_s *priv, uint32_t pixelformat,
                  uint32_t width, uint32_t height)
{
  if (pixelformat == V4L2_PIX_FMT_RGB565 ||
      (pixelformat == V4L2_PIX_FMT_GREY && priv->mono))
    {
      return dcmipp_findmode(priv, width, height);
    }

  return NULL;
}

/****************************************************************************
 * Name: dcmipp_configgrey
 *
 * Description:
 *   Program the pipe1 image processing for a monochrome sensor: no black
 *   level and no demosaicing.  The pixel is on the green (Y) lane and the
 *   colour matrix copies it to red and blue, which gives grey RGB.
 *
 ****************************************************************************/

static void dcmipp_configgrey(FAR const struct stm32_dcmipp_config_s *cfg)
{
  putreg32(0, STM32_DCMIPP_P1BLCCR);
  putreg32(0, STM32_DCMIPP_P1DMCR);

  putreg32(dcmipp_coef(0, 256), STM32_DCMIPP_P1CCRR1);
  putreg32(dcmipp_coef(0, 0), STM32_DCMIPP_P1CCRR2);
  putreg32(dcmipp_coef(0, 256), STM32_DCMIPP_P1CCGR1);
  putreg32(dcmipp_coef(0, 0), STM32_DCMIPP_P1CCGR2);
  putreg32(dcmipp_coef(0, 256), STM32_DCMIPP_P1CCBR1);
  putreg32(dcmipp_coef(0, 0), STM32_DCMIPP_P1CCBR2);
  putreg32(DCMIPP_P1CCCR_ENABLE, STM32_DCMIPP_P1CCCR);

  putreg32(cfg->gamma ? DCMIPP_P1GMCR_ENABLE : 0, STM32_DCMIPP_P1GMCR);
}

/****************************************************************************
 * Name: dcmipp_configlink
 *
 * Description:
 *   Set up pipe1 and the CSI-2 host for a raw sensor mode and its link.
 *
 ****************************************************************************/

static int dcmipp_configlink(FAR struct stm32_dcmipp_s *priv,
                             FAR const imgsensor_mipi_csi_mode_t *mode,
                             FAR const imgsensor_mipi_csi_cfg_t *csi)
{
  uint8_t bayer;
  uint8_t bpp;
  int ret;

  ret = dcmipp_rawfmt(mode->pixelformat, &bayer, &bpp);
  if (ret < 0)
    {
      return ret;
    }

  /* Pipe1 takes the raw data type of virtual channel 0 */

  putreg32(DCMIPP_P1FSCR_DTIDA(DCMIPP_DT_RAW8 + (bpp - 8) / 2) |
           DCMIPP_P1FSCR_DTMODE_DTIDA | DCMIPP_P1FSCR_VC(0),
           STM32_DCMIPP_P1FSCR);

  if (bayer == DCMIPP_BAYER_MONO)
    {
      dcmipp_configgrey(priv->config);
    }
  else
    {
      dcmipp_configisp(priv->config, bayer);

#ifdef HAVE_DCMIPP_AUTO
      dcmipp_configstats(priv, mode->width, mode->height);
#endif
    }

  /* Start the D-PHY and virtual channel 0 of the CSI-2 host */

  if (priv->csiup && priv->csilanes == csi->n_lanes &&
      priv->csirate == csi->link_mbps_per_lane && priv->csibpp == bpp)
    {
      return OK;
    }

  if (priv->csiup)
    {
      stm32_csi_stop();
      priv->csiup = false;
    }

  ret = stm32_csi_start(csi->n_lanes, csi->link_mbps_per_lane, bpp);
  if (ret < 0)
    {
      return ret;
    }

  priv->csiup    = true;
  priv->csilanes = csi->n_lanes;
  priv->csirate  = csi->link_mbps_per_lane;
  priv->csibpp   = bpp;
  return OK;
}

/****************************************************************************
 * Name: dcmipp_getlink
 *
 * Description:
 *   Get the CSI-2 link of a raw sensor mode from the sensor.
 *
 ****************************************************************************/

static int dcmipp_getlink(FAR struct stm32_dcmipp_s *priv,
                          FAR const imgsensor_mipi_csi_mode_t *mode,
                          FAR const imgdata_interval_t *interval,
                          FAR imgsensor_mipi_csi_cfg_t *csi)
{
  imgsensor_interval_t ival;
  imgsensor_format_t raw;

  raw.width       = mode->width;
  raw.height      = mode->height;
  raw.pixelformat = mode->pixelformat;

  if (interval != NULL)
    {
      ival.numerator   = interval->numerator;
      ival.denominator = interval->denominator;
    }

  return IMGSENSOR_GET_MIPI_CSI_CONFIG(priv->sensor, &raw,
                                       interval != NULL ? &ival : NULL,
                                       csi);
}

/****************************************************************************
 * Name: dcmipp_open
 *
 * Description:
 *   The first open pipe device resets the DCMIPP and the CSI-2 host; the
 *   pipe devices share them, so a later open must not.
 *
 ****************************************************************************/

static void dcmipp_open(FAR struct stm32_dcmipp_s *priv)
{
  if (priv->nopen++ == 0)
    {
      putreg32(RCC_APB5RSTR_DCMIPPRST | RCC_APB5RSTR_CSIRST,
               STM32_RCC_APB5RSTSR);
      putreg32(RCC_APB5RSTR_DCMIPPRST | RCC_APB5RSTR_CSIRST,
               STM32_RCC_APB5RSTCR);
      priv->srcw = 0;
      priv->srch = 0;
    }

  up_enable_irq(STM32_IRQ_DCMIPP);
}

/****************************************************************************
 * Name: dcmipp_close
 ****************************************************************************/

static void dcmipp_close(FAR struct stm32_dcmipp_s *priv)
{
  if (priv->nopen > 0 && --priv->nopen == 0)
    {
      up_disable_irq(STM32_IRQ_DCMIPP);
    }
}

/****************************************************************************
 * Name: dcmipp_init
 ****************************************************************************/

static int dcmipp_init(FAR struct imgdata_s *data)
{
  FAR struct stm32_dcmipp_s *priv = (FAR struct stm32_dcmipp_s *)data;
  FAR const struct stm32_dcmipp_config_s *cfg = priv->config;

  dcmipp_open(priv);

  /* Serial input; the pipe1 data type, the ISP and the CSI-2 link follow
   * the sensor mode in dcmipp_configlink().
   */

  putreg32(0, STM32_DCMIPP_PRCR);
  putreg32(DCMIPP_CMCR_INSEL, STM32_DCMIPP_CMCR);

  /* White balance gains in the exposure block */

  dcmipp_setwb(cfg->gain);

#ifdef HAVE_DCMIPP_AUTO
  priv->gain[0] = cfg->gain[0];
  priv->gain[1] = cfg->gain[1];
  priv->gain[2] = cfg->gain[2];
  priv->busy    = false;
#endif

  priv->csiup     = false;
  priv->capturing = false;
  priv->callback  = NULL;
  dcmipp_qreset(&priv->q);

  /* The buffers of an earlier user are not known to be clean */

  memset(priv->q.clean, 0, sizeof(priv->q.clean));
  priv->q.nclean = 0;
  return OK;
}

/****************************************************************************
 * Name: dcmipp_uninit
 ****************************************************************************/

static int dcmipp_uninit(FAR struct imgdata_s *data)
{
  FAR struct stm32_dcmipp_s *priv = (FAR struct stm32_dcmipp_s *)data;

  dcmipp_stop_capture(data);
  dcmipp_flushstop(priv);
  dcmipp_disablepipe();
  dcmipp_close(priv);
  if (priv->csiup)
    {
      stm32_csi_stop();
      priv->csiup = false;
    }

  return OK;
}

/****************************************************************************
 * Name: dcmipp_set_buf
 ****************************************************************************/

static int dcmipp_set_buf(FAR struct imgdata_s *data,
                          uint8_t nr_datafmts,
                          FAR imgdata_format_t *datafmts,
                          FAR uint8_t *addr, uint32_t size)
{
  FAR struct stm32_dcmipp_s *priv = (FAR struct stm32_dcmipp_s *)data;
  uint32_t framesize;
  irqstate_t flags;
  int ret;

  framesize = datafmts[IMGDATA_FMT_MAIN].width *
              datafmts[IMGDATA_FMT_MAIN].height *
              dcmipp_bypp(datafmts[IMGDATA_FMT_MAIN].pixelformat);

  /* The buffer must be cache-line aligned so that the cache maintenance
   * cannot touch unrelated data.
   */

  if (addr == NULL ||
      ((uintptr_t)addr & (ARMV8M_DCACHE_LINESIZE - 1)) != 0 ||
      size < framesize)
    {
      return -EINVAL;
    }

  dcmipp_qprepare(&priv->q, (uintptr_t)addr, framesize);

  flags = enter_critical_section();

  priv->framesize = framesize;
  ret = dcmipp_qadd(&priv->q, (uintptr_t)addr, priv->capturing);

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Name: dcmipp_validate_frame_setting
 ****************************************************************************/

static int dcmipp_validate_frame_setting(FAR struct imgdata_s *data,
                                         uint8_t nr_datafmts,
                                         FAR imgdata_format_t *datafmts,
                                         FAR imgdata_interval_t *interval)
{
  FAR struct stm32_dcmipp_s *priv = (FAR struct stm32_dcmipp_s *)data;
  FAR const imgsensor_mipi_csi_mode_t *mode;
  imgsensor_mipi_csi_cfg_t csi;
  FAR imgdata_format_t *fmt;

  if (nr_datafmts != 1 || datafmts == NULL)
    {
      return -EINVAL;
    }

  fmt = &datafmts[IMGDATA_FMT_MAIN];

  /* The line pitch must be a multiple of 16 bytes */

  mode = (fmt->width * dcmipp_bypp(fmt->pixelformat) & 15) != 0 ? NULL :
         dcmipp_selectmode(priv, fmt->pixelformat, fmt->width, fmt->height);
  if (mode == NULL || dcmipp_getlink(priv, mode, interval, &csi) < 0)
    {
      return -EINVAL;
    }

  /* Frames are whole cache lines, so that consecutive buffers never share
   * one.
   */

  if ((fmt->width * fmt->height * dcmipp_bypp(fmt->pixelformat)) %
      ARMV8M_DCACHE_LINESIZE != 0)
    {
      return -EINVAL;
    }

  return OK;
}

/****************************************************************************
 * Name: dcmipp_start_capture
 ****************************************************************************/

static int dcmipp_start_capture(FAR struct imgdata_s *data,
                                uint8_t nr_datafmts,
                                FAR imgdata_format_t *datafmts,
                                FAR imgdata_interval_t *interval,
                                FAR imgdata_capture_t callback,
                                FAR void *arg)
{
  FAR struct stm32_dcmipp_s *priv = (FAR struct stm32_dcmipp_s *)data;
  FAR imgdata_format_t *fmt = &datafmts[IMGDATA_FMT_MAIN];
  FAR const imgsensor_mipi_csi_mode_t *mode;
  imgsensor_mipi_csi_cfg_t csi;
  irqstate_t flags;
  int ret;

  ret = dcmipp_validate_frame_setting(data, nr_datafmts, datafmts,
                                      interval);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->q.n == 0 ||
      priv->framesize != fmt->width * fmt->height *
                         dcmipp_bypp(fmt->pixelformat))
    {
      return -EINVAL;
    }

  /* Complete a stop deferred from the frame interrupt */

  dcmipp_flushstop(priv);

  mode = dcmipp_selectmode(priv, fmt->pixelformat, fmt->width, fmt->height);
  ret  = dcmipp_getlink(priv, mode, interval, &csi);
  if (ret < 0)
    {
      return ret;
    }

  ret = dcmipp_configlink(priv, mode, &csi);
  if (ret < 0)
    {
      return ret;
    }

  dcmipp_configscaler(0, mode->width, mode->height, fmt->width,
                      fmt->height);
  priv->srcw = mode->width;
  priv->srch = mode->height;
#ifdef CONFIG_STM32_DCMIPP_PIPE2
  dcmipp_p2_pipe1_started();
#endif

  putreg32(fmt->pixelformat == V4L2_PIX_FMT_GREY ?
           DCMIPP_P1PPCR_FORMAT_Y8 : DCMIPP_P1PPCR_FORMAT_RGB565,
           STM32_DCMIPP_P1PPCR);
  putreg32(fmt->width * dcmipp_bypp(fmt->pixelformat),
           STM32_DCMIPP_P1PPM0PR);

#ifdef HAVE_DCMIPP_AUTO
  if (!priv->mono)
    {
      dcmipp_autostart(priv);
    }
#endif

  flags = enter_critical_section();

  priv->callback  = callback;
  priv->arg       = arg;
  priv->capturing = true;
  priv->frameerr  = false;
  priv->q.armed   = false;
  priv->q.active  = false;

  /* Continuous mode, each frame requested during the one before (see
   * dcmipp_qstart())
   */

  putreg32(0, STM32_DCMIPP_P1FCTCR);
  putreg32(DCMIPP_P1_INTS, STM32_DCMIPP_CMFCR);
  modifyreg32(STM32_DCMIPP_CMIER, 0, DCMIPP_P1_INTS);
  modifyreg32(STM32_DCMIPP_P1FSCR, 0, DCMIPP_P1FSCR_PIPEN);
  dcmipp_qarm(&priv->q);

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: dcmipp_stop_capture
 ****************************************************************************/

static int dcmipp_stop_capture(FAR struct imgdata_s *data)
{
  FAR struct stm32_dcmipp_s *priv = (FAR struct stm32_dcmipp_s *)data;
  irqstate_t flags;
  uint32_t mask = DCMIPP_P1_INTS;

  flags = enter_critical_section();

  priv->capturing = false;
  dcmipp_qreset(&priv->q);
#ifdef CONFIG_STM32_DCMIPP_PIPE2
  if (g_dcmipp2.capturing)
    {
      mask &= ~DCMIPP_CMINT_ATXERR;
    }
#endif

  modifyreg32(STM32_DCMIPP_P1FCTCR, DCMIPP_P1FCTCR_CPTREQ, 0);
  modifyreg32(STM32_DCMIPP_CMIER, mask, 0);
  putreg32(DCMIPP_P1_INTS, STM32_DCMIPP_CMFCR);

  leave_critical_section(flags);

  if (up_interrupt_context())
    {
      /* The framework had no buffer for the next frame */

      priv->nstarved++;
#ifdef HAVE_DCMIPP_AUTO
      work_cancel(LPWORK, &priv->work);
      priv->busy = false;
#endif
    }
  else
    {
      if (priv->nvsync != 0)
        {
          syslog(LOG_INFO, "dcmipp: %lu frame starts, %lu ends, %lu "
                 "errors, %lu dropped, %lu stops for lack of a buffer\n",
                 (unsigned long)priv->nvsync, (unsigned long)priv->nframes,
                 (unsigned long)priv->nerrors,
                 (unsigned long)priv->ndropped,
                 (unsigned long)priv->nstarved);
          priv->nvsync   = 0;
          priv->nframes  = 0;
          priv->nerrors  = 0;
          priv->ndropped = 0;
          priv->nstarved = 0;
        }

#ifdef HAVE_DCMIPP_AUTO
      work_cancel_sync(LPWORK, &priv->work);
      priv->busy = false;
#endif
    }

  return OK;
}

/****************************************************************************
 * Name: dcmipp_isp_sensorfmt
 *
 * Description:
 *   Replace the output format by the raw sensor frame.
 *
 ****************************************************************************/

static int dcmipp_isp_sensorfmt(FAR struct stm32_dcmipp_s *priv,
                                uint8_t nr_datafmts,
                                FAR const imgsensor_format_t *fmts,
                                FAR imgsensor_format_t *raw)
{
  FAR const imgsensor_mipi_csi_mode_t *mode;

  if (nr_datafmts != 1 || fmts == NULL)
    {
      return -EINVAL;
    }

  mode = dcmipp_selectmode(priv, fmts[IMGSENSOR_FMT_MAIN].pixelformat,
                           fmts[IMGSENSOR_FMT_MAIN].width,
                           fmts[IMGSENSOR_FMT_MAIN].height);
  if (mode == NULL)
    {
      return -EINVAL;
    }

  raw->width       = mode->width;
  raw->height      = mode->height;
  raw->pixelformat = mode->pixelformat;
  return OK;
}

/****************************************************************************
 * Name: dcmipp_isp_is_available
 ****************************************************************************/

static bool dcmipp_isp_is_available(FAR struct imgsensor_s *sensor)
{
  return IMGSENSOR_IS_AVAILABLE(g_dcmipp.sensor);
}

/****************************************************************************
 * Name: dcmipp_isp_init
 ****************************************************************************/

static int dcmipp_isp_init(FAR struct imgsensor_s *sensor)
{
  return IMGSENSOR_INIT(g_dcmipp.sensor);
}

/****************************************************************************
 * Name: dcmipp_isp_uninit
 ****************************************************************************/

static int dcmipp_isp_uninit(FAR struct imgsensor_s *sensor)
{
  dcmipp_flushstop(&g_dcmipp);
  return IMGSENSOR_UNINIT(g_dcmipp.sensor);
}

/****************************************************************************
 * Name: dcmipp_isp_get_driver_name
 ****************************************************************************/

static FAR const char *
dcmipp_isp_get_driver_name(FAR struct imgsensor_s *sensor)
{
  return g_dcmipp.ispname;
}

/****************************************************************************
 * Name: dcmipp_isp_validate_frame_setting
 *
 * Description:
 *   Validate the raw frame with the sensor.
 *
 ****************************************************************************/

static int
dcmipp_isp_validate_frame_setting(FAR struct imgsensor_s *sensor,
                                  imgsensor_stream_type_t type,
                                  uint8_t nr_datafmts,
                                  FAR imgsensor_format_t *fmts,
                                  FAR imgsensor_interval_t *ival)
{
  imgsensor_interval_t rawival = *ival;
  imgsensor_format_t raw;
  int ret;

  ret = dcmipp_isp_sensorfmt(&g_dcmipp, nr_datafmts, fmts, &raw);
  if (ret < 0)
    {
      return ret;
    }

  return IMGSENSOR_VALIDATE_FRAME_SETTING(g_dcmipp.sensor, type, 1,
                                          &raw, &rawival);
}

/****************************************************************************
 * Name: dcmipp_isp_start_capture
 ****************************************************************************/

static int dcmipp_isp_start_capture(FAR struct imgsensor_s *sensor,
                                    imgsensor_stream_type_t type,
                                    uint8_t nr_datafmts,
                                    FAR imgsensor_format_t *fmts,
                                    FAR imgsensor_interval_t *ival)
{
  imgsensor_format_t raw;
  int ret;

  ret = dcmipp_isp_sensorfmt(&g_dcmipp, nr_datafmts, fmts, &raw);
  if (ret < 0)
    {
      return ret;
    }

  return IMGSENSOR_START_CAPTURE(g_dcmipp.sensor, type, 1, &raw, ival);
}

/****************************************************************************
 * Name: dcmipp_isp_stop_capture
 ****************************************************************************/

static int dcmipp_isp_stop_capture(FAR struct imgsensor_s *sensor,
                                   imgsensor_stream_type_t type)
{
  FAR struct stm32_dcmipp_s *priv = &g_dcmipp;

  /* May be called from the frame interrupt; the sensor is on I2C */

  priv->stoptype = type;
  priv->stopping = true;
  work_queue(LPWORK, &priv->stopwork, dcmipp_stopwork, priv, 0);
  return OK;
}

/****************************************************************************
 * Name: dcmipp_isp_get_supported_value
 ****************************************************************************/

static int
dcmipp_isp_get_supported_value(FAR struct imgsensor_s *sensor,
                               uint32_t id,
                               FAR imgsensor_supported_value_t *val)
{
  switch (id)
    {
#ifdef CONFIG_STM32_DCMIPP_AE
      case IMGSENSOR_ID_EXPOSURE_AUTO:
        val->type                  = IMGSENSOR_CTRL_TYPE_INTEGER;
        val->u.range.minimum       = IMGSENSOR_EXPOSURE_AUTO;
        val->u.range.maximum       = IMGSENSOR_EXPOSURE_MANUAL;
        val->u.range.step          = 1;
        val->u.range.default_value = IMGSENSOR_EXPOSURE_AUTO;
        return OK;
#endif

#ifdef CONFIG_STM32_DCMIPP_AWB
      case IMGSENSOR_ID_AUTO_WHITE_BALANCE:
        val->type                  = IMGSENSOR_CTRL_TYPE_BOOLEAN;
        val->u.range.minimum       = 0;
        val->u.range.maximum       = 1;
        val->u.range.step          = 1;
        val->u.range.default_value = 1;
        return OK;
#endif

      default:
        return IMGSENSOR_GET_SUPPORTED_VALUE(g_dcmipp.sensor, id, val);
    }
}

/****************************************************************************
 * Name: dcmipp_isp_get_value
 ****************************************************************************/

static int dcmipp_isp_get_value(FAR struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                FAR imgsensor_value_t *value)
{
  switch (id)
    {
#ifdef CONFIG_STM32_DCMIPP_AE
      case IMGSENSOR_ID_EXPOSURE_AUTO:
        value->value32 = g_dcmipp.aeauto ? IMGSENSOR_EXPOSURE_AUTO :
                                           IMGSENSOR_EXPOSURE_MANUAL;
        return OK;
#endif

#ifdef CONFIG_STM32_DCMIPP_AWB
      case IMGSENSOR_ID_AUTO_WHITE_BALANCE:
        value->value32 = g_dcmipp.awbauto;
        return OK;
#endif

      default:
        return IMGSENSOR_GET_VALUE(g_dcmipp.sensor, id, size, value);
    }
}

/****************************************************************************
 * Name: dcmipp_isp_set_value
 *
 * Description:
 *   With the automatic exposure on, the exposure time and the gain belong
 *   to it; with it off, the values set by the application are kept.
 *
 ****************************************************************************/

static int dcmipp_isp_set_value(FAR struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                imgsensor_value_t value)
{
#ifdef CONFIG_STM32_DCMIPP_AE
  int ret;
#endif

  switch (id)
    {
#ifdef CONFIG_STM32_DCMIPP_AE
      case IMGSENSOR_ID_EXPOSURE_AUTO:
        if (value.value32 != IMGSENSOR_EXPOSURE_AUTO &&
            value.value32 != IMGSENSOR_EXPOSURE_MANUAL)
          {
            return -EINVAL;
          }

        nxmutex_lock(&g_dcmipp.aelock);
        g_dcmipp.aeauto = value.value32 == IMGSENSOR_EXPOSURE_AUTO;
        nxmutex_unlock(&g_dcmipp.aelock);
        return OK;

      case IMGSENSOR_ID_EXPOSURE_ABSOLUTE:
      case IMGSENSOR_ID_GAIN:
      case IMGSENSOR_ID_ANALOGUE_GAIN:
      case IMGSENSOR_ID_DIGITAL_GAIN:
        nxmutex_lock(&g_dcmipp.aelock);
        ret = g_dcmipp.aeauto ? -EBUSY :
              IMGSENSOR_SET_VALUE(g_dcmipp.sensor, id, size, value);
        nxmutex_unlock(&g_dcmipp.aelock);
        return ret;
#endif

#ifdef CONFIG_STM32_DCMIPP_AWB
      case IMGSENSOR_ID_AUTO_WHITE_BALANCE:
        g_dcmipp.awbauto = value.value32 != 0;
        return OK;
#endif

      default:
        break;
    }

  return IMGSENSOR_SET_VALUE(g_dcmipp.sensor, id, size, value);
}

#ifdef CONFIG_STM32_DCMIPP_PIPE2
/****************************************************************************
 * Name: dcmipp_p2_bypp
 *
 * Description:
 *   Bytes per pixel of a pipe2 output format, 0 if there is none.  Y8 comes
 *   from a monochrome sensor only.
 *
 ****************************************************************************/

static uint32_t dcmipp_p2_bypp(uint32_t pixelformat)
{
  switch (pixelformat)
    {
      case V4L2_PIX_FMT_RGB24:
      case V4L2_PIX_FMT_BGR24:
        return 3;

      case V4L2_PIX_FMT_GREY:
        return g_dcmipp.mono ? 1 : 0;

      default:
        return 0;
    }
}

/****************************************************************************
 * Name: dcmipp_p2_checkfmt
 *
 * Description:
 *   Check an output format and size.  Once pipe1 has a raw mode, the size
 *   must be one that the pipe can scale that mode to.
 *
 ****************************************************************************/

static int dcmipp_p2_checkfmt(uint32_t pixelformat, uint32_t width,
                              uint32_t height)
{
  uint32_t bypp = dcmipp_p2_bypp(pixelformat);

  if (bypp == 0 || width < 16 || width > DCMIPP_P2_SIZE_MAX ||
      height < 16 || height > DCMIPP_P2_SIZE_MAX)
    {
      return -EINVAL;
    }

  /* The line pitch must be a multiple of 16 bytes, and frames whole cache
   * lines, so that consecutive buffers never share one.
   */

  if ((width * bypp) % 16 != 0 ||
      (width * height * bypp) % ARMV8M_DCACHE_LINESIZE != 0)
    {
      return -EINVAL;
    }

  /* At most 1/64 of the raw mode (1/8 decimation and 1/8 downsize); not
   * larger.
   */

  if (g_dcmipp.srcw != 0 &&
      (width > g_dcmipp.srcw || height > g_dcmipp.srch ||
       width * 64 < g_dcmipp.srcw || height * 64 < g_dcmipp.srch))
    {
      return -EINVAL;
    }

  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_program
 *
 * Description:
 *   Program the scaler and the pixel packer of pipe2 for the raw mode that
 *   pipe1 captures.  The ISP is shared, the colours are those of pipe1.
 *
 ****************************************************************************/

static int dcmipp_p2_program(FAR struct stm32_dcmipp_p2_s *p2)
{
  uint32_t format;
  int ret;

  ret = dcmipp_p2_checkfmt(p2->pixelformat, p2->width, p2->height);
  if (ret < 0)
    {
      syslog(LOG_ERR, "dcmipp: pipe2 cannot scale %ux%u to %ux%u\n",
             (unsigned int)g_dcmipp.srcw, (unsigned int)g_dcmipp.srch,
             (unsigned int)p2->width, (unsigned int)p2->height);
      return ret;
    }

  dcmipp_configscaler(STM32_DCMIPP_PIPE2_OFFSET, g_dcmipp.srcw,
                      g_dcmipp.srch, p2->width, p2->height);
  putreg32(g_dcmipp.config->gamma ? DCMIPP_P1GMCR_ENABLE : 0,
           STM32_DCMIPP_P2GMCR);

  /* The 24-bit pixel is stored with blue in the first byte, as RGB565 has
   * blue in the low bits: the swap gives the V4L2 RGB24 byte order.
   */

  switch (p2->pixelformat)
    {
      case V4L2_PIX_FMT_RGB24:
        format = DCMIPP_P1PPCR_FORMAT_RGB888 | DCMIPP_P1PPCR_SWAPRB;
        break;

      case V4L2_PIX_FMT_BGR24:
        format = DCMIPP_P1PPCR_FORMAT_RGB888;
        break;

      default:
        format = DCMIPP_P1PPCR_FORMAT_Y8;
        break;
    }

  putreg32(format, STM32_DCMIPP_P2PPCR);
  putreg32(p2->width * dcmipp_p2_bypp(p2->pixelformat),
           STM32_DCMIPP_P2PPM0PR);
  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_arm
 *
 * Description:
 *   Start the pipe, requesting each frame on its own as pipe1 does.  It
 *   then waits for the frames of pipe1.  Called with the capture started,
 *   pipe1 having a raw mode, and interrupts disabled.
 *
 ****************************************************************************/

static void dcmipp_p2_arm(FAR struct stm32_dcmipp_p2_s *p2)
{
  if (dcmipp_p2_program(p2) < 0)
    {
      return;
    }

  p2->frameerr = false;
  p2->q.armed  = false;
  p2->q.active = false;

  putreg32(0, STM32_DCMIPP_P2FCTCR);
  putreg32(DCMIPP_P2_INTS, STM32_DCMIPP_CMFCR);
  modifyreg32(STM32_DCMIPP_CMIER, 0, DCMIPP_P2_INTS);
  modifyreg32(STM32_DCMIPP_P2FSCR, 0, DCMIPP_P2FSCR_PIPEN);
  dcmipp_qarm(&p2->q);
  p2->armed = true;
}

/****************************************************************************
 * Name: dcmipp_p2_pipe1_started
 *
 * Description:
 *   Pipe1 starts a capture of a raw mode, before it enables its pipe.  A
 *   waiting pipe2 capture starts, a running one gets the new scale.
 *
 ****************************************************************************/

static void dcmipp_p2_pipe1_started(void)
{
  FAR struct stm32_dcmipp_p2_s *p2 = &g_dcmipp2;
  irqstate_t flags;

  flags = enter_critical_section();

  if (p2->capturing)
    {
      if (p2->armed)
        {
          dcmipp_p2_program(p2);
        }
      else
        {
          dcmipp_p2_arm(p2);
        }
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: dcmipp_p2_disablepipe
 *
 * Description:
 *   Let the frame being captured end, then disable pipe2.
 *
 ****************************************************************************/

static void dcmipp_p2_disablepipe(void)
{
  int i;

  for (i = 0; i < DCMIPP_STOP_TIMEOUT; i++)
    {
      if ((getreg32(STM32_DCMIPP_CMSR1) & DCMIPP_CMSR1_P2CPTACT) == 0)
        {
          break;
        }

      nxsig_usleep(1000);
    }

  modifyreg32(STM32_DCMIPP_P2FSCR, DCMIPP_P2FSCR_PIPEN, 0);
}

/****************************************************************************
 * Name: dcmipp_p2_stopwork
 *
 * Description:
 *   Finish a stop requested from the frame interrupt.
 *
 ****************************************************************************/

static void dcmipp_p2_stopwork(FAR void *arg)
{
  FAR struct stm32_dcmipp_p2_s *p2 = arg;

  dcmipp_p2_disablepipe();
  p2->stopping = false;
}

/****************************************************************************
 * Name: dcmipp_p2_flushstop
 *
 * Description:
 *   Complete a deferred stop that has not run yet.
 *
 ****************************************************************************/

static void dcmipp_p2_flushstop(FAR struct stm32_dcmipp_p2_s *p2)
{
  work_cancel_sync(LPWORK, &p2->stopwork);
  if (p2->stopping)
    {
      dcmipp_p2_stopwork(p2);
    }
}

/****************************************************************************
 * Name: dcmipp_p2_done
 *
 * Description:
 *   Hand the frame in the oldest buffer, or a @p lost one, to the capture
 *   framework, as dcmipp_done() does for pipe1.  The frames of both pipes
 *   are captured from the same CSI-2 stream, so the CSI-2 errors are left
 *   to pipe1.
 *
 ****************************************************************************/

static void dcmipp_p2_done(FAR struct stm32_dcmipp_p2_s *p2, bool lost)
{
  struct timespec ts;
  struct timeval tv;
  uintptr_t written;
  bool err = lost || p2->frameerr;

  if (!lost)
    {
      p2->nframes++;

      /* The pipe tells which buffer it wrote last */

      written = getreg32(STM32_DCMIPP_P2STM0AR);
      if (written != p2->q.addr[0])
        {
          verr("ERROR: DCMIPP pipe2 frame in %08lx, expected %08lx\n",
               (unsigned long)written, (unsigned long)p2->q.addr[0]);
          err = true;
        }
    }

  dcmipp_qdone(&p2->q, p2->framesize);
  if (p2->callback == NULL)
    {
      return;
    }

  clock_systime_timespec(&ts);
  tv.tv_sec  = ts.tv_sec;
  tv.tv_usec = ts.tv_nsec / 1000;

  p2->callback(err ? EIO : 0, err ? 0 : p2->framesize, &tv, p2->arg);
}

/****************************************************************************
 * Name: dcmipp_p2_interrupt
 *
 * Description:
 *   The frames are requested one by one like those of pipe1; see
 *   dcmipp_interrupt().
 *
 ****************************************************************************/

static void dcmipp_p2_interrupt(uint32_t status)
{
  FAR struct stm32_dcmipp_p2_s *p2 = &g_dcmipp2;
  bool armed = p2->q.armed;
  bool late = p2->q.late;

  if ((status & DCMIPP_P2_ERRS) != 0)
    {
      p2->frameerr = true;
      p2->nerrors++;
      verr("ERROR: DCMIPP pipe2 overrun or AXI error\n");
    }

  if ((status & DCMIPP_CMINT_P2VSYNC) != 0)
    {
      p2->nvsync++;
    }

  if ((status & DCMIPP_CMINT_P2FRAME) != 0 && p2->capturing &&
      p2->q.active)
    {
      dcmipp_p2_done(p2, false);
    }

  if ((status & DCMIPP_CMINT_P2VSYNC) != 0 && p2->capturing)
    {
      if (p2->q.active)
        {
          dcmipp_p2_done(p2, true);
        }

      if (p2->capturing && dcmipp_qstart(&p2->q, armed, late))
        {
          p2->frameerr = false;
        }
      else if (p2->capturing)
        {
          p2->ndropped++;
        }
    }
}

/****************************************************************************
 * Name: dcmipp_p2_init
 ****************************************************************************/

static int dcmipp_p2_init(FAR struct imgdata_s *data)
{
  FAR struct stm32_dcmipp_p2_s *p2 = (FAR struct stm32_dcmipp_p2_s *)data;

  dcmipp_open(&g_dcmipp);

  p2->capturing = false;
  p2->armed     = false;
  p2->callback  = NULL;
  dcmipp_qreset(&p2->q);

  /* The buffers of an earlier user are not known to be clean */

  memset(p2->q.clean, 0, sizeof(p2->q.clean));
  p2->q.nclean = 0;
  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_uninit
 ****************************************************************************/

static int dcmipp_p2_uninit(FAR struct imgdata_s *data)
{
  FAR struct stm32_dcmipp_p2_s *p2 = (FAR struct stm32_dcmipp_p2_s *)data;

  dcmipp_p2_stop_capture(data);
  dcmipp_p2_flushstop(p2);
  dcmipp_p2_disablepipe();
  dcmipp_close(&g_dcmipp);
  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_set_buf
 ****************************************************************************/

static int dcmipp_p2_set_buf(FAR struct imgdata_s *data,
                             uint8_t nr_datafmts,
                             FAR imgdata_format_t *datafmts,
                             FAR uint8_t *addr, uint32_t size)
{
  FAR struct stm32_dcmipp_p2_s *p2 = (FAR struct stm32_dcmipp_p2_s *)data;
  uint32_t framesize;
  irqstate_t flags;
  int ret;

  framesize = datafmts[IMGDATA_FMT_MAIN].width *
              datafmts[IMGDATA_FMT_MAIN].height *
              dcmipp_p2_bypp(datafmts[IMGDATA_FMT_MAIN].pixelformat);

  /* The buffer must be cache-line aligned, see dcmipp_set_buf() */

  if (addr == NULL ||
      ((uintptr_t)addr & (ARMV8M_DCACHE_LINESIZE - 1)) != 0 ||
      framesize == 0 || size < framesize)
    {
      return -EINVAL;
    }

  dcmipp_qprepare(&p2->q, (uintptr_t)addr, framesize);

  flags = enter_critical_section();

  p2->framesize = framesize;
  ret = dcmipp_qadd(&p2->q, (uintptr_t)addr, p2->armed);

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Name: dcmipp_p2_validate_frame_setting
 ****************************************************************************/

static int dcmipp_p2_validate_frame_setting(FAR struct imgdata_s *data,
                                            uint8_t nr_datafmts,
                                            FAR imgdata_format_t *datafmts,
                                            FAR imgdata_interval_t *interval)
{
  if (nr_datafmts != 1 || datafmts == NULL)
    {
      return -EINVAL;
    }

  return dcmipp_p2_checkfmt(datafmts[IMGDATA_FMT_MAIN].pixelformat,
                            datafmts[IMGDATA_FMT_MAIN].width,
                            datafmts[IMGDATA_FMT_MAIN].height);
}

/****************************************************************************
 * Name: dcmipp_p2_start_capture
 *
 * Description:
 *   Without a capture of pipe1 there are no frames: the pipe starts when
 *   pipe1 does, and follows it when it starts again with another mode.
 *   The frame rate is that of pipe1.
 *
 ****************************************************************************/

static int dcmipp_p2_start_capture(FAR struct imgdata_s *data,
                                   uint8_t nr_datafmts,
                                   FAR imgdata_format_t *datafmts,
                                   FAR imgdata_interval_t *interval,
                                   FAR imgdata_capture_t callback,
                                   FAR void *arg)
{
  FAR struct stm32_dcmipp_p2_s *p2 = (FAR struct stm32_dcmipp_p2_s *)data;
  FAR imgdata_format_t *fmt = &datafmts[IMGDATA_FMT_MAIN];
  irqstate_t flags;
  int ret;

  ret = dcmipp_p2_validate_frame_setting(data, nr_datafmts, datafmts,
                                         interval);
  if (ret < 0)
    {
      return ret;
    }

  if (p2->q.n == 0 ||
      p2->framesize != fmt->width * fmt->height *
                       dcmipp_p2_bypp(fmt->pixelformat))
    {
      return -EINVAL;
    }

  /* Complete a stop deferred from the frame interrupt */

  dcmipp_p2_flushstop(p2);

  flags = enter_critical_section();

  p2->callback    = callback;
  p2->arg         = arg;
  p2->pixelformat = fmt->pixelformat;
  p2->width       = fmt->width;
  p2->height      = fmt->height;
  p2->capturing   = true;
  p2->armed       = false;

  if (g_dcmipp.srcw != 0)
    {
      dcmipp_p2_arm(p2);
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_stop_capture
 ****************************************************************************/

static int dcmipp_p2_stop_capture(FAR struct imgdata_s *data)
{
  FAR struct stm32_dcmipp_p2_s *p2 = (FAR struct stm32_dcmipp_p2_s *)data;
  irqstate_t flags;
  uint32_t mask = DCMIPP_P2_INTS;

  flags = enter_critical_section();

  p2->capturing = false;
  p2->armed     = false;
  dcmipp_qreset(&p2->q);
  if (g_dcmipp.capturing)
    {
      mask &= ~DCMIPP_CMINT_ATXERR;
    }

  modifyreg32(STM32_DCMIPP_P2FCTCR, DCMIPP_P1FCTCR_CPTREQ, 0);
  modifyreg32(STM32_DCMIPP_CMIER, mask, 0);
  putreg32(DCMIPP_P2_INTS, STM32_DCMIPP_CMFCR);

  leave_critical_section(flags);

  if (up_interrupt_context())
    {
      /* The framework had no buffer for the next frame */

      p2->nstarved++;
    }
  else if (p2->nvsync != 0)
    {
      syslog(LOG_INFO, "dcmipp: pipe2 %lu frame starts, %lu ends, %lu "
             "errors, %lu dropped, %lu stops for lack of a buffer\n",
             (unsigned long)p2->nvsync, (unsigned long)p2->nframes,
             (unsigned long)p2->nerrors, (unsigned long)p2->ndropped,
             (unsigned long)p2->nstarved);
      p2->nvsync   = 0;
      p2->nframes  = 0;
      p2->nerrors  = 0;
      p2->ndropped = 0;
      p2->nstarved = 0;
    }

  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_sensor_is_available
 ****************************************************************************/

static bool dcmipp_p2_sensor_is_available(FAR struct imgsensor_s *sensor)
{
  return IMGSENSOR_IS_AVAILABLE(g_dcmipp.sensor);
}

/****************************************************************************
 * Name: dcmipp_p2_sensor_init
 ****************************************************************************/

static int dcmipp_p2_sensor_init(FAR struct imgsensor_s *sensor)
{
  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_sensor_uninit
 ****************************************************************************/

static int dcmipp_p2_sensor_uninit(FAR struct imgsensor_s *sensor)
{
  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_sensor_get_driver_name
 ****************************************************************************/

static FAR const char *
dcmipp_p2_sensor_get_driver_name(FAR struct imgsensor_s *sensor)
{
  return "DCMIPP pipe2";
}

/****************************************************************************
 * Name: dcmipp_p2_sensor_validate_frame_setting
 ****************************************************************************/

static int
dcmipp_p2_sensor_validate_frame_setting(FAR struct imgsensor_s *sensor,
                                        imgsensor_stream_type_t type,
                                        uint8_t nr_datafmts,
                                        FAR imgsensor_format_t *fmts,
                                        FAR imgsensor_interval_t *ival)
{
  if (type != IMGSENSOR_STREAM_TYPE_VIDEO || nr_datafmts != 1 ||
      fmts == NULL)
    {
      return -EINVAL;
    }

  return dcmipp_p2_checkfmt(fmts[IMGSENSOR_FMT_MAIN].pixelformat,
                            fmts[IMGSENSOR_FMT_MAIN].width,
                            fmts[IMGSENSOR_FMT_MAIN].height);
}

/****************************************************************************
 * Name: dcmipp_p2_sensor_start_capture
 ****************************************************************************/

static int dcmipp_p2_sensor_start_capture(FAR struct imgsensor_s *sensor,
                                          imgsensor_stream_type_t type,
                                          uint8_t nr_datafmts,
                                          FAR imgsensor_format_t *fmts,
                                          FAR imgsensor_interval_t *ival)
{
  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_sensor_stop_capture
 ****************************************************************************/

static int dcmipp_p2_sensor_stop_capture(FAR struct imgsensor_s *sensor,
                                         imgsensor_stream_type_t type)
{
  FAR struct stm32_dcmipp_p2_s *p2 = &g_dcmipp2;

  /* May be called from the frame interrupt; the pipe is disabled when its
   * frame has ended.
   */

  p2->stopping = true;
  work_queue(LPWORK, &p2->stopwork, dcmipp_p2_stopwork, p2, 0);
  return OK;
}

/****************************************************************************
 * Name: dcmipp_p2_register
 *
 * Description:
 *   Register pipe2 as a capture device of its own.
 *
 ****************************************************************************/

static int dcmipp_p2_register(void)
{
  FAR struct stm32_dcmipp_p2_s *p2 = &g_dcmipp2;
  FAR struct imgsensor_s *sensors[1];

  p2->sensor.ops                = &g_dcmipp_p2_sensor_ops;
  p2->sensor.fmtdescs_num       = g_dcmipp.mono ? 3 : 2;
  p2->sensor.fmtdescs           = g_dcmipp_p2_fmtdescs;
  p2->sensor.frmsizes_num       = nitems(g_dcmipp_p2_frmsizes);
  p2->sensor.frmsizes           = g_dcmipp_p2_frmsizes;
  p2->sensor.mipi_csi_modes_num = nitems(g_dcmipp_p2_modes);
  p2->sensor.mipi_csi_modes     = g_dcmipp_p2_modes;

  sensors[0] = &p2->sensor;
  return capture_register(CONFIG_STM32_DCMIPP_PIPE2_DEVPATH, &p2->data,
                          sensors, 1);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_dcmipp_initialize
 ****************************************************************************/

int stm32_dcmipp_initialize(FAR const struct stm32_dcmipp_config_s *config,
                            FAR struct imgsensor_s *sensor)
{
  FAR struct stm32_dcmipp_s *priv = &g_dcmipp;
  FAR const imgsensor_mipi_csi_mode_t *raw;
  uint8_t bayer;
  uint8_t bpp;
  size_t nmodes;
  size_t nsizes;
  int ret;
  int i;
  int j;

  if (config == NULL || sensor == NULL || sensor->mipi_csi_modes == NULL)
    {
      return -EINVAL;
    }

  priv->config = config;
  priv->sensor = sensor;
#ifdef CONFIG_STM32_DCMIPP_AE
  nxmutex_init(&priv->aelock);
  priv->aeauto = true;
#endif
#ifdef CONFIG_STM32_DCMIPP_AWB
  priv->awbauto = true;
#endif

  /* QVGA, VGA and the sizes of the raw sensor modes; any size accepted by
   * dcmipp_validate_frame_setting() can be set.  Each raw mode is delivered
   * as RGB565 and scaled to any smaller size; a monochrome mode also as
   * Y8.
   */

  priv->ispmodes = kmm_zalloc(sensor->mipi_csi_modes_num * 2 *
                              sizeof(*priv->ispmodes));
  priv->frmsizes = kmm_zalloc((sensor->mipi_csi_modes_num + 2) *
                              sizeof(*priv->frmsizes));
  if (priv->ispmodes == NULL || priv->frmsizes == NULL)
    {
      ret = -ENOMEM;
      goto errout;
    }

  priv->frmsizes[0].discrete.width  = VIDEO_HSIZE_QVGA;
  priv->frmsizes[0].discrete.height = VIDEO_VSIZE_QVGA;
  priv->frmsizes[1].discrete.width  = VIDEO_HSIZE_VGA;
  priv->frmsizes[1].discrete.height = VIDEO_VSIZE_VGA;
  nsizes = 2;
  nmodes = 0;

  for (i = 0; i < sensor->mipi_csi_modes_num; i++)
    {
      raw = &sensor->mipi_csi_modes[i];
      if (dcmipp_rawfmt(raw->pixelformat, &bayer, &bpp) < 0)
        {
          continue;
        }

      priv->mono = bayer == DCMIPP_BAYER_MONO;

      priv->ispmodes[nmodes].pixelformat = V4L2_PIX_FMT_RGB565;
      priv->ispmodes[nmodes].width       = raw->width;
      priv->ispmodes[nmodes].height      = raw->height;
      priv->ispmodes[nmodes].interval    = raw->interval;
      nmodes++;

      if (priv->mono)
        {
          priv->ispmodes[nmodes] = priv->ispmodes[nmodes - 1];
          priv->ispmodes[nmodes].pixelformat = V4L2_PIX_FMT_GREY;
          nmodes++;
        }

      for (j = 0; j < nsizes; j++)
        {
          if (priv->frmsizes[j].discrete.width == raw->width &&
              priv->frmsizes[j].discrete.height == raw->height)
            {
              break;
            }
        }

      if (j == nsizes)
        {
          priv->frmsizes[nsizes].discrete.width  = raw->width;
          priv->frmsizes[nsizes].discrete.height = raw->height;
          nsizes++;
        }
    }

  if (nmodes == 0)
    {
      ret = -ENOTSUP;
      goto errout;
    }

  /* The automatic exposure and white balance need a colour sensor */

#ifdef CONFIG_STM32_DCMIPP_AE
  priv->aeauto = !priv->mono;
#endif
#ifdef CONFIG_STM32_DCMIPP_AWB
  priv->awbauto = !priv->mono;
#endif

  for (i = 0; i < nsizes; i++)
    {
      priv->frmsizes[i].type = V4L2_FRMSIZE_TYPE_DISCRETE;
    }

  priv->ispname = IMGSENSOR_GET_DRIVER_NAME(sensor);
  if (priv->ispname == NULL)
    {
      priv->ispname = "DCMIPP";
    }

  priv->isp.ops                = &g_dcmipp_isp_ops;
  priv->isp.fmtdescs_num       = priv->mono ? 2 : 1;
  priv->isp.fmtdescs           = g_dcmipp_fmtdescs;
  priv->isp.frmsizes_num       = nsizes;
  priv->isp.frmsizes           = priv->frmsizes;
  priv->isp.frmintervals_num   = sensor->frmintervals_num;
  priv->isp.frmintervals       = sensor->frmintervals;
  priv->isp.mipi_csi_modes_num = nmodes;
  priv->isp.mipi_csi_modes     = priv->ispmodes;

  ret = irq_attach(STM32_IRQ_DCMIPP, dcmipp_interrupt, priv);
  if (ret < 0)
    {
      goto errout;
    }

  imgdata_register(&priv->data);
  ret = imgsensor_register(&priv->isp);
#ifdef CONFIG_STM32_DCMIPP_PIPE2
  if (ret >= 0)
    {
      ret = dcmipp_p2_register();
    }
#endif

  return ret;

errout:
  kmm_free(priv->ispmodes);
  kmm_free(priv->frmsizes);
  priv->ispmodes = NULL;
  priv->frmsizes = NULL;
  return ret;
}
