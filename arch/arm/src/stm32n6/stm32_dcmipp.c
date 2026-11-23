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
 * Only pipe1 (the main pipe) is used:
 *
 *   CSI-2 VC0 -> black level -> exposure (white balance gains) ->
 *   demosaicing -> colour correction -> decimation -> downsize ->
 *   gamma -> RGB565 pixel packer -> memory
 *
 * The raw sensor is not registered with V4L2 directly: the DCMIPP
 * registers an image sensor of its own that reports the RGB565 output
 * formats and sizes, forwards the other controls to the raw sensor and
 * implements V4L2_CID_EXPOSURE_AUTO and V4L2_CID_AUTO_WHITE_BALANCE.
 *
 * A monochrome sensor is not demosaiced: the colour matrix copies the pixel
 * to grey RGB565, or the Y8 pixel packer gives 8-bit grey
 * (V4L2_PIX_FMT_GREY).
 *
 * The black level, colour matrix and initial white balance gains come
 * from the board.  The statistics unit averages R, G and B after the
 * demosaicing over the whole frame.  From these means a
 * worker adjusts the sensor exposure time and gain towards a target
 * luminance (CONFIG_STM32_DCMIPP_AE) and the red and blue gains for a grey
 * world (CONFIG_STM32_DCMIPP_AWB).  A monochrome sensor has only the
 * automatic exposure, from the mean of the pixel.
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
#include <nuttx/video/imgdata.h>
#include <nuttx/video/imgsensor.h>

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

/* Automatic exposure: dead band around the target (8-bit luminance) and
 * limits of the exposure change in one step (Q8).  The gain table holds
 * 2^(n / 20) in Q8.
 */

#define DCMIPP_AE_TOLERANCE      4
#define DCMIPP_AE_RATIO_MIN      64
#define DCMIPP_AE_RATIO_MAX      1024
#define DCMIPP_AE_POW2_STEPS     20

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
  bool ae;                            /* Exposure time control available */
  bool aegain;                        /* Gain control available */
  int32_t expmin;                     /* Exposure time range */
  int32_t expmax;
  int32_t gainmin;                    /* Gain range */
  int32_t gainmax;
#endif
};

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
static int dcmipp_isp_validate_frame_setting(FAR struct imgsensor_s *sensor,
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
dcmipp_isp_get_supported_value(FAR struct imgsensor_s *sensor, uint32_t id,
                               FAR imgsensor_supported_value_t *val);
static int dcmipp_isp_get_value(FAR struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                FAR imgsensor_value_t *value);
static int dcmipp_isp_set_value(FAR struct imgsensor_s *sensor,
                                uint32_t id, uint32_t size,
                                imgsensor_value_t value);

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

#ifdef CONFIG_STM32_DCMIPP_AE
static const uint16_t g_dcmipp_pow2[DCMIPP_AE_POW2_STEPS] =
{
  256, 265, 274, 284, 294, 304, 315, 326, 338, 350,
  362, 375, 388, 402, 416, 431, 446, 461, 478, 495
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
 *   Program the static pipe1 image processing.  A monochrome pixel is not
 *   demosaiced: it stays on the green lane and the colour matrix copies it
 *   to red and blue, which gives grey RGB.
 *
 ****************************************************************************/

static void dcmipp_configisp(FAR const struct stm32_dcmipp_config_s *cfg,
                             uint8_t bayer)
{
  static const int16_t greyccm[3][3] =
  {
    {
      0, 256, 0
    },
    {
      0, 256, 0
    },
    {
      0, 256, 0
    }
  };

  FAR const int16_t (*ccm)[3] = cfg->ccm;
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

  if (bayer == DCMIPP_BAYER_MONO)
    {
      putreg32(0, STM32_DCMIPP_P1DMCR);
      ccm = greyccm;
    }
  else
    {
      putreg32(DCMIPP_P1DMCR_ENABLE |
               ((uint32_t)bayer << DCMIPP_P1DMCR_TYPE_SHIFT) |
               (DCMIPP_DM_PEAK << DCMIPP_P1DMCR_PEAK_SHIFT) |
               (DCMIPP_DM_LINEV << DCMIPP_P1DMCR_LINEV_SHIFT) |
               (DCMIPP_DM_LINEH << DCMIPP_P1DMCR_LINEH_SHIFT) |
               ((uint32_t)DCMIPP_DM_EDGE << DCMIPP_P1DMCR_EDGE_SHIFT),
               STM32_DCMIPP_P1DMCR);
    }

  /* Colour correction matrix, no offsets and no clamping */

  putreg32(dcmipp_coef(ccm[0][0], ccm[0][1]), STM32_DCMIPP_P1CCRR1);
  putreg32(dcmipp_coef(ccm[0][2], 0), STM32_DCMIPP_P1CCRR2);
  putreg32(dcmipp_coef(ccm[1][0], ccm[1][1]), STM32_DCMIPP_P1CCGR1);
  putreg32(dcmipp_coef(ccm[1][2], 0), STM32_DCMIPP_P1CCGR2);
  putreg32(dcmipp_coef(ccm[2][0], ccm[2][1]), STM32_DCMIPP_P1CCBR1);
  putreg32(dcmipp_coef(ccm[2][2], 0), STM32_DCMIPP_P1CCBR2);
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
 *   Without demosaicing the post-demosaicing green of a monochrome pixel
 *   is not its value (it falls as the pixel saturates), so all three
 *   average the post-demosaicing luminance, which is the pixel after the
 *   black level, and the luminance in dcmipp_ae() is the pixel mean.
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

  putreg32(DCMIPP_P1STCR_ENABLE | DCMIPP_P1STCR_AVER_ALL |
           (priv->mono ? DCMIPP_P1STCR_SRC_POSTL : DCMIPP_P1STCR_SRC_POSTR),
           STM32_DCMIPP_P1ST1CR);
  putreg32(DCMIPP_P1STCR_ENABLE | DCMIPP_P1STCR_AVER_ALL |
           (priv->mono ? DCMIPP_P1STCR_SRC_POSTL : DCMIPP_P1STCR_SRC_POSTG),
           STM32_DCMIPP_P1ST2CR);
  putreg32(DCMIPP_P1STCR_ENABLE | DCMIPP_P1STCR_AVER_ALL |
           (priv->mono ? DCMIPP_P1STCR_SRC_POSTL : DCMIPP_P1STCR_SRC_POSTB),
           STM32_DCMIPP_P1ST3CR);

  priv->statpixels = width * height;
}
#endif

#ifdef CONFIG_STM32_DCMIPP_AE
/****************************************************************************
 * Name: dcmipp_aetotal
 *
 * Description:
 *   Exposure time times the linear sensor gain, Q8.
 *
 ****************************************************************************/

static uint64_t dcmipp_aetotal(FAR struct stm32_dcmipp_s *priv,
                               int32_t exposure, int32_t gain)
{
  uint32_t steps = priv->config->gainsteps;
  uint32_t shift;
  uint32_t g;

  exposure = MIN(MAX(exposure, priv->expmin), priv->expmax);
  if (!priv->aegain)
    {
      return (uint64_t)exposure << 8;
    }

  g     = MIN(MAX(gain, priv->gainmin), priv->gainmax) - priv->gainmin;
  shift = MIN(g / steps, 31);

  return ((uint64_t)exposure *
          g_dcmipp_pow2[(g % steps) * DCMIPP_AE_POW2_STEPS / steps]) <<
         shift;
}

/****************************************************************************
 * Name: dcmipp_aesplit
 *
 * Description:
 *   Split an exposure time times gain product (Q8) into the sensor
 *   settings.  The exposure time is used first, the gain only adds noise.
 *
 ****************************************************************************/

static void dcmipp_aesplit(FAR struct stm32_dcmipp_s *priv, uint64_t total,
                           FAR int32_t *exposure, FAR int32_t *gain)
{
  uint32_t steps = priv->config->gainsteps;
  uint64_t lin;
  int32_t g = 0;
  int i;

  if (!priv->aegain || total <= ((uint64_t)priv->expmax << 8))
    {
      *exposure = MIN(MAX((int32_t)((total + 128) >> 8), priv->expmin),
                      priv->expmax);
      *gain     = priv->aegain ? priv->gainmin : 0;
      return;
    }

  /* Linear gain (Q8) at the longest exposure time, then in sensor steps */

  *exposure = priv->expmax;
  lin       = total / priv->expmax;

  while (lin >= 512 && g < priv->gainmax - priv->gainmin)
    {
      lin >>= 1;
      g    += steps;
    }

  for (i = DCMIPP_AE_POW2_STEPS - 1; i > 0 && g_dcmipp_pow2[i] > lin; i--)
    {
    }

  g    += i * steps / DCMIPP_AE_POW2_STEPS;
  *gain = MIN(priv->gainmin + g, priv->gainmax);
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
  imgsensor_value_t exposure;
  imgsensor_value_t gain;
  uint32_t target = CONFIG_STM32_DCMIPP_AE_TARGET << 8;
  uint64_t total;
  uint32_t ratio;
  uint32_t lum;
  int32_t newexp;
  int32_t newgain;

  if (!priv->ae)
    {
      return;
    }

  /* BT.601 luminance of the means, 1/256 units */

  lum = (77 * avg[0] + 150 * avg[1] + 29 * avg[2]) >> 8;
  if (abs((int32_t)lum - (int32_t)target) <= (DCMIPP_AE_TOLERANCE << 8))
    {
      return;
    }

  gain.value32 = 0;
  if (IMGSENSOR_GET_VALUE(priv->sensor, IMGSENSOR_ID_EXPOSURE_ABSOLUTE,
                          sizeof(int32_t), &exposure) < 0 ||
      (priv->aegain &&
       IMGSENSOR_GET_VALUE(priv->sensor, IMGSENSOR_ID_GAIN,
                           sizeof(int32_t), &gain) < 0))
    {
      return;
    }

  /* Exposure ratio towards the target (Q8), limited.  Take half of it, or
   * all of it when half does not change the coarse sensor settings.
   */

  ratio = lum > 0 ? (target << 8) / lum : DCMIPP_AE_RATIO_MAX;
  ratio = MIN(MAX(ratio, DCMIPP_AE_RATIO_MIN), DCMIPP_AE_RATIO_MAX);
  total = dcmipp_aetotal(priv, exposure.value32, gain.value32);

  dcmipp_aesplit(priv, (total * ((ratio + 256) / 2)) >> 8,
                 &newexp, &newgain);
  if (newexp == exposure.value32 && newgain == gain.value32)
    {
      dcmipp_aesplit(priv, (total * ratio) >> 8, &newexp, &newgain);
    }

  if (newexp != exposure.value32)
    {
      exposure.value32 = newexp;
      IMGSENSOR_SET_VALUE(priv->sensor, IMGSENSOR_ID_EXPOSURE_ABSOLUTE,
                          sizeof(int32_t), exposure);
    }

  if (priv->aegain && newgain != gain.value32)
    {
      gain.value32 = newgain;
      IMGSENSOR_SET_VALUE(priv->sensor, IMGSENSOR_ID_GAIN,
                          sizeof(int32_t), gain);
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

  /* Take the exposure time and gain ranges from the sensor */

  priv->ae     = false;
  priv->aegain = false;

  if (priv->sensor != NULL &&
      IMGSENSOR_GET_SUPPORTED_VALUE(priv->sensor,
                                    IMGSENSOR_ID_EXPOSURE_ABSOLUTE,
                                    &val) >= 0)
    {
      priv->expmin = MAX(val.u.range.minimum, 1);
      priv->expmax = val.u.range.maximum;
      priv->ae     = priv->expmax > priv->expmin;
    }

  if (priv->ae && priv->config->gainsteps > 0 &&
      IMGSENSOR_GET_SUPPORTED_VALUE(priv->sensor, IMGSENSOR_ID_GAIN,
                                    &val) >= 0)
    {
      priv->gainmin = val.u.range.minimum;
      priv->gainmax = val.u.range.maximum;
      priv->aegain  = priv->gainmax > priv->gainmin;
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
 *   remaining ratio fits the downsizer.
 *
 ****************************************************************************/

static void dcmipp_configscaler(uint32_t srcw, uint32_t srch,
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
           STM32_DCMIPP_P1CRSTR);
  putreg32((srcw << DCMIPP_P1CRSZR_HSIZE_SHIFT) |
           (srch << DCMIPP_P1CRSZR_VSIZE_SHIFT) | DCMIPP_P1CRSZR_ENABLE,
           STM32_DCMIPP_P1CRSZR);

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
               DCMIPP_P1DCCR_VDEC(vdec), STM32_DCMIPP_P1DCCR);
    }
  else
    {
      putreg32(0, STM32_DCMIPP_P1DCCR);
    }

  if (srcw == width && srch == height)
    {
      putreg32(0, STM32_DCMIPP_P1DSCR);
      return;
    }

  /* Ratio: 8192 * src / dst; division factor: 1024 * dst / src */

  hratio = MIN(srcw * 8192 / width, 65535);
  vratio = MIN(srch * 8192 / height, 65535);
  hdiv   = MIN(width * 1024 / srcw, 1023);
  vdiv   = MIN(height * 1024 / srch, 1023);

  putreg32((hratio << DCMIPP_P1DSRTIOR_HRATIO_SHIFT) |
           (vratio << DCMIPP_P1DSRTIOR_VRATIO_SHIFT),
           STM32_DCMIPP_P1DSRTIOR);
  putreg32((width << DCMIPP_P1DSSZR_HSIZE_SHIFT) |
           (height << DCMIPP_P1DSSZR_VSIZE_SHIFT), STM32_DCMIPP_P1DSSZR);
  putreg32(DCMIPP_P1DSCR_ENABLE | (hdiv << DCMIPP_P1DSCR_HDIV_SHIFT) |
           (vdiv << DCMIPP_P1DSCR_VDIV_SHIFT), STM32_DCMIPP_P1DSCR);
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

  /* The frame end in this status precedes the frame start */

  if ((status & DCMIPP_CMINT_P1FRAME) != 0 && priv->capturing &&
      priv->q.active)
    {
      dcmipp_done(priv, false);
    }

  if ((status & DCMIPP_CMINT_P1VSYNC) != 0 && priv->capturing)
    {
#ifdef HAVE_DCMIPP_AUTO
      dcmipp_stats(priv);
#endif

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

  dcmipp_configisp(priv->config, bayer);

#ifdef HAVE_DCMIPP_AUTO
  dcmipp_configstats(priv, mode->width, mode->height);
#endif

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

  if (interval != NULL)
    {
      ival.numerator   = interval->numerator;
      ival.denominator = interval->denominator;
    }

  return IMGSENSOR_GET_MIPI_CSI_CONFIG(priv->sensor, mode,
                                       interval != NULL ? &ival : NULL,
                                       csi);
}

/****************************************************************************
 * Name: dcmipp_init
 ****************************************************************************/

static int dcmipp_init(FAR struct imgdata_s *data)
{
  FAR struct stm32_dcmipp_s *priv = (FAR struct stm32_dcmipp_s *)data;
  FAR const struct stm32_dcmipp_config_s *cfg = priv->config;

  /* Reset the DCMIPP and the CSI-2 host */

  putreg32(RCC_APB5RSTR_DCMIPPRST | RCC_APB5RSTR_CSIRST,
           STM32_RCC_APB5RSTSR);
  putreg32(RCC_APB5RSTR_DCMIPPRST | RCC_APB5RSTR_CSIRST,
           STM32_RCC_APB5RSTCR);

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
  up_enable_irq(STM32_IRQ_DCMIPP);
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
  up_disable_irq(STM32_IRQ_DCMIPP);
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

  dcmipp_configscaler(mode->width, mode->height, fmt->width, fmt->height);

  putreg32(fmt->pixelformat == V4L2_PIX_FMT_GREY ?
           DCMIPP_P1PPCR_FORMAT_Y8 : DCMIPP_P1PPCR_FORMAT_RGB565,
           STM32_DCMIPP_P1PPCR);
  putreg32(fmt->width * dcmipp_bypp(fmt->pixelformat),
           STM32_DCMIPP_P1PPM0PR);

#ifdef HAVE_DCMIPP_AUTO
  dcmipp_autostart(priv);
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

  flags = enter_critical_section();

  priv->capturing = false;
  dcmipp_qreset(&priv->q);
  modifyreg32(STM32_DCMIPP_P1FCTCR, DCMIPP_P1FCTCR_CPTREQ, 0);
  modifyreg32(STM32_DCMIPP_CMIER, DCMIPP_P1_INTS, 0);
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

static int dcmipp_isp_validate_frame_setting(FAR struct imgsensor_s *sensor,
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
dcmipp_isp_get_supported_value(FAR struct imgsensor_s *sensor, uint32_t id,
                               FAR imgsensor_supported_value_t *val)
{
  int ret = OK;

  switch (id)
    {
#ifdef CONFIG_STM32_DCMIPP_AE
      case IMGSENSOR_ID_EXPOSURE_AUTO:
        val->type                  = IMGSENSOR_CTRL_TYPE_INTEGER;
        val->u.range.minimum       = IMGSENSOR_EXPOSURE_AUTO;
        val->u.range.maximum       = IMGSENSOR_EXPOSURE_MANUAL;
        val->u.range.step          = 1;
        val->u.range.default_value = IMGSENSOR_EXPOSURE_AUTO;
        break;
#endif

#ifdef CONFIG_STM32_DCMIPP_AWB
      case IMGSENSOR_ID_AUTO_WHITE_BALANCE:
        val->type                  = IMGSENSOR_CTRL_TYPE_BOOLEAN;
        val->u.range.minimum       = 0;
        val->u.range.maximum       = g_dcmipp.mono ? 0 : 1;
        val->u.range.step          = 1;
        val->u.range.default_value = g_dcmipp.mono ? 0 : 1;
        break;
#endif

      default:
        ret = IMGSENSOR_GET_SUPPORTED_VALUE(g_dcmipp.sensor, id, val);
        break;
    }

  return ret;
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
        nxmutex_lock(&g_dcmipp.aelock);
        ret = g_dcmipp.aeauto ? -EBUSY :
              IMGSENSOR_SET_VALUE(g_dcmipp.sensor, id, size, value);
        nxmutex_unlock(&g_dcmipp.aelock);
        return ret;
#endif

#ifdef CONFIG_STM32_DCMIPP_AWB
      case IMGSENSOR_ID_AUTO_WHITE_BALANCE:
        if (g_dcmipp.mono && value.value32 != 0)
          {
            return -EINVAL;
          }

        g_dcmipp.awbauto = value.value32 != 0;
        return OK;
#endif

      default:
        break;
    }

  return IMGSENSOR_SET_VALUE(g_dcmipp.sensor, id, size, value);
}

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

  /* The automatic white balance needs a colour sensor */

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
  return imgsensor_register(&priv->isp);

errout:
  kmm_free(priv->ispmodes);
  kmm_free(priv->frmsizes);
  priv->ispmodes = NULL;
  priv->frmsizes = NULL;
  return ret;
}
