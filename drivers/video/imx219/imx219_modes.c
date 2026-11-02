/****************************************************************************
 * drivers/video/imx219/imx219_modes.c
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

/* IMX219 register tables.
 *
 * All values are derived from the Sony IMX219PQH5-C datasheet; section
 * and table numbers below refer to it.
 *
 * Clock setup (9-1, Table 39, and the 2-lane RAW10 example in 9-2):
 *
 *   INCK               = 24 MHz  -> EXCK_FREQ = 0x1800
 *   PREPLLCK_VT_DIV    = 3       -> 8 MHz   (Table 39, INCK 24-27 MHz)
 *   PLL_VT_MPY         = 57      -> 456 MHz (pll1_vt_freq)
 *   VTSYCK_DIV         = 1
 *   VTPXCK_DIV         = 5       -> VT_PIX_CLK = 91.2 MHz, 2 px/clk,
 *                                   182.4 Mpix/s (0x1134-0x1137: div = 5)
 *   PREPLLCK_OP_DIV    = 3
 *   PLL_OP_MPY         = 114     -> 912 MHz (pll2_op_freq)
 *   OPSYCK_DIV         = 1
 *   OPPXCK_DIV         = 10      -> OP_PIX_CLK = 91.2 MHz  (RAW10)
 *   MIPI D-PHY         = 912 Mbit/s per lane
 *
 * LINE_LENGTH_PCK = 3448 is min_line_length_pck (0x1144). Line time is
 * 3448 / (2 * 91.2 MHz) = 18.90 us (5-5), and
 * frame_length_lines = 182.4 MHz / (3448 * fps).
 *
 * Readout windows are centred in the 3280x2464 active area (5-1, 5-3).
 * Binned modes read a window of twice the output size. With x2-analog
 * (special) binning, FRM_LENGTH is in units of 2 lines (0x0160), so each
 * line time carries 2 CSI-2 output lines.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stddef.h>

#include "imx219_regs.h"
#include "imx219_modes.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Common bring-up: manufacturer register access sequence (3-4, Table 11),
 * 2-lane CSI-2, D-PHY auto timing and INCK frequency. Applied once from
 * imx219_init() before any mode-specific register list.
 */

const struct csi_sensor_reg_s g_imx219_common_regs[] =
{
  { IMX219_REG_ACCESS_CODE_A, 0x05 },
  { IMX219_REG_ACCESS_CODE_A, 0x0c },
  { IMX219_REG_ACCESS_CODE_B, 0xff },
  { IMX219_REG_ACCESS_CODE_C, 0xff },
  { IMX219_REG_ACCESS_CODE_A, 0x05 },
  { IMX219_REG_ACCESS_CODE_A, 0x09 },
  { IMX219_REG_CSI_LANE_MODE, 0x01 },
  { IMX219_REG_DPHY_CTRL,     0x00 },
  { IMX219_REG_EXCK_FREQ_MSB, 0x18 },
  { IMX219_REG_EXCK_FREQ_LSB, 0x00 },
};

const uint16_t g_imx219_common_nregs =
  sizeof(g_imx219_common_regs) / sizeof(g_imx219_common_regs[0]);

/* 1920x1080, no binning: window x 680..2599, y 692..1771.
 * Frame length 1113 lines, ~47.5 fps.
 */

static const struct csi_sensor_reg_s
imx219_mode_1920x1080_raw10_2lane_regs[] =
{
  { IMX219_REG_X_ADD_STA_MSB, 0x02 },
  { IMX219_REG_X_ADD_STA_LSB, 0xa8 },
  { IMX219_REG_X_ADD_END_MSB, 0x0a },
  { IMX219_REG_X_ADD_END_LSB, 0x27 },
  { IMX219_REG_Y_ADD_STA_MSB, 0x02 },
  { IMX219_REG_Y_ADD_STA_LSB, 0xb4 },
  { IMX219_REG_Y_ADD_END_MSB, 0x06 },
  { IMX219_REG_Y_ADD_END_LSB, 0xeb },
  { IMX219_REG_X_OUT_SIZE_MSB, 0x07 },
  { IMX219_REG_X_OUT_SIZE_LSB, 0x80 },
  { IMX219_REG_Y_OUT_SIZE_MSB, 0x04 },
  { IMX219_REG_Y_OUT_SIZE_LSB, 0x38 },
  { IMX219_REG_X_ODD_INC,      0x01 },
  { IMX219_REG_Y_ODD_INC,      0x01 },
  { IMX219_REG_BINNING_MODE_H, IMX219_BINMODE_OFF },
  { IMX219_REG_BINNING_MODE_V, IMX219_BINMODE_OFF },
  { IMX219_REG_LINE_LENGTH_MSB,  0x0d },
  { IMX219_REG_LINE_LENGTH_LSB,  0x78 },
  { IMX219_REG_FRAME_LENGTH_MSB, 0x04 },
  { IMX219_REG_FRAME_LENGTH_LSB, 0x59 },
  { IMX219_REG_VTPXCK_DIV,        0x05 },
  { IMX219_REG_VTSYCK_DIV,        0x01 },
  { IMX219_REG_PREPLLCK_VT_DIV,   0x03 },
  { IMX219_REG_PLL_VT_MPY_MSB,    0x00 },
  { IMX219_REG_PLL_VT_MPY_LSB,    0x39 },
  { IMX219_REG_PREPLLCK_OP_DIV,   0x03 },
  { IMX219_REG_OPPXCK_DIV,        0x0a },
  { IMX219_REG_OPSYCK_DIV,        0x01 },
  { IMX219_REG_PLL_OP_MPY_MSB,    0x00 },
  { IMX219_REG_PLL_OP_MPY_LSB,    0x72 },
  { IMX219_REG_CSI_DATA_FORMAT_MSB, 0x0a },
  { IMX219_REG_CSI_DATA_FORMAT_LSB, 0x0a },
  { IMX219_REG_COARSE_INT_MSB,  0x02 },
  { IMX219_REG_COARSE_INT_LSB,  0x58 },
  { IMX219_REG_ANA_GAIN_GLOBAL,  0x00 },
  { IMX219_REG_DIG_GAIN_GLOBAL_MSB, 0x01 },
  { IMX219_REG_DIG_GAIN_GLOBAL_LSB, 0x00 },
};

/* 1640x1232, x2-analog binning of the full 3280x2464 array.
 * Frame length 1763 = 182.4 MHz / (3448 * 30), 30 fps.
 */

static const struct csi_sensor_reg_s
imx219_mode_1640x1232_raw10_2lane_regs[] =
{
  { IMX219_REG_X_ADD_STA_MSB, 0x00 },
  { IMX219_REG_X_ADD_STA_LSB, 0x00 },
  { IMX219_REG_X_ADD_END_MSB, 0x0c },
  { IMX219_REG_X_ADD_END_LSB, 0xcf },
  { IMX219_REG_Y_ADD_STA_MSB, 0x00 },
  { IMX219_REG_Y_ADD_STA_LSB, 0x00 },
  { IMX219_REG_Y_ADD_END_MSB, 0x09 },
  { IMX219_REG_Y_ADD_END_LSB, 0x9f },
  { IMX219_REG_X_OUT_SIZE_MSB, 0x06 },
  { IMX219_REG_X_OUT_SIZE_LSB, 0x68 },
  { IMX219_REG_Y_OUT_SIZE_MSB, 0x04 },
  { IMX219_REG_Y_OUT_SIZE_LSB, 0xd0 },
  { IMX219_REG_X_ODD_INC,      0x01 },
  { IMX219_REG_Y_ODD_INC,      0x01 },
  { IMX219_REG_BINNING_MODE_H, IMX219_BINMODE_X2_SPECIAL },
  { IMX219_REG_BINNING_MODE_V, IMX219_BINMODE_X2_SPECIAL },
  { IMX219_REG_LINE_LENGTH_MSB,  0x0d },
  { IMX219_REG_LINE_LENGTH_LSB,  0x78 },
  { IMX219_REG_FRAME_LENGTH_MSB, 0x06 },
  { IMX219_REG_FRAME_LENGTH_LSB, 0xe3 },
  { IMX219_REG_VTPXCK_DIV,        0x05 },
  { IMX219_REG_VTSYCK_DIV,        0x01 },
  { IMX219_REG_PREPLLCK_VT_DIV,   0x03 },
  { IMX219_REG_PLL_VT_MPY_MSB,    0x00 },
  { IMX219_REG_PLL_VT_MPY_LSB,    0x39 },
  { IMX219_REG_PREPLLCK_OP_DIV,   0x03 },
  { IMX219_REG_OPPXCK_DIV,        0x0a },
  { IMX219_REG_OPSYCK_DIV,        0x01 },
  { IMX219_REG_PLL_OP_MPY_MSB,    0x00 },
  { IMX219_REG_PLL_OP_MPY_LSB,    0x72 },
  { IMX219_REG_CSI_DATA_FORMAT_MSB, 0x0a },
  { IMX219_REG_CSI_DATA_FORMAT_LSB, 0x0a },
  { IMX219_REG_COARSE_INT_MSB,   0x03 },
  { IMX219_REG_COARSE_INT_LSB,   0x84 },
  { IMX219_REG_ANA_GAIN_GLOBAL,     0x00 },
  { IMX219_REG_DIG_GAIN_GLOBAL_MSB, 0x01 },
  { IMX219_REG_DIG_GAIN_GLOBAL_LSB, 0x00 },
};

/* 640x480, x2-analog binning of a centred 1280x960 window:
 * x 1000..2279, y 752..1711. Frame length 882, ~60 fps.
 */

static const struct csi_sensor_reg_s
imx219_mode_640x480_raw10_2lane_regs[] =
{
  { IMX219_REG_X_ADD_STA_MSB, 0x03 },
  { IMX219_REG_X_ADD_STA_LSB, 0xe8 },
  { IMX219_REG_X_ADD_END_MSB, 0x08 },
  { IMX219_REG_X_ADD_END_LSB, 0xe7 },
  { IMX219_REG_Y_ADD_STA_MSB, 0x02 },
  { IMX219_REG_Y_ADD_STA_LSB, 0xf0 },
  { IMX219_REG_Y_ADD_END_MSB, 0x06 },
  { IMX219_REG_Y_ADD_END_LSB, 0xaf },
  { IMX219_REG_X_OUT_SIZE_MSB, 0x02 },
  { IMX219_REG_X_OUT_SIZE_LSB, 0x80 },
  { IMX219_REG_Y_OUT_SIZE_MSB, 0x01 },
  { IMX219_REG_Y_OUT_SIZE_LSB, 0xe0 },
  { IMX219_REG_X_ODD_INC,      0x01 },
  { IMX219_REG_Y_ODD_INC,      0x01 },
  { IMX219_REG_BINNING_MODE_H, IMX219_BINMODE_X2_SPECIAL },
  { IMX219_REG_BINNING_MODE_V, IMX219_BINMODE_X2_SPECIAL },
  { IMX219_REG_LINE_LENGTH_MSB,  0x0d },
  { IMX219_REG_LINE_LENGTH_LSB,  0x78 },
  { IMX219_REG_FRAME_LENGTH_MSB, 0x03 },
  { IMX219_REG_FRAME_LENGTH_LSB, 0x72 },
  { IMX219_REG_VTPXCK_DIV,        0x05 },
  { IMX219_REG_VTSYCK_DIV,        0x01 },
  { IMX219_REG_PREPLLCK_VT_DIV,   0x03 },
  { IMX219_REG_PLL_VT_MPY_MSB,    0x00 },
  { IMX219_REG_PLL_VT_MPY_LSB,    0x39 },
  { IMX219_REG_PREPLLCK_OP_DIV,   0x03 },
  { IMX219_REG_OPPXCK_DIV,        0x0a },
  { IMX219_REG_OPSYCK_DIV,        0x01 },
  { IMX219_REG_PLL_OP_MPY_MSB,    0x00 },
  { IMX219_REG_PLL_OP_MPY_LSB,    0x72 },
  { IMX219_REG_CSI_DATA_FORMAT_MSB, 0x0a },
  { IMX219_REG_CSI_DATA_FORMAT_LSB, 0x0a },
  { IMX219_REG_COARSE_INT_MSB,   0x02 },
  { IMX219_REG_COARSE_INT_LSB,   0x58 },
  { IMX219_REG_ANA_GAIN_GLOBAL,     0x00 },
  { IMX219_REG_DIG_GAIN_GLOBAL_MSB, 0x01 },
  { IMX219_REG_DIG_GAIN_GLOBAL_LSB, 0x00 },
};

/* 3280x2464, full active area, no binning.
 * Frame length 2519 = 182.4 MHz / (3448 * 21), 21 fps (2-lane max, 9-2).
 */

static const struct csi_sensor_reg_s
imx219_mode_3280x2464_raw10_2lane_regs[] =
{
  { IMX219_REG_X_ADD_STA_MSB, 0x00 },
  { IMX219_REG_X_ADD_STA_LSB, 0x00 },
  { IMX219_REG_X_ADD_END_MSB, 0x0c },
  { IMX219_REG_X_ADD_END_LSB, 0xcf },
  { IMX219_REG_Y_ADD_STA_MSB, 0x00 },
  { IMX219_REG_Y_ADD_STA_LSB, 0x00 },
  { IMX219_REG_Y_ADD_END_MSB, 0x09 },
  { IMX219_REG_Y_ADD_END_LSB, 0x9f },
  { IMX219_REG_X_OUT_SIZE_MSB, 0x0c },
  { IMX219_REG_X_OUT_SIZE_LSB, 0xd0 },
  { IMX219_REG_Y_OUT_SIZE_MSB, 0x09 },
  { IMX219_REG_Y_OUT_SIZE_LSB, 0xa0 },
  { IMX219_REG_X_ODD_INC,      0x01 },
  { IMX219_REG_Y_ODD_INC,      0x01 },
  { IMX219_REG_BINNING_MODE_H, IMX219_BINMODE_OFF },
  { IMX219_REG_BINNING_MODE_V, IMX219_BINMODE_OFF },
  { IMX219_REG_LINE_LENGTH_MSB,  0x0d },
  { IMX219_REG_LINE_LENGTH_LSB,  0x78 },
  { IMX219_REG_FRAME_LENGTH_MSB, 0x09 },
  { IMX219_REG_FRAME_LENGTH_LSB, 0xd7 },
  { IMX219_REG_VTPXCK_DIV,        0x05 },
  { IMX219_REG_VTSYCK_DIV,        0x01 },
  { IMX219_REG_PREPLLCK_VT_DIV,   0x03 },
  { IMX219_REG_PLL_VT_MPY_MSB,    0x00 },
  { IMX219_REG_PLL_VT_MPY_LSB,    0x39 },
  { IMX219_REG_PREPLLCK_OP_DIV,   0x03 },
  { IMX219_REG_OPPXCK_DIV,        0x0a },
  { IMX219_REG_OPSYCK_DIV,        0x01 },
  { IMX219_REG_PLL_OP_MPY_MSB,    0x00 },
  { IMX219_REG_PLL_OP_MPY_LSB,    0x72 },
  { IMX219_REG_CSI_DATA_FORMAT_MSB, 0x0a },
  { IMX219_REG_CSI_DATA_FORMAT_LSB, 0x0a },
  { IMX219_REG_COARSE_INT_MSB,   0x03 },
  { IMX219_REG_COARSE_INT_LSB,   0xe8 },
  { IMX219_REG_ANA_GAIN_GLOBAL,     0x00 },
  { IMX219_REG_DIG_GAIN_GLOBAL_MSB, 0x01 },
  { IMX219_REG_DIG_GAIN_GLOBAL_LSB, 0x00 },
};

/* Indexed by enum imx219_mode_id_e */

const struct imx219_mode_s g_imx219_modes[IMX219_MODE_COUNT] =
{
  [IMX219_MODE_1920X1080] =
  {
    .name               = "1920x1080-RAW10-2L",
    .width              = 1920,
    .height             = 1080,
    .bit_depth          = 10,
    .n_lanes            = 2,
    .line_length_pck    = 3448,
    .frame_length_lines = 1113,
    .max_frame_length_lines = IMX219_FRAME_LENGTH_LINES_MAX,
    .vt_pix_clk_hz      = 182400000u,  /* 2 px/clk */
    .frm_length_unit    = 1,
    .regs               = imx219_mode_1920x1080_raw10_2lane_regs,
    .nregs              = sizeof(imx219_mode_1920x1080_raw10_2lane_regs) /
                          sizeof(imx219_mode_1920x1080_raw10_2lane_regs[0]),
  },

  [IMX219_MODE_1640X1232] =
  {
    .name               = "1640x1232-RAW10-2L-bin2x2",
    .width              = 1640,
    .height             = 1232,
    .bit_depth          = 10,
    .n_lanes            = 2,
    .line_length_pck    = 3448,
    .frame_length_lines = 1763,
    .max_frame_length_lines = IMX219_FRAME_LENGTH_LINES_MAX,
    .vt_pix_clk_hz      = 182400000u,  /* 2 px/clk */
    .frm_length_unit    = 2,           /* x2-analog binning */
    .regs               = imx219_mode_1640x1232_raw10_2lane_regs,
    .nregs              = sizeof(imx219_mode_1640x1232_raw10_2lane_regs) /
                          sizeof(imx219_mode_1640x1232_raw10_2lane_regs[0]),
  },

  [IMX219_MODE_VGA_640X480] =
  {
    .name               = "640x480-RAW10-2L-bin2x2",
    .width              = 640,
    .height             = 480,
    .bit_depth          = 10,
    .n_lanes            = 2,
    .line_length_pck    = 3448,
    .frame_length_lines = 882,
    .max_frame_length_lines = IMX219_FRAME_LENGTH_LINES_MAX,
    .vt_pix_clk_hz      = 182400000u,  /* 2 px/clk */
    .frm_length_unit    = 2,           /* x2-analog binning */
    .regs               = imx219_mode_640x480_raw10_2lane_regs,
    .nregs              = sizeof(imx219_mode_640x480_raw10_2lane_regs) /
                          sizeof(imx219_mode_640x480_raw10_2lane_regs[0]),
  },

  [IMX219_MODE_3280X2464] =
  {
    .name               = "3280x2464-RAW10-2L",
    .width              = 3280,
    .height             = 2464,
    .bit_depth          = 10,
    .n_lanes            = 2,
    .line_length_pck    = 3448,
    .frame_length_lines = 2519,
    .max_frame_length_lines = IMX219_FRAME_LENGTH_LINES_MAX,
    .vt_pix_clk_hz      = 182400000u,  /* 2 px/clk */
    .frm_length_unit    = 1,
    .regs               = imx219_mode_3280x2464_raw10_2lane_regs,
    .nregs              = sizeof(imx219_mode_3280x2464_raw10_2lane_regs) /
                          sizeof(imx219_mode_3280x2464_raw10_2lane_regs[0]),
  },
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/
