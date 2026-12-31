/****************************************************************************
 * drivers/video/video_fake_stream.c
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

/* A minimal H.264/HEVC encoder for a synthetic picture.
 *
 * The picture is a grey (128) background with a coloured square that moves
 * one macroblock per frame.  Every block is either:
 *
 *   - DC predicted with no residual, which reconstructs to exactly 128 as
 *     long as its left and above neighbours are grey too;
 *   - PCM, carrying its samples raw, used for the square and for any grey
 *     block that a DC block could not reproduce;
 *   - skipped (P frames), which copies the previous frame.
 *
 * So the output is lossless, needs no transform or motion search, and a P
 * frame only carries the blocks the square entered or left.  Deblocking is
 * disabled so the reconstruction stays exact.  H.264 uses CAVLC (Constrained
 * Baseline); HEVC has no CAVLC, so it carries a small CABAC encoder.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <string.h>
#include <sys/param.h>
#include <sys/videoio.h>

#include "video_fake_stream.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Block size: an H.264 macroblock, and the HEVC CTB/CU size. */

#define VFS_BLK                16
#define VFS_BLK_BYTES          (VFS_BLK * VFS_BLK * 3 / 2)

#define VFS_GREY               128
#define VFS_SQUARE_Y           210
#define VFS_SQUARE_CB          16
#define VFS_SQUARE_CR          146

/* Byte budget per block beyond its samples, and for parameter sets plus
 * slice header, used by the frame size bound.
 */

#define VFS_BLK_OVERHEAD       16
#define VFS_HEADER_BYTES       256

/* H.264 */

#define VFS_AVC_NAL_SPS        0x67
#define VFS_AVC_NAL_PPS        0x68
#define VFS_AVC_NAL_IDR        0x65
#define VFS_AVC_NAL_SLICE      0x41
#define VFS_AVC_SLICE_P        5
#define VFS_AVC_SLICE_I        7
#define VFS_AVC_MB_I16X16_DC   3   /* I_16x16_2_0_0: DC, no cbp */
#define VFS_AVC_MB_I_PCM       25
#define VFS_AVC_MB_P_I_PCM     30  /* I_PCM in a P slice: 5 + 25 */
#define VFS_AVC_FRAME_NUM_BITS 5   /* covers VIDEO_FAKE_STREAM_GOP */

/* HEVC */

#define VFS_HEVC_NAL_TRAIL_R   1
#define VFS_HEVC_NAL_IDR       19
#define VFS_HEVC_NAL_VPS       32
#define VFS_HEVC_NAL_SPS       33
#define VFS_HEVC_NAL_PPS       34
#define VFS_HEVC_SLICE_P       1
#define VFS_HEVC_SLICE_I       2
#define VFS_HEVC_SLICE_QP      26
#define VFS_HEVC_POC_BITS      8

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* RBSP writer that inserts emulation prevention bytes as it goes. */

struct vfs_bitwriter_s
{
  FAR uint8_t *buf;
  uint32_t size;
  uint32_t pos;
  uint32_t zeros;
  uint8_t cur;
  uint8_t nbits;
  bool epb;
  bool overflow;
};

/* HEVC contexts used by this encoder. */

enum vfs_ctx_e
{
  VFS_CTX_SKIP,                    /* cu_skip_flag, ctxInc 0..2 */
  VFS_CTX_PRED_MODE = VFS_CTX_SKIP + 3,
  VFS_CTX_PART_MODE,
  VFS_CTX_PREV_INTRA,
  VFS_CTX_CHROMA,
  VFS_CTX_CBF_CHROMA,
  VFS_CTX_CBF_LUMA,
  VFS_CTX_COUNT
};

struct vfs_cabac_s
{
  FAR struct vfs_bitwriter_s *bw;
  uint32_t low;
  uint32_t range;
  uint32_t outstanding;
  bool first;
  uint8_t state[VFS_CTX_COUNT];
  uint8_t mps[VFS_CTX_COUNT];
};

/* Picture layout in blocks, and the square's place in frame n. */

struct vfs_geom_s
{
  uint16_t width;
  uint16_t height;
  uint16_t blkw;
  uint16_t blkh;
  uint16_t side;
  uint16_t top;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* CABAC tables, ITU-T H.265 Tables 9-52 and 9-53 (same as H.264). */

static const uint8_t g_vfs_range_lps[64][4] =
{
  {
    128, 176, 208, 240
  },
  {
    128, 167, 197, 227
  },
  {
    128, 158, 187, 216
  },
  {
    123, 150, 178, 205
  },
  {
    116, 142, 169, 195
  },
  {
    111, 135, 160, 185
  },
  {
    105, 128, 152, 175
  },
  {
    100, 122, 144, 166
  },
  {
    95, 116, 137, 158
  },
  {
    90, 110, 130, 150
  },
  {
    85, 104, 123, 142
  },
  {
    81, 99, 117, 135
  },
  {
    77, 94, 111, 128
  },
  {
    73, 89, 105, 122
  },
  {
    69, 85, 100, 116
  },
  {
    66, 80, 95, 110
  },
  {
    62, 76, 90, 104
  },
  {
    59, 72, 86, 99
  },
  {
    56, 69, 81, 94
  },
  {
    53, 65, 77, 89
  },
  {
    51, 62, 73, 85
  },
  {
    48, 59, 69, 80
  },
  {
    46, 56, 66, 76
  },
  {
    43, 53, 63, 72
  },
  {
    41, 50, 59, 69
  },
  {
    39, 48, 56, 65
  },
  {
    37, 45, 54, 62
  },
  {
    35, 43, 51, 59
  },
  {
    33, 41, 48, 56
  },
  {
    32, 39, 46, 53
  },
  {
    30, 37, 43, 50
  },
  {
    29, 35, 41, 48
  },
  {
    27, 33, 39, 45
  },
  {
    26, 31, 37, 43
  },
  {
    24, 30, 35, 41
  },
  {
    23, 28, 33, 39
  },
  {
    22, 27, 32, 37
  },
  {
    21, 26, 30, 35
  },
  {
    20, 24, 29, 33
  },
  {
    19, 23, 27, 31
  },
  {
    18, 22, 26, 30
  },
  {
    17, 21, 25, 28
  },
  {
    16, 20, 23, 27
  },
  {
    15, 19, 22, 25
  },
  {
    14, 18, 21, 24
  },
  {
    14, 17, 20, 23
  },
  {
    13, 16, 19, 22
  },
  {
    12, 15, 18, 21
  },
  {
    12, 14, 17, 20
  },
  {
    11, 14, 16, 19
  },
  {
    11, 13, 15, 18
  },
  {
    10, 12, 15, 17
  },
  {
    10, 12, 14, 16
  },
  {
    9, 11, 13, 15
  },
  {
    9, 11, 12, 14
  },
  {
    8, 10, 12, 14
  },
  {
    8, 9, 11, 13
  },
  {
    7, 9, 11, 12
  },
  {
    7, 9, 10, 12
  },
  {
    7, 8, 10, 11
  },
  {
    6, 8, 9, 11
  },
  {
    6, 7, 9, 10
  },
  {
    6, 7, 8, 9
  },
  {
    2, 2, 2, 2
  },
};

static const uint8_t g_vfs_trans_lps[64] =
{
  0, 0, 1, 2, 2, 4, 4, 5, 6, 7, 8, 9, 9, 11, 11, 12,
  13, 13, 15, 15, 16, 16, 18, 18, 19, 19, 21, 21, 22, 22, 23, 24,
  24, 25, 26, 26, 27, 27, 28, 29, 29, 30, 30, 30, 31, 32, 32, 33,
  33, 33, 34, 34, 35, 35, 35, 36, 36, 36, 37, 37, 37, 38, 38, 63,
};

/* initValue per context for an I slice and a P slice (cabac_init_flag 0),
 * from ITU-T H.265 Tables 9-5 to 9-37.
 */

static const uint8_t g_vfs_ctx_init[2][VFS_CTX_COUNT] =
{
  { 154, 154, 154, 154, 184, 184,  63,  94, 141 },
  { 197, 185, 201, 149, 154, 154, 152, 149, 111 }
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void vfs_put_raw(FAR struct vfs_bitwriter_s *bw, uint8_t byte)
{
  if (bw->pos < bw->size)
    {
      bw->buf[bw->pos++] = byte;
    }
  else
    {
      bw->overflow = true;
    }
}

static void vfs_put_byte(FAR struct vfs_bitwriter_s *bw, uint8_t byte)
{
  if (bw->epb && bw->zeros >= 2 && byte <= 3)
    {
      vfs_put_raw(bw, 3);
      bw->zeros = 0;
    }

  vfs_put_raw(bw, byte);
  bw->zeros = byte == 0 ? bw->zeros + 1 : 0;
}

static void vfs_put_bit(FAR struct vfs_bitwriter_s *bw, uint32_t bit)
{
  bw->cur = (bw->cur << 1) | (bit & 1);
  if (++bw->nbits == 8)
    {
      vfs_put_byte(bw, bw->cur);
      bw->cur = 0;
      bw->nbits = 0;
    }
}

static void vfs_put_bits(FAR struct vfs_bitwriter_s *bw, uint32_t value,
                         int nbits)
{
  while (nbits-- > 0)
    {
      vfs_put_bit(bw, value >> nbits);
    }
}

static void vfs_put_ue(FAR struct vfs_bitwriter_s *bw, uint32_t value)
{
  uint32_t code = value + 1;
  int len = 0;

  while ((code >> len) > 1)
    {
      len++;
    }

  vfs_put_bits(bw, 0, len);
  vfs_put_bits(bw, code, len + 1);
}

static void vfs_align_zero(FAR struct vfs_bitwriter_s *bw)
{
  while (bw->nbits != 0)
    {
      vfs_put_bit(bw, 0);
    }
}

static void vfs_trailing_bits(FAR struct vfs_bitwriter_s *bw)
{
  vfs_put_bit(bw, 1);
  vfs_align_zero(bw);
}

/* Start code plus a one or two byte NAL header; the payload that follows
 * is protected against start code emulation.
 */

static void vfs_nal_start(FAR struct vfs_bitwriter_s *bw,
                          FAR const uint8_t *header, int len)
{
  int i;

  bw->epb = false;
  vfs_put_bits(bw, 0x00000001, 32);
  for (i = 0; i < len; i++)
    {
      vfs_put_byte(bw, header[i]);
    }

  bw->epb = true;
  bw->zeros = 0;
}

/* Raw samples of one block: luma raster, then Cb, then Cr. */

static void vfs_put_pcm(FAR struct vfs_bitwriter_s *bw, bool square)
{
  uint8_t y = square ? VFS_SQUARE_Y : VFS_GREY;
  uint8_t cb = square ? VFS_SQUARE_CB : VFS_GREY;
  uint8_t cr = square ? VFS_SQUARE_CR : VFS_GREY;
  int i;

  for (i = 0; i < VFS_BLK * VFS_BLK; i++)
    {
      vfs_put_byte(bw, y);
    }

  for (i = 0; i < VFS_BLK * VFS_BLK / 4; i++)
    {
      vfs_put_byte(bw, cb);
    }

  for (i = 0; i < VFS_BLK * VFS_BLK / 4; i++)
    {
      vfs_put_byte(bw, cr);
    }
}

static void vfs_geom(FAR struct vfs_geom_s *g, uint16_t width,
                     uint16_t height)
{
  g->width = width;
  g->height = height;
  g->blkw = (width + VFS_BLK - 1) / VFS_BLK;
  g->blkh = (height + VFS_BLK - 1) / VFS_BLK;
  g->side = MAX(MIN(g->blkw, g->blkh) / 4, 1);
  g->top = (g->blkh - g->side) / 2;
}

/* The square bounces between the left and right edge. */

static uint16_t vfs_square_left(FAR const struct vfs_geom_s *g, uint32_t n)
{
  uint32_t travel = g->blkw - g->side;
  uint32_t pos;

  if (travel == 0)
    {
      return 0;
    }

  pos = n % (2 * travel);
  return pos <= travel ? pos : 2 * travel - pos;
}

static bool vfs_in_square(FAR const struct vfs_geom_s *g, uint16_t left,
                          int x, int y)
{
  return x >= left && x < left + g->side &&
         y >= g->top && y < g->top + g->side;
}

/* In a key frame a block can be DC predicted only if the samples it
 * predicts from are grey, i.e. its left and above blocks are not square.
 */

static bool vfs_key_needs_pcm(FAR const struct vfs_geom_s *g,
                              uint16_t left, int x, int y)
{
  return vfs_in_square(g, left, x, y) ||
         (x > 0 && vfs_in_square(g, left, x - 1, y)) ||
         (y > 0 && vfs_in_square(g, left, x, y - 1));
}

/* In a P frame only the blocks the square entered or left are coded. */

static bool vfs_changed(FAR const struct vfs_geom_s *g, uint16_t left,
                        uint16_t prev, int x, int y)
{
  return vfs_in_square(g, left, x, y) != vfs_in_square(g, prev, x, y);
}

/****************************************************************************
 * H.264
 ****************************************************************************/

static void vfs_avc_headers(FAR struct vfs_bitwriter_s *bw,
                            FAR const struct vfs_geom_s *g)
{
  static const uint8_t sps = VFS_AVC_NAL_SPS;
  static const uint8_t pps = VFS_AVC_NAL_PPS;
  uint32_t crop_right = (g->blkw * VFS_BLK - g->width) / 2;
  uint32_t crop_bottom = (g->blkh * VFS_BLK - g->height) / 2;

  vfs_nal_start(bw, &sps, 1);
  vfs_put_bits(bw, 66, 8);                    /* Baseline */
  vfs_put_bits(bw, 0xc0, 8);                  /* constraint_set0/1 */
  vfs_put_bits(bw, 51, 8);                    /* level 5.1 */
  vfs_put_ue(bw, 0);                          /* sps id */
  vfs_put_ue(bw, VFS_AVC_FRAME_NUM_BITS - 4);
  vfs_put_ue(bw, 2);                          /* pic_order_cnt_type */
  vfs_put_ue(bw, 1);                          /* max_num_ref_frames */
  vfs_put_bit(bw, 0);                         /* gaps_in_frame_num */
  vfs_put_ue(bw, g->blkw - 1);
  vfs_put_ue(bw, g->blkh - 1);
  vfs_put_bit(bw, 1);                         /* frame_mbs_only */
  vfs_put_bit(bw, 1);                         /* direct_8x8_inference */
  vfs_put_bit(bw, crop_right != 0 || crop_bottom != 0);
  if (crop_right != 0 || crop_bottom != 0)
    {
      vfs_put_ue(bw, 0);
      vfs_put_ue(bw, crop_right);
      vfs_put_ue(bw, 0);
      vfs_put_ue(bw, crop_bottom);
    }

  vfs_put_bit(bw, 0);                         /* vui */
  vfs_trailing_bits(bw);

  vfs_nal_start(bw, &pps, 1);
  vfs_put_ue(bw, 0);                          /* pps id */
  vfs_put_ue(bw, 0);                          /* sps id */
  vfs_put_bit(bw, 0);                         /* CAVLC */
  vfs_put_bit(bw, 0);                         /* bottom_field_pic_order */
  vfs_put_ue(bw, 0);                          /* num_slice_groups_minus1 */
  vfs_put_ue(bw, 0);                          /* num_ref_idx_l0 - 1 */
  vfs_put_ue(bw, 0);                          /* num_ref_idx_l1 - 1 */
  vfs_put_bit(bw, 0);                         /* weighted_pred */
  vfs_put_bits(bw, 0, 2);                     /* weighted_bipred_idc */
  vfs_put_ue(bw, 0);                          /* pic_init_qp_minus26 */
  vfs_put_ue(bw, 0);                          /* pic_init_qs_minus26 */
  vfs_put_ue(bw, 0);                          /* chroma_qp_index_offset */
  vfs_put_bit(bw, 1);                         /* deblocking control */
  vfs_put_bit(bw, 0);                         /* constrained_intra_pred */
  vfs_put_bit(bw, 0);                         /* redundant_pic_cnt */
  vfs_trailing_bits(bw);
}

static void vfs_avc_pcm(FAR struct vfs_bitwriter_s *bw, uint32_t mb_type,
                        bool square)
{
  vfs_put_ue(bw, mb_type);
  vfs_align_zero(bw);
  vfs_put_pcm(bw, square);
}

static void vfs_avc_frame(FAR struct vfs_bitwriter_s *bw,
                          FAR const struct vfs_geom_s *g, uint32_t n)
{
  static const uint8_t idr = VFS_AVC_NAL_IDR;
  static const uint8_t slice = VFS_AVC_NAL_SLICE;
  uint32_t gopidx = n % VIDEO_FAKE_STREAM_GOP;
  bool key = gopidx == 0;
  uint16_t left = vfs_square_left(g, n);
  uint16_t prev = key ? left : vfs_square_left(g, n - 1);
  uint32_t skip = 0;
  int x;
  int y;

  if (key)
    {
      vfs_avc_headers(bw, g);
    }

  vfs_nal_start(bw, key ? &idr : &slice, 1);
  vfs_put_ue(bw, 0);                          /* first_mb_in_slice */
  vfs_put_ue(bw, key ? VFS_AVC_SLICE_I : VFS_AVC_SLICE_P);
  vfs_put_ue(bw, 0);                          /* pps id */
  vfs_put_bits(bw, gopidx, VFS_AVC_FRAME_NUM_BITS);
  if (key)
    {
      vfs_put_ue(bw, (n / VIDEO_FAKE_STREAM_GOP) & 1);  /* idr_pic_id */
    }
  else
    {
      vfs_put_bit(bw, 0);                     /* num_ref_idx override */
      vfs_put_bit(bw, 0);                     /* ref_pic_list_mod_l0 */
    }

  if (key)
    {
      vfs_put_bit(bw, 0);                     /* no_output_of_prior_pics */
      vfs_put_bit(bw, 0);                     /* long_term_reference */
    }
  else
    {
      vfs_put_bit(bw, 0);                     /* adaptive_ref_pic_marking */
    }

  vfs_put_ue(bw, 0);                          /* slice_qp_delta se(0) */
  vfs_put_ue(bw, 1);                          /* disable deblocking */

  for (y = 0; y < g->blkh; y++)
    {
      for (x = 0; x < g->blkw; x++)
        {
          bool square = vfs_in_square(g, left, x, y);

          if (!key)
            {
              if (!vfs_changed(g, left, prev, x, y))
                {
                  skip++;
                  continue;
                }

              vfs_put_ue(bw, skip);
              skip = 0;
              vfs_avc_pcm(bw, VFS_AVC_MB_P_I_PCM, square);
            }
          else if (vfs_key_needs_pcm(g, left, x, y))
            {
              vfs_avc_pcm(bw, VFS_AVC_MB_I_PCM, square);
            }
          else
            {
              /* The DC coeff_token table depends on nC, the coefficient
               * count of the left/above blocks: 16 for PCM, 0 here.
               */

              bool pcm_a = x > 0 && vfs_key_needs_pcm(g, left, x - 1, y);
              bool pcm_b = y > 0 && vfs_key_needs_pcm(g, left, x, y - 1);
              int nc;

              if (x > 0 && y > 0)
                {
                  nc = ((pcm_a ? 16 : 0) + (pcm_b ? 16 : 0) + 1) >> 1;
                }
              else
                {
                  nc = (pcm_a || pcm_b) ? 16 : 0;
                }

              vfs_put_ue(bw, VFS_AVC_MB_I16X16_DC);
              vfs_put_ue(bw, 0);              /* intra_chroma_pred DC */
              vfs_put_ue(bw, 0);              /* mb_qp_delta se(0) */
              if (nc < 2)
                {
                  vfs_put_bit(bw, 1);         /* coeff_token 0,0 */
                }
              else
                {
                  vfs_put_bits(bw, 3, 6);     /* coeff_token 0,0, nC>=8 */
                }
            }
        }
    }

  if (skip != 0)
    {
      vfs_put_ue(bw, skip);
    }

  vfs_trailing_bits(bw);
}

/****************************************************************************
 * HEVC
 ****************************************************************************/

static void vfs_cabac_put_bit(FAR struct vfs_cabac_s *c, uint32_t bit)
{
  if (c->first)
    {
      c->first = false;
    }
  else
    {
      vfs_put_bit(c->bw, bit);
    }

  for (; c->outstanding > 0; c->outstanding--)
    {
      vfs_put_bit(c->bw, 1 - bit);
    }
}

static void vfs_cabac_renorm(FAR struct vfs_cabac_s *c)
{
  while (c->range < 256)
    {
      if (c->low < 256)
        {
          vfs_cabac_put_bit(c, 0);
        }
      else if (c->low >= 512)
        {
          c->low -= 512;
          vfs_cabac_put_bit(c, 1);
        }
      else
        {
          c->low -= 256;
          c->outstanding++;
        }

      c->range <<= 1;
      c->low <<= 1;
    }
}

static void vfs_cabac_engine_init(FAR struct vfs_cabac_s *c)
{
  c->low = 0;
  c->range = 510;
  c->outstanding = 0;
  c->first = true;
}

static void vfs_cabac_init(FAR struct vfs_cabac_s *c,
                           FAR struct vfs_bitwriter_s *bw, bool intra)
{
  int i;

  c->bw = bw;
  for (i = 0; i < VFS_CTX_COUNT; i++)
    {
      int init = g_vfs_ctx_init[intra ? 0 : 1][i];
      int m = (init >> 4) * 5 - 45;
      int n = ((init & 15) << 3) - 16;
      int pre = ((m * VFS_HEVC_SLICE_QP) >> 4) + n;

      pre = MIN(MAX(pre, 1), 126);
      c->mps[i] = pre > 63;
      c->state[i] = pre > 63 ? pre - 64 : 63 - pre;
    }

  vfs_cabac_engine_init(c);
}

static void vfs_cabac_bin(FAR struct vfs_cabac_s *c, int ctx, uint32_t bin)
{
  uint8_t state = c->state[ctx];
  uint32_t lps = g_vfs_range_lps[state][(c->range >> 6) & 3];

  c->range -= lps;
  if (bin != c->mps[ctx])
    {
      c->low += c->range;
      c->range = lps;
      if (state == 0)
        {
          c->mps[ctx] = 1 - c->mps[ctx];
        }

      c->state[ctx] = g_vfs_trans_lps[state];
    }
  else
    {
      c->state[ctx] = MIN(state + 1, 62);
    }

  vfs_cabac_renorm(c);
}

static void vfs_cabac_bypass(FAR struct vfs_cabac_s *c, uint32_t bin)
{
  c->low <<= 1;
  if (bin)
    {
      c->low += c->range;
    }

  if (c->low >= 1024)
    {
      vfs_cabac_put_bit(c, 1);
      c->low -= 1024;
    }
  else if (c->low < 512)
    {
      vfs_cabac_put_bit(c, 0);
    }
  else
    {
      c->low -= 512;
      c->outstanding++;
    }
}

/* A terminating bin of 1 flushes the engine; the flush ends with a 1 bit
 * that doubles as rbsp_stop_one_bit, so only zero alignment follows.
 */

static void vfs_cabac_terminate(FAR struct vfs_cabac_s *c, uint32_t bin)
{
  c->range -= 2;
  if (bin)
    {
      c->low += c->range;
      c->range = 2;
      vfs_cabac_renorm(c);
      vfs_cabac_put_bit(c, (c->low >> 9) & 1);
      vfs_put_bits(c->bw, ((c->low >> 7) & 3) | 1, 2);
      vfs_align_zero(c->bw);
    }
  else
    {
      vfs_cabac_renorm(c);
    }
}

static void vfs_hevc_nal(FAR struct vfs_bitwriter_s *bw, uint8_t type)
{
  uint8_t header[2];

  header[0] = type << 1;
  header[1] = 1;                              /* layer 0, temporal id 0 */
  vfs_nal_start(bw, header, 2);
}

static void vfs_hevc_ptl(FAR struct vfs_bitwriter_s *bw)
{
  vfs_put_bits(bw, 1, 8);                     /* space 0, tier 0, Main */
  vfs_put_bits(bw, 0x60000000, 32);           /* compatible: Main, Main10 */
  vfs_put_bits(bw, 9, 4);                     /* progressive, frame only */
  vfs_put_bits(bw, 0, 22);                    /* 44 reserved bits */
  vfs_put_bits(bw, 0, 22);
  vfs_put_bits(bw, 186, 8);                   /* level 6.2 */
}

static void vfs_hevc_headers(FAR struct vfs_bitwriter_s *bw,
                             FAR const struct vfs_geom_s *g)
{
  uint32_t crop_right = (g->blkw * VFS_BLK - g->width) / 2;
  uint32_t crop_bottom = (g->blkh * VFS_BLK - g->height) / 2;

  vfs_hevc_nal(bw, VFS_HEVC_NAL_VPS);
  vfs_put_bits(bw, 0, 4);                     /* vps id */
  vfs_put_bits(bw, 3, 2);                     /* base layer flags */
  vfs_put_bits(bw, 0, 6);                     /* max_layers_minus1 */
  vfs_put_bits(bw, 0, 3);                     /* max_sub_layers_minus1 */
  vfs_put_bit(bw, 1);                         /* temporal_id_nesting */
  vfs_put_bits(bw, 0xffff, 16);
  vfs_hevc_ptl(bw);
  vfs_put_bit(bw, 1);                         /* sub_layer_ordering_info */
  vfs_put_ue(bw, 1);                          /* max_dec_pic_buffering - 1 */
  vfs_put_ue(bw, 0);                          /* max_num_reorder_pics */
  vfs_put_ue(bw, 0);                          /* max_latency_increase */
  vfs_put_bits(bw, 0, 6);                     /* max_layer_id */
  vfs_put_ue(bw, 0);                          /* num_layer_sets_minus1 */
  vfs_put_bit(bw, 0);                         /* timing_info */
  vfs_put_bit(bw, 0);                         /* extension */
  vfs_trailing_bits(bw);

  vfs_hevc_nal(bw, VFS_HEVC_NAL_SPS);
  vfs_put_bits(bw, 0, 4);                     /* vps id */
  vfs_put_bits(bw, 0, 3);                     /* max_sub_layers_minus1 */
  vfs_put_bit(bw, 1);                         /* temporal_id_nesting */
  vfs_hevc_ptl(bw);
  vfs_put_ue(bw, 0);                          /* sps id */
  vfs_put_ue(bw, 1);                          /* 4:2:0 */
  vfs_put_ue(bw, g->blkw * VFS_BLK);
  vfs_put_ue(bw, g->blkh * VFS_BLK);
  vfs_put_bit(bw, crop_right != 0 || crop_bottom != 0);
  if (crop_right != 0 || crop_bottom != 0)
    {
      vfs_put_ue(bw, 0);
      vfs_put_ue(bw, crop_right);
      vfs_put_ue(bw, 0);
      vfs_put_ue(bw, crop_bottom);
    }

  vfs_put_ue(bw, 0);                          /* luma bit depth - 8 */
  vfs_put_ue(bw, 0);                          /* chroma bit depth - 8 */
  vfs_put_ue(bw, VFS_HEVC_POC_BITS - 4);
  vfs_put_bit(bw, 1);                         /* sub_layer_ordering_info */
  vfs_put_ue(bw, 1);                          /* max_dec_pic_buffering - 1 */
  vfs_put_ue(bw, 0);                          /* max_num_reorder_pics */
  vfs_put_ue(bw, 0);                          /* max_latency_increase */
  vfs_put_ue(bw, 1);                          /* min CB 16 */
  vfs_put_ue(bw, 0);                          /* CTB = min CB */
  vfs_put_ue(bw, 0);                          /* min TB 4 */
  vfs_put_ue(bw, 2);                          /* max TB 16 */
  vfs_put_ue(bw, 0);                          /* max_th_depth_inter */
  vfs_put_ue(bw, 0);                          /* max_th_depth_intra */
  vfs_put_bit(bw, 0);                         /* scaling_list */
  vfs_put_bit(bw, 0);                         /* amp */
  vfs_put_bit(bw, 0);                         /* sao */
  vfs_put_bit(bw, 1);                         /* pcm */
  vfs_put_bits(bw, 7, 4);                     /* pcm luma depth - 1 */
  vfs_put_bits(bw, 7, 4);                     /* pcm chroma depth - 1 */
  vfs_put_ue(bw, 1);                          /* min PCM CB 16 */
  vfs_put_ue(bw, 0);                          /* max PCM CB 16 */
  vfs_put_bit(bw, 1);                         /* pcm_loop_filter_disabled */
  vfs_put_ue(bw, 1);                          /* num_short_term_rps */
  vfs_put_ue(bw, 1);                          /* rps: one negative pic */
  vfs_put_ue(bw, 0);                          /* no positive pic */
  vfs_put_ue(bw, 0);                          /* delta_poc_s0 = -1 */
  vfs_put_bit(bw, 1);                         /* used_by_curr_pic */
  vfs_put_bit(bw, 0);                         /* long_term_ref_pics */
  vfs_put_bit(bw, 0);                         /* temporal_mvp */
  vfs_put_bit(bw, 0);                         /* strong_intra_smoothing */
  vfs_put_bit(bw, 0);                         /* vui */
  vfs_put_bit(bw, 0);                         /* extension */
  vfs_trailing_bits(bw);

  vfs_hevc_nal(bw, VFS_HEVC_NAL_PPS);
  vfs_put_ue(bw, 0);                          /* pps id */
  vfs_put_ue(bw, 0);                          /* sps id */
  vfs_put_bits(bw, 0, 7);                     /* dependent slices .. */
  vfs_put_ue(bw, 0);                          /* num_ref_idx_l0 - 1 */
  vfs_put_ue(bw, 0);                          /* num_ref_idx_l1 - 1 */
  vfs_put_ue(bw, 0);                          /* init_qp_minus26 se(0) */
  vfs_put_bits(bw, 0, 3);                     /* constrained intra .. */
  vfs_put_ue(bw, 0);                          /* cb_qp_offset se(0) */
  vfs_put_ue(bw, 0);                          /* cr_qp_offset se(0) */
  vfs_put_bits(bw, 0, 7);                     /* chroma offsets .. */
  vfs_put_bits(bw, 5, 3);                     /* deblocking: disabled */
  vfs_put_bits(bw, 0, 2);                     /* scaling list, list mod */
  vfs_put_ue(bw, 0);                          /* parallel_merge_level - 2 */
  vfs_put_bit(bw, 0);                         /* slice header extension */
  vfs_put_bit(bw, 0);                         /* extension */
  vfs_trailing_bits(bw);
}

static void vfs_hevc_pcm(FAR struct vfs_cabac_s *c, bool square)
{
  vfs_cabac_bin(c, VFS_CTX_PART_MODE, 1);     /* PART_2Nx2N */
  vfs_cabac_terminate(c, 1);                  /* pcm_flag */
  vfs_put_pcm(c->bw, square);
  vfs_cabac_engine_init(c);
}

static void vfs_hevc_frame(FAR struct vfs_bitwriter_s *bw,
                           FAR const struct vfs_geom_s *g, uint32_t n)
{
  struct vfs_cabac_s cabac;
  uint32_t gopidx = n % VIDEO_FAKE_STREAM_GOP;
  bool key = gopidx == 0;
  uint16_t left = vfs_square_left(g, n);
  uint16_t prev = key ? left : vfs_square_left(g, n - 1);
  int x;
  int y;

  if (key)
    {
      vfs_hevc_headers(bw, g);
    }

  vfs_hevc_nal(bw, key ? VFS_HEVC_NAL_IDR : VFS_HEVC_NAL_TRAIL_R);
  vfs_put_bit(bw, 1);                         /* first slice segment */
  if (key)
    {
      vfs_put_bit(bw, 0);                     /* no_output_of_prior_pics */
    }

  vfs_put_ue(bw, 0);                          /* pps id */
  vfs_put_ue(bw, key ? VFS_HEVC_SLICE_I : VFS_HEVC_SLICE_P);
  if (!key)
    {
      vfs_put_bits(bw, gopidx, VFS_HEVC_POC_BITS);
      vfs_put_bit(bw, 1);                     /* short_term_rps from sps */
      vfs_put_bit(bw, 0);                     /* num_ref_idx override */
      vfs_put_ue(bw, 4);                      /* one merge candidate */
    }

  vfs_put_ue(bw, 0);                          /* slice_qp_delta se(0) */
  vfs_put_bit(bw, 1);                         /* byte_alignment() */
  vfs_align_zero(bw);

  vfs_cabac_init(&cabac, bw, key);

  for (y = 0; y < g->blkh; y++)
    {
      for (x = 0; x < g->blkw; x++)
        {
          bool square = vfs_in_square(g, left, x, y);

          if (!key)
            {
              int inc = (x > 0 && !vfs_changed(g, left, prev, x - 1, y)) +
                        (y > 0 && !vfs_changed(g, left, prev, x, y - 1));

              if (!vfs_changed(g, left, prev, x, y))
                {
                  vfs_cabac_bin(&cabac, VFS_CTX_SKIP + inc, 1);
                }
              else
                {
                  vfs_cabac_bin(&cabac, VFS_CTX_SKIP + inc, 0);
                  vfs_cabac_bin(&cabac, VFS_CTX_PRED_MODE, 1);
                  vfs_hevc_pcm(&cabac, square);
                }
            }
          else if (vfs_key_needs_pcm(g, left, x, y))
            {
              vfs_hevc_pcm(&cabac, square);
            }
          else
            {
              /* With every neighbour DC or PCM the MPM list is
               * {planar, DC, vertical}, so DC is mpm_idx 1.
               */

              vfs_cabac_bin(&cabac, VFS_CTX_PART_MODE, 1);
              vfs_cabac_terminate(&cabac, 0);           /* pcm_flag */
              vfs_cabac_bin(&cabac, VFS_CTX_PREV_INTRA, 1);
              vfs_cabac_bypass(&cabac, 1);              /* mpm_idx 1 */
              vfs_cabac_bypass(&cabac, 0);
              vfs_cabac_bin(&cabac, VFS_CTX_CHROMA, 0); /* as luma */
              vfs_cabac_bin(&cabac, VFS_CTX_CBF_CHROMA, 0);
              vfs_cabac_bin(&cabac, VFS_CTX_CBF_CHROMA, 0);
              vfs_cabac_bin(&cabac, VFS_CTX_CBF_LUMA, 0);
            }

          vfs_cabac_terminate(&cabac, x == g->blkw - 1 &&
                                      y == g->blkh - 1);
        }
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

bool video_fake_stream_supported(uint32_t format, uint16_t width,
                                 uint16_t height)
{
  return (format == IMGDATA_PIX_FMT_H264 ||
          format == IMGDATA_PIX_FMT_HEVC) &&
         width > 0 && height > 0 && (width & 1) == 0 && (height & 1) == 0;
}

uint32_t video_fake_stream_max_len(uint32_t format, uint16_t width,
                                   uint16_t height)
{
  struct vfs_geom_s g;
  uint32_t pcm;

  if (!video_fake_stream_supported(format, width, height))
    {
      return 0;
    }

  /* A key frame codes the square and its right/bottom border as PCM, a
   * P frame at most the square's old and new place.  Raw samples are never
   * zero, so emulation prevention cannot grow them.
   */

  vfs_geom(&g, width, height);
  pcm = MAX(g.side * g.side + 2 * g.side, 2 * g.side * g.side);
  return VFS_HEADER_BYTES + pcm * VFS_BLK_BYTES +
         (uint32_t)g.blkw * g.blkh * VFS_BLK_OVERHEAD;
}

uint32_t video_fake_stream_encode(uint32_t format, uint16_t width,
                                  uint16_t height, uint32_t n,
                                  FAR uint8_t *buf, uint32_t size,
                                  FAR uint32_t *flags)
{
  struct vfs_bitwriter_s bw;
  struct vfs_geom_s g;

  if (!video_fake_stream_supported(format, width, height))
    {
      return 0;
    }

  memset(&bw, 0, sizeof(bw));
  bw.buf = buf;
  bw.size = size;
  vfs_geom(&g, width, height);

  if (format == IMGDATA_PIX_FMT_H264)
    {
      vfs_avc_frame(&bw, &g, n);
    }
  else
    {
      vfs_hevc_frame(&bw, &g, n);
    }

  if (bw.overflow)
    {
      return 0;
    }

  *flags = n % VIDEO_FAKE_STREAM_GOP == 0 ? V4L2_BUF_FLAG_KEYFRAME :
                                            V4L2_BUF_FLAG_PFRAME;
  return bw.pos;
}
