/****************************************************************************
 * arch/sim/src/sim/sim_jpegdec.c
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

#include <errno.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <jpeglib.h>
#include <nuttx/kmalloc.h>
#include <nuttx/video/video.h>

#include "sim_jpegdec.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Alias hides the mixed-case libjpeg enum from nxstyle. */

#define SIM_JPEG_JCS_YCBCR JCS_YCbCr

#define SIM_JPEG_MAX_COMPONENTS 3
#define SIM_JPEG_MAX_SAMPLING 4

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct sim_jpegdec_s
{
  struct jpeg_decompress_struct cinfo;
  struct jpeg_error_mgr         jerr;
  jmp_buf                       env;
  void                         *scratch;
  JSAMPROW                     *rowptrs;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void sim_jpegdec_error_exit(j_common_ptr cinfo)
{
  struct sim_jpegdec_s *priv = (struct sim_jpegdec_s *)cinfo->client_data;

  longjmp(priv->env, 1);
}

static void sim_jpegdec_output_message(j_common_ptr cinfo)
{
  /* Warnings are not fatal; keep the console quiet. */

  (void)cinfo;
}

static int sim_jpegdec_need(uint32_t w, uint32_t h, uint32_t out_fmt,
                            uint64_t *need)
{
  uint64_t ysize = (uint64_t)w * h;
  uint64_t cw = ((uint64_t)w + 1) / 2;
  uint64_t ch = ((uint64_t)h + 1) / 2;

  switch (out_fmt)
    {
      case V4L2_PIX_FMT_YUV420:
      case V4L2_PIX_FMT_NV12:
        *need = ysize + 2 * cw * ch;
        return OK;

      case V4L2_PIX_FMT_RGB24:
      case V4L2_PIX_FMT_BGR24:
        *need = ysize * 3;
        return OK;

      case V4L2_PIX_FMT_XRGB32:
      case V4L2_PIX_FMT_XBGR32:
        *need = ysize * 4;
        return OK;

      default:
        return -EINVAL;
    }
}

/* Store one RGB triplet in the requested capture format.  The padding
 * byte of the 32 bit formats is 0xff, matching libjpeg-turbo.
 */

static void sim_jpegdec_store_rgb(uint8_t *dst, uint32_t out_fmt,
                                  uint8_t r, uint8_t g, uint8_t b)
{
  switch (out_fmt)
    {
      case V4L2_PIX_FMT_RGB24:
        dst[0] = r;
        dst[1] = g;
        dst[2] = b;
        break;

      case V4L2_PIX_FMT_BGR24:
        dst[0] = b;
        dst[1] = g;
        dst[2] = r;
        break;

      case V4L2_PIX_FMT_XRGB32:
        dst[0] = 0xff;
        dst[1] = r;
        dst[2] = g;
        dst[3] = b;
        break;

      case V4L2_PIX_FMT_XBGR32:
        dst[0] = 0xff;
        dst[1] = b;
        dst[2] = g;
        dst[3] = r;
        break;

      default:
        break;
    }
}

/* Decode to packed YUV420P or NV12 with the raw data interface.  Decode
 * the JPEG's own component sampling into scratch buffers, then copy luma
 * and resample chroma to 4:2:0, so 4:2:2 and other samplings do not
 * overrun the caller buffer.
 */

static int sim_jpegdec_decode_yuv(struct sim_jpegdec_s *priv,
                                  void *dst, uint32_t *dst_size,
                                  uint32_t out_fmt)
{
  struct jpeg_decompress_struct *cinfo = &priv->cinfo;
  JSAMPARRAY                    planes[SIM_JPEG_MAX_COMPONENTS];
  uint32_t                      hstep[SIM_JPEG_MAX_COMPONENTS];
  uint32_t                      vstep[SIM_JPEG_MAX_COMPONENTS];
  uint32_t                      cstride[SIM_JPEG_MAX_COMPONENTS];
  uint32_t                      crows[SIM_JPEG_MAX_COMPONENTS];
  size_t                        coff[SIM_JPEG_MAX_COMPONENTS];
  size_t                        scratch_size = 0;
  uint32_t                      total_rows = 0;
  uint32_t                      max_h = 1;
  uint32_t                      max_v = 1;
  uint32_t                      read_rows;
  uint32_t                      ncomp;
  uint32_t                      w;
  uint32_t                      h;
  uint32_t                      cw;
  uint32_t                      ch;
  uint32_t                      y;
  uint32_t                      i;
  uint32_t                      p;
  uint32_t                      crow;
  uint8_t                      *ydst = dst;
  uint8_t                      *udst;
  uint8_t                      *vdst;
  uint32_t                      roff[SIM_JPEG_MAX_COMPONENTS];
  bool                          gray = false;
  int                           ret = -EINVAL;

  if (cinfo->num_components == 3 &&
      cinfo->jpeg_color_space == SIM_JPEG_JCS_YCBCR)
    {
      ncomp = 3;
    }
  else if (cinfo->num_components == 1 &&
           cinfo->jpeg_color_space == JCS_GRAYSCALE)
    {
      gray = true;
      ncomp = 1;
    }
  else
    {
      return -EINVAL;
    }

  for (p = 0; p < ncomp; p++)
    {
      uint32_t hs = cinfo->comp_info[p].h_samp_factor;
      uint32_t vs = cinfo->comp_info[p].v_samp_factor;

      if (hs == 0 || vs == 0 ||
          hs > SIM_JPEG_MAX_SAMPLING || vs > SIM_JPEG_MAX_SAMPLING)
        {
          return -EINVAL;
        }

      if (hs > max_h)
        {
          max_h = hs;
        }

      if (vs > max_v)
        {
          max_v = vs;
        }
    }

  if (cinfo->comp_info[0].h_samp_factor != max_h ||
      cinfo->comp_info[0].v_samp_factor != max_v)
    {
      return -EINVAL;
    }

  for (p = 0; p < ncomp; p++)
    {
      uint32_t hs = cinfo->comp_info[p].h_samp_factor;
      uint32_t vs = cinfo->comp_info[p].v_samp_factor;

      if (max_h % hs != 0 || max_v % vs != 0)
        {
          return -EINVAL;
        }

      hstep[p]    = max_h / hs;
      vstep[p]    = max_v / vs;
      cstride[p]  = cinfo->comp_info[p].width_in_blocks * DCTSIZE;
      crows[p]    = vs * DCTSIZE;
      coff[p]     = scratch_size;
      roff[p]     = total_rows;
      scratch_size += (size_t)crows[p] * cstride[p];
      total_rows  += crows[p];
    }

  read_rows = max_v * DCTSIZE;

  priv->scratch = kmm_malloc(scratch_size);
  if (priv->scratch == NULL)
    {
      return -ENOMEM;
    }

  priv->rowptrs = kmm_malloc((size_t)total_rows * sizeof(JSAMPROW));
  if (priv->rowptrs == NULL)
    {
      kmm_free(priv->scratch);
      priv->scratch = NULL;
      return -ENOMEM;
    }

  for (p = 0; p < ncomp; p++)
    {
      planes[p] = &priv->rowptrs[roff[p]];
      for (i = 0; i < crows[p]; i++)
        {
          priv->rowptrs[roff[p] + i] =
            (JSAMPROW)((uint8_t *)priv->scratch + coff[p] +
                       (size_t)i * cstride[p]);
        }
    }

  for (p = ncomp; p < SIM_JPEG_MAX_COMPONENTS; p++)
    {
      planes[p] = NULL;
    }

  cinfo->raw_data_out = TRUE;
  jpeg_start_decompress(cinfo);

  w = cinfo->output_width;
  h = cinfo->output_height;
  cw = (w + 1) / 2;
  ch = (h + 1) / 2;

  udst = ydst + (size_t)w * h;
  vdst = udst + (size_t)cw * ch;

  /* A grayscale image has no chroma; 0x80 is neutral. */

  if (gray)
    {
      memset(udst, 0x80, (size_t)2 * cw * ch);
    }

  for (y = 0; y < h; y += read_rows)
    {
      jpeg_read_raw_data(cinfo, planes, read_rows);

      for (i = 0; i < crows[0] && y + i < h; i++)
        {
          memcpy(ydst + (size_t)(y + i) * w, planes[0][i], w);
        }

      if (gray)
        {
          continue;
        }

      for (crow = y / 2; crow < ch && 2 * crow < y + read_rows; crow++)
        {
          uint32_t srcrow[2];
          uint32_t x;

          for (p = 0; p < 2; p++)
            {
              uint64_t lrow = (uint64_t)2 * crow;
              uint64_t grow = (lrow / vstep[p + 1]);
              uint64_t base = (uint64_t)y *
                              cinfo->comp_info[p + 1].v_samp_factor / max_v;

              if (grow < base || grow - base >= crows[p + 1])
                {
                  return -EINVAL;
                }

              srcrow[p] = (uint32_t)(grow - base);
            }

          if (out_fmt == V4L2_PIX_FMT_NV12)
            {
              uint8_t *uv = udst + (size_t)crow * cw * 2;

              for (x = 0; x < cw; x++)
                {
                  uint32_t cu = (2 * x) / hstep[1];
                  uint32_t cv = (2 * x) / hstep[2];

                  uv[2 * x]     = planes[1][srcrow[0]][cu];
                  uv[2 * x + 1] = planes[2][srcrow[1]][cv];
                }
            }
          else
            {
              for (x = 0; x < cw; x++)
                {
                  uint32_t cu = (2 * x) / hstep[1];
                  uint32_t cv = (2 * x) / hstep[2];

                  udst[(size_t)crow * cw + x] = planes[1][srcrow[0]][cu];
                  vdst[(size_t)crow * cw + x] = planes[2][srcrow[1]][cv];
                }
            }
        }
    }

  *dst_size = (uint32_t)((uint64_t)w * h + 2 * (uint64_t)cw * ch);
  ret = OK;
  return ret;
}

/* Decode to an RGB format through the scanline interface.  Any input
 * sampling works here because libjpeg upsamples to full resolution.
 */

static int sim_jpegdec_decode_rgb(struct sim_jpegdec_s *priv,
                                  void *dst, uint32_t *dst_size,
                                  uint32_t out_fmt)
{
  struct jpeg_decompress_struct *cinfo = &priv->cinfo;
  uint32_t                      w;
  uint32_t                      h;
  uint32_t                      bpp;
  uint32_t                      row;
  uint32_t                      x;
  uint8_t                      *row_rgb;
  uint8_t                      *row_src;
  bool                          gray;
  JSAMPROW                      rowptr;

  gray = cinfo->num_components == 1 &&
         cinfo->jpeg_color_space == JCS_GRAYSCALE;
  if (!gray && cinfo->num_components != 3)
    {
      return -EINVAL;
    }

  switch (out_fmt)
    {
      case V4L2_PIX_FMT_RGB24:
      case V4L2_PIX_FMT_BGR24:
        bpp = 3;
        break;

      case V4L2_PIX_FMT_XRGB32:
      case V4L2_PIX_FMT_XBGR32:
        bpp = 4;
        break;

      default:
        return -EINVAL;
    }

  cinfo->out_color_space = gray ? JCS_GRAYSCALE : JCS_RGB;
  jpeg_start_decompress(cinfo);

  w = cinfo->output_width;
  h = cinfo->output_height;

  priv->scratch = kmm_malloc((size_t)w * (gray ? 4 : 3));
  if (priv->scratch == NULL)
    {
      return -ENOMEM;
    }

  row_src = priv->scratch;
  row_rgb = gray ? row_src + w : row_src;

  for (row = 0; row < h; row++)
    {
      rowptr = (JSAMPROW)row_src;
      jpeg_read_scanlines(cinfo, &rowptr, 1);

      if (gray)
        {
          for (x = 0; x < w; x++)
            {
              row_rgb[3 * x]     = row_src[x];
              row_rgb[3 * x + 1] = row_src[x];
              row_rgb[3 * x + 2] = row_src[x];
            }
        }

      for (x = 0; x < w; x++)
        {
          sim_jpegdec_store_rgb((uint8_t *)dst + (size_t)(row * w + x) * bpp,
                                out_fmt, row_rgb[3 * x],
                                row_rgb[3 * x + 1], row_rgb[3 * x + 2]);
        }
    }

  *dst_size = (uint32_t)((uint64_t)w * h * bpp);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

void *sim_jpegdec_open(void)
{
  struct sim_jpegdec_s *priv;

  priv = kmm_zalloc(sizeof(struct sim_jpegdec_s));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->cinfo.err = jpeg_std_error(&priv->jerr);
  priv->jerr.error_exit = sim_jpegdec_error_exit;
  priv->jerr.output_message = sim_jpegdec_output_message;
  priv->cinfo.client_data = priv;

  jpeg_create_decompress(&priv->cinfo);
  return priv;
}

void sim_jpegdec_close(void *dec)
{
  struct sim_jpegdec_s *priv = (struct sim_jpegdec_s *)dec;

  if (priv != NULL)
    {
      kmm_free(priv->scratch);
      kmm_free(priv->rowptrs);
      jpeg_destroy_decompress(&priv->cinfo);
      kmm_free(priv);
    }
}

int sim_jpegdec_decode(void *dec,
                       const void *src, uint32_t src_size,
                       void *dst, uint32_t dst_len, uint32_t *dst_size,
                       uint32_t *width, uint32_t *height,
                       uint32_t out_fmt)
{
  struct sim_jpegdec_s *priv = (struct sim_jpegdec_s *)dec;
  uint64_t              need;
  int                   ret;

  if (priv == NULL || src == NULL || dst == NULL)
    {
      return -EINVAL;
    }

  if (setjmp(priv->env))
    {
      kmm_free(priv->scratch);
      kmm_free(priv->rowptrs);
      priv->scratch = NULL;
      priv->rowptrs = NULL;
      jpeg_abort_decompress(&priv->cinfo);
      return -EIO;
    }

  jpeg_mem_src(&priv->cinfo, (const unsigned char *)src, src_size);
  if (jpeg_read_header(&priv->cinfo, TRUE) != JPEG_HEADER_OK)
    {
      jpeg_abort_decompress(&priv->cinfo);
      return -EIO;
    }

  ret = sim_jpegdec_need(priv->cinfo.image_width,
                         priv->cinfo.image_height, out_fmt, &need);
  if (ret < 0)
    {
      jpeg_abort_decompress(&priv->cinfo);
      return ret;
    }

  /* The stream, not S_FMT, decides the picture size. */

  if (need > dst_len)
    {
      jpeg_abort_decompress(&priv->cinfo);
      return -ENOSPC;
    }

  switch (out_fmt)
    {
      case V4L2_PIX_FMT_YUV420:
      case V4L2_PIX_FMT_NV12:
        ret = sim_jpegdec_decode_yuv(priv, dst, dst_size, out_fmt);
        break;

      case V4L2_PIX_FMT_RGB24:
      case V4L2_PIX_FMT_BGR24:
      case V4L2_PIX_FMT_XRGB32:
      case V4L2_PIX_FMT_XBGR32:
        ret = sim_jpegdec_decode_rgb(priv, dst, dst_size, out_fmt);
        break;

      default:
        ret = -EINVAL;
        break;
    }

  kmm_free(priv->scratch);
  kmm_free(priv->rowptrs);
  priv->scratch = NULL;
  priv->rowptrs = NULL;

  if (ret != 0)
    {
      jpeg_abort_decompress(&priv->cinfo);
      return ret;
    }

  *width = priv->cinfo.output_width;
  *height = priv->cinfo.output_height;
  jpeg_finish_decompress(&priv->cinfo);
  return OK;
}
