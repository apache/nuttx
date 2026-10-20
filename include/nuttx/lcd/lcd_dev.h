/****************************************************************************
 * include/nuttx/lcd/lcd_dev.h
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

#ifndef __INCLUDE_NUTTX_LCD_LCD_DEV_H
#define __INCLUDE_NUTTX_LCD_LCD_DEV_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/input/ioctl.h>
#include <nuttx/lcd/lcd.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Type Definitions
 ****************************************************************************/

#define LCDDEVIO_PUTRUN       _LCDIOCW(0, struct lcddev_run_s)    /* Arg: const struct lcddev_run_s* */
#define LCDDEVIO_PUTAREA      _LCDIOCW(1, struct lcddev_area_s)   /* Arg: const struct lcddev_area_s* */
#define LCDDEVIO_GETRUN       _LCDIOCW(2, struct lcddev_run_s)    /* Arg: struct lcddev_run_s* */
#define LCDDEVIO_GETAREA      _LCDIOCW(3, struct lcddev_area_s)   /* Arg: struct lcddev_area_s* */
#define LCDDEVIO_GETPOWER     _LCDIOCR(4, int)                    /* Arg: int* */
#define LCDDEVIO_SETPOWER     _LCDIOC(5)                          /* Arg: int */
#define LCDDEVIO_GETCONTRAST  _LCDIOCR(6, int)                    /* Arg: int* */
#define LCDDEVIO_SETCONTRAST  _LCDIOC(7)                          /* Arg: unsigned int */
#define LCDDEVIO_GETPLANEINFO _LCDIOCR(8, struct lcd_planeinfo_s) /* Arg: struct lcd_planeinfo_s* */
#define LCDDEVIO_GETVIDEOINFO _LCDIOCR(9, struct fb_videoinfo_s)  /* Arg: struct fb_videoinfo_s* */
#define LCDDEVIO_SETPLANENO   _LCDIOC(10)                         /* Arg: int */

#ifdef CONFIG_FB_CMAP
#define LCDDEVIO_GETCMAP      _LCDIOCWR(11, struct fb_cmap_s) /* Arg: struct fb_cmap_s* */
#define LCDDEVIO_PUTCMAP      _LCDIOCW(12, struct fb_cmap_s)  /* Arg: const struct fb_cmap_s* */
#endif

#ifdef CONFIG_FB_HWCURSOR
#define LCDDEVIO_GETCURSOR    _LCDIOCR(13, struct fb_cursorattrib_s) /* Arg: struct fb_cursorattrib_s* */
#define LCDDEVIO_SETCURSOR    _LCDIOCW(14, struct fb_setcursor_s)    /* Arg: struct fb_setcursor_s* */
#endif

#define LCDDEVIO_SETFRAMERATE _LCDIOC(15)       /* Arg: int */
#define LCDDEVIO_GETFRAMERATE _LCDIOCR(16, int) /* Arg: int* */

#define LCDDEVIO_GETAREAALIGN _LCDIOCR(17, struct lcddev_area_align_s) /* Arg: struct lcddev_area_align_s* */

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

struct lcddev_run_s
{
  fb_coord_t row;
  fb_coord_t col;
  FAR uint8_t *data;
  size_t npixels;
};

struct lcddev_area_s
{
  fb_coord_t row_start;
  fb_coord_t row_end;
  fb_coord_t col_start;
  fb_coord_t col_end;
  fb_coord_t stride;               /* row stride in bytes */
  FAR uint8_t *data;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: lcddev_register
 *
 * Description:
 *   Register the lcd_dev character driver as the specified device.
 *
 * Input Parameters:
 *   devno - The LCD device number.
 *
 * Returned Value:
 *   Zero (OK) is returned on success.  Otherwise a negated errno value is
 *   returned to indicate the nature of the failure.
 *
 ****************************************************************************/

int lcddev_register(int devno);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_LCD_LCD_DEV_H */
