/****************************************************************************
 * boards/arm/pp502x/apple-ipod-video/src/pp502x_lcd.c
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

/* The panel is driven by a BCM2722 video co-processor on the external bus.
 * The boot ROM sets up the bus window and starts the co-processor's
 * firmware before it loads the OS image; this driver relies on that and
 * does not load co-processor firmware.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>

#include <nuttx/board.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <nuttx/lcd/lcd.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/pp502x_sysctl.h"
#include "pp502x_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Host window: one register per 64 KiB from the base of the window */

#define BCM_BASE                0x30000000
#define BCM_DATA                (BCM_BASE + 0x00000)  /* Data port */
#define BCM_WRADDR              (BCM_BASE + 0x10000)  /* Write address */
#define BCM_RDADDR              (BCM_BASE + 0x20000)  /* Read address */
#define BCM_CONTROL             (BCM_BASE + 0x30000)  /* Status, doorbell */

#define BCM_CONTROL_WRRDY       (1 << 1)  /* Write address accepted */
#define BCM_CONTROL_RDRDY       (1 << 4)  /* Read data available */
#define BCM_CONTROL_DOORBELL    0x31      /* Run the mailbox command */
#define BCM_RDADDR_READY        (1 << 0)  /* Ready for a read address */

/* Addresses inside the co-processor */

#define BCM_MAILBOX             0x000001f8
#define BCM_FRAME               0x000e0000

/* A command word holds the command in the low half-word and its
 * complement in the high one.  While it runs the mailbox reads back the
 * command word or BCM_MAILBOX_BUSY.
 */

#define BCM_CMD(n)              ((((uint32_t)~(n) & 0xffff) << 16) | (n))
#define BCM_CMD_LCD_UPDATE      0
#define BCM_MAILBOX_BUSY        0x0000ffff
#define BCM_UPDATE_WORD         BCM_CMD(BCM_CMD_LCD_UPDATE)

/* GPO32 output that switches the co-processor's power */

#define BCM_GPO32_POWER         (1 << 14)

#define LCD_XRES                320
#define LCD_YRES                240
#define LCD_BPP                 16
#define LCD_STRIDE              (LCD_XRES * LCD_BPP / 8)

/* Timing, in milliseconds */

#define BCM_WAIT_MS             100  /* Any ready bit */
#define BCM_STALL_MS            50   /* An update still running is lost */
#define BL_OFF_MS               50   /* Backlight circuit off time */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pp502x_lcd_s
{
  struct lcd_dev_s dev;      /* Must be first */
  mutex_t          lock;     /* Serializes access to the host window */
  int              power;    /* Current power setting */
  bool             resync;   /* Last update failed; send the whole frame */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int pp502x_lcd_putrun(FAR struct lcd_dev_s *dev, fb_coord_t row,
                             fb_coord_t col, FAR const uint8_t *buffer,
                             size_t npixels);
static int pp502x_lcd_putarea(FAR struct lcd_dev_s *dev,
                              fb_coord_t row_start, fb_coord_t row_end,
                              fb_coord_t col_start, fb_coord_t col_end,
                              FAR const uint8_t *buffer, fb_coord_t stride);
static int pp502x_lcd_getrun(FAR struct lcd_dev_s *dev, fb_coord_t row,
                             fb_coord_t col, FAR uint8_t *buffer,
                             size_t npixels);

static int pp502x_lcd_getvideoinfo(FAR struct lcd_dev_s *dev,
                                   FAR struct fb_videoinfo_s *vinfo);
static int pp502x_lcd_getplaneinfo(FAR struct lcd_dev_s *dev,
                                   unsigned int planeno,
                                   FAR struct lcd_planeinfo_s *pinfo);

static int pp502x_lcd_getpower(FAR struct lcd_dev_s *dev);
static int pp502x_lcd_setpower(FAR struct lcd_dev_s *dev, int power);
static int pp502x_lcd_getcontrast(FAR struct lcd_dev_s *dev);
static int pp502x_lcd_setcontrast(FAR struct lcd_dev_s *dev,
                                  unsigned int contrast);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Copy of the co-processor's frame buffer, from which updates are sent
 * widened to whole 32-bit pixel pairs.
 */

static uint16_t g_shadow[LCD_XRES * LCD_YRES];

static uint16_t g_runbuffer[LCD_XRES];

static const uint32_t g_blpins[] =
{
  GPIO_BL_ENABLE, GPIO_BL_STEP, GPIO_BL_LED
};

static const struct fb_videoinfo_s g_videoinfo =
{
  .fmt     = FB_FMT_RGB16_565,
  .xres    = LCD_XRES,
  .yres    = LCD_YRES,
  .nplanes = 1,
};

static struct pp502x_lcd_s g_lcd =
{
  .dev =
  {
    .getvideoinfo = pp502x_lcd_getvideoinfo,
    .getplaneinfo = pp502x_lcd_getplaneinfo,
    .getpower     = pp502x_lcd_getpower,
    .setpower     = pp502x_lcd_setpower,
    .getcontrast  = pp502x_lcd_getcontrast,
    .setcontrast  = pp502x_lcd_setcontrast,
  },
  .lock = NXMUTEX_INITIALIZER,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_bcm_wait
 *
 * Description:
 *   Poll a host window register until a ready bit is set.  The bits never
 *   come up while the co-processor is asleep or unpowered, so the wait is
 *   bounded.
 *
 ****************************************************************************/

static int pp502x_bcm_wait(uintptr_t reg, uint16_t bit)
{
  clock_t start = clock_systime_ticks();
  bool expired;

  do
    {
      expired = clock_systime_ticks() - start > MSEC2TICK(BCM_WAIT_MS);
      if ((getreg16(reg) & bit) != 0)
        {
          return OK;
        }
    }
  while (!expired);

  lcderr("ERROR: Register %08lx bit %02x timed out\n",
         (unsigned long)reg, bit);
  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: pp502x_bcm_setwr
 *
 * Description:
 *   Latch the co-processor address of the next writes to the data port.
 *
 ****************************************************************************/

static int pp502x_bcm_setwr(uint32_t addr)
{
  putreg32(addr, BCM_WRADDR);
  return pp502x_bcm_wait(BCM_CONTROL, BCM_CONTROL_WRRDY);
}

/****************************************************************************
 * Name: pp502x_bcm_read32
 ****************************************************************************/

static int pp502x_bcm_read32(uint32_t addr, FAR uint32_t *value)
{
  int ret;

  ret = pp502x_bcm_wait(BCM_RDADDR, BCM_RDADDR_READY);
  if (ret < 0)
    {
      return ret;
    }

  putreg32(addr, BCM_RDADDR);

  ret = pp502x_bcm_wait(BCM_CONTROL, BCM_CONTROL_RDRDY);
  if (ret < 0)
    {
      return ret;
    }

  *value = getreg32(BCM_DATA);
  return OK;
}

/****************************************************************************
 * Name: pp502x_bcm_busy
 ****************************************************************************/

static int pp502x_bcm_busy(FAR bool *busy)
{
  uint32_t mailbox;
  int ret;

  ret = pp502x_bcm_read32(BCM_MAILBOX, &mailbox);
  if (ret >= 0)
    {
      *busy = mailbox == BCM_UPDATE_WORD || mailbox == BCM_MAILBOX_BUSY;
    }

  return ret;
}

/****************************************************************************
 * Name: pp502x_bcm_putpixels
 *
 * Description:
 *   Write pixels to the data port, two per 32-bit store, the pixel at the
 *   lower x in the lower half.  npixels is even.
 *
 ****************************************************************************/

static void pp502x_bcm_putpixels(FAR const uint16_t *src, size_t npixels)
{
  for (; npixels > 0; npixels -= 2, src += 2)
    {
      putreg32((uint32_t)src[0] | ((uint32_t)src[1] << 16), BCM_DATA);
    }
}

/****************************************************************************
 * Name: pp502x_bcm_update
 *
 * Description:
 *   Send rows row_start to row_end of the shadow frame buffer to the
 *   co-processor and run LCD_UPDATE.  Called with the lock held.
 *
 ****************************************************************************/

static int pp502x_bcm_update(fb_coord_t row_start, fb_coord_t row_end,
                             fb_coord_t col_start, fb_coord_t col_end)
{
  FAR const uint16_t *src;
  clock_t start;
  size_t width;
  fb_coord_t row;
  bool expired;
  bool busy;
  int ret;

  /* The co-processor ignores writes that are not whole pixel pairs */

  col_start &= ~1;
  col_end   |= 1;
  width      = col_end - col_start + 1;
  src        = &g_shadow[row_start * LCD_XRES + col_start];

  if (width == LCD_XRES)
    {
      ret = pp502x_bcm_setwr(BCM_FRAME + row_start * LCD_STRIDE);
      if (ret < 0)
        {
          return ret;
        }

      pp502x_bcm_putpixels(src, width * (row_end - row_start + 1));
    }
  else
    {
      for (row = row_start; row <= row_end; row++)
        {
          ret = pp502x_bcm_setwr(BCM_FRAME + row * LCD_STRIDE +
                                 col_start * 2);
          if (ret < 0)
            {
              return ret;
            }

          pp502x_bcm_putpixels(src, width);
          src += LCD_XRES;
        }
    }

  /* Let the previous update finish before this one is started */

  start = clock_systime_ticks();
  for (; ; )
    {
      expired = clock_systime_ticks() - start > MSEC2TICK(BCM_STALL_MS);
      ret = pp502x_bcm_busy(&busy);
      if (ret < 0)
        {
          return ret;
        }

      if (!busy)
        {
          break;
        }

      if (expired)
        {
          lcdwarn("WARNING: Update not completed, sending again\n");
          break;
        }

      nxsched_msleep(1);
    }

  ret = pp502x_bcm_setwr(BCM_MAILBOX);
  if (ret >= 0)
    {
      putreg32(BCM_UPDATE_WORD, BCM_DATA);
      putreg16(BCM_CONTROL_DOORBELL, BCM_CONTROL);
    }

  return ret;
}

/****************************************************************************
 * Name: pp502x_lcd_putarea
 ****************************************************************************/

static int pp502x_lcd_putarea(FAR struct lcd_dev_s *dev,
                              fb_coord_t row_start, fb_coord_t row_end,
                              fb_coord_t col_start, fb_coord_t col_end,
                              FAR const uint8_t *buffer, fb_coord_t stride)
{
  FAR struct pp502x_lcd_s *priv = (FAR struct pp502x_lcd_s *)dev;
  size_t nbytes = (col_end - col_start + 1) * sizeof(uint16_t);
  fb_coord_t row;
  int ret;

  lcdinfo("rows: %d-%d cols: %d-%d stride: %d\n",
          row_start, row_end, col_start, col_end, stride);

  if (row_start > row_end || col_start > col_end ||
      row_end >= LCD_YRES || col_end >= LCD_XRES)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  for (row = row_start; row <= row_end; row++)
    {
      memcpy(&g_shadow[row * LCD_XRES + col_start], buffer, nbytes);
      buffer += stride;
    }

  if (priv->resync)
    {
      ret = pp502x_bcm_update(0, LCD_YRES - 1, 0, LCD_XRES - 1);
    }
  else
    {
      ret = pp502x_bcm_update(row_start, row_end, col_start, col_end);
    }

  priv->resync = ret < 0;
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: pp502x_lcd_putrun
 ****************************************************************************/

static int pp502x_lcd_putrun(FAR struct lcd_dev_s *dev, fb_coord_t row,
                             fb_coord_t col, FAR const uint8_t *buffer,
                             size_t npixels)
{
  if (npixels == 0)
    {
      return OK;
    }

  if (col >= LCD_XRES || npixels > LCD_XRES - col)
    {
      return -EINVAL;
    }

  return pp502x_lcd_putarea(dev, row, row, col, col + npixels - 1, buffer,
                            npixels * sizeof(uint16_t));
}

/****************************************************************************
 * Name: pp502x_lcd_getrun
 *
 * Description:
 *   Read a run from the shadow frame buffer, which holds what was last
 *   sent to the co-processor.
 *
 ****************************************************************************/

static int pp502x_lcd_getrun(FAR struct lcd_dev_s *dev, fb_coord_t row,
                             fb_coord_t col, FAR uint8_t *buffer,
                             size_t npixels)
{
  FAR struct pp502x_lcd_s *priv = (FAR struct pp502x_lcd_s *)dev;
  int ret;

  if (row >= LCD_YRES || col >= LCD_XRES || npixels > LCD_XRES - col)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  memcpy(buffer, &g_shadow[row * LCD_XRES + col],
         npixels * sizeof(uint16_t));
  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: pp502x_lcd_getvideoinfo
 ****************************************************************************/

static int pp502x_lcd_getvideoinfo(FAR struct lcd_dev_s *dev,
                                   FAR struct fb_videoinfo_s *vinfo)
{
  DEBUGASSERT(dev != NULL && vinfo != NULL);

  memcpy(vinfo, &g_videoinfo, sizeof(struct fb_videoinfo_s));
  return OK;
}

/****************************************************************************
 * Name: pp502x_lcd_getplaneinfo
 ****************************************************************************/

static int pp502x_lcd_getplaneinfo(FAR struct lcd_dev_s *dev,
                                   unsigned int planeno,
                                   FAR struct lcd_planeinfo_s *pinfo)
{
  DEBUGASSERT(dev != NULL && pinfo != NULL && planeno == 0);

  memset(pinfo, 0, sizeof(struct lcd_planeinfo_s));
  pinfo->putrun  = pp502x_lcd_putrun;
  pinfo->putarea = pp502x_lcd_putarea;
  pinfo->getrun  = pp502x_lcd_getrun;
  pinfo->buffer  = (FAR uint8_t *)g_runbuffer;
  pinfo->bpp     = LCD_BPP;
  pinfo->dev     = dev;
  return OK;
}

/****************************************************************************
 * Name: pp502x_lcd_getpower
 ****************************************************************************/

static int pp502x_lcd_getpower(FAR struct lcd_dev_s *dev)
{
  FAR struct pp502x_lcd_s *priv = (FAR struct pp502x_lcd_s *)dev;

  return priv->power;
}

/****************************************************************************
 * Name: pp502x_lcd_setpower
 *
 * Description:
 *   Switch the backlight: off at 0, on at any other value.  The panel and
 *   the co-processor stay on.
 *
 ****************************************************************************/

static int pp502x_lcd_setpower(FAR struct lcd_dev_s *dev, int power)
{
  FAR struct pp502x_lcd_s *priv = (FAR struct pp502x_lcd_s *)dev;
  int ret;

  if (power < 0 || power > CONFIG_LCD_MAXPOWER)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (power > 0 && priv->power == 0)
    {
      pp502x_gpio_put(GPIO_BL_ENABLE, true);
      pp502x_gpio_put(GPIO_BL_STEP, true);
      pp502x_gpio_put(GPIO_BL_LED, true);
    }
  else if (power == 0 && priv->power > 0)
    {
      pp502x_gpio_put(GPIO_BL_LED, false);
      pp502x_gpio_put(GPIO_BL_STEP, false);
      pp502x_gpio_put(GPIO_BL_ENABLE, false);

      /* The circuit has to stay off this long before it is enabled again */

      nxsched_msleep(BL_OFF_MS);
    }

  priv->power = power;
  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: pp502x_lcd_getcontrast
 ****************************************************************************/

static int pp502x_lcd_getcontrast(FAR struct lcd_dev_s *dev)
{
  return -ENOSYS;
}

/****************************************************************************
 * Name: pp502x_lcd_setcontrast
 ****************************************************************************/

static int pp502x_lcd_setcontrast(FAR struct lcd_dev_s *dev,
                                  unsigned int contrast)
{
  return -ENOSYS;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_lcd_initialize
 *
 * Description:
 *   Check that the co-processor is powered and answers, set up the
 *   backlight pins with the backlight off, and clear the panel.
 *
 * Returned Value:
 *   Zero (OK) on success; -ENODEV if the co-processor is not powered or
 *   does not answer.
 *
 ****************************************************************************/

int board_lcd_initialize(void)
{
  FAR struct pp502x_lcd_s *priv = &g_lcd;
  size_t i;
  bool busy;
  int ret;

  if ((getreg32(PP502X_GPO32_VAL) & BCM_GPO32_POWER) == 0)
    {
      lcderr("ERROR: BCM2722 not powered\n");
      return -ENODEV;
    }

  for (i = 0; i < nitems(g_blpins); i++)
    {
      pp502x_gpio_set_function(g_blpins[i], true);
      pp502x_gpio_put(g_blpins[i], false);
      pp502x_gpio_setdir(g_blpins[i], true);
    }

  priv->power = 0;
  nxsched_msleep(BL_OFF_MS);

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = pp502x_bcm_busy(&busy);
  if (ret < 0)
    {
      lcderr("ERROR: BCM2722 does not answer: %d\n", ret);
      ret = -ENODEV;
    }
  else
    {
      memset(g_shadow, 0, sizeof(g_shadow));
      ret = pp502x_bcm_update(0, LCD_YRES - 1, 0, LCD_XRES - 1);
      if (ret < 0)
        {
          lcderr("ERROR: BCM2722 update failed: %d\n", ret);
          ret = -ENODEV;
        }
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: board_lcd_getdev
 *
 * Description:
 *   Return the LCD device for devno 0.
 *
 * Returned Value:
 *   The LCD device, or NULL for any other devno.
 *
 ****************************************************************************/

FAR struct lcd_dev_s *board_lcd_getdev(int devno)
{
  return devno == 0 ? &g_lcd.dev : NULL;
}

/****************************************************************************
 * Name: board_lcd_uninitialize
 *
 * Description:
 *   Switch the backlight off.
 *
 ****************************************************************************/

void board_lcd_uninitialize(void)
{
  pp502x_lcd_setpower(&g_lcd.dev, 0);
}
