/****************************************************************************
 * boards/arm/gd32w51x/gd32w515p-eval/src/gd32_lcd.c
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

#include <nuttx/config.h>

#include <sys/param.h>
#include <errno.h>
#include <debug.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/spi/spi.h>
#include <nuttx/lcd/lcd.h>
#include <nuttx/lcd/ili9341.h>

#include <arch/board/board.h>

#include "gd32w51x_gpio.h"
#include "gd32w51x_spi.h"
#include "gd32w515p-eval.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SPI1 runs from the APB1 clock: 11.25 MHz (/4) at 180 MHz (10.5 MHz at
 * 168 MHz), as the vendor firmware, mode 3.
 */

#define LCD_SPI_BUS             1
#define LCD_SPI_FREQUENCY       11250000
#define LCD_SPI_MODE            SPIDEV_MODE3

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_ili9341_s
{
  struct ili9341_lcd_s dev;     /* Must be first */
  struct spi_dev_s *spi;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Panel tuning of the GigaDevice demo firmware of the board (power
 * sequence, power control, VCOM, frame rate, display function and gamma),
 * written after the software reset of the ILI9341 driver: entries of a
 * command, its number of parameters and the parameters.
 */

static const uint8_t g_lcd_tuning[] =
{
  0xcb, 5, 0x39, 0x2c, 0x00, 0x34, 0x02,      /* Power control A */
  0xcf, 3, 0x00, 0xc1, 0x30,                  /* Power control B */
  0xe8, 3, 0x85, 0x00, 0x78,                  /* Driver timing control A */
  0xea, 2, 0x00, 0x00,                        /* Driver timing control B */
  0xed, 4, 0x64, 0x03, 0x12, 0x81,            /* Power on sequence */
  0xf7, 1, 0x20,                              /* Pump ratio control */
  0xc0, 1, 0x23,                              /* Power control 1 */
  0xc1, 1, 0x10,                              /* Power control 2 */
  0xc5, 2, 0x3e, 0x28,                        /* VCOM control 1 */
  0xc7, 1, 0x86,                              /* VCOM control 2 */
  0xb1, 2, 0x00, 0x18,                        /* Frame rate control */
  0xb6, 3, 0x08, 0x82, 0x27,                  /* Display function control */
  0xf2, 1, 0x00,                              /* 3-gamma disable */
  0x26, 1, 0x01,                              /* Gamma curve 1 */
  0xe0, 15, 0x0f, 0x31, 0x2b, 0x0c, 0x0e, 0x08, 0x4e, 0xf1,
            0x37, 0x07, 0x10, 0x03, 0x0e, 0x09, 0x00, /* Positive gamma */
  0xe1, 15, 0x00, 0x0e, 0x14, 0x03, 0x11, 0x07, 0x31, 0xc1,
            0x48, 0x08, 0x0f, 0x0c, 0x31, 0x36, 0x0f, /* Negative gamma */
};

static struct gd32_ili9341_s g_ili9341;
static struct lcd_dev_s *g_lcd;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void gd32_ili9341_select(struct ili9341_lcd_s *lcd)
{
  struct gd32_ili9341_s *priv = (struct gd32_ili9341_s *)lcd;

  SPI_LOCK(priv->spi, true);
  SPI_SETMODE(priv->spi, LCD_SPI_MODE);
  SPI_SETFREQUENCY(priv->spi, LCD_SPI_FREQUENCY);
  SPI_SELECT(priv->spi, SPIDEV_DISPLAY(0), true);
}

static void gd32_ili9341_deselect(struct ili9341_lcd_s *lcd)
{
  struct gd32_ili9341_s *priv = (struct gd32_ili9341_s *)lcd;

  SPI_SELECT(priv->spi, SPIDEV_DISPLAY(0), false);
  SPI_LOCK(priv->spi, false);
}

static int gd32_ili9341_sendcmd(struct ili9341_lcd_s *lcd,
                                const uint8_t cmd)
{
  struct gd32_ili9341_s *priv = (struct gd32_ili9341_s *)lcd;

  SPI_SETBITS(priv->spi, 8);
  SPI_CMDDATA(priv->spi, SPIDEV_DISPLAY(0), true);
  SPI_SEND(priv->spi, cmd);
  SPI_CMDDATA(priv->spi, SPIDEV_DISPLAY(0), false);
  return OK;
}

static int gd32_ili9341_sendparam(struct ili9341_lcd_s *lcd,
                                  const uint8_t param)
{
  struct gd32_ili9341_s *priv = (struct gd32_ili9341_s *)lcd;

  SPI_SETBITS(priv->spi, 8);
  SPI_SEND(priv->spi, param);
  return OK;
}

static int gd32_ili9341_recvparam(struct ili9341_lcd_s *lcd,
                                  uint8_t *param)
{
  struct gd32_ili9341_s *priv = (struct gd32_ili9341_s *)lcd;

  SPI_SETBITS(priv->spi, 8);
  *param = SPI_SEND(priv->spi, 0xff);
  return OK;
}

static int gd32_ili9341_sendgram(struct ili9341_lcd_s *lcd,
                                 const uint16_t *wd, uint32_t nwords)
{
  struct gd32_ili9341_s *priv = (struct gd32_ili9341_s *)lcd;

  /* 16-bit frames, MSB first: the high byte of each RGB565 pixel first */

  SPI_SETBITS(priv->spi, 16);
  SPI_SNDBLOCK(priv->spi, wd, nwords);
  return OK;
}

static int gd32_ili9341_recvgram(struct ili9341_lcd_s *lcd,
                                 uint16_t *wd, uint32_t nwords)
{
  struct gd32_ili9341_s *priv = (struct gd32_ili9341_s *)lcd;

  SPI_SETBITS(priv->spi, 16);
  SPI_RECVBLOCK(priv->spi, wd, nwords);
  return OK;
}

static int gd32_ili9341_backlight(struct ili9341_lcd_s *lcd, int level)
{
  /* The backlight of the module is wired to 3.3 V */

  return OK;
}

/****************************************************************************
 * Name: gd32_ili9341_tune
 *
 * Description:
 *   Write the panel tuning of the vendor firmware.
 *
 ****************************************************************************/

static void gd32_ili9341_tune(struct ili9341_lcd_s *lcd)
{
  const uint8_t *p = g_lcd_tuning;
  const uint8_t *end = g_lcd_tuning + nitems(g_lcd_tuning);
  int n;

  lcd->select(lcd);

  while (p < end)
    {
      lcd->sendcmd(lcd, p[0]);
      for (n = 0; n < p[1]; n++)
        {
          lcd->sendparam(lcd, p[2 + n]);
        }

      p += 2 + p[1];
    }

  lcd->deselect(lcd);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_lcd_initialize
 *
 * Description:
 *   Reset the ILI9341 on SPI1 and bind the LCD driver to it.
 *
 ****************************************************************************/

int board_lcd_initialize(void)
{
  struct gd32_ili9341_s *priv = &g_ili9341;

  if (g_lcd != NULL)
    {
      return OK;
    }

  gd32_spidev_initialize();

  /* Hardware reset, timed as in the vendor firmware */

  gd32_gpio_config(GPIO_LCD_RST);
  up_mdelay(100);
  gd32_gpio_write(GPIO_LCD_RST, true);
  up_mdelay(50);

  priv->spi = gd32_spibus_initialize(LCD_SPI_BUS);
  if (priv->spi == NULL)
    {
      lcderr("ERROR: failed to initialize SPI%d\n", LCD_SPI_BUS);
      return -ENODEV;
    }

  priv->dev.select    = gd32_ili9341_select;
  priv->dev.deselect  = gd32_ili9341_deselect;
  priv->dev.sendcmd   = gd32_ili9341_sendcmd;
  priv->dev.sendparam = gd32_ili9341_sendparam;
  priv->dev.recvparam = gd32_ili9341_recvparam;
  priv->dev.sendgram  = gd32_ili9341_sendgram;
  priv->dev.recvgram  = gd32_ili9341_recvgram;
  priv->dev.backlight = gd32_ili9341_backlight;

  g_lcd = ili9341_initialize(&priv->dev, 0);
  if (g_lcd == NULL)
    {
      lcderr("ERROR: ili9341_initialize() failed\n");
      return -ENODEV;
    }

  gd32_ili9341_tune(&priv->dev);
  g_lcd->setpower(g_lcd, CONFIG_LCD_MAXPOWER);
  return OK;
}

/****************************************************************************
 * Name: board_lcd_getdev
 ****************************************************************************/

struct lcd_dev_s *board_lcd_getdev(int devno)
{
  return devno == 0 ? g_lcd : NULL;
}

/****************************************************************************
 * Name: board_lcd_uninitialize
 ****************************************************************************/

void board_lcd_uninitialize(void)
{
  if (g_lcd != NULL)
    {
      g_lcd->setpower(g_lcd, 0);
      g_lcd = NULL;
    }
}
