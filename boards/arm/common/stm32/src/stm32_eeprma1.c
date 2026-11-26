/****************************************************************************
 * boards/arm/common/stm32/src/stm32_eeprma1.c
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

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <syslog.h>
#include <sys/param.h>

#include <nuttx/eeprom/eeprom.h>
#include <arch/board/board.h>

#include "stm32.h"

#ifdef CONFIG_SPI
#  include <nuttx/spi/spi.h>
#  include "stm32_spi.h"
#endif

#ifdef CONFIG_I2C
#  include <nuttx/i2c/i2c_master.h>
#  include "stm32_i2c.h"
#endif

#include "stm32_eeprma1.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_BOARD_STM32_EEPRMA1_M95M01) || \
    defined(CONFIG_BOARD_STM32_EEPRMA1_M95256) || \
    defined(CONFIG_BOARD_STM32_EEPRMA1_M95040)
#  define HAVE_EEPRMA1_SPI
#  if !defined(GPIO_EEPRMA1_W) || !defined(GPIO_EEPRMA1_HOLD)
#    error "board.h must define GPIO_EEPRMA1_W and GPIO_EEPRMA1_HOLD"
#  endif
#endif

#if defined(CONFIG_BOARD_STM32_EEPRMA1_M24M01) || \
    defined(CONFIG_BOARD_STM32_EEPRMA1_M24256) || \
    defined(CONFIG_BOARD_STM32_EEPRMA1_M24C02)
#  define HAVE_EEPRMA1_I2C
#endif

#if defined(CONFIG_BOARD_STM32_EEPRMA1_M95M01) && \
    !defined(GPIO_EEPRMA1_CS_M95M01)
#  error "board.h must define GPIO_EEPRMA1_CS_M95M01"
#endif

#if defined(CONFIG_BOARD_STM32_EEPRMA1_M95256) && \
    !defined(GPIO_EEPRMA1_CS_M95256)
#  error "board.h must define GPIO_EEPRMA1_CS_M95256"
#endif

#if defined(CONFIG_BOARD_STM32_EEPRMA1_M95040) && \
    !defined(GPIO_EEPRMA1_CS_M95040)
#  error "board.h must define GPIO_EEPRMA1_CS_M95040"
#endif

/* I2C addresses of the M24 EEPROMs on the shield */

#define EEPRMA1_M24M01_ADDR  0x56
#define EEPRMA1_M24256_ADDR  0x55
#define EEPRMA1_M24C02_ADDR  0x54

/****************************************************************************
 * Private Types
 ****************************************************************************/

#ifdef HAVE_EEPRMA1_SPI
struct eeprma1_spidev_s
{
  uint32_t              devid;   /* SPIDEV_EEPROM(n) */
  uint32_t              cs;      /* Chip select GPIO */
  enum eeprom_25xx_e    type;    /* ee25xx geometry */
  const char           *path;    /* Device path */
};
#endif

#ifdef HAVE_EEPRMA1_I2C
struct eeprma1_i2cdev_s
{
  uint8_t               addr;    /* 7-bit I2C address */
  int                   type;    /* ee24xx geometry */
  const char           *path;    /* Device path */
};
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef HAVE_EEPRMA1_SPI
static const struct eeprma1_spidev_s g_eeprma1_spidevs[] =
{
#ifdef CONFIG_BOARD_STM32_EEPRMA1_M95M01
  {
    SPIDEV_EEPROM(0), GPIO_EEPRMA1_CS_M95M01, EEPROM_AT25M01,
    "/dev/eeprom0"
  },
#endif
#ifdef CONFIG_BOARD_STM32_EEPRMA1_M95256
  {
    SPIDEV_EEPROM(1), GPIO_EEPRMA1_CS_M95256, EEPROM_25XX256,
    "/dev/eeprom1"
  },
#endif
#ifdef CONFIG_BOARD_STM32_EEPRMA1_M95040
  {
    SPIDEV_EEPROM(2), GPIO_EEPRMA1_CS_M95040, EEPROM_25XX040,
    "/dev/eeprom2"
  },
#endif
};

#define EEPRMA1_NSPIDEVS nitems(g_eeprma1_spidevs)
#endif

#ifdef HAVE_EEPRMA1_I2C
static const struct eeprma1_i2cdev_s g_eeprma1_i2cdevs[] =
{
#ifdef CONFIG_BOARD_STM32_EEPRMA1_M24M01
  {
    EEPRMA1_M24M01_ADDR, EEPROM_M24M01, "/dev/eeprom3"
  },
#endif
#ifdef CONFIG_BOARD_STM32_EEPRMA1_M24256
  {
    EEPRMA1_M24256_ADDR, EEPROM_M24256, "/dev/eeprom4"
  },
#endif
#ifdef CONFIG_BOARD_STM32_EEPRMA1_M24C02
  {
    EEPRMA1_M24C02_ADDR, EEPROM_M24C02, "/dev/eeprom5"
  },
#endif
};

#define EEPRMA1_NI2CDEVS nitems(g_eeprma1_i2cdevs)
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: eeprma1_spi_initialize
 ****************************************************************************/

#ifdef HAVE_EEPRMA1_SPI
static int eeprma1_spi_initialize(int busno)
{
  struct spi_dev_s *spi;
  unsigned int i;
  int ret;

  /* Chip selects inactive, write protect and hold released */

  for (i = 0; i < EEPRMA1_NSPIDEVS; i++)
    {
      stm32_configgpio(g_eeprma1_spidevs[i].cs);
      stm32_gpiowrite(g_eeprma1_spidevs[i].cs, true);
    }

  stm32_configgpio(GPIO_EEPRMA1_W);
  stm32_gpiowrite(GPIO_EEPRMA1_W, true);
  stm32_configgpio(GPIO_EEPRMA1_HOLD);
  stm32_gpiowrite(GPIO_EEPRMA1_HOLD, true);

  spi = stm32_spibus_initialize(busno);
  if (spi == NULL)
    {
      return -ENODEV;
    }

  for (i = 0; i < EEPRMA1_NSPIDEVS; i++)
    {
      ret = ee25xx_initialize(spi, g_eeprma1_spidevs[i].devid,
                              (char *)g_eeprma1_spidevs[i].path,
                              g_eeprma1_spidevs[i].type, false);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: %s failed: %d\n",
                 g_eeprma1_spidevs[i].path, ret);
          return ret;
        }
    }

  return OK;
}
#endif

/****************************************************************************
 * Name: eeprma1_i2c_initialize
 ****************************************************************************/

#ifdef HAVE_EEPRMA1_I2C
static int eeprma1_i2c_initialize(int busno)
{
  struct i2c_master_s *i2c;
  unsigned int i;
  int ret;

  i2c = stm32_i2cbus_initialize(busno);
  if (i2c == NULL)
    {
      return -ENODEV;
    }

  for (i = 0; i < EEPRMA1_NI2CDEVS; i++)
    {
      ret = ee24xx_initialize(i2c, g_eeprma1_i2cdevs[i].addr,
                              (char *)g_eeprma1_i2cdevs[i].path,
                              g_eeprma1_i2cdevs[i].type, false);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: %s failed: %d\n",
                 g_eeprma1_i2cdevs[i].path, ret);
          return ret;
        }
    }

  return OK;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_eeprma1_select
 ****************************************************************************/

void board_eeprma1_select(uint32_t devid, bool selected)
{
#ifdef HAVE_EEPRMA1_SPI
  unsigned int i;

  for (i = 0; i < EEPRMA1_NSPIDEVS; i++)
    {
      if (devid == g_eeprma1_spidevs[i].devid)
        {
          stm32_gpiowrite(g_eeprma1_spidevs[i].cs, !selected);
          return;
        }
    }
#endif
}

/****************************************************************************
 * Name: board_eeprma1_initialize
 ****************************************************************************/

int board_eeprma1_initialize(void)
{
  int ret = OK;

#ifdef HAVE_EEPRMA1_SPI
  ret = eeprma1_spi_initialize(CONFIG_BOARD_STM32_EEPRMA1_SPIBUS);
  if (ret < 0)
    {
      return ret;
    }
#endif

#ifdef HAVE_EEPRMA1_I2C
  ret = eeprma1_i2c_initialize(CONFIG_BOARD_STM32_EEPRMA1_I2CBUS);
#endif

  return ret;
}
