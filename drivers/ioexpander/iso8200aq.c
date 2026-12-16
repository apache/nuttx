/****************************************************************************
 * drivers/ioexpander/iso8200aq.c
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

#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/spi/spi.h>
#include <nuttx/ioexpander/ioexpander.h>
#include <nuttx/ioexpander/iso8200aq.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ISO8200AQ_NPINS 8

/* Minimum SS high time between frames, tc(SS) */

#define ISO8200AQ_TCSS_US 20

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct iso8200aq_dev_s
{
  struct ioexpander_dev_s dev;            /* Must be first */
  FAR struct iso8200aq_config_s *config;  /* Board configuration data */
  FAR struct spi_dev_s *spi;              /* SPI bus */
  uint8_t outstate;                       /* Output Status Register */
  uint8_t faults;                         /* Fault Register, 1 = OVT */
  mutex_t lock;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int iso8200aq_direction(FAR struct ioexpander_dev_s *dev,
                               uint8_t pin, int direction);
static int iso8200aq_option(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                            int opt, FAR void *value);
static int iso8200aq_writepin(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                              bool value);
static int iso8200aq_readpin(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                             FAR bool *value);
static int iso8200aq_readbuf(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                             FAR bool *value);
#ifdef CONFIG_IOEXPANDER_MULTIPIN
static int iso8200aq_multiwritepin(FAR struct ioexpander_dev_s *dev,
                                   FAR const uint8_t *pins,
                                   FAR const bool *values, int count);
static int iso8200aq_multireadpin(FAR struct ioexpander_dev_s *dev,
                                  FAR const uint8_t *pins, FAR bool *values,
                                  int count);
static int iso8200aq_multireadbuf(FAR struct ioexpander_dev_s *dev,
                                  FAR const uint8_t *pins, FAR bool *values,
                                  int count);
#endif
static int iso8200aq_toggle(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                            FAR bool *value);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct ioexpander_ops_s g_iso8200aq_ops =
{
  iso8200aq_direction,
  iso8200aq_option,
  iso8200aq_writepin,
  iso8200aq_readpin,
  iso8200aq_readbuf
#ifdef CONFIG_IOEXPANDER_MULTIPIN
  , iso8200aq_multiwritepin
  , iso8200aq_multireadpin
  , iso8200aq_multireadbuf
#endif
#ifdef CONFIG_IOEXPANDER_INT_ENABLE
  , NULL
  , NULL
#endif
#ifdef CONFIG_IOEXPANDER_PWM
  , NULL
#endif
  , iso8200aq_toggle
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iso8200aq_update
 *
 * Description:
 *   Send the Output Status Register and receive the Fault Register.  The
 *   outputs change on the SS rising edge.  SS stays high for tc(SS) before
 *   the bus is released.
 *
 ****************************************************************************/

static void iso8200aq_update(FAR struct iso8200aq_dev_s *priv)
{
  FAR struct spi_dev_s *spi = priv->spi;

  SPI_LOCK(spi, true);
  SPI_SETMODE(spi, SPIDEV_MODE0);
  SPI_SETBITS(spi, 8);
  SPI_SETFREQUENCY(spi, priv->config->frequency);
  SPI_SELECT(spi, SPIDEV_EXPANDER(priv->config->id), true);
  priv->faults = SPI_SEND(spi, priv->outstate);
  SPI_SELECT(spi, SPIDEV_EXPANDER(priv->config->id), false);
  up_udelay(ISO8200AQ_TCSS_US);
  SPI_LOCK(spi, false);
}

/****************************************************************************
 * Name: iso8200aq_direction
 *
 * Description:
 *   All pins are outputs.
 *
 ****************************************************************************/

static int iso8200aq_direction(FAR struct ioexpander_dev_s *dev,
                               uint8_t pin, int direction)
{
  if (pin >= ISO8200AQ_NPINS)
    {
      return -ENXIO;
    }

  return direction == IOEXPANDER_DIRECTION_OUT ? OK : -EINVAL;
}

/****************************************************************************
 * Name: iso8200aq_option
 ****************************************************************************/

static int iso8200aq_option(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                            int opt, FAR void *value)
{
  return -ENOSYS;
}

/****************************************************************************
 * Name: iso8200aq_writepin
 ****************************************************************************/

static int iso8200aq_writepin(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                              bool value)
{
  FAR struct iso8200aq_dev_s *priv = (FAR struct iso8200aq_dev_s *)dev;
  int ret;

  if (pin >= ISO8200AQ_NPINS)
    {
      return -ENXIO;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (value)
    {
      priv->outstate |= 1u << pin;
    }
  else
    {
      priv->outstate &= ~(1u << pin);
    }

  iso8200aq_update(priv);
  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: iso8200aq_readpin
 *
 * Description:
 *   Return the level an output drives: the level written, or off while
 *   the chip reports a thermal fault for it.  Sends one frame to read the
 *   Fault Register.
 *
 ****************************************************************************/

static int iso8200aq_readpin(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                             FAR bool *value)
{
  FAR struct iso8200aq_dev_s *priv = (FAR struct iso8200aq_dev_s *)dev;
  int ret;

  if (pin >= ISO8200AQ_NPINS)
    {
      return -ENXIO;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  iso8200aq_update(priv);
  *value = ((priv->outstate & ~priv->faults) >> pin) & 1;
  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: iso8200aq_readbuf
 *
 * Description:
 *   Return the level last written to an output.
 *
 ****************************************************************************/

static int iso8200aq_readbuf(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                             FAR bool *value)
{
  FAR struct iso8200aq_dev_s *priv = (FAR struct iso8200aq_dev_s *)dev;

  if (pin >= ISO8200AQ_NPINS)
    {
      return -ENXIO;
    }

  *value = (priv->outstate >> pin) & 1;
  return OK;
}

#ifdef CONFIG_IOEXPANDER_MULTIPIN

/****************************************************************************
 * Name: iso8200aq_multiwritepin
 *
 * Description:
 *   Drive many outputs with one SPI frame.
 *
 ****************************************************************************/

static int iso8200aq_multiwritepin(FAR struct ioexpander_dev_s *dev,
                                   FAR const uint8_t *pins,
                                   FAR const bool *values, int count)
{
  FAR struct iso8200aq_dev_s *priv = (FAR struct iso8200aq_dev_s *)dev;
  uint8_t outstate;
  int ret;
  int i;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  outstate = priv->outstate;
  for (i = 0; i < count; i++)
    {
      if (pins[i] >= ISO8200AQ_NPINS)
        {
          nxmutex_unlock(&priv->lock);
          return -ENXIO;
        }

      if (values[i])
        {
          outstate |= 1u << pins[i];
        }
      else
        {
          outstate &= ~(1u << pins[i]);
        }
    }

  priv->outstate = outstate;
  iso8200aq_update(priv);
  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: iso8200aq_multireadpin
 *
 * Description:
 *   Read the levels of many outputs with one SPI frame.
 *
 ****************************************************************************/

static int iso8200aq_multireadpin(FAR struct ioexpander_dev_s *dev,
                                  FAR const uint8_t *pins, FAR bool *values,
                                  int count)
{
  FAR struct iso8200aq_dev_s *priv = (FAR struct iso8200aq_dev_s *)dev;
  uint8_t levels;
  int ret;
  int i;

  for (i = 0; i < count; i++)
    {
      if (pins[i] >= ISO8200AQ_NPINS)
        {
          return -ENXIO;
        }
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  iso8200aq_update(priv);
  levels = priv->outstate & ~priv->faults;
  nxmutex_unlock(&priv->lock);

  for (i = 0; i < count; i++)
    {
      values[i] = (levels >> pins[i]) & 1;
    }

  return OK;
}

/****************************************************************************
 * Name: iso8200aq_multireadbuf
 ****************************************************************************/

static int iso8200aq_multireadbuf(FAR struct ioexpander_dev_s *dev,
                                  FAR const uint8_t *pins, FAR bool *values,
                                  int count)
{
  int ret;
  int i;

  for (i = 0; i < count; i++)
    {
      ret = iso8200aq_readbuf(dev, pins[i], &values[i]);
      if (ret < 0)
        {
          return ret;
        }
    }

  return OK;
}
#endif

/****************************************************************************
 * Name: iso8200aq_toggle
 ****************************************************************************/

static int iso8200aq_toggle(FAR struct ioexpander_dev_s *dev, uint8_t pin,
                            FAR bool *value)
{
  FAR struct iso8200aq_dev_s *priv = (FAR struct iso8200aq_dev_s *)dev;
  int ret;

  if (pin >= ISO8200AQ_NPINS)
    {
      return -ENXIO;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  priv->outstate ^= 1u << pin;
  iso8200aq_update(priv);

  if (value != NULL)
    {
      *value = (priv->outstate >> pin) & 1;
    }

  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iso8200aq_initialize
 *
 * Description:
 *   Create an ISO8200AQ I/O expander on a SPI bus and switch all outputs
 *   off.  The board must drive OUT_EN high first, the chip ignores SPI
 *   frames while OUT_EN is low.  Reading a pin returns the level the
 *   output drives: off while the chip reports a thermal fault for it.
 *
 * Input Parameters:
 *   spi    - The SPI bus
 *   config - Board configuration, must persist while the driver is used
 *
 * Returned Value:
 *   The I/O expander on success, NULL on failure.
 *
 ****************************************************************************/

FAR struct ioexpander_dev_s *
iso8200aq_initialize(FAR struct spi_dev_s *spi,
                     FAR struct iso8200aq_config_s *config)
{
  FAR struct iso8200aq_dev_s *priv;

  DEBUGASSERT(spi != NULL && config != NULL);

  priv = kmm_zalloc(sizeof(struct iso8200aq_dev_s));
  if (priv == NULL)
    {
      gpioerr("ERROR: Failed to allocate driver instance\n");
      return NULL;
    }

  priv->dev.ops = &g_iso8200aq_ops;
  priv->spi     = spi;
  priv->config  = config;

  nxmutex_init(&priv->lock);
  iso8200aq_update(priv);
  return &priv->dev;
}
