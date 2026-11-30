/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/stm32_tca64xx.c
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
#include <syslog.h>
#include <nuttx/debug.h>

#include <nuttx/i2c/i2c_master.h>
#include <nuttx/ioexpander/gpio.h>
#include <nuttx/ioexpander/ioexpander.h>
#include <nuttx/ioexpander/tca64xx.h>

#include "stm32_gpio.h"
#include "stm32_i2c.h"
#include "portenta-h7.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_TCA64XX_MULTIPLE
#  error "CONFIG_TCA64XX_MULTIPLE is required"
#endif

#if CONFIG_IOEXPANDER_NPINS < 24
#  error "CONFIG_IOEXPANDER_NPINS must be 24 for the TCA6424A"
#endif

/* Input pin type */

#ifdef CONFIG_TCA64XX_INT_ENABLE
#  define PMC_GPIO_INPUT GPIO_INTERRUPT_BOTH_PIN
#else
#  define PMC_GPIO_INPUT GPIO_INPUT_PIN
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct stm32_tca64_config_s
{
  struct tca64_config_s config;  /* Must be first */
  uint32_t intpin;
#ifdef CONFIG_TCA64XX_INT_ENABLE
  tca64_handler_t handler;
  FAR void *arg;
#endif
};

struct stm32_tca64_pin_s
{
  uint8_t pin;
  FAR const char *name;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_TCA64XX_INT_ENABLE
static int stm32_tca64_attach(FAR struct tca64_config_s *state,
                              tca64_handler_t handler, FAR void *arg);
static void stm32_tca64_enable(FAR struct tca64_config_s *state,
                               bool enable);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct stm32_tca64_config_s g_din_config =
{
  .config =
  {
    .address   = PMC_TCA6424_DIN_ADDR,
    .part      = TCA6424_PART,
    .frequency = PMC_TCA6424_FREQUENCY,
#ifdef CONFIG_TCA64XX_INT_ENABLE
    .attach    = stm32_tca64_attach,
    .enable    = stm32_tca64_enable,
#endif
  },
  .intpin = GPIO_PMC_DIN_INT,
};

static struct stm32_tca64_config_s g_pdio_config =
{
  .config =
  {
    .address   = PMC_TCA6424_PDIO_ADDR,
    .part      = TCA6424_PART,
    .frequency = PMC_TCA6424_FREQUENCY,
#ifdef CONFIG_TCA64XX_INT_ENABLE
    .attach    = stm32_tca64_attach,
    .enable    = stm32_tca64_enable,
#endif
  },
  .intpin = GPIO_PMC_PDIO_INT,
};

/* Digital inputs (U25).  TCA6424A pin n: P0x = x, P1x = 8 + x,
 * P2x = 16 + x.
 */

static const struct stm32_tca64_pin_s g_din_pins[] =
{
  { 8,  "din0" },  /* P10 */
  { 5,  "din1" },  /* P05 */
  { 4,  "din2" },  /* P04 */
  { 2,  "din3" },  /* P02 */
  { 1,  "din4" },  /* P01 */
  { 0,  "din5" },  /* P00 */
  { 7,  "din6" },  /* P07 */
  { 6,  "din7" },  /* P06 */
};

/* Programmable DIO outputs (U21), high = on */

static const struct stm32_tca64_pin_s g_pdout_pins[] =
{
  { 0,  "pdout0" },   /* P00 */
  { 1,  "pdout1" },   /* P01 */
  { 2,  "pdout2" },   /* P02 */
  { 3,  "pdout3" },   /* P03 */
  { 7,  "pdout4" },   /* P07 */
  { 6,  "pdout5" },   /* P06 */
  { 5,  "pdout6" },   /* P05 */
  { 4,  "pdout7" },   /* P04 */
  { 8,  "pdout8" },   /* P10 */
  { 9,  "pdout9" },   /* P11 */
  { 10, "pdout10" },  /* P12 */
  { 11, "pdout11" },  /* P13 */
};

/* Programmable DIO inputs (U21), read back from the terminals */

static const struct stm32_tca64_pin_s g_pdin_pins[] =
{
  { 23, "pdin0" },   /* P27 */
  { 22, "pdin1" },   /* P26 */
  { 21, "pdin2" },   /* P25 */
  { 20, "pdin3" },   /* P24 */
  { 19, "pdin4" },   /* P23 */
  { 18, "pdin5" },   /* P22 */
  { 17, "pdin6" },   /* P21 */
  { 16, "pdin7" },   /* P20 */
  { 15, "pdin8" },   /* P17 */
  { 14, "pdin9" },   /* P16 */
  { 13, "pdin10" },  /* P15 */
  { 12, "pdin11" },  /* P14 */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_TCA64XX_INT_ENABLE
/****************************************************************************
 * Name: stm32_tca64_interrupt
 ****************************************************************************/

static int stm32_tca64_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct stm32_tca64_config_s *priv =
    (FAR struct stm32_tca64_config_s *)arg;

  DEBUGASSERT(priv != NULL && priv->handler != NULL);
  priv->handler(priv->arg);
  return OK;
}

/****************************************************************************
 * Name: stm32_tca64_attach
 ****************************************************************************/

static int stm32_tca64_attach(FAR struct tca64_config_s *state,
                              tca64_handler_t handler, FAR void *arg)
{
  FAR struct stm32_tca64_config_s *priv =
    (FAR struct stm32_tca64_config_s *)state;

  priv->handler = handler;
  priv->arg     = arg;
  return OK;
}

/****************************************************************************
 * Name: stm32_tca64_enable
 ****************************************************************************/

static void stm32_tca64_enable(FAR struct tca64_config_s *state,
                               bool enable)
{
  FAR struct stm32_tca64_config_s *priv =
    (FAR struct stm32_tca64_config_s *)state;

  if (enable && priv->handler != NULL)
    {
      stm32_gpiosetevent(priv->intpin, false, true, false,
                         stm32_tca64_interrupt, priv);
    }
  else
    {
      stm32_gpiosetevent(priv->intpin, false, false, false, NULL, NULL);
    }
}
#endif

/****************************************************************************
 * Name: stm32_tca64_register
 ****************************************************************************/

static int stm32_tca64_register(FAR struct ioexpander_dev_s *ioe,
                                FAR const struct stm32_tca64_pin_s *pins,
                                int npins, enum gpio_pintype_e pintype)
{
  int ret;
  int i;

  for (i = 0; i < npins; i++)
    {
      if (pintype == GPIO_OUTPUT_PIN)
        {
          IOEXP_WRITEPIN(ioe, pins[i].pin, false);
          IOEXP_SETDIRECTION(ioe, pins[i].pin, IOEXPANDER_DIRECTION_OUT);
        }
      else
        {
          IOEXP_SETDIRECTION(ioe, pins[i].pin, IOEXPANDER_DIRECTION_IN);
#ifdef CONFIG_TCA64XX_INT_ENABLE
          IOEXP_SETOPTION(ioe, pins[i].pin, IOEXPANDER_OPTION_INTCFG,
                          (FAR void *)IOEXPANDER_VAL_BOTH);
#endif
        }

      ret = gpio_lower_half_byname(ioe, pins[i].pin, pintype,
                                   (FAR char *)pins[i].name);
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: Failed to register %s: %d\n",
                 pins[i].name, ret);
          return ret;
        }
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_tca64xx_initialize
 *
 * Description:
 *   Initialize the Machine Control TCA6424A I/O expanders and register
 *   their pins as GPIO devices.
 *
 ****************************************************************************/

int stm32_tca64xx_initialize(void)
{
  FAR struct i2c_master_s *i2c;
  FAR struct ioexpander_dev_s *ioe;
  int ret;

  stm32_configgpio(GPIO_PMC_DIN_INT);
  stm32_configgpio(GPIO_PMC_PDIO_INT);

  i2c = stm32_i2cbus_initialize(PMC_TCA6424_I2CBUS);
  if (i2c == NULL)
    {
      return -ENODEV;
    }

  /* Digital inputs */

  ioe = tca64_initialize(i2c, &g_din_config.config);
  if (ioe == NULL)
    {
      return -ENODEV;
    }

  ret = stm32_tca64_register(ioe, g_din_pins, nitems(g_din_pins),
                             PMC_GPIO_INPUT);
  if (ret < 0)
    {
      return ret;
    }

  /* Programmable DIO */

  ioe = tca64_initialize(i2c, &g_pdio_config.config);
  if (ioe == NULL)
    {
      return -ENODEV;
    }

  ret = stm32_tca64_register(ioe, g_pdout_pins, nitems(g_pdout_pins),
                             GPIO_OUTPUT_PIN);
  if (ret < 0)
    {
      return ret;
    }

  return stm32_tca64_register(ioe, g_pdin_pins, nitems(g_pdin_pins),
                              PMC_GPIO_INPUT);
}
