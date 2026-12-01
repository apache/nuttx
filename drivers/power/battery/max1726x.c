/****************************************************************************
 * drivers/power/battery/max1726x.c
 *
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

/* Lower half of the battery gauge driver for the Maxim MAX17260, MAX17261,
 * MAX17262 and MAX17263 ModelGauge m5 fuel gauges.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/debug.h>

#include <nuttx/kmalloc.h>
#include <nuttx/signal.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/power/battery_gauge.h>
#include <nuttx/power/battery_ioctl.h>
#include <nuttx/power/max1726x.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define MAX1726X_I2C_ADDR       0x36

/* Registers (16-bit, LSB first) */

#define MAX1726X_STATUS         0x00
#define MAX1726X_REPSOC         0x06
#define MAX1726X_TEMP           0x08
#define MAX1726X_VCELL          0x09
#define MAX1726X_AVGCURRENT     0x0b
#define MAX1726X_DESIGNCAP      0x18
#define MAX1726X_ICHGTERM       0x1e
#define MAX1726X_DEVNAME        0x21
#define MAX1726X_VEMPTY         0x3a
#define MAX1726X_FSTAT          0x3d
#define MAX1726X_COMMAND        0x60
#define MAX1726X_HIBCFG         0xba
#define MAX1726X_MODELCFG       0xdb

#define STATUS_POR              (1 << 1)   /* Power-on reset */
#define STATUS_BST              (1 << 3)   /* Battery absent */
#define FSTAT_DNR               (1 << 0)   /* Data not ready */
#define MODELCFG_VCHG           (1 << 10)  /* Charge voltage > 4.275 V */
#define MODELCFG_REFRESH        (1 << 15)  /* Load the model */

#define DEVNAME_FAMILY_MASK     0xfff0
#define DEVNAME_FAMILY          0x4030

#define VEMPTY_VR               (3880 / 40) /* Recovery voltage 3.88 V */

/* Current below this value (mA) is reported as idle */

#define MAX1726X_IDLE_CURRENT   5

#define MAX1726X_TIMEOUT        100  /* 10 ms steps */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct max1726x_dev_s
{
  struct battery_gauge_dev_s dev;   /* Must be first */
  FAR struct i2c_master_s   *i2c;   /* I2C interface */
  uint32_t                   frequency;
  uint16_t                   rsense; /* Sense resistor in mOhm */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int max1726x_state(FAR struct battery_gauge_dev_s *dev,
                          FAR int *status);
static int max1726x_online(FAR struct battery_gauge_dev_s *dev,
                           FAR bool *status);
static int max1726x_voltage(FAR struct battery_gauge_dev_s *dev,
                            FAR int *value);
static int max1726x_capacity(FAR struct battery_gauge_dev_s *dev,
                             FAR int *value);
static int max1726x_current(FAR struct battery_gauge_dev_s *dev,
                            FAR int *value);
static int max1726x_temp(FAR struct battery_gauge_dev_s *dev,
                         FAR int *value);
static int max1726x_chipid(FAR struct battery_gauge_dev_s *dev,
                           FAR unsigned int *value);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct battery_gauge_operations_s g_max1726x_ops =
{
  max1726x_state,
  max1726x_online,
  max1726x_voltage,
  max1726x_capacity,
  max1726x_current,
  max1726x_temp,
  max1726x_chipid,
  NULL                    /* operate */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: max1726x_getreg
 *
 * Description:
 *   Read a 16-bit register.
 *
 ****************************************************************************/

static int max1726x_getreg(FAR struct max1726x_dev_s *priv, uint8_t regaddr,
                           FAR uint16_t *regval)
{
  struct i2c_config_s config;
  uint8_t buffer[2];
  int ret;

  config.frequency = priv->frequency;
  config.address   = MAX1726X_I2C_ADDR;
  config.addrlen   = 7;

  ret = i2c_writeread(priv->i2c, &config, &regaddr, 1, buffer, 2);
  if (ret < 0)
    {
      baterr("ERROR: read of reg 0x%02x failed: %d\n", regaddr, ret);
      return ret;
    }

  *regval = buffer[0] | ((uint16_t)buffer[1] << 8);
  return OK;
}

/****************************************************************************
 * Name: max1726x_putreg
 *
 * Description:
 *   Write a 16-bit register.
 *
 ****************************************************************************/

static int max1726x_putreg(FAR struct max1726x_dev_s *priv, uint8_t regaddr,
                           uint16_t regval)
{
  struct i2c_config_s config;
  uint8_t buffer[3];
  int ret;

  config.frequency = priv->frequency;
  config.address   = MAX1726X_I2C_ADDR;
  config.addrlen   = 7;

  buffer[0] = regaddr;
  buffer[1] = regval & 0xff;
  buffer[2] = regval >> 8;

  ret = i2c_write(priv->i2c, &config, buffer, sizeof(buffer));
  if (ret < 0)
    {
      baterr("ERROR: write of reg 0x%02x failed: %d\n", regaddr, ret);
      return ret;
    }

  return OK;
}

/****************************************************************************
 * Name: max1726x_waitclear
 *
 * Description:
 *   Wait until the bits of a register read as zero.
 *
 ****************************************************************************/

static int max1726x_waitclear(FAR struct max1726x_dev_s *priv,
                              uint8_t regaddr, uint16_t bits)
{
  uint16_t regval;
  int retries;
  int ret;

  for (retries = 0; retries < MAX1726X_TIMEOUT; retries++)
    {
      ret = max1726x_getreg(priv, regaddr, &regval);
      if (ret < 0)
        {
          return ret;
        }

      if ((regval & bits) == 0)
        {
          return OK;
        }

      nxsig_usleep(10000);
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: max1726x_ezconfig
 *
 * Description:
 *   Load the battery parameters (ModelGauge m5 EZ configuration).
 *
 ****************************************************************************/

static int max1726x_ezconfig(FAR struct max1726x_dev_s *priv,
                             FAR const struct max1726x_config_s *config)
{
  uint16_t hibcfg;
  uint16_t modelcfg;
  uint16_t status;
  int ret;

  /* DesignCap LSB is 5 uVh / Rsense, IchgTerm LSB is 1.5625 uV / Rsense,
   * VEmpty holds the empty voltage in 10 mV and the recovery voltage in
   * 40 mV steps.
   */

  const uint16_t regs[][2] =
  {
    { MAX1726X_COMMAND,   0x90 },  /* Exit hibernate */
    { MAX1726X_HIBCFG,    0 },
    { MAX1726X_COMMAND,   0 },
    { MAX1726X_DESIGNCAP, config->capacity * priv->rsense / 5 },
    { MAX1726X_ICHGTERM,  config->ichgterm * priv->rsense * 16 / 25 },
    { MAX1726X_VEMPTY,    ((config->vempty / 10) << 7) | VEMPTY_VR },
  };

  int i;

  ret = max1726x_waitclear(priv, MAX1726X_FSTAT, FSTAT_DNR);
  if (ret < 0)
    {
      return ret;
    }

  /* The gauge stays out of hibernate while the model is loaded */

  ret = max1726x_getreg(priv, MAX1726X_HIBCFG, &hibcfg);
  if (ret < 0)
    {
      return ret;
    }

  for (i = 0; i < nitems(regs); i++)
    {
      ret = max1726x_putreg(priv, regs[i][0], regs[i][1]);
      if (ret < 0)
        {
          return ret;
        }
    }

  modelcfg = MODELCFG_REFRESH;
  if (config->vchg_4v35)
    {
      modelcfg |= MODELCFG_VCHG;
    }

  ret = max1726x_putreg(priv, MAX1726X_MODELCFG, modelcfg);
  if (ret < 0)
    {
      return ret;
    }

  ret = max1726x_waitclear(priv, MAX1726X_MODELCFG, MODELCFG_REFRESH);
  if (ret < 0)
    {
      return ret;
    }

  ret = max1726x_putreg(priv, MAX1726X_HIBCFG, hibcfg);
  if (ret < 0)
    {
      return ret;
    }

  /* Clear POR so that the configuration is not loaded again */

  ret = max1726x_getreg(priv, MAX1726X_STATUS, &status);
  if (ret < 0)
    {
      return ret;
    }

  return max1726x_putreg(priv, MAX1726X_STATUS, status & ~STATUS_POR);
}

/****************************************************************************
 * Name: max1726x_state
 ****************************************************************************/

static int max1726x_state(FAR struct battery_gauge_dev_s *dev,
                          FAR int *status)
{
  bool online;
  int current;
  int soc;
  int ret;

  ret = max1726x_online(dev, &online);
  if (ret < 0)
    {
      return ret;
    }

  if (!online)
    {
      *status = BATTERY_UNKNOWN;
      return OK;
    }

  ret = max1726x_capacity(dev, &soc);
  if (ret < 0)
    {
      return ret;
    }

  /* Positive current charges the battery */

  ret = max1726x_current(dev, &current);
  if (ret < 0)
    {
      return ret;
    }

  if (soc >= 100 && current < MAX1726X_IDLE_CURRENT)
    {
      *status = BATTERY_FULL;
    }
  else if (current >= MAX1726X_IDLE_CURRENT)
    {
      *status = BATTERY_CHARGING;
    }
  else if (current <= -MAX1726X_IDLE_CURRENT)
    {
      *status = BATTERY_DISCHARGING;
    }
  else
    {
      *status = BATTERY_IDLE;
    }

  return OK;
}

/****************************************************************************
 * Name: max1726x_online
 ****************************************************************************/

static int max1726x_online(FAR struct battery_gauge_dev_s *dev,
                           FAR bool *status)
{
  FAR struct max1726x_dev_s *priv = (FAR struct max1726x_dev_s *)dev;
  uint16_t regval;
  int ret;

  ret = max1726x_getreg(priv, MAX1726X_STATUS, &regval);
  if (ret < 0)
    {
      return ret;
    }

  *status = (regval & STATUS_BST) == 0;
  return OK;
}

/****************************************************************************
 * Name: max1726x_voltage
 ****************************************************************************/

static int max1726x_voltage(FAR struct battery_gauge_dev_s *dev,
                            FAR int *value)
{
  FAR struct max1726x_dev_s *priv = (FAR struct max1726x_dev_s *)dev;
  uint16_t regval;
  int ret;

  ret = max1726x_getreg(priv, MAX1726X_VCELL, &regval);
  if (ret < 0)
    {
      return ret;
    }

  /* 78.125 uV per LSB */

  *value = (regval * 5) >> 6;
  return OK;
}

/****************************************************************************
 * Name: max1726x_capacity
 ****************************************************************************/

static int max1726x_capacity(FAR struct battery_gauge_dev_s *dev,
                             FAR int *value)
{
  FAR struct max1726x_dev_s *priv = (FAR struct max1726x_dev_s *)dev;
  uint16_t regval;
  int ret;

  ret = max1726x_getreg(priv, MAX1726X_REPSOC, &regval);
  if (ret < 0)
    {
      return ret;
    }

  /* 1/256 % per LSB */

  *value = regval >> 8;
  return OK;
}

/****************************************************************************
 * Name: max1726x_current
 ****************************************************************************/

static int max1726x_current(FAR struct battery_gauge_dev_s *dev,
                            FAR int *value)
{
  FAR struct max1726x_dev_s *priv = (FAR struct max1726x_dev_s *)dev;
  uint16_t regval;
  int ret;

  ret = max1726x_getreg(priv, MAX1726X_AVGCURRENT, &regval);
  if (ret < 0)
    {
      return ret;
    }

  /* 1.5625 uV / Rsense per LSB */

  *value = (int16_t)regval * 15625 / (10000 * priv->rsense);
  return OK;
}

/****************************************************************************
 * Name: max1726x_temp
 ****************************************************************************/

static int max1726x_temp(FAR struct battery_gauge_dev_s *dev,
                         FAR int *value)
{
  FAR struct max1726x_dev_s *priv = (FAR struct max1726x_dev_s *)dev;
  uint16_t regval;
  int ret;

  ret = max1726x_getreg(priv, MAX1726X_TEMP, &regval);
  if (ret < 0)
    {
      return ret;
    }

  /* 1/256 degree Celsius per LSB, reported in 0.1 degree */

  *value = (int16_t)regval * 10 / 256;
  return OK;
}

/****************************************************************************
 * Name: max1726x_chipid
 ****************************************************************************/

static int max1726x_chipid(FAR struct battery_gauge_dev_s *dev,
                           FAR unsigned int *value)
{
  FAR struct max1726x_dev_s *priv = (FAR struct max1726x_dev_s *)dev;
  uint16_t regval;
  int ret;

  ret = max1726x_getreg(priv, MAX1726X_DEVNAME, &regval);
  if (ret < 0)
    {
      return ret;
    }

  *value = regval;
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: max1726x_initialize
 *
 * Description:
 *   Initialize the MAX1726x fuel gauge lower half.
 *
 ****************************************************************************/

FAR struct battery_gauge_dev_s *
max1726x_initialize(FAR struct i2c_master_s *i2c,
                    FAR const struct max1726x_config_s *config)
{
  FAR struct max1726x_dev_s *priv;
  uint16_t regval;

  DEBUGASSERT(i2c != NULL && config != NULL && config->rsense > 0);

  priv = kmm_zalloc(sizeof(struct max1726x_dev_s));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->dev.ops   = &g_max1726x_ops;
  priv->i2c       = i2c;
  priv->frequency = config->frequency;
  priv->rsense    = config->rsense;

  if (max1726x_getreg(priv, MAX1726X_DEVNAME, &regval) < 0 ||
      (regval & DEVNAME_FAMILY_MASK) != DEVNAME_FAMILY)
    {
      baterr("ERROR: MAX1726x not found\n");
      kmm_free(priv);
      return NULL;
    }

  /* Load the battery parameters after a power-on reset */

  if (max1726x_getreg(priv, MAX1726X_STATUS, &regval) < 0 ||
      ((regval & STATUS_POR) != 0 && max1726x_ezconfig(priv, config) < 0))
    {
      baterr("ERROR: MAX1726x configuration failed\n");
      kmm_free(priv);
      return NULL;
    }

  return &priv->dev;
}
