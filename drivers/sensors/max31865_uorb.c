/****************************************************************************
 * drivers/sensors/max31865_uorb.c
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
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/kthread.h>
#include <nuttx/semaphore.h>
#include <nuttx/sensors/max31865.h>
#include <nuttx/sensors/sensor.h>
#include <nuttx/signal.h>
#include <nuttx/spi/spi.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* One reading a second by default */

#define MAX31865_DEFAULT_INTERVAL 1000000

/* Bias settling before a conversion, and the one-shot conversion time */

#define MAX31865_BIAS_TIME        10000
#define MAX31865_CONVERSION_TIME  70000

/* Registers, writes set bit 7 of the address */

#define MAX31865_REG_CONFIG       0x00
#define MAX31865_REG_RTD          0x01
#define MAX31865_REG_FAULT        0x07
#define MAX31865_WRITE            0x80

/* Configuration bits */

#define MAX31865_CFG_VBIAS        (1 << 7)
#define MAX31865_CFG_1SHOT        (1 << 5)
#define MAX31865_CFG_3WIRE        (1 << 4)
#define MAX31865_CFG_FAULTCLR     (1 << 1)
#define MAX31865_CFG_50HZ         (1 << 0)

/* Callendar-Van Dusen coefficients (IEC 60751), scaled for sensor_data_t:
 * 2 / A, 4 * B / A^2 and C * 100^4
 */

#define MAX31865_CVD_2A           sensor_data_ftof(511.7314f)
#define MAX31865_CVD_4BA2         sensor_data_ftof(-0.1512294f)
#define MAX31865_CVD_C            sensor_data_ftof(-4.183e-4f)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct max31865_dev_s
{
  struct sensor_lowerhalf_s lower;    /* Must be first */
  FAR struct spi_dev_s     *spi;
  struct max31865_config_s  config;
  sem_t                     run;      /* Wakes up the polling thread */
  uint32_t                  interval; /* Microseconds */
  int                       devno;
  bool                      enabled;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int max31865_activate(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep, bool enable);
static int max31865_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                 FAR struct file *filep,
                                 FAR uint32_t *period_us);
static int max31865_get_info(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep,
                             FAR struct sensor_device_info_s *info);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct sensor_ops_s g_max31865_ops =
{
  .activate     = max31865_activate,
  .set_interval = max31865_set_interval,
  .get_info     = max31865_get_info,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: max31865_transfer
 *
 * Description:
 *   Write the register address, then read or write len bytes.  The caller
 *   holds the SPI bus.
 *
 ****************************************************************************/

static void max31865_transfer(FAR struct max31865_dev_s *priv, uint8_t addr,
                              FAR uint8_t *buf, size_t len)
{
  SPI_SELECT(priv->spi, SPIDEV_TEMPERATURE(priv->devno), true);
  SPI_SEND(priv->spi, addr);

  if ((addr & MAX31865_WRITE) != 0)
    {
      SPI_SNDBLOCK(priv->spi, buf, len);
    }
  else
    {
      SPI_RECVBLOCK(priv->spi, buf, len);
    }

  SPI_SELECT(priv->spi, SPIDEV_TEMPERATURE(priv->devno), false);
}

/****************************************************************************
 * Name: max31865_config
 *
 * Description:
 *   Write the configuration register.
 *
 ****************************************************************************/

static void max31865_config(FAR struct max31865_dev_s *priv, uint8_t regval)
{
  if (priv->config.wires == 3)
    {
      regval |= MAX31865_CFG_3WIRE;
    }

  if (priv->config.filter50hz)
    {
      regval |= MAX31865_CFG_50HZ;
    }

  max31865_transfer(priv, MAX31865_REG_CONFIG | MAX31865_WRITE, &regval, 1);
}

/****************************************************************************
 * Name: max31865_cvd
 *
 * Description:
 *   Solve the Callendar-Van Dusen equation without the C term,
 *   R / R0 - 1 = A * T + B * T^2, for T.
 *
 ****************************************************************************/

static sensor_data_t max31865_cvd(sensor_data_t rn)
{
  sensor_data_t root;

  root = sensor_data_sqrt(sensor_data_add(sensor_data_itof(1),
                          sensor_data_mul(MAX31865_CVD_4BA2, rn)));
  return sensor_data_div(sensor_data_mul(MAX31865_CVD_2A, rn),
                         sensor_data_add(sensor_data_itof(1), root));
}

/****************************************************************************
 * Name: max31865_temperature
 *
 * Description:
 *   Convert the RTD register to degrees C.  Below 0 C the C term is added
 *   with two iterations.
 *
 ****************************************************************************/

static sensor_data_t max31865_temperature(FAR const struct max31865_config_s
                                          *config, uint16_t code)
{
  sensor_data_t rn;
  sensor_data_t temp;
  sensor_data_t t;
  int i;

  /* R / R0 - 1, with R = code / 2^15 * Rref */

  rn = sensor_data_divi(sensor_data_itof(code), 32768);
  rn = sensor_data_subi(sensor_data_divi(sensor_data_muli(rn, config->rref),
                                         config->r0), 1);

  temp = max31865_cvd(rn);

  for (i = 0; i < 2 && temp < 0; i++)
    {
      /* C * (T - 100) * T^3, with t = T / 100 */

      t    = sensor_data_divi(temp, 100);
      t    = sensor_data_mul(sensor_data_mul(sensor_data_subi(t, 1), t),
                             sensor_data_mul(t, t));
      temp = max31865_cvd(sensor_data_sub(rn,
                                          sensor_data_mul(MAX31865_CVD_C,
                                                          t)));
    }

  return temp;
}

/****************************************************************************
 * Name: max31865_measure
 *
 * Description:
 *   Run a one-shot conversion and read the RTD register.  The bus is held
 *   for the whole conversion, so a board input multiplexer driven from the
 *   chip select cannot switch meanwhile.
 *
 ****************************************************************************/

static uint16_t max31865_measure(FAR struct max31865_dev_s *priv)
{
  uint8_t buf[2];

  SPI_LOCK(priv->spi, true);
  SPI_SETMODE(priv->spi, SPIDEV_MODE1);
  SPI_SETBITS(priv->spi, 8);
  SPI_HWFEATURES(priv->spi, 0);
  SPI_SETFREQUENCY(priv->spi, MAX31865_SPI_MAXFREQ);

  max31865_config(priv, MAX31865_CFG_VBIAS | MAX31865_CFG_FAULTCLR);
  nxsched_usleep(MAX31865_BIAS_TIME);
  max31865_config(priv, MAX31865_CFG_VBIAS | MAX31865_CFG_1SHOT);
  nxsched_usleep(MAX31865_CONVERSION_TIME);
  max31865_transfer(priv, MAX31865_REG_RTD, buf, sizeof(buf));

  if ((buf[1] & 1) != 0)
    {
      max31865_transfer(priv, MAX31865_REG_FAULT, buf, 1);
      snwarn("WARNING: fault 0x%02x\n", buf[0]);
      buf[1] = 1;
    }

  /* Bias off between readings */

  max31865_config(priv, 0);
  SPI_LOCK(priv->spi, false);

  return ((uint16_t)buf[0] << 8) | buf[1];
}

/****************************************************************************
 * Name: max31865_thread
 *
 * Description:
 *   Read and publish the RTD every interval while it is enabled.
 *
 ****************************************************************************/

static int max31865_thread(int argc, FAR char **argv)
{
  FAR struct max31865_dev_s *priv =
    (FAR struct max31865_dev_s *)((uintptr_t)strtoul(argv[1], NULL, 16));
  struct sensor_temp temp;
  uint16_t code;

  while (true)
    {
      if (!priv->enabled)
        {
          nxsem_wait(&priv->run);
          continue;
        }

      code = max31865_measure(priv);
      if ((code & 1) == 0 && priv->enabled)
        {
          temp.temperature = max31865_temperature(&priv->config, code >> 1);
          temp.timestamp   = sensor_get_timestamp();
          priv->lower.push_event(priv->lower.priv, &temp, sizeof(temp));
        }

      nxsched_usleep(priv->interval);
    }

  return OK;
}

/****************************************************************************
 * Name: max31865_activate
 ****************************************************************************/

static int max31865_activate(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep, bool enable)
{
  FAR struct max31865_dev_s *priv = (FAR struct max31865_dev_s *)lower;
  bool start = enable && !priv->enabled;

  priv->enabled = enable;
  if (start)
    {
      nxsem_post(&priv->run);
    }

  return OK;
}

/****************************************************************************
 * Name: max31865_set_interval
 ****************************************************************************/

static int max31865_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                 FAR struct file *filep,
                                 FAR uint32_t *period_us)
{
  FAR struct max31865_dev_s *priv = (FAR struct max31865_dev_s *)lower;

  priv->interval = *period_us;
  return OK;
}

/****************************************************************************
 * Name: max31865_get_info
 ****************************************************************************/

static int max31865_get_info(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep,
                             FAR struct sensor_device_info_s *info)
{
  memset(info, 0, sizeof(*info));
  info->power      = sensor_data_ftof(2.0f);      /* 2mA, bias on */
  info->max_range  = sensor_data_ftof(850.0f);    /* IEC 60751 range */
  info->resolution = sensor_data_ftof(0.03125f);  /* about 1/32 C, PT100 */
  info->min_delay  = MAX31865_BIAS_TIME + MAX31865_CONVERSION_TIME;
  strlcpy(info->name, "MAX31865", sizeof(info->name));
  strlcpy(info->vendor, "Maxim", sizeof(info->vendor));
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: max31865_register_uorb
 *
 * Description:
 *   Register the RTD as the uORB topic /dev/uorb/sensor_temp<devno>.
 *
 * Input Parameters:
 *   devno  - The topic number and the SPIDEV_TEMPERATURE() chip select
 *   spi    - The SPI bus
 *   config - The RTD configuration
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int max31865_register_uorb(int devno, FAR struct spi_dev_s *spi,
                           FAR const struct max31865_config_s *config)
{
  FAR struct max31865_dev_s *priv;
  FAR char *argv[2];
  char arg1[32];
  int ret;

  DEBUGASSERT(spi != NULL && config != NULL);
  DEBUGASSERT(config->rref > 0 && config->r0 > 0);

  priv = kmm_zalloc(sizeof(struct max31865_dev_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->spi        = spi;
  priv->devno      = devno;
  priv->config     = *config;
  priv->interval   = MAX31865_DEFAULT_INTERVAL;
  priv->lower.ops  = &g_max31865_ops;
  priv->lower.type = SENSOR_TYPE_TEMPERATURE;
  nxsem_init(&priv->run, 0, 0);

  ret = sensor_register(&priv->lower, devno);
  if (ret < 0)
    {
      goto errout;
    }

  snprintf(arg1, sizeof(arg1), "%p", priv);
  argv[0] = arg1;
  argv[1] = NULL;
  ret = kthread_create("max31865", SCHED_PRIORITY_DEFAULT,
                       CONFIG_MAX31865_THREAD_STACKSIZE, max31865_thread,
                       argv);
  if (ret < 0)
    {
      sensor_unregister(&priv->lower, devno);
      goto errout;
    }

  return OK;

errout:
  snerr("ERROR: cannot register: %d\n", ret);
  nxsem_destroy(&priv->run);
  kmm_free(priv);
  return ret;
}
