/****************************************************************************
 * drivers/sensors/qmc6309_uorb.c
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
#include <debug.h>
#include <errno.h>
#include <stdint.h>
#include <sys/param.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/nuttx.h>
#include <nuttx/sched.h>
#include <nuttx/sensors/qmc6309.h>
#include <nuttx/sensors/sensor.h>
#include <nuttx/wqueue.h>

/* Only float data type supported now */

#ifdef CONFIG_SENSORS_USE_B16
#  error fixed-point data type not supported yet
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define QMC6309_ID_VAL         0x90

/* Registers */

#define QMC6309_CHIP_ID        0x00
#define QMC6309_XOUT_LSB       0x01  /* Through ZOUT_MSB at 0x06 */
#define QMC6309_STATUS         0x09
#define QMC6309_CTRL1          0x0a
#define QMC6309_CTRL2          0x0b

/* Bits */

#define STATUS_DRDY            (1 << 0)
#define STATUS_NVM             ((1 << 4) | (1 << 3))  /* Load done and ready */

#define CTRL1_MODE_SUSPEND     0x00
#define CTRL1_MODE_NORMAL      0x01
#define CTRL1_OSR              0x60  /* OSR2 = 8 at bits 7:5, OSR1 = 8 at
                                      * bits 4:3, as in the datasheet */

#define CTRL2_SOFT_RST         (1 << 7)

/* The code of the full scale range in CTRL2, and the range in Gauss */

#define QMC6309_RNG            (CONFIG_QMC6309_RANGE == 8 ? 2 : \
                                CONFIG_QMC6309_RANGE == 16 ? 1 : 0)

/* Period the topic starts with, 50 Hz */

#define PERIOD_DEFAULT          20000

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct qmc6309_dev_s
{
  struct sensor_lowerhalf_s lower;  /* Lower-half sensor driver */
  FAR struct i2c_master_s *i2c;     /* I2C interface */
  mutex_t lock;                     /* Serializes the configuration and the
                                      * accesses of the chip */
  struct work_s work;               /* The worker that polls the chip */
  uint32_t period;                  /* Polling period, microseconds */
  clock_t ticks;                    /* The same, in system ticks */
  bool enabled;                     /* If the chip measures */
  uint8_t odr;                      /* ODR code */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The period of each ODR code, sorted by descending period */

static const uint32_t g_odr_period[] =
{
  1000000, 100000, 20000, 10000, 5000
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int qmc6309_writereg8(FAR struct qmc6309_dev_s *priv, uint8_t regaddr,
                             uint8_t regval);
static int qmc6309_readregs(FAR struct qmc6309_dev_s *priv, uint8_t regaddr,
                            FAR uint8_t *buffer, uint8_t buflen);
static int qmc6309_start(FAR struct qmc6309_dev_s *priv);
static void qmc6309_worker(FAR void *arg);
static int qmc6309_activate(FAR struct sensor_lowerhalf_s *lower,
                            FAR struct file *filep, bool enable);
static int qmc6309_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep,
                                FAR uint32_t *period_us);

static const struct sensor_ops_s g_sensor_ops =
{
  .activate     = qmc6309_activate,
  .set_interval = qmc6309_set_interval,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: qmc6309_writereg8
 *
 * Description:
 *   Write to an 8-bit QMC6309 register.
 *
 ****************************************************************************/

static int qmc6309_writereg8(FAR struct qmc6309_dev_s *priv, uint8_t regaddr,
                             uint8_t regval)
{
  uint8_t buf[2];
  struct i2c_msg_s msg;
  int ret;

  buf[0] = regaddr;
  buf[1] = regval;

  msg.frequency = CONFIG_QMC6309_I2C_FREQUENCY;
  msg.addr = QMC6309_I2C_ADDR;
  msg.flags = 0;
  msg.buffer = buf;
  msg.length = sizeof(buf);

  ret = I2C_TRANSFER(priv->i2c, &msg, 1);
  return ret < 0 ? ret : OK;
}

/****************************************************************************
 * Name: qmc6309_readregs
 *
 * Description:
 *   Read registers starting at regaddr, in one transfer.
 *
 ****************************************************************************/

static int qmc6309_readregs(FAR struct qmc6309_dev_s *priv, uint8_t regaddr,
                            FAR uint8_t *buffer, uint8_t buflen)
{
  struct i2c_msg_s msg[2];
  int ret;

  msg[0].frequency = CONFIG_QMC6309_I2C_FREQUENCY;
  msg[0].addr = QMC6309_I2C_ADDR;
  msg[0].flags = 0;
  msg[0].buffer = &regaddr;
  msg[0].length = 1;

  msg[1].frequency = CONFIG_QMC6309_I2C_FREQUENCY;
  msg[1].addr = QMC6309_I2C_ADDR;
  msg[1].flags = I2C_M_READ;
  msg[1].buffer = buffer;
  msg[1].length = buflen;

  ret = I2C_TRANSFER(priv->i2c, msg, 2);
  return ret < 0 ? ret : OK;
}

/****************************************************************************
 * Name: qmc6309_start
 *
 * Description:
 *   Take the chip from suspend mode into normal mode, with the data rate
 *   and the range of the device structure.  Set and reset stays on.
 *
 ****************************************************************************/

static int qmc6309_start(FAR struct qmc6309_dev_s *priv)
{
  int ret;

  ret = qmc6309_writereg8(priv, QMC6309_CTRL2, (priv->odr << 4) |
                          (QMC6309_RNG << 2));
  if (ret == OK)
    {
      ret = qmc6309_writereg8(priv, QMC6309_CTRL1,
                              CTRL1_OSR | CTRL1_MODE_NORMAL);
    }

  return ret;
}

/****************************************************************************
 * Name: qmc6309_worker
 *
 * Description:
 *   Take the latest measurement out of the chip and publish it.  Should
 *   not be called in interrupt context since it may take too long.
 *
 ****************************************************************************/

static void qmc6309_worker(FAR void *arg)
{
  FAR struct qmc6309_dev_s *priv = arg;
  struct sensor_mag mag;
  uint8_t buf[6];
  uint8_t status = 0;
  bool ready = false;
  clock_t delay;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return;
    }

  if (priv->enabled)
    {
      /* Reading the status register clears its data ready flag */

      ret = qmc6309_readregs(priv, QMC6309_STATUS, &status, 1);
      if (ret == OK && (status & STATUS_DRDY) != 0)
        {
          ready = qmc6309_readregs(priv, QMC6309_XOUT_LSB, buf,
                                   sizeof(buf)) == OK;
        }

      /* The measurements follow the clock of the chip, the work queue the
       * system tick: wake up one tick before the next one is due, then
       * every tick until it is there.
       */

      delay = ready ? priv->ticks - 1 : 1;
      work_queue(HPWORK, &priv->work, qmc6309_worker, priv,
                 delay > 0 ? delay : 1);
    }

  nxmutex_unlock(&priv->lock);

  if (ready)
    {
      float scale = (float)CONFIG_QMC6309_RANGE / 32000.0f;

      mag.timestamp = sensor_get_timestamp();
      mag.x = sensor_data_ftof((int16_t)(buf[0] | (buf[1] << 8)) * scale);
      mag.y = sensor_data_ftof((int16_t)(buf[2] | (buf[3] << 8)) * scale);
      mag.z = sensor_data_ftof((int16_t)(buf[4] | (buf[5] << 8)) * scale);
      mag.temperature = 0;
      mag.status = 0;
      priv->lower.push_event(priv->lower.priv, &mag, sizeof(mag));
    }
}

/****************************************************************************
 * Name: qmc6309_activate
 *
 * Description:
 *   Enable or disable the chip.
 *
 ****************************************************************************/

static int qmc6309_activate(FAR struct sensor_lowerhalf_s *lower,
                            FAR struct file *filep, bool enable)
{
  FAR struct qmc6309_dev_s *priv = (FAR struct qmc6309_dev_s *)lower;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (enable)
    {
      priv->enabled = true;
      ret = qmc6309_start(priv);
      if (ret == OK)
        {
          work_queue(HPWORK, &priv->work, qmc6309_worker, priv, 1);
        }
      else
        {
          priv->enabled = false;
        }
    }
  else
    {
      priv->enabled = false;
      work_cancel(HPWORK, &priv->work);
      ret = qmc6309_writereg8(priv, QMC6309_CTRL1, CTRL1_MODE_SUSPEND);
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: qmc6309_set_interval
 *
 * Description:
 *   Set the measurement period to a multiple of the system tick, and the
 *   data rate of the chip to the slowest one that is at least that fast.
 *
 ****************************************************************************/

static int qmc6309_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep,
                                FAR uint32_t *period_us)
{
  FAR struct qmc6309_dev_s *priv = (FAR struct qmc6309_dev_s *)lower;
  int odr;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  priv->ticks = (*period_us + USEC_PER_TICK / 2) / USEC_PER_TICK;
  if (priv->ticks < 1)
    {
      priv->ticks = 1;
    }

  priv->period = priv->ticks * USEC_PER_TICK;

  for (odr = 0; odr < nitems(g_odr_period); odr++)
    {
      if (g_odr_period[odr] <= priv->period)
        {
          break;
        }
    }

  priv->odr = odr;
  *period_us = priv->period;

  /* The datasheet has the chip pass through suspend mode between modes */

  if (priv->enabled)
    {
      ret = qmc6309_writereg8(priv, QMC6309_CTRL1, CTRL1_MODE_SUSPEND);
      if (ret == OK)
        {
          ret = qmc6309_start(priv);
        }
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: qmc6309_register_uorb
 *
 * Description:
 *   Register the QMC6309 as uORB magnetometer topic.
 *
 ****************************************************************************/

int qmc6309_register_uorb(int devno, FAR struct i2c_master_s *i2c)
{
  FAR struct qmc6309_dev_s *priv;
  uint8_t regval = 0;
  uint32_t period = PERIOD_DEFAULT;
  int ret;
  int i;

  DEBUGASSERT(i2c != NULL);

  priv = kmm_zalloc(sizeof(struct qmc6309_dev_s));
  if (priv == NULL)
    {
      snerr("ERROR: Failed to allocate instance\n");
      return -ENOMEM;
    }

  priv->i2c = i2c;
  priv->lower.type = SENSOR_TYPE_MAGNETIC_FIELD;
  priv->lower.ops = &g_sensor_ops;
  priv->lower.nbuffer = 1;
  nxmutex_init(&priv->lock);
  qmc6309_set_interval(&priv->lower, NULL, &period);

  /* The chip keeps its registers across a reset of the MCU, so start from
   * the defaults.  The reset bit is not cleared by the chip itself, and
   * the values of the NVM are loaded afterwards.
   */

  ret = qmc6309_writereg8(priv, QMC6309_CTRL2, CTRL2_SOFT_RST);
  if (ret == OK)
    {
      ret = qmc6309_writereg8(priv, QMC6309_CTRL2, 0);
    }

  if (ret == OK)
    {
      for (i = 0; i < 20; i++)
        {
          nxsched_usleep(1000);
          ret = qmc6309_readregs(priv, QMC6309_STATUS, &regval, 1);
          if (ret < 0 || (regval & STATUS_NVM) == STATUS_NVM)
            {
              break;
            }
        }

      if (ret == OK && (regval & STATUS_NVM) != STATUS_NVM)
        {
          ret = -EIO;
        }
    }

  if (ret == OK)
    {
      ret = qmc6309_readregs(priv, QMC6309_CHIP_ID, &regval, 1);
      if (ret == OK && regval != QMC6309_ID_VAL)
        {
          snerr("ERROR: Wrong ID: 0x%02x\n", regval);
          ret = -ENODEV;
        }
    }

  if (ret == OK)
    {
      ret = sensor_register(&priv->lower, devno);
    }

  if (ret < 0)
    {
      nxmutex_destroy(&priv->lock);
      kmm_free(priv);
    }

  return ret;
}
