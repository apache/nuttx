/****************************************************************************
 * drivers/sensors/spa06_uorb.c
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
#include <nuttx/sensors/sensor.h>
#include <nuttx/sensors/spa06.h>
#include <nuttx/wqueue.h>

/* Only float data type supported now */

#ifdef CONFIG_SENSORS_USE_B16
#  error fixed-point data type not supported yet
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define SPA06_ID_VAL            0x11

/* Registers */

#define SPA06_PRS_B2            0x00  /* Through TMP_XLSB at 0x05 */
#define SPA06_PRS_CFG           0x06
#define SPA06_TMP_CFG           0x07
#define SPA06_MEAS_CFG          0x08
#define SPA06_CFG_REG           0x09
#define SPA06_INT_STS           0x0a
#define SPA06_RESET             0x0c
#define SPA06_ID                0x0d
#define SPA06_COEF              0x10  /* 21 bytes, through 0x24 */

/* Bits */

#define MEAS_CFG_READY          ((1 << 7) | (1 << 6))   /* COEF and sensor */

/* Continuous pressure and temperature, internal sensor */

#define MEAS_CTRL_BACKGROUND    0x07

#define CFG_REG_INT_PRS         (1 << 4)
#define CFG_REG_P_SHIFT         (1 << 2)

#define INT_STS_PRS             (1 << 0)

#define SOFT_RST_KEY            0x09

/* Period the topic starts with, 50 Hz */

#define PERIOD_DEFAULT          20000

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Per measurement rate: its period, the PM_RATE code of the datasheet, the
 * TMP_RATE code, and the pressure oversampling, which is the highest the
 * rate leaves time for.  The temperature is always measured single.
 */

struct spa06_rate_s
{
  uint32_t period;                /* Microseconds */
  uint8_t rate;                   /* PM_RATE */
  uint8_t trate;                  /* TMP_RATE */
  uint8_t prc;                    /* PM_PRC */
};

struct spa06_dev_s
{
  struct sensor_lowerhalf_s lower;  /* Lower-half sensor driver */
  FAR struct i2c_master_s *i2c;     /* I2C interface */
  mutex_t lock;                     /* Serializes the configuration and the
                                      * accesses of the chip */
  struct work_s work;               /* The interrupt work queue structure */
  int irq;                          /* IRQ number of the interrupt line,
                                      * saved by the ISR so the worker can
                                      * re-enable it, negative until then */
  uint64_t timestamp;               /* When the measurement became ready,
                                      * taken in the ISR */
  bool enabled;                     /* If the chip measures */
  uint8_t rate;                     /* PM_RATE */
  uint8_t trate;                    /* TMP_RATE */
  uint8_t prc;                      /* PM_PRC */
  uint8_t skip;                     /* Ready results the worker drops, see
                                      * spa06_set_interval() */

  /* Calibration coefficients */

  int32_t c00;
  int32_t c10;
  int16_t c0;
  int16_t c1;
  int16_t c01;
  int16_t c11;
  int16_t c20;
  int16_t c21;
  int16_t c30;
  int16_t c31;
  int16_t c40;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The measurement time grows with the oversampling, and the chip cannot
 * keep up with a rate when the measurements of a second add up to more
 * than a second.  Sorted by descending period.
 */

static const struct spa06_rate_s g_rates[] =
{
  {1000000,  0, 0, 7},   /* 1 Hz, 128 times */
  { 640000,  8, 8, 7},   /* 25/16 Hz */
  { 320000,  9, 9, 7},   /* 25/8 Hz */
  { 250000,  1, 1, 7},   /* 2 Hz */
  { 160000, 10, 3, 6},   /* 25/4 Hz, 64 times */
  { 125000,  2, 2, 6},   /* 4 Hz */
  {  80000, 11, 3, 5},   /* 25/2 Hz, 32 times */
  {  62500,  3, 3, 5},   /* 8 Hz */
  {  40000, 12, 3, 4},   /* 25 Hz, 16 times */
  {  20000, 13, 3, 3},   /* 50 Hz, 8 times */
  {  15625,  4, 3, 3},   /* 16 Hz */
  {  10000, 14, 3, 2},   /* 100 Hz, 4 times */
  {   7812,  5, 3, 2},   /* 32 Hz */
  {   5000, 15, 3, 0},   /* 200 Hz, single */
  {   3906,  6, 3, 2},   /* 64 Hz, 2 times */
  {   1562,  7, 3, 1},   /* 128 Hz, 2 times */
};

/* Scale factor of the raw results per oversampling, the temperature always
 * being single.
 */

static const int32_t g_scale[] =
{
  524288, 1572864, 3670016, 7864320, 253952, 516096, 1040384, 2088960
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int spa06_writereg8(FAR struct spa06_dev_s *priv, uint8_t regaddr,
                           uint8_t regval);
static int spa06_readregs(FAR struct spa06_dev_s *priv, uint8_t regaddr,
                          FAR uint8_t *buffer, uint8_t buflen);
static int spa06_configure(FAR struct spa06_dev_s *priv);
static int spa06_checkid(FAR struct spa06_dev_s *priv);
static int spa06_getcoef(FAR struct spa06_dev_s *priv);
static int spa06_reset(FAR struct spa06_dev_s *priv);
static void spa06_measure(FAR struct spa06_dev_s *priv,
                          FAR const uint8_t *buf,
                          FAR struct sensor_baro *baro);
static void spa06_worker(FAR void *arg);
static int spa06_interrupt(int irq, FAR void *context, FAR void *arg);
static int spa06_activate(FAR struct sensor_lowerhalf_s *lower,
                          FAR struct file *filep, bool enable);
static int spa06_set_interval(FAR struct sensor_lowerhalf_s *lower,
                              FAR struct file *filep,
                              FAR uint32_t *period_us);

static const struct sensor_ops_s g_sensor_ops =
{
  .activate     = spa06_activate,
  .set_interval = spa06_set_interval,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: spa06_writereg8
 *
 * Description:
 *   Write to an 8-bit SPA06-003 register.
 *
 ****************************************************************************/

static int spa06_writereg8(FAR struct spa06_dev_s *priv, uint8_t regaddr,
                           uint8_t regval)
{
  uint8_t buf[2];
  struct i2c_msg_s msg;
  int ret;

  buf[0] = regaddr;
  buf[1] = regval;

  msg.frequency = CONFIG_SPA06_I2C_FREQUENCY;
  msg.addr = SPA06_I2C_ADDR;
  msg.flags = 0;
  msg.buffer = buf;
  msg.length = sizeof(buf);

  ret = I2C_TRANSFER(priv->i2c, &msg, 1);
  return ret < 0 ? ret : OK;
}

/****************************************************************************
 * Name: spa06_readregs
 *
 * Description:
 *   Read registers starting at regaddr, in one transfer.
 *
 ****************************************************************************/

static int spa06_readregs(FAR struct spa06_dev_s *priv, uint8_t regaddr,
                          FAR uint8_t *buffer, uint8_t buflen)
{
  struct i2c_msg_s msg[2];
  int ret;

  msg[0].frequency = CONFIG_SPA06_I2C_FREQUENCY;
  msg[0].addr = SPA06_I2C_ADDR;
  msg[0].flags = 0;
  msg[0].buffer = &regaddr;
  msg[0].length = 1;

  msg[1].frequency = CONFIG_SPA06_I2C_FREQUENCY;
  msg[1].addr = SPA06_I2C_ADDR;
  msg[1].flags = I2C_M_READ;
  msg[1].buffer = buffer;
  msg[1].length = buflen;

  ret = I2C_TRANSFER(priv->i2c, msg, 2);
  return ret < 0 ? ret : OK;
}

/****************************************************************************
 * Name: spa06_configure
 *
 * Description:
 *   Write the measurement rate and precision to the chip.
 *
 ****************************************************************************/

static int spa06_configure(FAR struct spa06_dev_s *priv)
{
  int ret;

  /* The result is shifted right when the oversampling is more than eight,
   * which the scale factors take into account.  Every pressure result
   * raises the interrupt, active low on a line that is pulled high.
   */

  ret = spa06_writereg8(priv, SPA06_PRS_CFG, (priv->rate << 4) | priv->prc);
  if (ret == OK)
    {
      ret = spa06_writereg8(priv, SPA06_TMP_CFG, priv->trate << 4);
    }

  if (ret == OK)
    {
      ret = spa06_writereg8(priv, SPA06_CFG_REG,
                            CFG_REG_INT_PRS |
                            (priv->prc > 3 ? CFG_REG_P_SHIFT : 0));
    }

  return ret;
}

/****************************************************************************
 * Name: spa06_checkid
 *
 * Description:
 *   Check the device ID of the chip.
 *
 ****************************************************************************/

static int spa06_checkid(FAR struct spa06_dev_s *priv)
{
  uint8_t id = 0;
  int ret;

  ret = spa06_readregs(priv, SPA06_ID, &id, 1);
  if (ret < 0)
    {
      snerr("ERROR: Failed to read the ID: %d\n", ret);
      return ret;
    }

  if (id != SPA06_ID_VAL)
    {
      snerr("ERROR: Wrong ID: 0x%02x\n", id);
      return -ENODEV;
    }

  return OK;
}

/****************************************************************************
 * Name: spa06_getcoef
 *
 * Description:
 *   Read the calibration coefficients.
 *
 ****************************************************************************/

static int spa06_getcoef(FAR struct spa06_dev_s *priv)
{
  uint8_t coef[21];
  int ret;

  ret = spa06_readregs(priv, SPA06_COEF, coef, sizeof(coef));
  if (ret < 0)
    {
      snerr("ERROR: Failed to read the coefficients: %d\n", ret);
      return ret;
    }

  /* c0, c1, c31 and c40 are 12 bit, c00 and c10 20 bit, the others 16
   * bit, all in two's complement.
   */

  priv->c0  = (int16_t)((coef[0] << 4) | (coef[1] >> 4));
  priv->c1  = (int16_t)(((coef[1] & 0x0f) << 8) | coef[2]);
  priv->c00 = (int32_t)((coef[3] << 12) | (coef[4] << 4) | (coef[5] >> 4));
  priv->c10 = (int32_t)(((coef[5] & 0x0f) << 16) | (coef[6] << 8) |
                        coef[7]);
  priv->c01 = (int16_t)((coef[8] << 8) | coef[9]);
  priv->c11 = (int16_t)((coef[10] << 8) | coef[11]);
  priv->c20 = (int16_t)((coef[12] << 8) | coef[13]);
  priv->c21 = (int16_t)((coef[14] << 8) | coef[15]);
  priv->c30 = (int16_t)((coef[16] << 8) | coef[17]);
  priv->c31 = (int16_t)((coef[18] << 4) | (coef[19] >> 4));
  priv->c40 = (int16_t)(((coef[19] & 0x0f) << 8) | coef[20]);

  if (priv->c0 >= 2048)
    {
      priv->c0 -= 4096;
    }

  if (priv->c1 >= 2048)
    {
      priv->c1 -= 4096;
    }

  if (priv->c00 >= 524288)
    {
      priv->c00 -= 1048576;
    }

  if (priv->c10 >= 524288)
    {
      priv->c10 -= 1048576;
    }

  if (priv->c31 >= 2048)
    {
      priv->c31 -= 4096;
    }

  if (priv->c40 >= 2048)
    {
      priv->c40 -= 4096;
    }

  return OK;
}

/****************************************************************************
 * Name: spa06_measure
 *
 * Description:
 *   Compensate the raw pressure and temperature of the chip with the
 *   formula of the datasheet.
 *
 ****************************************************************************/

static void spa06_measure(FAR struct spa06_dev_s *priv,
                          FAR const uint8_t *buf,
                          FAR struct sensor_baro *baro)
{
  int32_t praw = ((int32_t)buf[0] << 16) | ((int32_t)buf[1] << 8) | buf[2];
  int32_t traw = ((int32_t)buf[3] << 16) | ((int32_t)buf[4] << 8) | buf[5];
  float p;
  float p2;
  float p3;
  float t;

  /* The raw results are 24 bit in two's complement */

  if (praw >= 8388608)
    {
      praw -= 16777216;
    }

  if (traw >= 8388608)
    {
      traw -= 16777216;
    }

  p  = (float)praw / g_scale[priv->prc];
  t  = (float)traw / g_scale[0];
  p2 = p * p;
  p3 = p2 * p;

  baro->temperature = sensor_data_ftof(priv->c0 * 0.5f + priv->c1 * t);
  baro->pressure = sensor_data_ftof((priv->c00 + priv->c10 * p +
                                     priv->c20 * p2 + priv->c30 * p3 +
                                     priv->c40 * p2 * p2 +
                                     t * (priv->c01 + priv->c11 * p +
                                          priv->c21 * p2 +
                                          priv->c31 * p3)) / 100.0f);
}

/****************************************************************************
 * Name: spa06_worker
 *
 * Description:
 *   Take the measurement the chip has announced, and publish it.  Should
 *   not be called in interrupt context since it may take too long.
 *
 *   The measurement and the interrupt status come in one read, the status
 *   last: the chip clears it when it is read, which lets the line go high
 *   again for the next measurement.
 *
 *   Re-enables the interrupt the ISR disabled.
 *
 ****************************************************************************/

static void spa06_worker(FAR void *arg)
{
  FAR struct spa06_dev_s *priv = arg;
  struct sensor_baro baro;
  uint8_t buf[SPA06_INT_STS - SPA06_PRS_B2 + 1];
  bool ready = false;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return;
    }

  if (priv->enabled)
    {
      ret = spa06_readregs(priv, SPA06_PRS_B2, buf, sizeof(buf));
      if (ret == OK &&
          (buf[SPA06_INT_STS - SPA06_PRS_B2] & INT_STS_PRS) != 0)
        {
          ready = true;
          if (priv->skip > 0)
            {
              priv->skip--;
              ready = false;
            }
        }
    }

  nxmutex_unlock(&priv->lock);

  if (ready)
    {
      spa06_measure(priv, buf, &baro);
      baro.timestamp = priv->timestamp;
      priv->lower.push_event(priv->lower.priv, &baro, sizeof(baro));
    }

  up_enable_irq(priv->irq);
}

/****************************************************************************
 * Name: spa06_interrupt
 *
 * Description:
 *   ISR for the interrupt line.  Timestamps here, where the measurement
 *   really became ready -- the I2C read cannot run in interrupt context,
 *   so it is deferred to spa06_worker() on HPWORK.
 *
 *   The interrupt is disabled here and only re-enabled once the worker has
 *   read the result: a second edge while it is disabled is kept pending and
 *   served right after.
 *
 ****************************************************************************/

static int spa06_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct spa06_dev_s *priv = (FAR struct spa06_dev_s *)arg;
  int ret;

  UNUSED(context);

  priv->timestamp = sensor_get_timestamp();
  priv->irq = irq;
  up_disable_irq(irq);

  ret = work_queue(HPWORK, &priv->work, spa06_worker, priv, 0);
  if (ret < 0)
    {
      up_enable_irq(irq);
    }

  return ret;
}

/****************************************************************************
 * Name: spa06_activate
 *
 * Description:
 *   Enable or disable the chip.
 *
 ****************************************************************************/

static int spa06_activate(FAR struct sensor_lowerhalf_s *lower,
                          FAR struct file *filep, bool enable)
{
  FAR struct spa06_dev_s *priv = (FAR struct spa06_dev_s *)lower;
  uint8_t intsts;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (enable)
    {
      priv->enabled = true;
      priv->skip = 0;

      /* The datasheet has the configuration written before the mode.  The
       * interrupt status is read once before the chip starts: a result
       * left over from before would keep the line low, and the next result
       * gives no edge then.
       */

      ret = spa06_configure(priv);
      if (ret == OK)
        {
          ret = spa06_readregs(priv, SPA06_INT_STS, &intsts, 1);
        }

      if (ret == OK)
        {
          ret = spa06_writereg8(priv, SPA06_MEAS_CFG, MEAS_CTRL_BACKGROUND);
        }

      if (ret < 0)
        {
          priv->enabled = false;
        }
    }
  else
    {
      priv->enabled = false;
      work_cancel(HPWORK, &priv->work);
      ret = spa06_writereg8(priv, SPA06_MEAS_CFG, 0);

      /* A cancelled worker no longer re-enables the interrupt the ISR
       * disabled.
       */

      if (priv->irq >= 0)
        {
          up_enable_irq(priv->irq);
        }
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: spa06_set_interval
 *
 * Description:
 *   Set the measurement rate of the chip to the slowest one that is at
 *   least as fast as asked for, and report the period that gives.
 *
 *   A chip that measures is stopped for the new rate and started again:
 *   the measurement it is in the middle of still ends with the old
 *   oversampling, and its count does not fit the new scale, so the worker
 *   drops the next ready result.
 *
 ****************************************************************************/

static int spa06_set_interval(FAR struct sensor_lowerhalf_s *lower,
                              FAR struct file *filep,
                              FAR uint32_t *period_us)
{
  FAR struct spa06_dev_s *priv = (FAR struct spa06_dev_s *)lower;
  FAR const struct spa06_rate_s *rate;
  uint8_t intsts;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* The last entry is the fastest rate of the chip, taken when nothing
   * slower is as fast as asked for.
   */

  for (rate = g_rates; rate < g_rates + nitems(g_rates) - 1; rate++)
    {
      if (rate->period <= *period_us)
        {
          break;
        }
    }

  priv->rate  = rate->rate;
  priv->trate = rate->trate;
  priv->prc   = rate->prc;

  /* The period of the chip: the upper half counts the time of its samples
   * by it, and leaves out what a slower request does not need.
   */

  *period_us = rate->period;

  if (priv->enabled)
    {
      ret = spa06_writereg8(priv, SPA06_MEAS_CFG, 0);
      if (ret == OK)
        {
          ret = spa06_configure(priv);
        }

      /* An interrupt that is still asserted from before is cleared with
       * its status: a line held low gives no edge for the next result.
       */

      if (ret == OK)
        {
          ret = spa06_readregs(priv, SPA06_INT_STS, &intsts, 1);
        }

      if (ret == OK)
        {
          priv->skip = 1;
          ret = spa06_writereg8(priv, SPA06_MEAS_CFG, MEAS_CTRL_BACKGROUND);
        }
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: spa06_reset
 *
 * Description:
 *   Reset the chip and wait until its calibration is loaded again.
 *
 ****************************************************************************/

static int spa06_reset(FAR struct spa06_dev_s *priv)
{
  uint8_t meascfg = 0;
  int ret;
  int i;

  ret = spa06_writereg8(priv, SPA06_RESET, SOFT_RST_KEY);
  for (i = 0; ret == OK && i < 20; i++)
    {
      nxsched_usleep(1000);
      ret = spa06_readregs(priv, SPA06_MEAS_CFG, &meascfg, 1);
      if (ret == OK && (meascfg & MEAS_CFG_READY) == MEAS_CFG_READY)
        {
          return OK;
        }
    }

  return ret == OK ? -EIO : ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: spa06_register
 *
 * Description:
 *   Register the SPA06-003 as uORB barometer topic sensor_baro<devno>.
 *
 ****************************************************************************/

int spa06_register(FAR struct i2c_master_s *i2c, uint8_t devno,
                   FAR const struct spa06_config_s *config)
{
  FAR struct spa06_dev_s *priv;
  uint32_t period = PERIOD_DEFAULT;
  int ret;

  DEBUGASSERT(i2c != NULL && config != NULL && config->attach != NULL);

  priv = kmm_zalloc(sizeof(struct spa06_dev_s));
  if (priv == NULL)
    {
      snerr("ERROR: Failed to allocate instance\n");
      return -ENOMEM;
    }

  priv->i2c = i2c;
  priv->irq = -1;
  priv->lower.type = SENSOR_TYPE_BAROMETER;
  priv->lower.ops = &g_sensor_ops;
  priv->lower.nbuffer = 1;
  nxmutex_init(&priv->lock);
  spa06_set_interval(&priv->lower, NULL, &period);

  /* The chip keeps its registers across a reset of the MCU, so start from
   * the defaults, and wait for the calibration to be loaded again.
   */

  ret = spa06_reset(priv);
  if (ret == OK)
    {
      ret = spa06_checkid(priv);
    }

  if (ret == OK)
    {
      ret = spa06_getcoef(priv);
    }

  if (ret == OK)
    {
      ret = config->attach(spa06_interrupt, priv);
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
