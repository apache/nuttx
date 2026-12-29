/****************************************************************************
 * drivers/sensors/sc7u22_uorb.c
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
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/nuttx.h>
#include <nuttx/sched.h>
#include <nuttx/sensors/sc7u22.h>
#include <nuttx/sensors/sensor.h>
#include <nuttx/spi/spi.h>
#include <nuttx/wqueue.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define SC7U22_WHO_AM_I_VAL     0x6a

/* Registers */

#define SC7U22_WHO_AM_I         0x01
#define SC7U22_INT1_OUT_SEL1    0x05
#define SC7U22_DATA_STAT        0x0b
#define SC7U22_ACC_XH           0x0c  /* ACC_XH..GYR_ZL follow without a gap */
#define SC7U22_TEMP_H           0x22
#define SC7U22_ACC_CONF         0x40
#define SC7U22_ACC_RANGE        0x41
#define SC7U22_GYR_CONF         0x42
#define SC7U22_GYR_RANGE        0x43
#define SC7U22_SOFT_RST         0x4a
#define SC7U22_PWR_CTRL         0x7d

/* Bits */

#define DATA_STAT_DRDY_ACC      (1 << 0)
#define DATA_STAT_DRDY_GYR      (1 << 1)
#define DATA_STAT_DRDY_TMP      (1 << 2)
#define DATA_STAT_DRDY          (DATA_STAT_DRDY_TMP | DATA_STAT_DRDY_GYR | \
                                 DATA_STAT_DRDY_ACC)

/* Only the data ready signals of the two channels go to the interrupt.
 * The temperature is taken along when its flag shows up in the status:
 * enabling its own conversions and signal costs about a hundred
 * interrupts more per second, and leaves the temperature of a lone
 * accelerometer stuck.
 */

#define INT1_ACC                (1 << 0)
#define INT1_GYR                (1 << 2)
#define INT1_DRDY               (INT1_GYR | INT1_ACC)

#define PWR_GYR_EN              (1 << 1)
#define PWR_ACC_EN              (1 << 2)

/* The first bit of the address selects the direction.  The bit order
 * printed in the datasheet is reversed.
 */

#define SC7U22_READ             0x80
#define SOFT_RST_KEY            0xa5

/* ACC_CONF and GYR_CONF: the filter in high performance mode with the
 * default bandwidth, and the output data rate in the low four bits.  The
 * bandwidth averages 3.2 kHz / (4 * ODR) gyroscope samples, which is not
 * a whole number from 1600 Hz on: there the chip runs without averaging,
 * as it does in the self-test of the datasheet.
 */

#define CONF_BASE               0xa0
#define CONF_NO_AVG             0x80

/* The period of each output data rate, in microseconds, indexed by the ODR
 * field of ACC_CONF and GYR_CONF.  The chip has no rate where the entry is
 * zero.
 */

static const uint32_t ACC_ODR_PERIOD[] =
{
  0, 0, 0, 0, 0, 80000, 40000, 20000, 10000, 5000, 2500, 1250, 625
};

static const uint32_t GYR_ODR_PERIOD[] =
{
  0, 0, 0, 0, 0, 0, 40000, 20000, 10000, 5000, 2500, 1250, 625, 312
};

/* Sensitivity per full scale range, in the order of the FS field */

#define MILLIG_TO_MS2 (0.0098067f)
#define MDPS_TO_RADS (3.141592653f / (180.0f * 1000.0f))

static const sensor_data_t ACC_SENS[] =
{
  sensor_data_ftof(0.061f * MILLIG_TO_MS2),   /* +-2g */
  sensor_data_ftof(0.122f * MILLIG_TO_MS2),   /* +-4g */
  sensor_data_ftof(0.244f * MILLIG_TO_MS2),   /* +-8g */
  sensor_data_ftof(0.488f * MILLIG_TO_MS2),   /* +-16g */
};

static const sensor_data_t GYR_SENS[] =
{
  sensor_data_ftof(61.035f * MDPS_TO_RADS),   /* +-2000dps */
  sensor_data_ftof(30.520f * MDPS_TO_RADS),   /* +-1000dps */
  sensor_data_ftof(15.260f * MDPS_TO_RADS),   /* +-500dps */
  sensor_data_ftof(7.630f * MDPS_TO_RADS),    /* +-250dps */
  sensor_data_ftof(3.815f * MDPS_TO_RADS),    /* +-125dps */
};

/* Output data rate the topics start with, 100 Hz */

#define ODR_DEFAULT             8

/* The fastest output data rate of the gyroscope at which the filter still
 * averages, 800 Hz
 */

#define GYR_ODR_NO_AVG          12

/* Time the datasheet lets pass after a channel is powered, before its
 * range and data rate are written, and after a register is written before
 * it is read back.
 */

#define ACC_STARTUP             (10 * 1000)
#define GYR_STARTUP             (250 * 1000)
#define CONF_SETTLE             (2 * 1000)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Represents a lower half sensor driver of the SC7U22, one of the two
 * channels of the chip.
 */

struct sc7u22_sens_s
{
  struct sensor_lowerhalf_s lower;  /* Lower-half sensor driver */
  FAR struct sc7u22_dev_s *dev;     /* Reference to parent device */
  FAR const uint32_t *periods;      /* Period of each output data rate */
  uint8_t nperiods;                 /* Number of entries in periods[] */
  uint8_t odr;                      /* Output data rate, an index into
                                      * periods[] */
  uint8_t conf_reg;                 /* ACC_CONF or GYR_CONF */
  uint8_t range_reg;                /* ACC_RANGE or GYR_RANGE */
  uint8_t range;                    /* Value written to range_reg */
  uint8_t fast_odr;                 /* Output data rate from which the
                                      * filter must not average, 0xff when
                                      * never */
  uint8_t en;                       /* Bit of PWR_CTRL that powers the
                                      * channel */
  bool enabled;                     /* If this sensor is enabled */
  useconds_t startup;               /* Start-up time of the channel */
};

/* Represents the SC7U22 device */

struct sc7u22_dev_s
{
  struct sc7u22_sens_s gyro;        /* Gyroscope lower half */
  struct sc7u22_sens_s accel;       /* Accelerometer lower half */
  FAR struct spi_dev_s *spi;        /* SPI interface */
  mutex_t lock;                     /* Serializes the configuration of the
                                      * chip between the two channels */
  struct work_s work;               /* Shared interrupt work queue
                                      * structure -- one burst read serves
                                      * both channels */
  int irq;                          /* IRQ number of the data ready line,
                                      * saved by the ISR so the worker can
                                      * re-enable it, negative until then */
  uint64_t timestamp;               /* When the data became ready, taken in
                                      * the ISR */
  sensor_data_t temperature;        /* Last temperature read from the chip */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int sc7u22_activate(FAR struct sensor_lowerhalf_s *lower,
                           FAR struct file *filep, bool enable);
static int sc7u22_set_interval(FAR struct sensor_lowerhalf_s *lower,
                               FAR struct file *filep,
                               FAR uint32_t *period_us);

static const struct sensor_ops_s g_sensor_ops =
{
  .activate     = sc7u22_activate,
  .set_interval = sc7u22_set_interval,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sc7u22_bus
 *
 * Description:
 *   Bring the bus into the state the chip takes, for every transfer: the
 *   bus is shared, and whoever used it last, the spi tool for one, leaves
 *   its settings behind.
 *
 ****************************************************************************/

static void sc7u22_bus(FAR struct sc7u22_dev_s *dev)
{
  SPI_SETMODE(dev->spi, SPIDEV_MODE3);
  SPI_SETBITS(dev->spi, 8);
  SPI_SETFREQUENCY(dev->spi, CONFIG_SC7U22_SPI_FREQUENCY);
}

/****************************************************************************
 * Name: sc7u22_read
 *
 * Description:
 *   Read registers starting at regaddr, in one transaction.
 *
 ****************************************************************************/

static int sc7u22_read(FAR struct sc7u22_dev_s *dev, uint8_t regaddr,
                       FAR uint8_t *buffer, size_t buflen)
{
  uint8_t cmd = SC7U22_READ | regaddr;

  SPI_LOCK(dev->spi, true);
  sc7u22_bus(dev);
  SPI_SELECT(dev->spi, 0, true);
  SPI_SNDBLOCK(dev->spi, &cmd, 1);
  SPI_RECVBLOCK(dev->spi, buffer, buflen);
  SPI_SELECT(dev->spi, 0, false);
  SPI_LOCK(dev->spi, false);
  return OK;
}

/****************************************************************************
 * Name: sc7u22_write
 *
 * Description:
 *   Write one register.
 *
 ****************************************************************************/

static int sc7u22_write(FAR struct sc7u22_dev_s *dev, uint8_t regaddr,
                        uint8_t regval)
{
  uint8_t buf[2];

  buf[0] = regaddr;
  buf[1] = regval;

  SPI_LOCK(dev->spi, true);
  sc7u22_bus(dev);
  SPI_SELECT(dev->spi, 0, true);
  SPI_SNDBLOCK(dev->spi, buf, sizeof(buf));
  SPI_SELECT(dev->spi, 0, false);
  SPI_LOCK(dev->spi, false);
  return OK;
}

/****************************************************************************
 * Name: sc7u22_modify
 *
 * Description:
 *   Change the bits of clear in one register to set.
 *
 ****************************************************************************/

static int sc7u22_modify(FAR struct sc7u22_dev_s *dev, uint8_t regaddr,
                         uint8_t clear, uint8_t set)
{
  uint8_t regval;
  int ret;

  ret = sc7u22_read(dev, regaddr, &regval, 1);
  if (ret >= 0)
    {
      ret = sc7u22_write(dev, regaddr, (regval & ~clear) | set);
    }

  return ret;
}

/****************************************************************************
 * Name: sc7u22_reset
 *
 * Description:
 *   Reset the chip and wait until it answers again.  The reset is two
 *   writes of the key to the same register; the datasheet gives no time
 *   for it.
 *
 ****************************************************************************/

static int sc7u22_reset(FAR struct sc7u22_dev_s *dev)
{
  uint8_t whoami = 0;
  int i;

  sc7u22_write(dev, SC7U22_SOFT_RST, SOFT_RST_KEY);
  sc7u22_write(dev, SC7U22_SOFT_RST, SOFT_RST_KEY);

  for (i = 0; i < 10; i++)
    {
      nxsched_usleep(CONF_SETTLE);
      sc7u22_read(dev, SC7U22_WHO_AM_I, &whoami, 1);
      if (whoami == SC7U22_WHO_AM_I_VAL)
        {
          return OK;
        }
    }

  return -EIO;
}

/****************************************************************************
 * Name: sc7u22_conf
 *
 * Description:
 *   The value ACC_CONF or GYR_CONF needs for the data rate of a channel.
 *
 ****************************************************************************/

static uint8_t sc7u22_conf(FAR const struct sc7u22_sens_s *sens)
{
  return (sens->odr >= sens->fast_odr ? CONF_NO_AVG : CONF_BASE) | sens->odr;
}

/****************************************************************************
 * Name: sc7u22_get_be
 *
 * Description:
 *   Assemble a big-endian sample of the chip.
 *
 ****************************************************************************/

static int16_t sc7u22_get_be(FAR const uint8_t *buf)
{
  return (int16_t)((buf[0] << 8) | buf[1]);
}

/****************************************************************************
 * Name: sc7u22_worker
 *
 * Description:
 *   Take what the chip has declared ready, and push it to the topics that
 *   are enabled.  Re-enables the interrupt the ISR disabled once the data
 *   is out of the chip -- see the comment on sc7u22_interrupt() for why
 *   the order matters.
 *
 *   Only the registers of a channel whose data is ready are read, right
 *   behind the status: the chip has no synchronisation between its
 *   channels, and stops converting when a ready sample is not taken at
 *   once, or when the others are read in the meantime.  A second pass
 *   takes the other channel if it became ready meanwhile, sooner than the
 *   interrupt would bring the worker back.
 *
 ****************************************************************************/

static void sc7u22_worker(FAR void *arg)
{
  FAR struct sc7u22_dev_s *dev = arg;
  struct sensor_accel accel;
  struct sensor_gyro gyro;
  sensor_data_t temp;
  uint8_t buf[6];
  uint8_t got = 0;
  int pass;

  for (pass = 0; pass < 2; pass++)
    {
      uint8_t stat;

      sc7u22_read(dev, SC7U22_DATA_STAT, &stat, 1);
      if ((stat & DATA_STAT_DRDY) == 0)
        {
          break;
        }

      if ((stat & DATA_STAT_DRDY_ACC) != 0)
        {
          sc7u22_read(dev, SC7U22_ACC_XH, buf, sizeof(buf));
          accel.x = sensor_data_muli(ACC_SENS[dev->accel.range],
                                     sc7u22_get_be(buf));
          accel.y = sensor_data_muli(ACC_SENS[dev->accel.range],
                                     sc7u22_get_be(buf + 2));
          accel.z = sensor_data_muli(ACC_SENS[dev->accel.range],
                                     sc7u22_get_be(buf + 4));
          got |= DATA_STAT_DRDY_ACC;
        }

      if ((stat & DATA_STAT_DRDY_GYR) != 0)
        {
          sc7u22_read(dev, SC7U22_ACC_XH + 6, buf, sizeof(buf));
          gyro.x = sensor_data_muli(GYR_SENS[dev->gyro.range],
                                    sc7u22_get_be(buf));
          gyro.y = sensor_data_muli(GYR_SENS[dev->gyro.range],
                                    sc7u22_get_be(buf + 2));
          gyro.z = sensor_data_muli(GYR_SENS[dev->gyro.range],
                                    sc7u22_get_be(buf + 4));
          got |= DATA_STAT_DRDY_GYR;
        }

      if ((stat & DATA_STAT_DRDY_TMP) != 0)
        {
          int16_t traw;

          /* The temperature register stands apart from the data
           * registers, as does the FIFO register between them that must
           * not be read.
           */

          sc7u22_read(dev, SC7U22_TEMP_H, buf, 2);
          traw = sc7u22_get_be(buf);

          /* What the sensor holds when it has not converted */

          if (traw != INT16_MIN)
            {
              dev->temperature = sensor_data_itof(traw / 512 + 23);
            }
        }
    }

  temp = dev->temperature;

  if ((got & DATA_STAT_DRDY_ACC) != 0 && dev->accel.enabled)
    {
      accel.timestamp = dev->timestamp;
      accel.temperature = temp;
      accel.status = 0;
      dev->accel.lower.push_event(dev->accel.lower.priv, &accel,
                                  sizeof(accel));
    }

  if ((got & DATA_STAT_DRDY_GYR) != 0 && dev->gyro.enabled)
    {
      gyro.timestamp = dev->timestamp;
      gyro.temperature = temp;
      gyro.status = 0;
      dev->gyro.lower.push_event(dev->gyro.lower.priv, &gyro,
                                 sizeof(gyro));
    }

  up_enable_irq(dev->irq);
}

/****************************************************************************
 * Name: sc7u22_interrupt
 *
 * Description:
 *   ISR for the data ready line.  Timestamps here, where the data really
 *   became ready -- the SPI read cannot run in interrupt context, so it is
 *   deferred to sc7u22_worker() on HPWORK.
 *
 *   The interrupt is disabled here and only re-enabled once the worker
 *   has taken the data out of the chip: the chip stops converting when a
 *   ready sample is not read in time, and the edge that arrives while the
 *   interrupt is disabled is kept pending and served right after.
 *
 ****************************************************************************/

static int sc7u22_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct sc7u22_dev_s *dev = (FAR struct sc7u22_dev_s *)arg;
  int ret;

  UNUSED(context);

  dev->timestamp = sensor_get_timestamp();
  dev->irq = irq;
  up_disable_irq(irq);

  ret = work_queue(HPWORK, &dev->work, sc7u22_worker, dev, 0);
  if (ret < 0)
    {
      up_enable_irq(irq);
    }

  return ret;
}

/****************************************************************************
 * Name: sc7u22_power
 *
 * Description:
 *   The value PWR_CTRL needs for the channels that are enabled.
 *
 ****************************************************************************/

static uint8_t sc7u22_power(FAR const struct sc7u22_dev_s *dev)
{
  return (dev->accel.enabled ? dev->accel.en : 0) |
         (dev->gyro.enabled ? dev->gyro.en : 0);
}

/****************************************************************************
 * Name: sc7u22_start
 *
 * Description:
 *   Take a channel off and on with the range and the data rate of its
 *   device structure.  on is the value PWR_CTRL has afterwards.
 *
 *   The rate goes in while the channel is off, as the datasheet asks for
 *   configuration changes: the chip then converts at that rate as soon as
 *   it is powered.  A rate written after the start-up time, the order of
 *   the datasheet, left the channel silent in 58 of 64 starts on the
 *   bench, and a rate written to a running channel is not taken: the
 *   register reads the new value back, but the channel keeps its old rate.
 *
 *   The worker keeps taking the data of the chip meanwhile, so a channel
 *   that is running is not left with a sample it is not read.
 *
 ****************************************************************************/

static int sc7u22_start(FAR struct sc7u22_dev_s *dev,
                        FAR struct sc7u22_sens_s *sens, uint8_t on)
{
  uint8_t conf = sc7u22_conf(sens);
  uint8_t regval = 0;
  int ret;

  ret = sc7u22_write(dev, SC7U22_PWR_CTRL, on & ~sens->en);
  if (ret == OK)
    {
      ret = sc7u22_write(dev, sens->conf_reg, conf);
    }

  if (ret == OK)
    {
      ret = sc7u22_write(dev, SC7U22_PWR_CTRL, on);
    }

  if (ret == OK)
    {
      nxsched_usleep(sens->startup);
      ret = sc7u22_write(dev, sens->range_reg, sens->range);
    }

  if (ret == OK)
    {
      /* The datasheet lets a written register settle before it is read.
       * The chip falls back to its default data rate when it cannot run
       * the one written.
       */

      nxsched_usleep(CONF_SETTLE);
      ret = sc7u22_read(dev, sens->conf_reg, &regval, 1);
      if (ret == OK && regval != conf)
        {
          snerr("ERROR: SC7U22 rejected 0x%02x for 0x%02x: 0x%02x\n",
                conf, sens->conf_reg, regval);
          ret = -EINVAL;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: sc7u22_activate
 *
 * Description:
 *   Enable or disable one channel of the chip.  The configuration of the
 *   chip is serialized between the two channels by dev->lock, which is
 *   also where the channels that convert afterwards are determined: the
 *   other channel may have been started while this call waited for the
 *   lock.  The worker does not take the lock, so it keeps taking the data
 *   of a channel that is running while the other one starts up.
 *
 ****************************************************************************/

static int sc7u22_activate(FAR struct sensor_lowerhalf_s *lower,
                           FAR struct file *filep, bool enable)
{
  FAR struct sc7u22_sens_s *sens =
    container_of(lower, FAR struct sc7u22_sens_s, lower);
  FAR struct sc7u22_dev_s *dev = sens->dev;
  uint8_t on;
  int ret;

  ret = nxmutex_lock(&dev->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* The channels of the chip that convert afterwards */

  on = (sc7u22_power(dev) & ~sens->en) | (enable ? sens->en : 0);

  if (enable == sens->enabled)
    {
      goto out;
    }

  if (enable)
    {
      /* Every data ready signal goes to the interrupt, so that each
       * sample is read as soon as it exists.
       */

      ret = sc7u22_modify(dev, SC7U22_INT1_OUT_SEL1, INT1_DRDY, INT1_DRDY);
      if (ret == OK)
        {
          ret = sc7u22_start(dev, sens, on);
        }
    }
  else
    {
      ret = sc7u22_write(dev, SC7U22_PWR_CTRL, on);
      if (ret == OK && on == 0)
        {
          ret = sc7u22_modify(dev, SC7U22_INT1_OUT_SEL1, INT1_DRDY, 0);
          if (ret == OK)
            {
              /* A cancelled worker no longer re-enables the interrupt the
               * ISR disabled.
               */

              work_cancel(HPWORK, &dev->work);
              if (dev->irq >= 0)
                {
                  up_enable_irq(dev->irq);
                }
            }
        }
    }

  if (ret == OK)
    {
      sens->enabled = enable;
    }

out:
  nxmutex_unlock(&dev->lock);
  return ret;
}

/****************************************************************************
 * Name: sc7u22_set_interval
 *
 * Description:
 *   Set the output data rate of one channel to the slowest rate of the
 *   chip that is at least as fast as asked for, and report that back.
 *
 *   A running channel is started again with the new rate, see
 *   sc7u22_start().
 *
 ****************************************************************************/

static int sc7u22_set_interval(FAR struct sensor_lowerhalf_s *lower,
                               FAR struct file *filep,
                               FAR uint32_t *period_us)
{
  FAR struct sc7u22_sens_s *sens =
    container_of(lower, FAR struct sc7u22_sens_s, lower);
  FAR struct sc7u22_dev_s *dev = sens->dev;
  uint8_t odr;
  int ret;

  for (odr = 0; odr < sens->nperiods - 1; odr++)
    {
      if (sens->periods[odr] != 0 && sens->periods[odr] <= *period_us)
        {
          break;
        }
    }

  *period_us = sens->periods[odr];

  ret = nxmutex_lock(&dev->lock);
  if (ret >= 0)
    {
      /* The rate goes to the chip when the channel starts, or by starting
       * the channel again when it is already running.
       */

      if (sens->enabled && odr != sens->odr)
        {
          sens->odr = odr;
          ret = sc7u22_start(dev, sens, sc7u22_power(dev));
        }

      sens->odr = odr;
      nxmutex_unlock(&dev->lock);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sc7u22_register
 *
 * Description:
 *   Register the SC7U22 as uORB accelerometer and gyroscope topics.
 *
 ****************************************************************************/

int sc7u22_register(FAR struct spi_dev_s *spi, uint8_t devno,
                    FAR const struct sc7u22_config_s *config)
{
  FAR struct sc7u22_dev_s *dev;
  int ret;

  DEBUGASSERT(spi != NULL && config != NULL && config->attach != NULL);

  dev = kmm_zalloc(sizeof(struct sc7u22_dev_s));
  if (dev == NULL)
    {
      snerr("ERROR: Failed to allocate instance of SC7U22 driver\n");
      return -ENOMEM;
    }

  dev->spi = spi;
  dev->irq = -1;

  dev->accel.dev      = dev;
  dev->accel.lower.type = SENSOR_TYPE_ACCELEROMETER;
  dev->accel.lower.ops = &g_sensor_ops;
  dev->accel.lower.nbuffer = CONFIG_SENSORS_SC7U22_ACCEL_ORB_BUFSIZE;
  dev->accel.periods   = ACC_ODR_PERIOD;
  dev->accel.nperiods  = nitems(ACC_ODR_PERIOD);
  dev->accel.odr       = ODR_DEFAULT;
  dev->accel.conf_reg  = SC7U22_ACC_CONF;
  dev->accel.range_reg = SC7U22_ACC_RANGE;
  dev->accel.range     = CONFIG_SC7U22_ACCEL_RANGE;
  dev->accel.fast_odr  = UINT8_MAX;
  dev->accel.en        = PWR_ACC_EN;
  dev->accel.startup   = ACC_STARTUP;

  dev->gyro.dev      = dev;
  dev->gyro.lower.type = SENSOR_TYPE_GYROSCOPE;
  dev->gyro.lower.ops = &g_sensor_ops;
  dev->gyro.lower.nbuffer = CONFIG_SENSORS_SC7U22_GYRO_ORB_BUFSIZE;
  dev->gyro.periods   = GYR_ODR_PERIOD;
  dev->gyro.nperiods  = nitems(GYR_ODR_PERIOD);
  dev->gyro.odr       = ODR_DEFAULT;
  dev->gyro.conf_reg  = SC7U22_GYR_CONF;
  dev->gyro.range_reg = SC7U22_GYR_RANGE;
  dev->gyro.range     = CONFIG_SC7U22_GYRO_RANGE;
  dev->gyro.fast_odr  = GYR_ODR_NO_AVG;
  dev->gyro.en        = PWR_GYR_EN;
  dev->gyro.startup   = GYR_STARTUP;

  nxmutex_init(&dev->lock);

  /* The chip keeps its registers across a reset of the MCU, so start from
   * the defaults.
   */

  ret = sc7u22_reset(dev);
  if (ret < 0)
    {
      snerr("ERROR: SC7U22 does not answer after the reset\n");
      goto err;
    }

  ret = config->attach(sc7u22_interrupt, dev);
  if (ret < 0)
    {
      goto err;
    }

  ret = sensor_register(&dev->accel.lower, devno);
  if (ret < 0)
    {
      goto err;
    }

  ret = sensor_register(&dev->gyro.lower, devno);
  if (ret < 0)
    {
      sensor_unregister(&dev->accel.lower, devno);
      goto err;
    }

  return OK;

err:
  nxmutex_destroy(&dev->lock);
  kmm_free(dev);
  return ret;
}
