/****************************************************************************
 * drivers/sensors/qmi8658b_uorb.c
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
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/nuttx.h>
#include <nuttx/sched.h>
#include <nuttx/sensors/qmi8658b.h>
#include <nuttx/sensors/sensor.h>
#include <nuttx/spi/spi.h>
#include <nuttx/wqueue.h>

/* Only float data type supported now */

#ifdef CONFIG_SENSORS_USE_B16
#  error fixed-point data type not supported yet
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define QMI8658B_WHOAMI_VAL     0x05

/* Registers */

#define QMI8658B_WHO_AM_I       0x00
#define QMI8658B_CTRL1          0x02
#define QMI8658B_CTRL2          0x03
#define QMI8658B_CTRL3          0x04
#define QMI8658B_CTRL7          0x08
#define QMI8658B_CTRL8          0x09
#define QMI8658B_CTRL9          0x0a
#define QMI8658B_CAL1_L         0x0b
#define QMI8658B_STATUSINT      0x2d
#define QMI8658B_TEMP_L         0x33  /* Through GZ_H, without a gap */
#define QMI8658B_AZ_H           0x3a
#define QMI8658B_GZ_H           0x40
#define QMI8658B_RESET          0x60

/* CTRL1: the registers are read in bursts, and the data ready line is driven
 * push-pull.  The endianness bit keeps its reset value, under which the chip
 * sends the low byte of a sample first.
 */

#define CTRL1_VALUE             ((1 << 6) | (1 << 5) | (1 << 4))

/* CTRL2 and CTRL3: the full scale is above the output data rate */

#define CTRL_FS_SHIFT           4

/* CTRL7: the SyncSample mode locks each sample until it is read */

#define CTRL7_SYNC              (1 << 7)
#define CTRL7_GYR_EN            (1 << 1)
#define CTRL7_ACC_EN            (1 << 0)

/* CTRL8: a command of the chip reports its end in STATUSINT, the other
 * interrupt line of the chip stays unused.
 */

#define CTRL8_CMD_STATUS        (1 << 7)

/* CTRL9 protocol */

#define CTRL9_ACK               0x00
#define CTRL9_AHB_CLOCK_GATING  0x12

/* STATUSINT */

#define STATUSINT_CMDDONE       (1 << 7)
#define STATUSINT_LOCKED        (1 << 1)
#define STATUSINT_AVAIL         (1 << 0)

#define RESET_KEY               0xb0
#define READ_FLAG               0x80

/* Output data rate the topics start with, 100 Hz */

#define PERIOD_DEFAULT          10000

/* How long the chip is left alone after its reset, which takes it up to
 * 15 ms, and how often the end of a command is looked for, 100 us apart.
 */

#define RESET_DELAY             (20 * 1000)
#define CMD_POLLS               300

/* How often the status is read until the chip shows and locks a sample:
 * up to 65 us were measured for the first, the datasheet gives up to
 * 48 us for the second at the rates the driver uses, and a read takes a
 * few microseconds.
 */

#define STATUS_POLLS            60

/* How long the sensors of the chip take to give measurements after they
 * were started: their turn-on time of the datasheet, to which the chip
 * needs three more samples.  Samples at full scale were measured within
 * the first 30 ms with both sensors and at the fastest rates of the
 * gyroscope.
 */

#define GYRO_TURN_ON            (150 * 1000)
#define ACCEL_TURN_ON           (3 * 1000)
#define SETTLE_SAMPLES          3

/* How long the gyroscope at least runs once it was started, before it is
 * stopped again.  Measured on the bench: stopped within 19 ms of its
 * start, the chip takes the next start of both sensors as if it came from
 * the gyroscope alone, without the way through the off state, and from
 * then on gives no samples with the accelerometer enabled alone, until its
 * gyroscope ran again or the chip was reset.  The accelerometer does not
 * do that.  A rate change and the state queries before a subscription stop
 * the chip that early.  The tick is added so that the wait is never too
 * short.
 */

#define GYRO_MIN_ON_TICKS       (USEC2TICK(100 * 1000) + 3)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One output data rate of the chip: its period, and the value of the ODR
 * field of CTRL2 and CTRL3 that selects it.
 */

struct qmi8658b_rate_s
{
  uint32_t period;                /* Microseconds */
  uint8_t odr;                    /* ODR field of CTRL2 or CTRL3 */
};

/* Represents a lower half sensor driver of the QMI8658B, one of the two
 * sensors of the chip.
 */

struct qmi8658b_sens_s
{
  struct sensor_lowerhalf_s lower;  /* Lower-half sensor driver */
  FAR struct qmi8658b_dev_s *dev;   /* Reference to parent device */
  uint32_t period;                  /* Output data rate asked for,
                                      * microseconds */
  uint8_t en;                       /* Bit of CTRL7 that enables the sensor */
  bool enabled;                     /* If the samples of this sensor are
                                      * published */
};

/* Represents the QMI8658B device */

struct qmi8658b_dev_s
{
  struct qmi8658b_sens_s gyro;      /* Gyroscope lower half */
  struct qmi8658b_sens_s accel;     /* Accelerometer lower half */
  FAR struct spi_dev_s *spi;        /* SPI interface */
  mutex_t lock;                     /* Serializes the configuration and the
                                      * reads of the chip */
  struct work_s work;               /* Shared interrupt work queue
                                      * structure -- one burst read serves
                                      * both sensors */
  int irq;                          /* IRQ number of the data ready line,
                                      * saved by the ISR so the worker can
                                      * re-enable it, negative until then */
  uint64_t timestamp;               /* When the data became ready, taken in
                                      * the ISR */
  clock_t offtick;                  /* System tick from which the sensors can
                                      * be enabled again */
  clock_t ontick;                   /* System tick at which the gyroscope was
                                      * started, see GYRO_MIN_ON_TICKS */
  clock_t validtick;                /* System tick from which the samples of
                                      * the chip are measurements */
  uint32_t period;                  /* Period of the output data rate the
                                      * chip runs at, microseconds */
  uint8_t on;                       /* Bits of CTRL7 the sensors of the chip
                                      * are enabled with, zero while they are
                                      * off: also a sensor the chip keeps
                                      * though its samples are not published,
                                      * see qmi8658b_activate() */
  uint8_t odr;                      /* Output data rate the chip runs at, the
                                      * ODR field of CTRL2 and CTRL3 */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The output data rates of the chip, sorted by descending period */

static const struct qmi8658b_rate_s g_sync_rates[] =
{
  {35683, 8},   /* 28.025 Hz */
  {17841, 7},   /* 56.05 Hz */
  { 8921, 6},   /* 112.1 Hz */
  { 4460, 5},   /* 224.2 Hz */
  { 2230, 4},   /* 448.4 Hz */
  { 1115, 3},   /* 896.8 Hz */
  {  558, 2},   /* 1793.6 Hz */
  {  279, 1},   /* 3587.2 Hz */
  {  139, 0},   /* 7174.4 Hz */
};

/* The same while the accelerometer is enabled alone */

static const struct qmi8658b_rate_s g_accel_rates[] =
{
  {32000, 8},   /* 31.25 Hz */
  {16000, 7},   /* 62.5 Hz */
  { 8000, 6},   /* 125 Hz */
  { 4000, 5},   /* 250 Hz */
  { 2000, 4},   /* 500 Hz */
  { 1000, 3},   /* 1000 Hz */
};

/* Sensitivity per full scale range, in the order of the FS field */

static const sensor_data_t ACC_SENS[] =
{
  sensor_data_ftof(9.80665f / 16384.0f),   /* +-2g */
  sensor_data_ftof(9.80665f / 8192.0f),    /* +-4g */
  sensor_data_ftof(9.80665f / 4096.0f),    /* +-8g */
  sensor_data_ftof(9.80665f / 2048.0f),    /* +-16g */
};

static const sensor_data_t GYR_SENS[] =
{
  sensor_data_ftof(0.017453293f / 2048.0f),  /* +-16dps */
  sensor_data_ftof(0.017453293f / 1024.0f),  /* +-32dps */
  sensor_data_ftof(0.017453293f / 512.0f),   /* +-64dps */
  sensor_data_ftof(0.017453293f / 256.0f),   /* +-128dps */
  sensor_data_ftof(0.017453293f / 128.0f),   /* +-256dps */
  sensor_data_ftof(0.017453293f / 64.0f),    /* +-512dps */
  sensor_data_ftof(0.017453293f / 32.0f),    /* +-1024dps */
  sensor_data_ftof(0.017453293f / 16.0f),    /* +-2048dps */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int qmi8658b_read(FAR struct qmi8658b_dev_s *priv, uint8_t regaddr,
                         FAR uint8_t *buffer, size_t buflen);
static int qmi8658b_write(FAR struct qmi8658b_dev_s *priv, uint8_t regaddr,
                          uint8_t regval);
static int qmi8658b_command(FAR struct qmi8658b_dev_s *priv, uint8_t cmd);
static int qmi8658b_reset(FAR struct qmi8658b_dev_s *priv);
static FAR const struct qmi8658b_rate_s *
qmi8658b_pick(FAR const struct qmi8658b_rate_s *rates, unsigned int n,
              uint32_t period_us);
static FAR const struct qmi8658b_rate_s *
qmi8658b_rate(FAR struct qmi8658b_dev_s *priv, uint8_t on, bool accel,
              bool gyro);
static int qmi8658b_apply(FAR struct qmi8658b_dev_s *priv, uint8_t on,
                          FAR const struct qmi8658b_rate_s *rate);
static int qmi8658b_stop(FAR struct qmi8658b_dev_s *priv);
static void qmi8658b_notify(FAR struct qmi8658b_dev_s *priv,
                            FAR const struct qmi8658b_sens_s *asker);
static int16_t qmi8658b_get_le(FAR const uint8_t *buf);
static void qmi8658b_worker(FAR void *arg);
static int qmi8658b_interrupt(int irq, FAR void *context, FAR void *arg);
static int qmi8658b_activate(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep, bool enable);
static int qmi8658b_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                 FAR struct file *filep,
                                 FAR uint32_t *period_us);

static const struct sensor_ops_s g_sensor_ops =
{
  .activate     = qmi8658b_activate,
  .set_interval = qmi8658b_set_interval,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: qmi8658b_bus
 *
 * Description:
 *   Bring the bus into the state the chip takes, for every transfer: the
 *   bus is shared, and whoever used it last, the spi tool for one, leaves
 *   its settings behind.  At the 586 kHz that a request of 1 MHz gives,
 *   the chip answered reads but took none of the writes.
 *
 ****************************************************************************/

static void qmi8658b_bus(FAR struct qmi8658b_dev_s *priv)
{
  /* The chip takes SPI mode 0 and mode 3 */

  SPI_SETMODE(priv->spi, SPIDEV_MODE0);
  SPI_SETBITS(priv->spi, 8);
  SPI_SETFREQUENCY(priv->spi, CONFIG_QMI8658B_SPI_FREQUENCY);
}

/****************************************************************************
 * Name: qmi8658b_read
 *
 * Description:
 *   Read registers starting at regaddr, in one transaction.
 *
 ****************************************************************************/

static int qmi8658b_read(FAR struct qmi8658b_dev_s *priv, uint8_t regaddr,
                         FAR uint8_t *buffer, size_t buflen)
{
  uint8_t cmd = READ_FLAG | regaddr;

  SPI_LOCK(priv->spi, true);
  qmi8658b_bus(priv);
  SPI_SELECT(priv->spi, 0, true);
  SPI_SNDBLOCK(priv->spi, &cmd, 1);
  SPI_RECVBLOCK(priv->spi, buffer, buflen);
  SPI_SELECT(priv->spi, 0, false);
  SPI_LOCK(priv->spi, false);
  return OK;
}

/****************************************************************************
 * Name: qmi8658b_write
 *
 * Description:
 *   Write one register.
 *
 ****************************************************************************/

static int qmi8658b_write(FAR struct qmi8658b_dev_s *priv, uint8_t regaddr,
                          uint8_t regval)
{
  uint8_t buf[2];

  buf[0] = regaddr;
  buf[1] = regval;

  SPI_LOCK(priv->spi, true);
  qmi8658b_bus(priv);
  SPI_SELECT(priv->spi, 0, true);
  SPI_SNDBLOCK(priv->spi, buf, sizeof(buf));
  SPI_SELECT(priv->spi, 0, false);
  SPI_LOCK(priv->spi, false);
  return OK;
}

/****************************************************************************
 * Name: qmi8658b_command
 *
 * Description:
 *   Run a command of the CTRL9 protocol of the chip.
 *
 ****************************************************************************/

static int qmi8658b_command(FAR struct qmi8658b_dev_s *priv, uint8_t cmd)
{
  uint8_t status = 0;
  int i;
  int ret;

  /* The chip sets STATUSINT.CmdDone once it has run the command, and waits
   * for that to be acknowledged.
   */

  ret = qmi8658b_write(priv, QMI8658B_CTRL9, cmd);
  for (i = 0; ret == OK && i < CMD_POLLS &&
              (status & STATUSINT_CMDDONE) == 0; i++)
    {
      up_udelay(100);
      ret = qmi8658b_read(priv, QMI8658B_STATUSINT, &status, 1);
    }

  if (ret == OK && (status & STATUSINT_CMDDONE) == 0)
    {
      ret = -ETIMEDOUT;
    }

  if (ret == OK)
    {
      ret = qmi8658b_write(priv, QMI8658B_CTRL9, CTRL9_ACK);
    }

  return ret;
}

/****************************************************************************
 * Name: qmi8658b_reset
 *
 * Description:
 *   Reset the chip and wait until it answers again.
 *
 ****************************************************************************/

static int qmi8658b_reset(FAR struct qmi8658b_dev_s *priv)
{
  uint8_t whoami = 0;
  int i;

  /* The chip takes up to 15 ms, and is not to be written to before that */

  qmi8658b_write(priv, QMI8658B_RESET, RESET_KEY);
  nxsched_usleep(RESET_DELAY);

  for (i = 0; i < 10; i++)
    {
      qmi8658b_read(priv, QMI8658B_WHO_AM_I, &whoami, 1);
      if (whoami == QMI8658B_WHOAMI_VAL)
        {
          return OK;
        }

      nxsched_usleep(2000);
    }

  return -EIO;
}

/****************************************************************************
 * Name: qmi8658b_pick
 *
 * Description:
 *   The slowest rate of a table whose period is not longer than asked for,
 *   the fastest rate when there is none.
 *
 ****************************************************************************/

static FAR const struct qmi8658b_rate_s *
qmi8658b_pick(FAR const struct qmi8658b_rate_s *rates, unsigned int n,
              uint32_t period_us)
{
  unsigned int i;

  for (i = 0; i < n - 1; i++)
    {
      if (rates[i].period <= period_us)
        {
          break;
        }
    }

  return &rates[i];
}

/****************************************************************************
 * Name: qmi8658b_rate
 *
 * Description:
 *   The output data rate the chip runs at with the sensors in on enabled
 *   on it, at the fastest rate the ones to publish ask for.  With its
 *   gyroscope off, the chip converts at the rates of the accelerometer
 *   alone, otherwise both of its sensors convert at the rates they share,
 *   which are those of the gyroscope.
 *
 ****************************************************************************/

static FAR const struct qmi8658b_rate_s *
qmi8658b_rate(FAR struct qmi8658b_dev_s *priv, uint8_t on, bool accel,
              bool gyro)
{
  uint32_t period = UINT32_MAX;

  if (accel)
    {
      period = MIN(period, priv->accel.period);
    }

  if (gyro)
    {
      period = MIN(period, priv->gyro.period);
    }

  if ((on & CTRL7_GYR_EN) == 0)
    {
      return qmi8658b_pick(g_accel_rates, nitems(g_accel_rates), period);
    }

  return qmi8658b_pick(g_sync_rates, nitems(g_sync_rates), period);
}

/****************************************************************************
 * Name: qmi8658b_apply
 *
 * Description:
 *   Have the chip convert with the sensors in on, at the rate rate.
 *
 *   The sensors are always started from off, also to change their rate
 *   while they run: the datasheet has a sequence for that which leaves
 *   them running, done there while the samples were read through the
 *   locking of the chip, it left the accelerometer silent once it was
 *   enabled alone, until the chip was reset, in every try on the bench,
 *   while starting the sensors from off never failed.  A gyroscope that
 *   is started again soon after it was stopped does not have to wake up
 *   from cold: it gave samples a few milliseconds after such a start.
 *
 *   The samples of the chip are not measurements until its sensors have
 *   run for their turn-on time and three more samples, those are left
 *   out.
 *
 ****************************************************************************/

static int qmi8658b_apply(FAR struct qmi8658b_dev_s *priv, uint8_t on,
                          FAR const struct qmi8658b_rate_s *rate)
{
  uint8_t ctrl2 = (CONFIG_QMI8658B_ACCEL_RANGE << CTRL_FS_SHIFT) | rate->odr;
  uint8_t ctrl3 = (CONFIG_QMI8658B_GYRO_RANGE << CTRL_FS_SHIFT) | rate->odr;
  clock_t ticks;
  int ret = OK;

  if (priv->on != 0)
    {
      ret = qmi8658b_stop(priv);
    }

  if (ret == OK)
    {
      /* The sensors take up to two periods of their last rate to turn off */

      if (priv->offtick > clock_systime_ticks())
        {
          ticks = priv->offtick - clock_systime_ticks();
          nxsched_usleep((useconds_t)ticks * USEC_PER_TICK);
        }

      ret = qmi8658b_write(priv, QMI8658B_CTRL2, ctrl2);
      if (ret == OK)
        {
          ret = qmi8658b_write(priv, QMI8658B_CTRL3, ctrl3);
        }

      if (ret == OK)
        {
          ret = qmi8658b_write(priv, QMI8658B_CTRL7, CTRL7_SYNC | on);
        }
    }

  if (ret == OK)
    {
      if ((on & CTRL7_GYR_EN) != 0)
        {
          priv->ontick = clock_systime_ticks();
        }

      priv->on     = on;
      priv->odr    = rate->odr;
      priv->period = rate->period;

      /* The tick is added so that the wait is never too short */

      priv->validtick = clock_systime_ticks() + 1 +
                        USEC2TICK(((on & CTRL7_GYR_EN) != 0 ? GYRO_TURN_ON :
                                   ACCEL_TURN_ON) +
                                  SETTLE_SAMPLES * rate->period);
    }

  return ret;
}

/****************************************************************************
 * Name: qmi8658b_stop
 *
 * Description:
 *   Switch the sensors of the chip off.
 *
 ****************************************************************************/

static int qmi8658b_stop(FAR struct qmi8658b_dev_s *priv)
{
  uint8_t last;
  uint8_t reg;
  clock_t ticks;
  int ret = OK;

  if (priv->on != 0)
    {
      /* The gyroscope runs for GYRO_MIN_ON_TICKS before it is stopped */

      if ((priv->on & CTRL7_GYR_EN) != 0)
        {
          ticks = priv->ontick + GYRO_MIN_ON_TICKS - clock_systime_ticks();
          if (ticks > 0)
            {
              nxsched_usleep((useconds_t)ticks * USEC_PER_TICK);
            }
        }

      ret = qmi8658b_write(priv, QMI8658B_CTRL7, CTRL7_SYNC);
      if (ret == OK)
        {
          /* A sample the worker did not take is read out, and the sensors
           * take up to two periods of their rate to turn off.  The tick
           * is added so that a sleep for the rest of it is never too
           * short: the scheduler sleeps whole ticks.
           */

          reg = (priv->on & CTRL7_GYR_EN) != 0 ? QMI8658B_GZ_H :
                QMI8658B_AZ_H;
          qmi8658b_read(priv, reg, &last, 1);
          priv->offtick = clock_systime_ticks() +
                          USEC2TICK(2 * priv->period) + 1;
          priv->on = 0;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: qmi8658b_get_le
 *
 * Description:
 *   Assemble a sample of the chip, whose low byte comes first.
 *
 ****************************************************************************/

static int16_t qmi8658b_get_le(FAR const uint8_t *buf)
{
  return (int16_t)(buf[0] | (buf[1] << 8));
}

/****************************************************************************
 * Name: qmi8658b_worker
 *
 * Description:
 *   Take the sample the chip has announced, and push it to the topics
 *   that are enabled.  Re-enables the interrupt the ISR disabled once the
 *   data is out of the chip.
 *
 *   The chip runs in its SyncSample mode: reading the status of a new
 *   sample locks that sample in the data registers until the last register
 *   of the enabled sensors is read, so the sample cannot be torn by the
 *   next one, however late the worker comes -- a sample that arrives while
 *   the previous one is locked is dropped instead.
 *
 *   The chip raises the line before it shows the sample in its status,
 *   10 to 65 us were measured on the bench, and locks it a few
 *   microseconds after the status was read.  The status is therefore read
 *   until both are done, as the datasheet has it: a worker that gave up on
 *   a status without the sample lost every second sample at the slower
 *   rates.
 *
 ****************************************************************************/

static void qmi8658b_worker(FAR void *arg)
{
  FAR struct qmi8658b_dev_s *priv = arg;
  struct sensor_accel accel;
  struct sensor_gyro gyro;
  sensor_data_t temp;
  uint8_t buf[14];
  uint8_t status = 0;
  bool gyro_on;
  bool got = false;
  int len;
  int i;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return;
    }

  if (priv->on == 0)
    {
      nxmutex_unlock(&priv->lock);
      up_enable_irq(priv->irq);
      return;
    }

  gyro_on = (priv->on & CTRL7_GYR_EN) != 0;
  len = gyro_on ? sizeof(buf) : 8;

  ret = qmi8658b_read(priv, QMI8658B_STATUSINT, &status, 1);
  for (i = 0; ret == OK && i < STATUS_POLLS &&
              (status & (STATUSINT_AVAIL | STATUSINT_LOCKED)) !=
              (STATUSINT_AVAIL | STATUSINT_LOCKED); i++)
    {
      ret = qmi8658b_read(priv, QMI8658B_STATUSINT, &status, 1);
    }

  if (ret == OK && (status & STATUSINT_AVAIL) != 0)
    {
      /* A sample that did not lock is read out as well, so that the chip
       * does not stay locked on it, but is not published.
       */

      ret = qmi8658b_read(priv, QMI8658B_TEMP_L, buf, len);
      got = ret == OK && (status & STATUSINT_LOCKED) != 0;
      if (got && clock_systime_ticks() < priv->validtick)
        {
          /* Not a measurement yet, see qmi8658b_apply() */

          got = false;
        }
    }

  nxmutex_unlock(&priv->lock);

  if (!got)
    {
      up_enable_irq(priv->irq);
      return;
    }

  temp = sensor_data_ftof((float)qmi8658b_get_le(buf) / 256.0f);

  if (priv->accel.enabled)
    {
      accel.x = sensor_data_muli(ACC_SENS[CONFIG_QMI8658B_ACCEL_RANGE],
                                 qmi8658b_get_le(buf + 2));
      accel.y = sensor_data_muli(ACC_SENS[CONFIG_QMI8658B_ACCEL_RANGE],
                                 qmi8658b_get_le(buf + 4));
      accel.z = sensor_data_muli(ACC_SENS[CONFIG_QMI8658B_ACCEL_RANGE],
                                 qmi8658b_get_le(buf + 6));
      accel.temperature = temp;
      accel.timestamp = priv->timestamp;
      accel.status = 0;
      priv->accel.lower.push_event(priv->accel.lower.priv, &accel,
                                   sizeof(accel));
    }

  if (gyro_on && priv->gyro.enabled)
    {
      gyro.x = sensor_data_muli(GYR_SENS[CONFIG_QMI8658B_GYRO_RANGE],
                                qmi8658b_get_le(buf + 8));
      gyro.y = sensor_data_muli(GYR_SENS[CONFIG_QMI8658B_GYRO_RANGE],
                                qmi8658b_get_le(buf + 10));
      gyro.z = sensor_data_muli(GYR_SENS[CONFIG_QMI8658B_GYRO_RANGE],
                                qmi8658b_get_le(buf + 12));
      gyro.temperature = temp;
      gyro.timestamp = priv->timestamp;
      gyro.status = 0;
      priv->gyro.lower.push_event(priv->gyro.lower.priv, &gyro,
                                  sizeof(gyro));
    }

  up_enable_irq(priv->irq);
}

/****************************************************************************
 * Name: qmi8658b_interrupt
 *
 * Description:
 *   ISR for the data ready line.  Timestamps here, where the data really
 *   became ready -- the SPI read cannot run in interrupt context, so it is
 *   deferred to qmi8658b_worker() on HPWORK.
 *
 *   The interrupt is disabled here and only re-enabled once the worker has
 *   taken the data out of the chip: the sample stays locked until then, and
 *   the edge that arrives while the interrupt is disabled is kept pending
 *   and served right after.
 *
 ****************************************************************************/

static int qmi8658b_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct qmi8658b_dev_s *priv = (FAR struct qmi8658b_dev_s *)arg;
  int ret;

  UNUSED(context);

  priv->timestamp = sensor_get_timestamp();
  priv->irq = irq;
  up_disable_irq(irq);

  ret = work_queue(HPWORK, &priv->work, qmi8658b_worker, priv, 0);
  if (ret < 0)
    {
      up_enable_irq(irq);
    }

  return ret;
}

/****************************************************************************
 * Name: qmi8658b_notify
 *
 * Description:
 *   Tell the topic that did not bring the rate of the chip about its
 *   change.  The upper half counts the time of its samples by the period
 *   the driver reported, and leaves out what a slower topic does not need.
 *
 *   The topic whose request changed the rate is left out on purpose: its
 *   upper half takes the period from the set_interval call, and goes over
 *   the request again when it hears from the driver meanwhile, which
 *   loses that period.
 *
 ****************************************************************************/

static void qmi8658b_notify(FAR struct qmi8658b_dev_s *priv,
                            FAR const struct qmi8658b_sens_s *asker)
{
  if (&priv->accel != asker)
    {
      priv->accel.lower.notify_interval(priv->accel.lower.priv,
                                        priv->period);
    }

  if (&priv->gyro != asker)
    {
      priv->gyro.lower.notify_interval(priv->gyro.lower.priv,
                                       priv->period);
    }
}

/****************************************************************************
 * Name: qmi8658b_activate
 *
 * Description:
 *   Start or stop publishing one sensor of the chip.
 *
 *   A sensor is added to a running chip by starting it again, and the
 *   chip keeps its sensors until they are all switched off: taking the
 *   gyroscope away from a running chip while its accelerometer stayed on
 *   made the chip fall silent on the bench.  A sensor that is switched
 *   off therefore just stops being published, without a gap for the
 *   others.  The chip is started again when its rate has to change, see
 *   qmi8658b_rate().
 *
 ****************************************************************************/

static int qmi8658b_activate(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep, bool enable)
{
  FAR struct qmi8658b_sens_s *sens =
    container_of(lower, FAR struct qmi8658b_sens_s, lower);
  FAR struct qmi8658b_dev_s *priv = sens->dev;
  FAR const struct qmi8658b_rate_s *rate;
  uint32_t period = priv->period;
  bool accel;
  bool gyro;
  uint8_t on;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (enable == sens->enabled)
    {
      nxmutex_unlock(&priv->lock);
      return OK;
    }

  /* The sensors to publish afterwards */

  accel = priv->accel.enabled;
  gyro = priv->gyro.enabled;
  if (sens == &priv->accel)
    {
      accel = enable;
    }
  else
    {
      gyro = enable;
    }

  /* The sensors the chip has enabled afterwards: those to publish and
   * those it had, or none.
   */

  on = 0;
  if (accel || gyro)
    {
      on = priv->on | (accel ? CTRL7_ACC_EN : 0) |
           (gyro ? CTRL7_GYR_EN : 0);
    }

  if (on != 0)
    {
      rate = qmi8658b_rate(priv, on, accel, gyro);

      /* Started again for a sensor the chip did not have, or a rate */

      if (rate->odr != priv->odr || (on & ~priv->on) != 0)
        {
          ret = qmi8658b_apply(priv, on, rate);
        }
    }
  else
    {
      ret = qmi8658b_stop(priv);
      if (ret == OK)
        {
          /* A cancelled worker no longer re-enables the interrupt the ISR
           * disabled.
           */

          work_cancel(HPWORK, &priv->work);
          if (priv->irq >= 0)
            {
              up_enable_irq(priv->irq);
            }
        }
    }

  if (ret == OK)
    {
      sens->enabled = enable;
    }

  nxmutex_unlock(&priv->lock);

  if (ret == OK && period != priv->period)
    {
      qmi8658b_notify(priv, sens);
    }

  return ret;
}

/****************************************************************************
 * Name: qmi8658b_set_interval
 *
 * Description:
 *   Take the output data rate the sensor asks for, and report the period
 *   the chip converts at afterwards.
 *
 *   The sensors of the chip convert at the fastest rate any of the
 *   published ones asks for, and the upper half leaves out the samples a
 *   topic does not need, so the period of the chip is what the upper
 *   half has to know.  The sensors are started again for a new rate, see
 *   qmi8658b_apply().
 *
 ****************************************************************************/

static int qmi8658b_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                 FAR struct file *filep,
                                 FAR uint32_t *period_us)
{
  FAR struct qmi8658b_sens_s *sens =
    container_of(lower, FAR struct qmi8658b_sens_s, lower);
  FAR struct qmi8658b_dev_s *priv = sens->dev;
  FAR const struct qmi8658b_rate_s *rate;
  uint32_t period = priv->period;
  uint8_t on;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  sens->period = *period_us;

  if (priv->on == 0)
    {
      /* The rate the sensor runs at alone once it is enabled */

      rate = qmi8658b_rate(priv, sens->en, sens == &priv->accel,
                           sens == &priv->gyro);
    }
  else
    {
      on = priv->on;
      rate = qmi8658b_rate(priv, on, priv->accel.enabled,
                           priv->gyro.enabled);
      if (rate->odr != priv->odr)
        {
          ret = qmi8658b_apply(priv, on, rate);
        }
    }

  *period_us = rate->period;

  nxmutex_unlock(&priv->lock);

  /* The upper half of this topic takes the period from *period_us */

  if (ret == OK && period != priv->period)
    {
      qmi8658b_notify(priv, sens);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: qmi8658b_register
 *
 * Description:
 *   Register the QMI8658B as uORB accelerometer and gyroscope topics.
 *
 ****************************************************************************/

int qmi8658b_register(FAR struct spi_dev_s *spi, uint8_t devno,
                      FAR const struct qmi8658b_config_s *config)
{
  FAR struct qmi8658b_dev_s *priv;
  int ret;

  DEBUGASSERT(spi != NULL && config != NULL && config->attach != NULL);

  priv = kmm_zalloc(sizeof(struct qmi8658b_dev_s));
  if (priv == NULL)
    {
      snerr("ERROR: Failed to allocate instance of QMI8658B driver\n");
      return -ENOMEM;
    }

  priv->spi = spi;
  priv->irq = -1;

  priv->accel.dev      = priv;
  priv->accel.lower.type = SENSOR_TYPE_ACCELEROMETER;
  priv->accel.lower.ops = &g_sensor_ops;
  priv->accel.lower.nbuffer = CONFIG_SENSORS_QMI8658B_ACCEL_ORB_BUFSIZE;
  priv->accel.period    = PERIOD_DEFAULT;
  priv->accel.en        = CTRL7_ACC_EN;

  priv->gyro.dev      = priv;
  priv->gyro.lower.type = SENSOR_TYPE_GYROSCOPE;
  priv->gyro.lower.ops = &g_sensor_ops;
  priv->gyro.lower.nbuffer = CONFIG_SENSORS_QMI8658B_GYRO_ORB_BUFSIZE;
  priv->gyro.period    = PERIOD_DEFAULT;
  priv->gyro.en        = CTRL7_GYR_EN;

  nxmutex_init(&priv->lock);

  /* The chip keeps its registers across a reset of the MCU, so start from
   * the defaults.
   */

  ret = qmi8658b_reset(priv);
  if (ret < 0)
    {
      snerr("ERROR: QMI8658B does not answer after the reset\n");
      goto err;
    }

  ret = qmi8658b_write(priv, QMI8658B_CTRL1, CTRL1_VALUE);
  if (ret == OK)
    {
      ret = qmi8658b_write(priv, QMI8658B_CTRL8, CTRL8_CMD_STATUS);
    }

  /* A locked sample is only safe from being updated while it is read with
   * the internal clock gating of the chip switched off.
   */

  if (ret == OK)
    {
      ret = qmi8658b_write(priv, QMI8658B_CAL1_L, 0x01);
    }

  if (ret == OK)
    {
      ret = qmi8658b_command(priv, CTRL9_AHB_CLOCK_GATING);
    }

  if (ret == OK)
    {
      ret = config->attach(qmi8658b_interrupt, priv);
    }

  if (ret == OK)
    {
      ret = sensor_register(&priv->accel.lower, devno);
    }

  if (ret < 0)
    {
      goto err;
    }

  ret = sensor_register(&priv->gyro.lower, devno);
  if (ret < 0)
    {
      sensor_unregister(&priv->accel.lower, devno);
      goto err;
    }

  return OK;

err:
  nxmutex_destroy(&priv->lock);
  kmm_free(priv);
  return ret;
}
