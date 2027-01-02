/****************************************************************************
 * drivers/sensors/mmc5983ma_uorb.c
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

/* uORB driver for the MEMSIC MMC5983MA 3-axis AMR magnetometer, over SPI.
 *
 * All page numbers refer to the MEMSIC MMC5983MA datasheet, Rev A.
 *
 * The driver is meant for fast, evenly timed sampling, such as following
 * the rotating stray field of a motor.  With an interrupt line the sensor
 * runs in continuous measurement mode at up to 1000 Hz, its maximum.  Each
 * completed measurement raises INT: the handler records the time and wakes
 * a kernel thread, which reads the sample.  The sensor has no FIFO, so a
 * sample not read before the next one completes is lost; the driver counts
 * those from the gaps between timestamps.
 *
 * Without an interrupt line the thread starts single measurements itself,
 * one every two system ticks at most.
 *
 * Things found on the bench, which the datasheet does not tell:
 *
 * - In SPI mode 3, the only one the datasheet describes, the last byte
 *   written to a control register is also written to the register after
 *   it: 0x05 written to Internal Control 0 alone also sets BW = 01 and
 *   X-inhibit in Internal Control 1.  The status register does not do
 *   that, and neither does SPI mode 0.  The driver always writes Internal
 *   Control 0 to 3 in one transfer, so that the extra byte is the 0x00 of
 *   Internal Control 3 and lands on the unused address 0x0d.
 *
 * - INT is only raised again once the host has both cleared Meas_M_Done
 *   and read the output registers.
 *
 * - Writing the control registers while a single measurement is in
 *   progress makes the first measurement after the next start wrong.
 *
 * - The rates of the continuous mode are those of the oscillator of the
 *   sensor, not trimmed: the 1000 Hz setting gave 1237 Hz and the 10 Hz
 *   setting 10.8 Hz on the part tested.  The timestamps tell the real
 *   rate.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <errno.h>
#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>

#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/kthread.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <nuttx/semaphore.h>
#include <nuttx/spi/spi.h>
#include <nuttx/sensors/mmc5983ma.h>
#include <nuttx/sensors/sensor.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SPI: SCK idles high and data is sampled on its rising edge.  The first
 * bit of the first byte is the read flag, the next one is ignored and six
 * address bits follow (page 4).
 */

#define MMC5983MA_SPI_MODE          SPIDEV_MODE3
#define MMC5983MA_SPI_NBITS         8
#define MMC5983MA_SPI_READ          0x80

/* Registers (page 12).  The control registers are write only. */

#define MMC5983MA_XOUT0             0x00  /* Xout0 to XYZout2, 7 bytes */
#define MMC5983MA_TOUT              0x07
#define MMC5983MA_STATUS            0x08
#define MMC5983MA_CTRL0             0x09  /* CTRL0 to CTRL3, 4 bytes */
#define MMC5983MA_PRODUCT_ID        0x2f

#define MMC5983MA_PRODUCT_ID_VALUE  0x30

#define STATUS_MEAS_M_DONE          (1 << 0)
#define STATUS_MEAS_T_DONE          (1 << 1)
#define STATUS_OTP_RD_DONE          (1 << 4)

#define CTRL0_TM_M                  (1 << 0)
#define CTRL0_TM_T                  (1 << 1)
#define CTRL0_INT_MEAS_DONE_EN      (1 << 2)
#define CTRL0_SET                   (1 << 3)

#define CTRL1_SW_RST                (1 << 7)

#define CTRL2_CMM_EN                (1 << 3)

/* Output: 18 bits unsigned, 131072 at null field and 16384 counts/G
 * (page 2).  The topic is in microtesla: 1 G = 100 uT.
 */

#define MMC5983MA_DATA_SIZE         7
#define MMC5983MA_NULL_FIELD        131072
#define MMC5983MA_FULL_SCALE        262143
#define MMC5983MA_COUNTS_PER_GAUSS  16384
#define MMC5983MA_UT_PER_GAUSS      100

/* Delays */

#define MMC5983MA_RESET_US          15000     /* Power-on time is 10 ms */
#define MMC5983MA_SET_US            1000      /* After a SET pulse */
#define MMC5983MA_TEMP_US           1000      /* Between Meas_T_Done polls */
#define MMC5983MA_TEMP_TRIES        10

/* Shortest period when polling, in system ticks: a timed wait cannot be
 * shorter than one tick, and ends on the tick after that.
 */

#define MMC5983MA_POLL_TICKS        2

/* Attempts to read a sample that the next one does not overwrite */

#define MMC5983MA_READ_TRIES        3

/* Device information.  The supply current is proportional to the
 * measurement rate: 450 uA at 7 Hz with BW = 00 (page 2) is 6.4 mA at
 * 100 Hz, the worst case.
 */

#define MMC5983MA_INFO_VERSION      1
#define MMC5983MA_POWER             64        /* 6.4 mA, in 0.1 mA */

/* Minimum time between two warnings */

#define MMC5983MA_WARN_US           1000000

#ifdef CONFIG_SENSORS_USE_B16
#  define MMC5983MA_DATA_UNUSED     ((b16_t)b16MIN)
#else
#  define MMC5983MA_DATA_UNUSED     NAN
#endif

/* The performance counter is at least 32 bits wide, unless the
 * architecture says otherwise.  Differences are taken modulo that width.
 */

#if defined(CONFIG_ARCH_PERF_COUNT_BITWIDTH) && \
    CONFIG_ARCH_PERF_COUNT_BITWIDTH < 32
#  define MMC5983MA_PERF_MASK \
     ((UINT64_C(1) << CONFIG_ARCH_PERF_COUNT_BITWIDTH) - 1)
#else
#  define MMC5983MA_PERF_MASK       UINT64_C(0xffffffff)
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Rates of the continuous measurement mode (page 15), fastest first */

struct mmc5983ma_odr_s
{
  uint32_t period;          /* Nominal sample period, us */
  uint8_t  cm_freq;         /* CTRL2 Cm_freq */
  uint8_t  bw;              /* CTRL1 BW: widest filter the rate needs */
};

struct mmc5983ma_dev_s
{
  struct sensor_lowerhalf_s lower;       /* Must be first */
  FAR struct spi_dev_s     *spi;
  int                       devno;
  mutex_t                   lock;        /* Serializes SPI and state */
  sem_t                     wake;        /* Wakes up the worker thread */
  pid_t                     pid;         /* Worker thread */
  bool                      polled;      /* No interrupt line */
  bool                      enabled;     /* Sampling */
  uint8_t                   odr;         /* Index in g_mmc5983ma_odr */
  uint8_t                   bw;          /* CTRL1 BW in use */
  uint32_t                  interval;    /* Sample period, us */
  clock_t                   timeout;     /* Worker wake-up timeout */
  sensor_data_t             temperature; /* Read when sampling starts */
  uint32_t                  lost;        /* Samples lost since the start */
  uint64_t                  warn_next;   /* Next warning allowed, us */
  uint64_t                  poll_time;   /* Start of the measurement, us */

  /* Written by the interrupt handler */

  volatile uint32_t         irq_seq;     /* Interrupts seen */
  volatile uint64_t         irq_time;    /* Time of the last one */

  /* Timestamps */

  uint32_t                  seq;         /* irq_seq of the last sample */
  unsigned long             perf_freq;   /* Counter rate, 0: system clock */
  uint64_t                  ts_last;     /* Counter at the last timestamp */
  uint64_t                  ts_ns;       /* Last timestamp, ns */
  uint64_t                  ts_rem;      /* Fraction of a ns carried over */
  uint64_t                  ts_prev;     /* Previous sample, us, 0: none */
  uint32_t                  period;      /* Measured sample period, us */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Sensor ops functions */

static int mmc5983ma_activate(FAR struct sensor_lowerhalf_s *lower,
                              FAR struct file *filep, bool enable);
static int mmc5983ma_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                  FAR struct file *filep,
                                  FAR uint32_t *period_us);
static int mmc5983ma_get_info(FAR struct sensor_lowerhalf_s *lower,
                              FAR struct file *filep,
                              FAR struct sensor_device_info_s *info);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct sensor_ops_s g_mmc5983ma_ops =
{
  .activate     = mmc5983ma_activate,
  .set_interval = mmc5983ma_set_interval,
  .get_info     = mmc5983ma_get_info,
};

/* 200 Hz needs BW = 01 or wider and 1000 Hz needs BW = 11.  The narrowest
 * filter allowed is used, for the lowest noise.
 */

static const struct mmc5983ma_odr_s g_mmc5983ma_odr[] =
{
  {    1000, 7, 3 },        /* 1000 Hz, 0.5 ms measurement */
  {    5000, 6, 1 },        /* 200 Hz, 4 ms measurement */
  {   10000, 5, 0 },        /* 100 Hz, 8 ms measurement */
  {   20000, 4, 0 },        /* 50 Hz */
  {   50000, 3, 0 },        /* 20 Hz */
  {  100000, 2, 0 },        /* 10 Hz */
  { 1000000, 1, 0 },        /* 1 Hz */
};

/* Measurement time of each CTRL1 BW setting, us (page 14).  The last one
 * is 500 us there, and took 570 us on the part tested.
 */

static const uint16_t g_mmc5983ma_meas[] =
{
  8000, 4000, 2000, 600
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mmc5983ma_select / mmc5983ma_deselect
 *
 * Description:
 *   Lock and configure the SPI bus and assert the chip select, then undo
 *   it.
 *
 ****************************************************************************/

static void mmc5983ma_select(FAR struct mmc5983ma_dev_s *dev)
{
  SPI_LOCK(dev->spi, true);
  SPI_SETMODE(dev->spi, MMC5983MA_SPI_MODE);
  SPI_SETBITS(dev->spi, MMC5983MA_SPI_NBITS);
  SPI_SETFREQUENCY(dev->spi, CONFIG_SENSORS_MMC5983MA_SPI_FREQUENCY);
  SPI_SELECT(dev->spi, SPIDEV_MAGNETOMETER(dev->devno), true);
}

static void mmc5983ma_deselect(FAR struct mmc5983ma_dev_s *dev)
{
  SPI_SELECT(dev->spi, SPIDEV_MAGNETOMETER(dev->devno), false);
  SPI_LOCK(dev->spi, false);
}

/****************************************************************************
 * Name: mmc5983ma_read
 *
 * Description:
 *   Read 'len' bytes starting at register 'reg'.  The address increments
 *   after each byte.
 *
 ****************************************************************************/

static void mmc5983ma_read(FAR struct mmc5983ma_dev_s *dev, uint8_t reg,
                           FAR uint8_t *buf, size_t len)
{
  mmc5983ma_select(dev);
  SPI_SEND(dev->spi, reg | MMC5983MA_SPI_READ);
  SPI_RECVBLOCK(dev->spi, buf, len);
  mmc5983ma_deselect(dev);
}

/****************************************************************************
 * Name: mmc5983ma_getreg
 ****************************************************************************/

static uint8_t mmc5983ma_getreg(FAR struct mmc5983ma_dev_s *dev,
                                uint8_t reg)
{
  uint8_t val;

  mmc5983ma_read(dev, reg, &val, 1);
  return val;
}

/****************************************************************************
 * Name: mmc5983ma_clear
 *
 * Description:
 *   Clear the Meas_M_Done and Meas_T_Done bits given, and with them INT.
 *
 ****************************************************************************/

static void mmc5983ma_clear(FAR struct mmc5983ma_dev_s *dev, uint8_t bits)
{
  mmc5983ma_select(dev);
  SPI_SEND(dev->spi, MMC5983MA_STATUS);
  SPI_SEND(dev->spi, bits);
  mmc5983ma_deselect(dev);
}

/****************************************************************************
 * Name: mmc5983ma_putctrl
 *
 * Description:
 *   Write Internal Control 0 to 3.  They are write only and always written
 *   together: the last byte of a write is repeated on the next register,
 *   see the top of this file.  Internal Control 3 is always 0.
 *
 ****************************************************************************/

static void mmc5983ma_putctrl(FAR struct mmc5983ma_dev_s *dev,
                              uint8_t ctrl0, uint8_t ctrl1, uint8_t ctrl2)
{
  mmc5983ma_select(dev);
  SPI_SEND(dev->spi, MMC5983MA_CTRL0);
  SPI_SEND(dev->spi, ctrl0);
  SPI_SEND(dev->spi, ctrl1);
  SPI_SEND(dev->spi, ctrl2);
  SPI_SEND(dev->spi, 0);
  mmc5983ma_deselect(dev);
}

/****************************************************************************
 * Name: mmc5983ma_field
 *
 * Description:
 *   Convert an 18-bit output to microtesla.
 *
 ****************************************************************************/

static sensor_data_t mmc5983ma_field(uint32_t raw)
{
  int32_t val = (int32_t)raw - MMC5983MA_NULL_FIELD;

#ifdef CONFIG_SENSORS_USE_B16
  /* 100 uT / 16384 counts * 2^16 = 400, exactly */

  return val * (MMC5983MA_UT_PER_GAUSS * 65536 /
                MMC5983MA_COUNTS_PER_GAUSS);
#else
  return val * ((float)MMC5983MA_UT_PER_GAUSS /
                MMC5983MA_COUNTS_PER_GAUSS);
#endif
}

/****************************************************************************
 * Name: mmc5983ma_temp
 *
 * Description:
 *   Convert Tout to degrees Celsius: 0.8 degrees per count, 0 is -75
 *   degrees (page 13).
 *
 ****************************************************************************/

static sensor_data_t mmc5983ma_temp(uint8_t raw)
{
#ifdef CONFIG_SENSORS_USE_B16
  return (b16_t)raw * (4 * 65536) / 5 - 75 * 65536;
#else
  return raw * 0.8f - 75.0f;
#endif
}

/****************************************************************************
 * Name: mmc5983ma_convert
 *
 * Description:
 *   Convert the seven output bytes.  The last one holds the two lowest
 *   bits of each axis (page 12).
 *
 ****************************************************************************/

static void mmc5983ma_convert(FAR const struct mmc5983ma_dev_s *dev,
                              FAR const uint8_t *raw, uint64_t timestamp,
                              FAR struct sensor_mag *mag)
{
  uint32_t x = ((uint32_t)raw[0] << 10) | (raw[1] << 2) | (raw[6] >> 6);
  uint32_t y = ((uint32_t)raw[2] << 10) | (raw[3] << 2) |
               ((raw[6] >> 4) & 3);
  uint32_t z = ((uint32_t)raw[4] << 10) | (raw[5] << 2) |
               ((raw[6] >> 2) & 3);

  mag->timestamp   = timestamp;
  mag->x           = mmc5983ma_field(x);
  mag->y           = mmc5983ma_field(y);
  mag->z           = mmc5983ma_field(z);
  mag->temperature = dev->temperature;
  mag->status      = 0;
}

/****************************************************************************
 * Name: mmc5983ma_now
 *
 * Description:
 *   The time, for mmc5983ma_timestamp().  It is the performance counter
 *   when there is one, as the system clock only has the resolution of the
 *   system tick.  Called from the interrupt handler too.
 *
 ****************************************************************************/

static uint64_t mmc5983ma_now(FAR const struct mmc5983ma_dev_s *dev)
{
#ifdef CONFIG_ARCH_PERF_EVENTS
  if (dev->perf_freq != 0)
    {
      return perf_gettime();
    }
#endif

  return sensor_get_timestamp();
}

/****************************************************************************
 * Name: mmc5983ma_timestamp
 *
 * Description:
 *   Convert a time from mmc5983ma_now() to a timestamp in microseconds.
 *   Times must be given in increasing order.
 *
 *   The performance counter may wrap, so its increments are accumulated
 *   from the system time at which sampling started.  The remainder of each
 *   division is carried over, so the timestamps do not drift from the
 *   counter.
 *
 ****************************************************************************/

static uint64_t mmc5983ma_timestamp(FAR struct mmc5983ma_dev_s *dev,
                                    uint64_t now)
{
  uint64_t num;

  if (dev->perf_freq == 0)
    {
      return now;
    }

  num = ((now - dev->ts_last) & MMC5983MA_PERF_MASK) * NSEC_PER_SEC +
        dev->ts_rem;

  dev->ts_last = now;
  dev->ts_ns  += num / dev->perf_freq;
  dev->ts_rem  = num % dev->perf_freq;

  return dev->ts_ns / NSEC_PER_USEC;
}

/****************************************************************************
 * Name: mmc5983ma_irq_state
 *
 * Description:
 *   Read what the interrupt handler wrote.
 *
 ****************************************************************************/

static void mmc5983ma_irq_state(FAR struct mmc5983ma_dev_s *dev,
                                FAR uint32_t *seq, FAR uint64_t *time)
{
  irqstate_t flags = enter_critical_section();

  *seq  = dev->irq_seq;
  *time = dev->irq_time;

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: mmc5983ma_warn
 *
 * Description:
 *   Rate limit the warnings: true if one may be logged at 'now' (us).
 *
 ****************************************************************************/

static bool mmc5983ma_warn(FAR struct mmc5983ma_dev_s *dev, uint64_t now)
{
  if (now < dev->warn_next)
    {
      return false;
    }

  dev->warn_next = now + MMC5983MA_WARN_US;
  return true;
}

/****************************************************************************
 * Name: mmc5983ma_set_timeout
 *
 * Description:
 *   Compute how long the worker waits.  When polling it is the sample
 *   period.  With an interrupt it only recovers from a missed edge, after
 *   two sample periods.
 *
 ****************************************************************************/

static void mmc5983ma_set_timeout(FAR struct mmc5983ma_dev_s *dev)
{
  if (dev->polled)
    {
      /* A wait of n ticks ends on the tick n + 1 after this one */

      dev->timeout = USEC2TICK(dev->interval) - 1;
    }
  else
    {
      dev->timeout = USEC2TICK(2 * dev->interval) + 1;
    }
}

/****************************************************************************
 * Name: mmc5983ma_update_temp
 *
 * Description:
 *   Measure the temperature of the sensor.  It cannot be measured while
 *   the magnetic field is (page 13), so this is done before sampling
 *   starts.
 *
 ****************************************************************************/

static void mmc5983ma_update_temp(FAR struct mmc5983ma_dev_s *dev)
{
  int tries;

  mmc5983ma_putctrl(dev, CTRL0_TM_T, dev->bw, 0);

  for (tries = 0; tries < MMC5983MA_TEMP_TRIES; tries++)
    {
      nxsched_usleep(MMC5983MA_TEMP_US);

      if ((mmc5983ma_getreg(dev, MMC5983MA_STATUS) &
           STATUS_MEAS_T_DONE) != 0)
        {
          dev->temperature =
            mmc5983ma_temp(mmc5983ma_getreg(dev, MMC5983MA_TOUT));
          return;
        }
    }

  snwarn("WARNING: temperature measurement timed out\n");
}

/****************************************************************************
 * Name: mmc5983ma_start
 *
 * Description:
 *   Start sampling at the current rate.
 *
 ****************************************************************************/

static void mmc5983ma_start(FAR struct mmc5983ma_dev_s *dev)
{
  uint8_t raw[MMC5983MA_DATA_SIZE];
  irqstate_t flags;
  uint8_t bw;

  if (dev->polled)
    {
      /* The narrowest filter whose measurement fits in the period */

      for (bw = 0; bw < nitems(g_mmc5983ma_meas) - 1; bw++)
        {
          if (g_mmc5983ma_meas[bw] <= dev->interval)
            {
              break;
            }
        }
    }
  else
    {
      bw = g_mmc5983ma_odr[dev->odr].bw;
    }

  dev->bw = bw;

  /* Let a measurement in progress end, then read and acknowledge what
   * the last run may have left.  Writing the control registers during a
   * single measurement makes the first one after it wrong.
   */

  nxsched_usleep(g_mmc5983ma_meas[0]);
  mmc5983ma_read(dev, MMC5983MA_XOUT0, raw, sizeof(raw));
  mmc5983ma_clear(dev, STATUS_MEAS_M_DONE | STATUS_MEAS_T_DONE);

  /* SET magnetizes the sensing elements again.  This restores the sensor
   * if a field above 10 G disturbed it since the last start (page 2).
   */

  mmc5983ma_putctrl(dev, CTRL0_SET, bw, 0);
  nxsched_usleep(MMC5983MA_SET_US);

  mmc5983ma_update_temp(dev);

  /* Drop a measurement left from an earlier run */

  mmc5983ma_clear(dev, STATUS_MEAS_M_DONE | STATUS_MEAS_T_DONE);

  dev->lost      = 0;
  dev->ts_prev   = 0;
  dev->period    = dev->interval;
  dev->poll_time = 0;

  if (dev->polled)
    {
      /* The worker starts the first measurement */

      return;
    }

  flags = enter_critical_section();
  dev->seq = dev->irq_seq;
  leave_critical_section(flags);

  dev->ts_last = mmc5983ma_now(dev);
  dev->ts_ns   = sensor_get_timestamp() * NSEC_PER_USEC;
  dev->ts_rem  = 0;

  mmc5983ma_putctrl(dev, CTRL0_INT_MEAS_DONE_EN, bw,
                    CTRL2_CMM_EN | g_mmc5983ma_odr[dev->odr].cm_freq);
}

/****************************************************************************
 * Name: mmc5983ma_stop
 *
 * Description:
 *   Stop sampling.  The sensor powers down by itself between
 *   measurements, and INT returns to high impedance.
 *
 *   When polling there is nothing to stop, and the last measurement may
 *   still be in progress: the control registers are left alone, see
 *   mmc5983ma_start().
 *
 ****************************************************************************/

static void mmc5983ma_stop(FAR struct mmc5983ma_dev_s *dev)
{
  if (!dev->polled)
    {
      mmc5983ma_putctrl(dev, 0, dev->bw, 0);
    }
}

/****************************************************************************
 * Name: mmc5983ma_sample
 *
 * Description:
 *   Read the sample that raised the interrupt and push it.
 *
 *   INT stays high until Meas_M_Done is written (page 13), and the next
 *   measurement only raises it again if that was done and the output was
 *   read.  So the flag is cleared first and the sample read next.  If
 *   another measurement completes meanwhile, what was read may be either
 *   sample: it is read again, as that newer one.
 *
 *   push_event() takes the upper-half lock, and the upper half calls
 *   activate() and set_interval() with that lock held: dev->lock is never
 *   held across push_event().
 *
 ****************************************************************************/

static void mmc5983ma_sample(FAR struct mmc5983ma_dev_s *dev)
{
  struct sensor_mag mag;
  uint8_t raw[MMC5983MA_DATA_SIZE];
  uint64_t timestamp;
  uint64_t newtime;
  uint64_t time;
  uint64_t gap;
  uint32_t newseq;
  uint32_t period;
  uint32_t seq;
  bool valid;
  int tries;

  nxmutex_lock(&dev->lock);

  if (!dev->enabled)
    {
      nxmutex_unlock(&dev->lock);
      return;
    }

  /* Woken with no new interrupt: by the timeout, or by a wake-up that an
   * earlier read already served.  The sensor is read all the same, as
   * this is what makes it raise INT again if an interrupt was missed, but
   * a sample is only pushed with the time of its interrupt.
   */

  mmc5983ma_irq_state(dev, &seq, &time);
  valid = seq != dev->seq;

  for (tries = MMC5983MA_READ_TRIES; ; )
    {
      mmc5983ma_clear(dev, STATUS_MEAS_M_DONE);
      mmc5983ma_read(dev, MMC5983MA_XOUT0, raw, sizeof(raw));

      mmc5983ma_irq_state(dev, &newseq, &newtime);
      if (newseq == seq || --tries == 0)
        {
          break;
        }

      seq   = newseq;
      time  = newtime;
      valid = true;
    }

  dev->seq = seq;

  if (!valid)
    {
      nxmutex_unlock(&dev->lock);
      return;
    }

  timestamp = mmc5983ma_timestamp(dev, time);

  /* Count the samples lost, from the gap to the previous one.  The period
   * is the measured one, as the sensor may be 25 % off the nominal rate.
   * The system clock is too coarse for this.
   */

  period = dev->period;
  if (dev->perf_freq != 0 && dev->ts_prev != 0)
    {
      gap = timestamp - dev->ts_prev;
      if (gap > period + period / 2)
        {
          dev->lost += (gap + period / 2) / period - 1;
          if (mmc5983ma_warn(dev, timestamp))
            {
              snwarn("WARNING: %" PRIu32 " samples lost\n", dev->lost);
            }
        }
      else if (gap > period / 2)
        {
          dev->period = (7 * period + (uint32_t)gap + 4) / 8;
        }
    }

  dev->ts_prev = timestamp;
  mmc5983ma_convert(dev, raw, timestamp, &mag);

  nxmutex_unlock(&dev->lock);

  dev->lower.push_event(dev->lower.priv, &mag, sizeof(mag));
}

/****************************************************************************
 * Name: mmc5983ma_poll
 *
 * Description:
 *   Without an interrupt: push the measurement started on the previous
 *   wake-up, if it is complete, and start the next one.  The timestamp is
 *   the start of the measurement.
 *
 ****************************************************************************/

static void mmc5983ma_poll(FAR struct mmc5983ma_dev_s *dev)
{
  struct sensor_mag mag;
  uint8_t raw[MMC5983MA_DATA_SIZE];
  bool done;

  nxmutex_lock(&dev->lock);

  if (!dev->enabled)
    {
      nxmutex_unlock(&dev->lock);
      return;
    }

  done = dev->poll_time != 0 &&
         (mmc5983ma_getreg(dev, MMC5983MA_STATUS) &
          STATUS_MEAS_M_DONE) != 0;
  if (done)
    {
      mmc5983ma_read(dev, MMC5983MA_XOUT0, raw, sizeof(raw));
      mmc5983ma_convert(dev, raw, dev->poll_time, &mag);
    }

  dev->poll_time = sensor_get_timestamp();
  mmc5983ma_putctrl(dev, CTRL0_TM_M, dev->bw, 0);

  nxmutex_unlock(&dev->lock);

  if (done)
    {
      dev->lower.push_event(dev->lower.priv, &mag, sizeof(mag));
    }
}

/****************************************************************************
 * Name: mmc5983ma_thread
 *
 * Description:
 *   Worker thread: wait for the interrupt, or for the polling period, then
 *   read the sensor.
 *
 ****************************************************************************/

static int mmc5983ma_thread(int argc, FAR char **argv)
{
  FAR struct mmc5983ma_dev_s *dev =
    (FAR struct mmc5983ma_dev_s *)((uintptr_t)strtoul(argv[1], NULL, 16));
  clock_t timeout;
  bool enabled;

  for (; ; )
    {
      nxmutex_lock(&dev->lock);
      enabled = dev->enabled;
      timeout = dev->timeout;
      nxmutex_unlock(&dev->lock);

      if (!enabled)
        {
          nxsem_wait_uninterruptible(&dev->wake);
        }
      else
        {
          nxsem_tickwait_uninterruptible(&dev->wake, timeout);
        }

      if (dev->polled)
        {
          mmc5983ma_poll(dev);
        }
      else
        {
          mmc5983ma_sample(dev);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: mmc5983ma_interrupt
 ****************************************************************************/

static int mmc5983ma_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct mmc5983ma_dev_s *dev = arg;
  int semcount;

  dev->irq_time = mmc5983ma_now(dev);
  dev->irq_seq++;

  /* One pending wake-up is enough: the worker reads the newest sample */

  if (nxsem_get_value(&dev->wake, &semcount) == OK && semcount < 1)
    {
      nxsem_post(&dev->wake);
    }

  return OK;
}

/****************************************************************************
 * Name: mmc5983ma_activate
 ****************************************************************************/

static int mmc5983ma_activate(FAR struct sensor_lowerhalf_s *lower,
                              FAR struct file *filep, bool enable)
{
  FAR struct mmc5983ma_dev_s *dev = (FAR struct mmc5983ma_dev_s *)lower;

  nxmutex_lock(&dev->lock);

  if (enable && !dev->enabled)
    {
      mmc5983ma_start(dev);
      dev->enabled = true;

      /* Let the worker leave its untimed wait */

      nxsem_post(&dev->wake);
    }
  else if (!enable && dev->enabled)
    {
      mmc5983ma_stop(dev);
      dev->enabled = false;
    }

  nxmutex_unlock(&dev->lock);
  return OK;
}

/****************************************************************************
 * Name: mmc5983ma_set_interval
 *
 * Description:
 *   With an interrupt, select the slowest rate of the sensor whose period
 *   is not longer than *period_us.  When polling, round *period_us up to
 *   whole system ticks.  Changing the rate while sampling restarts the
 *   sensor.
 *
 ****************************************************************************/

static int mmc5983ma_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                  FAR struct file *filep,
                                  FAR uint32_t *period_us)
{
  FAR struct mmc5983ma_dev_s *dev = (FAR struct mmc5983ma_dev_s *)lower;
  uint32_t interval;
  int odr = 0;

  if (dev->polled)
    {
      interval = MAX(*period_us, g_mmc5983ma_meas[3]);
      interval = TICK2USEC(MAX(USEC2TICK(interval), MMC5983MA_POLL_TICKS));
    }
  else
    {
      for (odr = nitems(g_mmc5983ma_odr) - 1; odr > 0; odr--)
        {
          if (g_mmc5983ma_odr[odr].period <= *period_us)
            {
              break;
            }
        }

      interval = g_mmc5983ma_odr[odr].period;
    }

  *period_us = interval;

  nxmutex_lock(&dev->lock);

  if (interval != dev->interval)
    {
      if (dev->enabled)
        {
          mmc5983ma_stop(dev);
        }

      dev->odr      = odr;
      dev->interval = interval;
      mmc5983ma_set_timeout(dev);

      if (dev->enabled)
        {
          mmc5983ma_start(dev);
        }
    }

  nxmutex_unlock(&dev->lock);
  return OK;
}

/****************************************************************************
 * Name: mmc5983ma_get_info
 ****************************************************************************/

static int mmc5983ma_get_info(FAR struct sensor_lowerhalf_s *lower,
                              FAR struct file *filep,
                              FAR struct sensor_device_info_s *info)
{
  FAR struct mmc5983ma_dev_s *dev = (FAR struct mmc5983ma_dev_s *)lower;
  const int last = nitems(g_mmc5983ma_odr) - 1;

  memset(info, 0, sizeof(*info));
  info->version    = MMC5983MA_INFO_VERSION;
  info->power      = sensor_data_divi(sensor_data_itof(MMC5983MA_POWER),
                                      10);
  info->max_range  = mmc5983ma_field(MMC5983MA_FULL_SCALE);
  info->resolution = mmc5983ma_field(MMC5983MA_NULL_FIELD + 1);
  info->min_delay  = dev->polled ? TICK2USEC(MMC5983MA_POLL_TICKS) :
                                   g_mmc5983ma_odr[0].period;
  info->max_delay  = g_mmc5983ma_odr[last].period;
  strlcpy(info->name, "MMC5983MA", sizeof(info->name));
  strlcpy(info->vendor, "MEMSIC", sizeof(info->vendor));

  return OK;
}

/****************************************************************************
 * Name: mmc5983ma_init
 *
 * Description:
 *   Reset the sensor and check that it is the expected one.
 *
 ****************************************************************************/

static int mmc5983ma_init(FAR struct mmc5983ma_dev_s *dev)
{
  uint8_t id;

  mmc5983ma_putctrl(dev, 0, CTRL1_SW_RST, 0);
  nxsched_usleep(MMC5983MA_RESET_US);

  id = mmc5983ma_getreg(dev, MMC5983MA_PRODUCT_ID);
  if (id != MMC5983MA_PRODUCT_ID_VALUE)
    {
      snerr("ERROR: unexpected product ID 0x%02x\n", id);
      return -ENODEV;
    }

  if ((mmc5983ma_getreg(dev, MMC5983MA_STATUS) & STATUS_OTP_RD_DONE) == 0)
    {
      snerr("ERROR: the sensor did not read its OTP memory\n");
      return -EIO;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mmc5983ma_register
 *
 * Description:
 *   Register the MEMSIC MMC5983MA magnetometer as the uORB topic
 *   sensor_mag<devno>.  The chip select used is
 *   SPIDEV_MAGNETOMETER(devno).
 *
 * Input Parameters:
 *   devno  - Instance number of the uORB topic and of the chip select.
 *   spi    - An instance of the SPI interface to use to communicate with
 *            the MMC5983MA.
 *   config - Platform data, copied by the driver.  NULL selects polling,
 *            which is limited to one sample every two system ticks.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int mmc5983ma_register(int devno, FAR struct spi_dev_s *spi,
                       FAR const struct mmc5983ma_config_s *config)
{
  FAR struct mmc5983ma_dev_s *dev;
  FAR char *argv[2];
  uint32_t interval = CONFIG_SENSORS_MMC5983MA_INTERVAL;
  char arg1[32];
  int ret;

  DEBUGASSERT(spi != NULL);

  dev = kmm_zalloc(sizeof(struct mmc5983ma_dev_s));
  if (dev == NULL)
    {
      return -ENOMEM;
    }

  dev->spi         = spi;
  dev->devno       = devno;
  dev->polled      = config == NULL || config->attach == NULL;
  dev->temperature = MMC5983MA_DATA_UNUSED;

#ifdef CONFIG_ARCH_PERF_EVENTS
  /* Without an interrupt the samples are timed by the system tick, and
   * the counter would add nothing.
   */

  if (!dev->polled && perf_getfreq() != ULONG_MAX)
    {
      dev->perf_freq = perf_getfreq();
    }
#endif

  dev->lower.ops     = &g_mmc5983ma_ops;
  dev->lower.type    = SENSOR_TYPE_MAGNETIC_FIELD;
  dev->lower.nbuffer = CONFIG_SENSORS_MMC5983MA_ORB_BUFSIZE;

  nxmutex_init(&dev->lock);
  nxsem_init(&dev->wake, 0, 0);

  ret = mmc5983ma_init(dev);
  if (ret < 0)
    {
      goto err_dev;
    }

  /* The rate used until a reader asks for one */

  mmc5983ma_set_interval(&dev->lower, NULL, &interval);

  ret = sensor_register(&dev->lower, devno);
  if (ret < 0)
    {
      snerr("ERROR: failed to register the sensor: %d\n", ret);
      goto err_dev;
    }

  snprintf(arg1, sizeof(arg1), "%p", dev);
  argv[0] = arg1;
  argv[1] = NULL;
  ret = kthread_create("mmc5983ma", CONFIG_SENSORS_MMC5983MA_PRIORITY,
                       CONFIG_SENSORS_MMC5983MA_STACKSIZE,
                       mmc5983ma_thread, argv);
  if (ret < 0)
    {
      snerr("ERROR: failed to create the worker thread: %d\n", ret);
      goto err_reg;
    }

  dev->pid = ret;

  /* Attach last: the handler must not outlive the device on errors */

  if (!dev->polled)
    {
      ret = config->attach(mmc5983ma_interrupt, dev);
      if (ret < 0)
        {
          snerr("ERROR: failed to attach the interrupt: %d\n", ret);
          goto err_thread;
        }
    }

  return OK;

err_thread:
  kthread_delete(dev->pid);
err_reg:
  sensor_unregister(&dev->lower, devno);
err_dev:
  nxsem_destroy(&dev->wake);
  nxmutex_destroy(&dev->lock);
  kmm_free(dev);
  return ret;
}
