/****************************************************************************
 * drivers/sensors/iis3dwb10is_uorb.c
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

/* Driver for the ST IIS3DWB10IS ultrawide bandwidth 3-axis vibration
 * sensor.
 *
 * All section, table and figure numbers refer to the ST IIS3DWB10IS
 * datasheet, DS14585 Rev 1.
 *
 * The sensor samples at 2.5 to 80 kHz, far too fast for one interrupt per
 * sample, so data is always read from the 2048-slot FIFO (§4.8).  The FIFO
 * watermark interrupt, or a timer when the board wires no interrupt, wakes
 * a kernel thread.  The thread reads the FIFO in long SPI bursts and pushes
 * the samples to the uORB upper half as arrays of struct sensor_accel.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/kthread.h>
#include <nuttx/lib/math32.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <nuttx/semaphore.h>
#include <nuttx/spi/spi.h>
#include <nuttx/sensors/iis3dwb10is.h>
#include <nuttx/sensors/ioctl.h>
#include <nuttx/sensors/sensor.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SPI (§2.4.1, §3.1, §3.2): modes 0 and 3, MSB first, up to 25 MHz.  The
 * first byte holds the read flag (bit 7) and the register address.
 */

#define IIS3DWB10IS_SPI_MODE          SPIDEV_MODE3
#define IIS3DWB10IS_SPI_NBITS         8
#define IIS3DWB10IS_SPI_READ          0x80

/* Register addresses (Table 20) */

#define IIS3DWB10IS_RAM_ACCESS        0x01
#define IIS3DWB10IS_IF_CFG            0x03
#define IIS3DWB10IS_FIFO_CTRL1        0x05
#define IIS3DWB10IS_FIFO_CTRL3        0x07
#define IIS3DWB10IS_INT_CTRL2         0x0d
#define IIS3DWB10IS_INT_CTRL3         0x0e
#define IIS3DWB10IS_WHO_AM_I          0x0f
#define IIS3DWB10IS_CTRL1             0x10
#define IIS3DWB10IS_CTRL2             0x11
#define IIS3DWB10IS_CTRL3             0x12
#define IIS3DWB10IS_ST_CTRL           0x17
#define IIS3DWB10IS_STATUS_REG        0x1e
#define IIS3DWB10IS_TPF               0x20
#define IIS3DWB10IS_DEVICE_STATUS     0x21
#define IIS3DWB10IS_OUT_TEMP_L        0x22
#define IIS3DWB10IS_OUTX_L            0x24
#define IIS3DWB10IS_FIFO_DATA_OUT_TAG 0x40
#define IIS3DWB10IS_FIFO_STATUS1      0x4c
#define IIS3DWB10IS_INTERNAL_FREQ     0x50

/* Register values and bits (§7) */

#define IIS3DWB10IS_WHO_AM_I_VALUE    0x50

#define RAM_ACCESS_SW_POR             (1 << 0)

#define IF_CFG_I3C_DISABLE            (1 << 0)
#define IF_CFG_INT_ACTIVE_LOW         (1 << 4)  /* INT_PP_OD = 0: push-pull */

#define FIFO_CTRL2_WTM_MASK           0x0f

/* FIFO_MODE: §4.8.5.3 and ST's reference driver give 110b for continuous
 * mode, Table 32 gives 010b.  110b is used.
 */

#define FIFO_CTRL3_BYPASS             0x00
#define FIFO_CTRL3_CONTINUOUS         0x06
#define FIFO_CTRL3_XL_BATCH           (1 << 3)

#define INT_CTRL_FIFO_TH              (1 << 4)  /* INT_CTRL2 and INT_CTRL3 */

#define CTRL1_IDLE                    0x00      /* BURST_CFG = 0, ODR = 0 */

#define CTRL2_FS_SHIFT                5

#define CTRL3_IF_INC                  (1 << 2)
#define CTRL3_FIFO_EN                 (1 << 4)
#define CTRL3_BDU                     (1 << 6)

#define ST_CTRL_ST_SIGN               (1 << 0)
#define ST_CTRL_ST_EN                 (3 << 1)
#define ST_CTRL_LPF1_SHIFT            4
#define ST_CTRL_LPF1_AUTO             0x08      /* Table 63 */

#define STATUS_XLDA                   (1 << 0)
#define STATUS_TDA                    (1 << 2)

#define TPF_MASK                      0x0f

#define DEVICE_STATUS_ISPU_SLEEP      (1 << 7)

#define FIFO_STATUS2_DIFF_MASK        0x0f
#define FIFO_STATUS2_OVR_IA           (1 << 6)

/* FIFO (§4.8, Table 16).  Each slot is read as a TAG byte and 9 data bytes:
 * X, Y and Z as 20-bit values sign-extended to 24 bits, little endian.
 */

#define IIS3DWB10IS_FIFO_SLOTS        2048
#define IIS3DWB10IS_FIFO_ROW          10
#define IIS3DWB10IS_TAG_EMPTY         0x00
#define IIS3DWB10IS_TAG_XL            0x10

/* The watermark is kept at or below half of the FIFO, so that a whole
 * watermark of time is left to read the FIFO before it overruns.
 */

#define IIS3DWB10IS_WTM_MAX           (IIS3DWB10IS_FIFO_SLOTS / 2)

/* Bounds of a single wake-up of the worker: number of FIFO reads */

#define IIS3DWB10IS_MAX_PASSES        4

/* Conversions.
 *
 * Acceleration (Table 2): 20-bit two's complement, full scale over 2^19
 * LSB, so 1 LSB = FS / 2^19 g.  It is converted with the standard gravity.
 *
 * Temperature (Table 4): 200 LSB/degC, 0 LSB = 0 degC as in ST's reference
 * driver.  It refreshes at 52 Hz.
 */

#define IIS3DWB10IS_G                 9.80665f
#define IIS3DWB10IS_G_UMS2            9806650   /* Gravity in um/s^2 */
#define IIS3DWB10IS_LSB_FS            524288    /* 2^19 */
#define IIS3DWB10IS_TEMP_SENS         200
#define IIS3DWB10IS_TEMP_PERIOD_US    20000

/* INTERNAL_FREQ_FINE (§7.42): ODR error, 1 LSB = 1 % / 128 */

#define IIS3DWB10IS_FREQ_FINE_DIV     12800

/* Timing (§4.3.1, §4.4, §7.16, ST's reference driver) */

#define IIS3DWB10IS_BOOT_US           20000     /* Power-on to first access */
#define IIS3DWB10IS_POR_US            20000     /* SW_POR completion */
#define IIS3DWB10IS_SLEEP_TRIES       20        /* ISPU sleep wait, 1 ms */
#define IIS3DWB10IS_FIFO_EN_US        1500      /* FIFO_EN before an ODR */
#define IIS3DWB10IS_IDLE_US           450       /* Idle before a new ODR */

/* Self-test (Table 2 and ST's self-test example): ODR 2.5 kHz, +/-50 g,
 * 8 samples averaged after 1 sample discarded.  Limits in g.
 */

#define IIS3DWB10IS_ST_SETTLE_US      20000
#define IIS3DWB10IS_ST_SAMPLES        8
#define IIS3DWB10IS_ST_XLDA_TRIES     100       /* 50 us apart */
#define IIS3DWB10IS_ST_XY_MIN         4
#define IIS3DWB10IS_ST_XY_MAX         9
#define IIS3DWB10IS_ST_Z_MIN          1
#define IIS3DWB10IS_ST_Z_MAX          7

/* Timestamps.  Samples are timestamped by counting them at the calibrated
 * sample period, and the count is slowly steered toward the host clock:
 * at most 1/256 of the period is added to or removed from each sample.
 * Past IIS3DWB10IS_TS_RESYNC_NS of error, the count restarts from the host
 * clock.
 */

#define IIS3DWB10IS_TS_GAIN           32
#define IIS3DWB10IS_TS_SLEW           256
#define IIS3DWB10IS_TS_RESYNC_NS      ((2 * USEC_PER_TICK + 5000) * \
                                       NSEC_PER_USEC)

/* Device information (Table 2, Table 3, Table 11) */

#define IIS3DWB10IS_INFO_VERSION      1
#define IIS3DWB10IS_POWER             41        /* 4.1 mA, in 0.1 mA */

/* Minimum time between two warnings of the same kind */

#define IIS3DWB10IS_WARN_US           1000000

#ifdef CONFIG_SENSORS_USE_B16
#  define IIS3DWB10IS_DATA_UNUSED     ((b16_t)b16MIN)
#else
#  define IIS3DWB10IS_DATA_UNUSED     NAN
#endif

/* Default output data rate, index in g_iis3dwb10is_odr */

#if defined(CONFIG_SENSORS_IIS3DWB10IS_ODR_80KHZ)
#  define IIS3DWB10IS_ODR_DEFAULT     0
#elif defined(CONFIG_SENSORS_IIS3DWB10IS_ODR_20KHZ)
#  define IIS3DWB10IS_ODR_DEFAULT     2
#elif defined(CONFIG_SENSORS_IIS3DWB10IS_ODR_10KHZ)
#  define IIS3DWB10IS_ODR_DEFAULT     3
#elif defined(CONFIG_SENSORS_IIS3DWB10IS_ODR_5KHZ)
#  define IIS3DWB10IS_ODR_DEFAULT     4
#elif defined(CONFIG_SENSORS_IIS3DWB10IS_ODR_2500HZ)
#  define IIS3DWB10IS_ODR_DEFAULT     5
#else
#  define IIS3DWB10IS_ODR_DEFAULT     1   /* 40 kHz */
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Output data rates (Table 10, Table 11, Table 63), fastest first */

struct iis3dwb10is_odr_s
{
  uint32_t period;          /* Nominal sample period, ns */
  uint8_t  odr;             /* CTRL1 ODR_XL */
  uint8_t  lpf1;            /* Widest LPF1_CFG allowed at this rate */
};

struct iis3dwb10is_dev_s
{
  struct sensor_lowerhalf_s lower;       /* Must be first */
  FAR struct spi_dev_s     *spi;
  int                       devno;
  mutex_t                   lock;        /* Serializes SPI and state */
  sem_t                     wake;        /* Wakes up the worker thread */
  pid_t                     pid;         /* Worker thread */
  bool                      polled;      /* No interrupt, poll the FIFO */
  bool                      int_low;     /* INT pin active low */
  uint8_t                   int_pin;     /* enum iis3dwb10is_int_e */
  uint8_t                   lpf1;        /* enum iis3dwb10is_lpf1_e */
  uint8_t                   fs;          /* enum iis3dwb10is_fs_e */
  uint8_t                   odr;         /* Index in g_iis3dwb10is_odr */
  int8_t                    freq_fine;   /* ODR trimming, 1/128 % */
  bool                      enabled;     /* Sampling */
  bool                      flush;       /* Flush requested */
  bool                      flushed;     /* Flush completion to push */
  bool                      ts_valid;    /* ts_next follows the samples */
  uint32_t                  epoch;       /* Incremented on FIFO restarts */
  uint16_t                  wtm;         /* FIFO watermark, samples */
  uint32_t                  latency;     /* Batch latency, us, 0 = none */
  uint32_t                  period;      /* Calibrated sample period, ns */
  clock_t                   timeout;     /* Worker wake-up timeout */
#ifdef CONFIG_SENSORS_USE_B16
  int32_t                   scale;       /* m/s^2 per LSB, Q32 */
#else
  float                     scale;       /* m/s^2 per LSB */
#endif
  sensor_data_t             temperature; /* Last temperature */
  uint64_t                  temp_next;   /* Next temperature read, us */
  uint64_t                  ts_next;     /* Timestamp of next sample, ns */
  uint32_t                  ts_step;     /* Steered sample period, ns */
  uint32_t                  overruns;    /* FIFO overruns */
  uint32_t                  badtags;     /* Unexpected FIFO tags */
  uint64_t                  warn_next;   /* Next warning allowed, us */

  /* Owned by the worker thread */

  uint8_t                   raw[CONFIG_SENSORS_IIS3DWB10IS_BURST_SAMPLES *
                                IIS3DWB10IS_FIFO_ROW];
  struct sensor_accel       events[CONFIG_SENSORS_IIS3DWB10IS_BURST_SAMPLES];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Sensor ops functions */

static int iis3dwb10is_activate(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep, bool enable);
static int iis3dwb10is_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                    FAR struct file *filep,
                                    FAR uint32_t *period_us);
static int iis3dwb10is_batch(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep,
                             FAR uint32_t *latency_us);
static int iis3dwb10is_flush(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep);
static int iis3dwb10is_selftest(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep, unsigned long arg);
static int iis3dwb10is_get_info(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep,
                                FAR struct sensor_device_info_s *info);
static int iis3dwb10is_control(FAR struct sensor_lowerhalf_s *lower,
                               FAR struct file *filep, int cmd,
                               unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct sensor_ops_s g_iis3dwb10is_ops =
{
  NULL,                       /* open */
  NULL,                       /* close */
  iis3dwb10is_activate,       /* activate */
  iis3dwb10is_set_interval,   /* set_interval */
  iis3dwb10is_batch,          /* batch */
  NULL,                       /* fetch */
  iis3dwb10is_flush,          /* flush */
  iis3dwb10is_selftest,       /* selftest */
  NULL,                       /* set_calibvalue */
  NULL,                       /* calibrate */
  iis3dwb10is_get_info,       /* get_info */
  NULL,                       /* set_wakeup */
  iis3dwb10is_control,        /* control */
};

static const struct iis3dwb10is_odr_s g_iis3dwb10is_odr[] =
{
  {
    12500, 7, 0                 /* 80 kHz */
  },
  {
    25000, 6, 0                 /* 40 kHz */
  },
  {
    50000, 5, 1                 /* 20 kHz */
  },
  {
    100000, 4, 4                /* 10 kHz */
  },
  {
    200000, 3, 6                /* 5 kHz */
  },
  {
    400000, 2, 7                /* 2.5 kHz */
  }
};

/* Full scale in g, indexed by enum iis3dwb10is_fs_e */

static const uint8_t g_iis3dwb10is_fs[] =
{
  50, 100, 200
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iis3dwb10is_select / iis3dwb10is_deselect
 *
 * Description:
 *   Lock and configure the SPI bus and assert the chip select, then undo
 *   it.
 *
 ****************************************************************************/

static void iis3dwb10is_select(FAR struct iis3dwb10is_dev_s *dev)
{
  SPI_LOCK(dev->spi, true);
  SPI_SETMODE(dev->spi, IIS3DWB10IS_SPI_MODE);
  SPI_SETBITS(dev->spi, IIS3DWB10IS_SPI_NBITS);
  SPI_SETFREQUENCY(dev->spi, CONFIG_SENSORS_IIS3DWB10IS_SPI_FREQUENCY);
  SPI_SELECT(dev->spi, SPIDEV_ACCELEROMETER(dev->devno), true);
}

static void iis3dwb10is_deselect(FAR struct iis3dwb10is_dev_s *dev)
{
  SPI_SELECT(dev->spi, SPIDEV_ACCELEROMETER(dev->devno), false);
  SPI_LOCK(dev->spi, false);
}

/****************************************************************************
 * Name: iis3dwb10is_read
 *
 * Description:
 *   Read 'len' bytes starting at register 'reg'.  CTRL3 IF_INC is always
 *   set, so the address increments after each byte (§3.2).
 *
 ****************************************************************************/

static void iis3dwb10is_read(FAR struct iis3dwb10is_dev_s *dev, uint8_t reg,
                             FAR uint8_t *buf, size_t len)
{
  iis3dwb10is_select(dev);
  SPI_SEND(dev->spi, reg | IIS3DWB10IS_SPI_READ);
  SPI_RECVBLOCK(dev->spi, buf, len);
  iis3dwb10is_deselect(dev);
}

/****************************************************************************
 * Name: iis3dwb10is_getreg
 ****************************************************************************/

static uint8_t iis3dwb10is_getreg(FAR struct iis3dwb10is_dev_s *dev,
                                  uint8_t reg)
{
  uint8_t val;

  iis3dwb10is_read(dev, reg, &val, 1);
  return val;
}

/****************************************************************************
 * Name: iis3dwb10is_write
 *
 * Description:
 *   Write 'len' bytes starting at register 'reg'.
 *
 ****************************************************************************/

static void iis3dwb10is_write(FAR struct iis3dwb10is_dev_s *dev,
                              uint8_t reg, FAR const uint8_t *buf,
                              size_t len)
{
  iis3dwb10is_select(dev);
  SPI_SEND(dev->spi, reg);
  SPI_SNDBLOCK(dev->spi, buf, len);
  iis3dwb10is_deselect(dev);
}

/****************************************************************************
 * Name: iis3dwb10is_putreg
 ****************************************************************************/

static void iis3dwb10is_putreg(FAR struct iis3dwb10is_dev_s *dev,
                               uint8_t reg, uint8_t val)
{
  iis3dwb10is_write(dev, reg, &val, 1);
}

/****************************************************************************
 * Name: iis3dwb10is_raw20
 *
 * Description:
 *   Decode a 20-bit two's complement value stored little endian in the
 *   three bytes at 'p' (Table 16, §7.29).  Bits above bit 19 are ignored.
 *
 ****************************************************************************/

static int32_t iis3dwb10is_raw20(FAR const uint8_t *p)
{
  uint32_t v = p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);

  return (int32_t)(v & 0x7ffff) - (int32_t)(v & 0x80000);
}

/****************************************************************************
 * Name: iis3dwb10is_accel
 *
 * Description:
 *   Convert a raw acceleration value to m/s^2.  Called for every sample,
 *   so it is a single multiplication in both data types.
 *
 ****************************************************************************/

static inline sensor_data_t
iis3dwb10is_accel(FAR const struct iis3dwb10is_dev_s *dev, int32_t raw)
{
#ifdef CONFIG_SENSORS_USE_B16
  return ((int64_t)raw * dev->scale + (1 << 15)) >> 16;
#else
  return raw * dev->scale;
#endif
}

/****************************************************************************
 * Name: iis3dwb10is_temp
 *
 * Description:
 *   Convert an OUT_TEMP value to degrees Celsius (Table 4).
 *
 ****************************************************************************/

static sensor_data_t iis3dwb10is_temp(int16_t raw)
{
#ifdef CONFIG_SENSORS_USE_B16
  return div_round_closest((int64_t)raw * 65536, IIS3DWB10IS_TEMP_SENS);
#else
  return (float)raw / IIS3DWB10IS_TEMP_SENS;
#endif
}

/****************************************************************************
 * Name: iis3dwb10is_set_scale
 *
 * Description:
 *   Compute the conversion factor of the current full scale.
 *
 ****************************************************************************/

static void iis3dwb10is_set_scale(FAR struct iis3dwb10is_dev_s *dev)
{
  uint32_t fs = g_iis3dwb10is_fs[dev->fs];

#ifdef CONFIG_SENSORS_USE_B16
  /* fs * g / 2^19 * 2^32 = fs * g * 2^13 */

  dev->scale = ((uint64_t)fs * IIS3DWB10IS_G_UMS2 * 8192 + 500000) /
               1000000;
#else
  dev->scale = fs * IIS3DWB10IS_G / IIS3DWB10IS_LSB_FS;
#endif
}

/****************************************************************************
 * Name: iis3dwb10is_set_period
 *
 * Description:
 *   Compute the real sample period of the current output data rate from
 *   the trimmed ODR error (§7.42): ODR = nominal * (1 + FINE / 12800).
 *
 ****************************************************************************/

static void iis3dwb10is_set_period(FAR struct iis3dwb10is_dev_s *dev)
{
  uint64_t den = IIS3DWB10IS_FREQ_FINE_DIV + dev->freq_fine;

  dev->period = ((uint64_t)g_iis3dwb10is_odr[dev->odr].period *
                 IIS3DWB10IS_FREQ_FINE_DIV + den / 2) / den;
}

/****************************************************************************
 * Name: iis3dwb10is_lpf1
 *
 * Description:
 *   LPF1_CFG value for the current configuration (Table 10, Table 63).
 *
 ****************************************************************************/

static uint8_t iis3dwb10is_lpf1(FAR const struct iis3dwb10is_dev_s *dev)
{
  if (dev->lpf1 == IIS3DWB10IS_LPF1_AUTO)
    {
      return ST_CTRL_LPF1_AUTO;
    }

  return MAX(dev->lpf1 - 1, g_iis3dwb10is_odr[dev->odr].lpf1);
}

/****************************************************************************
 * Name: iis3dwb10is_set_watermark
 *
 * Description:
 *   Derive the FIFO watermark from the batch latency and program it, and
 *   derive the wake-up timeout of the worker.
 *
 *   Without batching the watermark is the Kconfig default.  The watermark
 *   is never larger than half of the FIFO nor than half of the uORB
 *   buffer.  A wake-up reads the whole FIFO level, which can exceed the
 *   watermark when the thread is late.
 *
 ****************************************************************************/

static void iis3dwb10is_set_watermark(FAR struct iis3dwb10is_dev_s *dev)
{
  uint32_t maxwtm = MIN(IIS3DWB10IS_WTM_MAX, dev->lower.nbuffer / 2);
  uint32_t wtm = CONFIG_SENSORS_IIS3DWB10IS_FIFO_WATERMARK;
  uint32_t batch;
  uint32_t fill;
  uint8_t regs[2];

  if (dev->latency != 0)
    {
      wtm = (uint64_t)dev->latency * NSEC_PER_USEC / dev->period;
      wtm = MAX(wtm, CONFIG_SENSORS_IIS3DWB10IS_FIFO_WATERMARK);
    }

  wtm      = CLAMP(wtm, 1, maxwtm);
  dev->wtm = wtm;

  regs[0] = wtm & 0xff;
  regs[1] = (wtm >> 8) & FIFO_CTRL2_WTM_MASK;
  iis3dwb10is_write(dev, IIS3DWB10IS_FIFO_CTRL1, regs, 2);

  /* Polling: read one watermark per wake-up.  Interrupt: the timeout only
   * recovers from a lost edge, before the FIFO fills up.
   */

  batch = (uint64_t)wtm * dev->period / NSEC_PER_USEC;
  if (dev->polled)
    {
      dev->timeout = MAX(USEC2TICK(batch), 1);
    }
  else
    {
      fill = (uint64_t)(IIS3DWB10IS_FIFO_SLOTS - wtm) * dev->period /
             NSEC_PER_USEC;
      dev->timeout = USEC2TICK(MAX(fill / 2, batch)) + 1;
    }
}

/****************************************************************************
 * Name: iis3dwb10is_start
 *
 * Description:
 *   Start sampling: restart the FIFO in continuous mode and set the output
 *   data rate (§4.3.1, §4.4, §4.8.6).  The device must be idle.
 *
 ****************************************************************************/

static void iis3dwb10is_start(FAR struct iis3dwb10is_dev_s *dev)
{
  /* A FIFO mode change goes through bypass mode, which empties it */

  iis3dwb10is_putreg(dev, IIS3DWB10IS_FIFO_CTRL3,
                     FIFO_CTRL3_XL_BATCH | FIFO_CTRL3_BYPASS);
  iis3dwb10is_putreg(dev, IIS3DWB10IS_FIFO_CTRL3,
                     FIFO_CTRL3_XL_BATCH | FIFO_CTRL3_CONTINUOUS);

  iis3dwb10is_putreg(dev, IIS3DWB10IS_ST_CTRL,
                     iis3dwb10is_lpf1(dev) << ST_CTRL_LPF1_SHIFT);

  /* BURST_CFG = 0 selects continuous mode, then the ODR starts it */

  iis3dwb10is_putreg(dev, IIS3DWB10IS_CTRL1,
                     g_iis3dwb10is_odr[dev->odr].odr);

  dev->ts_valid = false;
  dev->epoch++;
}

/****************************************************************************
 * Name: iis3dwb10is_stop
 *
 * Description:
 *   Stop sampling and empty the FIFO.  A new ODR can be set when this
 *   returns (§4.3.1).
 *
 ****************************************************************************/

static void iis3dwb10is_stop(FAR struct iis3dwb10is_dev_s *dev)
{
  iis3dwb10is_putreg(dev, IIS3DWB10IS_CTRL1, CTRL1_IDLE);
  up_udelay(IIS3DWB10IS_IDLE_US);
  iis3dwb10is_putreg(dev, IIS3DWB10IS_FIFO_CTRL3,
                     FIFO_CTRL3_XL_BATCH | FIFO_CTRL3_BYPASS);
  dev->epoch++;
}

/****************************************************************************
 * Name: iis3dwb10is_warn
 *
 * Description:
 *   Rate limit the warnings of the worker thread.
 *
 ****************************************************************************/

static bool iis3dwb10is_warn(FAR struct iis3dwb10is_dev_s *dev,
                             uint64_t now)
{
  if (now < dev->warn_next)
    {
      return false;
    }

  dev->warn_next = now + IIS3DWB10IS_WARN_US;
  return true;
}

/****************************************************************************
 * Name: iis3dwb10is_update_temp
 *
 * Description:
 *   Read the temperature when a new value is available, at most every
 *   IIS3DWB10IS_TEMP_PERIOD_US.  It is not batched in the FIFO, so that
 *   the FIFO only holds accelerometer samples.
 *
 ****************************************************************************/

static void iis3dwb10is_update_temp(FAR struct iis3dwb10is_dev_s *dev,
                                    uint64_t now)
{
  uint8_t buf[2];

  if (now < dev->temp_next ||
      (iis3dwb10is_getreg(dev, IIS3DWB10IS_STATUS_REG) & STATUS_TDA) == 0)
    {
      return;
    }

  iis3dwb10is_read(dev, IIS3DWB10IS_OUT_TEMP_L, buf, 2);
  dev->temperature = iis3dwb10is_temp((int16_t)(buf[0] | (buf[1] << 8)));
  dev->temp_next   = now + IIS3DWB10IS_TEMP_PERIOD_US;
}

/****************************************************************************
 * Name: iis3dwb10is_timestamp
 *
 * Description:
 *   Prepare the timestamps of the 'level' samples found in the FIFO at
 *   host time 'now' (us).  The newest sample was taken at most one sample
 *   period before 'now'.
 *
 *   Within a run, samples are counted at the calibrated period so that
 *   they stay evenly spaced even with a coarse system clock, and the count
 *   is steered toward the host clock by at most 1/256 of a period per
 *   sample.  The count restarts from the host clock after a start, an
 *   overrun, or an error above IIS3DWB10IS_TS_RESYNC_NS.
 *
 ****************************************************************************/

static void iis3dwb10is_timestamp(FAR struct iis3dwb10is_dev_s *dev,
                                  uint64_t now, uint32_t level)
{
  int64_t first;
  int64_t err;
  int64_t adj;
  int64_t lim;

  first = (int64_t)(now * NSEC_PER_USEC) -
          (int64_t)(level - 1) * dev->period;
  first = MAX(first, 0);

  dev->ts_step = dev->period;
  err = first - (int64_t)dev->ts_next;

  if (!dev->ts_valid || err > IIS3DWB10IS_TS_RESYNC_NS ||
      err < -IIS3DWB10IS_TS_RESYNC_NS)
    {
      dev->ts_next  = first;
      dev->ts_valid = true;
      return;
    }

  lim = (int64_t)level * dev->period / IIS3DWB10IS_TS_SLEW;
  adj = err / IIS3DWB10IS_TS_GAIN;
  adj = CLAMP(adj, -lim, lim);

  dev->ts_step = dev->period + adj / level;
}

/****************************************************************************
 * Name: iis3dwb10is_convert
 *
 * Description:
 *   Convert 'nrows' FIFO rows of dev->raw into dev->events.  Rows that do
 *   not hold accelerometer data are skipped: empty rows are expected when
 *   the FIFO was restarted while it was being read.
 *
 * Returned Value:
 *   The number of events written.
 *
 ****************************************************************************/

static int iis3dwb10is_convert(FAR struct iis3dwb10is_dev_s *dev,
                               int nrows)
{
  FAR const uint8_t *row = dev->raw;
  FAR struct sensor_accel *event = dev->events;
  int i;

  for (i = 0; i < nrows; i++, row += IIS3DWB10IS_FIFO_ROW)
    {
      if (row[0] != IIS3DWB10IS_TAG_XL)
        {
          if (row[0] != IIS3DWB10IS_TAG_EMPTY)
            {
              dev->badtags++;
            }

          continue;
        }

      event->timestamp   = dev->ts_next / NSEC_PER_USEC;
      event->x           = iis3dwb10is_accel(dev,
                                             iis3dwb10is_raw20(&row[1]));
      event->y           = iis3dwb10is_accel(dev,
                                             iis3dwb10is_raw20(&row[4]));
      event->z           = iis3dwb10is_accel(dev,
                                             iis3dwb10is_raw20(&row[7]));
      event->temperature = dev->temperature;
      event->status      = 0;

      dev->ts_next += dev->ts_step;
      event++;
    }

  return event - dev->events;
}

/****************************************************************************
 * Name: iis3dwb10is_drain
 *
 * Description:
 *   Read the FIFO and push its samples.  The FIFO is read again while it
 *   still holds a watermark, so that the watermark interrupt, which is a
 *   level, goes low and the next one raises a new edge.
 *
 *   push_event() takes the upper-half lock, and the upper half calls
 *   activate() with that lock held, so dev->lock is never held across
 *   push_event().
 *
 * Returned Value:
 *   True if the FIFO may still hold a watermark: no new edge comes then,
 *   so the caller must read it again without waiting.  False after an
 *   overrun, so that a bus too slow for the data rate does not keep the
 *   thread from sleeping.
 *
 ****************************************************************************/

static bool iis3dwb10is_drain(FAR struct iis3dwb10is_dev_s *dev)
{
  uint8_t status[2];
  uint32_t pushed = 0;
  uint32_t level;
  uint64_t now;
  uint32_t epoch;
  bool complete;
  bool overrun = false;
  bool more;
  int count;
  int pass;
  int n;

  nxmutex_lock(&dev->lock);

  for (pass = 0; dev->enabled && pass < IIS3DWB10IS_MAX_PASSES; pass++)
    {
      now = sensor_get_timestamp();
      iis3dwb10is_read(dev, IIS3DWB10IS_FIFO_STATUS1, status, 2);
      level = status[0] | ((status[1] & FIFO_STATUS2_DIFF_MASK) << 8);

      if ((status[1] & FIFO_STATUS2_OVR_IA) != 0)
        {
          /* Samples were lost: restart the timestamps from the clock */

          dev->overruns++;
          dev->ts_valid = false;
          overrun       = true;
          if (iis3dwb10is_warn(dev, now))
            {
              snwarn("WARNING: FIFO overrun (%" PRIu32 " in total)\n",
                     dev->overruns);
            }
        }

      if (level == 0 || (pass > 0 && level < dev->wtm))
        {
          break;
        }

      level = MIN(level, IIS3DWB10IS_FIFO_SLOTS);
      iis3dwb10is_update_temp(dev, now);
      iis3dwb10is_timestamp(dev, now, level);
      epoch = dev->epoch;

      /* The lock is released to push: stop if the FIFO was restarted */

      while (level > 0 && dev->enabled && dev->epoch == epoch)
        {
          /* FIFO rows are read in one burst: the address wraps from
           * FIFO_DATA_OUT_D8 back to FIFO_DATA_OUT_TAG, as ST's reference
           * driver relies on.
           */

          n = MIN(level, CONFIG_SENSORS_IIS3DWB10IS_BURST_SAMPLES);
          iis3dwb10is_read(dev, IIS3DWB10IS_FIFO_DATA_OUT_TAG, dev->raw,
                           n * IIS3DWB10IS_FIFO_ROW);
          level -= n;

          count = iis3dwb10is_convert(dev, n);
          if (count > 0)
            {
              nxmutex_unlock(&dev->lock);
              dev->lower.push_event(dev->lower.priv, dev->events,
                                    count * sizeof(struct sensor_accel));
              nxmutex_lock(&dev->lock);
              pushed += count;
            }
        }
    }

  more = dev->enabled && !overrun && pass == IIS3DWB10IS_MAX_PASSES;

  /* Readers run at a lower priority, so the upper half overwrites the
   * oldest samples of a wake-up that does not fit in its buffer.
   */

  now = sensor_get_timestamp();
  if (pushed > dev->lower.nbuffer && iis3dwb10is_warn(dev, now))
    {
      snwarn("WARNING: %" PRIu32 " samples in one read, uORB buffer holds "
             "%" PRIu32 "\n", pushed, dev->lower.nbuffer);
    }

  if (dev->badtags != 0)
    {
      if (iis3dwb10is_warn(dev, now))
        {
          snwarn("WARNING: %" PRIu32 " unexpected FIFO tags\n",
                 dev->badtags);
          dev->badtags = 0;
        }
    }

  /* The upper half marks a flush as pending only after flush() returns,
   * so the completion is pushed one wake-up after the FIFO was drained
   * for it, never on the same one.
   */

  complete      = dev->flushed;
  dev->flushed  = dev->flush;
  dev->flush    = false;
  nxmutex_unlock(&dev->lock);

  if (complete)
    {
      dev->lower.push_event(dev->lower.priv, NULL, 0);
    }

  return more;
}

/****************************************************************************
 * Name: iis3dwb10is_thread
 *
 * Description:
 *   Worker thread: wait for the watermark interrupt, or for the polling
 *   period, then read the FIFO.
 *
 ****************************************************************************/

static int iis3dwb10is_thread(int argc, FAR char **argv)
{
  FAR struct iis3dwb10is_dev_s *dev =
    (FAR struct iis3dwb10is_dev_s *)((uintptr_t)strtoul(argv[1], NULL, 16));
  clock_t timeout;
  bool enabled;
  bool more = false;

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
      else if (!more)
        {
          nxsem_tickwait_uninterruptible(&dev->wake, timeout);
        }

      more = iis3dwb10is_drain(dev);
    }

  return OK;
}

/****************************************************************************
 * Name: iis3dwb10is_interrupt
 ****************************************************************************/

static int iis3dwb10is_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct iis3dwb10is_dev_s *dev = arg;
  int semcount;

  /* Do not count edges: one pending wake-up reads the whole FIFO */

  if (nxsem_get_value(&dev->wake, &semcount) == OK && semcount < 1)
    {
      nxsem_post(&dev->wake);
    }

  return OK;
}

/****************************************************************************
 * Name: iis3dwb10is_read_xl
 *
 * Description:
 *   Average IIS3DWB10IS_ST_SAMPLES fresh samples from the output registers,
 *   after one sample is discarded.  Used by the self-test.
 *
 ****************************************************************************/

static int iis3dwb10is_read_xl(FAR struct iis3dwb10is_dev_s *dev,
                               FAR int32_t *avg)
{
  uint8_t buf[12];
  int32_t sum[3] =
    {
      0
    };

  int tries;
  int i;
  int j;

  for (i = 0; i <= IIS3DWB10IS_ST_SAMPLES; i++)
    {
      for (tries = 0; tries < IIS3DWB10IS_ST_XLDA_TRIES; tries++)
        {
          if ((iis3dwb10is_getreg(dev, IIS3DWB10IS_STATUS_REG) &
               STATUS_XLDA) != 0)
            {
              break;
            }

          up_udelay(50);
        }

      if (tries == IIS3DWB10IS_ST_XLDA_TRIES)
        {
          return -ETIMEDOUT;
        }

      /* OUTX, OUTY and OUTZ: 32-bit registers, 20-bit values (§7.29) */

      iis3dwb10is_read(dev, IIS3DWB10IS_OUTX_L, buf, sizeof(buf));
      if (i == 0)
        {
          continue;
        }

      for (j = 0; j < 3; j++)
        {
          sum[j] += iis3dwb10is_raw20(&buf[4 * j]);
        }
    }

  for (j = 0; j < 3; j++)
    {
      avg[j] = sum[j] / IIS3DWB10IS_ST_SAMPLES;
    }

  return OK;
}

/****************************************************************************
 * Name: iis3dwb10is_check_st
 *
 * Description:
 *   Check the self-test output change of each axis against Table 2.  The
 *   device runs at +/-50 g, where 1 g is 2^19 / 50 LSB.
 *
 ****************************************************************************/

static int iis3dwb10is_check_st(FAR const int32_t *nost,
                                FAR const int32_t *st, bool negative)
{
  static const uint8_t limits[3][2] =
    {
      {
        IIS3DWB10IS_ST_XY_MIN, IIS3DWB10IS_ST_XY_MAX
      },
      {
        IIS3DWB10IS_ST_XY_MIN, IIS3DWB10IS_ST_XY_MAX
      },
      {
        IIS3DWB10IS_ST_Z_MIN, IIS3DWB10IS_ST_Z_MAX
      }
    };

  int32_t delta;
  int ret = OK;
  int i;

  for (i = 0; i < 3; i++)
    {
      /* In mg, to compare with the limits */

      delta = llabs(st[i] - nost[i]) * 50 * 1000 / IIS3DWB10IS_LSB_FS;
      if (delta < limits[i][0] * 1000 || delta > limits[i][1] * 1000)
        {
          snerr("ERROR: self-test (%s) axis %d: %" PRId32 " mg, "
                "limits %d..%d g\n", negative ? "negative" : "positive",
                i, delta, limits[i][0], limits[i][1]);
          ret = -EIO;
        }
      else
        {
          sninfo("self-test (%s) axis %d: %" PRId32 " mg\n",
                 negative ? "negative" : "positive", i, delta);
        }
    }

  return ret;
}

/****************************************************************************
 * Name: iis3dwb10is_activate
 ****************************************************************************/

static int iis3dwb10is_activate(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep, bool enable)
{
  FAR struct iis3dwb10is_dev_s *dev = (FAR struct iis3dwb10is_dev_s *)lower;

  nxmutex_lock(&dev->lock);

  if (enable && !dev->enabled)
    {
      iis3dwb10is_start(dev);
      dev->enabled = true;
      dev->flush   = false;
      dev->flushed = false;

      /* Let the worker leave its untimed wait */

      nxsem_post(&dev->wake);
    }
  else if (!enable && dev->enabled)
    {
      iis3dwb10is_stop(dev);
      dev->enabled = false;
    }

  nxmutex_unlock(&dev->lock);
  return OK;
}

/****************************************************************************
 * Name: iis3dwb10is_set_interval
 *
 * Description:
 *   Select the slowest output data rate whose period is not longer than
 *   *period_us.  The period of 80 kHz, 12.5 us, is reported as 13 us.
 *   Changing the rate while sampling restarts the FIFO, so the samples
 *   not read yet are lost.
 *
 ****************************************************************************/

static int iis3dwb10is_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                    FAR struct file *filep,
                                    FAR uint32_t *period_us)
{
  FAR struct iis3dwb10is_dev_s *dev = (FAR struct iis3dwb10is_dev_s *)lower;
  uint64_t period = (uint64_t)*period_us * NSEC_PER_USEC;
  int odr;

  for (odr = nitems(g_iis3dwb10is_odr) - 1; odr > 0; odr--)
    {
      if (g_iis3dwb10is_odr[odr].period <= period)
        {
          break;
        }
    }

  *period_us = div_round_up(g_iis3dwb10is_odr[odr].period, NSEC_PER_USEC);

  nxmutex_lock(&dev->lock);

  if (odr != dev->odr)
    {
      if (dev->enabled)
        {
          iis3dwb10is_stop(dev);
        }

      dev->odr = odr;
      iis3dwb10is_set_period(dev);
      iis3dwb10is_set_watermark(dev);

      if (dev->enabled)
        {
          iis3dwb10is_start(dev);
        }
    }

  nxmutex_unlock(&dev->lock);
  return OK;
}

/****************************************************************************
 * Name: iis3dwb10is_batch
 *
 * Description:
 *   Set the FIFO watermark from the maximum report latency.  The FIFO
 *   keeps running, so no sample is lost.
 *
 ****************************************************************************/

static int iis3dwb10is_batch(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep,
                             FAR uint32_t *latency_us)
{
  FAR struct iis3dwb10is_dev_s *dev = (FAR struct iis3dwb10is_dev_s *)lower;

  nxmutex_lock(&dev->lock);

  dev->latency = *latency_us;
  iis3dwb10is_set_watermark(dev);

  if (*latency_us != 0)
    {
      *latency_us = (uint64_t)dev->wtm * dev->period / NSEC_PER_USEC;
    }

  nxmutex_unlock(&dev->lock);
  return OK;
}

/****************************************************************************
 * Name: iis3dwb10is_flush
 *
 * Description:
 *   Ask the worker to read the FIFO now.  The completion event is pushed
 *   by the worker on a later wake-up.
 *
 ****************************************************************************/

static int iis3dwb10is_flush(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep)
{
  FAR struct iis3dwb10is_dev_s *dev = (FAR struct iis3dwb10is_dev_s *)lower;
  int ret = OK;

  nxmutex_lock(&dev->lock);

  if (dev->enabled)
    {
      dev->flush = true;
      nxsem_post(&dev->wake);
    }
  else
    {
      ret = -EINVAL;
    }

  nxmutex_unlock(&dev->lock);
  return ret;
}

/****************************************************************************
 * Name: iis3dwb10is_selftest
 *
 * Description:
 *   Run the self-test with both signs (Table 2, ST_CTRL).  The sensor must
 *   be still.  Sampling pauses for about 100 ms and the FIFO restarts.
 *   'arg' is not used.
 *
 ****************************************************************************/

static int iis3dwb10is_selftest(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep, unsigned long arg)
{
  FAR struct iis3dwb10is_dev_s *dev = (FAR struct iis3dwb10is_dev_s *)lower;
  const uint8_t lpf1 = ST_CTRL_LPF1_AUTO << ST_CTRL_LPF1_SHIFT;
  int32_t nost[3];
  int32_t st[3];
  int ret;
  int sign;

  nxmutex_lock(&dev->lock);

  if (dev->enabled)
    {
      iis3dwb10is_stop(dev);
    }

  /* +/-50 g at 2.5 kHz, as in ST's self-test procedure */

  iis3dwb10is_putreg(dev, IIS3DWB10IS_CTRL2,
                     IIS3DWB10IS_FS_50G << CTRL2_FS_SHIFT);
  iis3dwb10is_putreg(dev, IIS3DWB10IS_ST_CTRL, lpf1);
  iis3dwb10is_putreg(dev, IIS3DWB10IS_CTRL1,
                     g_iis3dwb10is_odr[nitems(g_iis3dwb10is_odr) - 1].odr);
  nxsched_usleep(IIS3DWB10IS_ST_SETTLE_US);

  ret = iis3dwb10is_read_xl(dev, nost);

  for (sign = 0; ret == OK && sign < 2; sign++)
    {
      iis3dwb10is_putreg(dev, IIS3DWB10IS_ST_CTRL,
                         lpf1 | ST_CTRL_ST_EN |
                         (sign ? ST_CTRL_ST_SIGN : 0));
      nxsched_usleep(IIS3DWB10IS_ST_SETTLE_US);

      ret = iis3dwb10is_read_xl(dev, st);
      if (ret == OK)
        {
          ret = iis3dwb10is_check_st(nost, st, sign != 0);
        }
    }

  if (ret == -ETIMEDOUT)
    {
      snerr("ERROR: no data during the self-test\n");
    }

  /* Restore the configuration */

  iis3dwb10is_putreg(dev, IIS3DWB10IS_ST_CTRL,
                     iis3dwb10is_lpf1(dev) << ST_CTRL_LPF1_SHIFT);
  iis3dwb10is_stop(dev);
  iis3dwb10is_putreg(dev, IIS3DWB10IS_CTRL2, dev->fs << CTRL2_FS_SHIFT);

  if (dev->enabled)
    {
      iis3dwb10is_start(dev);
    }

  nxmutex_unlock(&dev->lock);
  return ret;
}

/****************************************************************************
 * Name: iis3dwb10is_get_info
 ****************************************************************************/

static int iis3dwb10is_get_info(FAR struct sensor_lowerhalf_s *lower,
                                FAR struct file *filep,
                                FAR struct sensor_device_info_s *info)
{
  FAR struct iis3dwb10is_dev_s *dev = (FAR struct iis3dwb10is_dev_s *)lower;
  const int last = nitems(g_iis3dwb10is_odr) - 1;

  nxmutex_lock(&dev->lock);

  memset(info, 0, sizeof(*info));
  info->version    = IIS3DWB10IS_INFO_VERSION;
  info->power      = sensor_data_divi(
                       sensor_data_itof(IIS3DWB10IS_POWER), 10);
  info->max_range  = iis3dwb10is_accel(dev, IIS3DWB10IS_LSB_FS - 1);
  info->resolution = iis3dwb10is_accel(dev, 1);
  info->min_delay  = div_round_up(g_iis3dwb10is_odr[0].period,
                                  NSEC_PER_USEC);
  info->max_delay  = g_iis3dwb10is_odr[last].period / NSEC_PER_USEC;
  info->fifo_reserved_event_count = IIS3DWB10IS_FIFO_SLOTS;
  info->fifo_max_event_count      = IIS3DWB10IS_FIFO_SLOTS;
  strlcpy(info->name, "IIS3DWB10IS", sizeof(info->name));
  strlcpy(info->vendor, "STMicroelectronics", sizeof(info->vendor));

  nxmutex_unlock(&dev->lock);
  return OK;
}

/****************************************************************************
 * Name: iis3dwb10is_control
 ****************************************************************************/

static int iis3dwb10is_control(FAR struct sensor_lowerhalf_s *lower,
                               FAR struct file *filep, int cmd,
                               unsigned long arg)
{
  FAR struct iis3dwb10is_dev_s *dev = (FAR struct iis3dwb10is_dev_s *)lower;
  FAR uint8_t *id;
  size_t fs;
  int ret = OK;

  nxmutex_lock(&dev->lock);

  switch (cmd)
    {
      /* Arg: uint8_t *, receives WHO_AM_I */

      case SNIOC_WHO_AM_I:
        id = (FAR uint8_t *)(uintptr_t)arg;
        if (id == NULL)
          {
            ret = -EINVAL;
            break;
          }

        *id = iis3dwb10is_getreg(dev, IIS3DWB10IS_WHO_AM_I);
        break;

      /* Arg: full scale in g by value: 50, 100 or 200.  Changing it while
       * sampling restarts the FIFO.
       */

      case SNIOC_SETFULLSCALE:
        for (fs = 0; fs < nitems(g_iis3dwb10is_fs); fs++)
          {
            if (g_iis3dwb10is_fs[fs] == arg)
              {
                break;
              }
          }

        if (fs == nitems(g_iis3dwb10is_fs))
          {
            ret = -EINVAL;
            break;
          }

        if (fs == dev->fs)
          {
            break;
          }

        if (dev->enabled)
          {
            iis3dwb10is_stop(dev);
          }

        dev->fs = fs;
        iis3dwb10is_set_scale(dev);
        iis3dwb10is_putreg(dev, IIS3DWB10IS_CTRL2,
                           dev->fs << CTRL2_FS_SHIFT);

        if (dev->enabled)
          {
            iis3dwb10is_start(dev);
          }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  nxmutex_unlock(&dev->lock);
  return ret;
}

/****************************************************************************
 * Name: iis3dwb10is_reset
 *
 * Description:
 *   Software power-on reset, as in ST's reference driver: go idle, wait
 *   for the ISPU core to sleep, then set SW_POR.
 *
 ****************************************************************************/

static int iis3dwb10is_reset(FAR struct iis3dwb10is_dev_s *dev)
{
  int tries;

  iis3dwb10is_putreg(dev, IIS3DWB10IS_CTRL1, CTRL1_IDLE);

  for (tries = 0; tries < IIS3DWB10IS_SLEEP_TRIES; tries++)
    {
      if ((iis3dwb10is_getreg(dev, IIS3DWB10IS_DEVICE_STATUS) &
           DEVICE_STATUS_ISPU_SLEEP) != 0)
        {
          break;
        }

      nxsched_usleep(1000);
    }

  if (tries == IIS3DWB10IS_SLEEP_TRIES)
    {
      snerr("ERROR: ISPU core does not sleep\n");
      return -ETIMEDOUT;
    }

  nxsched_usleep(1000);
  iis3dwb10is_putreg(dev, IIS3DWB10IS_RAM_ACCESS, RAM_ACCESS_SW_POR);
  nxsched_usleep(IIS3DWB10IS_POR_US);

  return OK;
}

/****************************************************************************
 * Name: iis3dwb10is_init
 *
 * Description:
 *   Check, reset and configure the device (§4.4).  It is left idle.
 *
 ****************************************************************************/

static int iis3dwb10is_init(FAR struct iis3dwb10is_dev_s *dev)
{
  uint8_t id;
  uint8_t val;
  int ret;

  nxsched_usleep(IIS3DWB10IS_BOOT_US);

  id = iis3dwb10is_getreg(dev, IIS3DWB10IS_WHO_AM_I);
  if (id != IIS3DWB10IS_WHO_AM_I_VALUE)
    {
      snerr("ERROR: WHO_AM_I is 0x%02x, expected 0x%02x\n", id,
            IIS3DWB10IS_WHO_AM_I_VALUE);
      return -ENODEV;
    }

  ret = iis3dwb10is_reset(dev);
  if (ret < 0)
    {
      return ret;
    }

  id = iis3dwb10is_getreg(dev, IIS3DWB10IS_WHO_AM_I);
  if (id != IIS3DWB10IS_WHO_AM_I_VALUE)
    {
      snerr("ERROR: no answer after reset\n");
      return -ENODEV;
    }

  /* INT pins push-pull (the reset value is open drain), I3C off */

  iis3dwb10is_putreg(dev, IIS3DWB10IS_IF_CFG, IF_CFG_I3C_DISABLE |
                     (dev->int_low ? IF_CFG_INT_ACTIVE_LOW : 0));

  /* FIFO_EN is set while idle, at least 1.5 ms before an ODR */

  iis3dwb10is_putreg(dev, IIS3DWB10IS_CTRL3,
                     CTRL3_BDU | CTRL3_FIFO_EN | CTRL3_IF_INC);
  up_udelay(IIS3DWB10IS_FIFO_EN_US);

  iis3dwb10is_putreg(dev, IIS3DWB10IS_CTRL2, dev->fs << CTRL2_FS_SHIFT);
  iis3dwb10is_putreg(dev, IIS3DWB10IS_ST_CTRL,
                     iis3dwb10is_lpf1(dev) << ST_CTRL_LPF1_SHIFT);
  iis3dwb10is_putreg(dev, IIS3DWB10IS_FIFO_CTRL3,
                     FIFO_CTRL3_XL_BATCH | FIFO_CTRL3_BYPASS);

  if (!dev->polled)
    {
      iis3dwb10is_putreg(dev, dev->int_pin == IIS3DWB10IS_INT2 ?
                         IIS3DWB10IS_INT_CTRL3 : IIS3DWB10IS_INT_CTRL2,
                         INT_CTRL_FIFO_TH);
    }

  /* INTERNAL_FREQ_FINE is only valid when TPF is not zero (§7.42) */

  val = iis3dwb10is_getreg(dev, IIS3DWB10IS_TPF);
  if ((val & TPF_MASK) != 0)
    {
      dev->freq_fine = (int8_t)iis3dwb10is_getreg(dev,
                                                  IIS3DWB10IS_INTERNAL_FREQ);
    }

  iis3dwb10is_set_scale(dev);
  iis3dwb10is_set_period(dev);
  iis3dwb10is_set_watermark(dev);

  sninfo("IIS3DWB10IS %d: ODR error %d/12800, period %" PRIu32 " ns\n",
         dev->devno, dev->freq_fine, dev->period);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iis3dwb10is_register
 *
 * Description:
 *   Register the ST IIS3DWB10IS vibration sensor as the uORB topic
 *   sensor_accel<devno>.  The chip select used is
 *   SPIDEV_ACCELEROMETER(devno).
 *
 * Input Parameters:
 *   devno  - Instance number of the uORB topic and of the chip select.
 *   spi    - An instance of the SPI interface to use to communicate with
 *            the IIS3DWB10IS.
 *   config - Platform data, copied by the driver.  NULL selects polling,
 *            +/-50 g and LPF1 following the output data rate.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int iis3dwb10is_register(int devno, FAR struct spi_dev_s *spi,
                         FAR const struct iis3dwb10is_config_s *config)
{
  FAR struct iis3dwb10is_dev_s *dev;
  FAR char *argv[2];
  char arg1[32];
  int ret;

  DEBUGASSERT(spi != NULL);

  if (config != NULL &&
      (config->int_pin > IIS3DWB10IS_INT2 ||
       config->fs > IIS3DWB10IS_FS_200G ||
       config->lpf1 > IIS3DWB10IS_LPF1_2560HZ))
    {
      return -EINVAL;
    }

  dev = kmm_zalloc(sizeof(struct iis3dwb10is_dev_s));
  if (dev == NULL)
    {
      return -ENOMEM;
    }

  dev->spi         = spi;
  dev->devno       = devno;
  dev->polled      = true;
  dev->odr         = IIS3DWB10IS_ODR_DEFAULT;
  dev->temperature = IIS3DWB10IS_DATA_UNUSED;

  if (config != NULL)
    {
      dev->polled  = config->attach == NULL;
      dev->int_pin = config->int_pin;
      dev->int_low = config->int_active_low;
      dev->fs      = config->fs;
      dev->lpf1    = config->lpf1;
    }

  dev->lower.ops     = &g_iis3dwb10is_ops;
  dev->lower.type    = SENSOR_TYPE_ACCELEROMETER;
  dev->lower.nbuffer = CONFIG_SENSORS_IIS3DWB10IS_ORB_BUFSIZE;

  nxmutex_init(&dev->lock);
  nxsem_init(&dev->wake, 0, 0);

  ret = iis3dwb10is_init(dev);
  if (ret < 0)
    {
      goto err_dev;
    }

  ret = sensor_register(&dev->lower, devno);
  if (ret < 0)
    {
      snerr("ERROR: failed to register the sensor: %d\n", ret);
      goto err_dev;
    }

  snprintf(arg1, sizeof(arg1), "%p", dev);
  argv[0] = arg1;
  argv[1] = NULL;
  ret = kthread_create("iis3dwb10is", CONFIG_SENSORS_IIS3DWB10IS_PRIORITY,
                       CONFIG_SENSORS_IIS3DWB10IS_STACKSIZE,
                       iis3dwb10is_thread, argv);
  if (ret < 0)
    {
      snerr("ERROR: failed to create the worker thread: %d\n", ret);
      goto err_reg;
    }

  dev->pid = ret;

  /* Attach last: the handler must not outlive the device on errors */

  if (!dev->polled)
    {
      ret = config->attach(iis3dwb10is_interrupt, dev);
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
