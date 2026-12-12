/****************************************************************************
 * drivers/timers/pcf50605_rtc.c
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

#include <stdbool.h>
#include <stdint.h>
#include <time.h>
#include <errno.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/timers/pcf50605_rtc.h>

#ifdef CONFIG_RTC_PCF50605

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

/* This RTC implementation supports only date/time RTC hardware */

#ifndef CONFIG_RTC_DATETIME
#  error CONFIG_RTC_DATETIME must be set to use this driver
#endif

#ifdef CONFIG_RTC_HIRES
#  error CONFIG_RTC_HIRES must NOT be set with this driver
#endif

#define PCF50605_I2C_ADDRESS       0x08
#define PCF50605_I2C_FREQUENCY     400000

/* Register map.  The time and date registers are BCD, except the weekday,
 * which is a plain 0-6 count.
 */

#define PCF50605_RTCSC             0x0a  /* Seconds */
#define PCF50605_RTCMN             0x0b  /* Minutes */
#define PCF50605_RTCHR             0x0c  /* Hours, 24-hour count */
#define PCF50605_RTCWD             0x0d  /* Weekday */
#define PCF50605_RTCDT             0x0e  /* Day of the month */
#define PCF50605_RTCMT             0x0f  /* Month */
#define PCF50605_RTCYR             0x10  /* Year, two digits */

#define PCF50605_RTCSC_MASK        0x7f
#define PCF50605_RTCMN_MASK        0x7f
#define PCF50605_RTCHR_MASK        0x3f
#define PCF50605_RTCWD_MASK        0x07
#define PCF50605_RTCDT_MASK        0x3f
#define PCF50605_RTCMT_MASK        0x1f

/* Number of time/date registers, seconds through year */

#define PCF50605_TIME_NREGS        7

/* Attempts at a read or a write before a rollover is taken as a fault */

#define PCF50605_RTC_NTRIES        3

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* g_rtc_enabled is set true after the RTC has successfully initialized */

volatile bool g_rtc_enabled = false;

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The I2C bus of the PCF50605.  Only a single RTC is supported */

static FAR struct i2c_master_s *g_pcf50605_i2c;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rtc_bin2bcd
 *
 * Description:
 *   Convert a binary value in the range 0-99 to two BCD digits.
 *
 ****************************************************************************/

static uint8_t rtc_bin2bcd(int value)
{
  return (uint8_t)(((value / 10) << 4) | (value % 10));
}

/****************************************************************************
 * Name: rtc_bcd2bin
 *
 * Description:
 *   Convert two BCD digits to binary.
 *
 ****************************************************************************/

static int rtc_bcd2bin(uint8_t value)
{
  return ((value >> 4) * 10) + (value & 0x0f);
}

/****************************************************************************
 * Name: rtc_bcdvalid
 *
 * Description:
 *   Return true if both digits of a BCD value are 0-9.
 *
 ****************************************************************************/

static bool rtc_bcdvalid(uint8_t value)
{
  return (value & 0x0f) <= 9 && (value >> 4) <= 9;
}

/****************************************************************************
 * Name: pcf50605_read_reg
 *
 * Description:
 *   Read consecutive registers starting at regaddr.
 *
 * Input Parameters:
 *   regaddr - The first register to read
 *   buffer  - Where to return the register contents
 *   buflen  - The number of registers to read
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure.
 *
 ****************************************************************************/

static int pcf50605_read_reg(uint8_t regaddr, FAR uint8_t *buffer,
                             size_t buflen)
{
  struct i2c_msg_s msg[2];
  int ret;

  msg[0].frequency = PCF50605_I2C_FREQUENCY;
  msg[0].addr      = PCF50605_I2C_ADDRESS;
  msg[0].flags     = 0;
  msg[0].buffer    = &regaddr;
  msg[0].length    = 1;

  msg[1].frequency = PCF50605_I2C_FREQUENCY;
  msg[1].addr      = PCF50605_I2C_ADDRESS;
  msg[1].flags     = I2C_M_READ;
  msg[1].buffer    = buffer;
  msg[1].length    = buflen;

  ret = I2C_TRANSFER(g_pcf50605_i2c, msg, 2);
  if (ret < 0)
    {
      rtcerr("ERROR: I2C read of register 0x%02x failed: %d\n",
             regaddr, ret);
    }

  return ret;
}

/****************************************************************************
 * Name: pcf50605_write_reg
 *
 * Description:
 *   Write one register.
 *
 * Input Parameters:
 *   regaddr - The register to write
 *   regval  - The value to write
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure.
 *
 ****************************************************************************/

static int pcf50605_write_reg(uint8_t regaddr, uint8_t regval)
{
  struct i2c_msg_s msg;
  uint8_t txbuffer[2];
  int ret;

  txbuffer[0] = regaddr;
  txbuffer[1] = regval;

  msg.frequency = PCF50605_I2C_FREQUENCY;
  msg.addr      = PCF50605_I2C_ADDRESS;
  msg.flags     = 0;
  msg.buffer    = txbuffer;
  msg.length    = sizeof(txbuffer);

  ret = I2C_TRANSFER(g_pcf50605_i2c, &msg, 1);
  if (ret < 0)
    {
      rtcerr("ERROR: I2C write of register 0x%02x failed: %d\n",
             regaddr, ret);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pcf50605_rtc_initialize
 *
 * Description:
 *   Bind the RTC to an I2C bus and make it the system RTC.  Called once by
 *   board logic after the bus exists, for example from
 *   board_late_initialize().
 *
 * Input Parameters:
 *   i2c - The I2C bus the chip is attached to
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure
 *
 ****************************************************************************/

int pcf50605_rtc_initialize(FAR struct i2c_master_s *i2c)
{
  uint8_t seconds;
  int ret;

  DEBUGASSERT(i2c != NULL);

  g_pcf50605_i2c = i2c;

  /* Reading the seconds checks that the chip answers on the bus */

  ret = pcf50605_read_reg(PCF50605_RTCSC, &seconds, 1);
  if (ret < 0)
    {
      return ret;
    }

  g_rtc_enabled = true;
  return OK;
}

/****************************************************************************
 * Name: up_rtc_getdatetime
 *
 * Description:
 *   Get the current date and time from the date/time RTC.
 *   This interface is only supported by the date/time RTC hardware
 *   implementation.
 *   It is used to replace the system timer.  It is only used by the RTOS
 *   during initialization to set up the system time when CONFIG_RTC and
 *   CONFIG_RTC_DATETIME are selected (and CONFIG_RTC_HIRES is not).
 *
 * Input Parameters:
 *   tp - The location to return the time value.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure.  -EAGAIN means that
 *   the RTC has not been initialized yet (tp then holds the epoch).  -EIO
 *   means that the registers do not hold a time of day or a date.
 *
 ****************************************************************************/

int up_rtc_getdatetime(FAR struct tm *tp)
{
  uint8_t buffer[PCF50605_TIME_NREGS];
  uint8_t seconds;
  int ret;
  int i;

  /* If this function is called before the RTC has been initialized
   * (and it will be), then just return the data/time of the epoch,
   * 12:00 am, Jan 1, 1970.
   */

  if (!g_rtc_enabled)
    {
      tp->tm_sec  = 0;
      tp->tm_min  = 0;
      tp->tm_hour = 0;

      /* Jan 1, 1970 was a Thursday */

      tp->tm_wday = 4;
      tp->tm_mday = 1;
      tp->tm_mon  = 0;
      tp->tm_year = 70;
      return -EAGAIN;
    }

  /* The chip does not latch the counters during a read.  Read seconds
   * through year, then the seconds again to detect a rollover.
   */

  for (i = 0; ; i++)
    {
      if (i == PCF50605_RTC_NTRIES)
        {
          rtcerr("ERROR: the seconds went back at each read\n");
          return -EIO;
        }

      ret = pcf50605_read_reg(PCF50605_RTCSC, buffer, sizeof(buffer));
      if (ret < 0)
        {
          return ret;
        }

      ret = pcf50605_read_reg(PCF50605_RTCSC, &seconds, 1);
      if (ret < 0)
        {
          return ret;
        }

      if ((buffer[0] & PCF50605_RTCSC_MASK) <=
          (seconds & PCF50605_RTCSC_MASK))
        {
          break;
        }
    }

  buffer[0] &= PCF50605_RTCSC_MASK;
  buffer[1] &= PCF50605_RTCMN_MASK;
  buffer[2] &= PCF50605_RTCHR_MASK;
  buffer[4] &= PCF50605_RTCDT_MASK;
  buffer[5] &= PCF50605_RTCMT_MASK;

  if (!rtc_bcdvalid(buffer[0]) || !rtc_bcdvalid(buffer[1]) ||
      !rtc_bcdvalid(buffer[2]) || !rtc_bcdvalid(buffer[4]) ||
      !rtc_bcdvalid(buffer[5]) || !rtc_bcdvalid(buffer[6]))
    {
      rtcerr("ERROR: the time registers do not hold BCD digits\n");
      return -EIO;
    }

  tp->tm_sec  = rtc_bcd2bin(buffer[0]);
  tp->tm_min  = rtc_bcd2bin(buffer[1]);
  tp->tm_hour = rtc_bcd2bin(buffer[2]);
  tp->tm_mday = rtc_bcd2bin(buffer[4]);
  tp->tm_mon  = rtc_bcd2bin(buffer[5]) - 1;

  /* The chip holds two digits of year and treats every year divisible by
   * four as a leap year, which is correct for 2000-2099 only.  Years since
   * 1900 is therefore the register value plus 100.
   */

  tp->tm_year  = rtc_bcd2bin(buffer[6]) + 100;
  tp->tm_isdst = 0;

  if (tp->tm_sec > 59 || tp->tm_min > 59 || tp->tm_hour > 23 ||
      tp->tm_mday < 1 || tp->tm_mday > 31 ||
      tp->tm_mon < 0 || tp->tm_mon > 11)
    {
      rtcerr("ERROR: the time registers do not hold a date\n");
      return -EIO;
    }

  /* The weekday register counts on its own from what was last written to
   * it, so the weekday is taken from the date.
   */

  tp->tm_wday = clock_dayoftheweek(tp->tm_mday, tp->tm_mon + 1,
                                   tp->tm_year + 1900);
  return OK;
}

/****************************************************************************
 * Name: up_rtc_settime
 *
 * Description:
 *   Set the RTC to the provided time.  All RTC implementations must be able
 *   to set their time based on a standard timespec.
 *
 * Input Parameters:
 *   tp - the time to use
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure.  -EINVAL is returned
 *   for a date outside 2000-2099, which the chip cannot represent.
 *
 ****************************************************************************/

int up_rtc_settime(FAR const struct timespec *tp)
{
  uint8_t buffer[PCF50605_TIME_NREGS];
  struct tm newtm;
  uint8_t seconds;
  int ret;
  int i;
  int n;

  DEBUGASSERT(tp != NULL);

  /* If this function is called before the RTC has been initialized then
   * just return an error.
   */

  if (!g_rtc_enabled)
    {
      return -EAGAIN;
    }

  if (gmtime_r(&tp->tv_sec, &newtm) == NULL)
    {
      rtcerr("ERROR: gmtime_r failed\n");
      return -EINVAL;
    }

  if (newtm.tm_year < 100 || newtm.tm_year > 199)
    {
      rtcerr("ERROR: year %d is outside 2000-2099\n",
             newtm.tm_year + 1900);
      return -EINVAL;
    }

  buffer[0] = rtc_bin2bcd(newtm.tm_sec);
  buffer[1] = rtc_bin2bcd(newtm.tm_min);
  buffer[2] = rtc_bin2bcd(newtm.tm_hour);
  buffer[3] = newtm.tm_wday & PCF50605_RTCWD_MASK;
  buffer[4] = rtc_bin2bcd(newtm.tm_mday);
  buffer[5] = rtc_bin2bcd(newtm.tm_mon + 1);
  buffer[6] = rtc_bin2bcd(newtm.tm_year - 100);

  /* One register per message, because an I2C controller may limit the
   * length of a write.  The writes are repeated if the seconds count rolls
   * over to a smaller value while writing.
   */

  for (n = 0; n < PCF50605_RTC_NTRIES; n++)
    {
      for (i = 0; i < PCF50605_TIME_NREGS; i++)
        {
          ret = pcf50605_write_reg(PCF50605_RTCSC + i, buffer[i]);
          if (ret < 0)
            {
              return ret;
            }
        }

      ret = pcf50605_read_reg(PCF50605_RTCSC, &seconds, 1);
      if (ret < 0)
        {
          return ret;
        }

      if (buffer[0] <= (seconds & PCF50605_RTCSC_MASK))
        {
          return OK;
        }
    }

  rtcerr("ERROR: the seconds read back below the time written\n");
  return -EIO;
}

#endif /* CONFIG_RTC_PCF50605 */
