/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_rtc.c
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

#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include <errno.h>
#include <sys/param.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>

#include "arm_internal.h"
#include "gd32h7_rtc.h"
#include "hardware/gd32h7_exti.h"
#include "hardware/gd32h7_rtc.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_pmu.h"

#ifdef CONFIG_RTC

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RTC clock source and the prescalers that divide it to 1 Hz:
 * f / ((FACTOR_A + 1) * (FACTOR_S + 1)).  The largest asynchronous
 * prescaler draws the least power; the synchronous one sets the
 * resolution of the sub-second counter.
 */

#ifdef CONFIG_GD32H7_RTC_LXTAL
#  define RTC_BDCTL_RTCSRC     RCU_BDCTL_RTCSRC_LXTAL
#  define RTC_PSC_FACTOR_A     127   /* 32768 Hz / 128 = 256 Hz */
#  define RTC_PSC_FACTOR_S     255   /* 256 Hz / 256 = 1 Hz */
#else
#  define RTC_BDCTL_RTCSRC     RCU_BDCTL_RTCSRC_IRC32K
#  define RTC_PSC_FACTOR_A     99    /* 32000 Hz / 100 = 320 Hz */
#  define RTC_PSC_FACTOR_S     319   /* 320 Hz / 320 = 1 Hz */
#endif

/* Time limits, in milliseconds.  The LXTAL crystal may take a couple of
 * seconds to start; the RTC registers answer within a few RTC clocks.
 */

#define RTC_OSC_TIMEOUT_MS     5000
#define RTC_REG_TIMEOUT_MS     100

#ifdef CONFIG_RTC_ALARM
#  if CONFIG_RTC_NALARMS > GD32_RTC_NALARMS
#    error "The RTC has two alarms: CONFIG_RTC_NALARMS is too large"
#  endif
#endif

#define BCD2DEC(x)             ((((x) >> 4) * 10) + ((x) & 0x0f))
#define DEC2BCD(x)             ((((x) / 10) << 4) | ((x) % 10))

/****************************************************************************
 * Private Types
 ****************************************************************************/

#ifdef CONFIG_RTC_ALARM
struct rtc_alarm_s
{
  rtc_alarm_callback_t cb;  /* Called when the alarm expires, NULL if off */
  void *priv;               /* Argument of the callback */
  time_t time;              /* Expiration time */
};
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* g_rtc_enabled is set true after the RTC has successfully initialized */

volatile bool g_rtc_enabled = false;

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_RTC_ALARM
static struct rtc_alarm_s g_rtc_alarm[CONFIG_RTC_NALARMS];
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void rtc_unlock(void)
{
  putreg32(RTC_WPK_UNLOCK_KEY1, GD32H7_RTC_WPK);
  putreg32(RTC_WPK_UNLOCK_KEY2, GD32H7_RTC_WPK);
}

static void rtc_lock(void)
{
  putreg32(RTC_WPK_LOCK_KEY, GD32H7_RTC_WPK);
}

/****************************************************************************
 * Name: rtc_modifystat
 *
 * Description:
 *   Modify RTC_STAT.  The event flags are cleared by writing 0: they are
 *   written as 1, unless they are in 'clearbits', so that an event that
 *   comes between the read and the write is not lost.
 *
 ****************************************************************************/

static void rtc_modifystat(uint32_t clearbits, uint32_t setbits)
{
  uint32_t regval;

  regval  = getreg32(GD32H7_RTC_STAT) | RTC_STAT_W0C_MASK;
  regval &= ~clearbits;
  regval |= setbits;
  putreg32(regval, GD32H7_RTC_STAT);
}

/****************************************************************************
 * Name: rtc_waitbits
 *
 * Description:
 *   Wait until all the bits of 'mask' are set in the register at 'addr',
 *   at most 'msec' milliseconds.
 *
 ****************************************************************************/

static int rtc_waitbits(uint32_t addr, uint32_t mask, unsigned int msec)
{
  unsigned int i;

  for (i = 0; i <= msec * 10; i++)
    {
      if ((getreg32(addr) & mask) == mask)
        {
          return OK;
        }

      up_udelay(100);
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: rtc_synchwait
 *
 * Description:
 *   Wait until the calendar shadow registers are synchronized with the
 *   calendar.
 *
 ****************************************************************************/

static int rtc_synchwait(void)
{
  int ret;

  rtc_unlock();
  rtc_modifystat(RTC_STAT_RSYNF, 0);
  ret = rtc_waitbits(GD32H7_RTC_STAT, RTC_STAT_RSYNF, RTC_REG_TIMEOUT_MS);
  rtc_lock();

  return ret;
}

/****************************************************************************
 * Name: rtc_enterinit / rtc_exitinit
 *
 * Description:
 *   Enter and leave the initialization mode, where the calendar stops and
 *   the time, date and prescaler registers can be written.  The write
 *   protection is lifted while in initialization mode.
 *
 ****************************************************************************/

static int rtc_enterinit(void)
{
  int ret;

  rtc_unlock();
  rtc_modifystat(0, RTC_STAT_INITM);

  ret = rtc_waitbits(GD32H7_RTC_STAT, RTC_STAT_INITF, RTC_REG_TIMEOUT_MS);
  if (ret < 0)
    {
      rtc_modifystat(RTC_STAT_INITM, 0);
      rtc_lock();
      rtcerr("ERROR: RTC init mode timeout, STAT=%08lx\n",
             (unsigned long)getreg32(GD32H7_RTC_STAT));
    }

  return ret;
}

static int rtc_exitinit(void)
{
  rtc_modifystat(RTC_STAT_INITM, 0);
  rtc_lock();

  return rtc_synchwait();
}

/****************************************************************************
 * Name: rtc_clockconfig
 *
 * Description:
 *   Start the RTC clock source and feed it to the RTC.  The selection of
 *   the source can only change after a backup domain reset, which also
 *   clears the calendar: it is done only when another source is selected.
 *
 ****************************************************************************/

static int rtc_clockconfig(void)
{
  uint32_t regval;
  int ret;

  regval = getreg32(GD32H7_RCU_BDCTL);
  if ((regval & RCU_BDCTL_RTCSRC_MASK) != RTC_BDCTL_RTCSRC &&
      (regval & RCU_BDCTL_RTCSRC_MASK) != RCU_BDCTL_RTCSRC_NONE)
    {
      rtcwarn("WARNING: RTC clock source changed, resetting the calendar\n");
      modifyreg32(GD32H7_RCU_BDCTL, 0, RCU_BDCTL_BKPRST);
      modifyreg32(GD32H7_RCU_BDCTL, RCU_BDCTL_BKPRST, 0);
    }

#ifdef CONFIG_GD32H7_RTC_LXTAL
  modifyreg32(GD32H7_RCU_BDCTL, 0, RCU_BDCTL_LXTALEN);
  ret = rtc_waitbits(GD32H7_RCU_BDCTL, RCU_BDCTL_LXTALSTB,
                     RTC_OSC_TIMEOUT_MS);
#else
  modifyreg32(GD32H7_RCU_RSTSCK, 0, RCU_RSTSCK_IRC32KEN);
  ret = rtc_waitbits(GD32H7_RCU_RSTSCK, RCU_RSTSCK_IRC32KSTB,
                     RTC_OSC_TIMEOUT_MS);
#endif

  if (ret < 0)
    {
      rtcerr("ERROR: RTC oscillator did not start, BDCTL=%08lx\n",
             (unsigned long)getreg32(GD32H7_RCU_BDCTL));
      return ret;
    }

  modifyreg32(GD32H7_RCU_BDCTL, RCU_BDCTL_RTCSRC_MASK, RTC_BDCTL_RTCSRC);
  modifyreg32(GD32H7_RCU_BDCTL, 0, RCU_BDCTL_RTCEN);

  return OK;
}

#ifdef CONFIG_RTC_ALARM
/****************************************************************************
 * Name: rtc_alarm_disable
 *
 * Description:
 *   Disable one alarm and discard its event.  Called with the interrupts
 *   disabled.
 *
 ****************************************************************************/

static void rtc_alarm_disable(int id)
{
  rtc_unlock();
  modifyreg32(GD32H7_RTC_CTL, RTC_CTL_ALRMEN(id) | RTC_CTL_ALRMIE(id), 0);
  rtc_modifystat(RTC_STAT_ALRMF(id), 0);
  rtc_lock();
}

/****************************************************************************
 * Name: rtc_alarm_interrupt
 *
 * Description:
 *   RTC alarm interrupt.  Both alarms share the interrupt and the EXTI
 *   line, which only sees edges: the loop runs until both flags are clear,
 *   so that the next alarm makes a new edge.
 *
 ****************************************************************************/

static int rtc_alarm_interrupt(int irq, void *context, void *arg)
{
  struct rtc_alarm_s *alarm;
  rtc_alarm_callback_t cb;
  struct tm t;
  uint32_t stat;
  int id;

  putreg32(EXTI_LINE(EXTI_LINE_RTC_ALARM),
           GD32H7_EXTI_PD(EXTI_BANK(EXTI_LINE_RTC_ALARM)));

  while ((stat = getreg32(GD32H7_RTC_STAT) &
                 (RTC_STAT_ALRMF(0) | RTC_STAT_ALRMF(1))) != 0)
    {
      rtc_modifystat(stat, 0);

      for (id = 0; id < CONFIG_RTC_NALARMS; id++)
        {
          alarm = &g_rtc_alarm[id];
          if ((stat & RTC_STAT_ALRMF(id)) == 0 || alarm->cb == NULL)
            {
              continue;
            }

          /* The alarm compares the day of the month but not the month: the
           * match may come one or more months early.  Leave the alarm on
           * then.  The calendar may read one second late here, because its
           * shadow registers follow with a delay.
           */

          up_rtc_getdatetime(&t);
          if (timegm(&t) + 1 < alarm->time)
            {
              continue;
            }

          /* Disable the alarm first: the callback may set it again */

          cb        = alarm->cb;
          alarm->cb = NULL;
          rtc_alarm_disable(id);
          cb(alarm->priv, id);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: rtc_alarm_initialize
 *
 * Description:
 *   Turn off the alarms, which keep running across a system reset, and
 *   enable the alarm interrupt.
 *
 ****************************************************************************/

static void rtc_alarm_initialize(void)
{
  uint32_t line = EXTI_LINE(EXTI_LINE_RTC_ALARM);
  int bank = EXTI_BANK(EXTI_LINE_RTC_ALARM);
  int id;

  for (id = 0; id < GD32_RTC_NALARMS; id++)
    {
      rtc_alarm_disable(id);
    }

  irq_attach(GD32H7_IRQ_RTC_ALARM, rtc_alarm_interrupt, NULL);

  modifyreg32(GD32H7_EXTI_RTEN(bank), 0, line);
  putreg32(line, GD32H7_EXTI_PD(bank));
  modifyreg32(GD32H7_EXTI_INTEN(bank), 0, line);

  up_enable_irq(GD32H7_IRQ_RTC_ALARM);
}
#endif /* CONFIG_RTC_ALARM */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_rtc_initialize
 *
 * Description:
 *   Initialize the hardware RTC.  The calendar keeps counting across a
 *   system reset while the backup domain is powered; it is only set up
 *   when it has never been configured (the year configured flag is clear)
 *   or when its prescalers differ from the ones of the selected clock.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure
 *
 ****************************************************************************/

int up_rtc_initialize(void)
{
  uint32_t psc;
  int ret;

  /* PMU clock and backup domain write enable: without them, every write
   * to the RTC and to RCU_BDCTL is discarded.
   */

  modifyreg32(GD32H7_RCU_APB4EN, 0, RCU_APB4EN_PMUEN);
  modifyreg32(GD32H7_PMU_CTL0, 0, PMU_CTL0_BKPWEN);

  ret = rtc_clockconfig();
  if (ret < 0)
    {
      return ret;
    }

  psc = (RTC_PSC_FACTOR_A << RTC_PSC_FACTOR_A_SHIFT) |
        (RTC_PSC_FACTOR_S << RTC_PSC_FACTOR_S_SHIFT);

  if ((getreg32(GD32H7_RTC_STAT) & RTC_STAT_YCM) == 0 ||
      getreg32(GD32H7_RTC_PSC) != psc)
    {
      ret = rtc_enterinit();
      if (ret < 0)
        {
          return ret;
        }

      /* 24-hour format and 1 Hz calendar */

      modifyreg32(GD32H7_RTC_CTL, RTC_CTL_CS, 0);
      putreg32(psc, GD32H7_RTC_PSC);

      ret = rtc_exitinit();
    }
  else
    {
      ret = rtc_synchwait();
    }

  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_RTC_ALARM
  rtc_alarm_initialize();
#endif

  g_rtc_enabled = true;
  return OK;
}

/****************************************************************************
 * Name: up_rtc_getdatetime
 *
 * Description:
 *   Get the current date and time from the hardware RTC.
 *
 * Input Parameters:
 *   tp - The location to return the time
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure
 *
 ****************************************************************************/

int up_rtc_getdatetime(struct tm *tp)
{
  long nsec;

  return up_rtc_getdatetime_with_subseconds(tp, &nsec);
}

/****************************************************************************
 * Name: up_rtc_getdatetime_with_subseconds
 *
 * Description:
 *   Get the current date and time from the hardware RTC, with the part of
 *   the current second in nanoseconds.
 *
 * Input Parameters:
 *   tp   - The location to return the time
 *   nsec - The location to return the sub-second part
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure
 *
 ****************************************************************************/

int up_rtc_getdatetime_with_subseconds(struct tm *tp, long *nsec)
{
  uint32_t sync;
  uint32_t ss;
  uint32_t time;
  uint32_t date;
  irqstate_t flags;
  int wday;

  /* Reading SS locks TIME and DATE until DATE is read, so the three reads
   * are a single sample.  SS counts down from the synchronous prescaler.
   * A read of DATE in between, in an interrupt, would break the sample.
   */

  flags = enter_critical_section();

  sync = (getreg32(GD32H7_RTC_PSC) & RTC_PSC_FACTOR_S_MASK) >>
         RTC_PSC_FACTOR_S_SHIFT;
  ss   = getreg32(GD32H7_RTC_SS) & RTC_SS_MASK;
  time = getreg32(GD32H7_RTC_TIME);
  date = getreg32(GD32H7_RTC_DATE);

  leave_critical_section(flags);

  ss    = MIN(ss, sync);
  *nsec = (long)(((uint64_t)(sync - ss) * NSEC_PER_SEC) / (sync + 1));

  tp->tm_sec  = BCD2DEC((time & RTC_TIME_SC_MASK) >> RTC_TIME_SC_SHIFT);
  tp->tm_min  = BCD2DEC((time & RTC_TIME_MN_MASK) >> RTC_TIME_MN_SHIFT);
  tp->tm_hour = BCD2DEC((time & RTC_TIME_HR_MASK) >> RTC_TIME_HR_SHIFT);

  tp->tm_mday = BCD2DEC((date & RTC_DATE_DAY_MASK) >> RTC_DATE_DAY_SHIFT);
  tp->tm_mon  = BCD2DEC((date & RTC_DATE_MON_MASK) >> RTC_DATE_MON_SHIFT) -
                1;
  tp->tm_year = BCD2DEC((date & RTC_DATE_YR_MASK) >> RTC_DATE_YR_SHIFT) +
                100;

  /* The RTC counts the day of the week from 1 (Monday) to 7 (Sunday) */

  wday = (date & RTC_DATE_DOW_MASK) >> RTC_DATE_DOW_SHIFT;
  tp->tm_wday = wday % 7;

  return OK;
}

/****************************************************************************
 * Name: up_rtc_settime
 *
 * Description:
 *   Set the hardware RTC to the provided time.  The RTC holds the years
 *   2000 to 2099.
 *
 * Input Parameters:
 *   tp - the time to use
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure
 *
 ****************************************************************************/

int up_rtc_settime(const struct timespec *tp)
{
  struct tm t;
  irqstate_t flags;
  uint32_t regval;
  int wday;
  int ret;

  gmtime_r(&tp->tv_sec, &t);

  if (t.tm_year < 100 || t.tm_year > 199)
    {
      return -EINVAL;
    }

  /* The alarm functions also lift and restore the write protection */

  flags = enter_critical_section();

  ret = rtc_enterinit();
  if (ret < 0)
    {
      leave_critical_section(flags);
      return ret;
    }

  regval = (DEC2BCD(t.tm_sec) << RTC_TIME_SC_SHIFT) |
           (DEC2BCD(t.tm_min) << RTC_TIME_MN_SHIFT) |
           (DEC2BCD(t.tm_hour) << RTC_TIME_HR_SHIFT);
  putreg32(regval, GD32H7_RTC_TIME);

  wday = (t.tm_wday == 0) ? 7 : t.tm_wday;

  regval = (DEC2BCD(t.tm_mday) << RTC_DATE_DAY_SHIFT) |
           (DEC2BCD(t.tm_mon + 1) << RTC_DATE_MON_SHIFT) |
           (wday << RTC_DATE_DOW_SHIFT) |
           (DEC2BCD(t.tm_year - 100) << RTC_DATE_YR_SHIFT);
  putreg32(regval, GD32H7_RTC_DATE);

  ret = rtc_exitinit();

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Name: gd32_rtc_havesettime
 *
 * Description:
 *   Tell whether the date was ever set: the year is not the reset value.
 *
 ****************************************************************************/

bool gd32_rtc_havesettime(void)
{
  return (getreg32(GD32H7_RTC_STAT) & RTC_STAT_YCM) != 0;
}

#ifdef CONFIG_RTC_ALARM
/****************************************************************************
 * Name: gd32_rtc_setalarm
 *
 * Description:
 *   Set an alarm.  It expires once.
 *
 * Input Parameters:
 *   id   - The alarm: 0 or 1
 *   time - The expiration time, in the time of the RTC
 *   cb   - Called from the interrupt handler when the alarm expires
 *   priv - Argument of the callback
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL if there is no such alarm or if the time
 *   is already past; -ETIMEDOUT if the RTC does not answer
 *
 ****************************************************************************/

int gd32_rtc_setalarm(int id, time_t time, rtc_alarm_callback_t cb,
                      void *priv)
{
  struct rtc_alarm_s *alarm;
  irqstate_t flags;
  uint32_t regval;
  struct tm t;
  int ret;

  if (id < 0 || id >= CONFIG_RTC_NALARMS || cb == NULL)
    {
      return -EINVAL;
    }

  gmtime_r(&time, &t);
  if (t.tm_year < 100 || t.tm_year > 199)
    {
      return -EINVAL;
    }

  regval = (DEC2BCD(t.tm_sec) << RTC_TIME_SC_SHIFT) |
           (DEC2BCD(t.tm_min) << RTC_TIME_MN_SHIFT) |
           (DEC2BCD(t.tm_hour) << RTC_TIME_HR_SHIFT) |
           (DEC2BCD(t.tm_mday) << RTC_ALRMTD_DAY_SHIFT);

  alarm = &g_rtc_alarm[id];
  flags = enter_critical_section();

  /* The alarm registers can be written once the alarm is disabled, after
   * up to two RTC clocks.
   */

  alarm->cb = NULL;
  rtc_alarm_disable(id);
  ret = rtc_waitbits(GD32H7_RTC_STAT, RTC_STAT_ALRMWF(id),
                     RTC_REG_TIMEOUT_MS);
  if (ret < 0)
    {
      leave_critical_section(flags);
      return ret;
    }

  alarm->cb   = cb;
  alarm->priv = priv;
  alarm->time = time;

  /* Compare the day, hour, minute and second, not the sub-seconds */

  rtc_unlock();
  putreg32(regval, GD32H7_RTC_ALRMTD(id));
  putreg32(0, GD32H7_RTC_ALRMSS(id));
  modifyreg32(GD32H7_RTC_CTL, 0, RTC_CTL_ALRMEN(id) | RTC_CTL_ALRMIE(id));
  rtc_lock();

  /* An alarm in the past would only match next month */

  up_rtc_getdatetime(&t);
  if (timegm(&t) >= time &&
      (getreg32(GD32H7_RTC_STAT) & RTC_STAT_ALRMF(id)) == 0)
    {
      alarm->cb = NULL;
      rtc_alarm_disable(id);
      ret = -EINVAL;
    }

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Name: gd32_rtc_cancelalarm
 *
 * Description:
 *   Cancel an alarm.
 *
 * Input Parameters:
 *   id - The alarm: 0 or 1
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL if there is no such alarm
 *
 ****************************************************************************/

int gd32_rtc_cancelalarm(int id)
{
  irqstate_t flags;

  if (id < 0 || id >= CONFIG_RTC_NALARMS)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();
  g_rtc_alarm[id].cb = NULL;
  rtc_alarm_disable(id);
  leave_critical_section(flags);

  return OK;
}

/****************************************************************************
 * Name: gd32_rtc_rdalarm
 *
 * Description:
 *   Get the expiration time of an alarm.
 *
 * Input Parameters:
 *   id   - The alarm: 0 or 1
 *   time - The location to return the time
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL if there is no such alarm; -ENOENT if
 *   the alarm is not set
 *
 ****************************************************************************/

int gd32_rtc_rdalarm(int id, time_t *time)
{
  irqstate_t flags;
  int ret = -ENOENT;

  if (id < 0 || id >= CONFIG_RTC_NALARMS)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();
  if (g_rtc_alarm[id].cb != NULL)
    {
      *time = g_rtc_alarm[id].time;
      ret   = OK;
    }

  leave_critical_section(flags);
  return ret;
}
#endif /* CONFIG_RTC_ALARM */

#endif /* CONFIG_RTC */
