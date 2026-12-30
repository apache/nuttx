/****************************************************************************
 * arch/arm/src/efr32/efr32_burtc.c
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
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <syslog.h>
#include <time.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/timers/rtc.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/efr32_buram.h"
#include "hardware/efr32_burtc.h"
#include "hardware/efr32_cmu.h"
#include "efr32_burtc.h"
#include "efr32_lfxo.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The clock is the LFXO, or the LFRCO without a crystal: 32.768 kHz both.
 * The prescaler divides it by 32768, so that CNT holds the time in seconds
 * since 1970 (up to the year 2106) and PRECNT the fraction of the second.
 */

#define BURTC_CLOCK_FREQUENCY 32768

#define BURTC_CFG_VALUE       (BURTC_CFG_DEBUGRUN | BURTC_CFG_CNTPRESC(15))

#if defined(CONFIG_RTC_HIRES) && \
    CONFIG_RTC_FREQUENCY != BURTC_CLOCK_FREQUENCY
#  error "CONFIG_RTC_FREQUENCY must be 32768"
#endif

/* The alarm is only reachable through the RTC driver */

#if defined(CONFIG_RTC_ALARM) && defined(CONFIG_RTC_DRIVER)
#  define BURTC_HAVE_ALARM    1
#endif

#if defined(BURTC_HAVE_ALARM) && CONFIG_RTC_NALARMS != 1
#  error "The BURTC has one alarm: CONFIG_RTC_NALARMS must be 1"
#endif

#ifdef BOARD_LFXO_FREQUENCY
#  if BOARD_LFXO_FREQUENCY != BURTC_CLOCK_FREQUENCY
#    error "BOARD_LFXO_FREQUENCY must be 32768"
#  endif
#endif

/* A write to PRECNT and one to CNT may take effect on different clock edges.
 * This limit keeps PRECNT from wrapping, and CNT from missing the carry, in
 * between.
 */

#define BURTC_PRECNT_MAX      (BURTC_CLOCK_FREQUENCY - 5)

/* The backup RAM word that marks that the time was set.  It outlives the
 * counter in a reset by the RESET pin, so it only counts while the counter
 * is running.
 */

#define BURTC_MARK            EFR32_BURAM_RET(0)
#define BURTC_MARK_TIMESET    0x52544331

/* Time limit of a register synchronization, which takes 3 to 4 clocks
 * (0.12 ms), and of the enable, which may wait for the LFRCO to start.
 */

#define BURTC_POLL_US         10
#define BURTC_SYNC_POLLS      (5000 / BURTC_POLL_US)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* The lower half state; cast-compatible with rtc_lowerhalf_s */

#ifdef CONFIG_RTC_DRIVER
struct efr32_burtc_s
{
  FAR const struct rtc_ops_s *ops; /* Lower half operations */
#ifdef BURTC_HAVE_ALARM
  rtc_alarm_callback_t cb;         /* Alarm callback, NULL if no alarm */
  FAR void *priv;                  /* Argument of the callback */
  uint32_t alarm;                  /* Alarm time, as in CNT */
#endif
};
#endif

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_RTC_DRIVER
static int efr32_burtc_rdtime(FAR struct rtc_lowerhalf_s *lower,
                              FAR struct rtc_time *rtctime);
static int efr32_burtc_settime(FAR struct rtc_lowerhalf_s *lower,
                               FAR const struct rtc_time *rtctime);
static bool efr32_burtc_havesettime(FAR struct rtc_lowerhalf_s *lower);

#ifdef BURTC_HAVE_ALARM
static int efr32_burtc_setalarm(FAR struct rtc_lowerhalf_s *lower,
                                FAR const struct lower_setalarm_s *info);
static int
efr32_burtc_setrelative(FAR struct rtc_lowerhalf_s *lower,
                        FAR const struct lower_setrelative_s *info);
static int efr32_burtc_cancelalarm(FAR struct rtc_lowerhalf_s *lower,
                                   int alarmid);
static int efr32_burtc_rdalarm(FAR struct rtc_lowerhalf_s *lower,
                               FAR struct lower_rdalarm_s *info);
#endif
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_RTC_DRIVER
static const struct rtc_ops_s g_efr32_burtc_ops =
{
  .rdtime      = efr32_burtc_rdtime,
  .settime     = efr32_burtc_settime,
  .havesettime = efr32_burtc_havesettime,
#ifdef BURTC_HAVE_ALARM
  .setalarm    = efr32_burtc_setalarm,
  .setrelative = efr32_burtc_setrelative,
  .cancelalarm = efr32_burtc_cancelalarm,
  .rdalarm     = efr32_burtc_rdalarm,
#endif
};

static struct efr32_burtc_s g_efr32_burtc =
{
  .ops = &g_efr32_burtc_ops,
};
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* True once the RTC runs */

volatile bool g_rtc_enabled = false;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_burtc_waitclear
 *
 * Description:
 *   Wait until the given bits of a BURTC register are clear.
 *
 * Input Parameters:
 *   addr - The register address
 *   mask - The bits to wait for
 *
 * Returned Value:
 *   Zero (OK) on success; -ETIMEDOUT if the BURTC clock is not running.
 *
 ****************************************************************************/

static int efr32_burtc_waitclear(uintptr_t addr, uint32_t mask)
{
  int polls = BURTC_SYNC_POLLS;

  while ((getreg32(addr) & mask) != 0)
    {
      if (polls-- <= 0)
        {
          return -ETIMEDOUT;
        }

      up_udelay(BURTC_POLL_US);
    }

  return OK;
}

#if defined(CONFIG_RTC_DRIVER) || defined(CONFIG_RTC_HIRES) || \
    defined(CONFIG_RTC_DATETIME)
/****************************************************************************
 * Name: efr32_burtc_read
 *
 * Description:
 *   Read CNT and PRECNT as a single sample.
 *
 * Input Parameters:
 *   precnt - The location to return PRECNT, the fraction of the second
 *
 * Returned Value:
 *   CNT, the time in seconds.
 *
 ****************************************************************************/

static uint32_t efr32_burtc_read(FAR uint32_t *precnt)
{
  uint32_t cnt;
  uint32_t again;

  again = getreg32(EFR32_BURTC_CNT);

  do
    {
      cnt     = again;
      *precnt = getreg32(EFR32_BURTC_PRECNT);
      again   = getreg32(EFR32_BURTC_CNT);
    }
  while (again != cnt);

  return cnt;
}

/****************************************************************************
 * Name: efr32_burtc_gettime
 *
 * Description:
 *   Read the time.
 *
 * Input Parameters:
 *   tp - The location to return the time
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void efr32_burtc_gettime(FAR struct timespec *tp)
{
  uint32_t precnt;

  tp->tv_sec  = efr32_burtc_read(&precnt);
  tp->tv_nsec = (long)(((uint64_t)precnt * NSEC_PER_SEC) /
                       BURTC_CLOCK_FREQUENCY);
}
#endif

/****************************************************************************
 * Name: efr32_burtc_write
 *
 * Description:
 *   Write the time to the counters.  The caller has disabled the interrupts.
 *
 * Input Parameters:
 *   cnt    - The time in seconds
 *   precnt - The fraction of the second
 *
 * Returned Value:
 *   Zero (OK) on success; -ETIMEDOUT if the BURTC clock is not running.
 *
 ****************************************************************************/

static int efr32_burtc_write(uint32_t cnt, uint32_t precnt)
{
  int ret;

  /* Writing a register again while it synchronizes is a bus fault */

  ret = efr32_burtc_waitclear(EFR32_BURTC_SYNCBUSY,
                              BURTC_SYNCBUSY_PRECNT | BURTC_SYNCBUSY_CNT);
  if (ret < 0)
    {
      return ret;
    }

  if (precnt > BURTC_PRECNT_MAX)
    {
      precnt = BURTC_PRECNT_MAX;
    }

  /* PRECNT first: its old value must not carry into the new CNT */

  putreg32(precnt, EFR32_BURTC_PRECNT);
  putreg32(cnt, EFR32_BURTC_CNT);

  return efr32_burtc_waitclear(EFR32_BURTC_SYNCBUSY,
                               BURTC_SYNCBUSY_PRECNT | BURTC_SYNCBUSY_CNT);
}

/****************************************************************************
 * Name: efr32_burtc_clockconfig
 *
 * Description:
 *   Start the 32.768 kHz clock of the BURTC: the LFXO if the board has the
 *   crystal and it starts, otherwise the LFRCO, which starts on demand.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void efr32_burtc_clockconfig(void)
{
  uint32_t clksel = CMU_EM4GRPACLKCTRL_CLKSEL_LFRCO;

#ifdef BOARD_LFXO_FREQUENCY
  if (efr32_lfxo_start() == OK)
    {
      clksel = CMU_EM4GRPACLKCTRL_CLKSEL_LFXO;
    }
  else
    {
      syslog(LOG_WARNING,
             "BURTC: the LFXO did not start, using the LFRCO (+/-3%%)\n");
    }
#endif

  if ((getreg32(EFR32_CMU_EM4GRPACLKCTRL) &
       CMU_EM4GRPACLKCTRL_CLKSEL_MASK) != clksel)
    {
      modifyreg32(EFR32_CMU_EM4GRPACLKCTRL, CMU_EM4GRPACLKCTRL_CLKSEL_MASK,
                  clksel);
    }
}

/****************************************************************************
 * Name: efr32_burtc_start
 *
 * Description:
 *   Configure the BURTC and start it from the start date of the
 *   configuration (CONFIG_START_YEAR, _MONTH and _DAY).
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK) on success; -ETIMEDOUT if the BURTC clock is not running.
 *
 ****************************************************************************/

static int efr32_burtc_start(void)
{
  time_t start;
  int ret;

  putreg32(0, BURTC_MARK);

  /* CFG can only be written while the BURTC is disabled, and the BURTC can
   * only be disabled while no register is synchronizing.
   */

  if ((getreg32(EFR32_BURTC_EN) & BURTC_EN_EN) != 0)
    {
      ret = efr32_burtc_waitclear(EFR32_BURTC_SYNCBUSY, BURTC_SYNCBUSY_ALL);
      if (ret < 0)
        {
          return ret;
        }

      putreg32(BURTC_EN_EN, EFR32_BURTC_EN_CLR);
    }

  ret = efr32_burtc_waitclear(EFR32_BURTC_EN, BURTC_EN_DISABLING);
  if (ret < 0)
    {
      return ret;
    }

  putreg32(BURTC_CFG_VALUE, EFR32_BURTC_CFG);
  putreg32(BURTC_EN_EN, EFR32_BURTC_EN);
  putreg32(BURTC_CMD_START, EFR32_BURTC_CMD);

  ret = efr32_burtc_waitclear(EFR32_BURTC_SYNCBUSY, BURTC_SYNCBUSY_START);
  if (ret < 0)
    {
      return ret;
    }

  start = clock_calendar2utc(CONFIG_START_YEAR, CONFIG_START_MONTH - 1,
                             CONFIG_START_DAY) * SEC_PER_DAY;

  return efr32_burtc_write((uint32_t)start, 0);
}

#ifdef BURTC_HAVE_ALARM
/****************************************************************************
 * Name: efr32_burtc_checkalarm
 *
 * Description:
 *   Raise the alarm interrupt if the time of the alarm has already come.
 *   The compare only matches when CNT counts from COMP to COMP + 1, so the
 *   alarm would be lost if CNT went past it while COMP was being written, or
 *   when the time was set.  The caller has disabled the interrupts.
 *
 * Input Parameters:
 *   priv - The driver state
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void efr32_burtc_checkalarm(FAR struct efr32_burtc_s *priv)
{
  if (priv->cb != NULL && getreg32(EFR32_BURTC_CNT) >= priv->alarm)
    {
      putreg32(BURTC_INT_COMP, EFR32_BURTC_IF_SET);
    }
}

/****************************************************************************
 * Name: efr32_burtc_interrupt
 *
 * Description:
 *   BURTC interrupt handler: the alarm expired.
 *
 * Input Parameters:
 *   irq     - The IRQ number
 *   context - The saved registers (not used)
 *   arg     - The driver state
 *
 * Returned Value:
 *   Always OK.
 *
 ****************************************************************************/

static int efr32_burtc_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct efr32_burtc_s *priv = arg;
  rtc_alarm_callback_t cb = priv->cb;

  putreg32(BURTC_INT_COMP, EFR32_BURTC_IF_CLR);

  /* A late match of an alarm that was already served may come after a new
   * alarm was set: check the time too.
   */

  if (cb != NULL && getreg32(EFR32_BURTC_CNT) >= priv->alarm)
    {
      /* The callback may set the alarm again */

      putreg32(BURTC_INT_COMP, EFR32_BURTC_IEN_CLR);
      priv->cb = NULL;
      cb(priv->priv, 0);
    }

  return OK;
}

/****************************************************************************
 * Name: efr32_burtc_startalarm
 *
 * Description:
 *   Set the alarm, in place of the current one if there is any.
 *
 * Input Parameters:
 *   priv  - The driver state
 *   alarm - The time of the alarm
 *   cb    - The function to call when the alarm expires
 *   arg   - The argument of the function
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL if the time is not in the future or is
 *   after the year 2106; -ETIMEDOUT if the BURTC clock is not running.
 *
 ****************************************************************************/

static int efr32_burtc_startalarm(FAR struct efr32_burtc_s *priv,
                                  time_t alarm, rtc_alarm_callback_t cb,
                                  FAR void *arg)
{
  irqstate_t flags;
  int ret;

  flags = enter_critical_section();

  if (alarm > UINT32_MAX || alarm <= (time_t)getreg32(EFR32_BURTC_CNT))
    {
      leave_critical_section(flags);
      return -EINVAL;
    }

  putreg32(BURTC_INT_COMP, EFR32_BURTC_IEN_CLR);
  priv->cb = NULL;

  leave_critical_section(flags);

  /* COMP takes 3 to 4 clocks (0.12 ms) to synchronize: wait with the
   * interrupts enabled.  No alarm can expire meanwhile, and the lock of the
   * upper half keeps other callers out.
   */

  ret = efr32_burtc_waitclear(EFR32_BURTC_SYNCBUSY, BURTC_SYNCBUSY_COMP);
  if (ret < 0)
    {
      return ret;
    }

  /* The compare matches at the end of the second in which CNT is equal to
   * COMP, when CNT becomes COMP + 1.
   */

  putreg32((uint32_t)alarm - 1, EFR32_BURTC_COMP);

  ret = efr32_burtc_waitclear(EFR32_BURTC_SYNCBUSY, BURTC_SYNCBUSY_COMP);
  if (ret < 0)
    {
      return ret;
    }

  flags = enter_critical_section();

  priv->alarm = (uint32_t)alarm;
  priv->priv  = arg;
  priv->cb    = cb;

  putreg32(BURTC_INT_COMP, EFR32_BURTC_IF_CLR);
  putreg32(BURTC_INT_COMP, EFR32_BURTC_IEN_SET);
  efr32_burtc_checkalarm(priv);

  leave_critical_section(flags);
  return OK;
}
#endif /* BURTC_HAVE_ALARM */

#ifdef CONFIG_RTC_DRIVER
/****************************************************************************
 * Name: efr32_burtc_rdtime
 *
 * Description:
 *   Read the time (rdtime method of the RTC lower half).
 *
 * Input Parameters:
 *   lower   - The lower half driver
 *   rtctime - The location to return the time
 *
 * Returned Value:
 *   Always OK.
 *
 ****************************************************************************/

static int efr32_burtc_rdtime(FAR struct rtc_lowerhalf_s *lower,
                              FAR struct rtc_time *rtctime)
{
  struct timespec ts;

  efr32_burtc_gettime(&ts);

  /* struct rtc_time is cast compatible with struct tm */

  gmtime_r(&ts.tv_sec, (FAR struct tm *)rtctime);
#if defined(CONFIG_RTC_HIRES) || defined(CONFIG_ARCH_HAVE_RTC_SUBSECONDS)
  rtctime->tm_nsec = ts.tv_nsec;
#endif

  return OK;
}

/****************************************************************************
 * Name: efr32_burtc_settime
 *
 * Description:
 *   Set the time, to the second (settime method of the RTC lower half).
 *
 * Input Parameters:
 *   lower   - The lower half driver
 *   rtctime - The new time
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int efr32_burtc_settime(FAR struct rtc_lowerhalf_s *lower,
                               FAR const struct rtc_time *rtctime)
{
  struct timespec ts;

  ts.tv_sec  = timegm((FAR struct tm *)rtctime);
  ts.tv_nsec = 0;

  return up_rtc_settime(&ts);
}

/****************************************************************************
 * Name: efr32_burtc_havesettime
 *
 * Description:
 *   Tell whether the time was set since the counter started (havesettime
 *   method of the RTC lower half).
 *
 * Input Parameters:
 *   lower - The lower half driver
 *
 * Returned Value:
 *   True if the time was set.
 *
 ****************************************************************************/

static bool efr32_burtc_havesettime(FAR struct rtc_lowerhalf_s *lower)
{
  return getreg32(BURTC_MARK) == BURTC_MARK_TIMESET;
}

#ifdef BURTC_HAVE_ALARM
/****************************************************************************
 * Name: efr32_burtc_setalarm
 *
 * Description:
 *   Set the alarm to a date (setalarm method of the RTC lower half).
 *
 * Input Parameters:
 *   lower - The lower half driver
 *   info  - The alarm
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int efr32_burtc_setalarm(FAR struct rtc_lowerhalf_s *lower,
                                FAR const struct lower_setalarm_s *info)
{
  DEBUGASSERT(info->id == 0);

  return efr32_burtc_startalarm((FAR struct efr32_burtc_s *)lower,
                                timegm((FAR struct tm *)&info->time),
                                info->cb, info->priv);
}

/****************************************************************************
 * Name: efr32_burtc_setrelative
 *
 * Description:
 *   Set the alarm to a number of seconds from now (setrelative method of the
 *   RTC lower half).  The alarm expires on a full second of the RTC: up to
 *   one second late, never early.
 *
 * Input Parameters:
 *   lower - The lower half driver
 *   info  - The alarm
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int
efr32_burtc_setrelative(FAR struct rtc_lowerhalf_s *lower,
                        FAR const struct lower_setrelative_s *info)
{
  uint32_t precnt;
  time_t alarm;

  DEBUGASSERT(info->id == 0);

  if (info->reltime <= 0 || info->reltime > UINT32_MAX)
    {
      return -EINVAL;
    }

  alarm = (time_t)efr32_burtc_read(&precnt) + info->reltime;
  if (precnt != 0)
    {
      alarm++;
    }

  return efr32_burtc_startalarm((FAR struct efr32_burtc_s *)lower, alarm,
                                info->cb, info->priv);
}

/****************************************************************************
 * Name: efr32_burtc_cancelalarm
 *
 * Description:
 *   Cancel the alarm, if there is one (cancelalarm method of the RTC lower
 *   half).
 *
 * Input Parameters:
 *   lower   - The lower half driver
 *   alarmid - The alarm, always 0
 *
 * Returned Value:
 *   Always OK.
 *
 ****************************************************************************/

static int efr32_burtc_cancelalarm(FAR struct rtc_lowerhalf_s *lower,
                                   int alarmid)
{
  FAR struct efr32_burtc_s *priv = (FAR struct efr32_burtc_s *)lower;
  irqstate_t flags;

  DEBUGASSERT(alarmid == 0);

  flags = enter_critical_section();

  putreg32(BURTC_INT_COMP, EFR32_BURTC_IEN_CLR);
  putreg32(BURTC_INT_COMP, EFR32_BURTC_IF_CLR);
  priv->cb = NULL;

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: efr32_burtc_rdalarm
 *
 * Description:
 *   Get the time of the last alarm that was set (rdalarm method of the RTC
 *   lower half).
 *
 * Input Parameters:
 *   lower - The lower half driver
 *   info  - The query, with the location to return the time
 *
 * Returned Value:
 *   Always OK.
 *
 ****************************************************************************/

static int efr32_burtc_rdalarm(FAR struct rtc_lowerhalf_s *lower,
                               FAR struct lower_rdalarm_s *info)
{
  FAR struct efr32_burtc_s *priv = (FAR struct efr32_burtc_s *)lower;
  time_t alarm = priv->alarm;

  DEBUGASSERT(info->id == 0);

  gmtime_r(&alarm, (FAR struct tm *)info->time);
  return OK;
}
#endif /* BURTC_HAVE_ALARM */
#endif /* CONFIG_RTC_DRIVER */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_rtc_initialize
 *
 * Description:
 *   Start the BURTC, or go on with the time that it kept through a software
 *   or watchdog reset.  Called once, early in the OS initialization.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_rtc_initialize(void)
{
  int ret;

  putreg32(CMU_CLKEN0_BURAM | CMU_CLKEN0_BURTC, EFR32_CMU_CLKEN0_SET);
  putreg32(BURTC_LOCK_LOCKKEY_UNLOCK, EFR32_BURTC_LOCK);

  efr32_burtc_clockconfig();

  if ((getreg32(EFR32_BURTC_EN) & BURTC_EN_EN) == 0 ||
      (getreg32(EFR32_BURTC_STATUS) & BURTC_STATUS_RUNNING) == 0 ||
      getreg32(EFR32_BURTC_CFG) != BURTC_CFG_VALUE)
    {
      ret = efr32_burtc_start();
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: The BURTC did not start: %d\n", ret);
          return ret;
        }
    }

  /* An alarm set before the reset is still enabled: drop it */

  putreg32(0, EFR32_BURTC_IEN);
  putreg32(BURTC_INT_OF | BURTC_INT_COMP, EFR32_BURTC_IF_CLR);

#ifdef BURTC_HAVE_ALARM
  irq_attach(EFR32_IRQ_BURTC, efr32_burtc_interrupt, &g_efr32_burtc);
  up_enable_irq(EFR32_IRQ_BURTC);
#endif

  g_rtc_enabled = true;
  return OK;
}

/****************************************************************************
 * Name: up_rtc_time
 *
 * Description:
 *   Get the current time in seconds.  Used at start-up to set the system
 *   time.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   The current time in seconds.
 *
 ****************************************************************************/

#ifndef CONFIG_RTC_HIRES
time_t up_rtc_time(void)
{
  return getreg32(EFR32_BURTC_CNT);
}
#endif

/****************************************************************************
 * Name: up_rtc_gettime
 *
 * Description:
 *   Get the current time with a resolution of 1/32768 second.  It replaces
 *   the system timer.
 *
 * Input Parameters:
 *   tp - The location to return the time
 *
 * Returned Value:
 *   Always OK.
 *
 ****************************************************************************/

#ifdef CONFIG_RTC_HIRES
int up_rtc_gettime(FAR struct timespec *tp)
{
  efr32_burtc_gettime(tp);
  return OK;
}
#endif

#ifdef CONFIG_RTC_DATETIME
/****************************************************************************
 * Name: up_rtc_getdatetime
 *
 * Description:
 *   Get the current date and time.  Used at start-up to set the system time.
 *
 * Input Parameters:
 *   tp - The location to return the date and time
 *
 * Returned Value:
 *   Always OK.
 *
 ****************************************************************************/

int up_rtc_getdatetime(FAR struct tm *tp)
{
  long nsec;

  return up_rtc_getdatetime_with_subseconds(tp, &nsec);
}

/****************************************************************************
 * Name: up_rtc_getdatetime_with_subseconds
 *
 * Description:
 *   Get the current date and time, and the fraction of the second.
 *
 * Input Parameters:
 *   tp   - The location to return the date and time
 *   nsec - The location to return the nanoseconds
 *
 * Returned Value:
 *   Always OK.
 *
 ****************************************************************************/

int up_rtc_getdatetime_with_subseconds(FAR struct tm *tp, FAR long *nsec)
{
  struct timespec ts;

  efr32_burtc_gettime(&ts);
  gmtime_r(&ts.tv_sec, tp);
  *nsec = ts.tv_nsec;

  return OK;
}
#endif /* CONFIG_RTC_DATETIME */

/****************************************************************************
 * Name: up_rtc_settime
 *
 * Description:
 *   Set the time.
 *
 * Input Parameters:
 *   tp - The new time
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL if the time is before 1970 or after 2106;
 *   -ETIMEDOUT if the BURTC clock is not running.
 *
 ****************************************************************************/

int up_rtc_settime(FAR const struct timespec *tp)
{
  irqstate_t flags;
  uint32_t precnt;
  int ret;

  if (tp->tv_sec < 0 || tp->tv_sec > UINT32_MAX)
    {
      return -EINVAL;
    }

  precnt = (uint32_t)(((uint64_t)tp->tv_nsec * BURTC_CLOCK_FREQUENCY) /
                      NSEC_PER_SEC);

  flags = enter_critical_section();

  ret = efr32_burtc_write((uint32_t)tp->tv_sec, precnt);
  if (ret == OK)
    {
      putreg32(BURTC_MARK_TIMESET, BURTC_MARK);
#ifdef BURTC_HAVE_ALARM
      efr32_burtc_checkalarm(&g_efr32_burtc);
#endif
    }

  leave_critical_section(flags);
  return ret;
}

#ifdef CONFIG_RTC_DRIVER
/****************************************************************************
 * Name: efr32_burtc_lowerhalf
 *
 * Description:
 *   Get the RTC lower half driver of the BURTC, to be registered with
 *   rtc_initialize().
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   The lower half driver.
 *
 ****************************************************************************/

FAR struct rtc_lowerhalf_s *efr32_burtc_lowerhalf(void)
{
  return (FAR struct rtc_lowerhalf_s *)&g_efr32_burtc;
}
#endif
