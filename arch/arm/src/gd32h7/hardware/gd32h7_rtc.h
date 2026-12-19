/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_rtc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RTC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

/* ALRMTD(n) and ALRMSS(n) are the time and date, and the sub-second
 * registers of alarm n (n=0..1).
 */

#define GD32H7_RTC_TIME_OFFSET      0x0000  /* Time of day register */
#define GD32H7_RTC_DATE_OFFSET      0x0004  /* Date register */
#define GD32H7_RTC_CTL_OFFSET       0x0008  /* Control register */
#define GD32H7_RTC_STAT_OFFSET      0x000c  /* Status register */
#define GD32H7_RTC_PSC_OFFSET       0x0010  /* Time prescaler register */
#define GD32H7_RTC_WUT_OFFSET       0x0014  /* Wakeup timer register */
#define GD32H7_RTC_ALRMTD_OFFSET(n) (0x001c + ((n) << 2))
#define GD32H7_RTC_WPK_OFFSET       0x0024  /* Write protection key */
#define GD32H7_RTC_SS_OFFSET        0x0028  /* Sub-second register */
#define GD32H7_RTC_ALRMSS_OFFSET(n) (0x0044 + ((n) << 2))
#define GD32H7_RTC_BKP0_OFFSET      0x0050  /* Backup register 0 */

/* Register addresses *******************************************************/

#define GD32H7_RTC_TIME   (GD32H7_RTC_BASE + GD32H7_RTC_TIME_OFFSET)
#define GD32H7_RTC_DATE   (GD32H7_RTC_BASE + GD32H7_RTC_DATE_OFFSET)
#define GD32H7_RTC_CTL    (GD32H7_RTC_BASE + GD32H7_RTC_CTL_OFFSET)
#define GD32H7_RTC_STAT   (GD32H7_RTC_BASE + GD32H7_RTC_STAT_OFFSET)
#define GD32H7_RTC_PSC    (GD32H7_RTC_BASE + GD32H7_RTC_PSC_OFFSET)
#define GD32H7_RTC_WUT    (GD32H7_RTC_BASE + GD32H7_RTC_WUT_OFFSET)
#define GD32H7_RTC_WPK    (GD32H7_RTC_BASE + GD32H7_RTC_WPK_OFFSET)
#define GD32H7_RTC_SS     (GD32H7_RTC_BASE + GD32H7_RTC_SS_OFFSET)
#define GD32H7_RTC_BKP0   (GD32H7_RTC_BASE + GD32H7_RTC_BKP0_OFFSET)

/* Alarm n (n=0..1) time and date, and sub-second registers */

#define GD32H7_RTC_ALRMTD(n)  (GD32H7_RTC_BASE + GD32H7_RTC_ALRMTD_OFFSET(n))
#define GD32H7_RTC_ALRMSS(n)  (GD32H7_RTC_BASE + GD32H7_RTC_ALRMSS_OFFSET(n))

/* Register bit definitions *************************************************/

/* Time of day register (BCD) */

#define RTC_TIME_SC_SHIFT           (0)       /* Bits 0-6: Seconds */
#define RTC_TIME_SC_MASK            (0x7f << RTC_TIME_SC_SHIFT)
#define RTC_TIME_MN_SHIFT           (8)       /* Bits 8-14: Minutes */
#define RTC_TIME_MN_MASK            (0x7f << RTC_TIME_MN_SHIFT)
#define RTC_TIME_HR_SHIFT           (16)      /* Bits 16-21: Hours */
#define RTC_TIME_HR_MASK            (0x3f << RTC_TIME_HR_SHIFT)
#define RTC_TIME_PM                 (1 << 22) /* AM/PM notation */

/* Date register (BCD) */

#define RTC_DATE_DAY_SHIFT          (0)       /* Bits 0-5: Day of month */
#define RTC_DATE_DAY_MASK           (0x3f << RTC_DATE_DAY_SHIFT)
#define RTC_DATE_MON_SHIFT          (8)       /* Bits 8-12: Month */
#define RTC_DATE_MON_MASK           (0x1f << RTC_DATE_MON_SHIFT)
#define RTC_DATE_DOW_SHIFT          (13)      /* Bits 13-15: Day of week */
#define RTC_DATE_DOW_MASK           (7 << RTC_DATE_DOW_SHIFT)
#define RTC_DATE_YR_SHIFT           (16)      /* Bits 16-23: Year */
#define RTC_DATE_YR_MASK            (0xff << RTC_DATE_YR_SHIFT)

/* Control register.  ALRMEN(n) enables alarm n (n=0..1) and ALRMIE(n) its
 * interrupt.
 */

#define RTC_CTL_CS                  (1 << 6)  /* 12-hour format */
#define RTC_CTL_ALRMEN(n)           (1 << ((n) + 8))
#define RTC_CTL_WTEN                (1 << 10) /* Wakeup timer enable */
#define RTC_CTL_ALRMIE(n)           (1 << ((n) + 12))
#define RTC_CTL_WTIE                (1 << 14) /* Wakeup timer interrupt */

/* Status register.  ALRMWF(n) tells that the registers of alarm n (n=0..1)
 * can be written and ALRMF(n) that it occurred.
 */

#define RTC_STAT_ALRMWF(n)          (1 << (n))
#define RTC_STAT_WTWF               (1 << 2)  /* Wakeup timer writable */
#define RTC_STAT_YCM                (1 << 4)  /* Year configured */
#define RTC_STAT_RSYNF              (1 << 5)  /* Registers synchronized */
#define RTC_STAT_INITF              (1 << 6)  /* In initialization state */
#define RTC_STAT_INITM              (1 << 7)  /* Enter initialization mode */
#define RTC_STAT_ALRMF(n)           (1 << ((n) + 8))
#define RTC_STAT_WTF                (1 << 10) /* Wakeup timer expired */
#define RTC_STAT_TSF                (1 << 11) /* Time-stamp event */
#define RTC_STAT_TSOVRF             (1 << 12) /* Time-stamp overflow */
#define RTC_STAT_TP0F               (1 << 13) /* Tamper 0 detected */
#define RTC_STAT_TP1F               (1 << 15) /* Tamper 1 detected */
#define RTC_STAT_ITSF               (1 << 17) /* Internal time-stamp event */

/* The flags that are cleared by writing 0; writing 1 has no effect */

#define RTC_STAT_W0C_MASK           (RTC_STAT_RSYNF | RTC_STAT_ALRMF(0) | \
                                     RTC_STAT_ALRMF(1) | RTC_STAT_WTF | \
                                     RTC_STAT_TSF | RTC_STAT_TSOVRF | \
                                     RTC_STAT_TP0F | RTC_STAT_TP1F | \
                                     RTC_STAT_ITSF)

/* Time prescaler register */

#define RTC_PSC_FACTOR_S_SHIFT      (0)       /* Bits 0-14: Synchronous */
#define RTC_PSC_FACTOR_S_MASK       (0x7fff << RTC_PSC_FACTOR_S_SHIFT)
#define RTC_PSC_FACTOR_A_SHIFT      (16)      /* Bits 16-22: Asynchronous */
#define RTC_PSC_FACTOR_A_MASK       (0x7f << RTC_PSC_FACTOR_A_SHIFT)

/* Alarm time and date register (BCD).  The seconds, minutes and hours are
 * in the positions of the time of day register.  A mask bit takes the field
 * out of the comparison.
 */

#define RTC_ALRMTD_MSKS             (1 << 7)  /* Ignore the seconds */
#define RTC_ALRMTD_MSKM             (1 << 15) /* Ignore the minutes */
#define RTC_ALRMTD_MSKH             (1 << 23) /* Ignore the hours */
#define RTC_ALRMTD_DAY_SHIFT        (24)      /* Bits 24-29: Day */
#define RTC_ALRMTD_DAY_MASK         (0x3f << RTC_ALRMTD_DAY_SHIFT)
#define RTC_ALRMTD_DOWS             (1 << 30) /* The day is a week day */
#define RTC_ALRMTD_MSKD             (1 << 31) /* Ignore the day */

/* Write protection key register */

#define RTC_WPK_UNLOCK_KEY1         0xca
#define RTC_WPK_UNLOCK_KEY2         0x53
#define RTC_WPK_LOCK_KEY            0xff

/* Sub-second register */

#define RTC_SS_MASK                 0xffff

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RTC_H */
