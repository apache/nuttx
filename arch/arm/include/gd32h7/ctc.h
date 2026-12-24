/****************************************************************************
 * arch/arm/include/gd32h7/ctc.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_CTC_H
#define __ARCH_ARM_INCLUDE_GD32H7_CTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define _CTCIOCBASE           (0xa4)
#define _CTCIOCVALID(c)       (_IOC_TYPE(c) == _CTCIOCBASE)
#define _CTCIOC(nr)           _IO(_CTCIOCBASE, nr)
#define _CTCIOCR(nr, t)       _IOR(_CTCIOCBASE, nr, t)
#define _CTCIOCW(nr, t)       _IOW(_CTCIOCBASE, nr, t)
#define _CTCIOCWR(nr, t)      _IOWR(_CTCIOCBASE, nr, t)

/* Set the reference, the prescaler, the polarity, the reload value, the
 * limit, the automatic trim and the events that wake CTCIOC_WAIT and
 * poll().  The counter must be stopped.
 * arg: const struct ctc_config_s *.
 */

#define CTCIOC_CONFIGURE      _CTCIOCW(0x0001, struct ctc_config_s)

/* Start and stop the trim counter.  arg: unused. */

#define CTCIOC_START          _CTCIOC(0x0002)
#define CTCIOC_STOP           _CTCIOC(0x0003)

/* Set the IRC48M trim value by hand, 0 to CTC_TRIM_MAX (32 at reset,
 * about 57 kHz a step).  Refused while the automatic trim is on.
 * arg: the trim value.
 */

#define CTCIOC_SETTRIM        _CTCIOCW(0x0004, int)

/* Generate a software reference pulse.  arg: unused. */

#define CTCIOC_SWPULSE        _CTCIOC(0x0005)

/* Read the state and the events seen since the last read, which are then
 * cleared.  arg: struct ctc_status_s *, filled in.
 */

#define CTCIOC_GETSTATUS      _CTCIOCR(0x0006, struct ctc_status_s)

/* As CTCIOC_GETSTATUS, after waiting for one of the events selected by
 * CTCIOC_CONFIGURE.  arg: struct ctc_status_s *, filled in.
 */

#define CTCIOC_WAIT           _CTCIOCR(0x0007, struct ctc_status_s)

/* Reference sources.  There is no USB SOF reference on the GD32H7. */

#define CTC_REFSEL_GPIO       0     /* CTC_SYNC pin */
#define CTC_REFSEL_LXTAL      1     /* 32.768 kHz crystal */

#define CTC_PSC_MAX           7     /* Division by 128 */
#define CTC_TRIM_MAX          63

/* Events, as the bits of the status register */

#define CTC_EVT_CKOK          (1 << 0)  /* Pulse within 3 x limit */
#define CTC_EVT_CKWARN        (1 << 1)  /* Pulse within 128 x limit */
#define CTC_EVT_ERR           (1 << 2)  /* One of the three errors below */
#define CTC_EVT_EREF          (1 << 3)  /* Counter reached zero */
#define CTC_EVT_CKERR         (1 << 8)  /* IRC48M too slow to trim */
#define CTC_EVT_REFMISS       (1 << 9)  /* No pulse: IRC48M too fast */
#define CTC_EVT_TRIMERR       (1 << 10) /* Trim value overflow */

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct ctc_config_s
{
  uint8_t  refsel;     /* CTC_REFSEL_* */
  uint8_t  prescaler;  /* Reference divided by 1 << prescaler (0 to 7) */
  bool     falling;    /* Falling edge of the reference, else rising */
  bool     autotrim;   /* Hardware automatic trim */
  uint32_t reffreq;    /* Reference frequency in Hz before the prescaler;
                        * when not 0, reload and limit are computed */
  uint16_t reload;     /* Counter reload value (RLVALUE) */
  uint8_t  limit;      /* Clock trim base limit (CKLIM) */
  uint8_t  events;     /* CTC_EVT_CKOK..CTC_EVT_EREF that interrupt */
};

struct ctc_status_s
{
  uint8_t  trim;       /* IRC48M trim value */
  bool     down;       /* Last pulse while down-counting: IRC48M slow */
  uint16_t refcap;     /* Counter captured at the last pulse */
  uint32_t events;     /* CTC_EVT_* seen since the last read */
};

#endif /* __ARCH_ARM_INCLUDE_GD32H7_CTC_H */
