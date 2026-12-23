/****************************************************************************
 * arch/arm/include/gd32h7/cpdm.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_CPDM_H
#define __ARCH_ARM_INCLUDE_GD32H7_CPDM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define _CPDMIOCBASE          (0xa5)
#define _CPDMIOCVALID(c)      (_IOC_TYPE(c) == _CPDMIOCBASE)
#define _CPDMIOC(nr)          _IO(_CPDMIOCBASE, nr)
#define _CPDMIOCR(nr, t)      _IOR(_CPDMIOCBASE, nr, t)
#define _CPDMIOCW(nr, t)      _IOW(_CPDMIOCBASE, nr, t)
#define _CPDMIOCWR(nr, t)     _IOWR(_CPDMIOCBASE, nr, t)

/* Turn the CPDM on (arg != 0, the phase set by CPDMIOC_SETPHASE applies)
 * or off (arg == 0, the output clock is the input clock).
 */

#define CPDMIOC_ENABLE        _CPDMIOCW(0x0001, int)

/* Search the number of delay steps per unit delay for which the delay
 * line covers one period of the input clock, as in the user manual.
 * The input clock (25 to 208 MHz) must run: a write to CPDM_CFG completes
 * only on its edges.  For an OSPI the input clock is SCK, which runs only
 * during a transfer (OSPI_DCFG0 FRCK did not make it run on the
 * GD32H779I-EVAL): the board sets with gd32h7_cpdm_setclock() a function
 * that reads the memory, else an idle OSPI gives -ETIMEDOUT.
 * arg: struct cpdm_calib_s *, filled in.
 */

#define CPDMIOC_CALIBRATE     _CPDMIOCR(0x0002, struct cpdm_calib_s)

/* Select the phase of the output clock, in unit delays.
 * arg: 0 to CPDM_PHASE_MAX.
 */

#define CPDMIOC_SETPHASE      _CPDMIOCW(0x0003, int)

/* Set the delay steps per unit delay by hand, instead of
 * CPDMIOC_CALIBRATE.  arg: 0 to CPDM_STEP_MAX.
 */

#define CPDMIOC_SETSTEP       _CPDMIOCW(0x0004, int)

/* Read the state.  arg: struct cpdm_status_s *, filled in. */

#define CPDMIOC_GETSTATUS     _CPDMIOCR(0x0005, struct cpdm_status_s)

#define CPDM_PHASE_MAX        12
#define CPDM_STEP_MAX         127

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct cpdm_calib_s
{
  uint8_t  step;      /* Delay steps per unit delay found */
  uint8_t  units;     /* Unit delays in one input clock period */
  uint16_t dllen;     /* Raw delay line length (DLLEN) */
};

struct cpdm_status_s
{
  bool     enabled;   /* CPDMEN */
  bool     sampling;  /* DLSEN: the output clock is stopped */
  bool     valid;     /* DLLENF: dllen is valid */
  uint8_t  phase;     /* CPSEL */
  uint8_t  step;      /* DLSTCNT */
  uint16_t dllen;     /* DLLEN */
};

#endif /* __ARCH_ARM_INCLUDE_GD32H7_CPDM_H */
