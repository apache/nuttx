/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_cpdm.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_CPDM_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_CPDM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>

#include <arch/chip/cpdm.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* CPDM instances, named after the controller whose clock they delay.  The
 * OSPI ones exist on the GD32H77x/78x only.
 */

#define GD32H7_CPDM_SDIO0     0
#define GD32H7_CPDM_SDIO1     1
#define GD32H7_CPDM_OSPI0     2
#define GD32H7_CPDM_OSPI1     3

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_CPDM

/****************************************************************************
 * Name: gd32h7_cpdm_enable
 *
 * Description:
 *   Turn a CPDM on, with the phase selected last, or off: the output clock
 *   is then the input clock.  The clock of the controller in front of the
 *   CPDM (SDIO or OSPI) must be on.
 *
 * Returned Value:
 *   Zero (OK) on success; -ENODEV if the instance does not exist or its
 *   controller is not clocked; another negated errno value on failure.
 *
 ****************************************************************************/

int gd32h7_cpdm_enable(int id, bool enable);

/****************************************************************************
 * Name: gd32h7_cpdm_calibrate
 *
 * Description:
 *   Search the smallest number of delay steps per unit delay for which the
 *   delay line covers one period of the input clock, with the sequence of
 *   the user manual, and return it with the number of unit delays in one
 *   period.  The output clock is stopped during the search; afterwards the
 *   CPDM is left on with the phase selected before.
 *
 * Returned Value:
 *   Zero (OK) on success; -ETIMEDOUT if the input clock does not run (see
 *   gd32h7_cpdm_setclock()) or no step count covers a period; another
 *   negated errno value on failure.
 *
 ****************************************************************************/

int gd32h7_cpdm_calibrate(int id, struct cpdm_calib_s *calib);

/****************************************************************************
 * Name: gd32h7_cpdm_setclock
 *
 * Description:
 *   Set a function that makes the input clock of a CPDM run for a while,
 *   or NULL.  A write to CPDM_CFG completes and the delay line is sampled
 *   only on edges of the input clock, and the SCK of an OSPI runs only
 *   during a transfer: for an OSPI the board passes a function that reads
 *   the memory (a few kilobytes).  gd32h7_cpdm_calibrate() then calls it
 *   after each step, with the lock of the CPDM held: the function must not
 *   call the CPDM functions.  Without a function the calibration only
 *   waits, and the input clock must already run.
 *
 * Returned Value:
 *   Zero (OK) on success; -ENODEV if the instance does not exist.
 *
 ****************************************************************************/

int gd32h7_cpdm_setclock(int id, CODE void (*clock)(FAR void *arg),
                         FAR void *arg);

/****************************************************************************
 * Name: gd32h7_cpdm_setphase
 *
 * Description:
 *   Select the phase of the output clock, 0 to CPDM_PHASE_MAX unit delays.
 *
 ****************************************************************************/

int gd32h7_cpdm_setphase(int id, unsigned int phase);

/****************************************************************************
 * Name: gd32h7_cpdm_setstep
 *
 * Description:
 *   Set the delay steps per unit delay, 0 to CPDM_STEP_MAX.
 *
 ****************************************************************************/

int gd32h7_cpdm_setstep(int id, unsigned int step);

/****************************************************************************
 * Name: gd32h7_cpdm_status
 *
 * Description:
 *   Read the state of a CPDM.
 *
 ****************************************************************************/

int gd32h7_cpdm_status(int id, struct cpdm_status_s *status);

/****************************************************************************
 * Name: gd32h7_cpdm_register
 *
 * Description:
 *   Register a CPDM as a character device, e.g. /dev/cpdm1, driven by the
 *   CPDMIOC_* commands of <arch/chip/cpdm.h>.
 *
 ****************************************************************************/

int gd32h7_cpdm_register(int id, const char *path);

#endif /* CONFIG_GD32H7_CPDM */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_CPDM_H */
