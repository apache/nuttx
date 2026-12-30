/****************************************************************************
 * arch/arm/src/efr32/hardware/efr32_lfxo.h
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

#ifndef __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_LFXO_H
#define __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_LFXO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/efr32_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define EFR32_LFXO_CTRL_OFFSET        0x0004  /* Control */
#define EFR32_LFXO_CFG_OFFSET         0x0008  /* Configuration */
#define EFR32_LFXO_STATUS_OFFSET      0x0010  /* Status */
#define EFR32_LFXO_CAL_OFFSET         0x0014  /* Calibration */
#define EFR32_LFXO_IF_OFFSET          0x0018  /* Interrupt flags */
#define EFR32_LFXO_IEN_OFFSET         0x001c  /* Interrupt enables */
#define EFR32_LFXO_SYNCBUSY_OFFSET    0x0020  /* Synchronization busy */
#define EFR32_LFXO_LOCK_OFFSET        0x0024  /* Configuration lock */

/* Register addresses *******************************************************/

#define EFR32_LFXO_CTRL        (EFR32_LFXO_BASE + EFR32_LFXO_CTRL_OFFSET)
#define EFR32_LFXO_CFG         (EFR32_LFXO_BASE + EFR32_LFXO_CFG_OFFSET)
#define EFR32_LFXO_STATUS      (EFR32_LFXO_BASE + EFR32_LFXO_STATUS_OFFSET)
#define EFR32_LFXO_CAL         (EFR32_LFXO_BASE + EFR32_LFXO_CAL_OFFSET)
#define EFR32_LFXO_IF          (EFR32_LFXO_BASE + EFR32_LFXO_IF_OFFSET)
#define EFR32_LFXO_IEN         (EFR32_LFXO_BASE + EFR32_LFXO_IEN_OFFSET)
#define EFR32_LFXO_SYNCBUSY    (EFR32_LFXO_BASE + EFR32_LFXO_SYNCBUSY_OFFSET)
#define EFR32_LFXO_LOCK        (EFR32_LFXO_BASE + EFR32_LFXO_LOCK_OFFSET)

/* Register bit definitions *************************************************/

/* Control */

#define LFXO_CTRL_FORCEEN           (1 << 0)  /* Keep the oscillator on */
#define LFXO_CTRL_DISONDEMAND       (1 << 1)  /* Ignore clock requests */
#define LFXO_CTRL_FAILDETEN         (1 << 4)  /* Failure detection */
#define LFXO_CTRL_FAILDETEM4WUEN    (1 << 5)  /* Failure wakes from EM4 */

/* Configuration (write only while the oscillator is forced off) */

#define LFXO_CFG_AGC                (1 << 0)  /* Automatic gain control */
#define LFXO_CFG_HIGHAMPL           (1 << 1)  /* High amplitude */
#define LFXO_CFG_MODE_SHIFT         (4)
#define LFXO_CFG_MODE_MASK          (0x3 << LFXO_CFG_MODE_SHIFT)
#  define LFXO_CFG_MODE_XTAL        (0 << LFXO_CFG_MODE_SHIFT)
#  define LFXO_CFG_MODE_BUFEXTCLK   (1 << LFXO_CFG_MODE_SHIFT)
#  define LFXO_CFG_MODE_DIGEXTCLK   (2 << LFXO_CFG_MODE_SHIFT)
#define LFXO_CFG_TIMEOUT_SHIFT      (8)       /* Start-up delay */
#define LFXO_CFG_TIMEOUT_MASK       (0x7 << LFXO_CFG_TIMEOUT_SHIFT)
#  define LFXO_CFG_TIMEOUT_CYCLES4K (4 << LFXO_CFG_TIMEOUT_SHIFT)

/* Status */

#define LFXO_STATUS_RDY             (1 << 0)  /* Start-up finished */
#define LFXO_STATUS_ENS             (1 << 16) /* Oscillator enabled */

/* Calibration */

#define LFXO_CAL_CAPTUNE_SHIFT      (0)       /* Load capacitance */
#define LFXO_CAL_CAPTUNE_MASK       (0x7f << LFXO_CAL_CAPTUNE_SHIFT)
#  define LFXO_CAL_CAPTUNE(n)       ((n) << LFXO_CAL_CAPTUNE_SHIFT)
#define LFXO_CAL_GAIN_SHIFT         (8)       /* Start-up gain */
#define LFXO_CAL_GAIN_MASK          (0x3 << LFXO_CAL_GAIN_SHIFT)
#  define LFXO_CAL_GAIN(n)          ((n) << LFXO_CAL_GAIN_SHIFT)

/* Synchronization busy */

#define LFXO_SYNCBUSY_CAL           (1 << 0)  /* CAL write pending */

/* Configuration lock */

#define LFXO_LOCK_LOCKKEY_UNLOCK    0x1a20

#endif /* __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_LFXO_H */
