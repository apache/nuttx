/****************************************************************************
 * arch/arm/src/efr32/hardware/efr32_burtc.h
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

#ifndef __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_BURTC_H
#define __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_BURTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/efr32_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define EFR32_BURTC_EN_OFFSET          0x0004  /* Enable */
#define EFR32_BURTC_CFG_OFFSET         0x0008  /* Configuration */
#define EFR32_BURTC_CMD_OFFSET         0x000c  /* Command */
#define EFR32_BURTC_STATUS_OFFSET      0x0010  /* Status */
#define EFR32_BURTC_IF_OFFSET          0x0014  /* Interrupt flags */
#define EFR32_BURTC_IEN_OFFSET         0x0018  /* Interrupt enables */
#define EFR32_BURTC_PRECNT_OFFSET      0x001c  /* Pre-counter value */
#define EFR32_BURTC_CNT_OFFSET         0x0020  /* Counter value */
#define EFR32_BURTC_EM4WUEN_OFFSET     0x0024  /* EM4 wake-up enables */
#define EFR32_BURTC_SYNCBUSY_OFFSET    0x0028  /* Synchronization busy */
#define EFR32_BURTC_LOCK_OFFSET        0x002c  /* Configuration lock */
#define EFR32_BURTC_COMP_OFFSET        0x0030  /* Compare value */

/* Register addresses *******************************************************/

#define EFR32_BURTC_EN          (EFR32_BURTC_BASE + EFR32_BURTC_EN_OFFSET)
#define EFR32_BURTC_CFG         (EFR32_BURTC_BASE + EFR32_BURTC_CFG_OFFSET)
#define EFR32_BURTC_CMD         (EFR32_BURTC_BASE + EFR32_BURTC_CMD_OFFSET)
#define EFR32_BURTC_STATUS      (EFR32_BURTC_BASE + EFR32_BURTC_STATUS_OFFSET)
#define EFR32_BURTC_IF          (EFR32_BURTC_BASE + EFR32_BURTC_IF_OFFSET)
#define EFR32_BURTC_IEN         (EFR32_BURTC_BASE + EFR32_BURTC_IEN_OFFSET)
#define EFR32_BURTC_PRECNT      (EFR32_BURTC_BASE + EFR32_BURTC_PRECNT_OFFSET)
#define EFR32_BURTC_CNT         (EFR32_BURTC_BASE + EFR32_BURTC_CNT_OFFSET)
#define EFR32_BURTC_EM4WUEN     (EFR32_BURTC_BASE + EFR32_BURTC_EM4WUEN_OFFSET)
#define EFR32_BURTC_SYNCBUSY    (EFR32_BURTC_BASE + EFR32_BURTC_SYNCBUSY_OFFSET)
#define EFR32_BURTC_LOCK        (EFR32_BURTC_BASE + EFR32_BURTC_LOCK_OFFSET)
#define EFR32_BURTC_COMP        (EFR32_BURTC_BASE + EFR32_BURTC_COMP_OFFSET)

#define EFR32_BURTC_EN_CLR      (EFR32_BURTC_EN + EFR32_CLR_OFFSET)
#define EFR32_BURTC_IF_SET      (EFR32_BURTC_IF + EFR32_SET_OFFSET)
#define EFR32_BURTC_IF_CLR      (EFR32_BURTC_IF + EFR32_CLR_OFFSET)
#define EFR32_BURTC_IEN_SET     (EFR32_BURTC_IEN + EFR32_SET_OFFSET)
#define EFR32_BURTC_IEN_CLR     (EFR32_BURTC_IEN + EFR32_CLR_OFFSET)

/* Register bit definitions *************************************************/

/* Enable */

#define BURTC_EN_EN                  (1 << 0)
#define BURTC_EN_DISABLING           (1 << 1)  /* Disable in progress */

/* Configuration (write only while BURTC_EN_EN is clear) */

#define BURTC_CFG_DEBUGRUN           (1 << 0)  /* Keep running when halted */
#define BURTC_CFG_COMPTOP            (1 << 1)  /* Wrap at COMP */
#define BURTC_CFG_CNTPRESC_SHIFT     (4)       /* CNT clock = clock / 2^n */
#define BURTC_CFG_CNTPRESC_MASK      (0xf << BURTC_CFG_CNTPRESC_SHIFT)
#  define BURTC_CFG_CNTPRESC(n)      ((n) << BURTC_CFG_CNTPRESC_SHIFT)

/* Command */

#define BURTC_CMD_START              (1 << 0)  /* Start the counter */
#define BURTC_CMD_STOP               (1 << 1)  /* Stop the counter */

/* Status */

#define BURTC_STATUS_RUNNING         (1 << 0)  /* The counter is running */
#define BURTC_STATUS_LOCK            (1 << 1)  /* Configuration locked */

/* Interrupt flags and enables */

#define BURTC_INT_OF                 (1 << 0)  /* Counter overflow */
#define BURTC_INT_COMP               (1 << 1)  /* Compare match */

/* Synchronization busy: a write to the register is still pending */

#define BURTC_SYNCBUSY_START         (1 << 0)
#define BURTC_SYNCBUSY_STOP          (1 << 1)
#define BURTC_SYNCBUSY_PRECNT        (1 << 2)
#define BURTC_SYNCBUSY_CNT           (1 << 3)
#define BURTC_SYNCBUSY_COMP          (1 << 4)
#define BURTC_SYNCBUSY_ALL           (0x1f)

/* Configuration lock */

#define BURTC_LOCK_LOCKKEY_UNLOCK    0xaee8

#endif /* __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_BURTC_H */
