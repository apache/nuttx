/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_mstp.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_MSTP_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_MSTP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register Offsets *********************************************************/

/* R_MSTP covers MSTPCRB/C/D; MSTPCRA is in R_SYSTEM at 0x4001E01C */

#define R_MSTP_MSTPCRB_OFFSET             0x0000
#define R_MSTP_MSTPCRC_OFFSET             0x0004
#define R_MSTP_MSTPCRD_OFFSET             0x0008

/* Register Addresses *******************************************************/

#define R_MSTP_MSTPCRB                    (R_MSTP_BASE + R_MSTP_MSTPCRB_OFFSET)
#define R_MSTP_MSTPCRC                    (R_MSTP_BASE + R_MSTP_MSTPCRC_OFFSET)
#define R_MSTP_MSTPCRD                    (R_MSTP_BASE + R_MSTP_MSTPCRD_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* SCI module stop bits: MSTPCRB bit = 31 - channel */

#define R_MSTP_MSTPCRB_SCI0            (1 << 31) /* 80000000: Serial Communication Interface 0 Module Stop */
#define R_MSTP_MSTPCRB_SCI1            (1 << 30) /* 40000000: Serial Communication Interface 1 Module Stop */
#define R_MSTP_MSTPCRB_SCI2            (1 << 29) /* 20000000: Serial Communication Interface 2 Module Stop */
#define R_MSTP_MSTPCRB_SCI3            (1 << 28) /* 10000000: Serial Communication Interface 3 Module Stop */
#define R_MSTP_MSTPCRB_SCI4            (1 << 27) /* 08000000: Serial Communication Interface 4 Module Stop */
#define R_MSTP_MSTPCRB_SCI5            (1 << 26) /* 04000000: Serial Communication Interface 5 Module Stop */
#define R_MSTP_MSTPCRB_SCI6            (1 << 25) /* 02000000: Serial Communication Interface 6 Module Stop */
#define R_MSTP_MSTPCRB_SCI7            (1 << 24) /* 01000000: Serial Communication Interface 7 Module Stop */
#define R_MSTP_MSTPCRB_SCI8            (1 << 23) /* 00800000: Serial Communication Interface 8 Module Stop */
#define R_MSTP_MSTPCRB_SCI9            (1 << 22) /* 00400000: Serial Communication Interface 9 Module Stop */

#define R_MSTP_MSTPCRC_ELC             (1 << 14) /* 4000: Event Link Controller Module Stop */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Functions Prototypes
 ****************************************************************************/

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_MSTP_H */
